"""Watchdog for the yield node (fail-safe if it dies). Minimal on purpose: no classifier,
map or planning logic; it needs only the heartbeat, the moderate-stop interface,
std_srvs and diagnostic_msgs.

- The yield node publishes a heartbeat every control tick (``heartbeat.py``) with its
  mode.
- Heartbeat missing for more than ``watchdog.timeout_s`` (0.5 s) while the last mode
  was protective (every mode except idle / monitoring / inhibited; heartbeat.py):
  request a moderate stop
  under the supervisor's own source (``watchdog.source``), raise the operator alarm
  (latched status topic + ERROR log) and report ERROR on /diagnostics. Missing while
  idle / monitoring / inhibited: no stop, WARN on /diagnostics.
- The supervisor's stop stays until the yield node is back and has adopted the
  situation (its heartbeat is fresh, reports its OWN stop confirmed, and the command
  gate shows the yield node's source, for ``watchdog.adopt_hold_s``), or the operator
  runs ``reset_stop`` (which calls ``~/reset`` here). No timeout.
- Pull-over phases (pulling_over / on_shoulder / returning): the same stop and hold
  in place; the supervisor never drives the ego back to the lane (the Autoware route
  is the temporary refuge route then). The alarm names the operator recovery.
- ``execute_actions`` false: alarm and diagnostics only, never a stop request.
- A supervisor restart finds its own source in the command gate and keeps holding.

Stop acknowledgment and restart state (2026-12-11; HIL_VALIDATION.md):

- Every own ``set_stop`` request has a response deadline (``watchdog.response_timeout_s``)
  and, after a successful response, an ownership deadline (``watchdog.ownership_timeout_s``:
  ``is_stopped`` must list / no longer list the watchdog source). A miss latches an
  acknowledgment fault; it is never taken as a stop or a release. A stop is retried; an
  automatic release is refused while a fault is latched (operator reset clears it).
- A timed-out STOP request is settled by trusted gate evidence (H2 session finding F2(b), 2026-12-22): a
  trusted ``is_stopped`` observation NEWER than the request that lists the watchdog source proves the request
  was applied (only this process commands that source), so it no longer counts as unanswered and no longer
  blocks the operator reset. It is recorded as ``resolved_by_gate`` (status and log); its acknowledgment fault
  stays latched until the operator reset, as before. A timed-out RELEASE is never settled this way (it stays
  unanswered for the life of the process).
- When a request may be sent is ``stop_supervision.RetryPolicy`` (finding F5, 2026-12-14): no
  retry while a response or an ownership acknowledgment is outstanding, so a retry never
  restarts a deadline; at most two unanswered requests; after a latched fault a bounded number
  of protective stop retries (``StopAck.retry_block``, ``Watchdog.request_due``).
- Automatic release of the watchdog source (``release_allowed``) only while a fresh heartbeat
  reports the node's own stop confirmed, the gate lists the node's source and the node
  reports no stop fault, or after the operator reset.
- A fresh heartbeat with ``stop_fault`` in a protective mode latches the watchdog stop
  (the node's own stop is not acknowledged).
- ``node_state`` is ``unknown`` from supervisor start until the first heartbeat. With
  ``watchdog.state_file`` set, the last node mode is persisted; a restarted supervisor that
  finds a recent protective mode and then no heartbeat (or a different node process)
  latches its stop.

Trusted gate state (2026-12-14, HIL_VALIDATION.md §1.5): ``is_stopped`` is accepted only from a
single publisher with a non-zero GID, RELIABLE and TRANSIENT_LOCAL (the coordinator's
``state_endpoint`` rule), and only if it is consistent (``data`` matches the source list, no
duplicates). A second publisher, the publisher disappearing or being replaced, or an inconsistent
message makes the gate state unknown (``gate_own`` / ``gate_yield`` None): unknown state never
confirms ownership (a running ownership deadline then latches its fault), never authorizes a
release or the adoption, and is never reported as a held stop. It becomes known again only with
the next consistent message from the single trusted publisher.

Not wired into Autoware's MRM (no Autoware config change); see README "Yield node
watchdog" for a later integration.
"""
from collections import deque
from dataclasses import dataclass
import json
import math
import os
import time

from .action_authority import STOP, ActionAuthority, create_client, reject_parameter_updates
from .heartbeat import MODES, PROTECTIVE, PULLOVER_MODES, WATCHDOG_DEFAULTS, WATCHDOG_SOURCE, YIELD_SOURCE, decode
from .hil_safety import DEFAULTS as HIL_SAFETY_DEFAULTS, H2_SPEED_LOCK, H2Lock, periodic_due

SUPERVISOR_TICK_S = .05
from .stop_supervision import (RELEASE_OWNERSHIP_TIMEOUT, RELEASE_RESPONSE_TIMEOUT, RETRY_POLICY,
                               STOP_OUTCOME_UNKNOWN, STOP_OWNERSHIP_TIMEOUT, STOP_RESPONSE_TIMEOUT,
                               retry_block)

OK, WARN, ERROR = 0, 1, 2
LEVEL_NAMES = {OK: 'OK', WARN: 'WARN', ERROR: 'ERROR'}
DIAG_NAME = 'cuip_v2x_emergency_yield: yield node watchdog'


@dataclass(frozen=True)
class WatchdogConfig:
    timeout_s: float = .5
    adopt_hold_s: float = 1.
    execute_actions: bool = True
    response_timeout_s: float = 1.
    ownership_timeout_s: float = 1.

    def __post_init__(self):
        for name in ('timeout_s', 'adopt_hold_s', 'response_timeout_s', 'ownership_timeout_s'):
            v = getattr(self, name)
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0:
                raise ValueError(f'watchdog.{name} must be finite and positive')
        for name in ('response_timeout_s', 'ownership_timeout_s'):
            if getattr(self, name) > 10.:
                raise ValueError(f'watchdog.{name} must be at most 10 s')


class StopAck:
    """Response and ownership deadlines of the supervisor's own set_stop requests (the
    rules of autoware_adapter.py). Pure; times are monotonic seconds; ``token`` identifies
    a request."""

    def __init__(self, response_timeout_s, ownership_timeout_s, retry=RETRY_POLICY):
        self.response_timeout_s, self.ownership_timeout_s = response_timeout_s, ownership_timeout_s
        self.retry = retry
        self.last_attempt = -math.inf
        self.fault_retries = 0              # stop requests begun while a fault is latched, since gate evidence
        self.blocked = ''                   # why the last wanted request was not sent
        self.pending = None                 # dict(token, stop, time, gate_version)
        self.last = None                    # the last request (same keys)
        self.response_state = 'none'        # none|pending|success|rejected|timeout|invalid
        self.ownership_state = 'none'       # none|awaiting|confirmed|timeout|not_applicable
        self.response_time = self.ownership_time = None
        self.outcome_unknown = False
        self.faults = {}
        self.timed_out = {}                 # token -> request
        self.resolved = {}                  # token -> request settled by gate evidence (late answers recorded)
        self.resolved_by_gate = deque(maxlen=5)
        self.late = deque(maxlen=5)
        self.events = []

    def _fault(self, now, name, detail):
        if name not in self.faults:
            self.faults[name] = dict(since=round(now, 3), detail=detail)
            self.events.append((ERROR, f'stop acknowledgment fault {name}: {detail}'))

    def retry_block(self, now, stop):
        """Why set_stop(stop) must not be sent now ('' = it may). Call ``poll`` first."""
        awaiting = (self.last['stop'] if self.ownership_state == 'awaiting' and self.response_state == 'success'
                    and self.last is not None else None)
        self.blocked = retry_block(self.retry, now=now, stop=stop, pending=self.pending is not None,
                                   last_attempt=self.last_attempt, awaiting_ownership=awaiting,
                                   unanswered=self.unanswered(), faulted=bool(self.faults or self.outcome_unknown),
                                   fault_retries=self.fault_retries)
        return self.blocked

    def gate_evidence(self, gate_own, was_own):
        """New gate evidence re-arms the fault retry budget: the source dropped from the gate."""
        if was_own and not gate_own:
            self.fault_retries = 0

    def begin(self, now, token, stop, gate_version):
        self.last_attempt = now
        if stop and (self.faults or self.outcome_unknown):
            self.fault_retries += 1
        self.pending = dict(token=token, stop=bool(stop), time=now, gate_version=gate_version)
        self.last = dict(self.pending)
        self.response_state, self.ownership_state = 'pending', 'awaiting'
        self.response_time = self.ownership_time = None

    def answered(self, now, token, success, message=''):
        """``success``: True / False (a definitive answer) or None (exception or invalid)."""
        if self.pending is None or token != self.pending['token']:
            late = self.timed_out.pop(token, None) or self.resolved.pop(token, None)
            if late is not None:
                # Recorded, never trusted: the outcome stays unknown.
                self.late.append(dict(stop=late['stop'], latency_s=round(now-late['time'], 3),
                                      success=success, message=str(message)[:120]))
                self.events.append((WARN, f'late set_stop response after {now-late["time"]:.2f} s recorded, '
                                          'not trusted'))
            return 'late' if late is not None else 'unknown'
        stop = self.pending['stop']
        self.pending, self.response_time = None, now
        if success is True:
            self.response_state = 'success'
            return 'success'
        self.ownership_state = 'not_applicable'
        if success is False:
            self.response_state = 'rejected'
            return 'rejected'
        self.response_state, self.outcome_unknown = 'invalid', True
        self._fault(now, STOP_OUTCOME_UNKNOWN, f'{"stop" if stop else "release"} outcome unknown: {message}'[:200])
        return 'invalid'

    def poll(self, now, gate_own, gate_version):
        if self.pending is not None and now-self.pending['time'] > self.response_timeout_s:
            p, self.pending = self.pending, None
            self.timed_out[p['token']] = p
            self.response_state, self.ownership_state, self.outcome_unknown = 'timeout', 'not_applicable', True
            self._fault(now, STOP_RESPONSE_TIMEOUT if p['stop'] else RELEASE_RESPONSE_TIMEOUT,
                        f'no set_stop response within {self.response_timeout_s:g} s; the request may or may '
                        'not have been applied')
        self.settle_by_gate(now, gate_own, gate_version)
        if self.ownership_state == 'awaiting' and self.last is not None:
            if gate_version > self.last['gate_version'] and gate_own is self.last['stop']:
                self.ownership_state, self.ownership_time, self.fault_retries = 'confirmed', now, 0
            elif self.response_state == 'success' and gate_version > 0 and gate_own is self.last['stop']:
                # Publish-on-change gate: a request that changes nothing gets no new message.
                self.ownership_state, self.ownership_time, self.fault_retries = 'confirmed', now, 0
            elif self.response_state == 'success' and now-self.response_time > self.ownership_timeout_s:
                stop = self.last['stop']
                self.ownership_state = 'timeout'
                self._fault(now, STOP_OWNERSHIP_TIMEOUT if stop else RELEASE_OWNERSHIP_TIMEOUT,
                            ('is_stopped does not list' if stop else 'is_stopped still lists') +
                            f' the watchdog source {self.ownership_timeout_s:g} s after a successful response')

    def settle_by_gate(self, now, gate_own, gate_version):
        """A timed-out STOP request is settled when a trusted gate observation newer than the request lists the
        watchdog source (``gate_own`` True; None = unknown or untrusted never settles). Releases never are. The
        acknowledgment fault and the outcome-unknown flag stay (operator reset)."""
        if gate_own is not True:
            return
        for token, p in list(self.timed_out.items()):
            if p['stop'] and gate_version > p['gate_version']:
                del self.timed_out[token]
                self.resolved[token] = p
                record = dict(stop=True, request_age_s=round(now-p['time'], 3), gate_version=gate_version)
                self.resolved_by_gate.append(record)
                self.events.append((WARN, f'timed-out watchdog set_stop request settled by gate evidence '
                                          f'(is_stopped lists the watchdog source, {now-p["time"]:.2f} s after the '
                                          'request): resolved_by_gate; the acknowledgment fault stays until reset'))

    def unanswered(self):
        """Requests without any response yet (pending plus timed out; settled ones excluded)."""
        return len(self.timed_out) + (self.pending is not None)

    def clear(self):
        """Operator reset. Late-response records and timed-out requests are kept."""
        self.faults, self.outcome_unknown, self.fault_retries = {}, False, 0

    def status(self, now):
        latency = lambda t: None if t is None or self.last is None else round(t-self.last['time'], 3)
        return dict(response_timeout_s=self.response_timeout_s, ownership_timeout_s=self.ownership_timeout_s,
                    request=None if self.last is None else self.last['stop'],
                    request_age_s=None if self.last is None else round(now-self.last['time'], 3),
                    response_state=self.response_state, response_latency_s=latency(self.response_time),
                    ownership_state=self.ownership_state, ownership_latency_s=latency(self.ownership_time),
                    outcome_unknown=self.outcome_unknown, unanswered_requests=self.unanswered(),
                    faults=[dict(name=k, **v) for k, v in sorted(self.faults.items())],
                    late_responses=list(self.late), resolved_by_gate=list(self.resolved_by_gate),
                    retry_blocked=self.blocked or None,
                    fault_retries=self.fault_retries, max_fault_retries=self.retry.max_fault_retries)


def trusted_endpoint(endpoints, reliable, transient_local):
    """GID of the only ``is_stopped`` publisher if it is trusted, else None: exactly one endpoint,
    a non-zero GID, RELIABLE and TRANSIENT_LOCAL (emergency_yield_node.state_endpoint). Pure: the
    QoS policy values are passed in."""
    if len(endpoints) != 1:
        return None
    endpoint = endpoints[0]
    gid = tuple(endpoint.endpoint_gid)
    if (not any(gid) or endpoint.qos_profile.reliability != reliable
            or endpoint.qos_profile.durability != transient_local):
        return None
    return gid


def state_record(heartbeat, wall_time):
    """Persisted node state (``watchdog.state_file``): the last heartbeat's mode and pid."""
    return json.dumps(dict(mode=heartbeat['mode'], pid=heartbeat.get('pid'), seq=heartbeat.get('seq'),
                           wall_time=round(wall_time, 3)))


def load_state(text, wall_now, max_age_s):
    """(state, note): the persisted state if valid and recent, else (None, why not)."""
    try:
        d = json.loads(text)
    except (TypeError, ValueError):
        return None, 'state file unreadable'
    if not isinstance(d, dict) or d.get('mode') not in MODES or not isinstance(d.get('wall_time'), (int, float)):
        return None, 'state file invalid'
    age = wall_now-d['wall_time']
    if not math.isfinite(age) or age < -1. or age > max_age_s:
        return None, f'state file ignored (age {age:.1f} s, limit {max_age_s:g} s)'
    d['age_s'] = round(age, 3)
    return d, f'state file: node mode {d["mode"]} {age:.1f} s before supervisor start'


class Watchdog:
    """Pure decision logic. Times are monotonic seconds. Feed heartbeats with
    ``heartbeat()``, the command-gate state with ``gate()``, then call ``step()``."""

    def __init__(self, config=WatchdogConfig()):
        self.c = config
        self.last_rx = None             # receipt time of the last valid heartbeat
        self.last = None                # last valid heartbeat (dict)
        self.malformed = 0
        self.pullover_interrupted = False
        self.latched = False            # the supervisor's stop is wanted
        self.latch_reason = ''
        self.latched_at = None
        self.loss_handled = False       # this loss episode was handled (latched / warned / reset)
        self.adopt_since = None
        self.gate_seen = False          # a trusted, consistent is_stopped is the current gate state
        self.gate_own = None            # the watchdog source is in the command gate (None: unknown)
        self.gate_yield = None          # the yield node's source is in the command gate (None: unknown)
        self.gate_gid = None            # the trusted is_stopped publisher of the current state
        self.gate_own_trusted = False   # last trusted gate_own, kept across invalidation (retry re-arm)
        self.gate_invalid = ''          # why the gate state is unknown ('' = known or never seen)
        self.gate_checked = False       # first gate observation evaluated (restart restore)
        self.gate_version = 0           # number of gate observations (ownership acknowledgment)
        self.events = []                # (level, text)
        self.restarts = 0
        self.ack = StopAck(self.c.response_timeout_s, self.c.ownership_timeout_s)
        self.stop_fault_handled = None  # (pid, fault) already latched or reset by the operator
        self.operator_release = False   # the operator reset allows one release of the own source
        self.release_blocked = ''       # why an own source in the gate is kept
        self.started = None
        self.restored = None            # persisted node state (load_state), if any
        self.restore_note = ''
        self.restore_handled = True
        # Architecture C (ARCH_C.md; configure_arch_c, off by default).
        self.y1 = False                 # latch on every coordinator stop-path fault (Y1)
        self.arming_required = False    # a watchdog stop only for an encounter the operator armed
        self.h2 = None                  # H2Lock (hil_safety.py): no release while the ego moves; alarm only for stops
        self.h2_blocked = ''
        self.h2_protective = ''        # H2 condition while a protective stop was sent anyway
        self.operator_alarms = {}       # non-stopping latched alarms: name -> dict(since, detail)
        self.y1_handled = set()         # (pid, fault) already latched or alarmed

    def configure_arch_c(self, alarm_on_stop_faults=False, arming_required=False, h2_lock=None):
        self.y1, self.arming_required, self.h2 = bool(alarm_on_stop_faults), bool(arming_required), h2_lock

    def node_armed(self):
        """With arming required: the node's last heartbeat reported an armed window or an armed encounter."""
        if not self.arming_required:
            return True
        return bool(self.last is not None and (self.last.get('armed') or self.last.get('encounter_armed')))

    def operator_alarm(self, now, name, detail):
        if name not in self.operator_alarms:
            self.operator_alarms[name] = dict(since=round(now, 3), detail=str(detail)[:200])
            self.events.append((ERROR, f'OPERATOR ALARM {name}: {detail} (no stop commanded by this alarm)'))

    def restore(self, state, note):
        """Supervisor restart: the node's last persisted state (``load_state``)."""
        self.restored, self.restore_note = state, note
        self.restore_handled = state is None or state['mode'] not in PROTECTIVE
        if state is not None:
            self.events.append((WARN, 'supervisor start: '+note))

    # ---- inputs
    def heartbeat(self, now, text):
        d = decode(text)
        if d is None:
            self.malformed += 1
            return
        prev = self.last
        if prev is None and not self.restore_handled:
            self.restore_handled = True
            if d.get('pid') != self.restored.get('pid') and not self.latched:
                self._latch(now, f'yield node process changed while the supervisor was down (pid '
                                 f'{self.restored.get("pid")} -> {d.get("pid")}); last recorded mode '
                                 f'{self.restored["mode"]}')
        if prev is not None and d.get('pid') != prev.get('pid'):
            self.restarts += 1
            # A new process without a detected gap (faster than the timeout): the
            # old one died in this mode.
            if not self.latched and not self.loss_handled and prev['mode'] in PROTECTIVE:
                self.pullover_interrupted |= prev['mode'] in PULLOVER_MODES
                self._latch(now, f'yield node restarted (pid {prev.get("pid")} -> {d.get("pid")}) '
                                 f'while {prev["mode"]}')
            self.events.append((WARN, f'yield node is back (pid {d.get("pid")}, mode {d["mode"]})'))
        elif prev is not None and self.last_rx is not None and now-self.last_rx > self.c.timeout_s:
            self.events.append((WARN, f'yield node heartbeat back after {now-self.last_rx:.2f} s '
                                      f'(mode {d["mode"]})'))
        self.last, self.last_rx = d, now
        self.loss_handled = False

    def gate_invalidate(self, reason):
        """The gate state is no longer trusted: unknown until the next trusted message."""
        if self.gate_seen or reason != self.gate_invalid:
            self.events.append((WARN, f'command gate state unknown: {reason}; ownership cannot be confirmed '
                                      'and no release is allowed until a trusted is_stopped arrives'))
        self.gate_seen, self.gate_own, self.gate_yield, self.gate_gid = False, None, None, None
        self.gate_invalid = reason

    def gate_session(self, gid):
        """Every tick: the current trusted is_stopped publisher (``trusted_endpoint``; None when there
        is none, more than one, or an untrusted one)."""
        if self.gate_gid is not None and gid != self.gate_gid:
            self.gate_invalidate('is_stopped publisher disappeared, duplicated or untrusted' if gid is None
                                 else 'is_stopped publisher replaced')

    def gate_message(self, data, requested_sources, gid, source=WATCHDOG_SOURCE, yield_source=YIELD_SOURCE):
        """A received is_stopped message; ``gid``: ``trusted_endpoint`` at receipt. Returns whether it
        was accepted as the gate state."""
        if gid is None:
            self.gate_invalidate('is_stopped publisher not unique or not reliable/transient-local')
            return False
        if self.gate_gid is not None and gid != self.gate_gid:
            self.gate_invalidate('is_stopped publisher replaced')
        sources = list(requested_sources)
        if bool(sources) != bool(data) or len(sources) != len(set(sources)):
            self.gate_invalidate('inconsistent is_stopped message')
            return False
        self.gate_gid = gid
        self.gate(sources, source, yield_source)
        return True

    def gate(self, requested_sources, source=WATCHDOG_SOURCE, yield_source=YIELD_SOURCE):
        """Apply a trusted, consistent gate state (``gate_message`` checks it)."""
        sources = list(requested_sources)
        self.gate_invalid = ''
        self.gate_seen = True
        self.gate_version += 1
        self.gate_own = source in sources
        # A gate restart is usually seen as a publisher change first, then as the new gate's empty
        # map: compare with the last trusted state, not the (invalidated) current one.
        self.ack.gate_evidence(self.gate_own, self.gate_own_trusted)
        self.gate_own_trusted = self.gate_own
        self.gate_yield = yield_source in sources

    def reset(self, now):
        """Operator reset (``reset_stop``): drop the stop and the alarm; the current loss
        episode does not latch again."""
        was = self.latched
        self.pullover_interrupted = False
        self.latched = False
        self.latch_reason = ''
        self.adopt_since = None
        self.loss_handled = True
        self.restore_handled = True
        self.operator_release = True
        if self.last is not None and self.last.get('stop_fault'):
            self.stop_fault_handled = (self.last.get('pid'), self.last['stop_fault'])
        if self.ack.faults:
            self.events.append((WARN, 'operator reset clears stop acknowledgment faults '
                                      + ', '.join(sorted(self.ack.faults))))
        self.ack.clear()
        if self.last is not None:
            self.y1_handled |= {(self.last.get('pid'), f) for f in self.last.get('stop_faults', [])}
        self.operator_alarms.clear()
        if self.h2 is not None and self.h2.latched is not None:
            ok, why = self.h2.acknowledge(now)
            if not ok:
                self.events.append((WARN, 'operator reset: '+why))
        self.events.append((WARN, 'operator reset: watchdog stop released' if was else
                            'operator reset: no watchdog stop was held'))
        return was

    # ---- decision
    def age(self, now):
        return None if self.last_rx is None else now-self.last_rx

    def fresh(self, now):
        return self.last_rx is not None and now-self.last_rx <= self.c.timeout_s

    def release_allowed(self, now):
        """Whether the watchdog source may be released now (never on a timeout alone)."""
        if self.operator_release:
            return True
        if self.ack.faults or self.ack.outcome_unknown:
            return False
        return bool(self.fresh(now) and self.last['own_stop'] and self.gate_yield
                    and not self.last.get('stop_fault'))

    def request_due(self, now, stop):
        """Whether the node may send set_stop(stop) now: deadlines are applied first, then the
        retry policy (F5), then the release guard."""
        self.ack.poll(now, self.gate_own, self.gate_version)
        if self.ack.retry_block(now, stop):
            return False
        return bool(stop or self.release_allowed(now))

    def node_state(self, now):
        if self.last is None:
            return 'unknown: no heartbeat since supervisor start'
        return 'alive' if self.fresh(now) else 'heartbeat lost'

    def _latch(self, now, reason):
        self.latched, self.latch_reason, self.latched_at = True, reason, now
        self.loss_handled = True
        self.operator_release = False
        self.adopt_since = None
        self.events.append((ERROR, 'ALARM: '+reason+('; requesting a moderate stop (source '
                                                      f'{WATCHDOG_SOURCE})' if self.c.execute_actions
                                                      else '; execute_actions false: no stop requested')))

    def step(self, now):
        """Returns True (stop wanted), False (release a leftover own stop) or None. Architecture C, H2 lock
        (2026-12-19 principle): a protective stop (True) is NEVER blocked, also with the speed unknown; the H2
        alarm is raised instead (test-card abort rule). A release (False) starts motion and is blocked while the
        speed is unknown or above the limit."""
        want = self._step(now)
        if self.h2 is not None:
            armed = self.node_armed() and self.last is not None
            if want is True:
                why = self.h2.protective(now)
                if why and why != self.h2_protective:
                    self.events.append((ERROR, f'H2 ALARM: protective stop sent while {why}; abort per the test card'))
                self.h2_protective, self.h2_blocked = why, ''
                return want
            self.h2_protective = ''
            why = self.h2.block(now) if (want is not None or armed) else ''
            if why and want is False:
                if why != self.h2_blocked:
                    self.events.append((ERROR, f'H2 lock: release not sent ({why})'))
                self.h2_blocked = why
                return None
            self.h2_blocked = ''
        return want

    def _arch_c(self, now, fresh):
        """Y1 and the operator alarms (ARCH_C.md). Called from _step while not latched."""
        from .stop_supervision import ACK_FAULTS, STOP_SERVICE_UNAVAILABLE
        if self.y1 and fresh:
            pid = self.last.get('pid')
            for fault in self.last.get('stop_faults', []):
                if fault not in ACK_FAULTS + (STOP_SERVICE_UNAVAILABLE,) or (pid, fault) in self.y1_handled:
                    continue
                self.y1_handled.add((pid, fault))
                if self.latched:
                    continue
                if self.node_armed():
                    self._latch(now, f'Y1: yield node reports stop-path fault {fault} (mode {self.last["mode"]})')
                else:
                    self.operator_alarm(now, 'stop_fault_unarmed', f'yield node reports {fault} while not armed; '
                                                                    'no watchdog stop (arming required)')

    def _step(self, now):
        if self.gate_seen and not self.gate_checked:
            self.gate_checked = True
            if self.gate_own and not self.latched:
                # Restart of the supervisor while its stop was held: keep holding.
                self._latch(now, 'watchdog stop found in the command gate at supervisor start')
        if self.started is None:
            self.started = now
        self.ack.poll(now, self.gate_own, self.gate_version)
        if not self.restore_handled and self.last is None and now-self.started > self.c.timeout_s:
            self.restore_handled = True
            if not self.latched:
                self._latch(now, f'supervisor restarted; {self.restore_note}; no heartbeat within '
                                 f'{self.c.timeout_s:g} s')
        fresh = self.fresh(now)
        fault = self.last.get('stop_fault') if fresh else ''
        if fault and self.last['mode'] in PROTECTIVE and not self.latched \
                and (self.last.get('pid'), fault) != self.stop_fault_handled:
            self.stop_fault_handled = (self.last.get('pid'), fault)
            if self.node_armed():
                self._latch(now, f'yield node reports stop acknowledgment fault {fault} while {self.last["mode"]}')
            else:
                self.operator_alarm(now, 'stop_fault_unarmed', f'{fault} while not armed: no watchdog stop')
        self._arch_c(now, fresh)
        if not fresh and self.last is not None and not self.loss_handled:
            mode = self.last['mode']
            if self.arming_required and (mode not in PROTECTIVE or not self.node_armed()):
                if self.last.get('armed') or self.last.get('encounter_armed'):
                    self.operator_alarm(now, 'yield_node_lost', f'yield node heartbeat missing for '
                                        f'{now-self.last_rx:.2f} s while armed (mode {mode}); no stop needed')
            if mode in PROTECTIVE and not self.node_armed():
                self.loss_handled = True
                self.events.append((WARN, f'yield node heartbeat missing (mode {mode}) but not armed: no stop'))
            elif mode in PROTECTIVE:
                self.pullover_interrupted |= mode in PULLOVER_MODES
                self._latch(now, f'yield node heartbeat missing for {now-self.last_rx:.2f} s; last mode {mode}'
                            + ('; pull-over interrupted: holding in place, no automatic return to the lane; '
                               'operator recovery: README "Watchdog: pull-over"' if mode in PULLOVER_MODES else ''))
            else:
                self.loss_handled = True
                self.events.append((WARN, f'yield node heartbeat missing for {now-self.last_rx:.2f} s; last mode '
                                          f'{mode}: no stop'))
        if self.latched:
            adopted = (fresh and self.last['own_stop'] and self.gate_yield
                       and not self.pullover_interrupted)
            if adopted:
                self.adopt_since = self.adopt_since if self.adopt_since is not None else now
                if now-self.adopt_since >= self.c.adopt_hold_s:
                    self.latched = False
                    self.events.append((WARN, 'yield node is back and holds its own stop (adopted): watchdog '
                                              'stop released; operator recovery: check the scene, then reset_stop'))
            else:
                self.adopt_since = None
        self.events.extend(self.ack.events)
        self.ack.events.clear()
        if not self.c.execute_actions:
            return None
        if self.latched:
            self.release_blocked = ''
            return True
        if self.gate_own is None:
            # Unknown or untrusted gate state: no release decision (an operator release waits).
            why = 'command gate state unknown: '+(self.gate_invalid or 'no trusted is_stopped yet')
            if self.gate_invalid and why != self.release_blocked:
                self.events.append((WARN, 'watchdog stop kept: '+why))
            self.release_blocked = why if self.gate_invalid else ''
            return None
        if not self.gate_own:
            self.operator_release, self.release_blocked = False, ''
            return None
        if self.release_allowed(now):
            self.release_blocked = ''
            return False
        why = ('stop acknowledgment fault: '+', '.join(sorted(self.ack.faults)) if self.ack.faults or
               self.ack.outcome_unknown else 'release guard not met (fresh heartbeat with own stop and the '
               "node's source in the gate)")
        if why != self.release_blocked:
            self.release_blocked = why
            self.events.append((WARN, 'watchdog stop kept: '+why+'; operator recovery: reset_stop'))
        return None

    def level(self, now):
        if self.latched:
            if not self.c.execute_actions:
                return ERROR, 'ALARM (no stop, execute_actions false): '+self.latch_reason
            if self.gate_own is True:
                return ERROR, 'stop held: '+self.latch_reason
            # Never reported as held unless a trusted, current is_stopped lists the watchdog source.
            why = (self.gate_invalid or ('gate state not seen' if self.gate_own is None else
                                         'watchdog source not in the gate'))
            faults = ', '.join(sorted(self.ack.faults))
            return ERROR, (f'stop requested, NOT confirmed in the command gate ({why}'
                           + (f'; faults {faults}' if faults else '') + '): '+self.latch_reason)
        if self.last is None:
            return WARN, 'no heartbeat from the yield node yet'
        if not self.fresh(now):
            return WARN, f'yield node heartbeat missing ({self.age(now):.1f} s); last mode {self.last["mode"]}: no stop needed'
        return OK, f'yield node alive, mode {self.last["mode"]}'

    def status(self, now):
        level, message = self.level(now)
        age = self.age(now)
        return dict(level=LEVEL_NAMES[level], message=message, alarm=self.latched,
                    pullover_interrupted=self.pullover_interrupted,
                    stop_wanted=bool(self.latched and self.c.execute_actions), latch_reason=self.latch_reason or None,
                    heartbeat_age_s=round(age, 3) if age is not None else None,
                    last_mode=self.last['mode'] if self.last else None,
                    last_tracks=self.last.get('tracks') if self.last else None,
                    node_pid=self.last.get('pid') if self.last else None,
                    node_own_stop=self.last['own_stop'] if self.last else None,
                    gate_watchdog_source=self.gate_own if self.gate_seen else None,
                    gate_state_unknown=self.gate_invalid or None,
                    gate_yield_source=self.gate_yield if self.gate_seen else None,
                    restarts_seen=self.restarts, malformed_heartbeats=self.malformed,
                    execute_actions=self.c.execute_actions,
                    node_state=self.node_state(now), node_stop_fault=self.last.get('stop_fault') if self.last else None,
                    release_allowed=self.release_allowed(now) if self.gate_own else None,
                    release_blocked=self.release_blocked or None, operator_release=self.operator_release,
                    restored_state=self.restore_note or None,
                    stop_acknowledgment=self.ack.status(now),
                    operator_alarms=self.alarm_names(now),
                    arch_c=None if not (self.y1 or self.arming_required or self.h2) else dict(
                        y1_alarm_on_stop_faults=self.y1, arming_required=self.arming_required,
                        node_armed=self.node_armed(), node_stop_faults=self.last.get('stop_faults') if self.last else None,
                        own_alarms=dict(self.operator_alarms), node_alarms=self.node_alarms(now),
                        h2=self.h2.status(now) if self.h2 else None, h2_blocked=self.h2_blocked or None,
                        h2_protective_override=self.h2_protective or None))

    def node_alarms(self, now):
        return list(self.last.get('alarms', [])) if self.last is not None and self.fresh(now) else []

    def alarm_names(self, now):
        """Every operator alarm: own latched ones, the H2 alarm, and the node's latched alarms."""
        names = set(self.operator_alarms) | set(self.node_alarms(now))
        if self.h2 is not None and self.h2.latched is not None:
            names.add(H2_SPEED_LOCK)
        return sorted(names)


# ------------------------------------------------------------------ ROS node
def terminate(signum, frame):
    """SIGINT/SIGTERM handler: ignore further signals, then leave spin. ros2 launch
    sends SIGINT to the child while a signal to the process group already reached it
    (sim: the second one interrupted destroy_node with a traceback, exit code -2).
    Installed explicitly because a background start may inherit SIGINT as ignored."""
    import signal
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    raise KeyboardInterrupt


def main(args=None):
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from tier4_control_msgs.msg import IsStopped
    from tier4_control_msgs.srv import SetStop

    class YieldSupervisor(Node):
        def __init__(self):
            super().__init__('emergency_yield_supervisor')
            p = {k: self.declare_parameter(k, v).value for k, v in dict(
                execute_actions=False, deployment_profile='',
                **WATCHDOG_DEFAULTS, **HIL_SAFETY_DEFAULTS, **{'h2.ego_topic': '/localization/kinematic_state'},
                **{'watchdog.yield_source': YIELD_SOURCE,
                   'watchdog.stop_service': '/control/vehicle_cmd_gate/set_stop',
                   'watchdog.stop_status_topic': '/control/vehicle_cmd_gate/is_stopped',
                   'watchdog.status_topic': '/v2x/emergency_yield/supervisor/status',
                   'watchdog.diagnostics_rate_hz': 2.}).items()}
            self.p = p
            from .deployment import (HIL_PROFILE, VEHICLE_HIL_PROFILES, hil_domain_refusal, hil_isolation_refusal,
                                     supervisor_vehicle_hil_refusal, vehicle_hil_domain_refusal)
            if p['deployment_profile'] == HIL_PROFILE:
                refusal = hil_isolation_refusal() or hil_domain_refusal(self.context.get_domain_id())
                if refusal:
                    raise ValueError(refusal)
            arch_c = p['deployment_profile'] in VEHICLE_HIL_PROFILES
            if arch_c:
                sim = p.get('simulation.planning_simulator', False) is True
                refusal = supervisor_vehicle_hil_refusal(p) or vehicle_hil_domain_refusal(
                    self.context.get_domain_id(), profile=p['deployment_profile'], simulation=sim)
                if refusal:
                    raise ValueError(refusal)
                from .deployment import vehicle_hil_approval_warnings
                for text in vehicle_hil_approval_warnings():
                    self.get_logger().warning('approved mode: ' + text)
            # Same fixed, fail-closed authority as the yield node (action_authority.py):
            # without the stop grant the watchdog raises alarms only and has no stop client.
            self.authority = ActionAuthority(p['deployment_profile'], p['execute_actions'])
            self.authority.logger = self.get_logger()
            self.logic = Watchdog(WatchdogConfig(p['watchdog.timeout_s'], p['watchdog.adopt_hold_s'],
                                                 self.authority.permits(STOP), p['watchdog.response_timeout_s'],
                                                 p['watchdog.ownership_timeout_s']))
            # Architecture C (ARCH_C.md): Y1, arming awareness and the H2 lock; off for other profiles.
            self.h2 = (H2Lock(p['h2.max_speed_mps'], p['h2.speed_timeout_s'])
                       if p['h2.max_speed_mps'] > 0 else None)
            self.logic.configure_arch_c(alarm_on_stop_faults=p['watchdog.alarm_on_stop_faults'],
                                        arming_required=arch_c or p['arming.enabled'], h2_lock=self.h2)
            self.state_file = p['watchdog.state_file']
            self.state_written = (None, -math.inf)
            if self.state_file:
                try:
                    with open(self.state_file, encoding='utf-8') as f:
                        state, note = load_state(f.read(), time.time(), p['watchdog.state_max_age_s'])
                except FileNotFoundError:
                    state, note = None, 'no state file'
                except OSError as exc:
                    state, note = None, 'state file unreadable: '+str(exc)
                self.logic.restore(state, note)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(String, p['watchdog.heartbeat_topic'], self.on_heartbeat, 10)
            self.create_subscription(IsStopped, p['watchdog.stop_status_topic'], self.on_gate, latched)
            self.status_pub = self.create_publisher(String, p['watchdog.status_topic'], latched)
            self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
            self.client = create_client(self, self.authority, STOP, SetStop, p['watchdog.stop_service'])
            self.create_service(Trigger, '~/reset', self.on_reset)
            if self.h2 is not None:
                from nav_msgs.msg import Odometry
                self.create_subscription(Odometry, p['h2.ego_topic'], self.on_ego,
                                         QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            # Y2: a fast, small heartbeat (seq, pid, alarm, stop_path_ready) the coordinator's release needs.
            self.hb_period = float(p['watchdog.supervisor_heartbeat_period_s'])
            self.hb_pub = (self.create_publisher(String, p['watchdog.supervisor_heartbeat_topic'], 10)
                           if self.hb_period > 0 else None)
            self.hb_seq, self.hb_last = 0, -math.inf
            self.token = 0
            self.request_error = ''
            self.last_status = None
            self.last_status_pub = -math.inf
            self.last_diag = -math.inf
            self.steady = Clock(clock_type=ClockType.STEADY_TIME)
            self.create_timer(SUPERVISOR_TICK_S, self.tick, clock=self.steady)
            self.Msgs = (String, DiagnosticArray, DiagnosticStatus, KeyValue, SetStop)
            self.get_logger().info(
                f'yield node watchdog: heartbeat {p["watchdog.heartbeat_topic"]}, timeout '
                f'{p["watchdog.timeout_s"]:g} s, stop source {p["watchdog.source"]}, execute_actions '
                f'{p["execute_actions"]}, execution mode {self.authority.execution_mode}')
            reject_parameter_updates(self, 'the watchdog supervisor')

        def on_heartbeat(self, msg):
            self.logic.heartbeat(time.monotonic(), msg.data)
            if self.state_file and self.logic.last is not None:
                mode, wall = self.logic.last['mode'], time.time()
                if mode != self.state_written[0] or wall-self.state_written[1] >= 1.:
                    try:
                        tmp = self.state_file+'.tmp'
                        with open(tmp, 'w', encoding='utf-8') as f:
                            f.write(state_record(self.logic.last, wall))
                        os.replace(tmp, self.state_file)
                        self.state_written = (mode, wall)
                    except OSError as exc:
                        self.request_error = 'state file write failed: '+str(exc)

        def on_ego(self, msg):
            v = msg.twist.twist.linear
            self.h2.observe(time.monotonic(), math.hypot(v.x, v.y))

        def publish_supervisor_heartbeat(self, now):
            """Y2 heartbeat: stop_path_ready = this process may command its own source and the gate
            service exists, its gate state is trusted and no acknowledgment fault is latched."""
            if self.hb_pub is None or not periodic_due(now, self.hb_last, self.hb_period, SUPERVISOR_TICK_S):
                return
            ack = self.logic.ack
            ready = bool(self.authority.permits(STOP) and self.client.service_is_ready() and self.logic.gate_seen
                         and not ack.faults and not ack.outcome_unknown)
            self.hb_seq += 1
            self.hb_last = now
            self.hb_pub.publish(self.Msgs[0](data=json.dumps(dict(
                seq=self.hb_seq, pid=os.getpid(), alarm=self.logic.latched, stop_path_ready=ready,
                operator_alarms=self.logic.alarm_names(now)))))

        def gate_endpoint(self):
            return trusted_endpoint(self.get_publishers_info_by_topic(self.p['watchdog.stop_status_topic']),
                                    ReliabilityPolicy.RELIABLE, DurabilityPolicy.TRANSIENT_LOCAL)

        def on_gate(self, msg):
            self.logic.gate_message(msg.data, msg.requested_sources, self.gate_endpoint(),
                                    self.p['watchdog.source'], self.p['watchdog.yield_source'])

        def on_reset(self, request, response):
            # A timed-out stop that the gate demonstrably applied no longer blocks the reset (F2(b)).
            self.logic.ack.settle_by_gate(time.monotonic(), self.logic.gate_own, self.logic.gate_version)
            unanswered = self.logic.ack.unanswered()
            if unanswered:
                # A request without a response may still apply after the reset (HIL_VALIDATION.md
                # 6.5, R2): refuse until the gate has answered it.
                response.success = False
                response.message = (f'{unanswered} watchdog set_stop request(s) without a response; '
                                    'the command gate may be unresponsive. Reset refused.')
                self.get_logger().error(response.message)
                return response
            was = self.logic.reset(time.monotonic())
            response.success = True
            response.message = 'watchdog stop released' if was else 'no watchdog stop held'
            self.tick()
            return response

        def request(self, stop):
            now = time.monotonic()
            ack = self.logic.ack
            if not self.logic.request_due(now, stop):
                return
            if not self.client.service_is_ready():
                self.request_error = 'moderate-stop service unavailable'
                return
            self.token += 1
            token = self.token
            ack.begin(now, token, stop, self.logic.gate_version)
            req = self.Msgs[4].Request()
            req.stop, req.request_source = stop, self.p['watchdog.source']
            try:
                future = self.client.call_async(req)
                if getattr(future, 'refused', False):
                    ack.pending, ack.response_state, ack.ownership_state = None, 'none', 'none'
                    return
                future.add_done_callback(lambda f: self.done(f, token, stop))
            except Exception as exc:      # noqa: BLE001 - outcome unknown, reported and latched
                ack.answered(now, token, None, str(exc))

        def done(self, future, token, stop):
            now = time.monotonic()
            try:
                result = future.result()
                success = result.status.success if type(result.status.success) is bool else None
                message = result.status.message
            except Exception as exc:      # noqa: BLE001 (outcome unknown: latched by StopAck)
                success, message = None, str(exc)
            outcome = self.logic.ack.answered(now, token, success, message)
            if outcome in ('late', 'unknown'):
                return
            self.request_error = {'success': '', 'rejected': 'Autoware rejected the watchdog stop request: '+message,
                                  'invalid': 'watchdog stop request outcome unknown: '+message}[outcome]
            if self.request_error:
                self.get_logger().error(self.request_error)
            else:
                self.get_logger().info(f'watchdog stop {"requested" if stop else "released"} (source '
                                       f'{self.p["watchdog.source"]})')

        def tick(self):
            now = time.monotonic()
            self.logic.gate_session(self.gate_endpoint())
            want = self.logic.step(now)
            self.publish_supervisor_heartbeat(now)
            if want is True and not self.logic.gate_own:
                self.request(True)
            elif want is False and self.logic.gate_own:
                self.request(False)
            for level, text in self.logic.events:
                # Separate call sites: an rclpy logger call site keeps its first severity.
                if level == ERROR:
                    self.get_logger().error(text)
                else:
                    self.get_logger().warn(text)
            self.logic.events.clear()
            status = self.logic.status(now)
            if self.logic.ack.faults and not self.request_error:
                self.request_error = 'stop acknowledgment fault: '+', '.join(sorted(self.logic.ack.faults))
            elif not self.logic.ack.faults and self.request_error.startswith('stop acknowledgment fault'):
                self.request_error = ''
            status['stop_request_error'] = self.request_error or None
            status['stop_held_in_gate'] = self.logic.gate_own if self.logic.gate_seen else None
            status['execution_mode'] = self.authority.execution_mode
            status['deployment_profile'] = self.authority.profile or None
            status['action_violations'] = self.authority.violation_count
            key = {k: v for k, v in status.items() if k not in ('heartbeat_age_s',)}
            changed = key != self.last_status
            if changed or now-self.last_status_pub >= 1.:
                self.status_pub.publish(self.Msgs[0](data=json.dumps(status)))
                self.last_status, self.last_status_pub = key, now
            if changed or now-self.last_diag >= 1./max(.1, self.p['watchdog.diagnostics_rate_hz']):
                self.publish_diag(status)
                self.last_diag = now

        def publish_diag(self, status):
            _, DiagnosticArray, DiagnosticStatus, KeyValue, _ = self.Msgs
            level = {'OK': DiagnosticStatus.OK, 'WARN': DiagnosticStatus.WARN,
                     'ERROR': DiagnosticStatus.ERROR}[status['level']]
            if self.request_error and self.logic.latched:
                level = DiagnosticStatus.ERROR
            msg = DiagnosticArray()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.status = [DiagnosticStatus(
                level=level, name=DIAG_NAME, hardware_id='cuip_v2x_emergency_yield',
                message=status['message'] + (('; '+self.request_error) if self.request_error else ''),
                values=[KeyValue(key=k, value=json.dumps(v)) for k, v in status.items()
                        if k not in ('message', 'level', 'last_tracks')])]
            self.diag_pub.publish(msg)

    import signal
    from rclpy.executors import ExternalShutdownException
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, terminate)
    signal.signal(signal.SIGTERM, terminate)
    node = YieldSupervisor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass        # SIGINT / SIGTERM: a clean exit (exit code 0)
    finally:
        # Never release the watchdog stop because this process exits: a restarted
        # supervisor finds it in the command gate and keeps holding.
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
