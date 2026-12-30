"""Explicit fault indications of the stop path (pure; no ROS imports).

HIL_VALIDATION.md, "Fault indications". The coordinator publishes the active faults in its
status (``faults``) and on ``/v2x/emergency_yield/faults`` (latched JSON). They are operator
indications. **They are not on ``/diagnostics``**: no new name reaches Autoware's diagnostic
graph or the MRM (a separately reviewed integration; README "Yield node watchdog").

Fault names
-----------
Stop acknowledgment (autoware_adapter.py, latched for the process; automatic release is
refused while any is present): ``stop_response_timeout``, ``release_response_timeout``,
``stop_outcome_unknown``, ``stop_ownership_timeout``, ``release_ownership_timeout``.

Current conditions (cleared when the condition ends):

* ``stop_service_unavailable``: a stop is wanted but ``set_stop`` has no server.
* ``supervisor_not_seen`` / ``supervisor_lost``: no watchdog supervisor status since start /
  for ``watchdog.supervisor_timeout_s``. With an active stop grant the release checks fail
  while this holds, so no stop is released without a running watchdog.
* ``supervisor_alarm``: the supervisor reports its alarm (it holds or wants its own stop).
* ``watchdog_stop_in_gate``: the supervisor's source is in the command gate.
* ``own_stop_held_without_autonomy``: this node's source is in the gate while the operation
  mode is not AUTONOMOUS (manual takeover or unknown mode). Before re-engaging, run the
  operator recovery: re-engaging with this stop held stops the vehicle again.
"""
import json
import math

STOP_RESPONSE_TIMEOUT = 'stop_response_timeout'
RELEASE_RESPONSE_TIMEOUT = 'release_response_timeout'
STOP_OUTCOME_UNKNOWN = 'stop_outcome_unknown'          # transport exception or invalid response
STOP_OWNERSHIP_TIMEOUT = 'stop_ownership_timeout'
RELEASE_OWNERSHIP_TIMEOUT = 'release_ownership_timeout'
ACK_FAULTS = (STOP_RESPONSE_TIMEOUT, RELEASE_RESPONSE_TIMEOUT, STOP_OUTCOME_UNKNOWN,
              STOP_OWNERSHIP_TIMEOUT, RELEASE_OWNERSHIP_TIMEOUT)

SUPERVISOR_HEARTBEAT_STALE = 'supervisor_heartbeat_stale'   # Y2 (ARCH_C.md): no fresh fast heartbeat
SUPERVISOR_NOT_SEEN = 'supervisor_not_seen'
SUPERVISOR_LOST = 'supervisor_lost'
SUPERVISOR_ALARM = 'supervisor_alarm'
STOP_SERVICE_UNAVAILABLE = 'stop_service_unavailable'
WATCHDOG_STOP_IN_GATE = 'watchdog_stop_in_gate'
OWN_STOP_WITHOUT_AUTONOMY = 'own_stop_held_without_autonomy'
CONDITION_FAULTS = (STOP_SERVICE_UNAVAILABLE, SUPERVISOR_NOT_SEEN, SUPERVISOR_LOST, SUPERVISOR_ALARM,
                    WATCHDOG_STOP_IN_GATE, OWN_STOP_WITHOUT_AUTONOMY)
FAULT_TOPIC = '/v2x/emergency_yield/faults'
SUPERVISOR_STATUS_TOPIC = '/v2x/emergency_yield/supervisor/status'


class RetryPolicy:
    """When a set_stop writer (coordinator adapter, supervisor StopAck) may send a new request.

    Fixed reviewed constants, deliberately not ROS parameters. Finding F5 (HIL_VALIDATION.md
    §11.2, §12): a 1 s retry used to restart the 1 s ownership deadline, so an ownership fault
    could come up to a retry period late. Rules (``retry_block``):

    * never while a request has no response (its response deadline runs);
    * never while an ownership acknowledgment is outstanding after a successful response: a
      retry must not reset or extend that deadline. Only a protective stop may supersede an
      outstanding *release*;
    * at most one request per ``interval_s``;
    * at most ``max_unanswered`` requests without any response (the current one plus timed-out
      ones), so a frozen gate does not accumulate requests;
    * while an acknowledgment fault is latched, at most ``max_fault_retries`` consecutive
      protective stop retries; the budget is re-armed only by new gate evidence (ownership
      confirmed, or the source dropped from is_stopped, e.g. a gate restart). Retries never
      clear a fault.
    """
    __slots__ = ('interval_s', 'max_unanswered', 'max_fault_retries')

    def __init__(self, interval_s=1., max_unanswered=2, max_fault_retries=5):
        if isinstance(interval_s, bool) or not isinstance(interval_s, (int, float)) \
                or not math.isfinite(interval_s) or interval_s <= 0:
            raise ValueError('retry interval must be finite and positive')
        for value in (max_unanswered, max_fault_retries):
            if isinstance(value, bool) or not isinstance(value, int) or value < 1:
                raise ValueError('retry bounds must be positive integers')
        object.__setattr__(self, 'interval_s', float(interval_s))
        object.__setattr__(self, 'max_unanswered', max_unanswered)
        object.__setattr__(self, 'max_fault_retries', max_fault_retries)

    def __setattr__(self, name, value):
        raise AttributeError('RetryPolicy is immutable')


RETRY_POLICY = RetryPolicy()

RETRY_PENDING = 'response pending'
RETRY_OWNERSHIP = 'ownership acknowledgment pending'
RETRY_RATE = 'retry interval'
RETRY_UNANSWERED = 'unanswered requests'
RETRY_EXHAUSTED = 'fault retry budget exhausted'


def retry_block(policy, *, now, stop, pending, last_attempt, awaiting_ownership, unanswered, faulted,
                fault_retries):
    """Why set_stop(``stop``) must not be sent now ('' = it may). ``awaiting_ownership``: the
    direction (True stop / False release) of a successfully answered request whose ownership
    deadline is still running, else None."""
    if pending:
        return RETRY_PENDING
    if awaiting_ownership is not None and not (stop and awaiting_ownership is False):
        return RETRY_OWNERSHIP
    if now-last_attempt < policy.interval_s:
        return RETRY_RATE
    if unanswered >= policy.max_unanswered:
        return RETRY_UNANSWERED
    if stop and faulted and fault_retries >= policy.max_fault_retries:
        return RETRY_EXHAUSTED
    return ''


def _alarm_list(data, key):
    """The alarm names under ``key``: [] when absent or None, None when malformed (fail closed)."""
    value = data.get(key) if isinstance(data, dict) else None
    if value is None:
        return []
    if not isinstance(value, list) or not all(isinstance(v, str) for v in value):
        return None
    return sorted(value)


class SupervisorMonitor:
    """Liveness of the watchdog supervisor from its status topic (published >= 1 Hz)."""

    def __init__(self, timeout_s, start, heartbeat_window_s=0.):
        if isinstance(timeout_s, bool) or not isinstance(timeout_s, (int, float)) \
                or not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError('watchdog.supervisor_timeout_s must be finite and positive')
        if isinstance(heartbeat_window_s, bool) or not isinstance(heartbeat_window_s, (int, float)) \
                or not math.isfinite(heartbeat_window_s) or heartbeat_window_s < 0:
            raise ValueError('watchdog.supervisor_heartbeat_window_s must be finite and >= 0')
        self.timeout_s = float(timeout_s)
        self.start = start
        self.last_rx = None
        self.last = None
        self.malformed = 0
        # Y2 (ARCH_C.md): the supervisor's fast heartbeat; 0 = not used (earlier behaviour).
        self.heartbeat_window_s = float(heartbeat_window_s)
        self.hb = None
        self.hb_rx = None
        self.hb_malformed = 0
        self.hb_regressions = 0

    def receive(self, now, text):
        try:
            data = json.loads(text)
        except (TypeError, ValueError):
            data = None
        if not isinstance(data, dict) or 'alarm' not in data:
            self.malformed += 1
            return
        self.last, self.last_rx = data, now

    def receive_heartbeat(self, now, text):
        """Y2: a supervisor heartbeat {seq, pid, alarm, stop_path_ready}. A sequence that does not
        increase within the same supervisor process is ignored (no replayed or duplicated sample
        can refresh it)."""
        try:
            data = json.loads(text)
        except (TypeError, ValueError):
            data = None
        if not isinstance(data, dict) or not isinstance(data.get('seq'), int) or 'alarm' not in data:
            self.hb_malformed += 1
            return
        if self.hb is not None and data.get('pid') == self.hb.get('pid') and data['seq'] <= self.hb['seq']:
            self.hb_regressions += 1
            return
        self.hb, self.hb_rx = data, now

    def heartbeat_fresh(self, now):
        """Y2 rule: a fresh fast heartbeat, without alarm, reporting its stop path ready."""
        if self.heartbeat_window_s <= 0:
            return True
        return (self.hb_rx is not None and now-self.hb_rx <= self.heartbeat_window_s
                and self.hb.get('alarm') is not True and self.hb.get('stop_path_ready') is True)

    def alive(self, now):
        return self.last_rx is not None and now-self.last_rx <= self.timeout_s

    def fault(self, now):
        """A supervisor fault name, or ''."""
        if self.last_rx is None:
            return SUPERVISOR_NOT_SEEN if now-self.start > self.timeout_s else ''
        if not self.alive(now):
            return SUPERVISOR_LOST
        if self.last.get('alarm') is True:
            return SUPERVISOR_ALARM
        return ''

    def release_block(self, now):
        """Why the supervisor does not allow a release now ('' = it does). V3 (XM1 2026-12-29, all profiles):
        the coordinator released while the supervisor had the operator alarm h2_speed_lock latched, because only
        the watchdog latch (``alarm``) was checked. A release now also needs, from the supervisor's status, no
        latch reason and an EMPTY ``operator_alarms`` list (its own latched alarms, its H2 lock, the node alarms
        it echoes), and the same from its fast heartbeat when that carries ``operator_alarms``. A malformed
        ``operator_alarms`` (not a list) blocks too. Stale or missing status blocks (``alive``)."""
        if self.last_rx is None:
            return 'supervisor status not seen'
        if not self.alive(now):
            return f'supervisor status stale ({now-self.last_rx:.1f} s > {self.timeout_s:g} s)'
        if self.last.get('alarm') is True:
            return 'supervisor watchdog latched' + (f': {self.last.get("latch_reason")}'
                                                     if self.last.get('latch_reason') else '')
        if self.last.get('latch_reason'):
            return f'supervisor latch reason set: {self.last.get("latch_reason")}'
        names = _alarm_list(self.last, 'operator_alarms')
        if names is None:
            return 'supervisor operator_alarms malformed'
        if names:
            return 'supervisor operator alarms: ' + ', '.join(names)
        if self.heartbeat_window_s > 0:
            if not self.heartbeat_fresh(now):
                return 'supervisor heartbeat stale, alarmed or stop path not ready (Y2)'
            names = _alarm_list(self.hb, 'operator_alarms')
            if names is None:
                return 'supervisor heartbeat operator_alarms malformed'
            if names:
                return 'supervisor heartbeat operator alarms: ' + ', '.join(names)
        return ''

    def usable_for_release(self, now):
        """A stop is released only while a live supervisor without alarm watches; with Y2 also only
        while its fast heartbeat is fresh (window ~ one heartbeat period). V3: and with no latch reason
        and no operator alarm on the supervisor (``release_block``)."""
        return not self.release_block(now)

    def heartbeat_fault(self, now):
        """Y2 condition fault name, or ''."""
        return '' if self.heartbeat_fresh(now) else SUPERVISOR_HEARTBEAT_STALE

    def status(self, now):
        return dict(alive=self.alive(now), age_s=None if self.last_rx is None else round(now-self.last_rx, 3),
                    alarm=None if self.last is None else self.last.get('alarm'),
                    level=None if self.last is None else self.last.get('level'),
                    stop_wanted=None if self.last is None else self.last.get('stop_wanted'),
                    node_state=None if self.last is None else self.last.get('node_state'),
                    malformed=self.malformed, timeout_s=self.timeout_s,
                    heartbeat=None if self.heartbeat_window_s <= 0 else dict(
                        window_s=self.heartbeat_window_s, fresh=self.heartbeat_fresh(now),
                        age_s=None if self.hb_rx is None else round(now-self.hb_rx, 3),
                        seq=None if self.hb is None else self.hb.get('seq'),
                        stop_path_ready=None if self.hb is None else self.hb.get('stop_path_ready'),
                        malformed=self.hb_malformed, regressions=self.hb_regressions))


def condition_faults(*, stop_wanted, service_ready, supervisor_fault, watchdog_in_gate, own_hold,
                     autonomous, watchdog_enabled):
    """Current-condition faults (see module docstring), in a fixed order."""
    out = []
    if stop_wanted and not service_ready:
        out.append(STOP_SERVICE_UNAVAILABLE)
    if watchdog_enabled and supervisor_fault:
        out.append(supervisor_fault)
    if watchdog_in_gate:
        out.append(WATCHDOG_STOP_IN_GATE)
    if own_hold and not autonomous:
        out.append(OWN_STOP_WITHOUT_AUTONOMY)
    return out
