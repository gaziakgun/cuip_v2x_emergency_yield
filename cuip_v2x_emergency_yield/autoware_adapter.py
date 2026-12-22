"""Single asynchronous writer to Autoware's per-source moderate-stop service.

Three separate pieces of evidence are kept apart (HIL_VALIDATION.md, "Stop acknowledgment"):

1. **Service response**: the gate answered ``set_stop``. Autoware's
   ``moderate_stop_interface`` stores the flag for the source and always answers success,
   so a response proves only that the request arrived.
2. **Ownership acknowledgment**: ``/control/vehicle_cmd_gate/is_stopped`` lists (stop) or no
   longer lists (release) this source in a message newer than the request. The gate publishes
   ``is_stopped`` only when its stop map changes, so a request that does not change the map (a
   stop for a source the gate already lists, e.g. after a coordinator restart) gets no new
   message: after a successful response, the latest observed state already matching the request
   also confirms ownership (``ownership_basis``).
3. **Standstill**: measured by the caller from localization (yield_decision.py); never
   inferred from 1 or 2.

Both 1 and 2 have deadlines (``StopAckConfig``). A missed deadline, a transport exception or
an invalid response is never taken as proof that the vehicle stopped or that a stop was
released. It latches an acknowledgment fault. While any fault is latched:

* a further *stop* request is still allowed (the gate's per-source flag is idempotent, and
  stopping is the safe direction);
* a *release* is refused for the rest of this process (``hold_confirmed`` is false); only
  the operator recovery ends it (DEPLOYMENT.md, "Operator actions and recovery").

A response that arrives after its deadline is recorded (``late_responses``) and never trusted.

When a new request may be sent is ``stop_supervision.RetryPolicy`` (finding F5): never while a
response or an ownership acknowledgment is outstanding (a retry must not restart a deadline), at
most once per second, at most two requests without a response, and after a latched fault a
bounded number of protective stop retries.
"""
from collections import deque
from dataclasses import dataclass
import math
import threading
import time
from tier4_control_msgs.srv import SetStop

# Latched acknowledgment faults (status ``stop_acknowledgment.faults``, ``/v2x/emergency_yield/faults``);
# shared with the watchdog supervisor.
from .stop_supervision import (RELEASE_OWNERSHIP_TIMEOUT, RELEASE_RESPONSE_TIMEOUT, RETRY_PENDING,
                               RETRY_POLICY, STOP_OUTCOME_UNKNOWN, STOP_OWNERSHIP_TIMEOUT, STOP_RESPONSE_TIMEOUT,
                               retry_block)


@dataclass(frozen=True)
class StopAckConfig:
    # A service response later than this is uncertain (the request may or may not apply).
    response_timeout_s: float = 1.
    # After a successful response, is_stopped must show the requested ownership within this.
    ownership_timeout_s: float = 1.

    def __post_init__(self):
        for name in ('response_timeout_s', 'ownership_timeout_s'):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) \
                    or not 0. < value <= 10.:
                raise ValueError(f'stop_ack.{name} must be in (0, 10] s')


class AutowareAdapter:
    def __init__(self, node, service, source, authority=None, config=StopAckConfig(), retry=RETRY_POLICY):
        # The node passes its ActionAuthority: without the stop grant the client is an
        # inert stand-in (action_authority.py). None: direct construction in unit tests.
        if authority is None:
            self.client = node.create_client(SetStop, service)
        else:
            from .action_authority import STOP, create_client
            self.client = create_client(node, authority, STOP, SetStop, service)
        self.config = config
        self.retry = retry
        self.retry_blocked = ''           # why the last wanted request was not sent ('' = sent / none)
        # Architecture C (ARCH_C.md): optional callable(stop) -> reason; a non-empty reason means
        # nothing is sent (arming window, H2 lock). None: no gate (every other profile).
        self.dispatch_gate = None
        self.dispatch_blocked = ''
        self.fault_retries = 0            # stop requests sent while a fault is latched, since gate evidence
        self.dispatch_count = 0
        self.last_dispatch = None
        self.source = source
        self.future = None
        self.command_state = None
        self.own_hold = False
        self.other_sources = []
        self.seen_status = False
        self.last_attempt = -float('inf')
        self.error = ''
        self.last_request = None
        self.last_response = None
        self.outcome_unknown = False
        self.status_version = 0
        self.request_status_version = 0
        # Acknowledgment evidence (see module docstring).
        self.request_time = None
        self.response_time = None
        self.response_state = 'none'      # none|pending|success|rejected|timeout|invalid|exception|refused
        self.ownership_state = 'none'     # none|awaiting|confirmed|timeout|not_applicable
        self.ownership_time = None
        self.ownership_basis = None       # is_stopped_after_request | unchanged_gate_state
        self.uncertain_request = None     # dict(stop, cause, time) of the request whose outcome is unknown
        self.faults = {}                  # name -> dict(since, detail); latched for this process
        self.late_responses = deque(maxlen=5)
        self._timed_out = {}              # id(future) -> (stop, request_time, future); the reference keeps the id unique
        self._lock = threading.RLock()

    # ------------------------------------------------------------------ evidence
    @property
    def unanswered_requests(self):
        """Requests still without any response (current plus timed-out ones)."""
        return int(self.future is not None) + len(self._timed_out)

    @property
    def ack_fault(self):
        return bool(self.faults)

    @property
    def hold_confirmed(self):
        return (self.seen_status and self.own_hold and self.command_state is True
                and self.future is None and not self.outcome_unknown and not self.faults)

    @property
    def released(self):
        # Observed in the gate after the request; a timeout never counts as a release.
        return (self.seen_status and not self.own_hold and self.command_state is False
                and self.future is None and not self.outcome_unknown
                and self.status_version > self.request_status_version)

    @property
    def release_path_ready(self):
        # Keep readiness while the one authorized release is pending/being observed.
        return (self.seen_status and not self.outcome_unknown and not self.faults and
                (self.hold_confirmed or self.last_request is not None
                 and self.last_request['stop'] is False
                 and (self.future is not None or self.command_state is False)))

    def _fault(self, name, detail, now):
        if name not in self.faults:
            self.faults[name] = dict(since=round(now, 3), detail=str(detail)[:200])
        self.error = f'{name}: {detail}'

    def _confirmed(self, now, basis):
        self.ownership_state, self.ownership_time, self.ownership_basis = 'confirmed', now, basis
        self.fault_retries = 0            # new gate evidence re-arms the retry budget

    def invalidate_status(self):
        with self._lock:
            self.seen_status = False
            self.command_state = None

    def observe(self, msg):
        with self._lock:
            sources = list(msg.requested_sources)
            if bool(sources) != msg.data or len(sources) != len(set(sources)):
                self.invalidate_status()
                self.error = 'inconsistent stop ownership status'
                return
            # The last trusted observation, kept across invalidate_status(): a gate restart is
            # usually seen first as a publisher change, then as an empty map from the new gate.
            held = self.own_hold
            self.seen_status = True
            self.status_version += 1
            self.own_hold = self.source in sources
            self.other_sources = [s for s in sources if s != self.source]
            if held and not self.own_hold:
                self.fault_retries = 0    # the gate dropped the source (e.g. restarted): new evidence
            if (self.ownership_state == 'awaiting' and self.last_request is not None
                    and self.status_version > self.request_status_version
                    and self.own_hold is self.last_request['stop']):
                self._confirmed(time.monotonic(), 'is_stopped_after_request')

    def poll(self, now=None):
        """Apply the response and ownership deadlines. Called every tick and before a request."""
        with self._lock:
            now = time.monotonic() if now is None else now
            if self.future is not None and getattr(self.future, 'refused', False):
                # Authority stand-in: nothing was sent (the violation is counted there).
                self.future = None
                self.response_state = 'refused'
                self.ownership_state = 'not_applicable'
                return
            if self.future is not None and self.request_time is not None \
                    and now-self.request_time > self.config.response_timeout_s:
                stop = self.last_request['stop']
                self._timed_out[id(self.future)] = (stop, self.request_time, self.future)
                self.future = None
                self.command_state = None
                self.outcome_unknown = True
                self.response_state = 'timeout'
                self.ownership_state = 'not_applicable' if self.ownership_state == 'awaiting' else self.ownership_state
                self.uncertain_request = dict(stop=stop, cause='response timeout', time=round(now, 3))
                self._fault(STOP_RESPONSE_TIMEOUT if stop else RELEASE_RESPONSE_TIMEOUT,
                            f'no set_stop response within {self.config.response_timeout_s:g} s; the request may '
                            'or may not have been applied', now)
            if (self.ownership_state == 'awaiting' and self.response_state == 'success'
                    and self.response_time is not None
                    and now-self.response_time > self.config.ownership_timeout_s):
                stop = self.last_request['stop']
                self.ownership_state = 'timeout'
                self._fault(STOP_OWNERSHIP_TIMEOUT if stop else RELEASE_OWNERSHIP_TIMEOUT,
                            ('is_stopped does not list' if stop else 'is_stopped still lists') +
                            f' {self.source} {self.config.ownership_timeout_s:g} s after a successful response', now)

    # ------------------------------------------------------------------ commands
    def request(self, stop):
        with self._lock:
            now = time.monotonic()
            self.poll(now)
            if self.future is not None:
                self.retry_blocked = RETRY_PENDING
                return
            if not stop and (self.outcome_unknown or self.faults):
                # Never release an uncertain or unconfirmed stop automatically.
                self.error = ('release refused: ' + ', '.join(sorted(self.faults) or ['stop outcome unknown'])
                              + '; operator recovery required')
                return
            if not stop and (not self.hold_confirmed or self.other_sources):
                return
            if self.command_state is stop and self.seen_status and self.own_hold is stop:
                self.retry_blocked = ''
                return
            # F5: deadlines before retries (poll above), and no retry while a response or an
            # ownership acknowledgment is outstanding, so a retry never restarts a deadline.
            awaiting = (self.last_request['stop'] if self.ownership_state == 'awaiting'
                        and self.response_state == 'success' and self.last_request is not None else None)
            self.retry_blocked = retry_block(
                self.retry, now=now, stop=stop, pending=self.future is not None, last_attempt=self.last_attempt,
                awaiting_ownership=awaiting, unanswered=self.unanswered_requests,
                faulted=bool(self.faults or self.outcome_unknown), fault_retries=self.fault_retries)
            if self.retry_blocked:
                return
            if not self.client.service_is_ready():
                self.error = 'moderate-stop service unavailable'
                return
            if self.dispatch_gate is not None:
                self.dispatch_blocked = self.dispatch_gate(stop) or ''
                if self.dispatch_blocked:
                    self.retry_blocked = 'dispatch gate: '+self.dispatch_blocked
                    return
            req = SetStop.Request()
            req.stop, req.request_source = stop, self.source
            self.last_attempt = now
            self.last_request = dict(stop=stop, request_source=self.source)
            self.last_response = None
            self.command_state = None
            self.request_status_version = self.status_version
            self.request_time, self.response_time, self.ownership_time = now, None, None
            self.ownership_basis = None
            self.response_state, self.ownership_state = 'pending', 'awaiting'
            if stop and (self.faults or self.outcome_unknown):
                self.fault_retries += 1
            try:
                self.future = self.client.call_async(req)
                self.future.add_done_callback(lambda future: self._done(future, stop))
                if not getattr(self.future, 'refused', False):
                    self.dispatch_count += 1
                    self.last_dispatch = 'request_stop' if stop else 'release_stop'
                else:
                    self.poll(now)
            except Exception as exc:
                # A transport exception does not establish whether the server applied it.
                self.future = None
                self.outcome_unknown = True
                self.response_state = 'exception'
                self.ownership_state = 'not_applicable'
                self.uncertain_request = dict(stop=stop, cause='transport exception', time=round(now, 3))
                self._fault(STOP_OUTCOME_UNKNOWN, 'stop service outcome unknown: '+str(exc), now)

    def _done(self, future, stop):
        with self._lock:
            now = time.monotonic()
            if future is not self.future:
                late = self._timed_out.pop(id(future), None)
                if late is not None:
                    # Recorded for the operator; never trusted (the outcome stays unknown).
                    try:
                        result = future.result()
                        detail = dict(success=result.status.success, message=result.status.message)
                    except Exception as exc:  # noqa: BLE001 - recording only
                        detail = dict(error=str(exc))
                    self.late_responses.append(dict(stop=late[0], latency_s=round(now-late[1], 3), **detail))
                return
            try:
                result = future.result()
                if type(result.status.success) is not bool:
                    raise ValueError('invalid stop response success flag')
                self.last_response = dict(success=result.status.success,
                                          message=result.status.message, stop=stop)
                self.response_time = now
                if result.status.success:
                    self.command_state = stop
                    self.response_state = 'success'
                    if (self.ownership_state == 'awaiting' and self.seen_status
                            and self.own_hold is stop):
                        # The map did not change (publish-on-change gate): no new message comes.
                        self._confirmed(now, 'unchanged_gate_state')
                    if not self.faults and not self.outcome_unknown:
                        self.error = ''
                else:
                    # Definitive: the gate did not take it (never seen with the Autoware gate,
                    # which always answers success). Retried like an unanswered state.
                    self.command_state = None
                    self.response_state = 'rejected'
                    self.ownership_state = 'not_applicable'
                    self.error = 'Autoware rejected stop request: '+result.status.message
            except Exception as exc:
                self.command_state = None
                self.outcome_unknown = True
                self.response_state = 'invalid'
                self.ownership_state = 'not_applicable'
                self.uncertain_request = dict(stop=stop, cause='invalid response', time=round(now, 3))
                self._fault(STOP_OUTCOME_UNKNOWN, 'stop service outcome unknown: '+str(exc), now)
            finally:
                self.future = None

    # ------------------------------------------------------------------ status
    def ack_status(self, now=None):
        """Status ``stop_acknowledgment`` (standstill is added by the node)."""
        with self._lock:
            now = time.monotonic() if now is None else now
            age = lambda t: None if t is None else round(now-t, 3)
            latency = lambda t: (None if t is None or self.request_time is None
                                 else round(t-self.request_time, 3))
            return dict(
                response_timeout_s=self.config.response_timeout_s,
                ownership_timeout_s=self.config.ownership_timeout_s,
                request=self.last_request, request_age_s=age(self.request_time),
                response_state=self.response_state, response_latency_s=latency(self.response_time),
                ownership_state=self.ownership_state, ownership_latency_s=latency(self.ownership_time),
                ownership_basis=self.ownership_basis,
                own_source_in_gate=self.own_hold if self.seen_status else None,
                other_sources=list(self.other_sources) if self.seen_status else None,
                hold_confirmed=self.hold_confirmed, outcome_unknown=self.outcome_unknown,
                uncertain_request=self.uncertain_request,
                faults=[dict(name=k, **v) for k, v in sorted(self.faults.items())],
                automatic_release_blocked=bool(self.faults or self.outcome_unknown),
                unanswered_requests=self.unanswered_requests,
                late_responses=list(self.late_responses),
                retry_blocked=self.retry_blocked or None, fault_retries=self.fault_retries,
                dispatch_blocked=self.dispatch_blocked or None,
                max_fault_retries=self.retry.max_fault_retries)
