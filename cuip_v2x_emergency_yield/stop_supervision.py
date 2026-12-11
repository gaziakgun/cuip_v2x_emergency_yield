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


class SupervisorMonitor:
    """Liveness of the watchdog supervisor from its status topic (published >= 1 Hz)."""

    def __init__(self, timeout_s, start):
        if isinstance(timeout_s, bool) or not isinstance(timeout_s, (int, float)) \
                or not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError('watchdog.supervisor_timeout_s must be finite and positive')
        self.timeout_s = float(timeout_s)
        self.start = start
        self.last_rx = None
        self.last = None
        self.malformed = 0

    def receive(self, now, text):
        try:
            data = json.loads(text)
        except (TypeError, ValueError):
            data = None
        if not isinstance(data, dict) or 'alarm' not in data:
            self.malformed += 1
            return
        self.last, self.last_rx = data, now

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

    def usable_for_release(self, now):
        """A stop is released only while a live supervisor without alarm watches."""
        return self.alive(now) and self.last.get('alarm') is not True

    def status(self, now):
        return dict(alive=self.alive(now), age_s=None if self.last_rx is None else round(now-self.last_rx, 3),
                    alarm=None if self.last is None else self.last.get('alarm'),
                    level=None if self.last is None else self.last.get('level'),
                    stop_wanted=None if self.last is None else self.last.get('stop_wanted'),
                    node_state=None if self.last is None else self.last.get('node_state'),
                    malformed=self.malformed, timeout_s=self.timeout_s)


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
