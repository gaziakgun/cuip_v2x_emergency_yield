"""Architecture C safety functions for the vehicle_hil_stop_only profile (pure; no ROS imports).

EXPERIMENTAL (branch feature/arch-c-native). REQUIRES VEHICLE TEAM REVIEW — not deployable until
approved (vehicle_hil_approval.py). Every function here is OFF unless its parameter enables
it; only config/vehicle_hil_stop_only.yaml enables them, so every existing profile keeps its
behaviour.

* ``Arming``: the operator explicitly arms the coordinator for a limited window. Unarmed, it sends
  no set_stop (``dispatch_block``) and reports the heartbeat mode ``inhibited``, so the supervisor
  never adds a watchdog stop for an unarmed encounter either.
* ``H2Lock``: stationary-test lock. A safety lock blocks STARTING new behaviour and never an action
  that makes the vehicle safer: while the ego speed exceeds ``h2.max_speed_mps`` (or is unknown) a
  new stop and every release are blocked (``block``), protective stops are sent anyway
  (``protective``), and in both cases a latched operator alarm ``h2_speed_lock`` is raised.
* ``DbwInterlock`` (2026-12-19, XM1_DBW_FINDINGS.md; same principle as the H2 lock): the DBW must be verified
  disabled on all three Raptor reports (brake, accelerator pedal, steering: ``enabled`` false, no fault flag,
  each report at most ``dbw_report_max_age_s`` old). Otherwise arming is refused, and while armed a new stop
  and every release are blocked (``block``), protective stops are sent anyway (``protective``), and a latched
  operator alarm ``dbw_not_disabled`` is raised (test card A11: abort, press B). It never disarms and never
  removes a stop: the operator and the safety driver recover. ``/vehicle/status/control_mode`` is not used (D13).
  H2b (``dbw_interlock.require`` = ``enabled``, profile vehicle_hil_h2b only): the DBW must instead be verified
  ENABLED on all three reports to arm. While armed, a DBW the safety driver disabled (takeover, B) blocks new
  stops and releases WITHOUT an alarm (the expected end of a run; our stop stays); a fault, a stale or missing
  report latches the alarm ``dbw_fault_or_unknown`` (protective stops still go out). The operator reset (R1)
  needs the DBW verified DISABLED in both modes.
* ``ContextAlarm`` (Y6): a latched, operator-acknowledged alarm when localization, trajectory or
  route, once fresh, becomes stale (``context_lost_<kind>``). It does not command a stop: without
  context the coordinator cannot decide a yield, so the alarm tells the operator (and the test
  card's abort rule) that the system can no longer yield. While latched, no release is allowed.

An encounter armed in time keeps its protective stop retries after the window expires
(``encounter_armed``); a release always needs a currently armed window.
"""
import math

ARMING_MAX_WINDOW_S = 900.
H2_MAX_SPEED_LIMIT_MPS = .5          # the H2 (stationary) lock may not be set above this on a vehicle
H2B_MAX_SPEED_LIMIT_MPS = 3.5        # the H2b (creep-speed) lock may not be set above this on a vehicle
CONTEXT_KINDS = ('localization', 'trajectory', 'route')
H2_SPEED_LOCK = 'h2_speed_lock'
CONTEXT_LOST = {kind: 'context_lost_'+kind for kind in CONTEXT_KINDS}
DBW_NOT_DISABLED = 'dbw_not_disabled'
DBW_FAULT = 'dbw_fault_or_unknown'   # H2b: the DBW report faulted, went stale or missing while armed
OPERATOR_ALARMS = (H2_SPEED_LOCK,) + tuple(CONTEXT_LOST.values()) + (DBW_NOT_DISABLED, DBW_FAULT)

# Raptor DBW reports (raptor_dbw_msgs): report key -> (message type name, fault flags in that message).
DBW_NAMESPACE = '/raptor_dbw_interface'
DBW_REPORTS = dict(brake=('BrakeReport', ('fault_brake_system',)),
                   accelerator_pedal=('AcceleratorPedalReport', ('fault_accel_pedal_system', 'fault_ch1', 'fault_ch2')),
                   steering=('SteeringReport', ('fault_steering_system',)))
DBW_REPORT_MAX_AGE_S = 'dbw_report_max_age_s'
DBW_REPORT_MAX_AGE_LIMIT_S = 1.0     # the vehicle profile may not accept older reports than this
DBW_DISABLED, DBW_ENABLED, DBW_UNKNOWN = 'DBW DISABLED', 'DBW ENABLED OR FAULT: ABORT (A11)', 'DBW UNKNOWN: do not arm (P4)'
# H2b: what the DBW must be for arming (dbw_interlock.require) and whether arming needs AUTONOMOUS.
DBW_REQUIRE = 'dbw_interlock.require'
DBW_REQUIRE_DISABLED, DBW_REQUIRE_ENABLED = 'disabled', 'enabled'
ARMING_REQUIRE_AUTONOMOUS = 'arming.require_autonomous'
# H2b verdicts; every one starts with 'H2b' (the station and the observer show the H2b banner from it).
H2B_ENABLED, H2B_TAKEOVER = 'H2b DBW ENABLED: vehicle moving', 'H2b DBW DISABLED: driver took over'
H2B_FAULT, H2B_UNKNOWN = 'H2b DBW FAULT: ABORT (B)', 'H2b DBW UNKNOWN: do not arm / ABORT (B)'
H2B_RESET_REFUSAL = 'take over (B) and disengage first'

DISARM_AFTER_RELEASE = 'arming.disarm_after_release'
SIMULATION_MODE = 'simulation.planning_simulator'
CONTEXT_ONLY_WHILE_ARMED = 'context_alarm.only_while_armed'
H3_MAX_SPEED_LIMIT_MPS = 7.0         # the H3 (in-lane yield at 6 m/s) lock may not be set above this on a vehicle

HIL_TRIGGER_WITHOUT_AUTONOMOUS = 'hil_trigger_without_autonomous'
HIL_INTEGRATION_NOTE = 'HIL integration mode: AUTONOMOUS not required; no physical effect only while the DBW is not enabled'


def hil_integration_trigger(enabled, armed, autonomous, station, reserved_station):
    """May an encounter START without AUTONOMOUS? Only with the profile flag, an open arming window and the
    reserved synthetic station deciding; never needed (False) when AUTONOMOUS anyway. Pure."""
    return bool(enabled is True and armed and not autonomous and station is not None and station == reserved_station)


# Declared by the yield node and by the supervisor (both read what applies to them).
DEFAULTS = {'arming.enabled': False, 'arming.window_s': 300.,
            'h2.max_speed_mps': 0., 'h2.bench_override': False, 'h2.speed_timeout_s': 1.,
            'context_alarm.enabled': False,
            # H2 software-integration mode (decision 2026-12-19, B-A option 1): an ARMED encounter from the reserved
            # synthetic station may trigger the stop without AUTONOMOUS. Default false; only vehicle_hil_stop_only
            # sets it, any other profile refuses to start with it (deployment.py). Release rules are unchanged.
            HIL_TRIGGER_WITHOUT_AUTONOMOUS: False,
            # DBW interlock (decision 2026-12-19): default off; only vehicle_hil_stop_only enables it.
            'dbw_interlock.enabled': False, 'dbw_interlock.namespace': DBW_NAMESPACE, DBW_REPORT_MAX_AGE_S: .5,
            # H2b (vehicle_hil_h2b only; deployment.py refuses them anywhere else): DBW must be ENABLED to arm, and
            # Autoware AUTONOMOUS.
            DBW_REQUIRE: DBW_REQUIRE_DISABLED, ARMING_REQUIRE_AUTONOMOUS: False,
            # H3 / PULLOVER (vehicle_hil_h3, vehicle_hil_pullover only; deployment.py requires them true there and
            # false everywhere else): after OUR automatic release is observed in the gate, close the arming window
            # (the encounter is complete), and latch Y6 context alarms only while armed. Together they keep the end
            # of the route (context_lost_route at ARRIVED, seen on XM1 2026-12-29) from latching an alarm after a
            # completed run.
            DISARM_AFTER_RELEASE: False, CONTEXT_ONLY_WHILE_ARMED: False,
            # Not-approved planning-simulator mode of H3 / PULLOVER (deployment.simulation_isolation_refusal): the
            # launch sets it with simulation:=true; refused in approved mode and in every other profile. The node
            # then also requires the planning simulator in the graph (pullover_node.simulation_attested) for every
            # route / engage request.
            SIMULATION_MODE: False}


def _positive(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError(name+' must be finite and positive')
    return float(value)


class Arming:
    """Operator arming window (seconds, monotonic clock)."""

    def __init__(self, window_s):
        self.window_s = _positive(window_s, 'arming.window_s')
        if self.window_s > ARMING_MAX_WINDOW_S:
            raise ValueError(f'arming.window_s must be <= {ARMING_MAX_WINDOW_S:g} s')
        self.until = None
        self.armed_at = None
        self.count = 0
        self.last_refusal = ''
        self.last_disarm = ''

    def arm(self, now, refusal=''):
        """(success, message). ``refusal``: why the preconditions fail ('' = they hold)."""
        if refusal:
            self.last_refusal = refusal
            return False, 'arming refused: '+refusal
        self.armed_at, self.until = now, now+self.window_s
        self.count += 1
        self.last_refusal = ''
        return True, f'armed for {self.window_s:g} s (until monotonic {self.until:.1f})'

    def disarm(self, reason):
        was = self.until is not None
        self.until = None
        self.last_disarm = reason
        return was

    def armed(self, now):
        if self.until is not None and now > self.until:
            self.until = None
            self.last_disarm = 'arming window expired'
        return self.until is not None

    def status(self, now):
        armed = self.armed(now)
        return dict(armed=armed, remaining_s=round(self.until-now, 1) if armed else 0.,
                    window_s=self.window_s, arm_count=self.count, last_refusal=self.last_refusal or None,
                    last_disarm=self.last_disarm or None)


class H2Lock:
    """Stationary-test speed lock with a latched operator alarm."""

    def __init__(self, max_speed_mps, speed_timeout_s=1.):
        self.max_speed_mps = _positive(max_speed_mps, 'h2.max_speed_mps')
        self.speed_timeout_s = _positive(speed_timeout_s, 'h2.speed_timeout_s')
        self.speed = None
        self.speed_time = None
        self.latched = None          # dict(since, detail) once the speed exceeded the limit

    def observe(self, now, speed):
        if speed is not None and math.isfinite(speed):
            self.speed, self.speed_time = abs(speed), now

    def block(self, now, latch=True):
        """Why NEW behaviour must not start now ('' = the lock allows it): the speed is unknown or above the
        limit. Latches the alarm (both cases) unless ``latch`` is False (status and precondition queries never
        latch). Principle (2026-12-19): the lock blocks starting new behaviour; it never blocks an action that
        makes the vehicle safer (see protective())."""
        if self.speed is None or self.speed_time is None or now-self.speed_time > self.speed_timeout_s:
            detail = 'ego speed unknown (localization stale)'
        elif self.speed > self.max_speed_mps:
            detail = f'ego speed {self.speed:.2f} m/s > h2.max_speed_mps {self.max_speed_mps:g}'
        else:
            return ''
        if latch and self.latched is None:
            self.latched = dict(since=round(now, 3), detail=detail)
        return detail

    def protective(self, now):
        """A protective stop (reasserting an existing stop, or the supervisor stopping on a fault) is NEVER
        blocked. If the lock condition holds, the alarm is latched and the reason returned (the test card's
        abort rule then applies: unexpected motion or lost speed -> abort, the safety driver takes control)."""
        why = self.block(now, latch=False)
        if why and self.latched is None:
            self.latched = dict(since=round(now, 3), detail='protective stop sent while '+why)
        return why

    def acknowledge(self, now):
        """Operator acknowledgment: clears the alarm only while the speed is known and within the limit."""
        why = self.block(now, latch=False)
        if why:
            return False, 'h2 lock still active: '+why
        self.latched = None
        return True, ''

    def status(self, now):
        return dict(max_speed_mps=self.max_speed_mps, speed_mps=None if self.speed is None else round(self.speed, 3),
                    blocking=self.block(now, latch=False) or None, alarm=self.latched)


class DbwInterlock:
    """The DBW must be verified disabled (three Raptor reports), or in H2b (``require`` 'enabled') verified
    enabled to arm. Monotonic clock. No ROS."""

    def __init__(self, max_age_s, available=True, require=DBW_REQUIRE_DISABLED):
        self.max_age_s = _positive(max_age_s, DBW_REPORT_MAX_AGE_S)
        if require not in (DBW_REQUIRE_DISABLED, DBW_REQUIRE_ENABLED):
            raise ValueError(f'{DBW_REQUIRE} must be {DBW_REQUIRE_DISABLED!r} or {DBW_REQUIRE_ENABLED!r}')
        self.require = require
        self.available = available   # False: raptor_dbw_msgs not importable -> never verified (fail closed)
        self.reports = {}            # key -> dict(enabled, faults, t)
        self.latched = None          # dict(since, detail)

    @property
    def h2b(self):
        return self.require == DBW_REQUIRE_ENABLED

    @property
    def alarm_name(self):
        return DBW_FAULT if self.h2b else DBW_NOT_DISABLED

    def observe(self, key, msg, now):
        faults = [f for f in DBW_REPORTS[key][1] if bool(getattr(msg, f, False))]
        self.reports[key] = dict(enabled=bool(getattr(msg, 'enabled', False)), faults=faults, t=now)

    def problems(self, now):
        """Every reason the DBW is not verified disabled (empty = verified disabled)."""
        if not self.available:
            return ['raptor_dbw_msgs not installed']
        out = []
        for key in DBW_REPORTS:
            r = self.reports.get(key)
            if r is None:
                out.append(f'{key} report missing')
                continue
            if r['enabled']:
                out.append(f'{key} ENABLED')
            if r['faults']:
                out.append(f'{key} fault '+','.join(r['faults']))
            if now-r['t'] > self.max_age_s:
                out.append(f'{key} report {now-r["t"]:.2f} s old > {DBW_REPORT_MAX_AGE_S} {self.max_age_s:g}')
        return out

    def enabled_problems(self, now):
        """H2b: every reason the DBW is not verified ENABLED (empty = all three enabled, fault-free, fresh)."""
        if not self.available:
            return ['raptor_dbw_msgs not installed']
        out = []
        for key in DBW_REPORTS:
            r = self.reports.get(key)
            if r is None:
                out.append(f'{key} report missing')
                continue
            if not r['enabled']:
                out.append(f'{key} not enabled')
            if r['faults']:
                out.append(f'{key} fault '+','.join(r['faults']))
            if now-r['t'] > self.max_age_s:
                out.append(f'{key} report {now-r["t"]:.2f} s old > {DBW_REPORT_MAX_AGE_S} {self.max_age_s:g}')
        return out

    def state(self, now):
        """'enabled' | 'disabled' (all three, fault-free, fresh) | 'takeover' (fault-free and fresh, some disabled:
        a disengagement in progress) | 'fault' (any fault flag) | 'unknown' (missing, stale or not installed)."""
        if not self.available or any(self.reports.get(k) is None for k in DBW_REPORTS):
            return 'unknown'
        reports = [self.reports[k] for k in DBW_REPORTS]
        if any(r['faults'] for r in reports):
            return 'fault'
        if any(now-r['t'] > self.max_age_s for r in reports):
            return 'unknown'
        enabled = [r['enabled'] for r in reports]
        return 'enabled' if all(enabled) else 'disabled' if not any(enabled) else 'takeover'

    def arm_problem(self, now):
        """Why arming is refused by the DBW ('' = it allows arming). Never latches."""
        if self.h2b:
            return '; '.join(self.enabled_problems(now))
        return self.block(now, latch=False)

    def release_problem(self, now):
        """Why the operator reset (R1) is refused by the DBW: in both modes it needs the DBW verified DISABLED."""
        return '; '.join(self.problems(now))

    def verdict(self, now):
        if self.h2b:
            return dict(enabled=H2B_ENABLED, disabled=H2B_TAKEOVER, takeover=H2B_TAKEOVER, fault=H2B_FAULT,
                        unknown=H2B_UNKNOWN)[self.state(now)]
        problems = self.problems(now)
        if not problems:
            return DBW_DISABLED
        if any(r['enabled'] or r['faults'] for r in self.reports.values()):
            return DBW_ENABLED
        return DBW_UNKNOWN

    def block(self, now, latch=True):
        """Why NEW behaviour (arming, a new stop, a release) must not start ('' = DBW verified disabled).
        Latches the alarm unless ``latch`` is False (status and arming-precondition queries never latch).
        H2b: '' while verified enabled; a takeover blocks without an alarm; a fault or an unknown state latches."""
        if self.h2b:
            state = self.state(now)
            if state == 'enabled':
                return ''
            if state in ('disabled', 'takeover'):
                return 'DBW disabled by the safety driver (takeover): ' + '; '.join(self.enabled_problems(now))
            detail = '; '.join(self.enabled_problems(now))
            if latch and self.latched is None:
                self.latched = dict(since=round(now, 3), detail=detail)
            return detail
        problems = self.problems(now)
        if not problems:
            return ''
        detail = '; '.join(problems)
        if latch and self.latched is None:
            self.latched = dict(since=round(now, 3), detail=detail)
        return detail

    def protective(self, now):
        """A protective stop is NEVER blocked; the alarm latches if the DBW is not verified disabled
        (H2b: if it is faulted or unknown; enabled and a takeover are expected while moving)."""
        why = self.block(now, latch=False)
        if self.h2b and self.state(now) in ('enabled', 'disabled', 'takeover'):
            return ''
        if why and self.latched is None:
            self.latched = dict(since=round(now, 3), detail='protective stop sent while '+why)
        return why

    def acknowledge(self, now):
        """Clears the alarm only while the DBW is verified disabled again (after B). H2b: while it is fault-free
        and fresh again (enabled, disabled or a takeover)."""
        if self.h2b:
            if self.state(now) in ('fault', 'unknown'):
                return False, 'DBW faulted or unknown: ' + '; '.join(self.enabled_problems(now))
            self.latched = None
            return True, ''
        why = self.block(now, latch=False)
        if why:
            return False, 'DBW not verified disabled: '+why
        self.latched = None
        return True, ''

    def status(self, now):
        return dict(verdict=self.verdict(now), blocking=self.block(now, latch=False) or None, alarm=self.latched,
                    max_age_s=self.max_age_s, require=self.require,
                    reports={k: None if r is None else dict(enabled=r['enabled'], faults=r['faults'],
                                                            age_s=round(now-r['t'], 2))
                             for k, r in ((k, self.reports.get(k)) for k in DBW_REPORTS)})


class ContextAlarm:
    """Y6: latched alarm when a context input that was fresh becomes stale."""

    def __init__(self):
        self.seen = {kind: False for kind in CONTEXT_KINDS}
        self.fresh = {kind: False for kind in CONTEXT_KINDS}
        self.latched = {}            # alarm name -> dict(since, detail)

    def update(self, now, fresh, latch=True):
        """``fresh``: kind -> bool for this tick. Returns the alarm names newly latched. ``latch`` False
        (context_alarm.only_while_armed, unarmed): freshness is still tracked, nothing latches."""
        new = []
        for kind in CONTEXT_KINDS:
            ok = bool(fresh.get(kind))
            if ok:
                self.seen[kind] = True
            elif latch and self.seen[kind] and self.fresh[kind] and CONTEXT_LOST[kind] not in self.latched:
                self.latched[CONTEXT_LOST[kind]] = dict(since=round(now, 3), detail=f'{kind} was fresh and is now stale')
                new.append(CONTEXT_LOST[kind])
            self.fresh[kind] = ok
        return new

    def all_fresh(self):
        return all(self.fresh.values())

    def acknowledge(self):
        """Operator acknowledgment: clears the latched alarms only while every input is fresh."""
        stale = [kind for kind in CONTEXT_KINDS if not self.fresh[kind]]
        if stale:
            return False, 'context still stale: '+', '.join(stale)
        self.latched.clear()
        return True, ''

    def status(self):
        return dict(fresh=dict(self.fresh), seen=dict(self.seen), alarms=dict(self.latched))


def periodic_due(now, last, period, tick):
    """Whether a periodic message is due on a timer of ``tick`` seconds. Half a tick of tolerance keeps the
    effective period at ``period`` despite timer jitter (without it, a 0.1 s heartbeat on a 0.05 s timer often
    slipped to 0.15 s: 7.9 Hz measured on the bench, 2026-12-19)."""
    return now-last >= period-tick/2.


def dispatch_block(*, stop, armed, encounter_armed, h2_block, dbw_block=''):
    """Why set_stop(``stop``) must not be sent ('' = it may).
    - A stop of an encounter that already placed its stop (``encounter_armed``) is protective: it is never
      blocked, neither by the H2 lock, the DBW interlock nor an expired arming window (the caller raises the
      alarms).
    - A NEW stop and every release start new behaviour: blocked by the H2 lock and by the DBW interlock, and
      they need an open window."""
    if stop and encounter_armed:
        return ''
    if h2_block:
        return 'H2 lock: '+h2_block
    if dbw_block:
        return 'DBW interlock: '+dbw_block
    if armed:
        return ''
    return 'not armed (operator arming window closed)'
