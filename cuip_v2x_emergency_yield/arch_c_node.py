"""Architecture C additions to the yield node (ARCH_C.md). EXPERIMENTAL, branch feature/arch-c-native.

REQUIRES VEHICLE TEAM REVIEW — not deployable until approved. Everything here is inactive unless the
profile enables it (arming.enabled, h2.max_speed_mps > 0, context_alarm.enabled, dbw_interlock.enabled,
watchdog.supervisor_heartbeat_window_s > 0); only config/vehicle_hil_stop_only.yaml does.

DBW interlock (dbw_interlock.enabled): the coordinator SUBSCRIBES (best effort, depth 1; it publishes nothing
there) to the three Raptor reports {brake,accelerator_pedal,steering}_report under dbw_interlock.namespace.
Arming is refused unless the DBW is verified disabled; while armed, a DBW that becomes enabled, faulted or
unknown blocks new stops and releases (never a protective stop) and latches the alarm dbw_not_disabled. It
never disarms and never removes a stop.

H2b (vehicle_hil_h2b: dbw_interlock.require 'enabled', arming.require_autonomous true): arming needs the DBW
verified ENABLED on all three reports, Autoware AUTONOMOUS and the ego speed known and within h2.max_speed_mps
(3.5 m/s). While armed, a takeover (DBW disabled) blocks new stops and releases without an alarm, our stop stays;
a fault or an unknown DBW state latches dbw_fault_or_unknown (protective stops still go out). The operator reset
(prepare_reset, R1) needs the DBW verified DISABLED on all three reports AND Autoware NOT in AUTONOMOUS.

H3 / PULLOVER (vehicle_hil_h3, vehicle_hil_pullover; deployment.py requires these flags there and nowhere else):
  arming.disarm_after_release  after OUR automatic release of an armed encounter is observed in the gate, the
                               arming window closes ('automatic release: encounter complete'); with native
                               pull-over only once the native lifecycle is no longer active (its return needs
                               the window for the ENGAGE request). A new stop of the same encounter cancels it.
  context_alarm.only_while_armed  Y6 latches only while armed (window or armed encounter); unarmed, freshness is
                               still tracked (arming is refused while a context input is stale).
  Together they keep the end of the route (ARRIVED: context_lost_route, XM1 2026-12-29) from latching after a
  completed run.
PULLOVER only: every native ROUTE / ENGAGE request (pull-over route, return route, clear / set route, engage) is
also gated here (``arch_c_route_block``): it needs an open arming window, no H2 lock block, no DBW interlock block,
a supervisor that allows a release (V3 rule) and no latched alarm. A refused request is recorded as suppressed:
the native lifecycle then falls back (in-lane stop) or holds; protective stops are never gated by it. While the
native lifecycle owns a manoeuvre, the Y6 route input is judged by the lifecycle's own route verification (the
pull-over and the return change the route on purpose; ARRIVED in the refuge is expected).

Operator services (std_srvs/Trigger), created only with arming enabled:
  /v2x/emergency_yield/arm                 open the arming window (preconditions below)
  /v2x/emergency_yield/disarm              close it (an armed encounter keeps its stop)
  /v2x/emergency_yield/acknowledge_alarms  clear latched Y6 / H2 alarms once their conditions are clear
"""
import math
import time

from . import hil_safety as hs
from . import stop_supervision as ss
from .deployment import HIL_STATION_ID
from .heartbeat import INHIBITED


class ArchCNodeMixin:
    def setup_arch_c(self):
        p = self.p
        self.arming = hs.Arming(p['arming.window_s']) if p['arming.enabled'] else None
        self.h2 = hs.H2Lock(p['h2.max_speed_mps'], p['h2.speed_timeout_s']) if p['h2.max_speed_mps'] > 0 else None
        self.context_alarm = hs.ContextAlarm() if p['context_alarm.enabled'] else None
        self.dbw = None
        if p.get('dbw_interlock.enabled', False) is True:
            self.setup_dbw_interlock(p.get('dbw_interlock.namespace', hs.DBW_NAMESPACE), p[hs.DBW_REPORT_MAX_AGE_S],
                                     p.get(hs.DBW_REQUIRE, hs.DBW_REQUIRE_DISABLED))
        self.encounter_armed = False
        self.disarm_after_release = p.get(hs.DISARM_AFTER_RELEASE, False) is True
        self.context_only_while_armed = p.get(hs.CONTEXT_ONLY_WHILE_ARMED, False) is True
        self.disarm_pending = False
        self.last_auto_disarm = None
        self.route_block_last = ''
        self.arch_c_events = []
        self.hil_integration_logged = False
        if p.get(hs.HIL_TRIGGER_WITHOUT_AUTONOMOUS, False) is True:
            self.get_logger().warn(hs.HIL_INTEGRATION_NOTE+': an ARMED encounter from the reserved station 0xF0000001 '
                                   'may trigger the stop while Autoware is not in AUTONOMOUS; release rules unchanged')
        if self.arming is not None or self.h2 is not None or getattr(self, 'dbw', None) is not None:
            self.adapter.dispatch_gate = self.arch_c_dispatch_block
        if self.arming is not None:
            from std_srvs.srv import Trigger
            self.arm_service = self.create_service(Trigger, '/v2x/emergency_yield/arm', self.on_arm)
            self.disarm_service = self.create_service(Trigger, '/v2x/emergency_yield/disarm', self.on_disarm)
            self.ack_alarm_service = self.create_service(Trigger, '/v2x/emergency_yield/acknowledge_alarms',
                                                         self.on_acknowledge_alarms)

    def setup_dbw_interlock(self, namespace, max_age_s, require=hs.DBW_REQUIRE_DISABLED):
        """Subscriptions only. Without raptor_dbw_msgs the interlock stays unverified (arming always refused)."""
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        try:
            from raptor_dbw_msgs import msg as raptor
        except ImportError:
            raptor = None
        self.dbw = hs.DbwInterlock(max_age_s, available=raptor is not None, require=require)
        self.dbw_alarm_logged = False
        if raptor is None:
            self.get_logger().error('DBW interlock: raptor_dbw_msgs not installed; arming will always be refused')
            return
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        base = namespace.rstrip('/')
        for key, (name, _) in hs.DBW_REPORTS.items():
            self.create_subscription(getattr(raptor, name), f'{base}/{key}_report',
                                     lambda m, key=key: self.dbw.observe(key, m, time.monotonic()), qos)
        self.get_logger().warn(f'DBW interlock on: {base}/{{brake,accelerator_pedal,steering}}_report, '
                               f'max age {max_age_s:g} s (subscribe only)'
                               + ('; H2b: arming needs the DBW ENABLED and AUTONOMOUS' if self.dbw.h2b else ''))

    @property
    def arch_c_enabled(self):
        return (self.arming is not None or self.h2 is not None or self.context_alarm is not None
                or getattr(self, 'dbw', None) is not None)

    # ------------------------------------------------------------ inputs per tick
    def context_freshness(self, now):
        """Y6 inputs: localization, trajectory and route, each judged on its own."""
        localization = self.fresh(self.ego, self.ego_receipt, now)
        trajectory = bool(localization and self.fresh(self.trajectory, self.trajectory_receipt, now))
        from autoware_adapi_v1_msgs.msg import RouteState
        route = bool(self.route is not None and self.route.header.frame_id == 'map' and self.route.segments
                     and self.route_state is not None and self.route_state.state == RouteState.SET)
        if not route and self.native_owns_route():
            # PULLOVER: the lifecycle changes the route on purpose and verifies it itself every tick.
            route = bool(self.route_state is not None and self.route_state.state in
                         (RouteState.SET, RouteState.ARRIVED, RouteState.CHANGING, RouteState.UNSET))
        return dict(localization=localization, trajectory=trajectory, route=route)

    def native_owns_route(self):
        native = getattr(self, 'native', None)
        return bool(native is not None and self.arming is not None and native.policy.owns_maneuver)

    def native_active(self):
        native = getattr(self, 'native', None)
        return bool(native is not None and native.policy.active)

    def arch_c_tick(self, now):
        """Called every tick before the policy step: speed for the H2 lock, Y6 latching."""
        mono = time.monotonic()
        fresh = self.context_freshness(now) if (self.context_alarm is not None or self.h2 is not None) else {}
        if self.h2 is not None and fresh.get('localization'):
            v = self.ego.twist.twist.linear
            self.h2.observe(mono, math.hypot(v.x, v.y))
        if self.h2 is not None and self.arming_active(mono):
            self.h2.block(mono)      # latches the alarm while armed: overspeed or unknown speed (abort rule)
        if getattr(self, 'dbw', None) is not None and self.arming_active(mono):
            was = self.dbw.latched
            why = self.dbw.block(mono)   # latches while armed: DBW enabled, faulted or unknown (abort rule A11)
            if why and was is None and self.dbw.latched is not None:
                self.get_logger().error(f'ALARM {self.dbw.alarm_name}: {why}. A11: abort, safety driver presses B; '
                                        'no new stop or release is sent, protective stops still are; still armed')
        if self.context_alarm is not None:
            latch = self.arming_active(mono) if getattr(self, 'context_only_while_armed', False) else True
            for name in self.context_alarm.update(mono, fresh, latch=latch):
                self.get_logger().error(f'ALARM {name}: the coordinator can no longer decide a yield; '
                                        'operator: abort per the test card, then acknowledge_alarms')
        if self.adapter.released:
            if self.encounter_armed and getattr(self, 'disarm_after_release', False) and self.arming is not None:
                self.disarm_pending = True
            self.encounter_armed = False
        if getattr(self, 'disarm_pending', False) and not self.native_active():
            self.disarm_pending = False
            was = self.arming.disarm('automatic release: encounter complete')
            self.last_auto_disarm = dict(t=round(mono, 3), was_armed=bool(was))
            self.get_logger().warn('automatic release observed: encounter complete; arming window closed'
                                   + ('' if was else ' (was already closed)'))

    def arch_c_route_block(self, kind):
        """PULLOVER: why the native ROUTE / ENGAGE request ``kind`` must not be sent ('' = it may)."""
        mono = time.monotonic()
        why = []
        armed = self.arming.armed(mono) if self.arming is not None else True
        if not armed:
            why.append('not armed (operator arming window closed)')
        if self.h2 is not None:
            h2 = self.h2.block(mono, latch=armed)
            if h2:
                why.append('H2 lock: ' + h2)
        if getattr(self, 'dbw', None) is not None:
            dbw = self.dbw.block(mono, latch=armed)
            if dbw:
                why.append('DBW interlock: ' + dbw)
        if self.p['watchdog.enabled']:
            sup = self.supervisor.release_block(mono)
            if sup:
                why.append(sup)
        if self.arch_c_alarms():
            why.append('latched alarms: ' + ', '.join(self.arch_c_alarms()))
        text = '; '.join(why)
        if text and text != getattr(self, 'route_block_last', ''):
            self.get_logger().error(f'native {kind} request refused by the Arch C gate: {text}')
        self.route_block_last = text
        return text

    def hil_integration_active(self, autonomous):
        """H2 integration mode (hil_safety.hil_integration_trigger): may an encounter start without AUTONOMOUS now?"""
        enabled = self.p.get(hs.HIL_TRIGGER_WITHOUT_AUTONOMOUS, False)
        if enabled is not True:
            return False
        station = self.focus_station if getattr(self, 'ev_enabled', False) else self.p.get('station_id')
        armed = bool(self.arming is not None and self.arming.armed(time.monotonic()))
        active = hs.hil_integration_trigger(enabled, armed, autonomous, station, HIL_STATION_ID)
        if active and not self.policy.active and not getattr(self, 'hil_integration_logged', False):
            self.hil_integration_logged = True
            self.get_logger().warn(hs.HIL_INTEGRATION_NOTE+' (armed encounter from the reserved station 0xF0000001)')
        if self.policy.active is False and not active:
            self.hil_integration_logged = False
        return active

    def hil_integration_status(self):
        enabled = self.p.get(hs.HIL_TRIGGER_WITHOUT_AUTONOMOUS, False) is True
        if not enabled:
            return None
        autonomous = self.autonomous()
        return dict(enabled=True, autonomous=autonomous, note=None if autonomous else hs.HIL_INTEGRATION_NOTE)

    def arming_active(self, mono):
        return bool(self.arming is not None and (self.arming.armed(mono) or self.encounter_armed))

    def arch_c_dispatch_block(self, stop):
        mono = time.monotonic()
        armed = self.arming.armed(mono) if self.arming else True
        protective = bool(stop and self.encounter_armed)
        h2, dbw = '', ''
        if getattr(self, 'dbw', None) is not None:
            if protective:
                lock = self.dbw.protective(mono)
                if lock:
                    self.get_logger().error(f'DBW ALARM: protective stop sent while {lock}; A11 applies')
            else:
                dbw = self.dbw.block(mono, latch=armed)
        if self.h2 is not None:
            if protective:
                # Reasserting a stop already placed: never blocked; alarm if the lock condition holds.
                lock = self.h2.protective(mono)
                if lock:
                    self.get_logger().error(f'H2 ALARM: protective stop sent while {lock}; abort per the test card')
            else:
                # New behaviour (a new stop or a release): blocked; the alarm latches only if the request
                # would otherwise have been sent (armed).
                h2 = self.h2.block(mono, latch=armed)
        why = hs.dispatch_block(stop=stop, armed=armed, encounter_armed=self.encounter_armed, h2_block=h2,
                                dbw_block=dbw)
        if not why and stop and self.arming is not None:
            self.encounter_armed = True
            self.disarm_pending = False         # a new stop: the encounter is not complete
        return why

    # ------------------------------------------------------------ decisions
    def arch_c_alarms(self):
        names = []
        if self.context_alarm is not None:
            names += sorted(self.context_alarm.latched)
        if self.h2 is not None and self.h2.latched is not None:
            names.append(hs.H2_SPEED_LOCK)
        if getattr(self, 'dbw', None) is not None and self.dbw.latched is not None:
            names.append(self.dbw.alarm_name)
        return names

    def arch_c_release_ok(self):
        """No release while a latched Y6 / H2 alarm is unacknowledged."""
        return not self.arch_c_alarms()

    def arch_c_faults(self, mono):
        """Extra fault names for the status, the fault topic and the heartbeat."""
        out = list(self.arch_c_alarms())
        if self.supervisor.heartbeat_window_s > 0 and self.p['watchdog.enabled']:
            fault = self.supervisor.heartbeat_fault(mono)
            if fault:
                out.append(fault)
        return out

    def arch_c_mode(self, mode):
        """Heartbeat mode: unarmed, the node protects nothing (the supervisor adds no stop)."""
        if self.arming is not None and not self.arming_active(time.monotonic()) and not self.adapter.own_hold:
            return INHIBITED
        return mode

    def arch_c_heartbeat_extra(self):
        if not self.arch_c_enabled and not self.p['watchdog.alarm_on_stop_faults']:
            return None
        mono = time.monotonic()
        stop_faults = sorted(self.adapter.faults) + [f for f in self.faults if f == ss.STOP_SERVICE_UNAVAILABLE]
        return dict(stop_faults=stop_faults, alarms=self.arch_c_alarms(),
                    armed=bool(self.arming and self.arming.armed(mono)), encounter_armed=self.encounter_armed)

    def arch_c_status(self):
        if not self.arch_c_enabled:
            return None
        mono = time.monotonic()
        return dict(profile_note='EXPERIMENTAL; REQUIRES VEHICLE TEAM REVIEW — not deployable until approved',
                    arming=self.arming.status(mono) if self.arming else None, encounter_armed=self.encounter_armed,
                    h2=self.h2.status(mono) if self.h2 else None,
                    context=self.context_alarm.status() if self.context_alarm else None,
                    alarms=self.arch_c_alarms(), dispatch_blocked=self.adapter.dispatch_blocked or None,
                    supervisor_heartbeat_fresh=self.supervisor.heartbeat_fresh(mono),
                    supervisor_release_block=(self.supervisor.release_block(mono) or None)
                    if self.p['watchdog.enabled'] else None,
                    auto_disarm=dict(enabled=True, pending=self.disarm_pending, last=self.last_auto_disarm)
                    if getattr(self, 'disarm_after_release', False) else None,
                    native_route_block=(getattr(self, 'route_block_last', '') or None)
                    if getattr(self, 'native', None) else None,
                    dbw=self.dbw.status(mono) if getattr(self, 'dbw', None) is not None else None,
                    integration=self.hil_integration_status())

    # ------------------------------------------------------------ operator services
    def dbw_release_refusal(self):
        """R1 (prepare_reset) removes a stop: refused while the DBW is not verified disabled (A11). The stop
        stays (safe). Recovery when the state stays unknown: H2_TEST_CARD.md §5, 'DBW state permanently unknown'."""
        if getattr(self, 'dbw', None) is None:
            return ''
        why = self.dbw.release_problem(time.monotonic())
        if self.dbw.h2b or self.p.get(hs.ARMING_REQUIRE_AUTONOMOUS, False) is True:
            # H2b: R1 needs the DBW verified DISABLED on all three reports AND Autoware not AUTONOMOUS.
            parts = (['DBW not verified disabled: ' + why] if why else []) + (
                ['Autoware still AUTONOMOUS'] if self.autonomous() else [])
            return ('release refused: ' + hs.H2B_RESET_REFUSAL + ': ' + '; '.join(parts)) if parts else ''
        return ('release refused: DBW not verified disabled: ' + why
                + ' (press B; restore the Raptor reports; ack; then R1)') if why else ''

    def arm_refusal(self, mono):
        why = []
        if self.actions_inhibited:
            why.append('actions inhibited (operator reset prepared)')
        if self.faults:
            why.append('faults present: '+', '.join(self.faults))
        if self.arch_c_alarms():
            why.append('latched alarms: '+', '.join(self.arch_c_alarms()))
        if self.context_alarm is not None and not self.context_alarm.all_fresh():
            why.append('context not fresh: '+', '.join(k for k, v in self.context_alarm.fresh.items() if not v))
        h2 = self.h2.block(mono, latch=False) if self.h2 is not None else ''
        if h2:
            why.append('H2 lock: '+h2)
        dbw = self.dbw.arm_problem(mono) if getattr(self, 'dbw', None) is not None else ''
        if dbw:
            why.append(('DBW not verified enabled (H2b): ' if self.dbw.h2b else 'DBW not verified disabled: ')+dbw)
        if self.p.get(hs.ARMING_REQUIRE_AUTONOMOUS, False) is True and not self.autonomous():
            why.append('Autoware not AUTONOMOUS (H2b arms only while Autoware drives)')
        if self.p['watchdog.enabled'] and not self.supervisor.usable_for_release(mono):
            why.append('supervisor not usable: ' + self.supervisor.release_block(mono))
        if self.adapter.outcome_unknown:
            why.append('a stop outcome is unknown')
        return '; '.join(why)

    def on_arm(self, request, response):
        mono = time.monotonic()
        response.success, response.message = self.arming.arm(mono, self.arm_refusal(mono))
        # One call site per severity: rclpy raises 'Logger severity cannot be changed between calls' if a single
        # call site logs with different severities (a refused, then an accepted arm crashed the node on the bench).
        if response.success:
            self.get_logger().warn('arm: '+response.message)
        else:
            self.get_logger().error('arm: '+response.message)
        return response

    def on_disarm(self, request, response):
        was = self.arming.disarm('operator disarm')
        response.success = True
        response.message = ('disarmed' if was else 'was not armed') + (
            '; the armed encounter keeps its stop' if self.encounter_armed else '')
        self.get_logger().warn('disarm: '+response.message)
        return response

    def on_acknowledge_alarms(self, request, response):
        mono = time.monotonic()
        notes, ok = [], True
        if self.context_alarm is not None and self.context_alarm.latched:
            done, why = self.context_alarm.acknowledge()
            ok &= done
            notes.append('context alarms cleared' if done else why)
        if self.h2 is not None and self.h2.latched is not None:
            done, why = self.h2.acknowledge(mono)
            ok &= done
            notes.append('H2 alarm cleared' if done else why)
        if getattr(self, 'dbw', None) is not None and self.dbw.latched is not None:
            done, why = self.dbw.acknowledge(mono)
            ok &= done
            notes.append('DBW alarm cleared' if done else why)
        response.success = ok
        response.message = '; '.join(notes) or 'no latched alarm'
        if ok:                                       # one call site per severity (see on_arm)
            self.get_logger().warn('acknowledge_alarms: '+response.message)
        else:
            self.get_logger().error('acknowledge_alarms: '+response.message)
        return response
