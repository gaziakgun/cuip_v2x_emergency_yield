"""HIL test station: the operator tool AND the synthetic-ambulance injector, in ONE process (ARCH_C.md,
PARTICIPANTS_DOMAIN5.md). EXPERIMENTAL. REQUIRES VEHICLE TEAM REVIEW — not deployable until approved.

One DDS participant. Reads commands, one per line, on stdin; writes one JSON result per command on stdout.

  status                              coordinator / supervisor / gate summary
  arm | disarm | ack                  /v2x/emergency_yield/arm, /disarm, /acknowledge_alarms
  confirm                             /v2x/emergency_yield/confirm_resume (operator-confirmed release)
  reset --confirm-scene-clear         R1: prepare_reset, supervisor reset, own-source releases (reset_stop logic);
                                      refused unless the station sees DBW DISABLED on all three reports
  inject start LAT LON HEADING_DEG SPEED_MPS [DURATION_S]
                                      start a test: create the /v2x_hil BSM publisher and send the synthetic
                                      station 0xF0000001 at 10 Hz, dead-reckoned from the start point
  inject speed SPEED_MPS              change the synthetic speed (0 = parked)
  inject pause | resume               stop / restart sending (the publisher stays; loss-of-input tests)
  inject stop                         end the test: stop sending and DESTROY the publisher
  quit

The injector publishes ONLY /v2x_hil/observations/bsm, ONLY for the reserved station, ONLY between
"inject start" and "inject stop" (or DURATION_S, at most MAX_TEST_S). It refuses to start if any other
publisher exists on that topic. It never touches operational /v2x topics.

DBW monitor (XM1_DBW_FINDINGS.md §4, test card P4/A11): the station SUBSCRIBES (best effort, nothing is
published) to the three Raptor reports {brake,accelerator_pedal,steering}_report under --dbw-namespace
(default /raptor_dbw_interface) and shows each report's `enabled` flag and fault flags. "DBW DISABLED" needs all
three reports fresh (<= 0.5 s, the coordinator's default dbw_report_max_age_s) with enabled false and no fault;
/vehicle/status/control_mode is deliberately not used (D13). The station's view is for display; the
enforcement is the COORDINATOR's DBW interlock (arming refused, new stops blocked: hil_safety.DbwInterlock),
whose verdict and the last arming refusal the station also shows. Without raptor_dbw_msgs: UNKNOWN.

--status-socket PATH: a read-only status stream (JSON lines, 2 Hz) for an observer GUI; anything a client
sends is ignored. The GUI therefore needs no DDS participant of its own.

The temporary set_stop client used by "reset" exists only during that explicit operator command
(reset_stop.py), as before.
"""
import argparse
import json
import math
import os
import queue
import socket
import sys
import threading
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .deployment import HIL_STATION_ID, HIL_TOPIC_PREFIX, VEHICLE_HIL_REVIEW_NOTE
from .reset_stop import SOURCE, WATCHDOG_SOURCE, StopReset
from . import status_split
from .hil_safety import DBW_DISABLED, DBW_ENABLED, DBW_NAMESPACE, DBW_REPORTS, DBW_UNKNOWN  # noqa: F401

BSM_TOPIC = HIL_TOPIC_PREFIX + 'observations/bsm'
STATION_HEX = '%08X' % HIL_STATION_ID
MAX_TEST_S = 600.
RATE_HZ = 10.
EARTH_R = 6378137.
SERVICES = dict(arm='/v2x/emergency_yield/arm', disarm='/v2x/emergency_yield/disarm',
                ack='/v2x/emergency_yield/acknowledge_alarms', confirm='/v2x/emergency_yield/confirm_resume')


def ack_message(coordinator_message, supervisor_status):
    """Reply text of the station's ``ack`` (H2 session finding F2(d), 2026-12-22). ``ack`` calls only the
    coordinator's acknowledge_alarms; the supervisor's latch and operator alarms are NOT cleared by it (only the
    supervisor's reset, which R1 runs), so the reply also reports them from the latest supervisor status."""
    s = supervisor_status or {}
    if not s:
        sup = 'no supervisor status received'
    else:
        latch = s.get('latch_reason') if s.get('alarm') else None
        alarms = list(s.get('operator_alarms') or [])
        if latch or alarms:
            sup = ('latch ' + (repr(latch) if latch else 'none') + ', operator alarms ' + str(alarms)
                   + ' (not cleared by ack; cleared by R1 reset --confirm-scene-clear)')
        else:
            sup = 'no latch, no operator alarms'
    return f'coordinator: {coordinator_message}; supervisor: {sup}'


def bsm_json(count, lat, lon, speed_mps, heading_deg, utc):
    """J2735-shaped BSM JSON as the coordinator's HIL input reads it (same shape as the bench harness)."""
    core = dict(msgCnt=count % 128, id=STATION_HEX, secMark=int((utc % 60.) * 1000.) % 60000,
                lat=int(round(lat * 1e7)), long=int(round(lon * 1e7)), elev=0,
                speed=int(round(max(0., speed_mps) / .02)), heading=int(round((heading_deg % 360.) / .0125)) % 28800)
    va = dict(sspRights=0, sirenUse='inUse', lightsUse='inUse', multi='unavailable', responseType='emergency')
    body = {'coreData': core, 'partII': [{'partII-Id': 1, 'partII-Value':
                                          ['SpecialVehicleExtensions', {'vehicleAlerts': va}]}]}
    return json.dumps({'messageId': 20, 'value': ['BasicSafetyMessage', body]})


def advance(lat, lon, heading_deg, distance_m):
    """Small-distance dead reckoning (local tangent plane); heading clockwise from north."""
    h = math.radians(heading_deg)
    dn, de = distance_m * math.cos(h), distance_m * math.sin(h)
    return lat + math.degrees(dn / EARTH_R), lon + math.degrees(de / (EARTH_R * math.cos(math.radians(lat))))


class Injector:
    """Pure state of one synthetic test (no ROS)."""

    def __init__(self):
        self.test = None

    def start(self, now, lat, lon, heading_deg, speed_mps, duration_s=MAX_TEST_S):
        for name, v in (('lat', lat), ('lon', lon), ('heading', heading_deg), ('speed', speed_mps),
                        ('duration', duration_s)):
            if not math.isfinite(v):
                raise ValueError(name+' must be finite')
        if not -90 <= lat <= 90 or not -180 <= lon <= 180 or speed_mps < 0 or not 0 < duration_s <= MAX_TEST_S:
            raise ValueError(f'invalid start (speed >= 0, 0 < duration <= {MAX_TEST_S:g} s)')
        if self.test is not None:
            raise ValueError('a test is already running: inject stop first')
        self.test = dict(lat=lat, lon=lon, heading=heading_deg, speed=speed_mps, t=now, until=now+duration_s,
                         sending=True, count=0, started=now)

    def step(self, now):
        """Advance; returns (lat, lon, speed, heading, count) to send now, or None."""
        t = self.test
        if t is None:
            return None
        if now >= t['until']:
            self.test = None
            return 'expired'
        t['lat'], t['lon'] = advance(t['lat'], t['lon'], t['heading'], t['speed']*(now-t['t']))
        t['t'] = now
        if not t['sending']:
            return None
        t['count'] += 1
        return t['lat'], t['lon'], t['speed'], t['heading'], t['count']

    def status(self, now):
        t = self.test
        if t is None:
            return dict(active=False)
        return dict(active=True, sending=t['sending'], lat=round(t['lat'], 7), lon=round(t['lon'], 7),
                    speed_mps=t['speed'], heading_deg=t['heading'], sent=t['count'],
                    remaining_s=round(t['until']-now, 1))


NODE_NAME = 'cuip_emergency_yield_hil_test_station'

DBW_FRESH_S = .5                    # = hil_safety.DEFAULTS[dbw_report_max_age_s]


class DbwMonitor:
    """Pure state of the three Raptor reports (no ROS). Display only."""

    def __init__(self, namespace=DBW_NAMESPACE, available=True, fresh_s=DBW_FRESH_S):
        self.namespace, self.available, self.fresh_s = namespace.rstrip('/'), available, fresh_s
        self.reports = {}
        self.seen_bad = []              # (wall time, report, kind): latched until the station exits

    def topic(self, key):
        return f'{self.namespace}/{key}_report'

    def update(self, key, msg, now, wall=None):
        faults = [f for f in DBW_REPORTS[key][1] if bool(getattr(msg, f, False))]
        enabled = bool(getattr(msg, 'enabled', False))
        self.reports[key] = dict(enabled=enabled, faults=faults, t=now)
        for kind, bad in (('enabled', enabled), ('fault', bool(faults))):
            if bad and not any(r == key and k == kind for _, r, k in self.seen_bad):
                self.seen_bad.append((time.time() if wall is None else wall, key, kind))

    def summary(self, now):
        reports, alarms = {}, []
        for key in DBW_REPORTS:
            r = self.reports.get(key)
            if r is None:
                reports[key] = dict(enabled=None, faults=None, age_s=None)
                alarms.append(f'{key}: no report')
                continue
            age = now - r['t']
            reports[key] = dict(enabled=r['enabled'], faults=r['faults'], age_s=round(age, 2))
            if r['enabled']:
                alarms.append(f'{key}: ENABLED')
            if r['faults']:
                alarms.append(f'{key}: fault ' + ','.join(r['faults']))
            if age > self.fresh_s:
                alarms.append(f'{key}: stale ({age:.1f} s)')
        if any(v['enabled'] or v['faults'] for v in reports.values()):
            verdict = DBW_ENABLED
        elif not alarms:
            verdict = DBW_DISABLED
        else:
            verdict = DBW_UNKNOWN
        return dict(verdict=verdict, disabled=verdict == DBW_DISABLED, alarms=alarms, reports=reports,
                    namespace=self.namespace, msgs_available=self.available,
                    seen_this_session=[dict(t=round(t, 1), report=r, kind=k) for t, r, k in self.seen_bad])


def dbw_message_types():
    """{report key: message class}, or None when raptor_dbw_msgs is not installed (the bench)."""
    try:
        from raptor_dbw_msgs import msg as raptor
    except ImportError:
        return None
    return {key: getattr(raptor, name) for key, (name, _) in DBW_REPORTS.items()}


class Station(StopReset):
    def __init__(self, dbw_namespace=DBW_NAMESPACE):
        super().__init__(NODE_NAME)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.latest = {}
        # Coordinator: the compact status (10 Hz) and, when the bench enables it, the detailed one (status_split.py).
        for key, topic in (('coordinator', '/v2x/emergency_yield/status'),
                           ('coordinator_detail', status_split.DETAIL_TOPIC),
                           ('supervisor', '/v2x/emergency_yield/supervisor/status')):
            self.create_subscription(String, topic, lambda m, key=key: self.on_json(key, m), latched)
        # DBW monitor: subscriptions only (best effort is compatible with Raptor's reliable publishers).
        types = dbw_message_types()
        self.dbw = DbwMonitor(dbw_namespace, available=types is not None)
        for key, cls in (types or {}).items():
            self.create_subscription(cls, self.dbw.topic(key),
                                     lambda m, key=key: self.dbw.update(key, m, time.monotonic()),
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.injector = Injector()
        self.bsm_pub = None
        self.create_timer(1./RATE_HZ, self.on_timer)
        self.events = []

    def on_json(self, key, msg):
        try:
            self.latest[key] = (json.loads(msg.data), time.monotonic())
        except ValueError:
            pass

    # ---------------------------------------------------------------- injector
    def other_bsm_publishers(self):
        return [i.node_name for i in self.get_publishers_info_by_topic(BSM_TOPIC)
                if not (self.bsm_pub is not None and i.node_name == self.get_name())]

    def inject_start(self, lat, lon, heading, speed, duration=MAX_TEST_S):
        others = self.other_bsm_publishers()
        if others:
            raise RuntimeError(f'another publisher on {BSM_TOPIC}: {others}; refused')
        self.injector.start(time.monotonic(), lat, lon, heading, speed, duration)
        self.bsm_pub = self.create_publisher(String, BSM_TOPIC, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        return f'test started: station 0x{STATION_HEX} on {BSM_TOPIC} at {RATE_HZ:g} Hz'

    def inject_stop(self, why='operator'):
        self.injector.test = None
        if self.bsm_pub is not None:
            self.destroy_publisher(self.bsm_pub)
            self.bsm_pub = None
        return f'test ended ({why}); publisher destroyed'

    def on_timer(self):
        out = self.injector.step(time.monotonic())
        if out == 'expired':
            self.inject_stop('duration elapsed')
            self.events.append(dict(t=time.time(), event='test duration elapsed'))
        elif out is not None and self.bsm_pub is not None:
            lat, lon, speed, heading, count = out
            self.bsm_pub.publish(String(data=bsm_json(count, lat, lon, speed, heading, time.time())))

    # ---------------------------------------------------------------- operator
    def trigger(self, name):
        reply = self.call(Trigger, SERVICES[name], Trigger.Request())
        return bool(reply.success), reply.message

    def summary(self):
        now = time.monotonic()
        c, ct = self.latest.get('coordinator', ({}, None))
        d, dt = self.latest.get('coordinator_detail', ({}, None))
        s, st = self.latest.get('supervisor', ({}, None))
        hs = c.get('hil_safety') or {}
        ack = c.get('stop_acknowledgment') or {}
        ctx = hs.get('context') or {}
        stale = ctx.get('stale') if 'stale' in ctx else sorted(k for k, v in (ctx.get('fresh') or {}).items() if not v)
        return dict(label='HIL TEST STATION — '+VEHICLE_HIL_REVIEW_NOTE,
                    coordinator=dict(age_s=None if ct is None else round(now-ct, 2), state=c.get('state'),
                                     reason=c.get('reason'), faults=c.get('faults'), armed=(hs.get('arming') or {}),
                                     encounter_armed=hs.get('encounter_armed'), alarms=hs.get('alarms'),
                                     h2=hs.get('h2'), context_stale=stale,
                                     integration=status_split.expand_integration(
                                         hs.get('integration') if isinstance(hs.get('integration'), str)
                                         else (hs.get('integration') or {}).get('note')),
                                     dispatch_blocked=hs.get('dispatch_blocked'),
                                     decision=c.get('decision'), ownership=ack.get('ownership_state'),
                                     own_source_in_gate=ack.get('own_source_in_gate'),
                                     passed=c.get('ambulance_has_passed'), release_blockers=c.get('release_blockers'),
                                     compact=c.get('schema') == status_split.COMPACT_SCHEMA,
                                     status_truncated=status_split.truncation_note(c),
                                     dbw_interlock=hs.get('dbw'), arm_refusal=(hs.get('arming') or {}).get('last_refusal'),
                                     detail_age_s=None if dt is None else round(now-dt, 1),
                                     detail_tracks=None if dt is None else (d.get('ev_classifier') or {}).get('track_count')),
                    supervisor=dict(age_s=None if st is None else round(now-st, 2), node_state=s.get('node_state'),
                                    alarm=s.get('alarm'), latch_reason=s.get('latch_reason'),
                                    operator_alarms=s.get('operator_alarms')),
                    dbw=self.dbw.summary(now),
                    gate_sources=None if self.state is None else list(self.state.requested_sources),
                    injector=self.injector.status(now))

    def command(self, line):
        words = line.split()
        if not words:
            return None
        cmd, args = words[0], words[1:]
        if cmd == 'status':
            return dict(ok=True, status=self.summary())
        if cmd in SERVICES:
            ok, msg = self.trigger(cmd)
            if cmd == 'ack':
                msg = ack_message(msg, self.latest.get('supervisor', ({}, None))[0])
            return dict(ok=ok, message=msg)
        if cmd == 'reset':
            if '--confirm-scene-clear' not in args:
                return dict(ok=False, message='reset needs --confirm-scene-clear (operator confirms the scene is clear)')
            dbw = self.dbw.summary(time.monotonic())
            if not dbw['disabled']:
                # R1 removes our stops: never while the DBW is enabled or unknown (card A11 / §5). This also
                # covers a coordinator that is down (run_reset would then skip prepare_reset).
                return dict(ok=False, message='reset refused: DBW not verified disabled on all three reports ('
                            + ', '.join(dbw['alarms']) + '); press B, restore the Raptor reports, ack, then R1')
            if self.injector.test is not None:
                self.inject_stop('reset')
            self.run_reset()
            return dict(ok=True, message='R1 done; coordinator left inhibited until restarted',
                        gate_sources=list(self.state.requested_sources))
        if cmd == 'inject':
            sub = args[0] if args else ''
            if sub == 'start':
                values = [float(a) for a in args[1:]]
                if len(values) not in (4, 5):
                    raise ValueError('inject start LAT LON HEADING_DEG SPEED_MPS [DURATION_S]')
                return dict(ok=True, message=self.inject_start(*values))
            if sub == 'stop':
                return dict(ok=True, message=self.inject_stop())
            if self.injector.test is None:
                return dict(ok=False, message='no test running')
            if sub == 'speed':
                self.injector.step(time.monotonic())
                speed = float(args[1])
                if not math.isfinite(speed) or speed < 0:
                    raise ValueError('speed must be finite and >= 0')
                self.injector.test['speed'] = speed
                return dict(ok=True, message=f'speed {speed:g} m/s')
            if sub in ('pause', 'resume'):
                self.injector.test['sending'] = sub == 'resume'
                return dict(ok=True, message=sub+'d')
            raise ValueError('inject start|speed|pause|resume|stop')
        raise ValueError('unknown command '+cmd)

    def run_reset(self):
        """reset_stop.StopReset.run without its final print (the station reports itself)."""
        self.wait(lambda: self.state is not None, 5, 'command-gate stop ownership')
        if self.present('/v2x/emergency_yield/prepare_reset', 'emergency_yield'):
            deadline = time.monotonic()+10
            while True:
                reply = self.call(Trigger, '/v2x/emergency_yield/prepare_reset', Trigger.Request())
                if reply.success:
                    break
                if time.monotonic() > deadline:
                    raise RuntimeError(reply.message)
        from tier4_control_msgs.srv import SetStop
        if self.present('/emergency_yield_supervisor/reset', 'emergency_yield_supervisor'):
            reply = self.call(Trigger, '/emergency_yield_supervisor/reset', Trigger.Request())
            if not reply.success:
                raise RuntimeError('watchdog reset failed: '+reply.message)
        elif WATCHDOG_SOURCE in self.state.requested_sources:
            reply = self.call(SetStop, '/control/vehicle_cmd_gate/set_stop',
                              SetStop.Request(stop=False, request_source=WATCHDOG_SOURCE))
            if not reply.status.success:
                raise RuntimeError(reply.status.message)
        self.wait(lambda: WATCHDOG_SOURCE not in self.state.requested_sources, 5, 'observed watchdog-source removal')
        reply = self.call(SetStop, '/control/vehicle_cmd_gate/set_stop', SetStop.Request(stop=False, request_source=SOURCE))
        if not reply.status.success:
            raise RuntimeError(reply.status.message)
        self.wait(lambda: SOURCE not in self.state.requested_sources, 5, 'observed own-source removal')


class StatusStream:
    """Read-only JSON-lines broadcast on a Unix socket; client input is discarded."""

    def __init__(self, path):
        self.path = path
        if os.path.exists(path):
            os.unlink(path)
        self.server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.server.bind(path)
        os.chmod(path, 0o600)
        self.server.listen(4)
        self.server.setblocking(False)
        self.clients = []

    def broadcast(self, payload):
        try:
            while True:
                conn, _ = self.server.accept()
                conn.setblocking(False)
                conn.shutdown(socket.SHUT_RD)       # observer only: nothing is read from it
                self.clients.append(conn)
        except (BlockingIOError, OSError):
            pass
        data = (json.dumps(payload, default=str)+'\n').encode()
        for conn in list(self.clients):
            try:
                conn.sendall(data)
            except OSError:
                self.clients.remove(conn)
                conn.close()

    def close(self):
        for conn in self.clients:
            conn.close()
        self.server.close()
        if os.path.exists(self.path):
            os.unlink(self.path)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--status-socket', default='')
    parser.add_argument('--dbw-namespace', default=DBW_NAMESPACE,
                        help='namespace of the Raptor {brake,accelerator_pedal,steering}_report topics (subscribe only)')
    o = parser.parse_args(args)
    from .deployment import vehicle_hil_approval_warnings, vehicle_hil_isolation_refusal
    refusal = vehicle_hil_isolation_refusal(os.environ)
    if refusal:
        raise SystemExit(refusal)
    for text in vehicle_hil_approval_warnings(os.environ):
        print('WARNING (approved mode): ' + text, file=sys.stderr, flush=True)
    rclpy.init()
    node = Station(o.dbw_namespace)
    commands = queue.Queue()

    def reader():
        for line in sys.stdin:
            commands.put(line.strip())
        commands.put('quit')
    threading.Thread(target=reader, daemon=True).start()
    stream = StatusStream(o.status_socket) if o.status_socket else None
    print(json.dumps(dict(ok=True, message='station ready; '+VEHICLE_HIL_REVIEW_NOTE)), flush=True)
    next_status = 0.
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=.02)
            if stream is not None and time.monotonic() >= next_status:
                stream.broadcast(node.summary())
                next_status = time.monotonic()+.5
            try:
                line = commands.get_nowait()
            except queue.Empty:
                continue
            if line == 'quit':
                break
            try:
                result = node.command(line)
            except (RuntimeError, ValueError, IndexError) as exc:
                result = dict(ok=False, message=str(exc))
            if result is not None:
                result['command'] = line
                print(json.dumps(result, default=str), flush=True)
    finally:
        node.inject_stop('station exit')
        if stream is not None:
            stream.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
