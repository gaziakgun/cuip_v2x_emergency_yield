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
  inject behind DIST SPEED [--lateral M] [--side left|right] [--duration S]
                                      as inject start, from the ego pose (/localization/kinematic_state, refused
                                      if older than 0.5 s): DIST m back along the ego heading and M m to the side
                                      (default 3.5 left), heading = ego heading; default duration
                                      ceil((DIST+40)/(SPEED-ego speed)+10) s, at most MAX_TEST_S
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

--profile vehicle_hil_h3 / vehicle_hil_pullover (H3 / PULLOVER, DBW ENABLED, vehicle moving): the same rules as H2b
(R1 refused unless DBW DISABLED on all three AND Autoware not AUTONOMOUS) with the stage's own banner.

Operator scripts (tools/vehicle, H3_SESSION_COMMANDS.md / PULLOVER_SESSION_COMMANDS.md):
  --command-fifo PATH  also read commands, one per line, from this FIFO (created 0600 if missing; reopened after
                       each writer closes). The scripts send through it (tools/vehicle/s).
  --log PATH           append every result line (and the ready line), prefixed with the UTC time, to this file;
                       the scripts read the results there.
  --simulation         not-approved simulation only (H3 / PULLOVER in the planning simulator): the DDS isolation
                       rule is deployment.simulation_isolation_refusal (any domain but 5, not localhost-only).
                       Refused in approved mode.

--profile vehicle_hil_h2b (H2b, DBW ENABLED, vehicle moving; H2B_SESSION_COMMANDS.md): the station checks the
H2b approval stage, shows the banner "H2b — DBW ENABLED — vehicle moving", and refuses R1 unless it sees the
DBW DISABLED on all three reports AND Autoware not in AUTONOMOUS (/api/operation_mode/state; second layer,
the coordinator refuses prepare_reset likewise). The pose and the map projector (for `inject behind`) and the
operation mode are extra SUBSCRIPTIONS of the same node (no new participant) in both profiles.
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

from .deployment import (HIL_STATION_ID, HIL_TOPIC_PREFIX, VEHICLE_HIL_REVIEW_NOTE, VEHICLE_HIL_PROFILE,
                         VEHICLE_HIL_H2B_PROFILE, VEHICLE_HIL_PROFILES, VEHICLE_HIL_DRIVING_PROFILES,
                         VEHICLE_HIL_STAGES)
from .reset_stop import SOURCE, WATCHDOG_SOURCE, StopReset
from . import status_split
from .hil_safety import DBW_DISABLED, DBW_ENABLED, DBW_NAMESPACE, DBW_REPORTS, DBW_UNKNOWN  # noqa: F401
from .hil_safety import H2B_ENABLED, H2B_TAKEOVER, H2B_FAULT, H2B_UNKNOWN, H2B_RESET_REFUSAL

BSM_TOPIC = HIL_TOPIC_PREFIX + 'observations/bsm'
STATION_HEX = '%08X' % HIL_STATION_ID
MAX_TEST_S = 600.
RATE_HZ = 10.
EARTH_R = 6378137.
POSE_MAX_AGE_S = .5                 # inject behind: the ego pose may be at most this old
BEHIND_LATERAL_M = 3.5              # inject behind: default lateral offset (one lane width, left)
H2B_BANNER = 'H2b — DBW ENABLED — vehicle moving'
H2_BANNER = 'H2 — stationary — DBW must be DISABLED'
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


def behind_offset(x, y, yaw, dist_m, lateral_m=BEHIND_LATERAL_M, side='left'):
    """Map point ``dist_m`` back along the heading ``yaw`` (rad, map frame) and ``lateral_m`` to ``side`` of (x, y).
    Same geometry as h2_tools h2_inject_cmd --mode geometric and the panel generator's straight seeding behind
    (amb_s = ego_s - initial_gap_m), without a lane: the start heading is the ego heading."""
    if side not in ('left', 'right'):
        raise ValueError('--side must be left or right')
    for name, v in (('DIST', dist_m), ('--lateral', lateral_m)):
        if not math.isfinite(v) or v < 0:
            raise ValueError(name + ' must be finite and >= 0')
    sgn = 1. if side == 'left' else -1.
    c, s = math.cos(yaw), math.sin(yaw)
    return x - dist_m * c - sgn * lateral_m * s, y - dist_m * s + sgn * lateral_m * c


def behind_duration(dist_m, speed_mps, ego_speed_mps):
    """Default test duration: the ambulance closes DIST, passes 40 m beyond, plus 10 s; capped at MAX_TEST_S."""
    closing = speed_mps - max(0., ego_speed_mps)
    if not closing > 0:
        raise ValueError(f'SPEED {speed_mps:g} m/s does not exceed the ego speed {ego_speed_mps:.2f} m/s: the '
                         'ambulance would never close; give --duration explicitly')
    return float(min(MAX_TEST_S, math.ceil((dist_m + 40.) / closing + 10.)))


def yaw_of(q):
    """Yaw (rad) of a geometry_msgs quaternion."""
    return math.atan2(2. * (q.w * q.z + q.x * q.y), 1. - 2. * (q.y * q.y + q.z * q.z))


class MapGeo:
    """Map x/y <-> WGS84 with the coordinator's own projector (map_info_projection), plus the true-north
    bearing of a map direction (as h2_inject_cmd true_heading)."""

    def __init__(self, info):
        from .map_info_projection import MapInfoProjection
        from pyproj import Geod
        from pyproj.enums import TransformDirection
        self.proj = MapInfoProjection(info)
        self.geod = Geod(ellps='WGS84')
        self.inverse_direction = TransformDirection.INVERSE

    def inverse(self, x, y):
        lon, lat = self.proj.transformer.transform(x, y, direction=self.inverse_direction)
        return lat, lon

    def forward(self, lat, lon):
        return self.proj.forward(lat, lon)

    def heading_deg(self, x, y, yaw):
        """Bearing clockwise from true north (deg) of map direction ``yaw`` at (x, y): the BSM heading."""
        lat1, lon1 = self.inverse(x, y)
        lat2, lon2 = self.inverse(x + 10. * math.cos(yaw), y + 10. * math.sin(yaw))
        az, _, _ = self.geod.inv(lon1, lat1, lon2, lat2)
        return az % 360.


def parse_behind(args):
    """``inject behind DIST SPEED [--lateral M] [--side left|right] [--duration S]`` -> dict."""
    usage = 'inject behind DIST SPEED [--lateral M] [--side left|right] [--duration S]'
    pos, opt, i = [], dict(lateral=BEHIND_LATERAL_M, side='left', duration=None), 0
    while i < len(args):
        a = args[i]
        if a in ('--lateral', '--side', '--duration'):
            if i + 1 >= len(args):
                raise ValueError(usage)
            opt[a[2:]] = args[i + 1] if a == '--side' else float(args[i + 1])
            i += 2
        else:
            pos.append(float(a))
            i += 1
    if len(pos) != 2:
        raise ValueError(usage)
    dist, speed = pos
    if not math.isfinite(dist) or dist <= 0 or not math.isfinite(speed) or speed < 0:
        raise ValueError('DIST must be > 0 and SPEED >= 0 (finite)')
    return dict(dist=dist, speed=speed, **opt)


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

    def __init__(self, namespace=DBW_NAMESPACE, available=True, fresh_s=DBW_FRESH_S, h2b=False):
        self.namespace, self.available, self.fresh_s = namespace.rstrip('/'), available, fresh_s
        self.h2b = h2b                  # H2b: enabled is the expected state while moving (not recorded as bad)
        self.reports = {}
        self.seen_bad = []              # (wall time, report, kind): latched until the station exits

    def topic(self, key):
        return f'{self.namespace}/{key}_report'

    def update(self, key, msg, now, wall=None):
        faults = [f for f in DBW_REPORTS[key][1] if bool(getattr(msg, f, False))]
        enabled = bool(getattr(msg, 'enabled', False))
        self.reports[key] = dict(enabled=enabled, faults=faults, t=now)
        for kind, bad in (('enabled', enabled and not self.h2b), ('fault', bool(faults))):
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
        fresh = all(v['age_s'] is not None and v['age_s'] <= self.fresh_s for v in reports.values())
        enabled_all = fresh and all(v['enabled'] and not v['faults'] for v in reports.values())
        if self.h2b:
            faulted = any(v['faults'] for v in reports.values())
            verdict = (H2B_FAULT if faulted else H2B_UNKNOWN if not fresh else H2B_ENABLED if enabled_all
                       else H2B_TAKEOVER)
        return dict(verdict=verdict, disabled=not alarms, enabled_all=enabled_all, alarms=alarms, reports=reports,
                    namespace=self.namespace, msgs_available=self.available,
                    seen_this_session=[dict(t=round(t, 1), report=r, kind=k) for t, r, k in self.seen_bad])


def dbw_message_types():
    """{report key: message class}, or None when raptor_dbw_msgs is not installed (the bench)."""
    try:
        from raptor_dbw_msgs import msg as raptor
    except ImportError:
        return None
    return {key: getattr(raptor, name) for key, (name, _) in DBW_REPORTS.items()}


def h2b_reset_refusal(dbw_summary, operation_mode):
    """H2b R1 rule at the station (second layer): '' only if the DBW is verified DISABLED on all three reports AND
    Autoware's operation mode is known and not AUTONOMOUS. ``operation_mode``: the mode name or None."""
    why = []
    if not dbw_summary.get('disabled'):
        why.append('DBW not verified disabled on all three reports ('
                   + ', '.join(dbw_summary.get('alarms') or ['unknown']) + ')')
    if operation_mode is None:
        why.append('Autoware operation mode unknown (/api/operation_mode/state not received)')
    elif operation_mode == 'AUTONOMOUS':
        why.append('Autoware still AUTONOMOUS')
    return ('reset refused: ' + H2B_RESET_REFUSAL + ': ' + '; '.join(why)) if why else ''


def mode_banner(h2b, dbw_summary, stage='H2b'):
    """The station's profile banner (shown by the observer). ``h2b``: a driving profile (H2b, H3, PULLOVER)."""
    if not h2b:
        return H2_BANNER
    verdict = dbw_summary.get('verdict')
    if verdict == H2B_ENABLED:
        return H2B_BANNER if stage == 'H2b' else f'{stage} — DBW ENABLED — vehicle moving'
    return f'{stage} — ' + str(verdict)


OPERATION_MODES = {1: 'STOP', 2: 'AUTONOMOUS', 3: 'LOCAL', 4: 'REMOTE'}


class Station(StopReset):
    def __init__(self, dbw_namespace=DBW_NAMESPACE, profile=VEHICLE_HIL_PROFILE):
        super().__init__(NODE_NAME)
        if profile not in VEHICLE_HIL_PROFILES:
            raise ValueError(f'--profile must be one of {VEHICLE_HIL_PROFILES}')
        self.profile, self.h2b = profile, profile in VEHICLE_HIL_DRIVING_PROFILES
        self.stage = VEHICLE_HIL_STAGES[profile]
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.latest = {}
        # Coordinator: the compact status (10 Hz) and, when the bench enables it, the detailed one (status_split.py).
        for key, topic in (('coordinator', '/v2x/emergency_yield/status'),
                           ('coordinator_detail', status_split.DETAIL_TOPIC),
                           ('supervisor', '/v2x/emergency_yield/supervisor/status')):
            self.create_subscription(String, topic, lambda m, key=key: self.on_json(key, m), latched)
        # DBW monitor: subscriptions only (best effort is compatible with Raptor's reliable publishers).
        types = dbw_message_types()
        self.dbw = DbwMonitor(dbw_namespace, available=types is not None, h2b=self.h2b)
        for key, cls in (types or {}).items():
            self.create_subscription(cls, self.dbw.topic(key),
                                     lambda m, key=key: self.dbw.update(key, m, time.monotonic()),
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        # inject behind (ego pose + map projector) and the H2b R1 rule (operation mode): subscriptions only.
        from nav_msgs.msg import Odometry
        from autoware_map_msgs.msg import MapProjectorInfo
        from autoware_adapi_v1_msgs.msg import OperationModeState
        self.pose, self.geo, self.geo_error, self.operation_mode = None, None, '', None
        self.create_subscription(Odometry, '/localization/kinematic_state', self.on_pose,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(MapProjectorInfo, '/map/map_projector_info', self.on_projector, latched)
        self.create_subscription(OperationModeState, '/api/operation_mode/state', self.on_operation_mode, latched)
        self.injector = Injector()
        self.bsm_pub = None
        self.create_timer(1./RATE_HZ, self.on_timer)
        self.events = []

    def on_pose(self, msg):
        p, v = msg.pose.pose, msg.twist.twist.linear
        self.pose = dict(x=p.position.x, y=p.position.y, yaw=yaw_of(p.orientation), speed=math.hypot(v.x, v.y),
                         t=time.monotonic())

    def on_projector(self, msg):
        try:
            self.geo, self.geo_error = MapGeo(msg), ''
        except (ValueError, ImportError) as exc:
            self.geo, self.geo_error = None, str(exc)

    def on_operation_mode(self, msg):
        self.operation_mode = OPERATION_MODES.get(msg.mode, f'mode {msg.mode}')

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

    def inject_behind(self, opts, now=None):
        """``inject behind``: start the synthetic ambulance behind the ego (see the module docstring)."""
        now = time.monotonic() if now is None else now
        pose = self.pose
        if pose is None:
            raise RuntimeError('inject behind refused: no ego pose received on /localization/kinematic_state')
        age = now - pose['t']
        if age > POSE_MAX_AGE_S:
            raise RuntimeError(f'inject behind refused: ego pose {age:.2f} s old > {POSE_MAX_AGE_S:g} s')
        if self.geo is None:
            raise RuntimeError('inject behind refused: no map projector (/map/map_projector_info) '
                               + (self.geo_error or 'received'))
        x, y = behind_offset(pose['x'], pose['y'], pose['yaw'], opts['dist'], opts['lateral'], opts['side'])
        lat, lon = self.geo.inverse(x, y)
        heading = self.geo.heading_deg(x, y, pose['yaw'])
        duration = opts['duration'] if opts['duration'] is not None else behind_duration(
            opts['dist'], opts['speed'], pose['speed'])
        message = self.inject_start(lat, lon, heading, opts['speed'], duration)
        return (f"{message}; start {opts['dist']:g} m behind, {opts['lateral']:g} m {opts['side']} of the ego: "
                f"map x {x:.2f} y {y:.2f}, lat {lat:.7f} lon {lon:.7f}, heading {heading:.2f} deg (ego heading), "
                f"speed {opts['speed']:g} m/s, ego speed {pose['speed']:.2f} m/s, duration {duration:g} s"), dict(
                    x=round(x, 3), y=round(y, 3), lat=lat, lon=lon, heading_deg=round(heading, 3), duration_s=duration,
                    ego=dict(x=round(pose['x'], 3), y=round(pose['y'], 3), yaw=round(pose['yaw'], 5),
                             speed_mps=round(pose['speed'], 3), age_s=round(age, 3)))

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
        h2b = getattr(self, 'h2b', False)
        dbw = self.dbw.summary(now)
        pose = getattr(self, 'pose', None)
        return dict(label='HIL TEST STATION — '+VEHICLE_HIL_REVIEW_NOTE,
                    profile=getattr(self, 'profile', VEHICLE_HIL_PROFILE), mode_banner=mode_banner(h2b, dbw, getattr(self, 'stage', 'H2b')),
                    operation_mode=getattr(self, 'operation_mode', None),
                    ego=None if pose is None else dict(speed_mps=round(pose['speed'], 2), age_s=round(now-pose['t'], 2)),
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
                    dbw=dbw,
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
            if getattr(self, 'h2b', False):
                # H2b: DBW verified DISABLED on all three AND Autoware not AUTONOMOUS (the coordinator also refuses).
                why = h2b_reset_refusal(dbw, getattr(self, 'operation_mode', None))
                if why:
                    return dict(ok=False, message=why)
            elif not dbw['disabled']:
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
            if sub == 'behind':
                message, start = self.inject_behind(parse_behind(args[1:]))
                return dict(ok=True, message=message, start=start)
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
            raise ValueError('inject start|behind|speed|pause|resume|stop')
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


class ResultLog:
    """--log: every result line, prefixed with the UTC time, appended and flushed at once."""

    def __init__(self, path):
        self.handle = open(path, 'a', buffering=1) if path else None

    def write(self, text):
        print(text, flush=True)
        if self.handle is not None:
            import datetime
            stamp = datetime.datetime.now(datetime.timezone.utc).strftime('%Y-%m-%dT%H:%M:%S.%fZ')
            self.handle.write(f'{stamp} {text}\n')

    def close(self):
        if self.handle is not None:
            self.handle.close()


def fifo_reader(path, commands):
    """--command-fifo: commands, one per line; reopened after each writer closes. Daemon thread."""
    import stat
    if not os.path.exists(path):
        os.mkfifo(path, 0o600)
    if not stat.S_ISFIFO(os.stat(path).st_mode):
        raise SystemExit(f'--command-fifo {path} exists and is not a FIFO')

    def run():
        while True:
            with open(path) as fifo:
                for line in fifo:
                    if line.strip():
                        commands.put(line.strip())
    threading.Thread(target=run, daemon=True).start()


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--status-socket', default='')
    parser.add_argument('--dbw-namespace', default=DBW_NAMESPACE,
                        help='namespace of the Raptor {brake,accelerator_pedal,steering}_report topics (subscribe only)')
    parser.add_argument('--profile', default=VEHICLE_HIL_PROFILE, choices=VEHICLE_HIL_PROFILES,
                        help='the coordinator profile this session runs (vehicle_hil_h2b / _h3 / _pullover: '
                             'DBW-enabled rules and banner)')
    parser.add_argument('--command-fifo', default='', help='also read commands from this FIFO (tools/vehicle/s)')
    parser.add_argument('--log', default='', help='append every result line, UTC-stamped, to this file')
    parser.add_argument('--simulation', action='store_true',
                        help='not-approved simulation of H3 / PULLOVER (any domain but 5, not localhost-only)')
    o = parser.parse_args(args)
    from .deployment import vehicle_hil_approval_warnings, vehicle_hil_isolation_refusal
    refusal = vehicle_hil_isolation_refusal(os.environ, profile=o.profile, simulation=o.simulation)
    if refusal:
        raise SystemExit(refusal)
    for text in vehicle_hil_approval_warnings(os.environ):
        print('WARNING (approved mode): ' + text, file=sys.stderr, flush=True)
    rclpy.init()
    node = Station(o.dbw_namespace, o.profile)
    commands = queue.Queue()

    def reader():
        for line in sys.stdin:
            commands.put(line.strip())
        if not o.command_fifo:          # with a FIFO, stdin may be closed (background start): 'quit' ends it
            commands.put('quit')
    threading.Thread(target=reader, daemon=True).start()
    if o.command_fifo:
        fifo_reader(o.command_fifo, commands)
    log = ResultLog(o.log)
    stream = StatusStream(o.status_socket) if o.status_socket else None
    log.write(json.dumps(dict(ok=True, message=f'station ready ({mode_banner(node.h2b, node.dbw.summary(time.monotonic()), node.stage)}'
                              f' / {o.profile}); '+VEHICLE_HIL_REVIEW_NOTE)))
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
                log.write(json.dumps(result, default=str))
    finally:
        node.inject_stop('station exit')
        log.close()
        if stream is not None:
            stream.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
