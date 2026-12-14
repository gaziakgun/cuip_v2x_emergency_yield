"""H1b: COMPLETE coordinator + supervisor + real Autoware vehicle_cmd_gate (HIL_VALIDATION.md §10, §11.2).

All processes are real; nothing is mocked at a ROS boundary of the system under test:
  * the INSTALLED autoware_vehicle_cmd_gate (production remaps; its reviewed parameter file, the one
    whose SHA256 matched XM1 in H0, with only check_external_emergency_heartbeat=false as on XM1;
    pacifica vehicle_info);
  * ``ros2 launch cuip_v2x_emergency_yield hil_stop_only.launch.py`` (coordinator + supervisor with
    respawn and the HIL state file, exactly as the HIL profile starts them);
  * this fixture: MRM state, engage, /system and /api operation modes, route, routing state, map
    projector info, trajectory, trajectory-follower command, a longitudinal plant (speed integrates
    the gate's output acceleration) and synthetic BSMs of the reserved station 0xF0000001 on
    /v2x_hil/observations/bsm.

There is no vehicle interface, no DBW and no actuator: the test fails if anything but the fixture
subscribes to /control/command/control_cmd.

Opt-in and isolation (otherwise the whole module is skipped):
  * H1B_COMPLETE_COORDINATOR=1;
  * deployment.hil_isolation_refusal() empty: ROS_LOCALHOST_ONLY=1, no CYCLONEDDS_URI, ROS_DOMAIN_ID
    in [128, 232] (operational domain 5 refused);
  * no other hil_stop_only process on this machine (the HIL state file in /tmp is shared);
  * the DDS domain is empty when the test starts.

Run (about 8 min; add H1B_T1_REPEATS=10 for the §10.2 nominal series):
  ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=131 H1B_COMPLETE_COORDINATOR=1 \\
  H1B_EVIDENCE_FILE=/tmp/h1b.json python3 -m pytest -s test/test_h1b_complete_coordinator.py

Acceptance criteria are the constants below (HIL_VALIDATION.md §10.1). They are asserted, not just
recorded. Measured values are written to H1B_EVIDENCE_FILE.

Finding F5 (HIL_VALIDATION.md §11.2): the 1 s stop retry could restart the 1 s ownership deadline,
so T5 and the F3 escalation in T6 failed intermittently. Fixed 2026-12-14 (stop_supervision.RetryPolicy;
unit tests test/test_f5_retry_deadline.py). The T5 and T6 criteria are unchanged.
"""
import json
import os
import signal
import subprocess
import threading
import time

import pytest

from cuip_v2x_emergency_yield.deployment import hil_isolation_refusal

if os.environ.get('H1B_COMPLETE_COORDINATOR') != '1':
    pytest.skip('H1b complete-coordinator integration is opt-in: H1B_COMPLETE_COORDINATOR=1',
                allow_module_level=True)
if hil_isolation_refusal() or os.environ.get('ROS_DOMAIN_ID') == '5':
    pytest.skip('H1b needs an isolated DDS environment: ' + (hil_isolation_refusal() or 'domain 5'),
                allow_module_level=True)

rclpy = pytest.importorskip('rclpy')

SOURCE = 'cuip_v2x_emergency_yield'
WATCHDOG_SOURCE = 'cuip_v2x_emergency_yield_watchdog'
OTHER = 'h1b_other_source'
PROBE = 'h1b_artifact_probe'
STATION = 'F0000001'
STATE_FILE = '/tmp/cuip_v2x_emergency_yield_hil_supervisor_state.json'
GATE_PKG = 'autoware_vehicle_cmd_gate'
EVIDENCE = {}

# ---------------------------------------------------------------- acceptance criteria (§10.1)
# T1 control interface (unchanged): response and ownership.
T1_RESPONSE_MAX_S = .2
T1_OWNERSHIP_MAX_S = .3
# T1 acceleration command: the gate changes the acceleration field in the cycle that lists the source
# (one gate period, 0.1 s, plus transport) and its jerk-limited ramp reaches -1.5 +/- 0.05 within 0.6 s.
T1_FIRST_DECEL_MAX_S = .15
T1_ACCEL_TARGET = -1.5
T1_ACCEL_TOL = .05
T1_ACCEL_MAX_S = .6
# T1 velocity command: the gate's command filter limits the velocity-field change to lon_acc_lim
# (vehicle_cmd_filter.cpp limitLongitudinalWithAcc). It must fall monotonically and reach 0 within
# v0 / lon_acc_lim + 0.2 s after the source is listed (two gate periods margin), and not before
# v0 / lon_acc_lim - 0.2 s (a faster drop means a different gate or filter than reviewed).
T1_VEL_MARGIN_S = .2
# T2 simulated standstill: confirmed only after |v| < 0.15 m/s for 1 s (never before), and reached
# (plant at -1.5 m/s^2 after the ramp) within v0 / 1.5 + 1.0 s of the listing.
T2_THRESHOLD = .15
T2_CONFIRM_S = 1.
T2_EARLY_TOL_S = .05
T2_STANDSTILL_MARGIN_S = 1.
# T3 release: observed in is_stopped <= 0.3 s after confirm_resume; never before.
T3_RELEASE_MAX_S = .3
# T4 / T5 deadlines: 1.0 +/- 0.1 s.
DEADLINE_S, DEADLINE_TOL_S = 1., .1
# T8 watchdog stop <= 0.6 s; T9 supervisor_lost <= 3.5 s; T10 restarted supervisor stops <= 1.5 s
# after its start; T11 reassert <= 1.1 s.
T8_WATCHDOG_MAX_S = .6
T9_LOST_MAX_S = 3.5
T10_STOP_MAX_S = 1.5
T11_REASSERT_MAX_S = 1.1


def share(package):
    from ament_index_python.packages import PackageNotFoundError, get_package_prefix, get_package_share_directory
    try:
        return get_package_prefix(package), get_package_share_directory(package)
    except PackageNotFoundError:
        pytest.skip(f'{package} not installed', allow_module_level=True)


GATE_PREFIX, GATE_SHARE = share(GATE_PKG)
_, VEHICLE_SHARE = share('pacifica_vehicle_description')
share('cuip_v2x_emergency_yield')
GATE_EXE = os.path.join(GATE_PREFIX, 'lib', GATE_PKG, 'vehicle_cmd_gate_exe')
GATE_PARAMS = os.path.join(GATE_SHARE, 'config', 'vehicle_cmd_gate.param.yaml')
VEHICLE_INFO = os.path.join(VEHICLE_SHARE, 'config', 'vehicle_info.param.yaml')
REMAPS = {
    'input/mrm_state': '/system/fail_safe/mrm_state',
    'input/auto/control_cmd': '/control/trajectory_follower/control_cmd',
    'input/emergency/control_cmd': '/system/emergency/control_cmd',
    'input/engage': '/autoware/engage',
    'input/kinematics': '/localization/kinematic_state',
    'input/operation_mode': '/system/operation_mode/state',
    'input/gate_mode': '/control/gate_mode_cmd',
    'output/control_cmd': '/control/command/control_cmd',
}


def gate_lon_acc_lim(speed):
    """lon_acc_lim_for_lon_vel interpolated as VehicleCmdFilter::interpolateFromSpeed does."""
    import yaml
    text = open(GATE_PARAMS).read().replace('$(var check_external_emergency_heartbeat)', 'false')
    nominal = yaml.safe_load(text)['/**']['ros__parameters']['nominal']
    xs, ys = nominal['reference_speed_points'], nominal['lon_acc_lim_for_lon_vel']
    v = abs(speed)
    if v <= xs[0]:
        return ys[0]
    for (x0, y0), (x1, y1) in zip(zip(xs, ys), zip(xs[1:], ys[1:])):
        if v <= x1:
            return y0+(y1-y0)*(v-x0)/(x1-x0)
    return ys[-1]


def now():
    return time.monotonic()


def other_hil_processes():
    found = []
    for d in os.listdir('/proc'):
        if d.isdigit() and int(d) != os.getpid():
            try:
                cmd = open(f'/proc/{d}/cmdline').read().replace('\0', ' ')
            except OSError:
                continue
            if 'hil_stop_only' in cmd:
                found.append(cmd[:160])
    return found


def children(root):
    found, frontier = {}, [root]
    while frontier:
        parent = frontier.pop()
        for d in os.listdir('/proc'):
            if not d.isdigit():
                continue
            try:
                ppid = int(open(f'/proc/{d}/stat').read().rsplit(')', 1)[1].split()[1])
                if ppid == parent:
                    found[int(d)] = open(f'/proc/{d}/cmdline').read().replace('\0', ' ')
                    frontier.append(int(d))
            except (OSError, ValueError, IndexError):
                pass
    return found


# ---------------------------------------------------------------- processes
class Gate:
    def __init__(self, out):
        text = open(GATE_PARAMS).read().replace('$(var check_external_emergency_heartbeat)', 'false')
        self.params, self.out, self.proc = os.path.join(out, 'gate.param.yaml'), out, None
        open(self.params, 'w').write(text)

    def start(self, extra=None):
        cmd = [GATE_EXE, '--ros-args', '-r', '__node:=vehicle_cmd_gate', '-r', '__ns:=/control',
               '--params-file', self.params, '--params-file', VEHICLE_INFO]
        for a, b in dict(REMAPS, **(extra or {})).items():
            cmd += ['-r', f'{a}:={b}']
        log = open(os.path.join(self.out, 'gate.log'), 'ab')
        self.proc = subprocess.Popen(cmd, stdout=log, stderr=log)

    def stop(self):
        if self.proc and self.proc.poll() is None:
            os.kill(self.proc.pid, signal.SIGCONT)
            self.proc.send_signal(signal.SIGINT)
            try:
                self.proc.wait(5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()


class Launch:
    def __init__(self, out):
        self.out, self.proc, self.n = out, None, 0

    def start(self):
        self.n += 1
        log = open(os.path.join(self.out, f'launch_{self.n}.log'), 'ab')
        self.proc = subprocess.Popen(
            ['ros2', 'launch', 'cuip_v2x_emergency_yield', 'hil_stop_only.launch.py',
             'authorize_hil:=hil_stop_only', 'vehicle_model:=pacifica'],
            stdout=log, stderr=log, start_new_session=True)

    def pid(self, exe):
        for pid, cmd in children(self.proc.pid).items():
            if f'lib/cuip_v2x_emergency_yield/{exe} ' in cmd+' ' and 'ros2 launch' not in cmd:
                return pid
        return None

    def stop(self):
        if self.proc is None:
            return
        kids = children(self.proc.pid)
        for pid in kids:
            try:
                os.kill(pid, signal.SIGCONT)
            except OSError:
                pass
        if self.proc.poll() is None:
            os.killpg(self.proc.pid, signal.SIGINT)
            try:
                self.proc.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(self.proc.pid, signal.SIGKILL)
                self.proc.wait()
        for pid in kids:
            try:
                os.kill(pid, signal.SIGKILL)
            except OSError:
                pass


# ---------------------------------------------------------------- fixture node
class Rig:
    def __init__(self):
        from types import SimpleNamespace as NS
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from autoware_adapi_v1_msgs.msg import MrmState, OperationModeState, RouteState
        from autoware_control_msgs.msg import Control
        from autoware_map_msgs.msg import MapProjectorInfo
        from autoware_planning_msgs.msg import (LaneletPrimitive, LaneletRoute, LaneletSegment,
                                                Trajectory, TrajectoryPoint)
        from autoware_vehicle_msgs.msg import Engage
        from nav_msgs.msg import Odometry
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        from tier4_control_msgs.msg import IsStopped
        from tier4_control_msgs.srv import SetStop
        from cuip_v2x_emergency_yield.map_info_projection import MapInfoProjection
        self.M = dict(MrmState=MrmState, OMS=OperationModeState, Control=Control, Engage=Engage,
                      Odometry=Odometry, String=String, Trajectory=Trajectory, TrajectoryPoint=TrajectoryPoint,
                      Trigger=Trigger, SetStop=SetStop, IsStopped=IsStopped)
        rclpy.init()
        self.node = rclpy.create_node('h1b_fixture')
        self.latched = L = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                      reliability=ReliabilityPolicy.RELIABLE)
        sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        pub = self.node.create_publisher
        self.info_pub = pub(MapProjectorInfo, '/map/map_projector_info', L)
        self.route_pub = pub(LaneletRoute, '/planning/mission_planning/route', L)
        self.route_state_pub = pub(RouteState, '/api/routing/state', L)
        self.api_mode_pub = pub(OperationModeState, '/api/operation_mode/state', L)
        self.sys_mode_pub = pub(OperationModeState, '/system/operation_mode/state', L)
        self.engage_pub = pub(Engage, '/autoware/engage', L)
        self.mrm_pub = pub(MrmState, '/system/fail_safe/mrm_state', 1)
        self.auto_pub = pub(Control, '/control/trajectory_follower/control_cmd', 1)
        self.emergency_pub = pub(Control, '/system/emergency/control_cmd', 1)
        self.odom_pub = pub(Odometry, '/localization/kinematic_state', 1)
        self.traj_pub = pub(Trajectory, '/planning/scenario_planning/trajectory', 1)
        self.bsm_pub = pub(String, '/v2x_hil/observations/bsm', sensor)
        self.extra_is_stopped = None
        self.projection = MapInfoProjection(NS(map_origin=NS(latitude=35., longitude=-85.), scale_factor=1.,
                                               projector_type='TransverseMercator', vertical_datum='WGS84'))
        info = MapProjectorInfo(projector_type='TransverseMercator', vertical_datum='WGS84', scale_factor=1.)
        info.map_origin.latitude, info.map_origin.longitude = 35., -85.
        self.info_pub.publish(info)
        route = LaneletRoute()
        route.header.frame_id = 'map'
        route.uuid.uuid[0] = 7
        seg = LaneletSegment()
        seg.primitives = [LaneletPrimitive(id=1, primitive_type='lane')]
        seg.preferred_primitive = seg.primitives[0]
        route.segments = [seg]
        route.goal_pose.position.x = 5000.
        self.route_pub.publish(route)
        self.route_state_pub.publish(RouteState(state=RouteState.SET))
        self.lock = threading.Lock()
        self.reset_plant()
        self.out, self.out_rx, self.out_log = None, 0., []
        self.gate_state, self.gate_rx = None, []
        self.status, self.status_log = None, []
        self.sup = None
        self.ego_on = self.traj_on = True
        self.mrm_emergency = False
        self.mode = (OperationModeState.AUTONOMOUS, True)
        self.node.create_subscription(IsStopped, '/control/vehicle_cmd_gate/is_stopped', self.on_gate, L)
        self.node.create_subscription(Control, '/control/command/control_cmd', self.on_out, L)
        self.node.create_subscription(String, '/v2x/emergency_yield/status', self.on_status, L)
        self.node.create_subscription(String, '/v2x/emergency_yield/supervisor/status', self.on_sup, L)
        self.node.create_timer(.02, self.step)
        self.node.create_timer(.1, self.slow)
        self.executor = MultiThreadedExecutor(num_threads=4)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def reset_plant(self):
        with self.lock:
            self.x, self.speed, self.cruise = 0., 8., 8.
            self.amb = None
            self.bsm_on = True
            self.bsm_count = 0

    def on_gate(self, msg):
        with self.lock:
            self.gate_state = list(msg.requested_sources)
            self.gate_rx.append((now(), list(msg.requested_sources)))

    def on_out(self, msg):
        with self.lock:
            self.out, self.out_rx = msg, now()
            self.out_log.append((self.out_rx, msg.longitudinal.velocity, msg.longitudinal.acceleration))
            del self.out_log[:-3000]

    def on_status(self, msg):
        s = json.loads(msg.data)
        with self.lock:
            self.status = s
            self.status_log.append((now(), s))
            del self.status_log[:-3000]

    def on_sup(self, msg):
        self.sup = json.loads(msg.data)

    def latlon(self, x, y):
        from pyproj.enums import TransformDirection
        lon, lat = self.projection.transformer.transform(x, y, direction=TransformDirection.INVERSE)
        return lat, lon

    def step(self):
        dt, M = .02, self.M
        with self.lock:
            out = self.out if now()-self.out_rx < .2 else None
            if out is not None:
                a = out.longitudinal.acceleration
                if out.longitudinal.velocity == 0. and a >= 0.:
                    a = -1.5
                self.speed = min(self.cruise, max(0., self.speed+a*dt))
            self.x += self.speed*dt
            if self.amb is not None:
                self.amb['x'] += self.amb['v']*dt
            x, speed = self.x, self.speed
        stamp = self.node.get_clock().now().to_msg()
        cmd = M['Control'](stamp=stamp)
        cmd.longitudinal.stamp = stamp
        cmd.longitudinal.velocity = self.cruise
        cmd.longitudinal.acceleration = max(-1., min(1., self.cruise-speed))
        self.auto_pub.publish(cmd)
        if self.mrm_emergency:
            em = M['Control'](stamp=stamp)
            em.longitudinal.velocity, em.longitudinal.acceleration = 0., -2.4
            self.emergency_pub.publish(em)
        if self.ego_on:
            odom = M['Odometry']()
            odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, 'map', 'base_link'
            odom.pose.pose.position.x = x
            odom.pose.pose.orientation.w = 1.
            odom.twist.twist.linear.x = speed
            self.odom_pub.publish(odom)

    def slow(self):
        M = self.M
        stamp = self.node.get_clock().now().to_msg()
        MS, OMS = M['MrmState'], M['OMS']
        if self.mrm_emergency:
            self.mrm_pub.publish(MS(stamp=stamp, state=MS.MRM_OPERATING, behavior=MS.EMERGENCY_STOP))
        else:
            self.mrm_pub.publish(MS(stamp=stamp, state=MS.NORMAL, behavior=MS.NONE))
        self.engage_pub.publish(M['Engage'](engage=True))   # the gate's engage subscription is volatile
        mode, enabled = self.mode
        if getattr(self, 'mode_sent', None) != self.mode:      # event-driven, as Autoware publishes it
            self.api_mode_pub.publish(OMS(mode=mode, is_autoware_control_enabled=enabled,
                                          is_autonomous_mode_available=True, stamp=stamp))
            self.mode_sent = self.mode
        self.sys_mode_pub.publish(OMS(mode=mode, is_autoware_control_enabled=enabled, stamp=stamp))
        with self.lock:
            x = self.x
            amb = dict(self.amb) if self.amb is not None else None
        if self.traj_on:
            traj = M['Trajectory']()
            traj.header.stamp, traj.header.frame_id = stamp, 'map'
            for i in range(60):
                p = M['TrajectoryPoint']()
                p.pose.position.x = x-2.+2.*i
                p.pose.orientation.w = 1.
                p.longitudinal_velocity_mps = self.cruise
                traj.points.append(p)
            self.traj_pub.publish(traj)
        if amb is not None and self.bsm_on:
            lat, lon = self.latlon(amb['x'], amb['y'])
            utc = time.time()
            self.bsm_count = (self.bsm_count+1) % 128
            core = dict(msgCnt=self.bsm_count, id=STATION, secMark=int((utc % 60.)*1000.) % 60000,
                        lat=int(round(lat*1e7)), long=int(round(lon*1e7)), elev=2500,
                        speed=int(round(amb['v']/.02)), heading=7200)
            va = dict(sspRights=0, sirenUse='inUse', lightsUse='inUse', multi='unavailable', responseType='emergency')
            body = {'coreData': core, 'partII': [{'partII-Id': 1, 'partII-Value':
                                                  ['SpecialVehicleExtensions', {'vehicleAlerts': va}]}]}
            self.bsm_pub.publish(M['String'](data=json.dumps({'messageId': 20, 'value': ['BasicSafetyMessage', body]})))

    # helpers
    def sources(self):
        with self.lock:
            return list(self.gate_state) if self.gate_state is not None else None

    def output(self):
        with self.lock:
            return self.out

    def gap(self):
        with self.lock:
            return (self.amb['x']-self.x) if self.amb else float('nan')

    def set_amb(self, gap, v, y=3.5):
        with self.lock:
            self.amb = dict(x=self.x+gap, y=y, v=v)

    def set_amb_speed(self, v):
        with self.lock:
            self.amb['v'] = v

    def faults(self):
        return json.dumps((self.status or {}).get('faults'))

    def call(self, srv, name, request, timeout=6.):
        client = self.node.create_client(srv, name)
        try:
            if not client.wait_for_service(timeout_sec=5.):
                return None
            fut = client.call_async(request)
            wait(fut.done, timeout, name+' response')
            return fut.result()
        finally:
            self.node.destroy_client(client)

    def trigger(self, name):
        r = self.call(self.M['Trigger'], name, self.M['Trigger'].Request())
        return (r.success, r.message) if r is not None else (None, 'service unavailable')

    def confirm(self):
        return self.trigger('/v2x/emergency_yield/confirm_resume')

    def set_stop(self, stop, source):
        S = self.M['SetStop']
        r = self.call(S, '/control/vehicle_cmd_gate/set_stop', S.Request(stop=stop, request_source=source))
        return r.status.success if r else None

    def close(self):
        self.executor.shutdown()
        self.thread.join(5.)
        self.node.destroy_node()
        rclpy.shutdown()


def wait(pred, timeout, what, rig=None):
    end = now()+timeout
    while now() < end:
        try:
            if pred():
                return now()
        except (KeyError, TypeError, AttributeError, IndexError):
            pass
        time.sleep(.01)
    extra = ''
    if rig is not None:
        s = rig.status or {}
        extra = (f' | state={s.get("state")} reason={s.get("reason")!r} faults={s.get("faults")} '
                 f'sources={rig.sources()} speed={rig.speed:.2f} gap={rig.gap():.1f} '
                 f'sup={ {k: (rig.sup or {}).get(k) for k in ("node_state", "latch_reason", "alarm")} }')
    raise AssertionError('timeout: '+what+extra)


# ---------------------------------------------------------------- module rig
class H1b:
    def __init__(self, out):
        self.out = out
        self.gate, self.launch, self.rig = Gate(out), Launch(out), None

    def start(self):
        self.rig = Rig()
        # The domain must be empty: no other gate, coordinator, vehicle interface or test.
        time.sleep(2.)
        nodes = [n for n, ns in self.rig.node.get_node_names_and_namespaces()
                 if n != 'h1b_fixture' and not n.startswith('_ros2cli_daemon_')]   # passive CLI daemon
        assert not nodes, f'domain {os.environ.get("ROS_DOMAIN_ID")} is not empty: {nodes}'
        self.gate.start()
        wait(lambda: self.rig.output() is not None and self.rig.sources() is not None, 20., 'gate up')

    def close(self):
        self.launch.stop()
        self.gate.stop()
        self.rig.close()
        if os.path.exists(STATE_FILE):
            os.remove(STATE_FILE)         # written by this test's launches only (checked at start)

    def assert_no_actuator(self):
        subs = self.rig.node.get_subscriptions_info_by_topic('/control/command/control_cmd')
        names = sorted({s.node_name for s in subs})
        assert names == ['h1b_fixture'], f'unexpected control_cmd subscriber(s): {names}'

    def clean_gate(self):
        r = self.rig
        for s in (SOURCE, WATCHDOG_SOURCE, OTHER, PROBE):
            if s in (r.sources() or []):
                r.set_stop(False, s)
        wait(lambda: r.sources() == [], 5., 'clean gate', r)

    def fresh(self):
        """Stop the launch, clear the gate and the HIL state file, start coordinator + supervisor."""
        r = self.rig
        self.launch.stop()
        time.sleep(.5)
        if r.extra_is_stopped is not None:
            r.node.destroy_publisher(r.extra_is_stopped)
            r.extra_is_stopped = None
        self.clean_gate()
        if os.path.exists(STATE_FILE):
            os.remove(STATE_FILE)
        r.reset_plant()
        r.ego_on = r.traj_on = True
        r.mrm_emergency = False
        r.mode = (r.M['OMS'].AUTONOMOUS, True)
        r.status = r.sup = None
        wait(lambda: r.output().longitudinal.velocity > 0., 5., 'gate passes auto command', r)
        t0 = now()
        self.launch.start()
        wait(lambda: r.status is not None and r.sup is not None and r.sup.get('node_state') == 'alive',
             40., 'coordinator status and supervisor node alive', r)
        wait(lambda: not r.status.get('faults'), 10., 'no coordinator faults at start', r)
        self.assert_no_actuator()
        # Wait until the gate's velocity field has ramped up to the plant speed: otherwise the stop
        # is measured from a partly ramped command (the H1a artifact, HIL_VALIDATION.md §11).
        wait(lambda: r.output().longitudinal.velocity >= r.cruise-.01, 5., 'gate velocity at cruise', r)
        return round(now()-t0, 2)

    def stop_cycle(self, gap0=-115., v=15.):
        """Ambulance from behind in the adjacent lane, closing; T1/T2 criteria asserted."""
        r = self.rig
        r.set_amb(gap0, v)
        t_in = wait(lambda: r.gap() >= -100., 10., 'ambulance inside 100 m', r)
        t_src = wait(lambda: SOURCE in r.sources(), 6., 'own source in gate', r)
        wait(lambda: r.status['stop_acknowledgment']['ownership_state'] == 'confirmed', 3., 'ownership', r)
        wait(lambda: r.output().longitudinal.velocity == 0. and
             abs(r.output().longitudinal.acceleration-T1_ACCEL_TARGET) < .01, 4., 'v 0 and a -1.5', r)
        below = standstill_since(r, t_src)
        wait(lambda: r.status['state'] == 'WAITING_FOR_AMBULANCE', 10., 'WAITING_FOR_AMBULANCE', r)
        ack = r.status['stop_acknowledgment']
        with r.lock:
            log = [x for x in r.out_log if x[0] >= t_in-.3]
            statuses = [(t, s) for t, s in r.status_log if t >= t_in]
        before = [x for x in log if x[0] < t_src-.15]
        v0 = before[-1][1] if before else r.cruise
        after = [x for x in log if x[0] >= t_src-.15]
        t_dec = next(t for t, vel, a in after if a < 0.)
        t_acc = next(t for t, vel, a in after if abs(a-T1_ACCEL_TARGET) <= T1_ACCEL_TOL)
        t_v0 = next(t for t, vel, a in after if vel == 0.)
        vels = [vel for t, vel, a in after if t >= t_dec]
        lim = gate_lon_acc_lim(v0)
        t_conf = next(t for t, s in statuses if s.get('stop_acknowledgment', {}).get('standstill', {})
                      .get('confirmed_under_own_stop'))
        e = dict(trigger_to_gate_source_s=round(t_src-t_in, 3),
                 response_latency_s=ack['response_latency_s'], ownership_latency_s=ack['ownership_latency_s'],
                 velocity_field_at_listing_mps=round(v0, 3), gate_lon_acc_lim_mps2=lim,
                 source_to_first_negative_accel_s=round(t_dec-t_src, 3),
                 source_to_accel_target_s=round(t_acc-t_src, 3),
                 source_to_velocity_field_0_s=round(t_v0-t_src, 3),
                 velocity_field_0_window_s=[round(v0/lim-T1_VEL_MARGIN_S, 3), round(v0/lim+T1_VEL_MARGIN_S, 3)],
                 source_to_standstill_s=round(below-t_src, 3), standstill_to_confirmed_s=round(t_conf-below, 3),
                 trigger_to_waiting_s=round(now()-t_in, 3), initial_speed_mps=r.cruise)
        # T1 control interface
        assert ack['response_latency_s'] <= T1_RESPONSE_MAX_S, e
        assert ack['ownership_latency_s'] <= T1_OWNERSHIP_MAX_S, e
        assert not ack['faults'] and not r.status.get('faults'), (ack['faults'], r.status.get('faults'))
        # T1 acceleration command
        assert t_dec-t_src <= T1_FIRST_DECEL_MAX_S, e
        assert t_acc-t_src <= T1_ACCEL_MAX_S, e
        # T1 velocity command (filter ramp), monotonic, and never positive again under the own stop
        assert v0 >= r.cruise-.01, ('stop measured from a partly ramped velocity field', e)
        assert all(b <= a+1e-6 for a, b in zip(vels, vels[1:])), ('velocity field not monotonic', e)
        assert v0/lim-T1_VEL_MARGIN_S <= t_v0-t_src <= v0/lim+T1_VEL_MARGIN_S, e
        assert all(vel == 0. for t, vel, a in after if t >= t_v0), e
        # T2 simulated standstill
        assert t_conf >= below+T2_CONFIRM_S-T2_EARLY_TOL_S, ('standstill confirmed too early', e)
        assert below-t_src <= r.cruise/abs(T1_ACCEL_TARGET)+T2_STANDSTILL_MARGIN_S, e
        return e

    def wait_passed(self, checks=True):
        r = self.rig
        t_out = wait(lambda: r.gap() > 150., 40., 'ambulance beyond 150 m ahead', r)
        t_passed = wait(lambda: r.status.get('ambulance_has_passed'), 10., 'ambulance_has_passed', r)
        if checks:
            wait(lambda: r.status.get('release_checks_ready'), 10., 'release checks ready', r)
        return round(t_passed-t_out, 3)

    def held(self, seconds, label):
        """A stop source stays in the gate and the plant stays at standstill for `seconds`."""
        r = self.rig
        end = now()+seconds
        while now() < end:
            src = r.sources()
            assert SOURCE in src or WATCHDOG_SOURCE in src, label+': stop released'
            assert r.speed < T2_THRESHOLD, label+': ego moved'
            time.sleep(.05)

    def refused_for(self, seconds, label):
        r = self.rig
        ok, msg = r.confirm()
        assert ok is False, f'{label}: confirm_resume accepted ({msg})'
        self.held(seconds, label)
        return dict(confirm_success=ok, confirm_message=msg, sources=r.sources())

    def confirm_and_release(self):
        r = self.rig
        t0 = now()
        ok, msg = r.confirm()
        assert ok, f'confirm_resume refused: {msg}'
        t_rel = wait(lambda: SOURCE not in r.sources(), 5., 'own source released', r)
        t_pass = wait(lambda: r.output().longitudinal.acceleration > 0., 3., 'auto command passes', r)
        t_drive = wait(lambda: r.speed > 1., 10., 'ego drives again', r)
        e = dict(confirm_to_gate_release_s=round(t_rel-t0, 3), confirm_to_cmd_pass_s=round(t_pass-t0, 3),
                 confirm_to_speed_1mps_s=round(t_drive-t0, 3))
        assert t_rel-t0 <= T3_RELEASE_MAX_S, e
        return e

    def r1(self):
        """Recovery R1: reset_stop --confirm-scene-clear; the gate stays clear for 5 s."""
        r = self.rig
        t0 = now()
        p = subprocess.run(['ros2', 'run', 'cuip_v2x_emergency_yield', 'reset_stop', '--confirm-scene-clear'],
                           capture_output=True, text=True, timeout=60)
        lines = [ln for ln in p.stdout.splitlines() if ln.startswith('{')]
        result = json.loads(lines[-1]) if lines else None
        assert p.returncode == 0 and result and result['success'], (p.returncode, p.stdout[-400:], p.stderr[-400:])
        t_cmd = wait(lambda: r.output().longitudinal.acceleration > 0., 3., 'auto command passes after R1', r)
        wait(lambda: r.speed > 1., 10., 'ego drives after R1', r)
        end = now()+5.
        while now() < end:
            assert r.sources() == [], f'a stop source reappeared after R1: {r.sources()}'
            time.sleep(.05)
        assert r.status.get('actions_inhibited') is True
        return dict(reset_stop=result, reset_to_cmd_pass_s=round(t_cmd-t0, 3), sources_5s_after=r.sources(),
                    coordinator_inhibited=r.status.get('actions_inhibited'))


def standstill_since(rig, since):
    below = None
    end = since+40.
    while now() < end:
        if rig.speed < T2_THRESHOLD:
            below = below or now()
            if now()-below >= T2_CONFIRM_S:
                return below
        else:
            below = None
        time.sleep(.01)
    raise AssertionError('no standstill')


def request_time(rig, since):
    """Monotonic time of the coordinator's stop request (status request_age_s; same CLOCK_MONOTONIC)."""
    with rig.lock:
        log = list(rig.status_log)
    for t, s in log:
        ack = s.get('stop_acknowledgment') or {}
        if t >= since and (ack.get('request') or {}).get('stop') and ack.get('request_age_s') is not None:
            return t-ack['request_age_s']
    raise AssertionError('no stop request seen')


def response_time(rig, since):
    """Monotonic time of the first successful set_stop response after `since` (a retry follows an
    ownership timeout at once, so the status at fault time shows the retry, not this request)."""
    with rig.lock:
        log = list(rig.status_log)
    for t, s in log:
        ack = s.get('stop_acknowledgment') or {}
        if (t >= since and (ack.get('request') or {}).get('stop') and ack.get('response_state') == 'success'
                and ack.get('response_latency_s') is not None):
            return t-ack['request_age_s']+ack['response_latency_s']
    raise AssertionError('no successful stop response seen')


def fault_since(rig, name):
    ack = rig.status['stop_acknowledgment']
    return next(f['since'] for f in ack['faults'] if f['name'] == name)


@pytest.fixture(scope='module')
def h1b(tmp_path_factory):
    others = other_hil_processes()
    if others:
        pytest.skip(f'another hil_stop_only process is running (shared HIL state file): {others}')
    out = os.environ.get('H1B_LOG_DIR') or str(tmp_path_factory.mktemp('h1b'))
    os.makedirs(out, exist_ok=True)
    if os.path.exists(STATE_FILE):
        os.remove(STATE_FILE)
    h = H1b(out)
    EVIDENCE['environment'] = dict(ROS_DOMAIN_ID=os.environ.get('ROS_DOMAIN_ID'),
                                   RMW=os.environ.get('RMW_IMPLEMENTATION'), gate_exe=GATE_EXE,
                                   gate_params=GATE_PARAMS, vehicle_info=VEHICLE_INFO, logs=out)
    try:
        h.start()
        yield h
    finally:
        h.close()
        path = os.environ.get('H1B_EVIDENCE_FILE')
        if path:
            with open(path, 'w') as f:
                json.dump(EVIDENCE, f, indent=1, default=str)
        print('\nH1B EVIDENCE', json.dumps(EVIDENCE, indent=1, default=str))


def record(key, e):
    EVIDENCE[key] = e
    return e


# ---------------------------------------------------------------- scenarios
def test_t14_launch_refuses_outside_isolation(h1b):
    """T14 (domain 5 itself is never used here; unit tests cover it)."""
    e = {}
    cases = dict(domain_out_of_range=dict(ROS_DOMAIN_ID='42'), not_localhost=dict(ROS_LOCALHOST_ONLY='0'),
                 vehicle_dds_config=dict(CYCLONEDDS_URI='file:///nonexistent/vehicle_cyclonedds.xml'),
                 missing_authorization={})
    for name, change in cases.items():
        args = ['ros2', 'launch', 'cuip_v2x_emergency_yield', 'hil_stop_only.launch.py', 'vehicle_model:=pacifica']
        if name != 'missing_authorization':
            args.append('authorize_hil:=hil_stop_only')
        p = subprocess.run(args, env=dict(os.environ, **change), capture_output=True, text=True, timeout=60)
        text = p.stdout+p.stderr
        e[name] = dict(returncode=p.returncode, refused='Nothing was started' in text,
                       process_started='process started' in text)
        assert p.returncode != 0 and e[name]['refused'] and not e[name]['process_started'], (name, text[-500:])
    record('t14_isolation', e)


def test_h1a_velocity_artifact_is_reproduced_and_excluded(h1b):
    """The H1a '0.02 s to velocity 0' came from a stop requested while the gate's velocity field was
    still ramping up from 0 (first filter step 0.5 m/s): reproduce it, then show the full-speed case."""
    r = h1b.rig
    h1b.launch.stop()
    h1b.clean_gate()
    assert r.set_stop(True, PROBE)
    wait(lambda: r.output().longitudinal.velocity == 0., 5., 'probe stop', r)
    assert r.set_stop(False, PROBE)
    t0 = wait(lambda: r.output().longitudinal.velocity > 0., 5., 'first ramp step (H1a clean())', r)
    v_partial = r.output().longitudinal.velocity
    assert r.set_stop(True, PROBE)
    t1 = wait(lambda: r.output().longitudinal.velocity == 0., 2., 'partial-ramp stop', r)
    partial = dict(velocity_field_at_request_mps=round(v_partial, 3), request_to_velocity_0_s=round(t1-t0, 3))
    assert r.set_stop(False, PROBE)
    wait(lambda: r.output().longitudinal.velocity >= r.cruise-.01, 5., 'velocity field at cruise', r)
    assert r.set_stop(True, PROBE)
    t2 = now()
    t3 = wait(lambda: r.output().longitudinal.velocity == 0., 4., 'full-ramp stop', r)
    full = dict(velocity_field_at_request_mps=r.cruise, request_to_velocity_0_s=round(t3-t2, 3),
                expected_s=round(r.cruise/gate_lon_acc_lim(r.cruise), 3))
    assert r.set_stop(False, PROBE)
    record('h1a_velocity_artifact', dict(partial_ramp=partial, full_speed=full))
    assert v_partial < 1.5 and t1-t0 < .5
    assert abs((t3-t2)-r.cruise/gate_lon_acc_lim(r.cruise)) <= T1_VEL_MARGIN_S+.1


@pytest.mark.parametrize('run', range(int(os.environ.get('H1B_T1_REPEATS', '1'))))
def test_t1_t3_full_stop_hold_and_confirmed_release(h1b, run):
    r = h1b.rig
    e = dict(start_s=h1b.fresh())
    e['stop'] = h1b.stop_cycle()
    e['early_confirm'] = h1b.refused_for(.3, 'confirm before passage')
    e['beyond_150_to_passed_s'] = h1b.wait_passed()
    h1b.held(3., 'no release without confirmation')
    e['release'] = h1b.confirm_and_release()
    assert not r.status.get('faults')
    record(f't1_t3_run{run}', e)


def test_t4_response_timeout_late_reply_untrusted_and_r2(h1b):
    r = h1b.rig
    e = dict(start_s=h1b.fresh())
    r.set_amb(-115., 15.)
    wait(lambda: r.gap() >= -105., 10., 'ambulance near 100 m', r)
    os.kill(h1b.gate.proc.pid, signal.SIGSTOP)
    t_freeze = now()
    try:
        wait(lambda: 'stop_response_timeout' in r.faults(), 8., 'coordinator fault', r)
        req = request_time(r, t_freeze)
        e['request_to_fault_s'] = round(fault_since(r, 'stop_response_timeout')-req, 3)
        assert abs(e['request_to_fault_s']-DEADLINE_S) <= DEADLINE_TOL_S, e
        t_alarm = wait(lambda: (r.sup or {}).get('node_stop_fault') == 'stop_response_timeout'
                       and r.sup.get('alarm'), 5., 'supervisor sees the stop fault', r)
        e['fault_to_supervisor_alarm_s'] = round(t_alarm-fault_since(r, 'stop_response_timeout'), 3)
        time.sleep(1.5)
    finally:
        os.kill(h1b.gate.proc.pid, signal.SIGCONT)
    t_cont = now()
    wait(lambda: SOURCE in r.sources(), 5., 'late request applied by the gate', r)
    e['late_apply_after_resume_s'] = round(now()-t_cont, 3)
    wait(lambda: r.status['stop_acknowledgment']['unanswered_requests'] == 0, 10., 'no unanswered', r)
    ack = r.status['stop_acknowledgment']
    e['ack_after_late_reply'] = {k: ack[k] for k in ('hold_confirmed', 'outcome_unknown', 'late_responses',
                                                     'automatic_release_blocked')}
    assert ack['outcome_unknown'] and not ack['hold_confirmed'] and ack['late_responses']
    wait(lambda: WATCHDOG_SOURCE in r.sources(), 5., 'watchdog stop latched', r)
    wait(lambda: r.speed < T2_THRESHOLD, 20., 'stopped', r)
    wait(lambda: r.gap() > 150., 40., 'passage', r)
    time.sleep(3.)
    e['confirm_after_passage'] = h1b.refused_for(2., 'latched fault')
    ok, msg = r.trigger('/v2x/emergency_yield/prepare_reset')
    e['prepare_reset_in_faulted_process'] = dict(success=ok, message=msg)
    assert ok is False
    # R2 step 4: restart the coordinator process; adoption without a new fault.
    pid = h1b.launch.pid('emergency_yield')
    os.kill(pid, signal.SIGKILL)
    wait(lambda: h1b.launch.pid('emergency_yield') not in (None, pid), 30., 'coordinator respawned', r)
    wait(lambda: r.sup.get('node_state') == 'alive' and r.status['stop_acknowledgment']['request_age_s'] is not None
         and r.status['stop_acknowledgment']['ownership_basis'] == 'unchanged_gate_state', 30., 'adoption', r)
    ack = r.status['stop_acknowledgment']
    assert not ack['faults'] and ack['hold_confirmed'], ack
    # R2 step 5: R1.
    e['r1'] = h1b.r1()
    record('t4_response_timeout', e)


def test_t5_ownership_timeout(h1b):
    r = h1b.rig
    h1b.launch.stop()
    h1b.clean_gate()
    h1b.gate.stop()
    h1b.gate.start(extra={'/control/vehicle_cmd_gate/is_stopped': '/hil/is_stopped_hidden'})
    e = {}
    try:
        time.sleep(2.)
        r.status = r.sup = None
        if os.path.exists(STATE_FILE):
            os.remove(STATE_FILE)
        r.reset_plant()
        h1b.launch.start()
        wait(lambda: r.status is not None and r.sup is not None and r.sup.get('node_state') == 'alive', 40.,
             'coordinator up without is_stopped', r)
        h1b.assert_no_actuator()
        r.set_amb(-115., 15.)
        t_near = wait(lambda: r.gap() >= -105., 10., 'near', r)
        wait(lambda: 'stop_ownership_timeout' in r.faults(), 8., 'stop_ownership_timeout', r)
        response = response_time(r, t_near)
        e['response_to_ownership_fault_s'] = round(fault_since(r, 'stop_ownership_timeout')-response, 3)
        assert abs(e['response_to_ownership_fault_s']-DEADLINE_S) <= DEADLINE_TOL_S, e
        wait(lambda: r.output().longitudinal.acceleration < -1.4, 3., 'gate applies the stop anyway', r)
        wait(lambda: r.gap() > 150., 40., 'passage', r)
        time.sleep(3.)
        ok, msg = r.confirm()
        e['confirm'] = dict(success=ok, message=msg)
        assert ok is False
        o = r.output()
        e['gate_output_after_confirm'] = (o.longitudinal.velocity, o.longitudinal.acceleration)
        assert o.longitudinal.velocity == 0.
    finally:
        h1b.launch.stop()
        h1b.gate.stop()
        h1b.gate.start()
        wait(lambda: r.sources() == [], 20., 'normal gate back', r)
    record('t5_ownership_timeout', e)


def test_t6_t12_conflicting_ownership_blocks_release(h1b):
    r = h1b.rig
    e = dict(start_s=h1b.fresh())
    e['stop'] = h1b.stop_cycle()
    assert r.set_stop(True, OTHER)
    wait(lambda: OTHER in r.sources(), 2., 'other source', r)
    h1b.wait_passed(checks=False)
    time.sleep(1.)
    assert not r.status.get('release_checks_ready')
    e['other_source_confirm'] = h1b.refused_for(2., 'other source')
    ack = r.status['stop_acknowledgment']
    assert ack['other_sources'] == [OTHER] and OTHER in r.sources() and SOURCE in r.sources()
    assert ack['request'] == {'stop': True, 'request_source': SOURCE}   # no release was sent
    assert r.set_stop(False, OTHER)
    wait(lambda: OTHER not in r.sources(), 2., 'other source removed', r)
    # F3: a second is_stopped publisher (a duplicate gate).
    r.extra_is_stopped = r.node.create_publisher(r.M['IsStopped'], '/control/vehicle_cmd_gate/is_stopped',
                                                 r.latched)
    r.extra_is_stopped.publish(r.M['IsStopped'](data=True, requested_sources=[SOURCE]))
    t_dup = now()
    wait(lambda: r.status.get('context_changed'), 3., 'context changed by the duplicate', r)
    e['duplicate_to_context_changed_s'] = round(now()-t_dup, 3)
    wait(lambda: 'stop_ownership_timeout' in r.faults(), 5., 'F3 escalation: ownership unobservable', r)
    wait(lambda: WATCHDOG_SOURCE in r.sources(), 5., 'F3 escalation: supervisor stop', r)
    e['duplicate_publisher'] = dict(faults=r.status.get('faults'), sources=r.sources(),
                                    reason=r.status.get('reason'))
    e['duplicate_publisher_confirm'] = h1b.refused_for(1.5, 'duplicate is_stopped publisher')
    r.node.destroy_publisher(r.extra_is_stopped)
    r.extra_is_stopped = None
    time.sleep(2.)
    e['confirm_after_duplicate_removed'] = h1b.refused_for(1., 'latched F3 fault')
    record('t6_t12_conflicting_ownership', e)


def test_message_loss_holds_and_blocks_release(h1b):
    r = h1b.rig
    e = dict(start_s=h1b.fresh())
    e['stop'] = h1b.stop_cycle()
    r.set_amb_speed(0.)
    r.bsm_on = False
    t0 = now()
    wait(lambda: (r.status.get('srm_hold') or {}).get('active'), 4., 'srm hold', r)
    e['v2x_loss_to_hold_s'] = round(now()-t0, 3)
    e['v2x_loss_confirm'] = h1b.refused_for(5., 'V2X loss')
    r.bsm_on = True
    r.set_amb_speed(15.)
    h1b.wait_passed()
    for flag, label in (('ego_on', 'odometry_loss'), ('traj_on', 'trajectory_loss')):
        setattr(r, flag, False)
        t1 = now()
        wait(lambda: not r.status.get('release_checks_ready'), 3., label+': checks fail', r)
        e[label+'_to_checks_fail_s'] = round(now()-t1, 3)
        e[label+'_confirm'] = h1b.refused_for(1.5, label)
        setattr(r, flag, True)
        t2 = now()
        wait(lambda: r.status.get('release_checks_ready'), 5., label+': recovered', r)
        e[label+'_recovered_s'] = round(now()-t2, 3)
    e['release'] = h1b.confirm_and_release()
    record('message_loss', e)


def test_t7_mrm_emergency_takes_precedence(h1b):
    r = h1b.rig
    e = dict(start_s=h1b.fresh())
    e['stop'] = h1b.stop_cycle()
    r.mrm_emergency = True
    t0 = now()
    wait(lambda: r.output().longitudinal.acceleration < -2.3, 3., 'emergency command passes', r)
    e['mrm_to_emergency_output_s'] = round(now()-t0, 3)
    time.sleep(1.)
    assert SOURCE in r.sources() and not r.status.get('faults')
    r.mrm_emergency = False
    t1 = now()
    wait(lambda: abs(r.output().longitudinal.acceleration-T1_ACCEL_TARGET) < .01, 3., 'moderate stop again', r)
    e['mrm_normal_to_moderate_s'] = round(now()-t1, 3)
    assert SOURCE in r.sources()
    h1b.wait_passed()
    e['release'] = h1b.confirm_and_release()
    record('t7_mrm_precedence', e)


def test_t8_coordinator_crash_watchdog_adoption_and_r1(h1b):
    r = h1b.rig
    e = dict(start_s=h1b.fresh())
    e['stop'] = h1b.stop_cycle()
    r.set_amb_speed(0.)
    pid = h1b.launch.pid('emergency_yield')
    os.kill(pid, signal.SIGKILL)
    t0 = now()
    wait(lambda: WATCHDOG_SOURCE in r.sources(), 5., 'watchdog stop', r)
    e['kill_to_watchdog_source_s'] = round(now()-t0, 3)
    assert e['kill_to_watchdog_source_s'] <= T8_WATCHDOG_MAX_S, e
    assert SOURCE in r.sources() and r.speed < T2_THRESHOLD
    wait(lambda: h1b.launch.pid('emergency_yield') not in (None, pid), 30., 'respawn', r)
    e['kill_to_respawn_s'] = round(now()-t0, 2)
    wait(lambda: WATCHDOG_SOURCE not in r.sources(), 20., 'watchdog released after adoption', r)
    e['kill_to_watchdog_release_s'] = round(now()-t0, 2)
    assert SOURCE in r.sources() and r.speed < T2_THRESHOLD
    wait(lambda: not r.status.get('faults'), 5., 'faults clear after the watchdog release', r)
    assert r.status.get('context_changed') is True
    r.set_amb_speed(15.)
    h1b.wait_passed(checks=False)
    time.sleep(1.)
    e['adopted_hold_confirm'] = h1b.refused_for(3., 'F2: adopted hold')
    e['r1'] = h1b.r1()
    record('t8_coordinator_crash', e)


def test_t9_supervisor_crash_and_freeze(h1b):
    r = h1b.rig
    e = dict(start_s=h1b.fresh())
    e['stop'] = h1b.stop_cycle()
    h1b.wait_passed()
    pid = h1b.launch.pid('yield_supervisor')
    os.kill(pid, signal.SIGKILL)
    t0 = now()
    wait(lambda: 'supervisor_lost' in r.faults(), 6., 'supervisor_lost', r)
    e['kill_to_supervisor_lost_s'] = round(now()-t0, 3)
    assert e['kill_to_supervisor_lost_s'] <= T9_LOST_MAX_S, e
    e['supervisor_lost_confirm'] = h1b.refused_for(2., 'supervisor lost')
    assert h1b.launch.pid('yield_supervisor') in (None, pid), 'respawned before the refusal check ended'
    wait(lambda: h1b.launch.pid('yield_supervisor') not in (None, pid), 30., 'supervisor respawn', r)
    e['kill_to_supervisor_respawn_s'] = round(now()-t0, 2)
    wait(lambda: 'supervisor_lost' not in r.faults(), 20., 'supervisor back', r)
    wait(lambda: r.status.get('release_checks_ready'), 5., 'release checks ready again', r)
    e['release'] = h1b.confirm_and_release()
    pid = h1b.launch.pid('yield_supervisor')
    os.kill(pid, signal.SIGSTOP)
    t1 = now()
    try:
        wait(lambda: 'supervisor_lost' in r.faults(), 6., 'frozen supervisor lost', r)
        e['freeze_to_supervisor_lost_s'] = round(now()-t1, 3)
        assert e['freeze_to_supervisor_lost_s'] <= T9_LOST_MAX_S, e
    finally:
        os.kill(pid, signal.SIGCONT)
    wait(lambda: 'supervisor_lost' not in r.faults(), 10., 'thawed supervisor', r)
    record('t9_supervisor_crash', e)


def test_t10_both_crash_restarted_supervisor_stops(h1b):
    r = h1b.rig
    e = dict(start_s=h1b.fresh())
    e['stop'] = h1b.stop_cycle()
    r.set_amb_speed(0.)
    pids = h1b.launch.pid('emergency_yield'), h1b.launch.pid('yield_supervisor')
    for pid in pids:
        os.kill(pid, signal.SIGKILL)
    t0 = now()
    t_sup = None
    end = now()+30.
    while now() < end:
        src = r.sources()
        assert SOURCE in src or WATCHDOG_SOURCE in src, 'no stop source while both were down'
        if t_sup is None and h1b.launch.pid('yield_supervisor') not in (None, pids[1]):
            t_sup = now()
        if t_sup is not None and WATCHDOG_SOURCE in src:
            break
        time.sleep(.02)
    assert t_sup is not None and WATCHDOG_SOURCE in r.sources(), 'restarted supervisor did not stop'
    e['kill_to_supervisor_respawn_s'] = round(t_sup-t0, 2)
    e['supervisor_start_to_watchdog_stop_s'] = round(now()-t_sup, 3)
    assert e['supervisor_start_to_watchdog_stop_s'] <= T10_STOP_MAX_S, e
    wait(lambda: r.sup and r.sup.get('latch_reason'), 5., 'latch reason', r)
    e['latch_reason'] = r.sup.get('latch_reason')
    r.set_amb_speed(15.)
    h1b.wait_passed(checks=False)
    time.sleep(1.)
    e['confirm_after_passage'] = h1b.refused_for(2., 'F2: both crashed')
    e['r1'] = h1b.r1()
    record('t10_both_crash', e)


def test_t11_gate_restart_reasserts_and_needs_r1(h1b):
    r = h1b.rig
    e = dict(start_s=h1b.fresh())
    e['stop'] = h1b.stop_cycle()
    r.set_amb_speed(0.)
    h1b.gate.stop()
    t0 = now()
    h1b.gate.start()
    wait(lambda: SOURCE in (r.sources() or []) and r.gate_rx[-1][0] > t0, 30., 'own source back', r)
    with r.lock:
        rx = [x for x in r.gate_rx if x[0] > t0]
    empty = next(t for t, src in rx if src == [])
    back = next(t for t, src in rx if SOURCE in src)
    e['empty_to_reassert_s'] = round(back-empty, 3)
    assert e['empty_to_reassert_s'] <= T11_REASSERT_MAX_S, e
    time.sleep(2.)
    assert r.status.get('context_changed') is True
    r.set_amb_speed(15.)
    h1b.wait_passed(checks=False)
    time.sleep(1.)
    e['confirm_after_passage'] = h1b.refused_for(2., 'F2: gate restart')
    e['r1'] = h1b.r1()
    record('t11_gate_restart', e)


def test_t13_manual_takeover_keeps_stop_and_needs_r1(h1b):
    r = h1b.rig
    e = dict(start_s=h1b.fresh())
    e['stop'] = h1b.stop_cycle()
    OMS = r.M['OMS']
    r.mode = (OMS.LOCAL, False)        # takeover: ADAPI has no MANUAL mode; local control, Autoware off
    t0 = now()
    wait(lambda: 'own_stop_held_without_autonomy' in r.faults(), 5., 'own_stop_held_without_autonomy', r)
    e['takeover_to_fault_s'] = round(now()-t0, 3)
    assert SOURCE in r.sources()
    r.mode = (OMS.AUTONOMOUS, True)
    time.sleep(2.)
    assert SOURCE in r.sources() and r.speed < T2_THRESHOLD and r.status.get('context_changed') is True
    r.set_amb_speed(15.)
    h1b.wait_passed(checks=False)
    time.sleep(1.)
    e['confirm_after_passage'] = h1b.refused_for(2., 'F2: takeover')
    e['r1'] = h1b.r1()
    record('t13_manual_takeover', e)


def test_authority_stop_only(h1b):
    """§10.2: 0 velocity-limit, lateral or routing interfaces: the coordinator has only the set_stop
    client and publishes only its own /v2x and planning-factor topics."""
    r = h1b.rig
    h1b.fresh()
    names = dict(r.node.get_node_names_and_namespaces())
    assert 'emergency_yield' in names
    pubs = sorted(t for t, _ in r.node.get_publisher_names_and_types_by_node('emergency_yield', '/'))
    clients = sorted(t for t, _ in r.node.get_client_names_and_types_by_node('emergency_yield', '/'))
    allowed_pub = ('/v2x/', '/planning/planning_factors/', '/rosout', '/parameter_events')
    bad_pub = [t for t in pubs if not t.startswith(allowed_pub)]
    record('authority', dict(publishers=pubs, clients=clients))
    assert not bad_pub, bad_pub
    assert clients == ['/control/vehicle_cmd_gate/set_stop'], clients
