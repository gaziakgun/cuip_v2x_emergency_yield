"""Real Autoware vehicle_cmd_gate integration (HIL_VALIDATION.md, "H1a development evidence").

Runs the INSTALLED autoware_vehicle_cmd_gate binary (production remaps, its reviewed parameter
file with only check_external_emergency_heartbeat set to false because there is no external
operator heartbeat here) in an ISOLATED development DDS domain, with:

* the coordinator's AutowareAdapter (the same class the yield node uses) in this process;
* the real yield_supervisor process;
* a fixture standing in for MRM state, engage, operation mode, the trajectory follower and a
  crude longitudinal plant (speed integrates the gate's output acceleration), so standstill is
  measured separately from the service response and the ownership acknowledgment.

No vehicle interface, no Autoware MRM graph, no operational topic. The test refuses to run
unless the environment is isolated (deployment.hil_isolation_refusal: ROS_LOCALHOST_ONLY=1, no
CYCLONEDDS_URI, ROS_DOMAIN_ID in [128, 232]); run it e.g. with ROS_DOMAIN_ID=129.

Measured values are printed (pytest -s) and written as JSON when GATE_EVIDENCE_FILE is set.
"""
import json
import os
import signal
import subprocess
import threading
import time

import pytest

from cuip_v2x_emergency_yield.deployment import hil_isolation_refusal

rclpy = pytest.importorskip('rclpy')
GATE_PKG = 'autoware_vehicle_cmd_gate'
SOURCE = 'cuip_v2x_emergency_yield'
WATCHDOG_SOURCE = 'cuip_v2x_emergency_yield_watchdog'
EVIDENCE = {}

if hil_isolation_refusal():
    pytest.skip('real-gate integration needs an isolated DDS environment: ' + hil_isolation_refusal(),
                allow_module_level=True)


def share(package):
    from ament_index_python.packages import PackageNotFoundError, get_package_prefix, get_package_share_directory
    try:
        return get_package_prefix(package), get_package_share_directory(package)
    except PackageNotFoundError:
        pytest.skip(f'{package} not installed', allow_module_level=True)


GATE_PREFIX, GATE_SHARE = share(GATE_PKG)
_, VEHICLE_SHARE = share('pacifica_vehicle_description')
YIELD_PREFIX, _ = share('cuip_v2x_emergency_yield')
GATE_EXE = os.path.join(GATE_PREFIX, 'lib', GATE_PKG, 'vehicle_cmd_gate_exe')
SUPERVISOR_EXE = os.path.join(YIELD_PREFIX, 'lib', 'cuip_v2x_emergency_yield', 'yield_supervisor')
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


def wait(predicate, timeout, what):
    end = time.monotonic()+timeout
    while time.monotonic() < end:
        if predicate():
            return time.monotonic()
        time.sleep(.01)
    raise AssertionError('timeout: '+what)


class Gate:
    def __init__(self, tmp):
        params = open(os.path.join(GATE_SHARE, 'config', 'vehicle_cmd_gate.param.yaml')).read()
        params = params.replace('$(var check_external_emergency_heartbeat)', 'false')
        self.params = os.path.join(tmp, 'gate.param.yaml')
        open(self.params, 'w').write(params)
        self.log = open(os.path.join(tmp, 'gate.log'), 'ab')
        self.proc = None

    def start(self):
        cmd = [GATE_EXE, '--ros-args', '-r', '__node:=vehicle_cmd_gate', '-r', '__ns:=/control',
               '--params-file', self.params,
               '--params-file', os.path.join(VEHICLE_SHARE, 'config', 'vehicle_info.param.yaml')]
        for a, b in REMAPS.items():
            cmd += ['-r', f'{a}:={b}']
        self.proc = subprocess.Popen(cmd, stdout=self.log, stderr=self.log)

    def stop(self):
        if self.proc and self.proc.poll() is None:
            os.kill(self.proc.pid, signal.SIGCONT)
            self.proc.send_signal(signal.SIGINT)
            try:
                self.proc.wait(5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()


class Supervisor:
    def __init__(self, tmp, state_file='', params=()):
        self.tmp, self.state_file, self.proc, self.params = tmp, state_file, None, list(params)

    def start(self):
        self.log = open(os.path.join(self.tmp, 'supervisor.log'), 'ab')
        cmd = [SUPERVISOR_EXE, '--ros-args', '-p', 'execute_actions:=true']
        if self.state_file:
            cmd += ['-p', f'watchdog.state_file:={self.state_file}']
        for param in self.params:
            cmd += ['-p', param]
        self.proc = subprocess.Popen(cmd, stdout=self.log, stderr=self.log)

    def kill(self):
        if self.proc and self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait()


class Fixture:
    """MRM state, engage, operation mode, trajectory follower and a longitudinal plant."""

    def __init__(self):
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from autoware_adapi_v1_msgs.msg import MrmState, OperationModeState
        from autoware_control_msgs.msg import Control
        from autoware_vehicle_msgs.msg import Engage
        from nav_msgs.msg import Odometry
        from std_msgs.msg import String
        from tier4_control_msgs.msg import IsStopped
        self.M = dict(MrmState=MrmState, OperationModeState=OperationModeState, Control=Control,
                      Engage=Engage, Odometry=Odometry, String=String)
        rclpy.init()
        self.node = rclpy.create_node('real_gate_fixture')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        pub = self.node.create_publisher
        self.mrm_pub = pub(MrmState, '/system/fail_safe/mrm_state', 1)
        self.mode_pub = pub(OperationModeState, '/system/operation_mode/state', latched)
        self.engage_pub = pub(Engage, '/autoware/engage', latched)
        self.auto_pub = pub(Control, '/control/trajectory_follower/control_cmd', 1)
        self.emergency_pub = pub(Control, '/system/emergency/control_cmd', 1)
        self.odom_pub = pub(Odometry, '/localization/kinematic_state', 1)
        self.hb_pub = pub(String, '/v2x/emergency_yield/heartbeat', 10)
        self.lock = threading.Lock()
        self.gate_state = None
        self.gate_rx = []                  # (monotonic, sources)
        self.out = None                    # last control_cmd output
        self.out_rx = 0.
        self.supervisor_status = None
        self.sup_log = []                  # (monotonic receipt, supervisor status)
        self.speed = 8.
        self.cruise = 8.
        self.mrm_emergency = False
        self.heartbeat = None              # dict(mode, own_stop, pid) or None (silent)
        self.hb_seq = 0
        self.node.create_subscription(IsStopped, '/control/vehicle_cmd_gate/is_stopped', self.on_gate, latched)
        self.node.create_subscription(Control, '/control/command/control_cmd', self.on_out, latched)
        self.node.create_subscription(String, '/v2x/emergency_yield/supervisor/status', self.on_sup, latched)
        self.node.create_timer(.02, self.step)
        self.node.create_timer(.1, self.slow)
        self.executor = MultiThreadedExecutor(num_threads=4)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        self.engage()

    def engage(self):
        self.engage_pub.publish(self.M['Engage'](engage=True))
        OMS = self.M['OperationModeState']
        self.mode_pub.publish(OMS(mode=OMS.AUTONOMOUS, is_autoware_control_enabled=True,
                                  stamp=self.node.get_clock().now().to_msg()))

    def on_gate(self, msg):
        with self.lock:
            self.gate_msg = msg
            self.gate_state = list(msg.requested_sources)
            self.gate_rx.append((time.monotonic(), list(msg.requested_sources)))
        for adapter in list(getattr(self, 'adapters', [])):
            adapter.observe(msg)

    def on_out(self, msg):
        with self.lock:
            self.out, self.out_rx = msg, time.monotonic()

    def on_sup(self, msg):
        self.supervisor_status = json.loads(msg.data)
        with self.lock:
            self.sup_log.append((time.monotonic(), self.supervisor_status))

    def step(self):
        dt = .02
        with self.lock:
            out = self.out
        if out is not None and time.monotonic()-self.out_rx < .2:
            a = out.longitudinal.acceleration
            if out.longitudinal.velocity == 0. and a >= 0.:
                a = -1.5
            self.speed = max(0., self.speed + a*dt) if a < 0 or self.speed < self.cruise else self.speed
        stamp = self.node.get_clock().now().to_msg()
        cmd = self.M['Control'](stamp=stamp)
        cmd.longitudinal.velocity, cmd.longitudinal.acceleration = self.cruise, 0.
        cmd.longitudinal.stamp = stamp
        odom = self.M['Odometry']()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, 'map', 'base_link'
        odom.pose.pose.orientation.w = 1.
        odom.twist.twist.linear.x = self.speed
        self.odom_pub.publish(odom)
        self.auto_pub.publish(cmd)
        if self.mrm_emergency:
            em = self.M['Control'](stamp=stamp)
            em.longitudinal.velocity, em.longitudinal.acceleration = 0., -2.4
            self.emergency_pub.publish(em)

    def slow(self):
        MS = self.M['MrmState']
        m = MS(stamp=self.node.get_clock().now().to_msg())
        if self.mrm_emergency:
            m.state, m.behavior = MS.MRM_OPERATING, MS.EMERGENCY_STOP
        else:
            m.state, m.behavior = MS.NORMAL, MS.NONE
        self.mrm_pub.publish(m)
        self.engage()            # the gate's engage subscription is volatile: keep repeating it
        if self.heartbeat is not None:
            from cuip_v2x_emergency_yield import heartbeat as hb
            self.hb_seq += 1
            h = self.heartbeat
            self.hb_pub.publish(self.M['String'](data=hb.encode(
                self.hb_seq, h['mode'], own_stop=h['own_stop'], watchdog_stop_adopted=False, pid=h['pid'])))

    def sources(self):
        with self.lock:
            return list(self.gate_state) if self.gate_state is not None else None

    def output(self):
        with self.lock:
            return self.out

    def adapter(self, timeouts=(1., 1.)):
        from cuip_v2x_emergency_yield.autoware_adapter import AutowareAdapter, StopAckConfig
        a = AutowareAdapter(self.node, '/control/vehicle_cmd_gate/set_stop', SOURCE, None, StopAckConfig(*timeouts))
        self.adapters = getattr(self, 'adapters', []) + [a]
        if getattr(self, 'gate_msg', None) is not None:
            a.observe(self.gate_msg)          # the latched state a new process receives at start
        assert a.client.wait_for_service(timeout_sec=10.)
        return a

    def set_stop(self, stop, source):
        """Direct set_stop (fixture cleanup and the operator-equivalent release)."""
        from tier4_control_msgs.srv import SetStop
        client = self.node.create_client(SetStop, '/control/vehicle_cmd_gate/set_stop')
        assert client.wait_for_service(timeout_sec=10.)
        future = client.call_async(SetStop.Request(stop=stop, request_source=source))
        wait(future.done, 5., 'set_stop response')
        self.node.destroy_client(client)
        return future.result()

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown()


@pytest.fixture(scope='module')
def rig(tmp_path_factory):
    tmp = str(tmp_path_factory.mktemp('real_gate'))
    gate = Gate(tmp)
    gate.start()
    fx = Fixture()
    fx.tmp, fx.gate = tmp, gate
    try:
        wait(lambda: fx.output() is not None and fx.sources() is not None, 20., 'gate output and is_stopped')
        yield fx
    finally:
        gate.stop()
        fx.close()
        path = os.environ.get('GATE_EVIDENCE_FILE')
        if path:
            with open(path, 'w') as f:
                json.dump(EVIDENCE, f, indent=1, default=str)
        print('\nREAL GATE EVIDENCE', json.dumps(EVIDENCE, indent=1, default=str))


def clean(rig):
    for source in (SOURCE, WATCHDOG_SOURCE, 'other_test_source'):
        if source in (rig.sources() or []):
            rig.set_stop(False, source)
    wait(lambda: rig.sources() == [], 5., 'clean gate')
    rig.adapters = []
    rig.mrm_emergency = False
    rig.heartbeat = None
    rig.speed = rig.cruise
    try:
        wait(lambda: rig.output().longitudinal.velocity > 0., 5., 'gate passes the auto command')
    except AssertionError:
        o = rig.output()
        raise AssertionError(f'gate does not pass the auto command: output velocity '
                             f'{o.longitudinal.velocity} accel {o.longitudinal.acceleration}, '
                             f'sources {rig.sources()}, age {time.monotonic()-rig.out_rx:.2f} s') from None


def standstill_time(rig, since, threshold=.15, confirm=1.):
    """yield_decision.py rule: localization speed below the threshold for confirm seconds."""
    below = None
    end = since+30.
    while time.monotonic() < end:
        if rig.speed < threshold:
            below = below or time.monotonic()
            if time.monotonic()-below >= confirm:
                return below-since, time.monotonic()-since
        else:
            below = None
        time.sleep(.01)
    raise AssertionError('no standstill')


# ------------------------------------------------------------------ scenarios
def test_stop_response_ownership_output_and_standstill_are_separate(rig):
    clean(rig)
    a = rig.adapter()
    t0 = time.monotonic()
    a.request(True)
    t_resp = wait(lambda: a.response_state == 'success', 2., 'response')
    t_own = wait(lambda: a.ownership_state == 'confirmed', 2., 'ownership')
    t_out = wait(lambda: rig.output().longitudinal.velocity == 0., 2., 'stop in control_cmd')
    # Jerk-limited ramp to moderate_stop_service_acceleration (-1.5 m/s^2).
    t_accel = wait(lambda: abs(rig.output().longitudinal.acceleration + 1.5) < .01, 3., 'moderate deceleration')
    first_stop_accel = rig.output().longitudinal.acceleration
    assert a.hold_confirmed and not a.faults
    below, confirmed = standstill_time(rig, t0)
    st = a.ack_status()
    EVIDENCE['stop'] = dict(response_latency_s=round(t_resp-t0, 3), ownership_latency_s=round(t_own-t0, 3),
                            control_cmd_velocity0_latency_s=round(t_out-t0, 3),
                            output_acceleration=round(first_stop_accel, 3),
                            accel_reaches_minus_1p5_s=round(t_accel-t0, 3), initial_speed_mps=rig.cruise,
                            below_0p15_after_s=round(below, 2), standstill_confirmed_after_s=round(confirmed, 2),
                            adapter=dict(response=st['response_state'], ownership=st['ownership_state']))
    assert t_resp-t0 < 1. and t_own-t0 < 1. and first_stop_accel == pytest.approx(-1.5, abs=.01)
    # Release: own stop removed, observed in the gate, auto command passes again.
    t1 = time.monotonic()
    a.request(False)
    wait(lambda: a.released, 2., 'observed release')
    t_pass = wait(lambda: rig.output().longitudinal.velocity > 0., 2., 'auto command passes')
    EVIDENCE['release'] = dict(observed_release_s=round(time.monotonic()-t1, 3),
                               control_cmd_passes_after_s=round(t_pass-t1, 3))
    assert not a.faults


def test_restarted_coordinator_adopting_its_source_gets_no_spurious_fault(rig):
    # The gate publishes is_stopped only on change: re-requesting a listed source yields no message.
    clean(rig)
    rig.set_stop(True, SOURCE)                     # left by a previous coordinator process
    wait(lambda: SOURCE in rig.sources(), 2., 'leftover source')
    a = rig.adapter()                              # the new process
    assert a.own_hold and not a.hold_confirmed
    a.request(True)
    wait(lambda: a.response_state == 'success', 2., 'response')
    time.sleep(1.5)
    a.poll()
    assert not a.faults and a.ownership_state == 'confirmed' and a.hold_confirmed
    EVIDENCE['adoption_no_spurious_fault'] = dict(ownership_basis=a.ownership_basis, faults=sorted(a.faults))


def test_other_source_in_gate_blocks_release(rig):
    clean(rig)
    a = rig.adapter()
    a.request(True)
    wait(lambda: a.hold_confirmed, 2., 'own stop')
    rig.set_stop(True, 'other_test_source')
    wait(lambda: 'other_test_source' in a.other_sources, 2., 'other source observed')
    time.sleep(1.1)
    sent = len(rig.gate_rx)
    a.request(False)
    time.sleep(.5)
    assert a.last_request['stop'] is True and SOURCE in rig.sources()
    EVIDENCE['release_rejected_other_source'] = dict(sources=rig.sources(), release_sent=False,
                                                     gate_messages_after=len(rig.gate_rx)-sent)


def test_mrm_emergency_takes_precedence_and_our_stop_stays(rig):
    clean(rig)
    a = rig.adapter()
    a.request(True)
    wait(lambda: a.hold_confirmed, 2., 'own stop')
    wait(lambda: rig.output().longitudinal.acceleration < -1.4, 3., 'moderate deceleration')
    rig.mrm_emergency = True
    wait(lambda: rig.output().longitudinal.acceleration < -2.3, 3., 'emergency command passes')
    assert SOURCE in rig.sources() and a.hold_confirmed
    rig.mrm_emergency = False
    wait(lambda: abs(rig.output().longitudinal.acceleration + 1.5) < .01, 3., 'moderate stop again')
    EVIDENCE['mrm_precedence'] = dict(emergency_output_acceleration=-2.4, own_stop_kept=True)


def test_unanswered_stop_is_a_fault_late_answer_untrusted_and_release_refused(rig):
    clean(rig)
    a = rig.adapter()
    os.kill(rig.gate.proc.pid, signal.SIGSTOP)
    try:
        t0 = time.monotonic()
        a.request(True)
        wait(lambda: (a.poll(), 'stop_response_timeout' in a.faults)[1], 3., 'response timeout fault')
        t_fault = time.monotonic()
        assert a.outcome_unknown and not a.hold_confirmed and a.future is None
    finally:
        os.kill(rig.gate.proc.pid, signal.SIGCONT)
    wait(lambda: len(a.late_responses) == 1, 5., 'late response recorded')
    wait(lambda: SOURCE in (rig.sources() or []), 3., 'late request applied by the gate')
    assert not a.hold_confirmed and a.outcome_unknown       # never trusted
    time.sleep(1.1)
    a.request(False)
    assert a.error.startswith('release refused') and SOURCE in rig.sources()
    EVIDENCE['response_timeout'] = dict(fault_after_s=round(t_fault-t0, 3), late=list(a.late_responses),
                                        gate_lists_source_after_late_apply=True, release_refused=True)


def test_gate_restart_loses_ownership_and_the_stop_is_reasserted(rig):
    clean(rig)
    a = rig.adapter()
    a.request(True)
    wait(lambda: a.hold_confirmed, 2., 'own stop')
    rig.gate.stop()
    rig.gate.start()
    wait(lambda: rig.sources() == [], 20., 'restarted gate reports no source')
    assert not a.hold_confirmed
    time.sleep(max(0., 1.05-(time.monotonic()-a.last_attempt)))
    t0 = time.monotonic()
    a.request(True)
    wait(lambda: a.hold_confirmed, 3., 'stop reasserted')
    EVIDENCE['gate_restart'] = dict(reassert_s=round(time.monotonic()-t0, 3))


def test_watchdog_stops_on_heartbeat_loss_and_releases_only_after_adoption(rig):
    clean(rig)
    sup = Supervisor(rig.tmp)
    rig.supervisor_status = None      # a previous supervisor's latched status is not this one's
    sup.start()
    try:
        rig.heartbeat = dict(mode='waiting', own_stop=False, pid=4242)
        wait(lambda: rig.supervisor_status and rig.supervisor_status.get('node_state') == 'alive', 20., 'supervisor sees node')
        t0 = time.monotonic()
        rig.heartbeat = None                                    # the yield node "dies"
        t_stop = wait(lambda: WATCHDOG_SOURCE in (rig.sources() or []), 5., 'watchdog stop in gate')
        wait(lambda: rig.output().longitudinal.velocity == 0., 2., 'stop in control_cmd')
        wait(lambda: rig.supervisor_status['stop_acknowledgment']['ownership_state'] == 'confirmed', 3., 'sup ack')
        EVIDENCE['watchdog_loss'] = dict(loss_to_gate_s=round(t_stop-t0, 3),
                                         supervisor_ack=rig.supervisor_status['stop_acknowledgment'])
        # Respawned node: own stop confirmed (adapter), heartbeat with own_stop, then adoption.
        a = rig.adapter()
        a.request(True)
        wait(lambda: a.hold_confirmed, 2., 'node own stop')
        rig.heartbeat = dict(mode='waiting', own_stop=True, pid=4243)
        t1 = time.monotonic()
        wait(lambda: WATCHDOG_SOURCE not in rig.sources(), 6., 'watchdog released after adoption')
        assert SOURCE in rig.sources()
        EVIDENCE['watchdog_adoption'] = dict(release_after_s=round(time.monotonic()-t1, 3))
    finally:
        sup.kill()
        rig.heartbeat = None


def test_watchdog_unanswered_stop_is_reported_and_retried(rig):
    clean(rig)
    sup = Supervisor(rig.tmp)
    rig.supervisor_status = None      # a previous supervisor's latched status is not this one's
    sup.start()
    try:
        rig.heartbeat = dict(mode='waiting', own_stop=False, pid=5252)
        wait(lambda: rig.supervisor_status and rig.supervisor_status.get('node_state') == 'alive', 20., 'supervisor sees node')
        os.kill(rig.gate.proc.pid, signal.SIGSTOP)
        try:
            rig.heartbeat = None
            wait(lambda: any(f['name'] == 'stop_response_timeout' for f in
                             rig.supervisor_status['stop_acknowledgment']['faults']), 6., 'supervisor fault')
            s = rig.supervisor_status
            assert s['level'] == 'ERROR' and s['alarm']
        finally:
            os.kill(rig.gate.proc.pid, signal.SIGCONT)
        wait(lambda: WATCHDOG_SOURCE in (rig.sources() or []), 5., 'stop applied after the gate resumes')
        EVIDENCE['watchdog_response_timeout'] = dict(
            faults=[f['name'] for f in rig.supervisor_status['stop_acknowledgment']['faults']],
            stop_in_gate_after_resume=True)
    finally:
        sup.kill()


def test_supervisor_loss_is_detected_by_the_coordinator_monitor(rig):
    from cuip_v2x_emergency_yield.stop_supervision import SUPERVISOR_LOST, SupervisorMonitor
    clean(rig)
    sup = Supervisor(rig.tmp)
    rig.supervisor_status = None      # a previous supervisor's latched status is not this one's
    sup.start()
    monitor = SupervisorMonitor(3., time.monotonic())
    rig.node.create_subscription(rig.M['String'], '/v2x/emergency_yield/supervisor/status',
                                 lambda m: monitor.receive(time.monotonic(), m.data), 10)
    wait(lambda: monitor.usable_for_release(time.monotonic()), 20., 'supervisor alive')
    sup.kill()
    t0 = time.monotonic()
    wait(lambda: monitor.fault(time.monotonic()) == SUPERVISOR_LOST, 6., 'supervisor lost')
    assert not monitor.usable_for_release(time.monotonic())
    EVIDENCE['supervisor_loss'] = dict(detected_after_s=round(time.monotonic()-t0, 3))


def test_restarted_supervisor_with_state_file_stops_when_node_is_silent(rig):
    clean(rig)
    state = os.path.join(rig.tmp, 'supervisor_state.json')
    sup = Supervisor(rig.tmp, state)
    rig.supervisor_status = None
    sup.start()
    try:
        rig.heartbeat = dict(mode='waiting', own_stop=False, pid=6262)
        wait(lambda: os.path.exists(state), 20., 'state file written')
        sup.kill()
        rig.heartbeat = None                                    # node and supervisor gone together
        time.sleep(.2)
        assert WATCHDOG_SOURCE not in rig.sources()
        rig.supervisor_status = None
        sup.start()
        t0 = time.monotonic()
        wait(lambda: WATCHDOG_SOURCE in (rig.sources() or []), 20., 'restarted supervisor stops')
        assert 'supervisor restarted' in rig.supervisor_status['latch_reason']
        EVIDENCE['supervisor_restart_state'] = dict(stop_after_restart_s=round(time.monotonic()-t0, 3),
                                                    reason=rig.supervisor_status['latch_reason'])
    finally:
        sup.kill()
        clean(rig)


# ------------------------------------------------------------------ finding F5 (2026-12-14)
# A set_stop retry must never restart an outstanding acknowledgment deadline (HIL_VALIDATION.md
# §11.2, §12). CLOCK_MONOTONIC is shared by this process and the supervisor process, so the
# supervisor's fault time ('since') and this process's receipt times are comparable.
HIDDEN_IS_STOPPED = 'watchdog.stop_status_topic:=/real_gate_test/is_stopped_hidden'


def sup_ack_log(rig, since):
    with rig.lock:
        return [(t, s['stop_acknowledgment']) for t, s in rig.sup_log
                if t >= since and s.get('stop_acknowledgment')]


def distinct(times, tol=.1):
    """Request times from status receipts (receipt - request_age_s); one request within tol."""
    out = []
    for t in sorted(times):
        if not out or t-out[-1] > tol:
            out.append(t)
    return out


def latch_supervisor(rig, sup, pid):
    rig.supervisor_status = None
    with rig.lock:
        rig.sup_log = []
    sup.start()
    rig.heartbeat = dict(mode='waiting', own_stop=False, pid=pid)
    wait(lambda: rig.supervisor_status and rig.supervisor_status.get('node_state') == 'alive', 20.,
         'supervisor sees node')
    t0 = time.monotonic()
    rig.heartbeat = None
    return t0


def test_watchdog_ownership_timeout_is_on_time_and_not_restarted_by_retries(rig):
    """The gate applies the watchdog stop, but the supervisor cannot observe is_stopped."""
    clean(rig)
    sup = Supervisor(rig.tmp, params=[HIDDEN_IS_STOPPED])
    try:
        t0 = latch_supervisor(rig, sup, 7171)
        wait(lambda: WATCHDOG_SOURCE in (rig.sources() or []), 5., 'gate applies the watchdog stop')
        wait(lambda: any(f['name'] == 'stop_ownership_timeout'
                         for f in rig.supervisor_status['stop_acknowledgment']['faults']), 5., 'ownership fault')
        log = sup_ack_log(rig, t0)
        first = next((t, a) for t, a in log if a['response_state'] == 'success' and a['request'] is True)
        t_req = first[0]-first[1]['request_age_s']
        t_resp = t_req+first[1]['response_latency_s']
        fault = next(f['since'] for f in log[-1][1]['faults'] if f['name'] == 'stop_ownership_timeout')
        # Requests seen before the fault (request time = receipt - request_age_s).
        requests = distinct(t-a['request_age_s'] for t, a in log if a['request_age_s'] is not None
                            and t-a['request_age_s'] < fault-.01)
        e = dict(request_to_response_s=round(t_resp-t_req, 3), response_to_ownership_fault_s=round(fault-t_resp, 3),
                 requests_before_fault=len(requests), sources=rig.sources())
        EVIDENCE['f5_watchdog_ownership_timeout'] = e
        assert abs(e['response_to_ownership_fault_s']-1.) <= .1 and e['response_to_ownership_fault_s'] > 1., e
        assert len(requests) == 1, (e, requests)
        assert rig.supervisor_status['alarm'] and rig.supervisor_status['level'] == 'ERROR'
    finally:
        sup.kill()
        rig.heartbeat = None


def test_watchdog_repeated_ownership_failures_are_bounded(rig):
    clean(rig)
    sup = Supervisor(rig.tmp, params=[HIDDEN_IS_STOPPED])
    try:
        t0 = latch_supervisor(rig, sup, 7272)
        wait(lambda: rig.supervisor_status['stop_acknowledgment'].get('retry_blocked') ==
             'fault retry budget exhausted', 12., 'retry budget exhausted')
        time.sleep(2.5)
        log = sup_ack_log(rig, t0)
        requests = distinct(t-a['request_age_s'] for t, a in log if a['request_age_s'] is not None)
        ack = rig.supervisor_status['stop_acknowledgment']
        gaps = [round(b-a, 3) for a, b in zip(requests, requests[1:])]
        e = dict(requests=len(requests), gaps_s=gaps, fault_retries=ack['fault_retries'],
                 faults=[f['name'] for f in ack['faults']], unanswered=ack['unanswered_requests'],
                 stop_in_gate=WATCHDOG_SOURCE in rig.sources())
        EVIDENCE['f5_watchdog_repeated_ownership_failures'] = e
        assert ack['fault_retries'] == ack['max_fault_retries'] == 5 and len(requests) == 6, e
        assert min(gaps) >= 1., e
        assert e['faults'] == ['stop_ownership_timeout'] and e['stop_in_gate'] and e['unanswered'] == 0, e
    finally:
        sup.kill()
        rig.heartbeat = None


def test_watchdog_frozen_gate_bounds_unanswered_requests(rig):
    clean(rig)
    sup = Supervisor(rig.tmp)
    try:
        rig.supervisor_status = None
        sup.start()
        rig.heartbeat = dict(mode='waiting', own_stop=False, pid=7373)
        wait(lambda: rig.supervisor_status and rig.supervisor_status.get('node_state') == 'alive', 20.,
             'supervisor sees node')
        os.kill(rig.gate.proc.pid, signal.SIGSTOP)
        try:
            t0 = time.monotonic()
            rig.heartbeat = None
            peak = 0
            while time.monotonic()-t0 < 5.:
                peak = max(peak, rig.supervisor_status['stop_acknowledgment']['unanswered_requests'])
                time.sleep(.02)
            ack = rig.supervisor_status['stop_acknowledgment']
        finally:
            os.kill(rig.gate.proc.pid, signal.SIGCONT)
        wait(lambda: WATCHDOG_SOURCE in (rig.sources() or []), 5., 'stop applied after the gate resumes')
        wait(lambda: rig.supervisor_status['stop_acknowledgment']['unanswered_requests'] == 0, 5., 'late answers')
        late = rig.supervisor_status['stop_acknowledgment']['late_responses']
        e = dict(peak_unanswered=peak, blocked_while_frozen=ack['retry_blocked'], late_responses=len(late),
                 faults=[f['name'] for f in rig.supervisor_status['stop_acknowledgment']['faults']])
        EVIDENCE['f5_watchdog_frozen_gate'] = e
        assert peak == 2 and ack['retry_blocked'] == 'unanswered requests' and len(late) == 2, e
        assert 'stop_response_timeout' in e['faults'], e
    finally:
        sup.kill()
        rig.heartbeat = None


def test_coordinator_ownership_timeout_is_on_time_with_the_real_gate(rig):
    """The coordinator adapter driven like the node (poll + request every 0.1 s) while it cannot
    observe is_stopped: the real gate answers and applies the stop."""
    clean(rig)
    a = rig.adapter()
    rig.adapters = []                     # is_stopped is no longer delivered to this adapter
    t_resp, dispatched_before_fault = None, None
    end = time.monotonic()+4.
    while time.monotonic() < end and 'stop_ownership_timeout' not in a.faults:
        a.poll()
        a.request(True)
        if t_resp is None and a.response_state == 'success':
            t_resp = a.response_time
        time.sleep(.1)
    dispatched_before_fault = a.dispatch_count - (1 if a.fault_retries else 0)
    fault = a.faults['stop_ownership_timeout']['since']
    measured = fault - t_resp
    e = dict(response_to_ownership_fault_s=round(measured, 3), dispatched_before_fault=dispatched_before_fault,
             gate_lists_source=SOURCE in rig.sources())
    EVIDENCE['f5_coordinator_ownership_timeout'] = e
    # Intent: the fault is never early (the adapter raises it only when the raw elapsed time is > 1.0 s) and
    # comes at the first poll after the deadline (the loop polls every 0.1 s). The measurement uses the fault's
    # `since`, which the adapter stores ROUNDED TO 1 ms, against the raw response time, so it equals the raw
    # elapsed time to within +/- 0.5 ms. Both bounds allow exactly that quantization and nothing more. (The old
    # strict `1. < round(..., 3)` failed on a correct fault 1.000034 s after the response, read as 1.000.)
    QUANTUM = .0005
    assert 1. - QUANTUM <= measured <= 1.1 + QUANTUM, e
    assert dispatched_before_fault == 1 and e['gate_lists_source'], e


# ------------------------------------------------------------------ supervisor gate trust (2026-12-14)
# The supervisor accepts is_stopped only from the single trusted publisher (HIL_VALIDATION.md §1.5).
# With a foreign publisher present this fixture's own is_stopped view is not trustworthy either, so
# the real gate is judged by its output: the moderate-stop deceleration while a stop source is applied
# (the velocity field ramps to 0 over ~1.6 s, the H1a artifact, so it is not used here).
def gate_stopping(rig):
    o = rig.output()
    return o is not None and o.longitudinal.acceleration <= -1.4 and time.monotonic()-rig.out_rx < .3


def test_watchdog_foreign_is_stopped_publisher_cannot_confirm_adopt_or_release(rig):
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from tier4_control_msgs.msg import IsStopped
    clean(rig)
    sup = Supervisor(rig.tmp)
    foreign = None
    try:
        latch_supervisor(rig, sup, 8181)
        wait(lambda: rig.supervisor_status.get('stop_held_in_gate') is True and
             rig.supervisor_status['stop_acknowledgment']['ownership_state'] == 'confirmed', 5., 'watchdog stop held')
        assert rig.supervisor_status['message'].startswith('stop held')
        wait(lambda: gate_stopping(rig), 3., 'gate applies the watchdog stop')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        foreign = rig.node.create_publisher(IsStopped, '/control/vehicle_cmd_gate/is_stopped', latched)
        t0 = time.monotonic()
        # The foreign publisher claims the yield node's source; the node "is back" with its own stop.
        foreign.publish(IsStopped(data=True, requested_sources=[WATCHDOG_SOURCE, SOURCE]))
        rig.heartbeat = dict(mode='waiting', own_stop=True, pid=8182)
        t_unknown = wait(lambda: rig.supervisor_status.get('gate_state_unknown'), 3., 'gate state unknown')
        end = t0+4.                                   # adopt_hold_s is 1 s
        while time.monotonic() < end:
            o = rig.output()
            assert gate_stopping(rig), ('watchdog stop released on foreign is_stopped', o.longitudinal.velocity,
                                        o.longitudinal.acceleration, round(time.monotonic()-rig.out_rx, 3))
            assert rig.supervisor_status['alarm'], 'adopted on foreign is_stopped'
            assert not rig.supervisor_status['message'].startswith('stop held')
            time.sleep(.05)
        st = rig.supervisor_status
        e = dict(unknown_after_s=round(t_unknown-t0, 3), gate_state_unknown=st['gate_state_unknown'],
                 stop_held_in_gate=st['stop_held_in_gate'], message=st['message'][:120],
                 release_blocked=st['release_blocked'],
                 faults=[f['name'] for f in st['stop_acknowledgment']['faults']],
                 ownership=st['stop_acknowledgment']['ownership_state'], gate_output_stopped=gate_stopping(rig))
        EVIDENCE['gate_trust_foreign_publisher'] = e
        assert st['stop_held_in_gate'] is None and e['gate_output_stopped'], e
        # Ambiguous ownership is explicitly faulted, never confirmed.
        # (a bounded protective retry may be awaiting its own deadline: never 'confirmed').
        assert 'stop_ownership_timeout' in e['faults'] and e['ownership'] != 'confirmed', e
    finally:
        if foreign is not None:
            rig.node.destroy_publisher(foreign)
        sup.kill()
        rig.heartbeat = None


def test_watchdog_gate_disappearance_and_restart(rig):
    clean(rig)
    sup = Supervisor(rig.tmp)
    try:
        latch_supervisor(rig, sup, 8282)
        wait(lambda: rig.supervisor_status.get('stop_held_in_gate') is True, 5., 'watchdog stop held')
        t0 = time.monotonic()
        rig.gate.stop()
        t_unknown = wait(lambda: 'disappeared' in (rig.supervisor_status.get('gate_state_unknown') or ''), 3.,
                         'gate state unknown after the gate is gone')
        st = rig.supervisor_status
        assert st['stop_held_in_gate'] is None and st['message'].startswith('stop requested, NOT confirmed'), st
        t1 = time.monotonic()
        rig.gate.start()
        t_held = wait(lambda: rig.supervisor_status.get('stop_held_in_gate') is True, 20.,
                      'watchdog stop reasserted on the restarted gate')
        wait(lambda: gate_stopping(rig), 3., 'restarted gate applies the watchdog stop')
        st = rig.supervisor_status
        EVIDENCE['gate_trust_gate_restart'] = dict(
            unknown_after_gate_stop_s=round(t_unknown-t0, 3), held_after_gate_start_s=round(t_held-t1, 3),
            message=st['message'][:80], faults=[f['name'] for f in st['stop_acknowledgment']['faults']],
            ownership=st['stop_acknowledgment']['ownership_state'])
        assert st['message'].startswith('stop held')
    finally:
        sup.kill()
        rig.heartbeat = None
        clean(rig)
