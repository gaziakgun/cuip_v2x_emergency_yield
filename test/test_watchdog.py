"""Watchdog (fail-safe if the yield node dies): heartbeat modes, supervisor logic, node-side
adoption of the watchdog stop, launch wiring and profiles. README "Yield node watchdog"."""
import ast
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
import yaml

from cuip_v2x_emergency_yield import heartbeat as hb
from cuip_v2x_emergency_yield.yield_supervisor import ERROR, OK, WARN, Watchdog, WatchdogConfig

from test_native_node import boundary  # noqa: F401  (mocked ROS boundary fixture)

PACKAGE = Path(__file__).resolve().parents[1]
T = .5
PROFILES = sorted(p.name for p in (PACKAGE/'config').glob('*.yaml'))


def beat(mode, pid=100, seq=1, own_stop=False):
    return hb.encode(seq, mode, own_stop=own_stop, watchdog_stop_adopted=False, pid=pid)


def dog(**kw):
    w = Watchdog(WatchdogConfig(**kw))
    w.gate([])
    return w


def run(w, t0, t1, dt=.05):
    out = None
    t = t0
    while t <= t1+1e-9:
        out = w.step(t)
        t += dt
    return out


# ------------------------------------------------------------------ heartbeat
def test_heartbeat_roundtrip_and_malformed_is_rejected():
    d = hb.decode(hb.encode(3, hb.SCENE, own_stop=True, watchdog_stop_adopted=True, tracks=[dict(station=19)], pid=7))
    assert d['mode'] == hb.SCENE and d['own_stop'] and d['watchdog_stop_adopted'] and d['pid'] == 7
    for bad in ('', 'null', '{}', json.dumps(dict(seq=1, mode='parked')), json.dumps(dict(seq='1', mode='idle'))):
        assert hb.decode(bad) is None
    with pytest.raises(ValueError):
        hb.encode(1, 'bogus', own_stop=False, watchdog_stop_adopted=False)


def test_node_mode_priority():
    m = lambda **kw: hb.node_mode(**dict(dict(inhibited=False, yield_active=False), **kw))
    assert m() == hb.IDLE and m(known=True) == hb.MONITORING
    assert m(known=True, approaching=True) == hb.APPROACHING
    assert m(approaching=True, own_limit=True) == hb.HOLD
    assert m(move_over_state='HOLD_CLEARANCE') == hb.HOLD
    for state in ('APPROACH', 'PASSING', 'STOP_ALONGSIDE', 'RESUME'):
        assert m(move_over_state=state, own_limit=True) == hb.SCENE
    assert m(yield_active=True, move_over_state='APPROACH') == hb.YIELD_ACTIVE
    assert m(inhibited=True, yield_active=True) == hb.INHIBITED
    # In-lane yield phases; the SRM-timeout hold; a native pull-over (no in-lane state).
    for state, mode in (('STOPPING', hb.STOPPING), ('WAITING_FOR_AMBULANCE', hb.WAITING),
                        ('RESUMING', hb.RESUMING), (None, hb.YIELD_ACTIVE)):
        assert m(yield_active=True, yield_state=state, known=True) == mode
    assert m(yield_active=True, yield_state='WAITING_FOR_AMBULANCE', srm_hold=True) == hb.HOLD
    assert m(srm_hold=True, known=True) == hb.MONITORING          # the hold only exists during a yield
    assert set(hb.NON_PROTECTIVE) == {hb.IDLE, hb.MONITORING, hb.INHIBITED}
    assert set(hb.PROTECTIVE) == {hb.STOPPING, hb.WAITING, hb.RESUMING, hb.HOLD, hb.YIELD_ACTIVE, hb.SCENE,
                                  hb.APPROACHING, hb.PULLING_OVER, hb.ON_SHOULDER, hb.RETURNING}


def test_legacy_approaching():
    f = hb.legacy_approaching
    assert f(False, 50., 5., 150., True)                 # trigger confirmation running
    assert not f(False, 50., 5., 150., False)            # no fresh SRM
    assert f(True, 140., -3., 150., False)               # inside the release radius
    assert f(True, 400., 2., 150., False)                # closing
    assert not f(True, 400., -2., 150., False) and not f(True, 400., None, 150., False)


# ------------------------------------------------------------------ supervisor logic
@pytest.mark.parametrize('mode', [hb.IDLE, hb.MONITORING, hb.INHIBITED])
def test_never_stops_when_the_node_dies_while_idle_monitoring_or_inhibited(mode):
    w = dog()
    w.heartbeat(0., beat(mode))
    assert run(w, 0., 600.) is None and not w.latched
    level, message = w.level(600.)
    assert level == WARN and 'no stop' in message
    assert [e for e in w.events if e[0] == ERROR] == []
    assert sum(1 for e in w.events if 'missing' in e[1]) == 1          # one warning per loss


@pytest.mark.parametrize('mode', hb.PROTECTIVE)
def test_stops_and_alarms_after_the_timeout_in_every_protective_mode(mode):
    w = dog()
    w.heartbeat(0., beat(mode))
    assert w.step(.45) is None and not w.latched
    assert w.step(.55) is True and w.latched
    level, message = w.level(.55)
    assert level == ERROR and mode in message
    assert any(level == ERROR and 'ALARM' in text for level, text in w.events)


def test_the_stop_has_no_timeout_and_stays_without_the_node():
    w = dog()
    w.heartbeat(0., beat(hb.SCENE))
    assert run(w, 0., 3600.) is True and w.latched


def test_release_only_after_the_node_is_back_holds_its_own_stop_and_the_gate_shows_it():
    w = dog(adopt_hold_s=1.)
    w.heartbeat(0., beat(hb.YIELD_ACTIVE))
    w.step(1.)
    w.gate([hb.WATCHDOG_SOURCE])
    # Respawned node, not yet holding its own stop.
    t = 3.
    for k in range(40):
        w.heartbeat(t, beat(hb.YIELD_ACTIVE, pid=200, seq=k+1))
        assert w.step(t) is True
        t += .1
    # Node reports its own stop, but the gate does not show it yet.
    for k in range(20):
        w.heartbeat(t, beat(hb.YIELD_ACTIVE, pid=200, seq=50+k, own_stop=True))
        assert w.step(t) is True
        t += .1
    w.gate([hb.WATCHDOG_SOURCE, hb.YIELD_SOURCE])
    start = t
    released = None
    for k in range(30):
        w.heartbeat(t, beat(hb.YIELD_ACTIVE, pid=200, seq=80+k, own_stop=True))
        out = w.step(t)
        if out is False and released is None:
            released = t
        t += .1
    assert released is not None and 1. <= released-start <= 1.15
    assert not w.latched and w.level(t)[0] == OK


def test_adoption_timer_restarts_when_the_heartbeat_drops_again():
    w = dog(adopt_hold_s=1.)
    w.heartbeat(0., beat(hb.HOLD))
    w.step(1.)
    w.gate([hb.WATCHDOG_SOURCE, hb.YIELD_SOURCE])
    w.heartbeat(2., beat(hb.YIELD_ACTIVE, pid=2, own_stop=True))
    w.step(2.)
    w.step(2.9)            # missing again (> 0.5 s): adoption interrupted
    # Back again: the adoption time counts from the first fresh step after the gap.
    w.heartbeat(3., beat(hb.YIELD_ACTIVE, pid=2, seq=2, own_stop=True))
    assert w.step(3.1) is True
    w.heartbeat(3.5, beat(hb.YIELD_ACTIVE, pid=2, seq=3, own_stop=True))
    assert w.step(3.55) is True
    w.heartbeat(4.0, beat(hb.YIELD_ACTIVE, pid=2, seq=4, own_stop=True))
    assert w.step(4.05) is True                  # 0.95 s < adopt_hold_s
    w.heartbeat(4.1, beat(hb.YIELD_ACTIVE, pid=2, seq=5, own_stop=True))
    assert w.step(4.15) is False


def test_operator_reset_releases_and_does_not_relatch_in_the_same_loss():
    w = dog()
    w.heartbeat(0., beat(hb.SCENE))
    w.step(1.)
    w.gate([hb.WATCHDOG_SOURCE])
    assert w.reset(2.) is True
    assert run(w, 2., 100.) is False             # releases its leftover source, no relatch
    assert not w.latched and w.level(100.)[0] == WARN
    # The node comes back, protects again and dies again: a new episode latches.
    w.gate([])
    w.heartbeat(101., beat(hb.APPROACHING, pid=5))
    assert w.step(101.) is None
    assert w.step(101.6) is True


def test_supervisor_restart_keeps_a_held_watchdog_stop():
    w = Watchdog(WatchdogConfig())
    w.gate([hb.WATCHDOG_SOURCE])
    assert w.step(0.) is True and w.latched and 'supervisor start' in w.latch_reason


def test_without_execute_actions_alarm_only():
    w = dog(execute_actions=False)
    w.heartbeat(0., beat(hb.YIELD_ACTIVE))
    assert w.step(1.) is None and w.latched
    level, message = w.level(1.)
    assert level == ERROR and 'execute_actions false' in message


def test_a_restart_faster_than_the_timeout_still_latches():
    w = dog()
    w.heartbeat(0., beat(hb.HOLD, pid=1))
    w.heartbeat(.3, beat(hb.IDLE, pid=2))
    assert w.step(.35) is True and 'restarted' in w.latch_reason


def test_malformed_heartbeats_count_as_missing():
    w = dog()
    w.heartbeat(0., beat(hb.APPROACHING))
    for k in range(10):
        w.heartbeat(.1*k, 'not json')
    assert w.step(.6) is True and w.malformed == 10


def test_never_seen_node_is_a_warning_without_stop():
    w = dog()
    assert run(w, 0., 30.) is None and w.level(30.)[0] == WARN


def test_config_validation():
    for kw in (dict(timeout_s=0.), dict(adopt_hold_s=-1.), dict(timeout_s=float('nan'))):
        with pytest.raises(ValueError):
            WatchdogConfig(**kw)


def test_supervisor_module_is_minimal():
    """No classifier, map or planning imports in the supervisor (only heartbeat.py)."""
    tree = ast.parse((PACKAGE/'cuip_v2x_emergency_yield/yield_supervisor.py').read_text())
    imported = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom):
            imported.add(node.module or '')
        elif isinstance(node, ast.Import):
            imported.update(a.name for a in node.names)
    own = {m for m in imported if not m.startswith(('rclpy', 'std_', 'diagnostic_msgs', 'tier4_control_msgs'))}
    assert own <= {'collections', 'dataclasses', 'json', 'math', 'os', 'signal', 'time', 'heartbeat',
                   'action_authority', 'stop_supervision', 'deployment', 'hil_safety', 'nav_msgs.msg'}, own
    # hil_safety (Architecture C, 2026-12-18: arming, H2 lock, Y6) is pure: math only.
    tree = ast.parse((PACKAGE/'cuip_v2x_emergency_yield/hil_safety.py').read_text())
    deps = {n.module or '' for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)} | \
        {a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
    assert deps <= {'math'}, deps
    # stop_supervision (2026-12-11, shared fault names) is pure: json and math only.
    tree = ast.parse((PACKAGE/'cuip_v2x_emergency_yield/stop_supervision.py').read_text())
    deps = {n.module or '' for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)} | \
        {a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
    assert deps <= {'json', 'math'}, deps
    # action_authority (2026-12-10 hardening) must itself stay minimal: stdlib and rcl_interfaces.
    tree = ast.parse((PACKAGE/'cuip_v2x_emergency_yield/action_authority.py').read_text())
    deps = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom):
            deps.add(node.module or '')
        elif isinstance(node, ast.Import):
            deps.update(a.name for a in node.names)
    assert deps <= {'collections', 'time', 'rcl_interfaces.msg'}, deps


# ------------------------------------------------------------------ yield node side
def make_node(boundary, **params):
    from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
    boundary.overrides.update(params)
    return EmergencyYieldNode()


def beats(boundary):
    return [hb.decode(m.data) for m in boundary.pubs.get(hb.HEARTBEAT_TOPIC, [])]


def test_node_publishes_one_heartbeat_per_tick_idle_without_srm(boundary):
    from test_native_node import feed
    node = make_node(boundary)
    feed(node, boundary, 10., ambulance_x=None)
    before = len(beats(boundary))
    node.tick()
    out = beats(boundary)
    assert len(out) == before+1 and out[-1]['seq'] == out[-2]['seq']+1
    assert out[-1]['pid'] is not None


def test_node_heartbeat_approaching_then_stopping_legacy(boundary):
    from test_native_node import feed
    node = make_node(boundary, execute_actions=True)
    feed(node, boundary, 10., ego_x=0., ambulance_x=60.)
    assert beats(boundary)[-1]['mode'] in (hb.APPROACHING, hb.STOPPING)
    for k in range(10):
        feed(node, boundary, 10.1+.1*k, ego_x=0., ambulance_x=60.)
    assert node.policy.active and node.policy.state == 'STOPPING' and beats(boundary)[-1]['mode'] == hb.STOPPING


def test_node_heartbeat_reports_the_in_lane_yield_phases_and_the_srm_hold(boundary):
    """Every in-lane yield phase is a protective heartbeat mode (the supervisor stops the
    ego if the node dies in it); the SRM-timeout hold reports hold."""
    from test_native_node import feed
    node = make_node(boundary, execute_actions=True)
    feed(node, boundary, 10.)
    obs = node.observe(10.)
    node.policy.active = True
    for state, mode in (('STOPPING', hb.STOPPING), ('WAITING_FOR_AMBULANCE', hb.WAITING),
                        ('RESUMING', hb.RESUMING)):
        node.policy.state = state
        assert node.heartbeat_mode(obs)[0] == mode and mode in hb.PROTECTIVE
    node.policy.state = 'WAITING_FOR_AMBULANCE'
    import dataclasses
    node.srm_hold.status = dataclasses.replace(node.srm_hold.status, active=True)
    assert node.heartbeat_mode(obs)[0] == hb.HOLD
    node.actions_inhibited = True
    assert node.heartbeat_mode(obs)[0] == hb.INHIBITED


def test_node_adopts_a_watchdog_stop_and_requests_its_own(boundary):
    from tier4_control_msgs.msg import IsStopped
    from test_native_node import feed
    node = make_node(boundary, execute_actions=True)
    feed(node, boundary, 10.)
    node.on_stop(IsStopped(data=True, requested_sources=[hb.WATCHDOG_SOURCE]))
    assert node.policy.active and node.watchdog_stop_adopted
    assert node.context_changed and any('watchdog' in r for r in node.context_change_reasons)
    node.tick()
    client = boundary.clients['/control/vehicle_cmd_gate/set_stop']
    assert client.requests and client.requests[-1].stop is True
    assert client.requests[-1].request_source == hb.YIELD_SOURCE
    last = beats(boundary)[-1]
    assert last['mode'] == hb.STOPPING and last['watchdog_stop_adopted'] and not last['own_stop']


def test_adopted_watchdog_stop_needs_the_operator_reset(boundary):
    from tier4_control_msgs.msg import IsStopped
    from test_native_node import feed
    node = make_node(boundary, execute_actions=True)
    feed(node, boundary, 10.)
    node.on_stop(IsStopped(data=True, requested_sources=[hb.WATCHDOG_SOURCE]))
    r = node.release_yield(None, NS(success=None, message=''))
    assert not r.success and 'reset_stop --confirm-scene-clear' in r.message


def test_node_without_watchdog_ignores_the_watchdog_source(boundary):
    from tier4_control_msgs.msg import IsStopped
    from test_native_node import feed
    node = make_node(boundary, execute_actions=True, **{'watchdog.enabled': False})
    feed(node, boundary, 10.)
    node.on_stop(IsStopped(data=True, requested_sources=[hb.WATCHDOG_SOURCE]))
    assert not node.policy.active and hb.HEARTBEAT_TOPIC not in boundary.pubs


# ------------------------------------------------------------------ launch and profiles
def load_launch():
    spec = importlib.util.spec_from_file_location('ey_launch', PACKAGE/'launch/emergency_yield.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def launch_actions(params_file):
    pytest.importorskip('launch_ros')
    from launch import LaunchContext
    module = load_launch()
    ctx = LaunchContext()
    import yaml
    # Active start of a named vehicle profile needs its authorization (vehicle.launch.py passes it).
    declared = yaml.safe_load(open(params_file))['/**']['ros__parameters'].get('deployment_profile', '')
    for key, value in dict(deployment_profile='', authorize_active=declared,
                           params_file=str(params_file), use_sim_time='false', vehicle_model='', vehicle_info_file='',
                           planner_parameters_file='', execute_actions='true', pull_over_enabled='',
                           native_pull_over_enabled='', native_pull_over_dry_run='',
                           native_pull_over_route_actions='', start_map_observer='false').items():
        ctx.launch_configurations[key] = value
    return module.nodes(ctx)


@pytest.mark.parametrize('profile', PROFILES)
def test_launch_starts_the_supervisor_first_and_respawns_the_yield_node(profile):
    from launch.actions import RegisterEventHandler
    actions = launch_actions(PACKAGE/'config'/profile)
    nodes = [a for a in actions if type(a).__name__ == 'Node' and a.node_executable != 'map_observer']
    assert [n.node_executable for n in nodes] == ['yield_supervisor']        # the yield node is not started directly
    handler = next(a for a in actions if isinstance(a, RegisterEventHandler)).event_handler
    assert handler.handle_once
    started = handler._OnActionEventBase__actions_on_event
    yield_node = next(a for a in started if getattr(a, 'node_executable', None) == 'emergency_yield')
    assert yield_node._ExecuteLocal__respawn is True and yield_node._ExecuteLocal__respawn_delay == 12.
    assert nodes[0]._ExecuteLocal__respawn is True
    # Longer than the Cyclone DDS participant lease (10 s): a respawn inside it is a
    # duplicated node for Autoware (ERROR -> MRM), seen in the sim kill -9 test.
    assert nodes[0]._ExecuteLocal__respawn_delay == 12. > 10.


def test_launch_without_watchdog_starts_only_the_yield_node(tmp_path):
    params = yaml.safe_load((PACKAGE/'config/vehicle_in_lane_stop.yaml').read_text())
    params['/**']['ros__parameters']['watchdog']['enabled'] = False
    path = tmp_path/'p.yaml'
    path.write_text(yaml.safe_dump(params))
    nodes = [a for a in launch_actions(path) if type(a).__name__ == 'Node']
    assert [n.node_executable for n in nodes] == ['emergency_yield']
    assert nodes[0]._ExecuteLocal__respawn is False


def test_profiles_are_found():
    assert {'emergency_yield.yaml', 'vehicle_in_lane_stop.yaml', 'vehicle_native_pull_over.yaml'} <= set(PROFILES)


@pytest.mark.parametrize('profile', PROFILES)
def test_watchdog_is_on_in_every_profile(profile):
    w = yaml.safe_load((PACKAGE/'config'/profile).read_text())['/**']['ros__parameters']['watchdog']
    assert w['enabled'] is True and w['timeout_s'] == .5 and w['source'] == hb.WATCHDOG_SOURCE
    assert set('watchdog.'+k for k in w) <= set(hb.WATCHDOG_DEFAULTS)


def test_reset_stop_knows_the_watchdog_source():
    text = (PACKAGE/'cuip_v2x_emergency_yield/reset_stop.py').read_text()
    assert repr(hb.WATCHDOG_SOURCE) in text and '/emergency_yield_supervisor/reset' in text


def test_supervisor_is_installed():
    assert 'scripts/yield_supervisor' in (PACKAGE/'CMakeLists.txt').read_text()
    assert (PACKAGE/'scripts/yield_supervisor').stat().st_mode & 0o111
    assert '<exec_depend>diagnostic_msgs</exec_depend>' in (PACKAGE/'package.xml').read_text()



def test_reset_stop_inhibits_a_running_coordinator_from_a_fresh_process():
    """reset_stop must find a running coordinator although its own participant has
    just started (sim: a one-shot graph snapshot missed it; the stop was released
    without prepare_reset and the coordinator stopped again at once). A real fresh
    process against a fake gate and a fake coordinator, three times."""
    import os
    import subprocess
    import sys
    import threading
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_srvs.srv import Trigger
    from tier4_control_msgs.msg import IsStopped
    from tier4_control_msgs.srv import SetStop

    ctx = rclpy.Context()
    rclpy.init(context=ctx)
    sources = set()
    prepared = []
    gate = Node('vehicle_cmd_gate_fake', context=ctx)
    coord = Node('emergency_yield', context=ctx)
    pub = gate.create_publisher(IsStopped, '/control/vehicle_cmd_gate/is_stopped',
                                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def publish():
        pub.publish(IsStopped(data=bool(sources), requested_sources=sorted(sources)))

    def set_stop(req, res):
        (sources.add if req.stop else sources.discard)(req.request_source)
        publish()
        res.status.success = True
        return res

    def prepare(req, res):
        prepared.append(True)
        res.success = True
        return res
    gate.create_service(SetStop, '/control/vehicle_cmd_gate/set_stop', set_stop)
    coord.create_service(Trigger, '/v2x/emergency_yield/prepare_reset', prepare)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(gate)
    ex.add_node(coord)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    try:
        for _ in range(3):
            sources.add(hb.YIELD_SOURCE)
            publish()
            prepared.clear()
            out = subprocess.run(
                [sys.executable, '-c', 'import sys; from cuip_v2x_emergency_yield.reset_stop import main; '
                 'main(sys.argv[1:])', '--confirm-scene-clear'],
                capture_output=True, text=True, timeout=60, env=dict(os.environ))
            assert out.returncode == 0, out.stderr[-800:]
            result = json.loads(out.stdout.strip().splitlines()[-1])
            assert prepared, 'stop released without inhibiting the running coordinator'
            assert result['coordinator_inhibited'] is True and hb.YIELD_SOURCE not in sources
            assert result['watchdog'] == 'not running'
    finally:
        ex.shutdown()
        gate.destroy_node()
        coord.destroy_node()
        rclpy.shutdown(context=ctx)


def test_reset_stop_presence_waits_for_the_service_not_a_graph_snapshot():
    """Deterministic form of the sim race: the graph snapshot is still empty (fresh
    participant), the coordinator's service is discovered within the wait."""
    from cuip_v2x_emergency_yield.reset_stop import StopReset
    waits = []

    class Client:
        def __init__(self, up):
            self.up = up

        def wait_for_service(self, timeout_sec):
            waits.append(timeout_sec)
            return self.up
    for up, snapshot, expected in ((True, [], True), (False, [], False),
                                   (False, [('emergency_yield', '/')], True)):
        fake = NS(create_client=lambda kind, name, up=up: Client(up), destroy_client=lambda c: None,
                  get_node_names_and_namespaces=lambda snapshot=snapshot: snapshot)
        assert StopReset.present(fake, '/v2x/emergency_yield/prepare_reset', 'emergency_yield') is expected
    assert waits and all(w >= 3. for w in waits)


@pytest.mark.parametrize('gap_s', [.003, .005, .01])
def test_supervisor_exits_cleanly_on_a_repeated_sigint(gap_s):
    """Sim (in-lane run 6): ros2 launch sent SIGINT to the supervisor while a signal to
    the process group had already reached it; the second KeyboardInterrupt hit
    destroy_node (traceback, exit code -2). A real process, a second SIGINT gap_s after
    the first (the old code failed every time for gaps of 1-20 ms)."""
    import os
    import signal
    import subprocess
    import sys
    import time
    proc = subprocess.Popen(
        [sys.executable, '-c', 'from cuip_v2x_emergency_yield.yield_supervisor import main; main()'],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=dict(os.environ))
    try:
        deadline = time.monotonic()+30.
        line = ''
        while 'yield node watchdog' not in line and time.monotonic() < deadline:
            line = proc.stderr.readline()
            if not line and proc.poll() is not None:
                break
        time.sleep(.5)
        proc.send_signal(signal.SIGINT)
        time.sleep(gap_s)
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
        _, err = proc.communicate(timeout=20)
    finally:
        if proc.poll() is None:
            proc.kill()
    assert proc.returncode == 0, err[-1500:]
    assert 'Traceback' not in err, err[-1500:]


def test_supervisor_terminate_ignores_further_signals(monkeypatch):
    import signal
    from cuip_v2x_emergency_yield import yield_supervisor
    handlers = {}
    monkeypatch.setattr(signal, 'signal', lambda sig, h: handlers.__setitem__(sig, h))
    with pytest.raises(KeyboardInterrupt):
        yield_supervisor.terminate(signal.SIGINT, None)
    assert handlers == {signal.SIGINT: signal.SIG_IGN, signal.SIGTERM: signal.SIG_IGN}


@pytest.mark.parametrize('mode', hb.PULLOVER_MODES)
def test_interrupted_pull_over_keeps_alarm_and_watchdog_stop_until_operator_route_recovery(mode):
    w = dog()
    w.heartbeat(0., beat(mode))
    assert w.step(.6) is True
    assert w.status(.6)['pullover_interrupted']
    w.gate([hb.WATCHDOG_SOURCE, hb.YIELD_SOURCE])
    # A fresh process can adopt a stop, but it has lost the original route.
    for t in (13., 14., 15., 30.):
        w.heartbeat(t, beat(hb.STOPPING, pid=200, own_stop=True))
        assert w.step(t) is True
        assert w.status(t)['alarm']
    assert w.reset(31.)
    assert not w.status(31.)['pullover_interrupted']
    assert w.step(31.) is False
