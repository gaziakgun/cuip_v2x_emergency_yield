"""Vehicle deployment hardening (2026-12-10): passive shadow profile, central fail-closed
action authority, explicit launch modes and the longitudinal-only in-lane profile.

Node tests run the real node with the mocked ROS boundary of test_native_node (no DDS).
A control interface "used" means: a real client or publisher was created for it (the
fixture records every create_client / create_publisher) or a request was sent.
"""
import ast
import importlib.util
import json
import pathlib
from types import SimpleNamespace as NS

import pytest
import yaml

from test_native_node import boundary, feed  # noqa: F401  (mocked ROS boundary fixture)
from test_deployment_completion import flat

PACKAGE = pathlib.Path(__file__).resolve().parents[1]
CONTROL_SERVICES = {
    '/control/vehicle_cmd_gate/set_stop',
    '/planning/mission_planning/manual_lane_change_handler/set_preferred_lane',
    '/api/routing/change_route_points', '/api/routing/change_route', '/api/routing/set_route',
    '/api/routing/clear_route', '/api/operation_mode/change_to_autonomous'}
CONTROL_TOPICS = {
    '/planning/scenario_planning/max_velocity_candidates',
    '/planning/scenario_planning/clear_velocity_limit',
    '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/input/lateral_offset'}
# Operator-facing Autoware interface: a passive process must not announce stops there.
AUTOWARE_FACTOR_TOPIC = '/planning/planning_factors/v2x_emergency_yield'
OPERATOR_WALL_TOPIC = '/v2x/emergency_yield/virtual_wall'
# Every maneuver switch, deliberately ON (test 4 of the task: passive must stay passive).
ALL_MANEUVERS_ON = {
    'oncoming.right_bias_enabled': True, 'oncoming.enabled': True, 'crossing.enabled': True,
    'multilane.enabled': True, 'move_over.enabled': True, 'move_over.lane_change_enabled': True,
    'native_pull_over.enabled': True, 'native_pull_over.dry_run': False,
    'native_pull_over.route_actions_enabled': True, 'native_pull_over.auto_resume_after_pass': True,
    'ev_classifier.enabled': True, 'pullover.enabled': True, 'pullover.oncoming_enabled': True}


def profile(name):
    return yaml.safe_load((PACKAGE/'config'/name).read_text())['/**']['ros__parameters']


def load_launch(name):
    spec = importlib.util.spec_from_file_location(name.replace('.', '_'), PACKAGE/'launch'/name)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def make(boundary, name=None, **overrides):
    from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
    if name:
        boundary.overrides.update(flat(profile(name)))
    boundary.overrides.update(overrides)
    node = EmergencyYieldNode()
    if getattr(node, 'stop_ev', None):
        node.stop_ev()   # host-clock thread: not needed offline
    return node


def control_used(boundary):
    """Real control endpoints created, and requests sent through them."""
    services = set(boundary.clients) & CONTROL_SERVICES
    topics = {t for t in boundary.pubs if t in CONTROL_TOPICS}
    requests = sum(len(boundary.clients[s].requests) for s in services)
    sent = sum(len(boundary.pubs[t]) for t in topics)
    return services, topics, requests, sent


def assert_passive(boundary, node):
    services, topics, requests, sent = control_used(boundary)
    assert services == set() and topics == set() and requests == 0 and sent == 0
    assert AUTOWARE_FACTOR_TOPIC not in boundary.pubs and OPERATOR_WALL_TOPIC not in boundary.pubs
    assert node.action_authority.granted == frozenset() and not node.action_authority.active


def status(boundary):
    return json.loads(boundary.pubs['/v2x/emergency_yield/status'][-1].data)


def encounter(node, boundary, ticks=12, ambulance_x=150.):
    """Ambulance 50 m from the ego, inside the trigger radius: a yield is wanted."""
    for i in range(ticks):
        feed(node, boundary, 1.+.1*i, ambulance_x=ambulance_x)


# ---------------------------------------------------------------- 1, 2: launch modes

def test_default_vehicle_launch_selects_passive_shadow():
    launch = load_launch('vehicle.launch.py')
    args = {a.name: a.default_value for a in launch.generate_launch_description().entities
            if type(a).__name__ == 'DeclareLaunchArgument'}
    default = lambda name: ''.join(s.text for s in args[name]) if args[name] else ''
    assert default('mode') == 'shadow' and default('authorize_active') == '' and default('profile') == ''
    name, overrides, declared = launch.resolve(default('mode'), default('authorize_active'),
                                               default('shadow_of'), default('profile'))
    assert name == 'vehicle_shadow.yaml' and declared == 'shadow'
    assert overrides['execute_actions'] == 'false' and overrides['deployment_profile'] == 'shadow'
    assert 'params_file' not in args and 'execute_actions' not in args and 'use_sim_time' not in args
    launch.check_profile(profile(name), name, declared, active=False)


@pytest.mark.parametrize('mode,authorize,shadow_of,legacy', [
    ('in_lane_stop', '', '', ''),                         # active without authorization
    ('in_lane_stop', 'native_pull_over', '', ''),         # authorization for another mode
    ('in_lane_stop', 'true', '', ''),
    ('in_lane_stop', 'IN_LANE_STOP', '', ''),
    ('native_pull_over', 'in_lane_stop', '', ''),
    ('native_pull_over', '', '', ''),
    ('shadow', 'in_lane_stop', '', ''),                   # contradictory
    ('in_lane_stop', 'in_lane_stop', 'in_lane_stop', ''), # contradictory
    ('shadow', '', 'ev_classifier', ''),                  # unknown shadow target
    ('', '', '', ''), ('active', 'active', '', ''), ('ev_classifier', 'ev_classifier', '', ''),
    ('sim_ev_classifier', 'sim_ev_classifier', '', ''),   # simulator profile not selectable
    ('shadow', '', '', 'in_lane_stop'),                   # removed profile:= argument
    ('in_lane_stop', 'in_lane_stop', '', 'in_lane_stop'),
])
def test_invalid_or_contradictory_launch_arguments_never_activate(mode, authorize, shadow_of, legacy):
    launch = load_launch('vehicle.launch.py')
    with pytest.raises(ValueError, match='Nothing was started|no longer accepted|refusing'):
        launch.resolve(mode, authorize, shadow_of, legacy)


def test_only_exact_authorization_activates_and_files_must_match_their_mode():
    launch = load_launch('vehicle.launch.py')
    name, overrides, declared = launch.resolve('in_lane_stop', 'in_lane_stop', '', '')
    assert name == 'vehicle_in_lane_stop.yaml' and overrides['execute_actions'] == 'true'
    launch.check_profile(profile(name), name, declared, active=True)
    # A tampered or swapped file is refused before anything starts.
    for bad in (dict(profile(name), execute_actions=False), dict(profile(name), deployment_profile='shadow'),
                dict(profile(name), use_sim_time=True), dict(profile(name), simulator={'rear_yield': {}}),
                dict(profile(name), pullover=dict(enabled=True))):
        with pytest.raises(ValueError):
            launch.check_profile(bad, name, declared, active=True)
    with pytest.raises(ValueError):
        launch.check_profile(dict(profile('vehicle_shadow.yaml'), execute_actions=True),
                             'vehicle_shadow.yaml', 'shadow', active=False)
    with pytest.raises(ValueError):   # the shadow file cannot be launched as an active mode
        launch.check_profile(profile('vehicle_shadow.yaml'), 'vehicle_shadow.yaml', 'in_lane_stop', active=True)


def test_development_launch_cannot_activate_a_vehicle_profile_without_authorization():
    from launch import LaunchContext
    launch = load_launch('emergency_yield.launch.py')

    def context(**values):
        c = LaunchContext()
        c.launch_configurations.update(dict(dict(deployment_profile='', authorize_active='',
                                                 execute_actions='false'), **values))
        return c
    vehicle = profile('vehicle_in_lane_stop.yaml')
    with pytest.raises(ValueError, match='Nothing was started'):
        launch.active_authorization(context(execute_actions='true'), vehicle)
    with pytest.raises(ValueError):
        launch.active_authorization(context(execute_actions='true', authorize_active='shadow'), vehicle)
    with pytest.raises(ValueError):
        launch.active_authorization(context(execute_actions='yes'), vehicle)
    assert launch.active_authorization(context(), vehicle) == 'in_lane_stop'          # passive: allowed
    assert launch.active_authorization(context(execute_actions='true', authorize_active='in_lane_stop'),
                                       vehicle) == 'in_lane_stop'
    # Development/simulation files (no deployment_profile) keep their cf15811 behaviour.
    assert launch.active_authorization(context(execute_actions='true'), profile('sim_ev_classifier.yaml')) == ''


# ------------------------------------------------- profiles: shadow mirrors in-lane

def test_shadow_profile_equals_in_lane_profile_except_execution():
    shadow, in_lane = flat(profile('vehicle_shadow.yaml')), flat(profile('vehicle_in_lane_stop.yaml'))
    differing = {k for k in set(shadow) | set(in_lane) if shadow.get(k) != in_lane.get(k)}
    assert differing == {'execute_actions', 'deployment_profile'}
    assert (shadow['execute_actions'], shadow['deployment_profile']) == (False, 'shadow')
    assert (in_lane['execute_actions'], in_lane['deployment_profile']) == (True, 'in_lane_stop')


def test_in_lane_profile_keeps_the_cf15811_stage4_safety_values():
    """Only the lateral switches and deployment_profile differ from the former
    vehicle_ev_classifier.yaml (cf15811); no threshold or margin changed."""
    p = flat(profile('vehicle_in_lane_stop.yaml'))
    expected = {'yield_trigger_distance_m': 100., 'yield_release_distance_m': 150., 'srm_timeout_s': 1.,
                'input_timeout_s': 1., 'future_stamp_tolerance_s': .2, 'yield_confirmation_s': .5,
                'passed_confirmation_s': 2., 'stopped_confirmation_s': 1.,
                'srm_hold.passed_release_grace_s': 2., 'srm_hold.max_hold_s': 30.,
                'srm_hold.min_opening_mps': .5, 'retrigger.srm_silence_s': 10.,
                'trigger_mode': 'time', 'trigger_time_in_lane_s': 15., 'max_srm_age_s': 1.,
                'host_max_clock_offset_s': .05, 'follow.min_follow_distance_m': 152.4,
                'watchdog.enabled': True, 'watchdog.timeout_s': .5, 'watchdog.adopt_hold_s': 1.,
                'watchdog.respawn_delay_s': 12., 'monitored_station_ids': [19],
                'oncoming.enabled': False, 'crossing.enabled': False, 'move_over.enabled': False,
                'native_pull_over.enabled': False, 'pull_over.enabled': False, 'pullover.enabled': False,
                # lateral: off
                'oncoming.right_bias_enabled': False, 'multilane.enabled': False,
                'move_over.lane_change_enabled': False}
    assert {k: p[k] for k in expected} == expected


# ------------------------------------------- 3-10, 13: passive never commands anything

@pytest.mark.parametrize('name', ['vehicle_shadow.yaml', None])
def test_passive_encounter_requests_nothing_and_reports_the_hypothetical_decision(boundary, name):
    """3, 4, 5, 6, 15: a full encounter in the shadow profile (and in the development
    configuration with execute_actions false): the yield is decided, nothing is sent."""
    node = make(boundary, name, execute_actions=False)
    encounter(node, boundary)
    s = status(boundary)
    assert node.policy.active and s['recommended_action'] == 'request_stop'
    assert s['executed_action'] == 'none' and s['execution_mode'] == 'shadow'
    assert s['execute_actions'] is False and 'shadow mode' in s['action_inhibited_reason']
    assert s['action_authority']['violation_count'] == 0
    assert_passive(boundary, node)
    # The hypothetical STOP is on the shadow topic only, marked as not executed.
    from cuip_v2x_emergency_yield.action_authority import SHADOW_FACTOR_TOPIC
    factors = boundary.pubs[SHADOW_FACTOR_TOPIC][-1].factors
    assert factors and all(f.detail.startswith('SHADOW, NOT EXECUTED') for f in factors)


def test_passive_with_every_maneuver_flag_enabled_creates_no_control_endpoint(boundary):
    """4, 7, 8, 9, 10: maneuver flags deliberately on, execute_actions false."""
    node = make(boundary, None, execute_actions=False, **ALL_MANEUVERS_ON)
    assert node.native is not None and node.native.router.dry_run
    assert_passive(boundary, node)
    from cuip_v2x_emergency_yield.action_authority import ShadowClient, ShadowPublisher
    assert isinstance(node.adapter.client, ShadowClient)
    assert isinstance(node.lateral_pub, ShadowPublisher) and isinstance(node.lane_change_client, ShadowClient)
    assert all(isinstance(c, ShadowClient) for c in node.native.router.clients.values())
    assert isinstance(node.velocity_limit_pub, ShadowPublisher) and isinstance(node.velocity_clear_pub, ShadowPublisher)
    encounter(node, boundary)
    assert_passive(boundary, node)
    assert node.action_authority.violation_count == 0


def test_passive_stand_ins_refuse_forced_commands_past_every_call_site_gate(boundary):
    """Defence in depth: even a call that bypasses the call-site checks reaches nothing."""
    from cuip_v2x_emergency_yield.routing_adapter import Outcome  # noqa: F401
    node = make(boundary, None, execute_actions=False, **ALL_MANEUVERS_ON)
    encounter(node, boundary, ticks=3)
    a = node.action_authority
    # stop / release (3, 4)
    node.adapter.last_attempt = -1e9
    node.adapter.request(True)
    # velocity limit / clear (5, 6)
    node.publish_velocity_limit(2.0)
    node.publish_velocity_limit(None)
    # lateral offset (7)
    node.lateral_pub.publish(node.lateral_msg(lateral_offset=-0.5))
    # lane change / preferred lane (8, 9)
    node.lane_change_client.call_async(node.lane_change_srv.Request())
    # route change, clear, engage (10)
    r = node.native.router
    r.enabled, r.dry_run = True, False
    for kind in ('pull_over', 'clear', 'engage'):
        r.future = None
        r.submit('forced:'+kind, kind, {} if kind != 'pull_over' else dict(
            allow_goal_modification=True, goal=dict(position=dict(x=0., y=0., z=0.),
                                                    orientation=dict(x=0., y=0., z=0., w=1.))),
            0., authorized=True)
    assert_passive(boundary, node)
    kinds = [v['interface'] for v in a.violations]
    assert {'stop', 'velocity_limit', 'lateral', 'lane_change', 'route', 'engage'} <= set(kinds)
    # A refused stop is never trusted as delivered: no dispatch, nothing executed.
    assert node.adapter.dispatch_count == 0


def test_lane_change_gate_is_gated_and_does_not_delay_the_passive_trigger(boundary):
    """The audit's ungated path: plan 'request' in passive mode records a recommendation."""
    node = make(boundary, None, execute_actions=False, **{'ev_classifier.enabled': True,
                                                          'multilane.enabled': True})
    import cuip_v2x_emergency_yield.ev_node as ev_node
    node.ev.entries = [NS(station=7, cls='BEHIND_APPROACHING', tau=30.)]
    node.focus_station = 7
    node.ev.ego_proj = NS(lane_id=1)
    node.lane_graph = NS(lanes={1: NS(rights=[2])})
    observation = NS(trigger=True, reason='')
    original = ev_node.lane_change_plan
    try:
        ev_node.lane_change_plan = lambda *a, **kw: 'request'
        result = node.lane_change_gate(observation, 5.)
    finally:
        ev_node.lane_change_plan = original
    assert result.trigger is True                       # the in-lane trigger is not withheld
    assert node.lane_change['state'] == 'recommended_not_executed'
    assert node.action_authority.violation_count == 0 and not boundary.clients


def test_active_lane_change_gate_still_requests_when_granted(boundary):
    """Development profile, execute_actions true: the cf15811 behaviour is unchanged."""
    node = make(boundary, None, execute_actions=True, **{'ev_classifier.enabled': True,
                                                         'multilane.enabled': True})
    import cuip_v2x_emergency_yield.ev_node as ev_node
    node.ev.entries = [NS(station=7, cls='BEHIND_APPROACHING', tau=30.)]
    node.focus_station = 7
    node.ev.ego_proj = NS(lane_id=1)
    node.lane_change_graph = None
    node.lane_graph = NS(lanes={1: NS(rights=[2])})
    original = ev_node.lane_change_plan
    try:
        ev_node.lane_change_plan = lambda *a, **kw: 'request'
        with pytest.raises(AssertionError, match='no command permitted'):   # the fixture client
            node.lane_change_gate(NS(trigger=True, reason=''), 5.)
    finally:
        ev_node.lane_change_plan = original
    assert len(boundary.clients[ev_node.PREFERRED_LANE_SERVICE].requests) == 1


def test_passive_startup_and_shutdown_are_non_actuating(boundary):
    """13: construction, shutdown paths (velocity-limit release, planning factors, EV stop)."""
    node = make(boundary, 'vehicle_shadow.yaml')
    assert_passive(boundary, node)
    encounter(node, boundary, ticks=8)
    node.adapter.own_hold = True        # even with an (adopted) own stop in the gate
    node.release_own_velocity_limit_on_shutdown()
    node.publish_planning_factors_on_shutdown()
    node.stop_ev()
    assert_passive(boundary, node)
    assert node.action_authority.violation_count == 0


def test_passive_recovery_and_operator_services_cannot_command(boundary):
    """12: confirm_resume, release_yield, prepare_reset, clear_failure on a passive node
    holding an adopted stop (left by an earlier active run)."""
    from std_srvs.srv import Trigger
    from tier4_control_msgs.msg import IsStopped
    node = make(boundary, None, execute_actions=False, **{'native_pull_over.enabled': True})
    encounter(node, boundary, ticks=4)
    node.on_stop(IsStopped(data=True, requested_sources=[node.adapter.source]))
    node.adapter.command_state = True
    for service in (node.confirm_resume, node.release_yield, node.prepare_reset, node.clear_failure):
        response = service(Trigger.Request(), Trigger.Response())
        assert response.message
    for i in range(4):
        feed(node, boundary, 3.+.1*i, ambulance_x=400.)
    assert_passive(boundary, node)
    assert node.action_authority.violation_count == 0
    assert status(boundary)['executed_action'] == 'none'


# ------------------------------------------------------- 14: runtime parameter updates

def test_runtime_parameter_updates_are_refused_and_cannot_activate(boundary):
    from rclpy.parameter import Parameter
    node = make(boundary, 'vehicle_shadow.yaml')
    assert len(boundary.param_callbacks) == 1
    refuse = boundary.param_callbacks[0]
    for p in (Parameter('execute_actions', value=True), Parameter('deployment_profile', value='in_lane_stop'),
              Parameter('native_pull_over.dry_run', value=False), Parameter('multilane.enabled', value=True)):
        assert refuse([p]).successful is False
    # Even a direct change of the node's parameter dictionary grants nothing.
    node.p['execute_actions'] = True
    node.p['native_pull_over.dry_run'] = False
    encounter(node, boundary)
    assert_passive(boundary, node)
    assert status(boundary)['executed_action'] == 'none'


def test_supervisor_uses_the_same_authority_and_refuses_parameter_updates():
    """11: the watchdog has no real stop client without the stop grant (structure), and
    its logic returns no stop decision with execute_actions false (behaviour)."""
    source = (PACKAGE/'cuip_v2x_emergency_yield/yield_supervisor.py').read_text()
    assert "self.client = create_client(self, self.authority, STOP, SetStop" in source
    assert "self.create_client(" not in source
    assert "reject_parameter_updates(self, 'the watchdog supervisor')" in source
    assert "self.authority.permits(STOP), p['watchdog.response_timeout_s']" in source
    from cuip_v2x_emergency_yield.yield_supervisor import Watchdog, WatchdogConfig
    from cuip_v2x_emergency_yield.heartbeat import encode
    w = Watchdog(WatchdogConfig(.5, 1., False))
    w.heartbeat(0., encode(1, 'hold', own_stop=True, watchdog_stop_adopted=False, pid=1))
    for t in (0.6, 1.0, 2.0, 5.0):
        assert w.step(t) is None
    assert w.latched and w.status(5.)['stop_wanted'] is False


def test_watchdog_passive_alarm_only_with_a_leftover_watchdog_stop():
    from cuip_v2x_emergency_yield.yield_supervisor import Watchdog, WatchdogConfig
    w = Watchdog(WatchdogConfig(.5, 1., False))
    w.gate_seen, w.gate_own = True, True        # a stop under the watchdog source in the gate
    assert w.step(0.) is None and w.step(3.) is None   # never requests, never releases


# --------------------------------------------- 16, 17: active longitudinal in-lane

def test_in_lane_profile_grants_only_stop_and_velocity_limit(boundary):
    node = make(boundary, 'vehicle_in_lane_stop.yaml')
    from cuip_v2x_emergency_yield.action_authority import LATERAL, LANE_CHANGE, ROUTE, ENGAGE, STOP, VELOCITY_LIMIT
    a = node.action_authority
    assert a.active and a.granted == {STOP, VELOCITY_LIMIT}
    assert not any(a.permits(i) for i in (LATERAL, LANE_CHANGE, ROUTE, ENGAGE))
    assert node.native is None and node.lateral_pub is None and node.lane_change_client is None
    encounter(node, boundary)
    services, topics, requests, _ = control_used(boundary)
    assert services == {'/control/vehicle_cmd_gate/set_stop'} and requests >= 1   # the stop is requested
    assert not any('lateral_offset' in t for t in boundary.pubs)
    assert not set(boundary.clients) & (CONTROL_SERVICES - {'/control/vehicle_cmd_gate/set_stop'})
    assert status(boundary)['recommended_action'] == 'request_stop'


@pytest.mark.parametrize('flag', ['oncoming.right_bias_enabled', 'multilane.enabled', 'move_over.enabled',
                                  'move_over.lane_change_enabled', 'native_pull_over.enabled',
                                  'pull_over.enabled', 'pullover.enabled', 'simulator.rear_yield.enabled'])
def test_in_lane_profile_refuses_to_start_with_any_lateral_or_route_feature(boundary, flag):
    # native_pull_over.enabled with the classifier is already refused by an earlier check
    # (classifier pull-over mode required); either refusal stops the start.
    with pytest.raises(ValueError, match='refuses to start|native pull-over runs only'):
        make(boundary, 'vehicle_in_lane_stop.yaml', **{flag: True})


def test_in_lane_wrong_way_yield_has_no_lateral_output(boundary):
    """A wrong-way vehicle starts the in-lane stop; no lateral offset can be published."""
    node = make(boundary, 'vehicle_in_lane_stop.yaml')
    assert node.lateral_pub is None
    node.yield_class = 'WRONG_WAY'
    node.policy.active = True
    node.update_lateral_offset(node.may('lateral'))
    assert node.lateral_offset == 0. and not node.lateral_offset_owned
    assert not any('lateral_offset' in t for t in boundary.pubs)


def test_in_lane_resume_still_requires_clearance_and_operator_confirmation(boundary):
    from std_srvs.srv import Trigger
    node = make(boundary, 'vehicle_in_lane_stop.yaml')
    encounter(node, boundary)
    assert node.policy.active
    response = node.confirm_resume(Trigger.Request(), Trigger.Response())
    assert response.success is False and not node.resume_confirmed     # ambulance still 50 m away
    # No release is ever sent without a confirmation (fixture client records every request).
    requests = boundary.clients['/control/vehicle_cmd_gate/set_stop'].requests
    assert requests and all(r.stop is True for r in requests)
    p = node.p
    assert p['srm_hold.max_hold_s'] == 30. and p['yield_release_distance_m'] == 150.
    assert p['watchdog.enabled'] is True


def test_in_lane_executed_action_reports_a_dispatched_stop(boundary):
    """15: executed_action names the command actually dispatched this cycle."""
    node = make(boundary, 'vehicle_in_lane_stop.yaml')
    client = boundary.clients['/control/vehicle_cmd_gate/set_stop']
    client.call_async = lambda request: (client.requests.append(request) or NS(
        add_done_callback=lambda cb: None, done=lambda: False))
    seen = []
    for i in range(12):
        feed(node, boundary, 1.+.1*i, ambulance_x=150.)
        seen.append(status(boundary)['executed_action'])
    assert 'request_stop' in seen and status(boundary)['execution_mode'] == 'active'
    assert status(boundary)['action_inhibited_reason'] is None


# ------------------------------------------------ 18, 19: simulator and native gates

@pytest.mark.parametrize('name', ['vehicle_shadow.yaml', 'vehicle_in_lane_stop.yaml', 'vehicle_native_pull_over.yaml'])
@pytest.mark.parametrize('flag', ['simulator.rear_yield.enabled', 'pullover.enabled'])
def test_simulator_only_features_cannot_start_in_a_vehicle_profile(boundary, name, flag):
    overrides = {'execute_actions': False, 'native_pull_over.dry_run': True,
                 'native_pull_over.route_actions_enabled': False} if name.endswith('native_pull_over.yaml') else {}
    with pytest.raises(ValueError, match='refuses to start'):
        make(boundary, name, **dict(overrides, **{flag: True}))


def test_dynamic_timing_stays_off_in_vehicle_profiles(boundary, monkeypatch):
    monkeypatch.setenv('EV_SIM_DYNAMIC_TIMING', '1')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    for name in ('vehicle_shadow.yaml', 'vehicle_in_lane_stop.yaml'):
        boundary.overrides.clear()
        node = make(boundary, name)
        assert not node.ev_pullover
        assert node.simulation_attested() is False     # no simulator in the graph
        if getattr(node, 'pullover_config', None) is not None:
            assert not node.timing_config_for_cycle().experimental_predicted_timing


def test_native_capability_requirements_hold_for_every_launch_path(boundary):
    launch = load_launch('vehicle.launch.py')
    name, overrides, declared = launch.resolve('native_pull_over', 'native_pull_over', '', '')
    params = flat(profile(name))
    params.update(execute_actions=True, deployment_profile='native_pull_over')
    boundary.overrides.update(params)
    from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
    with pytest.raises(ValueError, match='native pull-over execution is not available on a vehicle'):
        EmergencyYieldNode()
    # Passive native feasibility: starts, dry-run, and no route or stop endpoint exists.
    boundary.overrides.clear()
    name, overrides, declared = launch.resolve('shadow', '', 'native_pull_over', '')
    assert overrides['native_pull_over_dry_run'] == 'true' and overrides['native_pull_over_route_actions'] == 'false'
    node = make(boundary, name, execute_actions=False, deployment_profile='shadow',
                **{'native_pull_over.dry_run': True, 'native_pull_over.route_actions_enabled': False})
    assert node.native is not None and node.native.router.dry_run
    assert_passive(boundary, node)
    # shadow with native execution switches is contradictory: refused.
    boundary.overrides.clear()
    with pytest.raises(ValueError, match='refuses to start'):
        make(boundary, name, execute_actions=False, deployment_profile='shadow',
             **{'native_pull_over.dry_run': False})


def test_shadow_with_execute_actions_true_is_refused(boundary):
    with pytest.raises(ValueError, match='contradictory'):
        make(boundary, 'vehicle_shadow.yaml', execute_actions=True)


def test_unknown_deployment_profile_is_refused(boundary):
    with pytest.raises(ValueError, match='deployment_profile must be one of'):
        make(boundary, None, deployment_profile='vehicle')


# ------------------------------------------------------------------- structure

def test_every_control_endpoint_is_created_through_the_authority():
    """No module creates a control client/publisher directly (fail-closed by construction)."""
    package = PACKAGE/'cuip_v2x_emergency_yield'
    names = '|'.join(['SetStop', 'SetPreferredLane', 'LateralOffset', 'VelocityLimit',
                      'VelocityLimitClearCommand', 'SetRoute', 'SetRoutePoints', 'ClearRoute',
                      'ChangeOperationMode'])
    import re
    pattern = re.compile(r'(?<!guarded_)create_(client|publisher)\(\s*(' + names + r')\b')
    offenders = set()
    for path in package.glob('*.py'):
        if path.name in ('action_authority.py', 'reset_stop.py'):
            continue   # the authority itself; reset_stop is the operator's own CLI tool
        if pattern.search(path.read_text()):
            offenders.add(path.name)
    # Only the adapters' 'authority is None' branch (unit-test construction) remains.
    assert offenders <= {'autoware_adapter.py'}, offenders
    assert 'if authority is None' in (package/'autoware_adapter.py').read_text()
    assert 'if authority is None' in (package/'routing_adapter.py').read_text()
    # The two adapters keep a direct path only for unit-test construction without authority.
    for name in ('autoware_adapter.py', 'routing_adapter.py'):
        tree = ast.parse((package/name).read_text())
        assert 'authority' in {a.arg for n in ast.walk(tree) if isinstance(n, ast.FunctionDef)
                               and n.name == '__init__' for a in n.args.args}
    node_source = (package/'emergency_yield_node.py').read_text()
    assert "self.action_authority, StopAckConfig(" in node_source and 'authority=node.action_authority' in \
        (package/'native_bridge.py').read_text()
