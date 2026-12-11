"""SHADOW-only hypothetical decision evaluation (hypothetical_shadow.py, 2026-12-11).

The real node runs with the mocked ROS boundary of test_native_node (no DDS). The vehicle
is in MANUAL (operation mode STOP, Autoware control disabled) unless stated otherwise.
The replica graph is mocked: every context topic is published only by the mirror node and
no vehicle-control service exists, as in the isolated vehicle-shadow replica domain.
"""
import ast
import copy
import json
import math
import pathlib
from types import SimpleNamespace as NS

import pytest
from autoware_adapi_v1_msgs.msg import OperationModeState, RouteState
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy

from test_native_node import boundary, feed  # noqa: F401  (mocked ROS boundary fixture)
from test_vehicle_deployment_hardening import assert_passive, make, profile, status
from cuip_v2x_emergency_yield import hypothetical_shadow as H

PACKAGE = pathlib.Path(__file__).resolve().parents[1]
MIRROR = 'vehicle_test_context_mirror'
TEST_SRM = '/v2x_vehicle_test/vehicle_shadow/observations/srm'
TEST_BSM = '/v2x_vehicle_test/vehicle_shadow/observations/bsm'
# The dedicated test profile: switch, mirror, replica 192 and the synthetic observation topics.
ON = {H.ENABLE: True, H.SOURCE_NODE: MIRROR, H.REPLICA_DOMAIN: 192, 'srm_topic': TEST_SRM, 'bsm_topic': TEST_BSM}
OFF = {'srm_topic': TEST_SRM, 'bsm_topic': TEST_BSM}     # the ordinary test input: same topics, no switch
STATUS = '/v2x/emergency_yield/status'
# Ambulance x positions (ego at x=100): far, approaching inside 100 m, beside, passing,
# then moving away beyond the 150 m release radius.
APPROACH = [400.]*5 + [float(x) for x in range(200, 99, -10)] + [150.]*30
DEPART = [100.+20*i for i in range(1, 20)] + [500.]*40


@pytest.fixture
def replica(boundary, monkeypatch):
    """Isolated replica environment and graph."""
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '192')
    monkeypatch.delenv('CYCLONEDDS_URI', raising=False)
    graph = NS(source=MIRROR, services=[], extra={})

    def publishers(self, topic):
        if topic in graph.extra:
            return graph.extra[topic]
        name = 'emergency_yield' if topic == STATUS else graph.source
        return [NS(endpoint_gid=[1], node_name=name,
                   qos_profile=QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))]
    monkeypatch.setattr(Node, 'get_publishers_info_by_topic', publishers)
    monkeypatch.setattr(Node, 'get_service_names_and_types', lambda self: [(s, ['srv']) for s in graph.services])
    boundary.graph = graph
    return boundary


def manual(node, mode=OperationModeState.STOP):
    """The observed vehicle stays in MANUAL: Autoware control disabled."""
    original = node.on_mode
    node.on_mode = lambda msg: original(OperationModeState(mode=mode, is_autoware_control_enabled=False))
    return node


def drive(node, b, positions, t0=1., **kw):
    rows = []
    for i, x in enumerate(positions):
        feed(node, b, t0+.1*i, ambulance_x=x, **kw)
        rows.append(status(b))
    return rows


def hyp(s):
    return s['hypothetical_evaluation']


def wall_clock_free(value, key=''):
    """Measured receipt ages and wall-clock stamps differ between any two runs."""
    if key == 'host_clock':
        return 'measured'      # live chrony query on a background thread
    if isinstance(value, dict):
        return {k: wall_clock_free(v, k) for k, v in value.items()}
    if isinstance(value, list):
        return [wall_clock_free(v) for v in value]
    if isinstance(value, float) and ('age' in key or key.endswith('_utc') or key == 'localization'
                                     or key == 'srm' or key == 'bsm'):
        return 'measured'
    return value


def without_hypothetical(s):
    s = dict(s)
    s.pop('hypothetical_evaluation', None)
    s.pop('timing', None)
    return wall_clock_free(s)


# ------------------------------------------------------------- startup gate

ENV = dict(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='192')
SHADOW = dict(deployment_profile='shadow', execute_actions=False, **ON)


def test_disabled_by_default_and_in_every_production_profile():
    assert H.DEFAULTS == {H.ENABLE: False, H.SOURCE_NODE: '', H.REPLICA_DOMAIN: -1}
    for name in ('vehicle_shadow.yaml', 'vehicle_in_lane_stop.yaml', 'vehicle_native_pull_over.yaml',
                 'emergency_yield.yaml', 'sim_ev_classifier.yaml'):
        text = (PACKAGE/'config'/name).read_text()
        assert 'shadow_evaluation' not in text and 'hypothetical_autonomy' not in text, name
    assert H.startup_refusal({H.ENABLE: False}, {}) == ''


def test_allowed_only_in_the_isolated_passive_shadow_configuration():
    assert H.startup_refusal(SHADOW, ENV) == ''


@pytest.mark.parametrize('change,expected', [
    (dict(deployment_profile='in_lane_stop'), 'deployment_profile must be shadow'),
    (dict(deployment_profile='native_pull_over'), 'deployment_profile must be shadow'),
    (dict(deployment_profile=''), 'deployment_profile must be shadow'),
    (dict(execute_actions=True), 'execute_actions must be false'),
    (dict(env=dict(ENV, ROS_DOMAIN_ID='5')), 'ROS_DOMAIN_ID must equal'),
    (dict(env=dict(ENV, ROS_DOMAIN_ID='0')), 'ROS_DOMAIN_ID must equal'),
    (dict(env=dict(ROS_LOCALHOST_ONLY='1')), 'ROS_DOMAIN_ID must equal'),
    (dict(env=dict(ENV, ROS_DOMAIN_ID='233')), 'ROS_DOMAIN_ID must equal'),
    (dict(env=dict(ENV, ROS_DOMAIN_ID='191')), 'ROS_DOMAIN_ID must equal'),
    ({H.REPLICA_DOMAIN: 5, 'env': dict(ENV, ROS_DOMAIN_ID='5')}, 'reserved replica test domain'),
    ({H.REPLICA_DOMAIN: -1}, 'reserved replica test domain'),
    ({H.REPLICA_DOMAIN: '192'}, 'reserved replica test domain'),
    (dict(srm_topic='/v2x/srm'), 'srm_topic must be a dedicated synthetic test topic'),
    (dict(bsm_topic='/v2x/bsm'), 'bsm_topic must be a dedicated synthetic test topic'),
    (dict(env=dict(ENV, ROS_LOCALHOST_ONLY='0')), 'ROS_LOCALHOST_ONLY must be 1'),
    (dict(env=dict(ENV, CYCLONEDDS_URI='file:///etc/vehicle_dds.xml')), 'CYCLONEDDS_URI must be unset'),
    ({H.SOURCE_NODE: ''}, 'must name the replica context mirror node'),
    ({H.SOURCE_NODE: 'a/b'}, 'must name the replica context mirror node'),
    ({H.ENABLE: 'true'}, 'must be a boolean'),
])
def test_refused_outside_the_isolated_shadow_replica(change, expected):
    change = dict(change)
    env = change.pop('env', ENV)
    assert expected in H.startup_refusal(dict(SHADOW, **change), env)


@pytest.mark.parametrize('name', ['vehicle_in_lane_stop.yaml', 'vehicle_native_pull_over.yaml'])
def test_active_vehicle_profiles_refuse_to_start_with_it(replica, name):
    with pytest.raises(ValueError, match='hypothetical shadow evaluation refuses to start'):
        make(replica, name, **ON)


def test_operational_domain_refuses_to_start(replica, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '5')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '0')
    monkeypatch.setenv('CYCLONEDDS_URI', 'file:///vehicle.xml')
    with pytest.raises(ValueError, match='ROS_DOMAIN_ID must equal'):
        make(replica, 'vehicle_shadow.yaml', **ON)


def test_operational_observation_topics_refuse_to_start(replica):
    on = dict(ON)
    on.pop('srm_topic'), on.pop('bsm_topic')     # production /v2x/srm, /v2x/bsm
    with pytest.raises(ValueError, match='dedicated synthetic test topic'):
        make(replica, 'vehicle_shadow.yaml', **on)


# ------------------------------------------------ ordinary shadow unchanged

def test_manual_with_ordinary_shadow_configuration_is_unchanged(replica):
    plain = manual(make(replica, 'vehicle_shadow.yaml'))
    assert plain.hypothetical is None
    rows = drive(plain, replica, APPROACH)
    assert all('hypothetical_evaluation' not in s for s in rows)
    assert {s['state'] for s in rows} == {'IDLE'}
    assert {s['recommended_action'] for s in rows} == {'none'}
    assert rows[-1]['reason'] == 'autonomous control not active'
    assert_passive(replica, plain)


def test_hypothetical_evaluation_leaves_every_real_status_field_unchanged(replica):
    plain = manual(make(replica, 'vehicle_shadow.yaml', **OFF))
    a = drive(plain, replica, APPROACH+DEPART)
    replica.pubs.clear()
    evaluated = manual(make(replica, 'vehicle_shadow.yaml', **ON))
    b = drive(evaluated, replica, APPROACH+DEPART)
    assert [without_hypothetical(s) for s in a] == [without_hypothetical(s) for s in b]
    assert {s['state'] for s in b} == {'IDLE'} and {s['executed_action'] for s in b} == {'none'}
    assert evaluated.mode.mode == OperationModeState.STOP and not evaluated.mode.is_autoware_control_enabled


# --------------------------------------- hypothetical decision, full encounter

def test_manual_hypothetical_recommends_stop_before_during_and_after_passage(replica):
    node = manual(make(replica, 'vehicle_shadow.yaml', **ON))
    rows = drive(node, replica, APPROACH+DEPART)
    h = [hyp(s) for s in rows]
    # Real coordinator: IDLE throughout, nothing recommended or executed.
    assert {s['state'] for s in rows} == {'IDLE'} and {s['recommended_action'] for s in rows} == {'none'}
    assert {s['executed_action'] for s in rows} == {'none'} and {s['autonomous'] for s in rows} == {False}
    # Hypothetical: separate, labelled, never executed; observed mode reported unchanged.
    assert all(x['enabled'] and x['available'] and x['executed_action'] == 'none' for x in h)
    assert {x['actual_operation_mode'] for x in h} == {'STOP'} and {x['actual_autonomous_ready'] for x in h} == {False}
    assert all(x['hypothetical_decision_eligible'] for x in h)
    # Before: far away, no recommendation.
    assert h[0]['state'] == 'IDLE' and h[0]['recommended_action'] == 'none'
    # During: confirmed inside the radius -> request_stop exactly once, then held.
    actions = [x['recommended_action'] for x in h]
    assert actions.count('request_stop') == 1
    first = actions.index('request_stop')
    assert h[first]['state'] == 'STOPPING' and h[first-1]['state'] == 'MONITORING'
    assert 'WAITING_FOR_AMBULANCE' in [x['state'] for x in h]
    # After: clearance confirmed beyond the release radius -> release, back to IDLE.
    assert actions.count('release_stop') == 1
    assert h[-1]['state'] == 'IDLE' and h[-1]['normal_driving_resumed_hypothetically'] and h[-1]['completed_yields'] == 1
    assert [t['state'] for t in h[-1]['transitions']] == [
        'MONITORING', 'STOPPING', 'STOPPING', 'WAITING_FOR_AMBULANCE', 'RESUMING', 'IDLE']
    assert_passive(replica, node)


def test_no_command_endpoint_and_no_request_anywhere(replica):
    node = manual(make(replica, 'vehicle_shadow.yaml', **ON))
    drive(node, replica, APPROACH+DEPART)
    assert_passive(replica, node)
    assert node.adapter.dispatch_count == 0 and node.action_authority.violation_count == 0
    assert not any(c.requests for c in replica.clients.values())
    # The real policy never left IDLE; the hypothetical one is a separate object.
    assert node.policy is not node.hypothetical.policy and node.policy.state == 'IDLE'


def test_module_has_no_ros_endpoint_or_command_path():
    tree = ast.parse((PACKAGE/'cuip_v2x_emergency_yield'/'hypothetical_shadow.py').read_text())
    names = {n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute)} | {
        n.id for n in ast.walk(tree) if isinstance(n, ast.Name)}
    forbidden = {'create_publisher', 'create_client', 'create_service', 'create_subscription', 'publish',
                 'call_async', 'call', 'request', 'adapter', 'velocity_limit_pub', 'lateral_pub',
                 'set_parameters', 'on_mode'}
    assert not names & forbidden
    imports = {a.name for n in ast.walk(tree) if isinstance(n, (ast.Import, ast.ImportFrom))
               for a in n.names} | {n.module for n in ast.walk(tree) if isinstance(n, ast.ImportFrom) and n.module}
    assert not any(m and m.split('.')[0] in ('rclpy', 'autoware_adapi_v1_msgs', 'std_msgs') for m in imports)


def test_reuses_the_coordinator_decision_logic():
    source = (PACKAGE/'cuip_v2x_emergency_yield'/'hypothetical_shadow.py').read_text()
    assert 'copy.deepcopy(node.policy)' in source
    assert 'from .response_arbiter import arbitrate' in source
    assert 'from .srm_hold import SrmHoldPolicy, classify as classify_ambulance' in source


# --------------------------------------------- eligibility and fail-closed

def test_stale_localization_gives_no_eligible_recommendation(replica):
    node = manual(make(replica, 'vehicle_shadow.yaml', **ON))
    original = node.on_ego

    def stale(msg):
        msg.header.stamp.sec -= 5
        original(msg)
    node.on_ego = stale
    rows = drive(node, replica, APPROACH)
    h = [hyp(s) for s in rows]
    assert {x['recommended_action'] for x in h} == {'none'} and {x['state'] for x in h} == {'IDLE'}
    assert not any(x['hypothetical_decision_eligible'] for x in h)
    assert 'localization stale' in h[-1]['eligibility_reason']


def test_missing_localization_gives_no_eligible_recommendation(replica):
    node = manual(make(replica, 'vehicle_shadow.yaml', **ON))
    node.on_ego = lambda msg: None
    h = [hyp(s) for s in drive(node, replica, APPROACH)]
    assert {x['recommended_action'] for x in h} == {'none'}
    assert not any(x['hypothetical_decision_eligible'] for x in h)


@pytest.mark.parametrize('state', [RouteState.UNSET, RouteState.ARRIVED, RouteState.CHANGING])
def test_invalid_route_gives_no_eligible_recommendation(replica, state):
    node = manual(make(replica, 'vehicle_shadow.yaml', **ON))
    original = node.on_route_state
    node.on_route_state = lambda msg: original(RouteState(state=state))
    h = [hyp(s) for s in drive(node, replica, APPROACH)]
    assert {x['recommended_action'] for x in h} == {'none'} and {x['state'] for x in h} == {'IDLE'}
    assert 'mission route not ready' in h[-1]['eligibility_reason'] and h[-1]['eligibility_reason'].startswith('mission route')


def test_route_change_during_a_hypothetical_yield_inhibits_the_release(replica):
    node = manual(make(replica, 'vehicle_shadow.yaml', **ON))
    drive(node, replica, APPROACH)
    assert node.hypothetical.policy.active
    node.route_id = 'another route'
    original = node.on_route
    node.on_route = lambda msg: None
    h = [hyp(s) for s in drive(node, replica, DEPART, t0=1.+.1*len(APPROACH))]
    node.on_route = original
    assert 'release_stop' not in [x['recommended_action'] for x in h]
    assert 'context changed' in h[-1]['reason']


def test_wrong_station_is_ignored(replica):
    node = manual(make(replica, 'vehicle_shadow.yaml', monitored_station_ids=[77], station_id=77, **ON))
    h = [hyp(s) for s in drive(node, replica, APPROACH)]
    assert {x['recommended_action'] for x in h} == {'none'} and {x['state'] for x in h} == {'IDLE'}
    assert not any(x['hypothetical_decision_eligible'] for x in h)


def test_stale_srm_before_the_trigger_gives_no_recommendation(replica):
    node = manual(make(replica, 'vehicle_shadow.yaml', **ON))
    drive(node, replica, [400.]*5)
    node.on_srm = lambda msg: None        # SRMs stop (cancelled / stale) before the approach
    h = [hyp(s) for s in drive(node, replica, APPROACH, t0=1.5)]
    assert {x['recommended_action'] for x in h} == {'none'}
    assert not h[-1]['hypothetical_decision_eligible'] and 'SRM timeout' in h[-1]['eligibility_reason']


def test_srm_loss_during_the_hypothetical_yield_holds_and_never_releases_without_passage(replica):
    node = manual(make(replica, 'vehicle_shadow.yaml', **ON))
    drive(node, replica, APPROACH)
    assert node.hypothetical.policy.active
    node.on_srm = lambda msg: None        # cancellation while the ambulance is beside the ego
    h = [hyp(s) for s in drive(node, replica, [150.]*60, t0=1.+.1*len(APPROACH))]
    assert 'release_stop' not in [x['recommended_action'] for x in h]
    assert h[-1]['yield_active'] and h[-1]['srm_hold']['active'] and not h[-1]['srm_hold']['release']


@pytest.mark.parametrize('loss', ['foreign_publisher', 'second_publisher', 'control_service',
                                  'second_coordinator', 'authority'])
def test_isolation_loss_fails_closed_and_resets(replica, loss):
    node = manual(make(replica, 'vehicle_shadow.yaml', **ON))
    drive(node, replica, APPROACH[:20])
    assert node.hypothetical.policy.active
    g = replica.graph
    endpoint = lambda name: NS(endpoint_gid=[2], node_name=name,
                               qos_profile=QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    if loss == 'foreign_publisher':
        g.source = 'ekf_localizer'                              # real vehicle context
    elif loss == 'second_publisher':
        g.extra['/localization/kinematic_state'] = [endpoint(MIRROR), endpoint('ekf_localizer')]
    elif loss == 'control_service':
        g.services = ['/control/vehicle_cmd_gate/set_stop']
    elif loss == 'second_coordinator':
        g.extra[STATUS] = [endpoint('emergency_yield'), endpoint('emergency_yield')]
    else:
        node.action_authority.violation_count = 1
    node.hypothetical.checked = -math.inf
    feed(node, replica, 3.5, ambulance_x=150.)
    h = hyp(status(replica))
    assert not h['available'] and h['recommended_action'] == 'none' and h['unavailable_reason']
    assert not h['hypothetical_decision_eligible'] and h['state'] == 'IDLE' and not h['yield_active']
    assert h['last_reset'].startswith('isolation lost')
    assert_passive(replica, node)


def test_an_evaluation_error_never_affects_the_real_tick(replica, monkeypatch):
    node = manual(make(replica, 'vehicle_shadow.yaml', **ON))
    drive(node, replica, APPROACH[:5])
    monkeypatch.setattr(node.hypothetical, 'isolation_error', lambda: 1/0)
    s = drive(node, replica, APPROACH[5:8], t0=2.)[-1]
    assert s['state'] == 'IDLE' and s['reason'] == 'autonomous control not active'
    assert not hyp(s)['available'] and 'evaluation error' in hyp(s)['unavailable_reason']


def test_status_is_strict_json_and_states_the_assumptions(replica):
    node = manual(make(replica, 'vehicle_shadow.yaml', **ON))
    drive(node, replica, APPROACH)
    raw = replica.pubs[STATUS][-1].data
    h = json.loads(raw)['hypothetical_evaluation']
    assert h['scope'].startswith('SHADOW') and len(h['assumptions']) == 4
    assert h['context_source_node'] == MIRROR
    assert 'actual_autonomous_ready' in h and 'hypothetical_decision_eligible' in h


# --------------------------------------------------------- classifier focus

def entry(station, trigger, distance=50., cls='BEHIND_APPROACHING'):
    return NS(station=station, trigger=trigger, suppressed=False, tau=3., facts=NS(distance=distance),
              response='YIELD' if trigger else 'NONE', follow=None, stop_limit=None, cls=cls,
              unreliable=None, trigger_reason='test')


def test_classifier_focus_mismatch_is_not_evaluated(replica, monkeypatch):
    """The real observation measures the coordinator's focus only; a different hypothetical
    focus (multi-vehicle) is not evaluated rather than mixed."""
    node = manual(make(replica, 'vehicle_shadow.yaml', **ON))
    drive(node, replica, [400.]*3)
    ev = NS(entries=[entry(5, True)], trigger_config=node.ev.trigger_config if hasattr(node, 'ev') else None,
            station=lambda s: None)
    monkeypatch.setattr(node, 'ev', ev, raising=False)
    monkeypatch.setattr(node, 'ev_enabled', True, raising=False)
    monkeypatch.setattr(node, 'ev_available', lambda: True)
    node.focus_station = 6
    real = copy.copy(node.observe(1.4))
    real.valid, real.distance = True, 50.
    h = node.hypothetical.step(1.4, real)
    assert h['focus_station'] == 5 and h['recommended_action'] == 'none'
    assert 'multi-vehicle hypothetical evaluation is not supported' in h['eligibility_reason']
    node.focus_station = 5
    for i in range(8):
        h = node.hypothetical.step(1.5+.1*i, real)
    assert h['classifier_trigger'] is True and h['focus_class'] == 'BEHIND_APPROACHING'
    assert 'request_stop' in [t['action'] for t in h['transitions']]


def test_production_shadow_profile_is_byte_identical_to_the_reviewed_revision():
    import hashlib
    digest = hashlib.sha256((PACKAGE/'config'/'vehicle_shadow.yaml').read_bytes()).hexdigest()
    assert digest == 'c4ce3b583eaf440fb1ed63ad55a5d01b613cdd09194fe8443254af0a51f70206'
    assert profile('vehicle_shadow.yaml')['execute_actions'] is False


# ------------------------------------------- read-only towards the real coordinator

def deep(value, depth=0, seen=None):
    """Comparable snapshot of an object graph (identity of shared objects kept by id)."""
    seen = set() if seen is None else seen
    if isinstance(value, (int, float, str, bool, type(None), bytes)):
        return value
    if callable(value) and not hasattr(value, '__dict__'):
        return 'callable'
    if id(value) in seen or depth > 6:
        return ('ref', type(value).__name__, id(value))
    seen = seen | {id(value)}
    if isinstance(value, dict):
        return {repr(k): deep(v, depth+1, seen) for k, v in value.items()}
    if isinstance(value, (list, tuple, set, frozenset)) or type(value).__name__ == 'deque':
        items = sorted(value, key=repr) if isinstance(value, (set, frozenset)) else value
        return [deep(v, depth+1, seen) for v in items]
    attrs = getattr(value, '__dict__', None)
    if attrs is None:
        return repr(value)
    return {k: deep(v, depth+1, seen) for k, v in attrs.items()
            if k not in ('node', '_node', 'logger') and not k.startswith('__')}


REAL_STATE = ('policy', 'srm_hold', 'retrigger', 'tracker', 'adapter', 'action_authority', 'stale_inputs',
              'state_gids', 'mode', 'route', 'route_id', 'ego', 'context_changed', 'context_change_reasons',
              'release_grant', 'release_checks_ready', 'resume_confirmed', 'last_generation', 'yield_was_completed',
              'track_estimate', 'srm_receipt', 'ego_receipt', 'mode_receipt', 'last_ros_time', 'saved_route_id',
              'velocity_limit', 'own_velocity_limit', 'actions_inhibited', 'heartbeat_seq', 'watchdog_stop_adopted',
              'focus_station', 'yield_station', 'ev', 'ev_decision', 'retrigger')


def real_state(node):
    return {k: deep(getattr(node, k, None)) for k in REAL_STATE}


@pytest.mark.parametrize('mode', ['manual', 'autonomous'])
def test_hypothetical_step_never_mutates_the_real_coordinator(replica, monkeypatch, mode):
    node = make(replica, 'vehicle_shadow.yaml', **ON)
    if mode == 'manual':
        manual(node)
    captured = []
    original = node.hypothetical.step
    monkeypatch.setattr(node.hypothetical, 'step', lambda now, o: captured.append((now, copy.copy(o))) or original(now, o))
    positions = APPROACH+DEPART
    for i, x in enumerate(positions):
        feed(node, replica, 1.+.1*i, ambulance_x=x)
        if i % 7 == 0:
            before = real_state(node)
            now, o = captured[-1]
            for k in range(25):               # extra hypothetical steps, timers moving on
                node.hypothetical.checked = -math.inf
                original(now+.01*k, copy.copy(o))
            assert real_state(node) == before, i


def test_the_node_is_read_only_to_the_evaluation(replica):
    node = manual(make(replica, 'vehicle_shadow.yaml', **ON))
    view = node.hypothetical.node
    with pytest.raises(AttributeError, match='must not modify'):
        view.mode = None
    with pytest.raises(AttributeError, match='must not modify'):
        view.policy = node.hypothetical.policy
    with pytest.raises(AttributeError, match='must not modify'):
        del view.tracker
    assert view.policy is node.policy and node.hypothetical.policy is not node.policy


def all_publications(boundary):
    """Everything the node published, with the hypothetical block removed from the status."""
    out = {}
    for topic, messages in boundary.pubs.items():
        if topic == STATUS:
            out[topic] = [without_hypothetical(json.loads(m.data)) for m in messages]
        elif topic == '/v2x/emergency_yield/heartbeat':
            out[topic] = [json.loads(m.data) | {'pid': None} if m.data.startswith('{') else m.data for m in messages]
        else:
            out[topic] = [repr(m) for m in messages]
    return out


@pytest.mark.parametrize('mode', ['manual', 'autonomous'])
def test_enabling_it_changes_no_real_decision_or_safety_output(replica, mode):
    """Every publication of the node (status, heartbeat, shadow planning factors, walls,
    candidates) and every adapter/authority outcome is identical with the evaluation off
    and on, in MANUAL and with a real (passive) yield decided in AUTONOMOUS."""
    runs = []
    for on in (False, True):
        replica.pubs.clear()
        node = make(replica, 'vehicle_shadow.yaml', **(ON if on else OFF))
        if mode == 'manual':
            manual(node)
        rows = drive(node, replica, APPROACH+DEPART)
        runs.append((wall_clock_free(all_publications(replica)), node.adapter.dispatch_count,
                     node.action_authority.as_dict(), node.policy.state, node.policy.active,
                     [s['recommended_action'] for s in rows]))
        assert ('hypothetical_evaluation' in rows[-1]) is on
    assert runs[0] == runs[1]
    if mode == 'autonomous':
        assert 'request_stop' in runs[1][5]          # a real (passive) decision was exercised


def test_missing_operation_mode_context_gives_no_eligible_recommendation(replica):
    node = make(replica, 'vehicle_shadow.yaml', **ON)
    node.on_mode = lambda msg: None              # never received
    h = [hyp(s) for s in drive(node, replica, APPROACH)]
    assert {x['recommended_action'] for x in h} == {'none'} and {x['state'] for x in h} == {'IDLE'}
    assert not any(x['hypothetical_decision_eligible'] for x in h)
    assert 'operation-mode context unavailable' in h[-1]['eligibility_reason']
    assert h[-1]['actual_operation_mode'] == 'UNAVAILABLE'


def test_stale_operation_mode_context_gives_no_eligible_recommendation(replica):
    """The mode publisher changes (relay restarted, or another source): observe() invalidates the
    latched mode and no new message arrives. No hypothetical recommendation from then on."""
    node = manual(make(replica, 'vehicle_shadow.yaml', **ON))
    drive(node, replica, [400.]*5)
    node.on_mode = lambda msg: None
    replica.graph.extra['/api/operation_mode/state'] = [NS(endpoint_gid=[9], node_name=MIRROR,
        qos_profile=QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))]
    h = [hyp(s) for s in drive(node, replica, APPROACH, t0=1.5)]
    assert {x['recommended_action'] for x in h} == {'none'}
    assert not any(x['hypothetical_decision_eligible'] for x in h)
    assert 'operation-mode context unavailable or invalidated' in h[-1]['eligibility_reason']


def test_operation_mode_in_transition_gives_no_eligible_recommendation(replica):
    node = make(replica, 'vehicle_shadow.yaml', **ON)
    original = node.on_mode
    node.on_mode = lambda msg: original(OperationModeState(mode=OperationModeState.STOP, is_in_transition=True))
    h = [hyp(s) for s in drive(node, replica, APPROACH)]
    assert {x['recommended_action'] for x in h} == {'none'}
    assert h[-1]['eligibility_reason'].startswith('operation mode in transition')


def test_assumptions_and_release_meaning_are_labelled(replica):
    node = manual(make(replica, 'vehicle_shadow.yaml', **ON))
    rows = drive(node, replica, APPROACH+DEPART)
    for s in rows:
        h = hyp(s)
        assert set(h['assumed']) == {'autonomous_control', 'stop_acceptance', 'standstill', 'resume_readiness'}
        assert all(v.startswith('ASSUMED:') for v in h['assumed'].values())
        assert h['release_verified'] is False and h['release_meaning'].startswith('HYPOTHETICAL ONLY')
    release = next(hyp(s) for s in rows if hyp(s)['recommended_action'] == 'release_stop')
    assert release['release_verified'] is False and 'not verified physical release safety' in release['release_meaning']
