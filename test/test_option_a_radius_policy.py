"""Option A radius policy, locked down against the real node and state machines.

Generic mode: trigger 100 m, release 150 m. Pull-over modes: detection 150 m,
critical in-lane fallback at or inside 50 m (lowered from 100 m on 2026-11-15), release 150 m. Mocked ROS
boundary only: no DDS, no service call can succeed.
"""
import json
import math

import pytest
from builtin_interfaces.msg import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from nav_msgs.msg import Odometry
from autoware_perception_msgs.msg import PredictedObjects
from autoware_planning_msgs.msg import Trajectory, TrajectoryPoint
from autoware_adapi_v1_msgs.msg import OperationModeState
from tier4_control_msgs.msg import IsStopped

from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
from cuip_v2x_emergency_yield.native_bridge import NativeBridge
from cuip_v2x_emergency_yield.native_pull_over import NativePullOver
from test_native_node import boundary, feed  # noqa: F401  (mocked ROS boundary)
from test_native_pull_over import observation as native_input
from test_radius_trigger import step, srm_payload, no_commands
# 1.2 s of 10 Hz samples: 0.5 s confirmation plus the native 0.5 s decision window.
TIMES = [1.+.1*i for i in range(13)]
from test_shoulder_search import adjacent_snapshot, lane, limits

GENERIC = {}
LEGACY = {'pull_over.enabled': True}
NATIVE = {'native_pull_over.enabled': True}
BOTH = {'pull_over.enabled': True, 'native_pull_over.enabled': True}
MODES = dict(generic=GENERIC, legacy=LEGACY, native=NATIVE, both=BOTH)
CRITICAL = 'ambulance critically close'


def make(boundary, mode):
    boundary.overrides.update(MODES[mode])
    return EmergencyYieldNode()


def state(node):
    return node.native.policy.state if node.native else node.policy.state


def drive(node, boundary, start, velocity=(0., 0.), times=TIMES, before=None):
    """Ego at the origin heading +x; returns every distinct state in order."""
    seen = []
    for t in times:
        dt = t-times[0]
        if before:
            before(t)
        step(node, boundary, t, (start[0]+velocity[0]*dt, start[1]+velocity[1]*dt), ego_x=0.)
        if not seen or seen[-1] != state(node):
            seen.append(state(node))
    return seen, json.loads(boundary.pubs['/v2x/emergency_yield/status'][-1].data)


# ---- E. effective radii and override priority ----

@pytest.mark.parametrize('mode,trigger,release,legacy_layer,native', [
    ('generic', 100., 150., False, False), ('legacy', 150., 150., True, False),
    ('native', 150., 150., False, True), ('both', 150., 150., False, True)])
def test_effective_radii_per_mode(boundary, mode, trigger, release, legacy_layer, native):
    node = make(boundary, mode)
    assert node.policy.c.yield_trigger_distance_m == trigger
    assert node.policy.c.yield_release_distance_m == release
    assert node.policy.enabled is legacy_layer and (node.native is not None) is native
    assert node.search_config.minimum_ambulance_distance_m == 50.
    assert node.p['pull_over.detection_distance_m'] == 150.
    if native:
        assert node.native.policy.c.yield_radius_m == 150.
        assert node.native.policy.c.critical_distance_m == 50.


def test_native_radius_is_applied_last_when_both_modes_are_enabled(boundary):
    boundary.overrides.update(BOTH)
    boundary.overrides.update({'pull_over.detection_distance_m': 170.,
                               'native_pull_over.yield_radius_m': 160.,
                               'yield_trigger_distance_m': 100., 'yield_release_distance_m': 100.})
    node = EmergencyYieldNode()
    assert node.policy.c.yield_trigger_distance_m == 160.
    assert node.policy.c.yield_release_distance_m == 160.


@pytest.mark.parametrize('mode', ['legacy', 'native', 'both'])
def test_pull_over_modes_cannot_inherit_generic_100m_radii(boundary, mode):
    boundary.overrides.update({'yield_trigger_distance_m': 100., 'yield_release_distance_m': 100.})
    node = make(boundary, mode)
    assert node.policy.c.yield_trigger_distance_m == 150.
    assert node.policy.c.yield_release_distance_m == 150.
    seen, _ = drive(node, boundary, (140., 0.))
    assert node.policy.active and no_commands(boundary)


def test_generic_mode_does_not_trigger_in_the_pull_over_band(boundary):
    node = make(boundary, 'generic')
    drive(node, boundary, (140., 0.))
    assert not node.policy.active


# ---- A. 150 m detection boundary ----

@pytest.mark.parametrize('mode', ['legacy', 'native', 'both'])
@pytest.mark.parametrize('distance,entered', [(149.9, True), (150., True), (150.1, False)])
def test_pull_over_detection_boundary(boundary, mode, distance, entered):
    node = make(boundary, mode)
    step(node, boundary, 1., (distance, 0.), ego_x=0.)
    first = state(node)
    seen, status = drive(node, boundary, (distance, 0.))
    assert status['distance_m'] == distance and status['yield_radius_m'] == 150.
    assert status['inside_yield_radius'] is entered
    if entered:
        assert first == ('MONITORING' if mode == 'legacy' else 'EVALUATING')
        assert node.policy.active
    else:
        assert first == ('IDLE' if mode == 'legacy' else 'NORMAL') and seen == [first]
        assert not node.policy.active and status['selected_action'] == 'none'
    assert no_commands(boundary)


@pytest.mark.parametrize('mode', ['legacy', 'native'])
def test_detection_keeps_existing_confirmation_time(boundary, mode):
    node = make(boundary, mode)
    entry = 'MONITORING' if mode == 'legacy' else 'EVALUATING'
    for t in (1., 1.2, 1.4):
        step(node, boundary, t, (140., 0.), ego_x=0.)
        assert state(node) == entry and not node.policy.active
    step(node, boundary, 1.5, (140., 0.), ego_x=0.)
    if mode == 'legacy':
        assert state(node) != entry
    else:
        # Confirmed; no verified refuge in this fixture, so the native decision
        # waits its 0.5 s window for complete evidence before the fallback.
        assert state(node) == 'EVALUATING'
        assert node.native.policy.reason.startswith('awaiting a cycle with complete evidence')
        step(node, boundary, 2.0, (140., 0.), ego_x=0.)
        assert state(node) == 'FALLBACK_STOP'


# ---- B. 100 m critical boundary ----

@pytest.mark.parametrize('distance,critical', [(50.1, False), (50., True), (49.9, True)])
def test_native_node_critical_boundary(boundary, distance, critical):
    node = make(boundary, 'native')
    seen, status = drive(node, boundary, (distance, 0.))
    assert seen == ['EVALUATING', 'FALLBACK_STOP']
    assert (status['native_pull_over']['reason'] == CRITICAL) is critical
    # Unchanged-route fallback: the legacy stop policy takes over, nothing is sent.
    assert node.policy.active and status['selected_action'] == 'request_stop'
    assert not node.native.policy.route_attempted and node.native.policy.mission is None
    assert no_commands(boundary)


@pytest.mark.parametrize('distance,critical', [(50.1, False), (50., True), (49.9, True)])
def test_native_state_machine_evaluates_candidates_only_above_critical(distance, critical):
    policy = NativePullOver()
    policy.step(0., native_input(distance=distance))
    assert policy.state == 'EVALUATING'
    intent = policy.step(.5, native_input(distance=distance, sample_time=.5))
    if critical:
        assert policy.state == 'FALLBACK_STOP' and policy.reason == CRITICAL
        assert intent.kind == 'request_stop' and not policy.route_attempted
    else:
        assert policy.state == 'REQUESTING_PULL_OVER' and intent.kind == 'pull_over'


def test_native_state_machine_above_critical_still_needs_verified_candidate():
    policy = NativePullOver()
    policy.step(0., native_input(distance=100.1, candidate_verified=False, blocker='blocked'))
    policy.step(.5, native_input(distance=100.1, sample_time=.5, candidate_verified=False, blocker='blocked'))
    assert policy.state == 'EVALUATING'
    intent = policy.step(1., native_input(distance=100.1, sample_time=1.,
                                          candidate_verified=False, blocker='blocked'))
    assert policy.state == 'FALLBACK_STOP' and policy.reason == 'blocked'
    assert intent.kind == 'request_stop' and not policy.route_attempted


@pytest.mark.parametrize('distance,critical', [(50.1, False), (50., True), (49.9, True)])
def test_legacy_pull_over_critical_boundary(boundary, distance, critical):
    node = make(boundary, 'legacy')
    seen, status = drive(node, boundary, (distance, 0.))
    assert ('SEARCHING_SHOULDER' in seen) is (not critical)
    assert seen[-1] == 'STOPPING' and node.policy.active
    assert (status['fallback_reason'] == 'ambulance_within_minimum_distance') is critical
    assert status['planning_available'] is False and no_commands(boundary)


# ---- C. direction-independent trigger; screening unchanged ----

def road_map(variant='two_way'):
    source = adjacent_snapshot()
    source['lanes']['1'] = lane(-500, 200, 0, [2], [10])
    source['lanes']['1']['adjacent'] = [3]
    source['lanes']['3'] = lane(-500, 200, 3.5)
    source['lanes']['3']['adjacent'] = [1]
    if variant != 'oncoming_lane_unmapped':
        # A mapped oncoming lanelet of a two-way road.
        source['lanes']['4'] = lane(-500, 200, 7.)
        source['lanes']['4']['center'].reverse()
    if variant == 'intersection':
        source['lanes']['1']['intersection'] = True
    return source


def directions(d):
    # start, velocity, map variant, relative-motion reason, approach flag that is set
    two_way, unmapped = 'two_way', 'oncoming_lane_unmapped'
    return {
        'behind': ((-d, 0.), (15., 0.), two_way, '', 'approaching_from_behind'),
        'head_on': ((d, 0.), (-15., 0.), two_way, '', 'approaching_from_ahead'),
        # Beside the route, outside the ego road polygons: no longer rejected for
        # corridor membership.
        'head_on_in_unmapped_oncoming_lane': ((math.sqrt(d*d-49.), 7.), (-15., 0.), unmapped,
                                              '', 'approaching_from_ahead'),
        'behind_beside_route': ((-math.sqrt(d*d-49.), 7.), (15., 0.), unmapped,
                                '', 'approaching_from_behind'),
        # A mapped oncoming lanelet matches the SRM better than the ego road, so
        # the existing competing-geometry check still fails closed.
        'head_on_in_mapped_oncoming_lane': ((math.sqrt(d*d-49.), 7.), (-15., 0.), two_way,
                                            'relative_motion_geometry_ambiguous', None),
        # Beyond the unchanged 8 m route-relevance cap.
        'opposite_carriageway': ((math.sqrt(d*d-144.), 12.), (-15., 0.), two_way,
                                 'ambulance_outside_ego_road_corridor', None),
        # 5 m/s keeps the receding ambulance inside the radius for the whole decision.
        'moving_away_ahead': ((d, 0.), (5., 0.), two_way, 'ambulance_not_behind', None),
        'moving_away_behind': ((-d, 0.), (-5., 0.), two_way, 'ambulance_heading_incompatible', None),
        'moving_away_beside_route': ((math.sqrt(d*d-49.), 7.), (5., 0.), unmapped,
                                     'ambulance_not_behind', None),
        # Slow enough to still be near the route when the status is read.
        'crossing': ((d, -1.), (0., 3.), two_way, 'ambulance_heading_incompatible', None),
        'ambiguous_geometry': ((-d, 0.), (15., 0.), 'intersection',
                               'relative_motion_geometry_ambiguous', None),
    }


@pytest.mark.parametrize('mode', ['generic', 'legacy', 'native', 'both'])
@pytest.mark.parametrize('case', list(directions(140.)))
def test_trigger_is_not_vetoed_by_direction_or_motion_geometry(boundary, mode, case):
    # 140 m is inside the pull-over band; the generic radius is 100 m, so it is
    # exercised at 90 m with the same geometry.
    start, velocity, variant, reason, approach = directions(
        90. if mode == 'generic' else 140.)[case]
    node = make(boundary, mode)
    node.on_active_map(String(data=json.dumps(road_map(variant))))
    node.shoulder_limits = limits()

    def objects(now):
        msg = PredictedObjects(); msg.header.frame_id = 'map'
        msg.header.stamp = Time(sec=int(now), nanosec=int(now % 1*1e9))
        node.on_objects(msg)
    seen, status = drive(node, boundary, start, velocity, before=objects)
    # Initial detection happened and ended in the existing stop fallback.
    assert node.policy.active and status['selected_action'] == 'request_stop'
    if mode in ('native', 'both'):
        assert seen == ['EVALUATING', 'FALLBACK_STOP']
        assert status['native_pull_over']['reason'] != CRITICAL
        assert not status['native_pull_over']['execution_authorized']
    elif mode == 'legacy':
        assert seen[:2] == ['MONITORING', 'SEARCHING_SHOULDER'] and seen[-1] == 'STOPPING'
    else:
        assert seen == ['MONITORING', 'STOPPING']
        assert status['relative_motion']['reason'] == 'relative_motion_not_evaluated'
    if mode != 'generic':
        # Relative motion is still evaluated and published, but only as a
        # diagnostic: shoulder screening admits on distance and geometry alone.
        motion = status['relative_motion']
        assert motion['reason'] == reason
        for flag in ('approaching_from_behind', 'approaching_from_ahead'):
            assert motion[flag] is (flag == approach)
        assert motion['converging'] is (approach is not None)
        assert (motion['conflict_time_s'] is not None) is (approach is not None)
        rows = status['shoulder_search']['candidates']
        if variant == 'intersection':
            # Rejected for its own geometry, not for ambulance motion.
            assert rows and status['selected_shoulder_candidate'] is None
            assert all(not r['accepted'] and r['rejection_reasons'] == ['intersection_or_turn_lane']
                       for r in rows)
        else:
            assert rows and status['selected_shoulder_candidate'] is not None
            assert all(r['accepted'] and r['rejection_reasons'] == [] for r in rows)
        if approach is not None:
            # At this range and closing speed the catch-up time is short; it is
            # reported, never used to veto the candidate.
            assert 0 < motion['conflict_time_s'] < 15.
    assert status['planning_available'] is False and no_commands(boundary)


# ---- D. release radius and operator confirmation ----

def confirm(node):
    return node.confirm_resume(Trigger.Request(), Trigger.Response())


def held(boundary, monkeypatch, mode, ambulance_x):
    """An own, acknowledged hold with the ambulance stationary; ego stopped at x=100."""
    boundary.overrides.update(MODES[mode])
    boundary.overrides.update({'execute_actions': True, 'native_pull_over.dry_run': False})
    node = EmergencyYieldNode()
    feed(node, boundary, 1., ambulance_x=ambulance_x)
    node.adapter.observe(IsStopped(data=True, requested_sources=[node.adapter.source]))
    node.adapter.command_state = True
    node.policy.adopt_hold()
    node.saved_route_id, node.saved_map_id = node.route_id, node.map_id
    node.context_changed = False
    if node.native:
        node.native.policy.state = 'FALLBACK_STOP'
    commands = []
    monkeypatch.setattr(node.adapter, 'request', commands.append)

    def advance(now):
        boundary.clock[0] = now
        stamp = node.get_clock().now().to_msg()
        ego = Odometry(); ego.header.frame_id = 'map'; ego.header.stamp = stamp
        ego.child_frame_id = 'base_link'; ego.pose.pose.position.x = 100.
        ego.pose.pose.orientation.w = 1.
        node.on_ego(ego)
        trajectory = Trajectory(); trajectory.header = ego.header
        for x in (100., 110., 120.):
            pt = TrajectoryPoint(); pt.pose.position.x = x; pt.pose.orientation.w = 1.
            pt.longitudinal_velocity_mps = 2.
            trajectory.points.append(pt)
        node.on_trajectory(trajectory)
        node.on_srm(String(data=json.dumps(srm_payload())))
        node.tick()
        return json.loads(boundary.pubs['/v2x/emergency_yield/status'][-1].data)
    return node, commands, advance


RELEASE_MODES = ['generic', 'legacy', 'native']
HOLD_TIMES = [1.+.25*i for i in range(1, 15)]   # 3.5 s of fresh samples


@pytest.mark.parametrize('mode', RELEASE_MODES)
def test_exactly_150m_never_satisfies_clearance(boundary, monkeypatch, mode):
    node, commands, advance = held(boundary, monkeypatch, mode, 250.)
    for t in HOLD_TIMES:
        status = advance(t)
        assert status['distance_m'] == 150. and status['yield_release_radius_m'] == 150.
        assert not node.policy.passed and not status['radius_clearance_confirmed']
        assert not confirm(node).success and not node.resume_confirmed
    assert node.policy.active and False not in commands


@pytest.mark.parametrize('mode', RELEASE_MODES)
def test_beyond_150m_needs_confirmation_time_and_operator_confirmation(boundary, monkeypatch, mode):
    node, commands, advance = held(boundary, monkeypatch, mode, 250.1)
    status = advance(HOLD_TIMES[0])
    assert status['distance_m'] > 150. and not node.policy.passed
    assert not confirm(node).success          # clearance time not yet served
    for t in HOLD_TIMES[1:]:
        status = advance(t)
    assert node.policy.passed and node.policy.state == 'WAITING_FOR_AMBULANCE'
    assert status['resume_confirmation_required'] is True and status['resume_confirmed'] is False
    assert False not in commands               # distance clearance alone releases nothing
    assert confirm(node).success
    advance(5.)
    assert False in commands and node.policy.state == 'RESUMING'


def fault_route(node):
    route = node.route; route.uuid.uuid[0] = 9
    node.on_route(route)


FAULTS = {
    'route_changed': fault_route,
    'trajectory_invalid': lambda node: setattr(node.trajectory, 'points', []),
    'own_stop_lost': lambda node: node.adapter.observe(IsStopped()),
    'other_stop_requester': lambda node: node.on_stop(IsStopped(
        data=True, requested_sources=[node.adapter.source, 'safety'])),
    'stop_outcome_unknown': lambda node: setattr(node.adapter, 'outcome_unknown', True),
    'not_autonomous': lambda node: node.on_mode(OperationModeState(
        mode=OperationModeState.STOP, is_autoware_control_enabled=True)),
    # The authority is fixed at construction (action_authority.py): a passive authority.
    'execute_actions_off': lambda node: setattr(node, 'action_authority', __import__(
        'cuip_v2x_emergency_yield.action_authority', fromlist=['ActionAuthority']).ActionAuthority(
        node.p['deployment_profile'], False)),
    'actions_inhibited': lambda node: setattr(node, 'actions_inhibited', True),
}


@pytest.mark.parametrize('mode', RELEASE_MODES)
@pytest.mark.parametrize('fault', list(FAULTS))
def test_confirmation_cannot_bypass_other_release_checks(boundary, monkeypatch, mode, fault):
    node, commands, advance = held(boundary, monkeypatch, mode, 250.1)
    for t in HOLD_TIMES:
        advance(t)
    assert node.policy.passed
    FAULTS[fault](node)
    assert not confirm(node).success and not node.resume_confirmed
    assert False not in commands


@pytest.mark.parametrize('mode', RELEASE_MODES)
def test_confirmation_is_revoked_by_reentry_and_by_a_new_encounter(boundary, monkeypatch, mode):
    node, commands, advance = held(boundary, monkeypatch, mode, 250.1)
    for t in HOLD_TIMES:
        advance(t)
    assert confirm(node).success
    node.tracker.reset('new encounter')        # a new acquisition is a new session
    advance(4.75)
    assert not node.resume_confirmed and not node.policy.passed
    for t in (5., 5.5, 6., 6.5, 7., 7.5):
        advance(t)
    assert node.policy.passed and confirm(node).success
    node.projection.forward = lambda lat, lon: (250., 0.)   # back to exactly 150 m
    advance(7.6)
    assert not node.resume_confirmed and not node.policy.passed and node.policy.active
    assert not confirm(node).success
    assert node.policy.state != 'IDLE'


def test_native_dry_run_refuses_confirmation(boundary, monkeypatch):
    node, commands, advance = held(boundary, monkeypatch, 'native', 250.1)
    for t in HOLD_TIMES:
        advance(t)
    node.p['native_pull_over.dry_run'] = True
    assert not confirm(node).success


# ---- F. Task 5H fail-closed, nothing executed ----

@pytest.mark.parametrize('settings', [
    {}, {'native_pull_over.route_actions_enabled': True},
    {'native_pull_over.route_actions_enabled': True, 'native_pull_over.dry_run': False},
    {'native_pull_over.route_actions_enabled': True, 'execute_actions': True}])
def test_native_detection_at_140m_stays_unauthorized_and_sends_nothing(boundary, settings):
    boundary.overrides.update(NATIVE)
    boundary.overrides.update(settings)
    node = EmergencyYieldNode()
    node.on_active_map(String(data=json.dumps(road_map())))
    node.shoulder_limits = limits()

    def objects(now):
        msg = PredictedObjects(); msg.header.frame_id = 'map'
        msg.header.stamp = Time(sec=int(now), nanosec=int(now % 1*1e9))
        node.on_objects(msg)
    seen, status = drive(node, boundary, (-140., 0.), (15., 0.), before=objects)
    native = status['native_pull_over']
    assert seen == ['EVALUATING', 'FALLBACK_STOP']
    assert NativeBridge.request_scope_verified(node.native) is False
    assert native['request_scope_verified'] is False and native['execution_authorized'] is False
    assert native['candidate_verified'] is False and status['planning_available'] is False
    assert not node.native.policy.route_attempted and node.native.policy.mission is None
    assert not node.native.router.ledger and node.native.router.future is None
    assert status['stop_service_request'] is None and no_commands(boundary)


def test_defaults_are_non_executing(boundary):
    node = EmergencyYieldNode()
    assert node.p['execute_actions'] is False
    assert node.p['native_pull_over.dry_run'] is True
    assert node.p['native_pull_over.route_actions_enabled'] is False


# ---- legacy pull-over configuration guard ----

@pytest.mark.parametrize('detection,minimum', [(150., 100.), (100.1, 100.), (120., 60.)])
def test_legacy_detection_above_critical_is_accepted(boundary, detection, minimum):
    boundary.overrides.update({'pull_over.enabled': True, 'pull_over.detection_distance_m': detection,
                               'pull_over.minimum_ambulance_distance_m': minimum})
    node = EmergencyYieldNode()
    assert node.policy.c.yield_trigger_distance_m == detection
    assert node.policy.minimum_distance == minimum


@pytest.mark.parametrize('detection,minimum', [(100., 100.), (99.9, 100.), (50., 100.), (150., 150.), (150., 200.)])
@pytest.mark.parametrize('native', [False, True])
def test_legacy_detection_at_or_below_critical_is_rejected(boundary, detection, minimum, native):
    boundary.overrides.update({'pull_over.enabled': True, 'native_pull_over.enabled': native,
                               'pull_over.detection_distance_m': detection,
                               'pull_over.minimum_ambulance_distance_m': minimum})
    with pytest.raises(ValueError) as error:
        EmergencyYieldNode()
    message = str(error.value)
    assert 'pull_over.detection_distance_m' in message
    assert 'pull_over.minimum_ambulance_distance_m' in message
    assert f'{detection:g}' in message and f'{minimum:g}' in message


@pytest.mark.parametrize('native', [False, True])
def test_guard_does_not_apply_when_legacy_pull_over_is_disabled(boundary, native):
    boundary.overrides.update({'native_pull_over.enabled': native,
                               'pull_over.detection_distance_m': 50.})
    node = EmergencyYieldNode()
    assert node.policy.c.yield_trigger_distance_m == (150. if native else 100.)
    assert node.p['pull_over.detection_distance_m'] == 50.
