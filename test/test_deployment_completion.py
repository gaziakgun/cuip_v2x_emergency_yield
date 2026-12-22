"""Request-scope verification, passage recognition, sparse-path validation and the
vehicle deployment gate. Mocked ROS boundary and fake service clients only: no DDS,
no live service, no simulator."""
import copy
import json
import math
import pathlib
import time
from types import SimpleNamespace as NS

import pytest
import yaml
from builtin_interfaces.msg import Time
from rclpy.node import Node
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from autoware_map_msgs.msg import MapProjectorInfo
from autoware_perception_msgs.msg import PredictedObjects
from autoware_internal_planning_msgs.msg import PathWithLaneId, PathPointWithLaneId
from autoware_planning_msgs.msg import (LaneletRoute, LaneletSegment, LaneletPrimitive,
                                        Trajectory, TrajectoryPoint)
from autoware_adapi_v1_msgs.msg import OperationModeState, RouteState
from tier4_control_msgs.msg import IsStopped
from tier4_planning_msgs.msg import RerouteAvailability

from cuip_v2x_emergency_yield import deployment
from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
from cuip_v2x_emergency_yield.native_bridge import approach_side
from cuip_v2x_emergency_yield.native_pull_over import Intent, NativeInput
from cuip_v2x_emergency_yield.native_safety import (
    resample_for_validation, safe_path, rejoins_route, ends_at, pose_tuple)
from cuip_v2x_emergency_yield.shoulder_search import (
    MOTION_FIELDS, ShoulderSearch, motion_status, passage_evidence, relative_motion)
from test_native_node import boundary  # noqa: F401  (mocked ROS boundary)
from test_radius_trigger import srm_payload
from test_shoulder_search import lane, limits, snapshot, tracked_motion

PACKAGE = pathlib.Path(__file__).resolve().parents[1]
EXECUTE = {'native_pull_over.enabled': True, 'execute_actions': True,
           'native_pull_over.dry_run': False, 'native_pull_over.route_actions_enabled': True}
EGO_X = 40.


# ---------------------------------------------------------------- passage evidence

def moving(**changes):
    values = dict(reliable=True, converging=False, approaching_from_behind=False,
                  approaching_from_ahead=False, receding_ahead=True, receding_behind=False,
                  longitudinal_m=160., distance_m=160., closing_speed_mps=5., reason='ambulance_not_behind')
    values.update(changes)
    return values


HEAD_ON_PASSED = dict(receding_ahead=False, receding_behind=True, longitudinal_m=-160.,
                      closing_speed_mps=-5., reason='ambulance_heading_incompatible')


def test_same_direction_passage_is_recognised():
    assert passage_evidence(moving(), 150., 'behind') == dict(passed=True, direction='same_direction', reason='')


def test_head_on_passage_is_recognised():
    assert passage_evidence(moving(**HEAD_ON_PASSED), 150., 'ahead') == dict(
        passed=True, direction='head_on', reason='')


@pytest.mark.parametrize('base,side', [({}, 'behind'), (HEAD_ON_PASSED, 'ahead')])
@pytest.mark.parametrize('changes,reason', [
    (dict(reliable=False), 'relative_motion_unreliable_or_stale'),
    (dict(reliable=None), 'relative_motion_unreliable_or_stale'),
    (dict(converging=True), 'ambulance_still_approaching'),
    (dict(converging=None), 'ambulance_still_approaching'),
    (dict(approaching_from_behind=True), 'ambulance_still_approaching'),
    (dict(approaching_from_ahead=True), 'ambulance_still_approaching'),
    (dict(receding_ahead=False, receding_behind=False), 'ambulance_not_moving_away'),
    (dict(receding_ahead=True, receding_behind=True), 'inconsistent_direction_evidence'),
    (dict(distance_m=150.), 'insufficient_separation'),
    (dict(distance_m=math.nan), 'passage_inputs_missing_or_nonfinite'),
    (dict(longitudinal_m=None), 'passage_inputs_missing_or_nonfinite'),
    (dict(closing_speed_mps='5'), 'passage_inputs_missing_or_nonfinite'),
])
def test_passage_negative_cases(base, side, changes, reason):
    result = passage_evidence(moving(**dict(base, **changes)), 150., side)
    assert result['passed'] is False and result['reason'] == reason


@pytest.mark.parametrize('base,side,boundary_value', [({}, 'behind', 150.), (HEAD_ON_PASSED, 'ahead', -150.)])
def test_passage_needs_more_than_the_clearance_radius_along_the_route(base, side, boundary_value):
    at = passage_evidence(moving(**dict(base, longitudinal_m=boundary_value)), 150., side)
    assert not at['passed'] and at['reason'] == 'insufficient_separation'
    beyond = passage_evidence(moving(**dict(base, longitudinal_m=boundary_value*1.001)), 150., side)
    assert beyond['passed']


def test_passage_is_bound_to_the_approach_side_of_the_encounter():
    # An ambulance ahead and pulling away never passed an ego it approached head-on,
    # and one receding behind never passed an ego it approached from behind.
    assert passage_evidence(moving(), 150., 'ahead')['reason'] == 'passage_side_inconsistent_with_approach'
    assert passage_evidence(moving(**HEAD_ON_PASSED), 150., 'behind')['reason'] == (
        'passage_side_inconsistent_with_approach')
    for side in (None, '', 'both', True):
        assert passage_evidence(moving(), 150., side)['reason'] == 'approach_side_not_established_for_encounter'
    wrong_side = moving(longitudinal_m=-160.)
    assert passage_evidence(wrong_side, 150., 'behind')['reason'] == 'inconsistent_direction_evidence'


def test_request_without_approach_direction_accepts_either_receding_side():
    # Distance-only admission: the request may be made with no established
    # approach direction. Then moving away on either side, beyond the radius, counts.
    assert passage_evidence(moving(), 150., 'unknown') == dict(
        passed=True, direction='same_direction', reason='')
    assert passage_evidence(moving(**HEAD_ON_PASSED), 150., 'unknown') == dict(
        passed=True, direction='head_on', reason='')
    # Every other requirement still holds.
    assert passage_evidence(moving(distance_m=150.), 150., 'unknown')['reason'] == 'insufficient_separation'
    assert passage_evidence(moving(converging=True), 150., 'unknown')['reason'] == 'ambulance_still_approaching'
    assert passage_evidence(moving(receding_ahead=False), 150., 'unknown')['reason'] == 'ambulance_not_moving_away'
    assert passage_evidence(moving(reliable=False), 150., 'unknown')['passed'] is False
    assert passage_evidence(moving(longitudinal_m=-160.), 150., 'unknown')['reason'] == (
        'inconsistent_direction_evidence')


@pytest.mark.parametrize('motion', [None, {}, 'passed', dict(reliable=True)])
def test_passage_rejects_missing_evidence(motion):
    assert passage_evidence(motion, 150., 'behind')['passed'] is False


@pytest.mark.parametrize('radius', [0., -1., math.nan, None, '150'])
def test_passage_rejects_invalid_radius(radius):
    assert passage_evidence(moving(), radius, 'behind')['passed'] is False


def long_road():
    s = snapshot()
    s['lanes']['1'] = lane(-500, 200, 0, [2], [10])
    s['lanes']['2'] = lane(200, 1500, 0)
    return ShoulderSearch(s)


@pytest.mark.parametrize('x,vx,side,direction', [
    (320., 6., 'behind', 'same_direction'),     # overtook the ego, now 170 m ahead and faster
    (-20., -6., 'ahead', 'head_on'),            # crossed the ego, now 170 m behind, opposite way
])
def test_real_relative_motion_feeds_passage_for_both_directions(x, vx, side, direction):
    motion = tracked_motion(long_road(), x=x, vx=vx, ego=NS(x=150., y=0.), ego_velocity=0.)
    assert motion['reliable'] and not motion['converging']
    assert motion['receding_ahead'] is (direction == 'same_direction')
    assert motion['receding_behind'] is (direction == 'head_on')
    assert motion['heading_relation'] == ('same_direction' if vx > 0 else 'opposite_direction')
    assert passage_evidence(motion, 150., side) == dict(passed=True, direction=direction, reason='')


@pytest.mark.parametrize('x,vx,side', [
    (-20., 6., 'behind'),     # still behind and closing
    (320., -6., 'ahead'),     # still ahead and closing head-on
    (250., 6., 'behind'),     # passed but only 100 m ahead
    (50., -6., 'ahead'),      # crossed but only 100 m behind
    (320., 6., 'ahead'),      # ahead and receding, but the approach was head-on
])
def test_real_relative_motion_rejects_incomplete_passage(x, vx, side):
    motion = tracked_motion(long_road(), x=x, vx=vx, ego=NS(x=150., y=0.), ego_velocity=0.)
    assert passage_evidence(motion, 150., side)['passed'] is False


def test_stale_track_gives_no_passage():
    from cuip_v2x_emergency_yield.emergency_tracker import EmergencyTracker
    tracker = EmergencyTracker()
    for i in range(7):
        tracker.update(1.+i*.1, 320.+i*.6, 0.)
    search, ego = long_road(), NS(x=150., y=0.)
    fresh = relative_motion(search, tracker.estimate(1.6), ego, 0., 0., 173.6, route_ids=[1, 2])
    assert passage_evidence(fresh, 150., 'behind')['passed']
    stale = relative_motion(search, tracker.estimate(2.7), ego, 0., 0., 173.6, route_ids=[1, 2])
    assert passage_evidence(stale, 150., 'behind')['reason'] == 'relative_motion_unreliable_or_stale'


def test_motion_status_has_a_fixed_json_safe_schema():
    for motion in ({}, None, tracked_motion(), tracked_motion(x=180., vx=-5.), tracked_motion(y=50.)):
        status = motion_status(motion)
        assert list(status) == list(MOTION_FIELDS)
        json.dumps(status, allow_nan=False)
    assert motion_status({})['reason'] == 'relative_motion_not_evaluated'
    assert motion_status(dict(extra=1, reliable=True))['reliable'] is True
    assert 'extra' not in motion_status(dict(extra=1))


# ---------------------------------------------------------------- sparse path validation

def pose(x, y=0., yaw=0., z=0.):
    return dict(position=dict(x=x, y=y, z=z), orientation=dict(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2)))


def straight(spacing, length=20., y=0., velocity=2.):
    count = int(round(length/spacing))
    return [dict(pose=pose(i*spacing, y), longitudinal_velocity_mps=velocity) for i in range(count+1)]


ROAD = [[-10., -1.5], [40., -1.5], [40., 1.5], [-10., 1.5]]


def test_resampling_keeps_every_original_sample_and_bounds_the_gap():
    points = straight(2.)
    result, evidence = resample_for_validation(points, 1., 2.5)
    originals = [p for p in result if not p.get('validation_interpolated')]
    assert [p['pose'] for p in originals] == [p['pose'] for p in points]
    gaps = [math.dist(pose_tuple(a['pose'])[:2], pose_tuple(b['pose'])[:2]) for a, b in zip(result, result[1:])]
    assert max(gaps) <= 1. and evidence['resampled_segment_count'] == 10
    assert evidence['source_max_gap_m'] == pytest.approx(2.) and evidence['inserted_point_count'] == 20
    assert all('validation_sweep_allowance_m' not in p for p in points)   # input not mutated


def test_dense_path_is_returned_unchanged():
    points = straight(.5)
    result, evidence = resample_for_validation(points, 1., 2.5)
    assert result == points and evidence['resampled_segment_count'] == 0


@pytest.mark.parametrize('spacing,strict,resampled', [(.5, True, True), (1., True, True), (1.0002, False, True),
                                                      (2., False, True), (2.5, False, True), (2.6, False, False),
                                                      (3., False, False)])
def test_sparse_path_passes_only_through_validated_resampling(spacing, strict, resampled):
    points = straight(spacing, length=spacing*8)
    assert safe_path(points, [ROAD], limits(), .3, []) is strict
    assert safe_path(points, [ROAD], limits(), .3, [], source_gap_limit=2.5) is resampled


def test_resampling_does_not_hide_a_path_that_leaves_the_corridor_or_hits_an_obstacle():
    outside = straight(2., y=.4)      # 1.01 m half width + 0.3 m margin + 0.4 m offset > 1.5 m
    assert not safe_path(outside, [ROAD], limits(), .3, [], source_gap_limit=2.5)
    inside = straight(2.)
    assert safe_path(inside, [ROAD], limits(), .3, [], source_gap_limit=2.5)
    # The obstacle sits between two original samples.
    assert not safe_path(inside, [ROAD], limits(), .3, [(11., 0., .2)], source_gap_limit=2.5)
    assert not safe_path(inside, [ROAD], limits(), .3, None, source_gap_limit=2.5)


def test_resampling_keeps_the_yaw_step_bound_on_original_samples():
    turning = [dict(pose=pose(0.), longitudinal_velocity_mps=2.),
               dict(pose=pose(2., .2, .3), longitudinal_velocity_mps=2.)]
    with pytest.raises(ValueError):
        resample_for_validation(turning, 1., 2.5)
    wide = [[-10., -6.], [40., -6.], [40., 6.], [-10., 6.]]
    assert not safe_path(turning, [wide], limits(), .3, [], source_gap_limit=2.5)


def test_resampling_charges_the_chord_approximation_of_a_curved_segment():
    curved = [dict(pose=pose(0.), longitudinal_velocity_mps=2.),
              dict(pose=pose(2.4, .25, .2), longitudinal_velocity_mps=2.)]
    result, _ = resample_for_validation(curved, 1., 2.5)
    gap = math.hypot(2.4, .25)
    assert result[-1]['validation_sweep_allowance_m'] == pytest.approx((gap/2)*math.tan(.2/4))
    assert all(p['validation_sweep_allowance_m'] > 0 for p in result[1:])
    straight_result, _ = resample_for_validation(straight(2.), 1., 2.5)
    assert all(p['validation_sweep_allowance_m'] == 0 for p in straight_result[1:])


def test_tiny_curvature_allowance_never_collapses_the_swept_hull():
    # A yaw change far below a coordinate ULP gives a sub-ULP allowance.
    nearly_straight = [dict(pose=pose(i*2., 0., i*1e-13), longitudinal_velocity_mps=2.) for i in range(9)]
    result, _ = resample_for_validation(nearly_straight, 1., 2.5)
    assert 0 < max(p.get('validation_sweep_allowance_m', 0.) for p in result) < 1e-12
    assert safe_path(nearly_straight, [ROAD], limits(), .3, [], source_gap_limit=2.5)


def test_resampling_rejects_reverse_or_invalid_samples_and_limits():
    reverse = straight(2.); reverse[3]['longitudinal_velocity_mps'] = -1.
    assert not safe_path(reverse, [ROAD], limits(), .3, [], source_gap_limit=2.5)
    nonfinite = straight(2.); nonfinite[3]['pose']['position']['x'] = math.nan
    assert not safe_path(nonfinite, [ROAD], limits(), .3, [], source_gap_limit=2.5)
    for limits_pair in ((0., 2.5), (1., .5), (math.nan, 2.5), (1., math.inf)):
        with pytest.raises(ValueError):
            resample_for_validation(straight(2.), *limits_pair)


def test_route_rejoin_and_goal_termination_helpers():
    lanes = {1: lane(0, 200, 0), 2: lane(0, 200, 3.5)}
    assert rejoins_route(pose(50.), lanes, {1}, .3)
    assert not rejoins_route(pose(50., 0., math.pi), lanes, {1}, .3)       # wrong direction
    assert not rejoins_route(pose(50., 0., .4), lanes, {1}, .3)            # heading beyond tolerance
    assert not rejoins_route(pose(50., -3.5), lanes, {1}, .3)              # still in the refuge
    assert not rejoins_route(pose(50., 3.5), lanes, {1}, .3)               # on a lane that is not the route
    assert not rejoins_route(pose(50.), lanes, set(), .3)
    assert not rejoins_route(dict(position={}), lanes, {1}, .3)
    assert ends_at(pose(10.3, 0.), pose(10., 0.), .5, .3)
    assert not ends_at(pose(10.6, 0.), pose(10., 0.), .5, .3)
    assert not ends_at(pose(10., 0., .4), pose(10., 0.), .5, .3)
    assert not ends_at({}, pose(10.), .5, .3)


# ---------------------------------------------------------------- deployment gate

def test_capability_list_blocks_native_execution_until_validated():
    names = [name for name, _, _ in deployment.NATIVE_EXECUTION_REQUIREMENTS]
    assert len(names) == len(set(names))
    blockers = dict(deployment.native_execution_blockers())
    assert set(blockers) == {'goal_planner_refuge_entry', 'start_planner_forward_return',
                             'route_restoration_before_arrived'}
    satisfied = {name for name, done, _ in deployment.NATIVE_EXECUTION_REQUIREMENTS if done}
    assert satisfied == {'request_scope_verification', 'direction_independent_passage',
                         'sparse_path_validation'}


def parameters(**changes):
    values = {'native_pull_over.enabled': True, 'execute_actions': True,
              'native_pull_over.dry_run': False, 'native_pull_over.route_actions_enabled': True}
    values.update(changes)
    return values


def test_startup_refusal_only_for_requested_native_execution_on_a_vehicle_clock():
    text = deployment.startup_refusal(parameters(), simulation_clock=False)
    for name, _ in deployment.native_execution_blockers():
        assert name in text
    assert 'in-lane stop' in text
    assert deployment.startup_refusal(parameters(), simulation_clock=True) == ''
    for change in ({'native_pull_over.enabled': False}, {'execute_actions': False},
                   {'native_pull_over.dry_run': True}, {'native_pull_over.route_actions_enabled': False}):
        assert not deployment.native_execution_requested(parameters(**change))
        assert deployment.startup_refusal(parameters(**change), simulation_clock=False) == ''


def sim_clock(monkeypatch, value=True):
    monkeypatch.setattr(Node, 'get_parameter', lambda self, name: NS(value=value), raising=False)


@pytest.mark.parametrize('clock', ['unknown', False, 'true', 1])
def test_node_refuses_native_execution_on_a_vehicle_clock(boundary, monkeypatch, clock):
    if clock != 'unknown':
        sim_clock(monkeypatch, clock)
    boundary.overrides.update(EXECUTE)
    with pytest.raises(ValueError) as error:
        EmergencyYieldNode()
    assert 'native pull-over execution is not available on a vehicle' in str(error.value)
    assert 'goal_planner_refuge_entry' in str(error.value)
    assert not boundary.clients and not boundary.pubs     # refused before any ROS entity exists


@pytest.mark.parametrize('change', [{'native_pull_over.dry_run': True}, {'execute_actions': False},
                                    {'native_pull_over.route_actions_enabled': False},
                                    {'native_pull_over.enabled': False}])
def test_node_starts_on_a_vehicle_clock_when_native_execution_is_not_requested(boundary, change):
    boundary.overrides.update(EXECUTE)
    boundary.overrides.update(change)
    node = EmergencyYieldNode()
    assert node.simulation_clock is False


def test_node_may_execute_native_pull_over_on_a_simulation_clock_only(boundary, monkeypatch):
    sim_clock(monkeypatch)
    boundary.overrides.update(EXECUTE)
    node = EmergencyYieldNode()
    assert node.simulation_clock is True and node.native.router.enabled and not node.native.router.dry_run


@pytest.mark.parametrize('value', [.5, 3.1, math.nan, math.inf])
def test_source_gap_limit_is_bounded(boundary, value):
    boundary.overrides.update({'native_pull_over.enabled': True,
                               'native_pull_over.maximum_source_path_gap_m': value})
    with pytest.raises(ValueError):
        EmergencyYieldNode()


def profile(name):
    return yaml.safe_load((PACKAGE/'config'/name).read_text())['/**']['ros__parameters']


def flat(params, prefix=''):
    result = {}
    for key, value in params.items():
        if isinstance(value, dict):
            result.update(flat(value, prefix+key+'.'))
        else:
            result[prefix+key] = value
    return result


def test_in_lane_stop_vehicle_profile_starts_and_is_simulation_free(boundary):
    params = profile('vehicle_in_lane_stop.yaml')
    assert params['use_sim_time'] is False and params['execute_actions'] is True
    assert params['native_pull_over'] == dict(enabled=False, dry_run=True, route_actions_enabled=False)
    assert params['pull_over'] == dict(enabled=False)
    assert (params['yield_trigger_distance_m'], params['yield_release_distance_m']) == (100., 150.)
    boundary.overrides.update(flat(params))
    node = EmergencyYieldNode()
    assert node.native is None and not node.policy.enabled and node.p['execute_actions'] is True
    assert (node.policy.c.yield_trigger_distance_m, node.policy.c.yield_release_distance_m) == (100., 150.)


def test_native_vehicle_profile_fails_closed_at_startup(boundary):
    params = profile('vehicle_native_pull_over.yaml')
    assert params['use_sim_time'] is False
    native = params['native_pull_over']
    assert (native['enabled'], native['dry_run'], native['route_actions_enabled']) == (True, False, True)
    assert (native['yield_radius_m'], native['critical_distance_m']) == (150., 50.)
    boundary.overrides.update(flat(params))
    with pytest.raises(ValueError) as error:
        EmergencyYieldNode()
    assert 'native pull-over execution is not available on a vehicle' in str(error.value)


@pytest.mark.parametrize('name,classifier', [('emergency_yield.yaml', False),
                                             ('vehicle_in_lane_stop.yaml', True),
                                             ('vehicle_shadow.yaml', True)])
def test_vehicle_input_modes(boundary, monkeypatch, name, classifier):
    """Classifier off (development file): SRM-only, legacy radius, no BSM subscription.
    Vehicle profiles (since 2026-12-10 the former stage-4 values): classifier on, BSM primary
    (subscribed), SRM fallback; oncoming/crossing off."""
    topics, depth = [], {}

    def subscription(self, cls, topic, callback, qos, *a, **kw):
        topics.append(topic)
        depth[topic] = qos.depth
        return NS()
    monkeypatch.setattr(Node, 'create_subscription', subscription)
    params = profile(name)
    assert params['use_sim_time'] is False
    assert params['execute_actions'] is (name == 'vehicle_in_lane_stop.yaml')
    boundary.overrides.update(flat(params))
    node = EmergencyYieldNode()
    assert node.ev_enabled is classifier
    assert ('/v2x/bsm' in topics) is classifier and '/v2x/srm' in topics
    # Several vehicles may send back-to-back: a deeper queue in classifier mode; the
    # legacy SRM-only subscription is unchanged (depth 1).
    assert depth['/v2x/srm'] == (20 if classifier else 1)
    if classifier:
        assert depth['/v2x/bsm'] == 20
    if classifier:
        assert params['monitored_station_ids'] == [19]
        assert params['input'] == dict(params['input'], primary='bsm', bsm=dict(enabled=True), srm=dict(enabled=True))
        assert params['oncoming']['enabled'] is False and params['crossing']['enabled'] is False
        assert node.input_config.bsm_enabled and node.input_config.primary == 'bsm'


def test_vehicle_profiles_and_launch_have_no_simulation_or_developer_content():
    for name in ('config/vehicle_in_lane_stop.yaml', 'config/vehicle_native_pull_over.yaml',
                 'config/vehicle_shadow.yaml',
                 'launch/vehicle.launch.py', 'cuip_v2x_emergency_yield/deployment.py'):
        text = (PACKAGE/name).read_text()
        assert '/home/' not in text and 'use_sim_time: true' not in text
    launch = (PACKAGE/'launch/vehicle.launch.py').read_text()
    assert "use_sim_time='false'" in launch and "DeclareLaunchArgument('use_sim_time'" not in launch
    assert 'vehicle_in_lane_stop.yaml' in launch and 'vehicle_native_pull_over.yaml' in launch
    assert 'vehicle_shadow.yaml' in launch and 'vehicle_ev_classifier.yaml' not in launch
    assert not (PACKAGE/'config/vehicle_ev_classifier.yaml').exists()   # merged into in_lane_stop


def test_development_defaults_are_unchanged():
    params = profile('emergency_yield.yaml')
    assert params['execute_actions'] is False and params['use_sim_time'] is False
    native = params['native_pull_over']
    assert (native['enabled'], native['dry_run'], native['route_actions_enabled']) == (False, True, False)
    assert (native['maximum_path_gap_m'], native['maximum_source_path_gap_m']) == (1., 2.5)


# ---------------------------------------------------------------- request scope, real node

class Future:
    def __init__(self):
        self.callbacks = []; self.value = None
    def add_done_callback(self, callback):
        self.callbacks.append(callback)
    def result(self):
        return self.value
    def complete(self, success=True, message=''):
        self.value = NS(status=NS(success=success, message=message), success=success, message=message)
        for callback in self.callbacks:
            callback(self)


class FakeClient:
    """Records requests; a response exists only when the test completes the future."""
    def __init__(self):
        self.requests = []; self.futures = []
    def service_is_ready(self):
        return True
    def call_async(self, request):
        self.requests.append(request); self.futures.append(Future())
        return self.futures[-1]


def refuge_map():
    source = snapshot()
    source['lanes'] = {'1': lane(-500, 600, 0, [], [10])}
    source['lanes']['1']['right_shoulder_permissions'] = {'10': True}
    source['shoulders']['10']['center3d'] = [[100., -3.5, 0.], [190., -3.5, 0.]]
    return source


def stamp(now):
    return Time(sec=int(now), nanosec=int(round(now % 1*1e9)) % 1000000000)


def lane_plan(spacing=.5):
    return [(20.+i*spacing, 0., 0., 2., [1]) for i in range(int(70/spacing)+1)]


def pull_over_plan(goal_x, spacing=.5, stop_short=0.):
    """Forward lateral shift from the lane into the refuge, ending stopped at the goal."""
    start, length, end = 106., 30., goal_x-stop_short
    points = []
    x = 20.
    while x < end-1e-9:
        if x <= start:
            y, yaw, ids = 0., 0., [1]
        elif x >= start+length:
            y, yaw, ids = -3.5, 0., [10]
        else:
            phase = math.pi*(x-start)/length
            y = -3.5*(1-math.cos(phase))/2
            yaw = math.atan(-3.5*math.sin(phase)*math.pi/(2*length))
            ids = [1, 10]
        points.append((x, y, yaw, min(2., max(.3, (end-x)*.5)), ids))
        x += spacing
    points.append((end, -3.5, 0., 0., [10]))
    return points


class Encounter:
    """One node, driven tick by tick with the inputs Autoware would publish."""
    def __init__(self, boundary, monkeypatch, execute=False, ambulance_speed=2.1, start_x=-112.):
        self.b = boundary
        # These fixtures replay live Goal Planner refinements measured from a
        # request at the refuge entry (the former nearest-target selection).
        boundary.overrides['pull_over.target_position_fraction'] = 0.
        if execute:
            sim_clock(monkeypatch)
            boundary.overrides.update(EXECUTE)
        else:
            boundary.overrides.update({'native_pull_over.enabled': True})
        self.node = node = EmergencyYieldNode()
        self.routing = {kind: FakeClient() for kind in ('pull_over', 'return', 'set_return')}
        self.stop = FakeClient()
        node.native.router.clients = self.routing
        node.adapter.client = self.stop
        node.on_active_map(String(data=json.dumps(refuge_map())))
        node.shoulder_limits = limits()
        self.ambulance_speed, self.start_x = ambulance_speed, start_x
        self.plan = lane_plan()
        self.started = None
        self.route = LaneletRoute(); self.route.header.frame_id = 'map'
        self.route.goal_pose.orientation.w = 1.; self.route.goal_pose.position.x = 390.
        self.route.uuid.uuid[0] = 1
        section = LaneletSegment(); primitive = LaneletPrimitive(id=1, primitive_type='lane')
        section.preferred_primitive = primitive; section.primitives = [primitive]
        self.route.segments = [section]

    def tick(self, now, ambulance=None, send_plan=True):
        node, b = self.node, self.b
        b.clock[0] = now
        node.map_receipt = time.monotonic()      # the map observer's heartbeat
        if self.started is None:
            self.started = now
            info = MapProjectorInfo(projector_type='TransverseMercator', vertical_datum='WGS84', scale_factor=1.)
            info.map_origin.latitude = 35.; info.map_origin.longitude = -85.
            node.on_info(info)
            node.on_route(self.route)
            node.on_mode(OperationModeState(mode=OperationModeState.AUTONOMOUS, is_autoware_control_enabled=True))
            node.on_route_state(RouteState(state=RouteState.SET))
            node.on_stop(IsStopped())
        position = ambulance or (self.start_x+self.ambulance_speed*(now-self.started), 0.)
        node.projection.forward = lambda lat, lon: position
        ego = Odometry(); ego.header.frame_id = 'map'; ego.header.stamp = stamp(now)
        ego.child_frame_id = 'base_link'; ego.pose.pose.orientation.w = 1.
        ego.pose.pose.position.x = EGO_X; ego.twist.twist.linear.x = 2.
        node.on_ego(ego)
        objects = PredictedObjects(); objects.header.frame_id = 'map'; objects.header.stamp = stamp(now)
        node.on_objects(objects)
        node.native.on_ready(RerouteAvailability(stamp=stamp(now), availability=True))
        if send_plan:
            path = PathWithLaneId(); path.header.frame_id = 'map'; path.header.stamp = stamp(now)
            trajectory = Trajectory(); trajectory.header.frame_id = 'map'; trajectory.header.stamp = stamp(now)
            for x, y, yaw, velocity, ids in self.plan:
                point = PathPointWithLaneId()
                point.point.pose.position.x = x; point.point.pose.position.y = y
                point.point.pose.orientation.z = math.sin(yaw/2); point.point.pose.orientation.w = math.cos(yaw/2)
                point.point.longitudinal_velocity_mps = velocity; point.lane_ids = ids
                path.points.append(point)
                trajectory.points.append(TrajectoryPoint(pose=copy.deepcopy(point.point.pose),
                                                         longitudinal_velocity_mps=velocity))
            node.native.on_path(path); node.on_trajectory(trajectory)
        node.on_srm(String(data=json.dumps(srm_payload())))
        node.tick()
        return json.loads(b.pubs['/v2x/emergency_yield/status'][-1].data)

    def run_until(self, condition, start=1., end=9., step=.1):
        now, status = start, None
        while now <= end+1e-9:
            status = self.tick(now)
            if condition(status):
                return now, status
            now = round(now+step, 6)
        raise AssertionError('condition not reached; last state=%s reason=%s blocker=%s' % (
            status['state'], status['reason'], status['native_pull_over']['blocker']))

    def accept_and_publish_refuge_route(self, now, spacing=.5, stop_short=0., goal_shift=0., z_shift=0.,
                                        plan=None):
        """Autoware accepts the request and publishes the temporary route and plan."""
        candidate = self.node.native.policy.candidate
        self.routing['pull_over'].futures[-1].complete(True)
        temporary = copy.deepcopy(self.route); temporary.uuid.uuid[0] = 2
        for key in ('x', 'y', 'z'):
            setattr(temporary.goal_pose.position, key, candidate['goal_pose']['position'][key])
        for key in ('x', 'y', 'z', 'w'):
            setattr(temporary.goal_pose.orientation, key, candidate['goal_pose']['orientation'][key])
        temporary.goal_pose.position.x += goal_shift
        temporary.goal_pose.position.z += z_shift
        self.node.on_route(temporary)
        self.plan = plan(candidate) if plan else pull_over_plan(candidate['goal_pose']['position']['x'], spacing, stop_short)
        return self.tick(now)

    def routing_requests(self):
        return sum(len(client.requests) for client in self.routing.values())


def requesting(status):
    return status['state'] == 'REQUESTING_PULL_OVER'


def test_dry_run_binds_a_scope_but_sends_nothing(boundary, monkeypatch):
    e = Encounter(boundary, monkeypatch)
    now, status = e.run_until(requesting)
    native = status['native_pull_over']
    assert native['route_result'] == 'suppressed' and native['dry_run'] is True
    assert e.routing_requests() == 0 and not e.stop.requests
    binding = native['request_scope']['binding']
    assert binding['session'] == 1 and binding['request_key'] == '1:pull_over'
    assert binding['approach_side'] == 'behind' and binding['lanelet_id'] == 10
    # A suppressed request is not an issued request: the owned scope fails closed.
    status = e.tick(round(now+.1, 6))
    native = status['native_pull_over']
    assert status['state'] == 'ERROR' and native['request_scope_verified'] is False
    assert 'pull_over_request_suppressed' in native['request_scope']['reasons']
    assert native['execution_authorized'] is False and e.routing_requests() == 0


def test_pre_request_scope_is_verified_from_runtime_evidence_before_the_request(boundary, monkeypatch):
    e = Encounter(boundary, monkeypatch, execute=True)
    seen = []
    def record(status):
        native = status['native_pull_over']
        seen.append((status['state'], native['request_scope']['phase'], native['request_scope']['verified'],
                     tuple(native['request_scope']['reasons'])))
        return requesting(status)
    e.run_until(record)
    # Outside the radius nothing is under evaluation; scope is never verified there.
    assert seen[0][0] == 'NORMAL' and seen[0][2] is False
    assert 'no_encounter_under_evaluation' in seen[0][3]
    evaluating = [row for row in seen if row[0] == 'EVALUATING']
    assert evaluating and evaluating[-1][1:] == ('pre_request', True, ())
    assert e.routing_requests() == 1 and len(e.routing['pull_over'].requests) == 1


def test_executed_request_is_bound_to_the_encounter_and_verified_until_pulling_over(boundary, monkeypatch):
    e = Encounter(boundary, monkeypatch, execute=True)
    now, status = e.run_until(requesting)
    node, native = e.node, status['native_pull_over']
    candidate = node.native.policy.candidate
    request = e.routing['pull_over'].requests[0]
    assert request.header.frame_id == 'map' and request.option.allow_goal_modification is True
    assert request.goal.position.x == candidate['goal_pose']['position']['x'] == pytest.approx(140.43)
    assert request.goal.position.y == pytest.approx(-3.5) and not request.waypoints
    binding = native['request_scope']['binding']
    assert binding['track_generation'] == node.last_generation == node.native.policy.generation
    assert binding['mission_id'] == native['original_mission_id'] == node.native.policy.mission.identity
    assert binding['map_id'] == node.shoulder_map_id and binding['projection_id'] == node.map_id
    assert binding['approach_side'] == 'behind' and binding['request_ros_time'] == pytest.approx(now)
    assert native['route_result'] == 'pending' and not e.stop.requests
    # A service acceptance alone proves nothing: no route, path or trajectory yet.
    e.routing['pull_over'].futures[-1].complete(True)
    status = e.tick(round(now+.1, 6), send_plan=False)
    native = status['native_pull_over']
    assert status['state'] == 'REQUESTING_PULL_OVER' and native['route_result'] == 'accepted'
    assert native['request_scope'] == dict(native['request_scope'], verified=True, phase='owned', reasons=[])
    assert not native['route_verified'] and not native['path_verified']
    # The temporary route, a path and a trajectory that end in the selected refuge.
    e.routing['pull_over'].futures[-1] = Future()
    status = e.accept_and_publish_refuge_route(round(now+.2, 6))
    native = status['native_pull_over']
    assert status['state'] == 'PULLING_OVER', (status['reason'], native['blocker'])
    assert native['route_verified'] and native['path_verified'] and native['trajectory_verified']
    assert native['execution_authorized'] is True and native['request_scope_verified'] is True
    assert native['request_scope']['binding']['temporary_route_uuid']['uuid'][0] == 2
    assert native['owned_route_id'] and native['owned_route_id'] != native['original_mission_id']
    assert e.routing_requests() == 1 and not e.stop.requests
    assert status['selected_yield_behavior'] == 'native_pull_over'


@pytest.mark.parametrize('spacing,accepted', [(.5, True), (2., True), (2.4, True), (3., False)])
def test_refuge_plan_spacing_is_validated_not_ignored(boundary, monkeypatch, spacing, accepted):
    e = Encounter(boundary, monkeypatch, execute=True)
    now, _ = e.run_until(requesting)
    status = e.accept_and_publish_refuge_route(round(now+.1, 6), spacing=spacing)
    native = status['native_pull_over']
    assert (status['state'] == 'PULLING_OVER') is accepted
    assert native['path_verified'] is accepted and native['trajectory_verified'] is accepted


@pytest.mark.parametrize('fault', ['stops_short_of_goal', 'goal_outside_tolerance'])
def test_refuge_plan_must_end_at_the_intended_refuge_target(boundary, monkeypatch, fault):
    e = Encounter(boundary, monkeypatch, execute=True)
    now, _ = e.run_until(requesting)
    if fault == 'stops_short_of_goal':
        # Stopped, fully inside the refuge, but 2 m before the route goal.
        status = e.accept_and_publish_refuge_route(round(now+.1, 6), stop_short=2.)
        assert status['native_pull_over']['route_verified']
    else:
        status = e.accept_and_publish_refuge_route(round(now+.1, 6), goal_shift=.6)
        assert not status['native_pull_over']['route_verified']
    assert status['state'] != 'PULLING_OVER'
    assert not status['native_pull_over']['path_verified']
    assert e.routing_requests() == 1


def pulling_over(boundary, monkeypatch):
    e = Encounter(boundary, monkeypatch, execute=True)
    now, _ = e.run_until(requesting)
    status = e.accept_and_publish_refuge_route(round(now+.1, 6))
    assert status['state'] == 'PULLING_OVER'
    return e, round(now+.2, 6)


OWNED_FAULTS = {
    'request_scope_missing_for_session': lambda e: setattr(e.node.native, 'scope', None),
    'other_session': lambda e: e.node.native.scope.update(session=7),
    'srm_track_generation_changed': lambda e: e.node.native.scope.update(track_generation=99),
    'original_mission_changed': lambda e: e.node.native.scope.update(mission_id='other'),
    'selected_refuge_changed': lambda e: e.node.native.policy.candidate['goal_pose']['position'].update(x=150.),
    'map_projection_or_vehicle_limits_changed': lambda e: e.node.native.scope.update(map_id='other'),
    'pull_over_request_not_recorded': lambda e: e.node.native.router.ledger.clear(),
    'pull_over_request_rejected': lambda e: setattr(e.node.native.router.ledger['1:pull_over'], 'state', 'rejected'),
    'pull_over_request_unknown': lambda e: setattr(e.node.native.router.ledger['1:pull_over'], 'state', 'unknown'),
    'route_uuid_bound_to_other_request': lambda e: setattr(e.node.native, 'temporary_route_key', '9:pull_over'),
    'stop_ownership_changed': lambda e: e.node.on_stop(IsStopped(data=True, requested_sources=['other'])),
    'operation_mode_not_autonomous': lambda e: e.node.on_mode(OperationModeState(
        mode=OperationModeState.STOP, is_autoware_control_enabled=True)),
}


@pytest.mark.parametrize('fault', list(OWNED_FAULTS))
def test_owned_scope_mismatch_fails_closed_with_a_diagnostic(boundary, monkeypatch, fault):
    e, now = pulling_over(boundary, monkeypatch)
    OWNED_FAULTS[fault](e)
    status = e.tick(now)
    native = status['native_pull_over']
    expected = 'request_scope_missing_for_session' if fault == 'other_session' else fault
    assert expected in native['request_scope']['reasons']
    assert native['request_scope_verified'] is False and native['execution_authorized'] is False
    assert native['blocker'].startswith('request_scope_unverified: ')
    assert status['state'] in ('ERROR', 'FALLBACK_STOP')
    # Protective: only this package's own stop is requested, never another route.
    assert e.routing_requests() == 1
    assert status['selected_action'] == 'request_stop'


def scope_input(node, **changes):
    # Tracker generations are unique per process (emergency_tracker.py): bind to the node's.
    values = dict(fresh=True, autonomous=True, context_valid=True, planner_ready=True, reroute_ready=True,
                  route_state='SET', track_generation=node.last_generation, restoration_context_valid=True)
    values.update(changes)
    return NativeInput(**values)


PRE_FAULTS = {
    'no_encounter_under_evaluation': (dict(), lambda n: setattr(n.native.policy, 'state', 'NORMAL')),
    'srm_track_generation_changed': (dict(track_generation=5), None),
    'srm_or_localization_not_fresh': (dict(fresh=False), None),
    'operation_mode_not_autonomous': (dict(autonomous=False), None),
    'route_state_not_set': (dict(route_state='CHANGING'), None),
    'current_route_is_not_an_original_mission': (dict(restoration_context_valid=False), None),
    'stop_ownership_not_clean': (dict(other_stop=True), None),
    'stop_ownership_not_clean/own_hold': (dict(existing_hold=True), None),
    'stop_ownership_not_clean/pending': (dict(stop_pending=True), None),
    'stop_ownership_not_clean/unknown': (dict(stop_unknown=True), None),
    'routing_transaction_unsettled': (dict(routing_pending=True), None),
    'routing_transaction_unsettled/unknown': (dict(routing_unknown=True), None),
    'runtime_context_invalid': (dict(context_valid=False), None),
    'planner_or_reroute_unavailable': (dict(reroute_ready=False), None),
    'planner_or_reroute_unavailable/planner': (dict(planner_ready=False), None),
    'coordinator_not_unique': (dict(), 'publishers'),
    'map_projection_or_vehicle_limits_unknown': (dict(), lambda n: setattr(n, 'shoulder_map_id', None)),
    'request_key_already_used': (dict(), lambda n: n.native.router.ledger.update({'1:pull_over': NS(state='accepted')})),
}


def pre_scope_fixture(boundary, monkeypatch):
    e = Encounter(boundary, monkeypatch)
    e.run_until(lambda status: status['state'] == 'EVALUATING' and
                status['native_pull_over']['request_scope']['verified'])
    node = e.node
    from rosidl_runtime_py.convert import message_to_ordereddict
    data = message_to_ordereddict(node.route)
    chosen = copy.deepcopy(node.native.observation.candidate)
    return e, node, data, chosen


def test_pre_request_scope_accepts_complete_evidence(boundary, monkeypatch):
    e, node, data, chosen = pre_scope_fixture(boundary, monkeypatch)
    assert node.native._pre_request_scope(scope_input(node), data, chosen) == []
    assert approach_side(node.motion) == 'behind'


@pytest.mark.parametrize('fault', list(PRE_FAULTS))
def test_pre_request_scope_names_each_missing_or_mismatched_field(boundary, monkeypatch, fault):
    e, node, data, chosen = pre_scope_fixture(boundary, monkeypatch)
    changes, mutate = PRE_FAULTS[fault]
    if mutate == 'publishers':
        boundary.publisher_count[0] = 2
    elif mutate:
        mutate(node)
    reasons = node.native._pre_request_scope(scope_input(node, **changes), data, chosen)
    assert reasons == [fault.split('/')[0]]


@pytest.mark.parametrize('fault', ['no_candidate', 'invalid_goal', 'no_route', 'zero_uuid', 'repeated_sections'])
def test_pre_request_scope_rejects_missing_candidate_or_route_identity(boundary, monkeypatch, fault):
    e, node, data, chosen = pre_scope_fixture(boundary, monkeypatch)
    expected = 'no_preflight_ready_candidate'
    if fault == 'no_candidate':
        chosen = None
    elif fault == 'invalid_goal':
        chosen['goal_pose']['position']['x'] = math.nan
    else:
        expected = 'original_route_identity_unavailable'
        if fault == 'no_route':
            data = {}
        elif fault == 'zero_uuid':
            data['uuid']['uuid'] = [0]*16
        else:
            data['segments'] = data['segments']*2
    assert node.native._pre_request_scope(scope_input(node), data, chosen) == [expected]


def test_scope_is_never_verified_without_evaluation_and_has_no_override(boundary):
    boundary.overrides.update({'native_pull_over.enabled': True})
    node = EmergencyYieldNode()
    assert node.native.request_scope_verified() is False
    assert node.native.status()['request_scope'] == dict(
        verified=False, phase='none', reasons=['not_evaluated'], binding=None)
    assert not [key for key in node.p if 'scope' in key or 'authoriz' in key or 'validat' in key]


@pytest.mark.parametrize('side', ['behind', 'ahead'])
def test_bridge_passage_is_bound_to_the_session_and_its_approach_side(boundary, monkeypatch, side):
    e, now = pulling_over(boundary, monkeypatch)
    node = e.node
    node.native.scope['approach_side'] = side
    search = node.shoulder_search
    passed = tracked_motion(search, x=EGO_X+170. if side == 'behind' else EGO_X-170.,
                            vx=6. if side == 'behind' else -6., ego=NS(x=EGO_X, y=0.),
                            ego_velocity=0., route_ids=[1])
    def observe(motion):
        node.motion = motion
        observation = node.native._make_input(now, node.observe(now))
        return observation.passed_evidence, node.native.status()['passage']
    result, status = observe(passed)
    assert result is True and status['direction'] == ('same_direction' if side == 'behind' else 'head_on')
    # The same motion for the opposite approach side, or another session, is not a pass.
    node.native.scope['approach_side'] = 'ahead' if side == 'behind' else 'behind'
    assert observe(passed) == (False, dict(passed=False, direction=status['direction'],
                                           reason='passage_side_inconsistent_with_approach'))
    node.native.scope['approach_side'] = side
    node.native.scope['session'] = 9
    assert observe(passed)[0] is False
    node.native.scope['session'] = 1
    near = tracked_motion(search, x=EGO_X+120. if side == 'behind' else EGO_X-120.,
                          vx=6. if side == 'behind' else -6., ego=NS(x=EGO_X, y=0.),
                          ego_velocity=0., route_ids=[1])
    assert observe(near)[1]['reason'] == 'insufficient_separation'
    assert observe({})[1]['reason'] == 'relative_motion_unreliable_or_stale'
    assert e.routing_requests() == 1 and not e.stop.requests     # evidence released nothing


@pytest.mark.parametrize('passed,stop_observed,stop_accepted,scope_ok,sent', [
    (True, True, True, True, True), (False, True, True, True, False), (True, False, True, True, False),
    (True, True, False, True, False), (True, True, True, False, False)])
def test_return_request_needs_scope_passage_and_this_sessions_own_hold(
        boundary, monkeypatch, passed, stop_observed, stop_accepted, scope_ok, sent):
    e, now = pulling_over(boundary, monkeypatch)
    native = e.node.native
    def forced(ros_now, base):
        native.scope_ok = scope_ok
        native.passage = dict(passed=passed, direction='same_direction', reason='')
        return NativeInput(context_valid=True, stop_observed=stop_observed, stop_accepted=stop_accepted)
    monkeypatch.setattr(native, 'make_input', forced)
    monkeypatch.setattr(native.policy, 'step', lambda *a: Intent('return', '1:return'))
    native.tick(now, None, authorized=True)
    assert native.router.outcome.kind == 'return'
    assert (native.router.outcome.state == 'pending') is sent
    assert len(e.routing['return'].requests) == (1 if sent else 0)
    if sent:
        request = e.routing['return'].requests[0]
        assert [segment.preferred.id for segment in request.segments] == [1]
        assert request.goal.position.x == 390.
    assert not e.stop.requests       # authorising a route never releases the hold


def test_return_plan_must_rejoin_the_original_route_in_its_direction(boundary, monkeypatch):
    from rosidl_runtime_py.convert import message_to_ordereddict
    from cuip_v2x_emergency_yield.native_mission import route_id
    e, now = pulling_over(boundary, monkeypatch)
    node, f = e.node, e.node.native.policy
    f.state = 'AWAITING_RESUME_CONFIRMATION'
    returned = copy.deepcopy(e.route); returned.uuid.uuid[0] = 3
    node.on_route(returned)
    f.owned_route_id = route_id(message_to_ordereddict(returned))
    def verified(plan):
        e.plan = plan
        status = e.tick(round(now+.1*verified.calls, 6))
        verified.calls += 1
        return status['native_pull_over']['path_verified'], status['native_pull_over']['trajectory_verified']
    verified.calls = 1
    # Forward along the original lane: accepted.
    assert verified(lane_plan()) == (True, True)
    # Ends still inside the refuge: the route is never rejoined.
    f.state = 'AWAITING_RESUME_CONFIRMATION'
    in_refuge = [(x, y, yaw, 2., ids if x < 136. else [10])
                 for x, y, yaw, _, ids in pull_over_plan(150.)]
    assert verified(in_refuge) == (False, False)
    # A path that leaves the ego backwards is never matched as a forward plan.
    f.state = 'AWAITING_RESUME_CONFIRMATION'
    reverse = [(60.-i*.5, 0., math.pi, 2., [1]) for i in range(81)]
    assert verified(reverse) == (False, False)
    assert e.routing_requests() == 1


def test_status_publishes_the_stable_relative_motion_schema_in_every_mode(boundary, monkeypatch):
    e = Encounter(boundary, monkeypatch)
    _, status = e.run_until(lambda s: s['relative_motion']['reliable'])
    motion = status['relative_motion']
    assert list(motion) == list(MOTION_FIELDS)
    assert motion['converging'] and motion['approaching_from_behind'] and not motion['approaching_from_ahead']
    assert motion['heading_relation'] == 'same_direction' and motion['closing_speed_mps'] > 0
    assert status['longitudinal_m'] == motion['longitudinal_m'] < 0
    assert status['native_execution'] == dict(
        requested=False, simulation_clock=False,
        unverified_capabilities=[name for name, _ in deployment.native_execution_blockers()])


@pytest.mark.parametrize('z_shift,accepted', [(.000466, True), (-.000466, True), (.1, True), (.11, False)])
def test_autoware_recomputed_goal_height_still_pins_the_temporary_route(boundary, monkeypatch, z_shift, accepted):
    # Live 2026-11-15: Autoware republished the requested goal with z 0.47 mm higher.
    e = Encounter(boundary, monkeypatch, execute=True)
    now, _ = e.run_until(requesting)
    status = e.accept_and_publish_refuge_route(round(now+.1, 6), z_shift=z_shift)
    assert (status['state'] == 'PULLING_OVER') is accepted, (status['state'], status['reason'])
    if not accepted:
        assert status['state'] == 'ERROR'
    assert e.routing_requests() == 1


@pytest.mark.parametrize('field,delta', [('x', 1e-6), ('y', -1e-6)])
def test_any_horizontal_change_is_not_the_requested_goal(field, delta):
    from cuip_v2x_emergency_yield.native_bridge import same_requested_goal
    requested = dict(position=dict(x=-60.011112422567514, y=22.338622660802766, z=-.7763643411109087),
                     orientation=dict(x=0., y=0., z=.9694085447539363, w=.24545279252445948))
    published = copy.deepcopy(requested); published['position']['z'] = -.775898130461508
    assert same_requested_goal(published, requested, .1)
    published['position'][field] += delta
    assert not same_requested_goal(published, requested, .1)
    rotated = copy.deepcopy(requested); rotated['orientation']['w'] += 1e-9
    assert not same_requested_goal(rotated, requested, .1)
    assert not same_requested_goal({}, requested, .1)


def test_last_bit_rounding_of_the_goal_still_pins_the_temporary_route():
    # Live 2026-11-15: Autoware republished the requested orientation 1e-16 off.
    from cuip_v2x_emergency_yield.native_bridge import same_requested_goal
    requested = dict(position=dict(x=-76.33070396763534, y=29.920810524004143, z=-.9886699956544782),
                     orientation=dict(x=0., y=0., z=.9777719325986246, w=.20967128516406505))
    published = dict(position=dict(x=-76.33070396763534, y=29.920810524004143, z=-.9901763928063861),
                     orientation=dict(x=0., y=0., z=.9777719325986247, w=.20967128516406502))
    assert same_requested_goal(published, requested, .1)
    for field, value in (('x', math.nan), ('w', math.inf)):
        broken = copy.deepcopy(published)
        (broken['position'] if field == 'x' else broken['orientation'])[field] = value
        assert not same_requested_goal(broken, requested, .1)


@pytest.mark.parametrize('rounding,accepted', [(1e-16, True), (1e-13, True), (1e-11, False)])
def test_published_orientation_rounding_pins_only_at_rounding_level(boundary, monkeypatch, rounding, accepted):
    e = Encounter(boundary, monkeypatch, execute=True)
    now, _ = e.run_until(requesting)
    candidate = e.node.native.policy.candidate
    original = copy.deepcopy(e.route)
    e.routing['pull_over'].futures[-1].complete(True)
    temporary = copy.deepcopy(original); temporary.uuid.uuid[0] = 2
    for key in ('x', 'y', 'z'):
        setattr(temporary.goal_pose.position, key, candidate['goal_pose']['position'][key])
    for key in ('x', 'y', 'z', 'w'):
        setattr(temporary.goal_pose.orientation, key, candidate['goal_pose']['orientation'][key])
    temporary.goal_pose.orientation.w += rounding
    e.node.on_route(temporary)
    e.plan = pull_over_plan(candidate['goal_pose']['position']['x'])
    status = e.tick(round(now+.1, 6))
    assert (status['state'] == 'PULLING_OVER') is accepted, (status['state'], status['reason'])
    if not accepted:
        assert status['reason'] == 'published route/modified goal failed verification'


def test_every_test_file_is_registered_with_colcon():
    """colcon test runs only the files registered in CMakeLists.txt (2026-12-05: two
    files were silently missing)."""
    import pathlib
    import re
    root = pathlib.Path(__file__).resolve().parent.parent
    cmake = (root/'CMakeLists.txt').read_text()
    registered = set(re.findall(r'ament_add_pytest_test\(\s*\S+\s+(test/test_\w+\.py)', cmake))
    files = {f'test/{p.name}' for p in (root/'test').glob('test_*.py')}
    assert files <= registered, sorted(files-registered)


@pytest.mark.parametrize('drift_start_x,accepted', [(160., True), (60., False)])
def test_return_plan_is_validated_up_to_the_return_horizon(boundary, monkeypatch, drift_start_x, accepted):
    """2026-12-03: a corridor infringement 290 m ahead (lanelet kink) blocked every
    departure from the refuge; only return_check_horizon_m (100 m) is validated."""
    from rosidl_runtime_py.convert import message_to_ordereddict
    from cuip_v2x_emergency_yield.native_mission import route_id
    e, now = pulling_over(boundary, monkeypatch)
    node, f = e.node, e.node.native.policy
    assert f.c.return_check_horizon_m == 100.
    f.state = 'AWAITING_RESUME_CONFIRMATION'
    returned = copy.deepcopy(e.route); returned.uuid.uuid[0] = 3
    node.on_route(returned)
    f.owned_route_id = route_id(message_to_ordereddict(returned))
    drift = lambda x: 0. if x < drift_start_x else min(2.5, .1*(x-drift_start_x))
    plan = [(x, drift(x), math.atan(.1) if drift_start_x < x < drift_start_x+25 else 0., 2., [1])
            for x in (20.+i*.5 for i in range(361))]
    e.plan = plan
    status = e.tick(round(now+.1, 6))
    verified = status['native_pull_over']['path_verified'], status['native_pull_over']['trajectory_verified']
    assert verified == ((True, True) if accepted else (False, False))
