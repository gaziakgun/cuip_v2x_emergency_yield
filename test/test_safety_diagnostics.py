"""Independent validator evidence; mocked ROS only, no DDS, RPC or driving."""
import copy
import json
import math
import time

import pytest
from std_msgs.msg import String
from builtin_interfaces.msg import Time
from autoware_perception_msgs.msg import PredictedObjects
from autoware_internal_planning_msgs.msg import PathWithLaneId, PathPointWithLaneId
from autoware_planning_msgs.msg import Trajectory, TrajectoryPoint

from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
from cuip_v2x_emergency_yield.native_safety import safe_path, prearrival_stop_ready
from cuip_v2x_emergency_yield.safety_diagnostics import checks, candidate_key, status_fields
from cuip_v2x_emergency_yield.shoulder_search import ShoulderSearch, SearchConfig
from test_native_node import boundary as _boundary, feed
from test_shoulder_search import snapshot, limits, motion, obs, evaluate, lane, adjacent_snapshot
from test_native_pull_over import pose
from test_generic_shoulders import scenario, screen

boundary = _boundary


def runtime_node(boundary, *, native=True, plans=True):
    boundary.overrides['native_pull_over.enabled'] = native
    boundary.overrides['pull_over.enabled'] = not native
    node = EmergencyYieldNode()
    source = adjacent_snapshot()
    source['lanes']['1'] = lane(-500, 200, 0, [2], [10])
    source['lanes']['1']['adjacent'] = [3]
    source['lanes']['3'] = lane(-500, 200, 3.5)
    source['lanes']['3']['adjacent'] = [1]
    source['shoulders']['10']['center3d'] = [[100., -3.5, 2.], [190., -3.5, 3.]]
    node.on_active_map(String(data=json.dumps(source)))
    node.shoulder_limits = limits()
    for now in (1., 1.2, 1.4, 1.6):
        objects = PredictedObjects()
        objects.header.frame_id = 'map'
        objects.header.stamp = Time(sec=int(now), nanosec=int(now%1*1e9))
        node.on_objects(objects)
        feed(node, boundary, now, ego_x=0., ambulance_x=-450.+5.*(now-1.), ambulance_y=1.75)
    node.ego.twist.twist.linear.x = 3.
    if plans and native:
        path = PathWithLaneId(header=copy.deepcopy(node.ego.header))
        trajectory = Trajectory(header=copy.deepcopy(node.ego.header))
        for i in range(41):
            point = PathPointWithLaneId()
            point.point.pose.orientation.w = 1.
            point.point.pose.position.x = i*.5
            point.point.longitudinal_velocity_mps = 2.
            point.lane_ids = [1]
            path.points.append(point)
            t = TrajectoryPoint(pose=copy.deepcopy(point.point.pose), longitudinal_velocity_mps=2.)
            trajectory.points.append(t)
        node.native.on_path(path)
        node.on_trajectory(trajectory)
    node.tick()
    return node


def published(boundary):
    return json.loads(boundary.pubs['/v2x/emergency_yield/status'][-1].data)


def test_seven_scoped_diagnostics_and_real_evidence_in_dry_run(boundary):
    node = runtime_node(boundary)
    status = published(boundary)
    values = status['shoulder_safety_checks']
    assert set(values) == set(checks())
    for key in ('reachable_adjacency', 'crossing_permission', 'native_elevation',
                'full_footprint', 'obstacle_clearance', 'pre_arrival_timing'):
        assert values[key]['status'] == 'OK', values[key]
        assert values[key]['performed'] and values[key]['candidate_lanelet_id'] == 10
        assert values[key]['evaluated_at_ros_s'] == 1.6
        assert 0 <= values[key]['age_s'] <= values[key]['valid_for_s']
        assert values[key]['source'] and values[key]['evidence']
    assert values['native_elevation']['evidence']['goal_pose']['position']['z'] > 2.
    assert values['full_footprint']['evidence']['margin_m'] == .30
    assert values['full_footprint']['source'] == 'native_safety.covered'
    assert values['full_footprint']['scope'] == 'map'
    assert values['pre_arrival_timing']['evidence']['required_time_s'] < values['pre_arrival_timing']['evidence']['available_time_s']
    assert values['swept_body']['status'] == 'NOT_ASSESSED'
    assert any(v['status'] == 'OK' and v['source'] == 'native_safety.safe_path'
               for v in values['swept_body']['validations'])
    assert any(v['status'] == 'NOT_ASSESSED' and v['scope'] == 'planner'
               for v in values['crossing_permission']['validations'])
    assert status['shoulder_safety_summary']['status'] != 'OK'
    assert not status['shoulder_safety_summary']['execution_authorized']
    assert status['execute_actions'] is False and node.p['native_pull_over.dry_run'] is True
    assert 'safety_checks' not in node.native.observation.candidate
    assert not any(client.requests for client in boundary.clients.values())


@pytest.mark.parametrize('permission,state', [(True, 'OK'), (False, 'REJECT'), (None, 'WAIT')])
def test_permission_is_independent_of_geometry(permission, state):
    source = snapshot()
    source['lanes']['1']['right_shoulder_permissions']['10'] = permission
    result = evaluate(source, geometry_observation=obs(distance=125.))
    row = result['candidates'][0]
    assert row['geometry_suitable']
    assert row['safety_checks']['crossing_permission']['status'] == state
    assert row['safety_checks']['full_footprint']['status'] == 'OK'


@pytest.mark.parametrize('kind,state', [('missing', 'WAIT'), ('blocked', 'REJECT'), ('clear', 'OK')])
def test_occupancy_is_not_an_aggregate_geometry_inference(kind, state):
    obstacles = None if kind == 'missing' else [(150., -3.5, 1.)] if kind == 'blocked' else []
    row = evaluate(obstacles=obstacles)['candidates'][0]
    assert row['safety_checks']['obstacle_clearance']['status'] == state
    assert row['safety_checks']['reachable_adjacency']['status'] == 'OK'


def test_footprint_failure_and_skipped_evaluation_are_distinct():
    source = snapshot()
    source['shoulders']['10']['polygon'] = [[100,-2.9],[190,-2.9],[190,-4.1],[100,-4.1]]
    row = evaluate(source)['candidates'][0]
    assert row['safety_checks']['full_footprint']['status'] == 'REJECT'
    assert row['safety_checks']['full_footprint']['evidence']['samples_checked'] > 0
    source = snapshot()
    source['lanes']['1']['right_shoulder_permissions']['10'] = False
    row = evaluate(source)['candidates'][0]
    assert row['safety_checks']['full_footprint']['status'] == 'BLOCKED'


def test_smaller_configured_screen_margin_never_proves_the_030_requirement():
    result = ShoulderSearch(snapshot(), SearchConfig(boundary_margin_m=.1)).evaluate(
        [1,2], (0.,0.,0.,3.), (490.,0.), motion(), limits(), [])
    # Do not change the existing acceptance algorithm to change a diagnostic.
    assert result['selected'] is not None
    value = result['selected']['safety_checks']['full_footprint']
    assert value['status'] == 'BLOCKED' and value['evidence']['margin_m'] == .1


def test_actual_timing_failure_does_not_reject_other_checks():
    row = evaluate(motion=dict(motion(), conflict_time_s=1.))['candidates'][0]
    timing = row['safety_checks']['pre_arrival_timing']
    assert timing['status'] == 'OK' and timing['evidence']['ambulance_timing'] == 'insufficient'
    assert row['safety_checks']['full_footprint']['status'] == 'OK'
    assert row['safety_checks']['crossing_permission']['status'] == 'OK'
    assert row['safety_checks']['native_elevation']['status'] == 'NOT_ASSESSED'


@pytest.mark.parametrize('fault', ['missing', 'short', 'nonfinite'])
def test_native_elevation_failure_is_not_attributed_to_the_footprint(boundary, fault):
    node = runtime_node(boundary)
    shoulder = node.shoulder_search.shoulders[10]
    if fault == 'missing': shoulder.pop('center3d')
    elif fault == 'short': shoulder['center3d'] = [[100.,-3.5,2.]]
    else: shoulder['center3d'][0][2] = math.nan
    node.tick()
    values = published(boundary)['shoulder_safety_checks']
    assert values['native_elevation']['status'] == 'REJECT'
    assert values['full_footprint']['status'] == 'OK'  # preliminary validator actually ran
    assert values['full_footprint']['scope'] == 'preliminary'


@pytest.mark.parametrize('field', ['map', 'localization', 'occupancy', 'srm', 'evaluation', 'path', 'route', 'context'])
def test_stale_or_changed_context_never_reuses_success(boundary, field):
    node = runtime_node(boundary)
    if field == 'map': node.map_receipt = time.monotonic()-10.
    elif field == 'localization': node.ego_receipt = time.monotonic()-10.
    elif field == 'occupancy': node.objects_receipt = time.monotonic()-10.
    elif field == 'srm': node.srm_receipt = time.monotonic()-10.
    elif field == 'evaluation': node.shoulder_safety_context['receipt'] -= 10.
    elif field == 'path': node.native.path_receipt = time.monotonic()-10.
    elif field == 'context': node.context_changed = True
    else: node.route_id = 'changed-route'
    result = status_fields(node, 1.6)
    values = result['shoulder_safety_checks']
    key = {'occupancy':'obstacle_clearance', 'srm':'pre_arrival_timing', 'path':'swept_body'}.get(field)
    if key:
        assert values[key]['status'] != 'OK'
        assert all(v['status'] != 'OK' for v in values[key].get('validations', []))
    else:
        assert all(v['status'] != 'OK' for v in values.values())


def test_changed_candidate_target_cannot_inherit_a_previous_check(boundary):
    node = runtime_node(boundary)
    node.shoulder_result['selected']['target']['x'] += 1.
    result = status_fields(node, 1.6)
    assert all(v['status'] != 'OK' for v in result['shoulder_safety_checks'].values())


def test_multiple_unselected_candidates_never_mix_their_successes(boundary):
    node = runtime_node(boundary, native=False)
    source, route = scenario()
    node.shoulder_result = screen(source, route)
    node.shoulder_result['selected'] = None
    context = node.shoulder_safety_context
    context.update(result=node.shoulder_result,
                   candidate_keys=[candidate_key(r) for r in node.shoulder_result['candidates']])
    result = status_fields(node, 1.6)
    assert len(result['shoulder_safety_candidates']) == 2
    assert result['shoulder_safety_summary']['candidate_lanelet_id'] is None
    assert all(v['status'] == 'BLOCKED' for v in result['shoulder_safety_checks'].values())
    assert {r['candidate_lanelet_id'] for r in result['shoulder_safety_candidates']} == {821,10821}


def test_selected_candidate_aggregate_uses_only_that_candidates_checks(boundary):
    node = runtime_node(boundary, native=False)
    source, route = scenario()
    source['lanes']['73']['right_shoulder_permissions']['821'] = False
    node.shoulder_result = screen(source, route)
    node.shoulder_safety_context.update(result=node.shoulder_result,
        candidate_keys=[candidate_key(r) for r in node.shoulder_result['candidates']])
    result = status_fields(node, 1.6)
    assert result['shoulder_safety_summary']['candidate_lanelet_id'] == 10821
    assert result['shoulder_safety_checks']['crossing_permission']['status'] == 'OK'
    assert result['shoulder_safety_candidates'][0]['checks']['crossing_permission']['status'] == 'REJECT'


def test_no_available_shoulder_is_a_real_adjacency_rejection(boundary):
    node = runtime_node(boundary, native=False)
    for road in node.shoulder_search.geometry.lanes.values(): road['right_shoulders'] = []
    node.tick()
    status = published(boundary)
    assert not status['shoulder_safety_candidates']
    assert status['shoulder_safety_checks']['reachable_adjacency']['status'] == 'REJECT'
    assert status['shoulder_safety_checks']['full_footprint']['status'] == 'BLOCKED'


def test_missing_map_and_missing_native_plan_are_pending_not_success(boundary):
    node = runtime_node(boundary, plans=False)
    values = published(boundary)['shoulder_safety_checks']
    assert values['swept_body']['status'] == 'WAIT'
    assert values['native_elevation']['status'] == 'OK'
    node.shoulder_search = None
    node.tick()
    assert all(v['status'] != 'OK' for v in published(boundary)['shoulder_safety_checks'].values())


def test_invalid_occupancy_data_is_a_real_input_rejection(boundary):
    from autoware_perception_msgs.msg import PredictedObject
    node = runtime_node(boundary)
    node.objects.objects.append(PredictedObject())  # zero dimensions: existing validator rejects
    node.tick()
    value = published(boundary)['shoulder_safety_checks']['obstacle_clearance']
    assert value['status'] == 'REJECT'
    assert value['source'].endswith('obstacle_regions')


def test_current_route_sweep_cannot_bypass_request_scoped_authorization(boundary):
    node = runtime_node(boundary)
    node.native.policy.route_attempted = True
    node.native.policy.candidate = copy.deepcopy(node.native.observation.candidate)
    result = status_fields(node, 1.6)
    assert result['shoulder_safety_checks']['swept_body']['status'] == 'BLOCKED'
    assert not node.native.request_scope_verified()
    assert not result['shoulder_safety_summary']['execution_authorized']
    assert not any(client.requests for client in boundary.clients.values())


def test_one_failed_path_is_not_hidden_by_a_passing_trajectory(boundary):
    node = runtime_node(boundary)
    polygon = [[-10,-2],[100,-2],[100,2],[-10,2]]
    good = [dict(pose=pose(i*.5),longitudinal_velocity_mps=2.) for i in range(20)]
    bad = copy.deepcopy(good)
    bad[5]['pose']['position']['y'] = 3.
    values = checks(10)
    assert not node.native._checked_path(bad,[polygon],limits(),.3,[],1.,values,'path')
    assert node.native._checked_path(good,[polygon],limits(),.3,[],1.,values,'trajectory')
    assert values['swept_body']['status'] == 'REJECT'
    assert values['swept_body']['evidence']['native_input'] == 'path'
    assert any(v['status'] == 'OK' for v in values['swept_body']['validations'])


@pytest.mark.parametrize('fault', ['goal_footprint', 'goal_height'])
def test_observed_native_goal_failures_are_separate_from_current_ego_containment(boundary, fault):
    from test_native_node import prepare_route_observer
    boundary.overrides['native_pull_over.enabled'] = True
    node = EmergencyYieldNode()
    original, base = prepare_route_observer(node, boundary)
    temporary = copy.deepcopy(original)
    temporary.uuid.uuid[0] = 2
    temporary.goal_pose.position.x = 110.
    temporary.goal_pose.position.y = 0. if fault == 'goal_footprint' else -3.5
    temporary.goal_pose.position.z = .2 if fault == 'goal_height' else 0.
    node.on_route(temporary)
    observed = node.native.make_input(1., base)
    assert not observed.route_verified
    values = node.native.runtime_safety['safety_checks']
    key = 'full_footprint' if fault == 'goal_footprint' else 'native_elevation'
    assert values[key]['status'] == 'REJECT'
    if fault == 'goal_height':
        assert values[key]['evidence']['vertical_error_m'] == .2
        assert values[key]['evidence']['vertical_tolerance_m'] == .1


@pytest.mark.parametrize('kind', ['clear', 'occupied', 'outside', 'sparse', 'missing'])
def test_sweep_and_occupancy_validator_results_are_independent(kind):
    points = [dict(pose=pose(float(i)),longitudinal_velocity_mps=2.) for i in range(20)]
    polygon = [[-10,-2],[100,-2],[100,2],[-10,2]]
    obstacles = None if kind == 'missing' else [(15.,0.,1.)] if kind == 'occupied' else []
    if kind == 'outside': points[5]['pose']['position']['y'] = 3.
    if kind == 'sparse': points = points[::2]
    values = checks(10)
    passed = safe_path(points, [polygon], limits(), .3, obstacles, diagnostics=values)
    assert passed is (kind == 'clear')
    expected = {'clear':'OK', 'occupied':'BLOCKED', 'outside':'REJECT', 'sparse':'REJECT', 'missing':'BLOCKED'}
    assert values['swept_body']['status'] == expected[kind]
    assert values['obstacle_clearance']['status'] == {
        'clear':'OK','occupied':'REJECT','outside':'BLOCKED','sparse':'BLOCKED','missing':'WAIT'}[kind]


@pytest.mark.parametrize('gap,passed', [(10.,True),(6.9,False)])
def test_native_prearrival_stop_evidence_reports_actual_bounds(gap, passed):
    values = checks(10)
    points = [dict(pose=pose(i*.5),longitudinal_velocity_mps=2.) for i in range(30)]
    shoulder = [[-10,-2],[100,-2],[100,2],[-10,2]]
    assert prearrival_stop_ready(points, pose(), pose(gap), shoulder, limits(), .3,
        [], 2., 1., 1., 3., diagnostics=values) is passed
    item = values['pre_arrival_timing']
    assert item['status'] == ('OK' if passed else 'REJECT')
    assert item['evidence']['stopping_distance_m'] == 4.
    assert item['evidence']['required_gap_m'] == 7.


def test_existing_status_fields_and_not_assessed_native_scope_remain_compatible(boundary):
    node = runtime_node(boundary)
    status = published(boundary)
    for key in ('state','shoulder_search','selected_shoulder_candidate','relative_motion','native_pull_over',
                'planning_available','execute_actions','resume_confirmation_required'):
        assert key in status
    assert status['native_pull_over']['request_scope_verified'] is False
    assert status['native_pull_over']['execution_authorized'] is False
    assert status['resume_confirmation_required'] is True
    assert 'safety_checks' not in status['shoulder_search']['candidates'][0]
    assert 'safety_checks' in node.shoulder_result['candidates'][0]
    json.dumps(status, allow_nan=False)


def test_diagnostic_failure_does_not_prevent_legacy_status_or_authorize_actions(boundary, monkeypatch):
    from cuip_v2x_emergency_yield import emergency_yield_node
    node = runtime_node(boundary)
    def fail(*args):
        raise ValueError('offline injected diagnostic failure')
    monkeypatch.setattr(emergency_yield_node, 'safety_status_fields', fail)
    node.tick()
    status = published(boundary)
    assert status['shoulder_safety_schema_version'] == 1
    assert all(v['status'] == 'NOT_ASSESSED' for v in status['shoulder_safety_checks'].values())
    assert status['state'] and status['execute_actions'] is False
    assert not any(client.requests for client in boundary.clients.values())


def test_diagnostics_do_not_change_path_returns_or_input_data():
    for obstacle in ([],None,[(4.,0.,1.)]):
        for gap in (.5,2.):
            points = [dict(pose=pose(i*gap),longitudinal_velocity_mps=2.) for i in range(10)]
            args = (points,[[[-10,-2],[100,-2],[100,2],[-10,2]]],limits(),.3,obstacle)
            before = copy.deepcopy(args)
            assert safe_path(*args) == safe_path(*args,diagnostics=checks(10))
            assert args == before


def test_nonfinite_rejection_evidence_is_json_safe():
    values = checks(10)
    points = [dict(pose=pose(),longitudinal_velocity_mps=2.),
              dict(pose=pose(math.nan),longitudinal_velocity_mps=2.)]
    assert not safe_path(points, [[[-10,-2],[100,-2],[100,2],[-10,2]]], limits(), .3, [], diagnostics=values)
    assert values['swept_body']['status'] == 'REJECT'
    json.dumps(values, allow_nan=False)


# ---- shoulder containment: smaller margin only on the side facing the road ----

def _pose(x, y, yaw=0.):
    return dict(position=dict(x=x, y=y, z=0.),
                orientation=dict(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2)))


# A 3.5 m shoulder right of a road heading +x: the road side is y = -1.5.
SHOULDER_35 = [[0., -1.5], [80., -1.5], [80., -5.], [0., -5.]]


@pytest.mark.parametrize('offset,road_margin,inside', [
    (0., None, True),          # centered: 0.44 m each side
    (.495, None, False),       # live 2026-11-16: Goal Planner grid, 0.245 m to the road side
    (.495, .2, True),          # accepted with the road-side margin
    (.56, .2, False),          # 0.18 m to the road side is still rejected
    (-.495, .2, False),        # the outer side keeps 0.30 m
])
def test_road_side_margin_relaxes_only_the_side_facing_the_road(offset, road_margin, inside):
    from cuip_v2x_emergency_yield.native_safety import covered
    lim = dict(limits(), parking_policy='right_side')
    assert covered(_pose(40., -3.25+offset), SHOULDER_35, lim, .3, road_margin) is inside


def test_road_side_is_mirrored_for_left_side_parking_and_capped_at_the_margin():
    from cuip_v2x_emergency_yield.native_safety import covered
    left_shoulder = [[0., 1.5], [80., 1.5], [80., 5.], [0., 5.]]  # road side is y = 1.5
    lim = dict(limits(), parking_policy='left_side')
    assert covered(_pose(40., 3.25-.495), left_shoulder, lim, .3, .2)
    assert not covered(_pose(40., 3.25+.495), left_shoulder, lim, .3, .2)
    # A road-side value above the margin never enlarges the envelope.
    from cuip_v2x_emergency_yield.shoulder_search import envelope
    assert envelope(0., 0., 0., limits(), .3, .5) == envelope(0., 0., 0., limits(), .3)


def test_screening_target_uses_the_road_side_margin_and_reports_it():
    s = snapshot()
    # Narrow shoulder 10 to 2.5 m; a centerline 0.165 m off center toward the road
    # leaves 0.30 m outside and 0.155 m to the road side.
    s['shoulders']['10']['polygon'] = [[100,-1.5],[190,-1.5],[190,-4.],[100,-4.]]
    s['shoulders']['10']['center'] = [[100,-2.675],[190,-2.675]]
    strict = ShoulderSearch(s, SearchConfig(road_side_margin_m=.3)).evaluate(
        [1,2], (0.,0.,0.,3.), (490.,0.), motion(), limits(), [])
    assert strict['selected'] is None
    relaxed = ShoulderSearch(s, SearchConfig(road_side_margin_m=.15)).evaluate(
        [1,2], (0.,0.,0.,3.), (490.,0.), motion(), limits(), [])
    assert relaxed['selected'] is not None
    evidence = relaxed['selected']['safety_checks']['full_footprint']['evidence']
    assert evidence['road_side_margin_m'] == .15 and evidence['margin_m'] == .3


def test_occupancy_rejection_names_the_intersecting_region():
    points=[dict(pose=_pose(float(x),0.),longitudinal_velocity_mps=2.) for x in range(0,20)]
    corridor=[[[-10.,-5.],[40.,-5.],[40.,5.],[-10.,5.]]]
    diagnostics=checks(10)
    assert not safe_path(points,corridor,limits(),.3,[(100.,0.,1.),(10.,0.,1.)],1.,diagnostics=diagnostics)
    evidence=diagnostics['obstacle_clearance']['evidence']
    assert [r['index'] for r in evidence['intersecting_regions']]==[1]
    assert evidence['intersecting_regions'][0]['x']==10.


def test_a_sweep_exactly_at_the_margin_is_not_rejected_by_floating_point_noise():
    # 2026-11-17: the return path's corner sat exactly at the 0.2 m margin and the
    # corridor coverage failed by 1.2e-14 m. A real protrusion still fails.
    from cuip_v2x_emergency_yield.native_safety import COVERAGE_TOLERANCE_M
    half=limits()['width']/2+.2
    points=[dict(pose=_pose(float(x),0.),longitudinal_velocity_mps=2.) for x in range(0,10)]
    def corridor(edge):
        return [[[-10.,-edge],[30.,-edge],[30.,edge],[-10.,edge]]]
    assert safe_path(points,corridor(half-1e-12),limits(),.2,[],1.)
    assert not safe_path(points,corridor(half-1e-3),limits(),.2,[],1.)
    assert COVERAGE_TOLERANCE_M<=1e-6
