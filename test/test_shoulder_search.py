"""Decision/geometry fixtures, not evidence of CARLA vehicle maneuvers."""
import math
from types import SimpleNamespace as NS

import pytest

from cuip_v2x_emergency_yield.shoulder_search import (
    ShoulderSearch, SearchConfig, PLANNING_BLOCKER, relative_motion, load_limits)
from cuip_v2x_emergency_yield.shoulder_policy import ShoulderYieldDecision
from cuip_v2x_emergency_yield.yield_decision import Config, Observation


def lane(a, b, y, following=(), shoulders=()):
    return dict(center=[[a,y],[b,y]], polygon=[[a,y-1.5],[b,y-1.5],[b,y+1.5],[a,y+1.5]],
                following=list(following), adjacent=[], right_shoulders=list(shoulders),
                right_shoulder_permissions={str(i):True for i in shoulders})


def snapshot():
    return dict(valid=True, frame_id='map', shoulder_count=1, crosswalks=[], lanes={
        '1':lane(0,200,0,[2],[10]), '2':lane(200,500,0)}, shoulders={'10': dict(
            center=[[100,-3.5],[190,-3.5]],
            polygon=[[100,-1.5],[190,-1.5],[190,-5.5],[100,-5.5]],
            left=[[100,-1.5],[190,-1.5]], right=[[100,-5.5],[190,-5.5]])})


def limits():
    return dict(width=2.02,length=5.179,front=4.049,rear=1.13,
                velocity=3.,deceleration=1.,prepare_length=100.,maneuver_length=20.,
                parking_policy='right_side')


def motion():
    return dict(reliable=True, approaching_from_behind=True, approaching_from_ahead=False,
                converging=True, conflict_time_s=100.,distance_m=450.)


def evaluate(s=None, **kw):
    args=dict(route_ids=[1,2],ego=(0.,0.,0.,3.),goal=(490.,0.),motion=motion(),
              limits=limits(),obstacles=[])
    args.update(kw)
    return ShoulderSearch(s or snapshot()).evaluate(**args)


def test_nearest_native_right_candidate_is_only_a_screened_target():
    result=ShoulderSearch(snapshot(),SearchConfig(target_position_fraction=0.)).evaluate(
        route_ids=[1,2],ego=(0.,0.,0.,3.),goal=(490.,0.),motion=motion(),limits=limits(),obstacles=[])
    assert result['selected']['lanelet_id']==10
    assert 100 < result['route_distance_m'] < 110
    assert result['estimated_feasible']
    assert not result['planning_available'] and result['planning_reason']==PLANNING_BLOCKER
    assert result['selected_yield_behavior']=='in_lane_stop'


@pytest.mark.parametrize('fraction', [0., .25, .5, .75, 1.])
def test_target_position_fraction_selects_along_the_admissible_shoulder(fraction):
    # Shoulder 10 spans road stations 100..190; with a 100 m prepare length every
    # fitting pose from ~101 m up to the shoulder end minus the vehicle front is admissible.
    result=ShoulderSearch(snapshot(),SearchConfig(target_position_fraction=fraction)).evaluate(
        route_ids=[1,2],ego=(0.,0.,0.,3.),goal=(490.,0.),motion=motion(),limits=limits(),obstacles=[])
    timing=result['selected']['safety_checks']['pre_arrival_timing']['evidence']
    count=timing['admissible_target_count']
    assert count > 10 and timing['selected_target_index']==round(fraction*(count-1))
    first=100.+1.13+.3+1.
    assert result['route_distance_m']==pytest.approx(first+2.*timing['selected_target_index'],abs=1e-6)
    footprint=result['selected']['safety_checks']['full_footprint']
    assert footprint['status']=='OK' and footprint['evidence']['target']==result['selected']['target']


@pytest.mark.parametrize('fraction', [-.1, 1.01, math.nan])
def test_target_position_fraction_outside_unit_interval_fails_closed(fraction):
    with pytest.raises(ValueError):SearchConfig(target_position_fraction=fraction)


def test_simulation_parking_refuge_is_explicit_in_selected_candidate():
    s=snapshot()
    s['shoulders']['10'].update(native_lane_type='parking',simulation_refuge=True)
    result=evaluate(s)
    assert result['selected']['native_lane_type']=='parking'
    assert result['selected']['simulation_refuge'] is True
    assert not result['planning_available']


def admitted_on_distance(motion_result, s=None):
    """Admission is distance-only: motion and catch-up timing never reject."""
    screened = evaluate(s, motion=motion_result)
    row = screened['candidates'][0]
    d = motion_result.get('distance_m')
    if d is None:
        assert screened['selected'] is None and 'ambulance_distance_invalid' in row['rejection_reasons']
    elif d <= SearchConfig().minimum_ambulance_distance_m:
        assert screened['selected'] is None and 'ambulance_within_minimum_distance' in row['rejection_reasons']
    else:
        assert screened['selected']['lanelet_id'] == 10 and row['rejection_reasons'] == []
    return screened


@pytest.mark.parametrize('change', [{'conflict_time_s':2.}, {'conflict_time_s':None},
    {'reliable':False}, {'converging':False}, {'approaching_from_behind':False,'converging':False}])
def test_motion_and_catch_up_timing_are_diagnostic_only(change):
    m=motion();m.update(change)
    r=admitted_on_distance(m)
    timing=r['candidates'][0]['safety_checks']['pre_arrival_timing']
    assert timing['status']=='OK' and timing['evidence']['ambulance_timing'] in (
        'sufficient','insufficient','not_evaluable')


@pytest.mark.parametrize('distance', [50., None, float('nan'), -1.])
def test_ambulance_distance_is_still_required(distance):
    m=motion();m['distance_m']=distance
    r=evaluate(motion=m)
    assert r['selected'] is None
    assert r['candidates'][0]['rejection_reasons'] == [
        'ambulance_within_minimum_distance' if distance == 50. else 'ambulance_distance_invalid']


@pytest.mark.parametrize('obstacles,reason', [
    (None,'obstacle_predictions_unavailable'),
    ([(150.,-3.5,1.)],'shoulder_occupied_or_predicted_occupied'),
    ([(150.,0.,4.)],'shoulder_occupied_or_predicted_occupied')])
def test_missing_or_blocked_obstacles_reject(obstacles,reason):
    r=evaluate(obstacles=obstacles,geometry_observation=obs(distance=125.))
    assert reason in r['candidates'][0]['rejection_reasons'] and r['selected'] is None
    assert r['geometry_evaluated'] and not r['geometry_suitable']
    assert reason in r['geometry_rejection_reasons'] and r['geometry_target'] is None


def test_no_fabricated_adjacency_or_disconnected_route():
    s=snapshot();s['lanes']['1']['right_shoulders']=[]
    assert evaluate(s)['candidates']==[]
    s=snapshot();s['lanes']['1']['following']=[]
    s['lanes']['1']['right_shoulders']=[];s['lanes']['2']['right_shoulders']=[10]
    r=evaluate(s)
    assert r['reason']=='preferred_route_not_forward_connected' and not r['candidates']


def test_horizon_uses_route_length_not_radius_and_stops_at_mission_goal():
    s=snapshot();s['lanes']['1']['center']=[[0,0],[0,2200],[200,2200],[200,0]]
    s['lanes']['1']['right_shoulders']=[];s['lanes']['2']['right_shoulders']=[10]
    # Supply an unambiguous route match, so the winding centerline has 4600 m
    # remaining despite the next section being nearby in Euclidean space.
    search=ShoulderSearch(s)
    search.geometry.match=lambda *args: dict(id=1,station=0.,length=4600.)
    r=search.evaluate([1,2],(0,0,0,3),(490,0),motion(),limits(),[])
    assert not r['candidates']
    assert evaluate(route_ids=[1],goal=(50.,0.))['selected'] is None


@pytest.mark.parametrize('kind', ['narrow','opposing','intersection','crosswalk','concave'])
def test_geometric_exclusions(kind):
    s=snapshot(); shoulder=s['shoulders']['10']
    if kind=='narrow':
        shoulder['polygon']=[[100,-2.9],[190,-2.9],[190,-4.1],[100,-4.1]]
    elif kind=='opposing':
        shoulder['center'].reverse()
    elif kind=='intersection':
        s['lanes']['1']['intersection']=True
    elif kind=='crosswalk':
        s['crosswalks']=[[[120,-8],[125,-8],[125,3],[120,3]]]
    else:
        # A slit intersects the interior of a full-width vehicle rectangle.
        shoulder['polygon']=[[100,-1.5],[190,-1.5],[190,-3.4],[101,-3.4],
                             [101,-3.6],[190,-3.6],[190,-5.5],[100,-5.5]]
    result=evaluate(s,geometry_observation=obs(distance=125.))
    assert result['selected'] is None
    assert result['geometry_evaluated'] and not result['geometry_suitable']
    assert result['geometry_target'] is None and result['geometry_rejection_reasons']


def test_shoulder_behind_ego_repeated_route_and_missing_dimensions():
    assert evaluate(ego=(195,0,0,3))['selected'] is None
    assert evaluate(route_ids=[1,2,1])['reason']=='repeated_route_lanelets_ambiguous'
    assert evaluate(limits=None)['reason']=='vehicle_or_planner_limits_unavailable'


def test_ego_road_corridor_and_regressed_motion_are_required():
    search=ShoulderSearch(snapshot())
    t=NS(x=20,y=0,vx=5.,vy=0.,speed=5.,reliable=True)
    m=relative_motion(search,t,NS(x=150,y=0),0,3,130.)
    assert m['approaching_from_behind'] and m['conflict_time_s']==pytest.approx(26.)
    t.y=50
    assert not relative_motion(search,t,NS(x=150,y=0),0,3,140.)['reliable']


def adjacent_snapshot():
    s = snapshot()
    s['lanes']['1']['adjacent'] = [3]
    s['lanes']['3'] = lane(0, 200, 3.5)
    s['lanes']['3']['adjacent'] = [1]
    return s


def tracked_motion(search=None, *, x=20., y=0., vx=5., vy=0., ego=None,
                   ego_yaw=0., ego_velocity=3., distance=None, route_ids=None, **track_values):
    ego = ego or NS(x=150., y=0.)
    track = NS(x=x, y=y, vx=vx, vy=vy, speed=math.hypot(vx, vy), reliable=True)
    track.__dict__.update(track_values)
    return relative_motion(search or ShoulderSearch(snapshot()), track, ego, ego_yaw,
                           ego_velocity, math.hypot(x-ego.x, y-ego.y)
                           if distance is None else distance,
                           route_ids=[1, 2] if route_ids is None else route_ids)


@pytest.mark.parametrize('y', [0., 1.75, 3.5])
def test_behind_adjacent_and_unmatched_srm_need_only_an_ego_match(monkeypatch, y):
    search = ShoulderSearch(adjacent_snapshot())
    if y == 1.75:
        # The gap between native adjacent polygons has no Lanelet2 match.
        assert search.geometry.match(20., y, 0.) is None
    original = search.geometry.match
    calls = []
    def ego_only(x, y, yaw, allowed=None):
        calls.append((x, y))
        assert (x, y) == (150., 0.), 'ambulance must never be lane-matched'
        return original(x, y, yaw, allowed)
    monkeypatch.setattr(search.geometry, 'match', ego_only)
    result = tracked_motion(search, y=y)
    assert calls == [(150., 0.)]
    assert result['reliable'] and result['approaching_from_behind']
    assert result['longitudinal_m'] == pytest.approx(-130.)
    assert result['closing_speed_mps'] == pytest.approx(2.)
    assert result['conflict_time_s'] == pytest.approx(26.)
    assert result['reason'] == ''


@pytest.mark.parametrize('values,reason,reliable', [
    ({'x': 180.}, 'ambulance_not_behind', True),
    ({'x': 150.}, 'ambulance_not_behind', True),
    ({'vx': -5.}, 'ambulance_heading_incompatible', True),
    ({'vx': 0., 'vy': 5.}, 'ambulance_heading_incompatible', True),
    ({'vx': 2.}, 'ambulance_not_closing', True),
    ({'vx': 3.}, 'ambulance_not_closing', True),
    ({'vx': 0.}, 'relative_motion_speed_below_minimum', False),
    ({'vx': .099}, 'relative_motion_speed_below_minimum', False),
    ({'reliable': False}, 'relative_motion_tracking_unavailable', False),
    ({'y': 8.}, 'ambulance_outside_ego_road_corridor', False),
    ({'y': 50.}, 'ambulance_outside_ego_road_corridor', False)])
def test_motion_rejections_distinguish_direction_speed_and_spatial_relevance(values, reason, reliable):
    result = tracked_motion(**values)
    assert result['reliable'] is reliable and result['reason'] == reason
    assert not result['approaching_from_behind'] and result['conflict_time_s'] is None
    admitted_on_distance(result)


@pytest.mark.parametrize('field', ['x', 'y', 'vx', 'vy', 'speed', 'ego_yaw',
                                  'ego_velocity', 'distance'])
@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf])
def test_nonfinite_motion_inputs_fail_closed_and_remain_json_safe(field, value):
    import json
    result = tracked_motion(**{field: value})
    assert not result['reliable'] and result['reason'] == 'relative_motion_invalid_data'
    assert result['conflict_time_s'] is None
    json.dumps(result, allow_nan=False)
    admitted_on_distance(result)


@pytest.mark.parametrize('values', [dict(ego=NS(x=math.nan, y=0.)),
    dict(ego=NS(x=150., y=math.inf)), dict(distance=-1.), dict(ego_velocity=-1.),
    dict(speed=0.), dict(speed=50.)])
def test_invalid_ego_distance_and_inconsistent_velocity_fail_closed(values):
    result = tracked_motion(**values)
    assert not result['reliable'] and result['reason'] == 'relative_motion_invalid_data'


def test_tracker_freshness_and_minimum_tracking_speed_are_preserved():
    from cuip_v2x_emergency_yield.emergency_tracker import EmergencyTracker
    tracker = EmergencyTracker()
    search = ShoulderSearch(snapshot())
    ego = NS(x=150., y=0.)
    assert not relative_motion(search, tracker.estimate(1.), ego, 0., 3., 130.)['reliable']
    for i in range(7):
        tracker.update(1.+i*.1, 20.+i*.5, 0.)
    assert relative_motion(search, tracker.estimate(1.6), ego, 0., 3., 127.)['approaching_from_behind']
    expired = relative_motion(search, tracker.estimate(2.61), ego, 0., 3., 127.)
    assert not expired['reliable'] and expired['reason'] == 'relative_motion_tracking_unavailable'
    threshold = tracked_motion(vx=.1, ego_velocity=0.)
    assert threshold['reliable'] and threshold['approaching_from_behind']


@pytest.mark.parametrize('opposing', [False, True])
def test_nearby_disconnected_parallel_road_does_not_inherit_ego_motion(opposing):
    s = snapshot()
    s['lanes']['3'] = lane(0, 200, 3.5)
    if opposing:
        s['lanes']['3']['center'].reverse()
    result = tracked_motion(ShoulderSearch(s), y=3.5, vx=-5. if opposing else 5.)
    assert not result['reliable'] and not result['approaching_from_behind']
    # Lateral membership is no longer required, but a mapped road that is not
    # the ego road and matches the SRM better still makes the reference ambiguous.
    assert result['reason'] == 'relative_motion_geometry_ambiguous'
    assert not result['converging'] and result['conflict_time_s'] is None


def test_overlapping_unrelated_road_geometry_fails_closed_even_with_preferred_ego_route():
    s = snapshot()
    s['lanes']['3'] = lane(0, 200, .1)
    result = tracked_motion(ShoulderSearch(s), y=.05)
    assert not result['reliable'] and result['reason'] == 'relative_motion_geometry_ambiguous'


def test_curve_uses_local_route_tangents_and_arc_distance_without_ambulance_matching():
    s = snapshot()
    s['lanes']['1'].update(center=[[0, 0], [100, 0], [100, 100]],
        polygon=[[0, -1.5], [101.5, -1.5], [101.5, 100], [98.5, 100],
                 [98.5, 1.5], [0, 1.5]], following=[])
    del s['lanes']['2']
    result = tracked_motion(ShoulderSearch(s), ego=NS(x=100., y=80.),
                            ego_yaw=math.pi/2, route_ids=[1])
    assert result['reliable'] and result['approaching_from_behind']
    assert result['longitudinal_m'] == pytest.approx(-160.)
    assert result['heading_error_rad'] == pytest.approx(0.)
    assert result['closing_speed_mps'] == pytest.approx(2.)
    assert result['conflict_time_s'] == pytest.approx(math.hypot(80., 80.)/5.)


def test_folded_curve_with_multiple_plausible_stations_fails_closed():
    s = snapshot()
    s['lanes']['1'].update(center=[[0, 0], [200, 0], [200, 4], [0, 4]],
        polygon=[[0, -2], [202, -2], [202, 6], [0, 6]], following=[])
    result = tracked_motion(ShoulderSearch(s), y=2., route_ids=[1])
    assert not result['reliable'] and result['reason'] == 'relative_motion_geometry_ambiguous'


def test_parallel_road_connected_by_a_remote_junction_is_not_preferred_route_evidence():
    s = snapshot()
    s['lanes']['3'] = lane(0, 200, 3.5, [4])
    s['lanes']['4'] = lane(-200, 0, 20., [1])
    result = tracked_motion(ShoulderSearch(s), y=3.5)
    assert not result['reliable'] and result['reason'] == 'relative_motion_geometry_ambiguous'
    assert not result['converging'] and result['conflict_time_s'] is None


def test_preferred_upstream_section_supplies_signed_arc_distance():
    s = snapshot()
    result = tracked_motion(ShoulderSearch(s), x=20., ego=NS(x=300., y=0.))
    assert result['approaching_from_behind'] and result['longitudinal_m'] == pytest.approx(-280.)
    assert result['conflict_time_s'] == pytest.approx(56.)
    # A missing route cannot justify extending the local lane's tangent upstream.
    track = NS(x=20., y=0., vx=5., vy=0., speed=5., reliable=True)
    local = relative_motion(ShoulderSearch(s), track, NS(x=300., y=0.), 0., 3., 280.)
    assert not local['reliable']


@pytest.mark.parametrize('route_ids', [[1, 2, 1], [1, 99], [2, 1]])
def test_unknown_or_ambiguous_preferred_sequence_rejects_motion(route_ids):
    result = tracked_motion(route_ids=route_ids)
    assert not result['reliable'] and result['reason'] == 'relative_motion_route_geometry_unknown'


def test_opposing_adjacent_geometry_cannot_be_ignored_when_it_is_equally_plausible():
    s = adjacent_snapshot()
    s['lanes']['3'] = lane(0, 200, .1)
    s['lanes']['3']['center'].reverse()
    result = tracked_motion(ShoulderSearch(s), y=.05)
    assert not result['reliable'] and result['reason'] == 'relative_motion_geometry_ambiguous'


@pytest.mark.parametrize('fault', ['unmatched_ego', 'intersection', 'missing_adjacency', 'outside_map'])
def test_unknown_ego_or_road_geometry_does_not_guess_a_relative_motion(fault):
    s = adjacent_snapshot()
    values = dict(y=1.75)
    if fault == 'unmatched_ego':
        values['ego'] = NS(x=150., y=50.)
    elif fault == 'intersection':
        s['lanes']['1']['intersection'] = True
    elif fault == 'missing_adjacency':
        del s['lanes']['3']
    else:
        values['x'] = -20.
    result = tracked_motion(ShoulderSearch(s), **values)
    assert not result['reliable'] and result['conflict_time_s'] is None


def test_unmatched_ambulance_can_screen_a_shoulder_without_bypassing_safety_checks():
    s = adjacent_snapshot()
    s['lanes']['1'] = lane(-500, 200, 0, [2], [10])
    s['lanes']['1']['adjacent'] = [3]
    s['lanes']['3'] = lane(-500, 200, 3.5)
    s['lanes']['3']['adjacent'] = [1]
    search = ShoulderSearch(s)
    assert search.geometry.match(-450., 1.75, 0.) is None
    result = tracked_motion(search, x=-450., y=1.75, ego=NS(x=0., y=0.))
    screened = evaluate(s, motion=result)
    assert screened['selected']['lanelet_id'] == 10 and not screened['planning_available']
    for obstacles in (None, [(150., -3.5, 1.)]):
        assert evaluate(s, motion=result, obstacles=obstacles)['selected'] is None
    s['lanes']['1']['right_shoulder_permissions']['10'] = False
    blocked = evaluate(s, motion=result)
    assert blocked['selected'] is None
    assert 'shoulder_crossing_prohibited' in blocked['candidates'][0]['rejection_reasons']


def obs(**kwargs):
    values=dict(valid=True,distance=140.,route_ready=True,autonomous=True,sample_time=0.)
    values.update(kwargs)
    return Observation(**values)


def test_stationary_srm_is_admitted_on_distance_alone():
    search=ShoulderSearch(snapshot())
    track=NS(x=-125.,y=0.,vx=0.,vy=0.,speed=0.,reliable=True)
    stationary=relative_motion(search,track,NS(x=0.,y=0.),0.,3.,125.)
    result=evaluate(motion=stationary,geometry_observation=obs(distance=125.))
    row=result['candidates'][0]
    assert not stationary['reliable'] and stationary['conflict_time_s'] is None
    assert result['geometry_evaluated'] and result['geometry_suitable']
    assert result['geometry_target']==row['geometry_target'] and not result['geometry_rejection_reasons']
    assert stationary['reason'] == 'relative_motion_speed_below_minimum'
    assert row['accepted'] and row['rejection_reasons'] == []
    assert result['selected']['lanelet_id'] == 10 and result['estimated_feasible']
    assert not result['planning_available']


@pytest.mark.parametrize('observation', [
    None, obs(valid=False,reason='invalid SRM'), obs(valid=False,reason='SRM timeout'),
    obs(route_ready=False), obs(distance=50.), obs(distance=150.01),
    obs(distance=float('nan')), obs(distance=float('inf'))])
def test_geometry_requires_valid_srm_in_distance_window(observation):
    result=evaluate(motion=dict(reliable=False,distance_m=125.),geometry_observation=observation)
    assert not result['geometry_evaluated'] and not result['geometry_suitable']
    assert result['geometry_target'] is None
    assert all(not r['geometry_evaluated'] for r in result['candidates'])


def test_geometry_uses_configured_detection_radius_and_includes_its_boundary():
    assert evaluate(geometry_observation=obs(distance=150.))['geometry_suitable']
    assert not evaluate(geometry_observation=obs(distance=125.),
                        detection_radius_m=120.)['geometry_evaluated']


@pytest.mark.parametrize('case', ['localization','route','dimensions','adjacency','preparation','goal'])
def test_geometry_requires_complete_route_and_forward_prepared_target(case):
    s=snapshot();kw={}
    if case=='localization':kw['ego']=(0.,50.,0.,3.)
    elif case=='route':s['lanes']['1']['following']=[]
    elif case=='dimensions':kw['limits']=None
    elif case=='adjacency':s['lanes']['1']['right_shoulders']=[]
    elif case=='preparation':kw['ego']=(95.,0.,0.,3.)
    else:kw['route_ids']=[1];kw['goal']=(50.,0.)
    result=evaluate(s,geometry_observation=obs(distance=125.),**kw)
    assert result['geometry_evaluated'] and not result['geometry_suitable']
    assert result['geometry_target'] is None and result['geometry_rejection_reasons']


def test_diagnostic_geometry_preserves_moving_candidate_without_conflict_time():
    moving=motion();moving['distance_m']=125.
    original=evaluate(motion=moving)
    screened=evaluate(motion=moving,geometry_observation=obs(distance=125.))
    assert screened['geometry_suitable'] and screened['estimated_feasible']
    for key in ('lanelet_id','accepted','target','route_distance_m','estimated_required_time_s'):
        assert screened['selected'][key]==original['selected'][key]
    moving['conflict_time_s']=None
    untimed=evaluate(motion=moving,geometry_observation=obs(distance=125.))
    assert untimed['geometry_suitable'] and untimed['selected']['lanelet_id']==10
    assert untimed['estimated_feasible']


def test_optional_search_has_bounded_fallback_and_keeps_existing_stop_contract():
    # The node replaces both radii by pull_over.detection_distance_m in this mode.
    p=ShoulderYieldDecision(Config(yield_trigger_distance_m=150.),enabled=True)
    assert p.step(0,obs())=='none'
    assert p.step(.5,obs(sample_time=.5))=='none' and p.state=='SEARCHING_SHOULDER'
    assert p.step(.6,obs(sample_time=.6))=='request_stop' and p.state=='STOPPING'
    assert p.fallback_reason==PLANNING_BLOCKER
    p.step(.7,obs(sample_time=.7,hold_observed=True,stop_accepted=True,ego_speed=0))
    p.step(1.8,obs(sample_time=1.8,hold_observed=True,stop_accepted=True,ego_speed=0))
    assert p.state=='WAITING_FOR_AMBULANCE'
    assert p.step(3.,Observation(reason='SRM timeout'))=='request_stop'
    assert p.active and not p.passed
    p.step(4.,obs(distance=160,sample_time=4.,hold_observed=True,stop_accepted=True,ego_speed=0,resume_ready=True))
    assert p.step(6.1,obs(distance=160,sample_time=6.1,hold_observed=True,stop_accepted=True,ego_speed=0,resume_ready=True))=='release_stop'
    p.step(6.2,obs(distance=160,sample_time=6.2,released=True,resume_ready=True))
    assert p.resumed and p.state=='IDLE'


def test_critical_distance_goes_directly_to_existing_stop():
    p=ShoulderYieldDecision(Config(),enabled=True)
    p.step(0,obs(distance=90))
    assert p.step(.5,obs(distance=90,sample_time=.5))=='request_stop'
    assert p.state=='STOPPING' and p.fallback_reason=='ambulance_within_minimum_distance'


def test_disabled_optional_layer_retains_original_transition():
    p=ShoulderYieldDecision(Config(),enabled=False)
    p.step(0,obs(distance=100.))
    assert p.step(.5,obs(distance=100.,sample_time=.5))=='request_stop' and p.state=='STOPPING'


def test_disabled_fallback_never_acquires_new_hold():
    p=ShoulderYieldDecision(Config(),enabled=True,fallback=False)
    for i in range(30):
        assert p.step(i*.1,obs(sample_time=i*.1))=='none'
        assert not p.active


@pytest.mark.parametrize('kw',[{'search_distance_m':4001.},{'boundary_margin_m':float('nan')},
                              {'sample_interval_m':0.},{'heading_tolerance_rad':math.pi}])
def test_invalid_configuration_fails_closed(kw):
    with pytest.raises(ValueError):SearchConfig(**kw)


def test_vehicle_and_planner_limits_are_read_only_and_not_guessed(tmp_path):
    vehicle=tmp_path/'vehicle.yaml'; planner=tmp_path/'planner.yaml'
    vehicle.write_text('/**:\n  ros__parameters:\n    wheel_tread: 1.73\n    left_overhang: 0.1\n    right_overhang: 0.1\n    wheel_base: 3.089\n    front_overhang: 0.96\n    rear_overhang: 1.13\n    width: 2.02\n    length: 5.17\n')
    planner.write_text('/**:\n  ros__parameters:\n    goal_planner:\n      goal_search:\n        parking_policy: right_side\n      pull_over:\n        pull_over_velocity: 3.0\n        maximum_deceleration: 1.0\n        pull_over_prepare_length: 100.0\n        approximate_pull_over_distance: 20.0\n')
    before=vehicle.read_bytes(),planner.read_bytes()
    result=load_limits(vehicle,planner)
    assert result['width']==2.02 and result['length']==pytest.approx(5.179)
    assert before==(vehicle.read_bytes(),planner.read_bytes())
    with pytest.raises(OSError): load_limits(tmp_path/'missing',planner)


# ---- two admissible approach geometries: behind/same direction, ahead/opposite ----

def long_snapshot():
    s = snapshot()
    s['lanes']['2'] = lane(200, 1500, 0)
    return s


def test_behind_same_direction_case_is_numerically_unchanged():
    result = tracked_motion()
    assert result['reliable'] and result['converging'] and result['approaching_from_behind']
    assert not result['approaching_from_ahead'] and result['reason'] == ''
    assert result['longitudinal_m'] == -130. and result['closing_speed_mps'] == 2.
    assert result['heading_error_rad'] == 0.
    # min(distance, |longitudinal|) / max(track speed, closing speed), as before.
    assert result['conflict_time_s'] == 130./5. == 26.
    fast = tracked_motion(vx=20., ego_velocity=3.)
    assert fast['closing_speed_mps'] == 17. and fast['conflict_time_s'] == 130./20.


def test_head_on_ahead_closing_is_a_valid_approach():
    result = tracked_motion(x=180., vx=-5.)
    assert result['reliable'] and result['converging'] and result['approaching_from_ahead']
    assert not result['approaching_from_behind'] and result['reason'] == ''
    assert result['longitudinal_m'] == pytest.approx(30.)
    assert result['closing_speed_mps'] == pytest.approx(-8.)      # sign convention unchanged
    assert result['heading_error_rad'] == pytest.approx(math.pi)
    # 30 m gap closed at the combined 8 m/s, not at the ambulance's 5 m/s alone.
    assert result['conflict_time_s'] == pytest.approx(30./8.)
    assert math.isfinite(result['conflict_time_s']) and result['conflict_time_s'] > 0


@pytest.mark.parametrize('angle,valid', [(math.pi, True), (math.pi-.59, True), (math.pi+.59, True),
                                         (math.pi-.61, False), (math.pi+.61, False)])
def test_head_on_uses_the_existing_heading_tolerance_about_pi(angle, valid):
    result = tracked_motion(x=180., vx=5.*math.cos(angle), vy=5.*math.sin(angle))
    assert result['reliable']
    assert result['approaching_from_ahead'] is valid and result['converging'] is valid
    assert (result['conflict_time_s'] is not None) is valid
    assert result['reason'] == ('' if valid else 'ambulance_heading_incompatible')


def test_head_on_with_stationary_ego_uses_ambulance_speed():
    result = tracked_motion(x=180., vx=-5., ego_velocity=0.)
    assert result['approaching_from_ahead'] and result['closing_speed_mps'] == pytest.approx(-5.)
    assert result['conflict_time_s'] == pytest.approx(6.)


@pytest.mark.parametrize('values,reason', [
    (dict(x=180., vx=5.), 'ambulance_not_behind'),                 # ahead, same direction
    (dict(x=180., vx=2.), 'ambulance_not_behind'),                 # ahead, same direction, slower
    (dict(x=20., vx=-5.), 'ambulance_heading_incompatible'),       # behind, opposite direction
    (dict(x=20., vx=2.), 'ambulance_not_closing'),                 # behind, falling back
    (dict(x=150., vx=-5.), 'ambulance_heading_incompatible'),      # abeam, not ahead
    (dict(x=180., vx=0., vy=5.), 'ambulance_heading_incompatible'),   # crossing ahead
    (dict(x=180., vx=0., vy=-5.), 'ambulance_heading_incompatible'),
    (dict(x=20., vx=0., vy=5.), 'ambulance_heading_incompatible'),    # crossing behind
    (dict(x=180., vx=-3., vy=4.), 'ambulance_heading_incompatible'),  # oblique, beyond tolerance
])
def test_non_converging_geometries_have_no_conflict_time_but_are_admitted(values, reason):
    result = tracked_motion(**values)
    assert result['reliable'] and result['reason'] == reason
    assert not result['converging'] and not result['approaching_from_behind']
    assert not result['approaching_from_ahead'] and result['conflict_time_s'] is None
    admitted_on_distance(result)


@pytest.mark.parametrize('values,reason', [
    (dict(y=8., x=180., vx=-5.), 'ambulance_outside_ego_road_corridor'),
    (dict(reliable=False, x=180., vx=-5.), 'relative_motion_tracking_unavailable'),
    (dict(x=180., vx=-.099), 'relative_motion_speed_below_minimum'),
    (dict(x=180., vx=-5., route_ids=[2, 1]), 'relative_motion_route_geometry_unknown'),
    (dict(x=180., vx=-5., route_ids=[1, 99]), 'relative_motion_route_geometry_unknown'),
    (dict(x=180., vx=-5., ego=NS(x=150., y=50.)), 'relative_motion_ego_map_unknown'),
])
def test_head_on_heading_does_not_bypass_tracking_route_or_corridor_checks(values, reason):
    result = tracked_motion(**values)
    assert not result['reliable'] and result['reason'] == reason
    assert not result['converging'] and not result['approaching_from_ahead']
    assert result['conflict_time_s'] is None
    admitted_on_distance(result)


@pytest.mark.parametrize('kind', ['opposing_lane', 'disconnected_parallel', 'overlapping', 'intersection'])
def test_head_on_on_opposing_disconnected_or_ambiguous_geometry_fails_closed(kind):
    s = snapshot()
    y = 3.5
    if kind == 'opposing_lane':            # a mapped oncoming lanelet that matches the SRM better
        s['lanes']['3'] = lane(0, 200, 3.5); s['lanes']['3']['center'].reverse()
        reason = 'relative_motion_geometry_ambiguous'
    elif kind == 'disconnected_parallel':
        s['lanes']['3'] = lane(0, 200, 3.5)
        reason = 'relative_motion_geometry_ambiguous'
    elif kind == 'overlapping':
        s['lanes']['3'] = lane(0, 200, .1); s['lanes']['3']['center'].reverse(); y = .05
        reason = 'relative_motion_geometry_ambiguous'
    else:
        s['lanes']['1']['intersection'] = True; y = 0.
        reason = 'relative_motion_geometry_ambiguous'
    result = tracked_motion(ShoulderSearch(s), x=180., y=y, vx=-5.)
    assert not result['reliable'] and result['reason'] == reason
    assert not result['converging'] and result['conflict_time_s'] is None
    assert evaluate(s, motion=result)['selected'] is None


def test_stale_track_is_rejected_for_a_head_on_ambulance():
    from cuip_v2x_emergency_yield.emergency_tracker import EmergencyTracker
    tracker = EmergencyTracker()
    search = ShoulderSearch(snapshot())
    ego = NS(x=150., y=0.)
    for i in range(7):
        tracker.update(1.+i*.1, 190.-i*.5, 0.)
    fresh = relative_motion(search, tracker.estimate(1.6), ego, 0., 3., 37., route_ids=[1, 2])
    assert fresh['approaching_from_ahead'] and fresh['converging']
    stale = relative_motion(search, tracker.estimate(2.61), ego, 0., 3., 37., route_ids=[1, 2])
    assert not stale['reliable'] and not stale['converging'] and stale['conflict_time_s'] is None


def test_head_on_candidate_is_screened_when_geometry_and_timing_permit():
    s = long_snapshot()
    result = tracked_motion(ShoulderSearch(s), x=1400., vx=-5., ego=NS(x=0., y=0.))
    assert result['approaching_from_ahead'] and result['conflict_time_s'] == pytest.approx(175.)
    screened = evaluate(s, motion=result)
    assert screened['selected']['lanelet_id'] == 10 and not screened['planning_available']
    assert screened['selected']['estimated_required_time_s'] < result['conflict_time_s']
    assert screened['selected_yield_behavior'] == 'in_lane_stop'
    # Every other gate still applies to a valid head-on approach.
    for obstacles in (None, [(150., -3.5, 1.)]):
        assert evaluate(s, motion=result, obstacles=obstacles)['selected'] is None
    blocked = long_snapshot()
    blocked['lanes']['1']['right_shoulder_permissions']['10'] = False
    assert evaluate(blocked, motion=result)['selected'] is None
    narrow = long_snapshot()
    narrow['shoulders']['10']['polygon'] = [[100,-2.9],[190,-2.9],[190,-4.1],[100,-4.1]]
    assert evaluate(narrow, motion=result)['selected'] is None
    junction = long_snapshot(); junction['lanes']['1']['intersection'] = True
    assert evaluate(junction, motion=result)['selected'] is None


def test_head_on_with_insufficient_conflict_time_is_reported_not_rejected():
    s = long_snapshot()
    result = tracked_motion(ShoulderSearch(s), x=400., vx=-15., ego=NS(x=0., y=0.))
    assert result['approaching_from_ahead'] and result['converging']
    assert result['conflict_time_s'] == pytest.approx(400./18.)
    screened = evaluate(s, motion=result)
    assert screened['selected']['lanelet_id'] == 10
    row = screened['candidates'][0]
    assert row['rejection_reasons'] == []
    timing = row['safety_checks']['pre_arrival_timing']
    assert timing['status'] == 'OK' and timing['evidence']['ambulance_timing'] == 'insufficient'


def test_head_on_within_minimum_distance_is_rejected():
    s = long_snapshot()
    result = tracked_motion(ShoulderSearch(s), x=50., vx=-5., ego=NS(x=0., y=0.))
    assert result['converging'] and result['distance_m'] == 50.
    screened = evaluate(s, motion=result)
    assert screened['selected'] is None
    assert 'ambulance_within_minimum_distance' in screened['candidates'][0]['rejection_reasons']


@pytest.mark.parametrize('change', [dict(converging=False), dict(reliable=False),
    dict(converging=None), dict(converging='yes'), dict(converging=1)])
def test_candidate_gate_does_not_read_reliable_or_converging(change):
    m = motion(); m.update(change)
    admitted_on_distance(m)
    legacy = dict(reliable=True, approaching_from_behind=True, conflict_time_s=100., distance_m=450.)
    admitted_on_distance(legacy)


def test_candidate_gate_does_not_read_the_behind_flag():
    m = motion(); m.update(approaching_from_behind=False, approaching_from_ahead=True)
    assert evaluate(motion=m)['selected']['lanelet_id'] == 10


# ---- lateral membership of the ego road corridor is no longer required ----

@pytest.mark.parametrize('y', [-7.99, -3.5, 1.6, 3.5, 5., 7.99])
def test_converging_ambulance_beside_the_route_is_not_rejected_for_corridor_membership(y):
    # Outside the ego lane polygon (|y| > 1.5), e.g. where an oncoming lane runs.
    search = ShoulderSearch(snapshot())
    assert search.geometry.match(180., y, math.pi) is None
    ahead = tracked_motion(search, x=180., y=y, vx=-5.)
    assert ahead['reliable'] and ahead['converging'] and ahead['approaching_from_ahead']
    assert ahead['reason'] == '' and ahead['longitudinal_m'] == pytest.approx(30.)
    assert ahead['closing_speed_mps'] == pytest.approx(-8.)
    assert ahead['conflict_time_s'] == pytest.approx(30./8.)
    behind = tracked_motion(search, y=y)
    assert behind['reliable'] and behind['converging'] and behind['approaching_from_behind']
    assert behind['longitudinal_m'] == pytest.approx(-130.)
    assert behind['conflict_time_s'] == pytest.approx(26.)


@pytest.mark.parametrize('y', [8., -8., 12., 50.])
def test_existing_8m_route_relevance_cap_is_unchanged(y):
    for values in (dict(x=180., vx=-5.), dict()):
        result = tracked_motion(y=y, **values)
        assert not result['reliable'] and not result['converging']
        assert result['reason'] == 'ambulance_outside_ego_road_corridor'
        assert result['conflict_time_s'] is None
        admitted_on_distance(result)


@pytest.mark.parametrize('values,reason,reliable', [
    (dict(x=180., vx=5.), 'ambulance_not_behind', True),               # moving away ahead
    (dict(x=20., vx=-5.), 'ambulance_heading_incompatible', True),     # moving away behind
    (dict(x=20., vx=2.), 'ambulance_not_closing', True),
    (dict(x=180., vx=0., vy=5.), 'ambulance_heading_incompatible', True),   # crossing
    (dict(x=180., vx=0., vy=-5.), 'ambulance_heading_incompatible', True),
    (dict(x=180., vx=-3., vy=4.), 'ambulance_heading_incompatible', True),
    (dict(x=180., vx=-5., reliable=False), 'relative_motion_tracking_unavailable', False),
    (dict(x=180., vx=-.05), 'relative_motion_speed_below_minimum', False),
    (dict(x=180., vx=-5., route_ids=[1, 99]), 'relative_motion_route_geometry_unknown', False),
    (dict(x=-20., vx=5.), 'ambulance_outside_ego_road_corridor', False),    # beyond the mapped route
])
def test_motion_checks_beside_the_route_are_diagnostic_only(values, reason, reliable):
    result = tracked_motion(y=5., **values)
    assert result['reliable'] is reliable and result['reason'] == reason
    assert not result['converging'] and result['conflict_time_s'] is None
    admitted_on_distance(result)


@pytest.mark.parametrize('kind', ['intersection', 'folded', 'missing_adjacency'])
def test_indeterminate_road_geometry_still_fails_closed_beside_the_route(kind):
    s = adjacent_snapshot()
    values = dict(x=180., y=5., vx=-5.)
    if kind == 'intersection':
        s['lanes']['1']['intersection'] = True
    elif kind == 'folded':
        s['lanes']['1'].update(center=[[0, 0], [200, 0], [200, 4], [0, 4]],
            polygon=[[0, -2], [202, -2], [202, 6], [0, 6]], following=[])
        values.update(y=2., route_ids=[1])
    else:
        del s['lanes']['3']
    result = tracked_motion(ShoulderSearch(s), **values)
    assert not result['reliable'] and not result['converging']
    assert result['conflict_time_s'] is None


def test_opposing_lane_ambulance_still_passes_every_shoulder_check_to_be_selected():
    s = long_snapshot()
    result = tracked_motion(ShoulderSearch(s), x=1400., y=3.5, vx=-5., ego=NS(x=0., y=0.))
    assert result['reliable'] and result['approaching_from_ahead'] and result['converging']
    screened = evaluate(s, motion=result)
    assert screened['selected']['lanelet_id'] == 10 and not screened['planning_available']
    for obstacles in (None, [(150., -3.5, 1.)]):
        assert evaluate(s, motion=result, obstacles=obstacles)['selected'] is None
    for change in ('permission', 'narrow', 'intersection', 'crosswalk', 'no_shoulder'):
        other = long_snapshot()
        if change == 'permission':
            other['lanes']['1']['right_shoulder_permissions']['10'] = False
        elif change == 'narrow':
            other['shoulders']['10']['polygon'] = [[100,-2.9],[190,-2.9],[190,-4.1],[100,-4.1]]
        elif change == 'intersection':
            other['shoulders']['10']['intersection'] = True
        elif change == 'crosswalk':
            other['crosswalks'] = [[[120,-8],[125,-8],[125,3],[120,3]]]
        else:
            other['lanes']['1']['right_shoulders'] = []
        assert evaluate(other, motion=result)['selected'] is None, change
    # Too close in time is reported only; inside the minimum ambulance distance rejects.
    fast = tracked_motion(ShoulderSearch(s), x=400., y=3.5, vx=-15., ego=NS(x=0., y=0.))
    assert fast['converging']
    assert evaluate(s, motion=fast)['candidates'][0]['rejection_reasons'] == []
    near = tracked_motion(ShoulderSearch(s), x=49., y=3.5, vx=-5., ego=NS(x=0., y=0.))
    assert near['converging'] and 'ambulance_within_minimum_distance' in evaluate(
        s, motion=near)['candidates'][0]['rejection_reasons']


# ---- request placement for Goal Planner's forward goal search (2026-11-16) ----

def test_target_leaves_goal_planner_forward_window_inside_the_admissible_shoulder():
    lim=dict(limits(),goal_search_forward=40.)
    result=evaluate(limits=lim)
    timing=result['selected']['safety_checks']['pre_arrival_timing']['evidence']
    assert timing['target_selection_rule']=='goal_planner_forward_window'
    last=timing['last_admissible_route_distance_m']
    # The farthest request whose 40 m forward window ends at an admissible pose.
    assert last-40.-2. < result['route_distance_m'] <= last-40.
    assert timing['goal_search_forward_m']==40.


def test_short_shoulder_falls_back_to_the_position_fraction():
    lim=dict(limits(),goal_search_forward=200.)     # longer than any admissible span
    result=evaluate(limits=lim)
    timing=result['selected']['safety_checks']['pre_arrival_timing']['evidence']
    assert timing['target_selection_rule']=='target_position_fraction'
    assert timing['selected_target_index']==round(.5*(timing['admissible_target_count']-1))


def test_unknown_goal_search_window_uses_the_position_fraction():
    timing=evaluate()['selected']['safety_checks']['pre_arrival_timing']['evidence']
    assert timing['target_selection_rule']=='target_position_fraction' and timing['goal_search_forward_m'] is None


def test_goal_search_window_is_read_from_the_planner_file(tmp_path):
    vehicle=tmp_path/'vehicle.yaml'; planner=tmp_path/'planner.yaml'
    vehicle.write_text('/**:\n  ros__parameters:\n    wheel_tread: 1.73\n    left_overhang: 0.1\n    right_overhang: 0.1\n    wheel_base: 3.089\n    front_overhang: 0.96\n    rear_overhang: 1.13\n    width: 2.02\n    length: 5.17\n')
    planner.write_text('/**:\n  ros__parameters:\n    goal_planner:\n      goal_search:\n        parking_policy: right_side\n        forward_goal_search_length: 40.0\n      pull_over:\n        pull_over_velocity: 3.0\n        maximum_deceleration: 1.0\n        pull_over_prepare_length: 100.0\n        approximate_pull_over_distance: 20.0\n')
    assert load_limits(vehicle,planner)['goal_search_forward']==40.
