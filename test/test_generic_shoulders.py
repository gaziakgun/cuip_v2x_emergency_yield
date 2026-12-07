"""Synthetic native map snapshots and mocked planner feedback; no actuation evidence."""
import copy
import math
from dataclasses import replace

import pytest

from cuip_v2x_emergency_yield.shoulder_search import ShoulderSearch, SearchConfig
from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
from cuip_v2x_emergency_yield.routing_adapter import Outcome
from test_native_node import boundary as _boundary
from test_shoulder_search import limits, motion, obs
from test_native_pull_over import observation, requested, pose

boundary = _boundary


def strip(a,b,y,width):
    return dict(center=[[a,y],[b,y]],center3d=[[a,y,2.],[b,y,2.]],
        polygon=[[a,y+width/2],[b,y+width/2],[b,y-width/2],[a,y-width/2]],
        left=[[a,y+width/2],[b,y+width/2]],right=[[a,y-width/2],[b,y-width/2]])


def scenario(road_id=73,shoulder_id=821,width=3.5,length=65.):
    """Same fields exported by map_observer from Lanelet2 shared right bounds."""
    second_road=road_id+1000
    second_shoulder=shoulder_id+10000
    def road(a,b,following,shoulder=None):
        value=strip(a,b,0.,4.)
        value.update(following=following,adjacent=[],
                     right_shoulders=[shoulder] if shoulder is not None else [],
                     right_shoulder_permissions={str(shoulder):True} if shoulder is not None else {})
        return value
    prefix,connector,suffix=road_id+1000000,road_id+2000000,road_id+3000000
    source=dict(valid=True,frame_id='map',shoulder_count=2,crosswalks=[],lanes={
        str(prefix):road(0.,110.,[road_id]),
        str(road_id):road(110.,110.+length,[connector],shoulder_id),
        str(connector):road(110.+length,350.,[second_road]),
        str(second_road):road(350.,440.,[suffix],second_shoulder),
        str(suffix):road(440.,600.,[])},shoulders={
        str(shoulder_id):strip(110.,110.+length,-2.-width/2,width),
        str(second_shoulder):strip(350.,440.,-3.75,3.5)})
    return source,[prefix,road_id,connector,second_road,suffix]


def screen(source,route,**kw):
    values=dict(ego=(0.,0.,0.,3.),goal=(590.,0.),limits=limits(),obstacles=[],
                motion=dict(motion(),conflict_time_s=300.))
    values.update(kw)
    return ShoulderSearch(source).evaluate(route,**values)


@pytest.mark.parametrize('road,shoulder',[(73,821),(5129,73011),(-7,423), (910003,4401007)])
def test_arbitrary_native_ids_discover_all_remaining_candidates(road,shoulder):
    source,route=scenario(road,shoulder)
    result=screen(source,route)
    assert {r['lanelet_id'] for r in result['candidates']}=={shoulder,shoulder+10000}
    assert [r['lanelet_id'] for r in result['ranked_candidates']]==[shoulder,shoulder+10000]
    assert all(r['planner_feasibility']=='not_assessed' for r in result['candidates'])
    assert not result['planning_available']
    assert result['screening_scope']=='geometry_and_timing_only'
    remaining=screen(source,route,ego=(260.,0.,0.,3.))
    assert {r['lanelet_id'] for r in remaining['candidates']}=={shoulder+10000}


@pytest.mark.parametrize('width,length,accepted',[(2.5,65.,False),(2.64,65.,True),
    (3.1,5.5,False),(3.1,6.,True),(4.2,120.,True)])
def test_width_and_length_use_actual_vehicle_plus_030m_margin(width,length,accepted):
    source,route=scenario(width=width,length=length)
    result=screen(source,route)
    row=next(r for r in result['candidates'] if r['lanelet_id']==821)
    assert row['accepted'] is accepted
    assert SearchConfig().boundary_margin_m==.30
    if not accepted:assert result['selected']['lanelet_id']==10821


@pytest.mark.parametrize('permission',[False,None,'missing'])
def test_geometric_fit_never_grants_unknown_or_prohibited_crossing(permission):
    source,route=scenario()
    if permission=='missing':source['lanes']['73']['right_shoulder_permissions']={}
    else:source['lanes']['73']['right_shoulder_permissions']['821']=permission
    result=screen(source,route,geometry_observation=obs(distance=125.))
    row=result['candidates'][0]
    assert row['geometry_suitable'] and not row['accepted']
    assert any('crossing' in r for r in row['rejection_reasons'])
    assert result['selected']['lanelet_id']==10821


def test_nearest_blocked_candidate_does_not_hide_farther_shoulder():
    source,route=scenario()
    result=screen(source,route,obstacles=[(130.,-3.75,.5)])
    assert not result['candidates'][0]['accepted']
    assert result['selected']['lanelet_id']==10821


def test_broken_remaining_route_never_accepts_earlier_shoulder_without_diagnostics():
    source,route=scenario()
    source['lanes']['73']['following']=[]
    result=screen(source,route)
    assert result['selected'] is None and not result['estimated_feasible']
    assert result['reason']=='preferred_route_not_forward_connected'


def test_missing_route_section_unattached_shoulders_and_goal_clip():
    source,route=scenario()
    source['shoulders']['999999']=strip(120.,200.,3.75,3.5)  # no shared right boundary
    source['shoulder_count']+=1
    result=screen(source,route)
    assert 999999 not in {r['lanelet_id'] for r in result['candidates']}
    assert screen(source,[73],goal=(50.,0.))['selected'] is None
    assert screen(source,[73,333333])['selected'] is None
    bounded=ShoulderSearch(source,SearchConfig(search_distance_m=200.)).evaluate(
        route,(0.,0.,0.,3.),(590.,0.),dict(motion(),conflict_time_s=300.),limits(),[])
    assert {r['lanelet_id'] for r in bounded['candidates']}=={821}


def test_selection_order_is_deterministic_for_equal_distance_candidates():
    source,route=scenario()
    source['shoulders']['120']=copy.deepcopy(source['shoulders']['821'])
    source['lanes']['73']['right_shoulders']=[821,120]
    source['lanes']['73']['right_shoulder_permissions']['120']=True
    forward=screen(source,route)
    source['lanes']['73']['right_shoulders'].reverse()
    reverse=screen(source,route)
    assert forward['selected']['lanelet_id']==reverse['selected']['lanelet_id']==120


def curved_scenario(width=3.5):
    radius=250.
    def arc(r,angles):return [[r*math.sin(a),radius-r*math.cos(a)] for a in angles]
    shoulder_angles=[.5+i*.01 for i in range(51)]
    left=arc(radius+2.,shoulder_angles)
    right=arc(radius+2.+width,shoulder_angles)
    center=arc(radius+2.+width/2,shoulder_angles)
    def road(angles,following,shoulders=()):
        return dict(center=arc(radius,angles),
            polygon=arc(radius-2.,angles)+arc(radius+2.,angles)[::-1],
            left=arc(radius-2.,angles),right=arc(radius+2.,angles),
            following=following,adjacent=[],right_shoulders=list(shoulders),
            right_shoulder_permissions={str(i):True for i in shoulders})
    shoulder=dict(center=center,center3d=[[x,y,2.] for x,y in center],
        left=left,right=right,polygon=left+right[::-1])
    return dict(valid=True,frame_id='map',shoulder_count=1,crosswalks=[],lanes={
                '4016':road([i*.01 for i in range(51)],[4017]),
                '4017':road(shoulder_angles,[4018],[70431]),
                '4018':road([1.+i*.01 for i in range(21)],[])},shoulders={'70431':shoulder})


@pytest.mark.parametrize('width,accepted',[(3.5,True),(2.5,False)])
def test_curved_native_shoulders_use_local_tangent_and_footprint(width,accepted):
    source=curved_scenario(width)
    result=screen(source,[4016,4017,4018],goal=source['lanes']['4018']['center'][-1])
    assert (result['selected'] is not None) is accepted
    if accepted:assert .4<result['selected']['target']['yaw']<1.1


def test_late_ambulance_is_reported_and_no_candidate_retains_native_controlled_stop_fallback():
    source,route=scenario()
    result=screen(source,route,motion=dict(motion(),conflict_time_s=1.))
    # Catch-up timing is diagnostic only: the candidate is still admitted.
    assert result['selected'] is not None
    assert result['selected']['safety_checks']['pre_arrival_timing']['evidence'][
        'ambulance_timing'] == 'insufficient'
    from cuip_v2x_emergency_yield.native_pull_over import NativePullOver
    f=NativePullOver()
    f.step(0.,observation(candidate={},candidate_verified=False))
    f.step(.6,observation(sample_time=.6,candidate={},candidate_verified=False))
    intent=f.step(1.1,observation(sample_time=1.1,candidate={},candidate_verified=False))
    assert intent.kind=='request_stop' and f.state=='FALLBACK_STOP' and not f.route_attempted


def preflight_node(boundary,monkeypatch):
    boundary.overrides['native_pull_over.enabled']=True
    node=EmergencyYieldNode()
    source,route=scenario()
    node.shoulder_search=ShoulderSearch(source)
    node.shoulder_limits=limits()
    node.shoulder_result=screen(source,route)
    monkeypatch.setattr(node.native,'current_plan_safe',lambda *a:True)
    return node


def test_preflight_evaluates_farther_candidate_if_nearest_is_unsafe(boundary,monkeypatch):
    node=preflight_node(boundary,monkeypatch)
    node.shoulder_search.geometry.lanes[73]['right_shoulder_permissions']['821']=False
    chosen=node.native.preflight_candidates(1.,{},pose())
    assert chosen['lanelet_id']==10821
    assert len(node.native.candidate_assessments)==2
    assert not node.native.candidate_assessments[0]['preflight_ready']
    assert node.shoulder_result['selected']['lanelet_id']==821
    assert not any(c.requests for c in boundary.clients.values())


def test_preflight_current_plan_check_is_not_hypothetical_planner_acceptance(boundary,monkeypatch):
    node=preflight_node(boundary,monkeypatch)
    first=node.shoulder_search.shoulders[821]
    monkeypatch.setattr(node.native,'current_plan_safe',lambda now,route,shoulder,ego,*a:shoulder is not first)
    chosen=node.native.preflight_candidates(1.,{},pose())
    assert chosen['lanelet_id']==10821
    assert node.native.planner_feasibility()['feasible'] is None
    assert node.native.planner_feasibility()['state']=='not_assessed'


@pytest.mark.parametrize('fault',['unknown_rpc','pending_rpc','missing_height','actions_disabled'])
def test_preflight_cannot_bypass_existing_execution_gates(boundary,monkeypatch,fault):
    node=preflight_node(boundary,monkeypatch)
    if fault=='unknown_rpc':node.native.router.ledger['old']=Outcome('old','pull_over','unknown',0.)
    elif fault=='pending_rpc':node.native.router.future=object()
    elif fault=='missing_height':
        for shoulder in node.shoulder_search.shoulders.values():shoulder.pop('center3d')
    elif fault=='actions_disabled':node.p.update({'execute_actions':True,'native_pull_over.dry_run':False})
    assert node.native.preflight_candidates(1.,{},pose()) is None
    assert not any(c.requests for c in boundary.clients.values())


def test_preflight_does_not_retarget_after_route_attempt(boundary,monkeypatch):
    node=preflight_node(boundary,monkeypatch)
    f=requested()
    node.native.policy=f
    saved=copy.deepcopy(f.candidate)
    assert node.native.preflight_candidates(1.,{},pose()) is None
    assert f.candidate==saved and f.route_attempted


@pytest.mark.parametrize('outcome',['pending','rejected','unknown'])
def test_alternative_candidates_cannot_restart_an_attempted_native_route(outcome):
    f=requested()
    saved=copy.deepcopy(f.candidate)
    alternative=dict(saved,lanelet_id=903241)
    for t in (.6,7.,8.):
        intent=f.step(t,observation(sample_time=t,candidate=alternative,candidate_verified=True,
                     rpc_key='1:pull_over',rpc_state=outcome))
        assert intent.kind not in ('pull_over','return','release_stop')
        assert f.candidate==saved and f.session==1
    assert f.state=='ERROR'


@pytest.mark.parametrize('fault,state',[(None,'observed_plan_verified'),('ack_only','awaiting_path_and_trajectory'),
    ('old_route','awaiting_route_observation'),('unknown','routing_outcome_unknown'),
    ('rejected','route_request_rejected'),('context','context_invalid'),('unowned','unowned_route')])
def test_planner_feasibility_needs_correlated_real_feedback_contract(boundary,monkeypatch,fault,state):
    node=preflight_node(boundary,monkeypatch)
    f=requested()
    f.state='PULLING_OVER'
    f.owned_route_id='temporary'
    node.native.policy=f
    o=observation(sample_time=.7,route_identity='temporary',route_version=2,rpc_key='1:pull_over',rpc_state='accepted')
    if fault=='ack_only':o=replace(o,path_verified=False,trajectory_verified=False)
    elif fault=='old_route':o=replace(o,route_version=1,route_identity=f.request_previous_route_id)
    elif fault=='unknown':o=replace(o,rpc_state='unknown')
    elif fault=='rejected':o=replace(o,rpc_state='rejected')
    elif fault=='context':o=replace(o,context_valid=False)
    elif fault=='unowned':o=replace(o,unexpected_route=True)
    node.native.observation=o
    result=node.native.planner_feasibility()
    assert result['state']==state
    assert result['feasible'] is (True if fault is None else None)
    assert not any(c.requests for c in boundary.clients.values())


@pytest.mark.parametrize('curved',[False,True])
def test_synthetic_snapshots_have_constructible_lanelet2_shared_boundaries(curved):
    lanelet2=pytest.importorskip('lanelet2')
    source=curved_scenario() if curved else scenario()[0]
    road_id,shoulder_id=(4017,70431) if curved else (73,821)
    road,shoulder=source['lanes'][str(road_id)],source['shoulders'][str(shoulder_id)]
    assert road['right']==shoulder['left']
    def line(points):
        return lanelet2.core.LineString3d(lanelet2.core.getId(),[
            lanelet2.core.Point3d(lanelet2.core.getId(),float(x),float(y),2.) for x,y in points])
    native_road=lanelet2.core.Lanelet(road_id,line(road['left']),line(road['right']))
    native_road.attributes['subtype']='road'
    native_road.rightBound.attributes['lane_change']='yes'
    native_shoulder=lanelet2.core.Lanelet(shoulder_id,native_road.rightBound,line(shoulder['right']))
    native_shoulder.attributes['subtype']='road_shoulder'
    offline_map=lanelet2.core.LaneletMap()
    offline_map.add(native_road)
    offline_map.add(native_shoulder)
    assert offline_map.laneletLayer[road_id].rightBound.id==offline_map.laneletLayer[shoulder_id].leftBound.id


@pytest.mark.parametrize('uncertainty',['routing_unknown','routing_pending','stop_unknown'])
def test_no_candidate_request_with_unsettled_stop_or_route_outcome(uncertainty):
    from cuip_v2x_emergency_yield.native_pull_over import NativePullOver
    f=NativePullOver()
    f.step(0.,observation())
    intent=f.step(.6,observation(sample_time=.6,**{uncertainty:True}))
    assert intent.kind=='request_stop' and not f.route_attempted and f.mission is None


def test_missing_fresh_ego_clears_previous_candidate_assessments(boundary,monkeypatch):
    from cuip_v2x_emergency_yield.yield_decision import Observation
    node=preflight_node(boundary,monkeypatch)
    node.native.preflight_candidates(1.,{},pose())
    assert any(r['preflight_ready'] for r in node.native.candidate_assessments)
    node.observe(1.)
    node.native.make_input(1.,Observation())
    assert node.native.candidate_assessments==[]


def test_alternative_never_overwrites_an_external_route_after_attempt():
    f=requested()
    original_mission=f.mission.payload
    original_candidate=copy.deepcopy(f.candidate)
    alternative=dict(original_candidate,lanelet_id=903241,road_lanelet_id=910003)
    o=observation(sample_time=.6,candidate=alternative,candidate_verified=True,
                  unexpected_route=True,route_identity='external-user-route',route_version=3)
    assert f.step(.6,o).kind=='request_stop' and f.state=='ERROR'
    assert f.step(10.,replace(o,sample_time=10.,unexpected_route=False)).kind=='request_stop'
    assert f.mission.payload==original_mission and f.candidate==original_candidate


def test_preflight_runs_the_current_plan_sweep_in_selection_order(boundary,monkeypatch):
    """2026-12-03: the sweep is the expensive check; it stops at the first pass."""
    node=preflight_node(boundary,monkeypatch)
    calls=[]
    monkeypatch.setattr(node.native,'current_plan_safe',lambda now,route,shoulder,ego,*a:calls.append(shoulder) or True)
    chosen=node.native.preflight_candidates(1.,{},pose())
    assert chosen['lanelet_id']==821 and len(calls)==1
    rows={r['lanelet_id']:r for r in node.native.candidate_assessments}
    assert rows[821]['preflight_ready'] and rows[821]['current_plan_assessment']=='assessed'
    assert not rows[10821]['preflight_ready'] and not rows[10821]['rejection_reasons']
    assert rows[10821]['current_plan_assessment']=='not_assessed_nearer_candidate_selected'
    assert rows[10821]['safety_checks']['swept_body']['status']=='NOT_ASSESSED'


def test_preflight_sweeps_the_next_candidate_when_the_nearest_fails(boundary,monkeypatch):
    node=preflight_node(boundary,monkeypatch)
    first=node.shoulder_search.shoulders[821]; calls=[]
    monkeypatch.setattr(node.native,'current_plan_safe',
                        lambda now,route,shoulder,ego,*a:calls.append(shoulder) or shoulder is not first)
    chosen=node.native.preflight_candidates(1.,{},pose())
    assert chosen['lanelet_id']==10821 and len(calls)==2
    rows={r['lanelet_id']:r for r in node.native.candidate_assessments}
    assert rows[821]['rejection_reasons']==['current_plan_or_ego_footprint_unsafe']
