"""Pure native lifecycle, preservation and geometry tests; no ROS graph or RPC."""
import copy
from dataclasses import replace

import pytest

from cuip_v2x_emergency_yield.native_mission import Mission, route_id
from cuip_v2x_emergency_yield.native_pull_over import NativeInput, NativePullOver, STATES
from cuip_v2x_emergency_yield.native_safety import (covered, safe_path, target_pose,
                                                 path_from_ego, prearrival_stop_ready)


def pose(x=0.,y=0.,z=0.):
    return dict(position=dict(x=x,y=y,z=z),orientation=dict(x=0.,y=0.,z=0.,w=1.))


def route():
    def segment(i):
        p=dict(id=i,primitive_type='lane')
        return dict(preferred_primitive=p,primitives=[p,dict(id=i+100,primitive_type='lane')])
    return dict(header=dict(frame_id='map',stamp=dict(sec=1,nanosec=0)),
        start_pose=pose(),goal_pose=pose(400.),segments=[segment(i) for i in (1,2,3)],
        uuid=dict(uuid=[1]+[0]*15),allow_modification=False)


def candidate():
    return dict(lanelet_id=70,road_lanelet_id=2,target=dict(x=150.,y=-4.,yaw=0.),goal_pose=pose(150.,-4.))


def observation(**kw):
    source=route()
    values=dict(fresh=True,autonomous=True,context_valid=True,planner_ready=True,reroute_ready=True,
        candidate=candidate(),candidate_verified=True,route=source,route_state='SET',
        route_identity=route_id(source),route_version=1,distance=140.,sample_time=0.,
        ego_speed=3.,route_verified=True,path_verified=True,trajectory_verified=True)
    values.update(kw)
    return NativeInput(**values)


def requested():
    f=NativePullOver();f.step(0.,observation())
    command=f.step(.5,observation(sample_time=.5))
    assert f.state=='REQUESTING_PULL_OVER' and command.kind=='pull_over'
    return f


def pulling():
    f=requested()
    f.step(.6,observation(sample_time=.6,rpc_key='1:pull_over',rpc_state='accepted',
                         route_identity='temporary',route_version=2))
    assert f.state=='PULLING_OVER'
    return f


def waiting():
    f=pulling()
    f.step(.7,observation(sample_time=.7,ego_speed=0.,inside_shoulder=True,
                        prearrival_stop_ready=True,route_identity='temporary'))
    assert f.step(1.8,observation(sample_time=1.8,ego_speed=0.,inside_shoulder=True,
                                  route_identity='temporary')).kind=='request_stop'
    f.step(1.9,observation(sample_time=1.9,ego_speed=0.,inside_shoulder=True,
          stop_observed=True,stop_accepted=True,route_identity='temporary'))
    assert f.state=='WAITING_FOR_AMBULANCE'
    return f


def test_all_requested_states_and_full_observed_sequence():
    assert set(STATES)==set('NORMAL EVALUATING REQUESTING_PULL_OVER PULLING_OVER WAITING_FOR_AMBULANCE REQUESTING_RETURN AWAITING_RESUME_CONFIRMATION RETURNING COMPLETED FALLBACK_STOP ERROR'.split())
    f=waiting()
    stopped=observation(ego_speed=0.,inside_shoulder=True,stop_observed=True,stop_accepted=True,
        distance=220.,passed_evidence=True,route_identity='temporary',route_version=2)
    assert f.step(2.,replace(stopped,sample_time=2.)).kind=='request_stop'
    assert f.step(4.1,replace(stopped,sample_time=4.1)).kind=='return'
    assert f.state=='REQUESTING_RETURN'
    returned=replace(stopped,sample_time=4.2,rpc_key='1:return',rpc_state='accepted',
        route_version=3,route_identity='returned',continuation_ready=True)
    assert f.step(4.2,returned).kind=='request_stop'
    assert f.state=='AWAITING_RESUME_CONFIRMATION'
    returned=replace(returned,resume_authorization=f.resume_context(returned))
    command=f.step(4.25,returned)
    assert command.kind=='release_stop' and f.state=='RETURNING'
    f.step(4.3,replace(returned,sample_time=4.3,stop_observed=False,inside_return_road=True,
        movement_confirmed=False))
    assert f.state=='RETURNING'  # service success / hold disappearance is not motion
    f.step(4.5,replace(returned,sample_time=4.5,stop_observed=False,inside_return_road=True,
        movement_confirmed=True,ego_speed=2.,release_accepted=True))
    assert f.state=='COMPLETED'
    for i in range(10):
        assert f.step(5.+i,replace(stopped,sample_time=5.+i)).kind=='none'
        assert f.state=='COMPLETED'


def test_repeated_srm_samples_do_not_confirm_or_reissue_route():
    f=NativePullOver();f.step(0.,observation())
    for i in range(1,100):assert f.step(i*.1,observation()).kind=='none'
    assert f.state=='EVALUATING' and not f.route_attempted
    command=f.step(10.,observation(sample_time=.5))
    assert command.key=='1:pull_over'
    for i in range(1,20):
        assert f.step(10.+i*.1,observation(sample_time=.5)).kind=='none'
        assert f.session==1


@pytest.mark.parametrize('changes',[
    dict(candidate={}),dict(candidate_verified=False),dict(planner_ready=False),
    dict(context_valid=False),dict(distance=90.),dict(stop_pending=True),dict(other_stop=True)])
def test_unverified_unsafe_or_conflicting_candidate_uses_fallback(changes):
    f=NativePullOver();f.step(0.,observation())
    result=f.step(.5,observation(sample_time=.5,**changes))
    assert result.kind=='request_stop' and f.state=='FALLBACK_STOP'
    assert not f.route_attempted and f.mission is None


def test_preexisting_owned_hold_is_not_released_or_adopted_as_verified_mission():
    f=NativePullOver()
    assert f.step(0.,observation(existing_hold=True)).kind=='request_stop'
    assert f.state=='ERROR' and f.mission is None


@pytest.mark.parametrize('changes',[
    dict(fresh=False),dict(context_valid=False),dict(track_generation=2),dict(autonomous=False),
    dict(unexpected_route=True),dict(route_state='ARRIVED'),dict(route_state='UNSET'),dict(other_stop=True)])
def test_active_failure_holds_without_overwriting_external_context(changes):
    f=pulling()
    assert f.step(.8,observation(sample_time=.8,route_identity='temporary',**changes)).kind=='request_stop'
    assert f.state=='ERROR'
    assert f.step(10.,observation()).kind=='request_stop'  # no blind resume


def test_service_ack_alone_never_proves_new_route_or_maneuver():
    f=requested()
    f.step(.6,observation(sample_time=.6,rpc_key='1:pull_over',rpc_state='accepted',route_version=2))
    assert f.state=='REQUESTING_PULL_OVER'  # old route republished
    f.step(.7,observation(sample_time=.7,rpc_key='1:pull_over',rpc_state='accepted',
        route_version=3,route_identity='temporary',path_verified=False))
    assert f.state=='REQUESTING_PULL_OVER'
    assert f.step(6.,observation(sample_time=6.)).kind=='request_stop'
    assert f.state=='ERROR'


@pytest.mark.parametrize('result',['unknown','rejected'])
def test_route_failures_are_terminal_for_the_episode(result):
    f=requested()
    assert f.step(.7,observation(sample_time=.7,rpc_key='1:pull_over',rpc_state=result)).kind=='request_stop'
    assert f.state=='ERROR'
    assert f.step(1.,observation(rpc_state='accepted',rpc_key='1:pull_over')).kind=='request_stop'


def test_stop_ack_and_full_footprint_required_before_waiting():
    f=pulling()
    for t in (1.,2.,3.):f.step(t,observation(sample_time=t,ego_speed=0.,inside_shoulder=False))
    assert f.state=='PULLING_OVER'
    for t in (4.,5.1):f.step(t,observation(sample_time=t,ego_speed=0.,inside_shoulder=True,
                                         prearrival_stop_ready=True))
    assert f.state=='PULLING_OVER'  # stop not yet acknowledged


def test_missing_or_repeated_pass_samples_never_release():
    f=waiting()
    stopped=observation(ego_speed=0.,inside_shoulder=True,stop_observed=True,stop_accepted=True,
        distance=220.,route_identity='temporary',passed_evidence=True,sample_time=2.)
    for t in (2.,3.,4.,5.):assert f.step(t,stopped).kind=='request_stop'
    assert f.state=='WAITING_FOR_AMBULANCE'
    assert f.step(6.,replace(stopped,fresh=False)).kind=='request_stop'
    assert f.state=='ERROR'


def test_original_route_goal_alternatives_and_permissions_are_immutable():
    source=route();saved=copy.deepcopy(source);mission=Mission.capture(source)
    source['goal_pose']['position']['x']=999.
    source['segments'][1]['primitives'].clear()
    assert mission.data()==saved
    suffix=mission.remaining(2)
    assert suffix['goal']==saved['goal_pose'] and suffix['segments']==saved['segments'][1:]
    assert suffix['allow_goal_modification'] is False
    suffix['segments'].clear()
    assert len(mission.remaining(2)['segments'])==2
    returned=copy.deepcopy(saved);returned['segments']=saved['segments'][1:]
    assert mission.matches_return(returned,2)
    returned['goal_pose']['position']['z']+=1e-8
    assert not mission.matches_return(returned,2)  # no silent waypoint Z refinement
    with pytest.raises(ValueError):mission.remaining(99)


def test_mission_rejects_loops_missing_goal_and_nonfinite_geometry():
    source=route();source['segments'].append(source['segments'][0])
    with pytest.raises(ValueError):Mission.capture(source)
    for bad in ({},dict(route(),goal_pose=pose(float('nan')))):
        with pytest.raises(ValueError):Mission.capture(bad)


def limits():return dict(front=4.049,rear=1.13,length=5.179,width=2.02)


def test_28m_refuge_clearance_is_geometry_only_not_execution_validation():
    polygon=[[0,-1.4],[100,-1.4],[100,1.4],[0,1.4]]
    assert covered(pose(20.),polygon,limits(),.3)
    assert not covered(pose(20.,.2),polygon,limits(),.3)


def test_target_height_uses_native_map_not_zero_or_ego_height():
    c=dict(target=dict(x=5.,y=0.,yaw=0.))
    shoulder=dict(center=[[0.,0.],[10.,0.]],center3d=[[0.,0.,10.],[10.,0.,20.]])
    assert target_pose(c,shoulder)['position']['z']==15.
    with pytest.raises(ValueError):target_pose(c,dict(center=shoulder['center']))


def test_path_sweep_must_stay_inside_corridor_and_clear_obstacles():
    polygon=[[-10,-2],[100,-2],[100,2],[-10,2]]
    points=[dict(pose=pose(float(x)),longitudinal_velocity_mps=2.) for x in range(20)]
    assert safe_path(points,[polygon],limits(),.3,[])
    assert not safe_path(points,[polygon],limits(),.3,None)
    assert not safe_path(points,[polygon],limits(),.3,[(15.,0.,1.)])
    assert not safe_path(points[::2],[polygon],limits(),.3,[])
    altered=copy.deepcopy(points);altered[5]['pose']['position']['y']=3.
    assert not safe_path(altered,[polygon],limits(),.3,[])
    altered=copy.deepcopy(points);altered[5]['longitudinal_velocity_mps']=-1.
    assert not safe_path(altered,[polygon],limits(),.3,[])
    altered=copy.deepcopy(points);altered[5]['lateral_velocity_mps']=float('nan')
    assert not safe_path(altered,[polygon],limits(),.3,[])


def test_path_history_is_trimmed_but_actual_ego_connector_is_checked():
    points=[dict(pose=pose(x/2.),longitudinal_velocity_mps=2.) for x in range(-20,41)]
    original=copy.deepcopy(points)
    result=path_from_ego(points,pose(.1))
    assert result and result[0]['pose']==pose(.1)
    assert result[1]['pose']['position']['x']==.5
    polygon=[[-10,-2],[100,-2],[100,2],[-10,2]]
    assert safe_path(result,[polygon],limits(),.3,[])
    assert not safe_path(result,[polygon],limits(),.3,[(.2,0.,.1)])
    assert points==original


def test_path_history_adapter_never_repairs_sparse_reverse_or_remote_plans():
    dense=[dict(pose=pose(x/2.),longitudinal_velocity_mps=2.) for x in range(-20,41)]
    assert not path_from_ego(dense,pose(0.,2.))
    reverse=copy.deepcopy(dense);reverse[0]['longitudinal_velocity_mps']=-1.
    assert not path_from_ego(reverse,pose())
    sparse=path_from_ego(dense[::6],pose())
    assert sparse and not safe_path(sparse,[[[-10,-2],[100,-2],[100,2],[-10,2]]],limits(),.3,[])
    opposite=pose();opposite['orientation'].update(z=1.,w=0.)
    assert not path_from_ego(dense,opposite)
    assert not path_from_ego(dense,pose(20.1))  # endpoint is already behind ego


def test_path_history_adapter_rejects_two_indistinguishable_passes():
    points=[dict(pose=pose(float(x)),longitudinal_velocity_mps=2.)
            for x in list(range(-5,6))+list(range(-5,6))]
    assert not path_from_ego(points,pose())


def test_prearrival_stop_requires_reserved_braking_distance_and_contained_sweep():
    shoulder=[[-10,-2],[100,-2],[100,2],[-10,2]]
    points=[dict(pose=pose(x/2.),longitudinal_velocity_mps=2.) for x in range(81)]
    assert prearrival_stop_ready(points,pose(),pose(10.),shoulder,limits(),.3,[],2.,1.,1.,3.)
    # Stopping distance is 4 m; another 3 m must remain outside ARRIVED bounds.
    assert not prearrival_stop_ready(points,pose(),pose(6.9),shoulder,limits(),.3,[],2.,1.,1.,3.)
    assert not prearrival_stop_ready(points,pose(),pose(10.),shoulder,limits(),.3,[(3.,0.,.1)],2.,1.,1.,3.)
    assert not prearrival_stop_ready(points,pose(),pose(10.),shoulder,limits(),.3,None,2.,1.,1.,3.)
    curved=copy.deepcopy(points);curved[4]['pose']['position']['y']=2.
    assert not prearrival_stop_ready(curved,pose(),pose(10.),shoulder,limits(),.3,[],2.,1.,1.,3.)


def test_near_straight_native_headings_do_not_collapse_swept_polygon():
    # Recorded native BPP headings differ by 3.6e-8 rad. Buffering their hull
    # by the old sub-ULP sagitta yielded POLYGON EMPTY in the installed GEOS.
    points=[]
    for x,y,q in [
        (-56.29622657566935,17.08789767503028,
         (.005391236542826619,-.0011673201449061245,.9773375660510804,.21161487168336923)),
        (-56.75144435911546,17.294723131960538,
         (.005390761107547693,-.0011672173040643823,.9773375648767968,.2116148897859968))]:
        p=pose(x,y);p['orientation']=dict(zip(('x','y','z','w'),q))
        points.append(dict(pose=p,longitudinal_velocity_mps=3.))
    corridor=[[-100.,0.],[0.,0.],[0.,50.],[-100.,50.]]
    assert safe_path(points,[corridor],limits(),.3,[])
    assert not safe_path(points,[corridor],limits(),.3,[(-56.5,17.2,.1)])


def test_prearrival_stop_latches_through_deceleration_before_waiting():
    f=pulling()
    o=observation(sample_time=.7,ego_speed=1.,inside_shoulder=True,
                  prearrival_stop_ready=True,route_identity='temporary')
    assert f.step(.7,o).kind=='request_stop'
    assert f.prearrival_stop_requested and f.state=='PULLING_OVER'
    assert f.step(.8,replace(o,sample_time=.8,ego_speed=.5,prearrival_stop_ready=False)).kind=='request_stop'
    stopped=replace(o,sample_time=1.,ego_speed=0.,stop_observed=True,stop_accepted=True)
    f.step(1.,stopped);f.step(2.1,replace(stopped,sample_time=2.1))
    assert f.state=='WAITING_FOR_AMBULANCE'


def test_unproved_terminal_stop_and_arrived_state_never_authorize_return():
    f=pulling()
    assert f.step(.7,observation(sample_time=.7,ego_speed=0.,inside_shoulder=True,
                               route_identity='temporary')).kind=='request_stop'
    assert f.state=='ERROR' and not f.release_requested
    f=waiting()
    assert f.step(2.,observation(sample_time=2.,route_state='ARRIVED',
                                route_identity='temporary')).kind=='request_stop'
    assert f.state=='ERROR' and not f.release_requested


def test_reroute_unavailability_during_execution_is_not_planner_failure():
    f=pulling()
    f.step(.8,observation(sample_time=.8,route_identity='temporary',reroute_ready=False))
    assert f.state=='PULLING_OVER'
    f=waiting()
    o=observation(ego_speed=0.,inside_shoulder=True,stop_observed=True,stop_accepted=True,
        distance=220.,passed_evidence=True,route_identity='temporary',reroute_ready=False)
    for t in (2.,4.1,5.):assert f.step(t,replace(o,sample_time=t)).kind=='request_stop'
    assert f.state=='WAITING_FOR_AMBULANCE'


def test_restart_with_unowned_refuge_goal_cannot_replace_original_mission():
    f=NativePullOver();f.step(0.,observation())
    assert f.step(.5,observation(sample_time=.5,restoration_context_valid=False)).kind=='request_stop'
    assert f.state=='ERROR' and not f.route_attempted


def test_unknown_goal_or_unacknowledged_release_cannot_complete_return():
    f=waiting()
    o=observation(ego_speed=0.,inside_shoulder=True,stop_observed=True,stop_accepted=True,
        distance=220.,passed_evidence=True,route_identity='temporary',route_version=2)
    f.step(2.,replace(o,sample_time=2.));f.step(4.1,replace(o,sample_time=4.1))
    returned=replace(o,sample_time=4.2,rpc_state='accepted',rpc_key='1:return',
        route_identity='returned',route_version=3,continuation_ready=True)
    f.step(4.2,returned)
    assert f.state=='AWAITING_RESUME_CONFIRMATION'
    returned=replace(returned,resume_authorization=f.resume_context(returned))
    f.step(4.25,returned)
    assert f.state=='RETURNING'
    f.step(4.3,replace(returned,sample_time=4.3,stop_observed=False,
        inside_return_road=True,movement_confirmed=True))
    assert f.state=='RETURNING'  # observed motion never substitutes for own release ACK


@pytest.mark.parametrize('changes',[dict(passed_evidence=False),dict(distance=90.)])
def test_pass_loss_while_return_rpc_is_pending_never_releases_stop(changes):
    f=waiting()
    o=observation(ego_speed=0.,inside_shoulder=True,stop_observed=True,stop_accepted=True,
        distance=220.,passed_evidence=True,route_identity='temporary',route_version=2)
    f.step(2.,replace(o,sample_time=2.));f.step(4.1,replace(o,sample_time=4.1))
    result=f.step(4.2,replace(o,sample_time=4.2,rpc_state='accepted',rpc_key='1:return',
        route_identity='returned',route_version=3,continuation_ready=True,**changes))
    assert result.kind=='request_stop' and f.state=='ERROR'


def test_new_encounter_has_new_session_and_does_not_reuse_owned_route_or_mission():
    f=requested();f.state='COMPLETED';f.owned_route_id='old_return'
    assert not f.owns_maneuver
    f.step(1.,observation(sample_time=1.))
    assert f.state=='NORMAL' and f.mission is None and not f.route_attempted
    f.step(1.1,observation(sample_time=1.1))
    command=f.step(1.7,observation(sample_time=1.7))
    assert command.key=='2:pull_over' and f.state=='REQUESTING_PULL_OVER'


def return_observed():
    f=waiting()
    o=observation(ego_speed=0.,inside_shoulder=True,stop_observed=True,stop_accepted=True,
        distance=220.,passed_evidence=True,route_identity='temporary',route_version=2)
    f.step(2.,replace(o,sample_time=2.))
    f.step(4.1,replace(o,sample_time=4.1))
    o=replace(o,sample_time=4.2,rpc_state='accepted',rpc_key='1:return',
        route_identity='returned',route_version=3,continuation_ready=True)
    intent=f.step(4.2,o)
    return f,o,intent


def test_native_return_holds_for_explicit_confirmation_without_human_timeout():
    f,o,intent=return_observed()
    assert intent.kind=='request_stop' and f.state=='AWAITING_RESUME_CONFIRMATION'
    for t in (5.,10.,100.,1000.):
        assert f.step(t,replace(o,sample_time=t)).kind=='request_stop'
        assert f.state=='AWAITING_RESUME_CONFIRMATION' and not f.release_requested


def test_native_matching_authorization_releases_only_with_ready_gates():
    f,o,_=return_observed()
    authorized=replace(o,resume_authorization=f.resume_context(o))
    assert f.step(4.3,replace(authorized,continuation_ready=False)).kind=='request_stop'
    assert f.state=='AWAITING_RESUME_CONFIRMATION'
    assert f.step(4.4,authorized).kind=='release_stop' and f.state=='RETURNING'


@pytest.mark.parametrize('change', [dict(track_generation=2),dict(route_identity='unowned'),
    dict(route_version=4),dict(context_valid=False),dict(other_stop=True),
    dict(stop_unknown=True),dict(routing_unknown=True),dict(stop_pending=True),
    dict(path_verified=False),dict(trajectory_verified=False),dict(route_state='CHANGING')])
def test_native_authorization_cannot_override_changed_assumptions(change):
    f,o,_=return_observed()
    authorized=replace(o,resume_authorization=f.resume_context(o))
    assert f.step(4.3,replace(authorized,**change)).kind=='request_stop'
    assert not f.release_requested


def test_confirmation_from_previous_native_session_cannot_release():
    f,o,_=return_observed()
    old=f.resume_context(o)
    f.session+=1
    o=replace(o,rpc_key='2:return',resume_authorization=old)
    assert f.step(4.3,o).kind=='request_stop'
    assert f.state=='AWAITING_RESUME_CONFIRMATION'
    assert f.step(4.4,replace(o,resume_authorization=f.resume_context(o))).kind=='release_stop'


def test_authorization_loss_after_release_started_reasserts_stop():
    f,o,_=return_observed()
    assert f.step(4.3,replace(o,resume_authorization=f.resume_context(o))).kind=='release_stop'
    assert f.step(4.4,o).kind=='request_stop' and f.state=='ERROR'
