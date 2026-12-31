"""Pure native lifecycle, preservation and geometry tests; no ROS graph or RPC."""
import copy
from dataclasses import replace

import math
import pytest

from cuip_v2x_emergency_yield.native_mission import Mission, route_id
from cuip_v2x_emergency_yield.native_pull_over import NativeConfig, NativeInput, NativePullOver, STATES
from cuip_v2x_emergency_yield.safety_diagnostics import checks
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
    assert set(STATES)==set('NORMAL EVALUATING REQUESTING_PULL_OVER PULLING_OVER WAITING_FOR_AMBULANCE REQUESTING_RETURN AWAITING_RESUME_CONFIRMATION RETURNING COMPLETED FALLBACK_STOP ERROR RESTORING_MISSION ENGAGING RECOVERING IN_LANE_DELEGATED'.split())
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
    dict(context_valid=False),dict(distance=45.),dict(stop_pending=True),dict(other_stop=True)])
def test_unverified_unsafe_or_conflicting_candidate_uses_fallback(changes):
    f=NativePullOver();f.step(0.,observation())
    result=f.step(.5,observation(sample_time=.5,**changes))
    waits = not any(k in changes for k in ('distance','stop_pending','other_stop'))
    if waits:
        # Incomplete evidence waits for one valid cycle, at most decision_window_s.
        assert result.kind=='none' and f.state=='EVALUATING'
        assert f.step(.9,observation(sample_time=.9,**changes)).kind=='none'
        result=f.step(1.,observation(sample_time=1.,**changes))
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



@pytest.mark.parametrize('changes',[dict(candidate={}),dict(candidate_verified=False),
    dict(planner_ready=False),dict(reroute_ready=False),dict(context_valid=False)])
def test_one_incomplete_cycle_at_the_decision_does_not_force_the_fallback(changes):
    # Live 2026-11-15: preflight dropped the refuge for one cycle at the decision.
    f=NativePullOver();f.step(0.,observation())
    assert f.step(.5,observation(sample_time=.5,**changes)).kind=='none'
    assert f.state=='EVALUATING' and f.reason.startswith('awaiting a cycle with complete evidence')
    intent=f.step(.6,observation(sample_time=.6))
    assert f.state=='REQUESTING_PULL_OVER' and intent.kind=='pull_over' and f.session==1


def test_decision_window_never_outlasts_the_critical_distance():
    f=NativePullOver();f.step(0.,observation())
    f.step(.5,observation(sample_time=.5,candidate_verified=False))
    assert f.state=='EVALUATING'
    intent=f.step(.6,observation(sample_time=.6,candidate_verified=False,distance=50.))
    assert f.state=='FALLBACK_STOP' and f.reason=='ambulance critically close'
    assert intent.kind=='request_stop' and not f.route_attempted


def test_decision_window_restarts_with_a_new_confirmation():
    f=NativePullOver();f.step(0.,observation())
    f.step(.5,observation(sample_time=.5,candidate_verified=False))
    f.step(.6,observation(sample_time=.6,fresh=False))           # confirmation lost
    assert f.state=='NORMAL' and f.decision_since is None
    f.step(.7,observation(sample_time=.7))
    f.step(1.2,observation(sample_time=1.2,candidate_verified=False))
    assert f.state=='EVALUATING'                                 # a fresh window, not the old one
    assert f.step(1.7,observation(sample_time=1.7,candidate_verified=False)).kind=='request_stop'


def test_repeated_sample_times_cannot_run_out_or_extend_the_window():
    f=NativePullOver();f.step(0.,observation())
    for _ in range(20):
        f.step(.5,observation(sample_time=.5,candidate_verified=False))
    assert f.state=='EVALUATING'
    assert f.step(1.,observation(sample_time=1.,candidate_verified=False)).kind=='request_stop'


# ---- PULLING_OVER tolerates a single-cycle plan loss (2026-11-16) ----

@pytest.mark.parametrize('lost', [dict(path_verified=False), dict(trajectory_verified=False),
                                  dict(path_verified=False, trajectory_verified=False)])
def test_pulling_over_tolerates_a_plan_loss_shorter_than_the_grace(lost):
    f=pulling();grace=f.c.planner_feedback_grace_s
    command=f.step(.7,observation(sample_time=.7,route_identity='temporary',**lost))
    assert f.state=='PULLING_OVER' and command.kind!='pull_over'
    assert f.reason=='path/trajectory verification lost; within planner feedback grace'
    # Recovery restores the maneuver reason and restarts the grace.
    f.step(.7+grace/2,observation(sample_time=.8,route_identity='temporary'))
    assert f.state=='PULLING_OVER' and f.reason=='native route, behavior path and trajectory observed'
    assert f.plan_lost_since is None


@pytest.mark.parametrize('lost', [dict(path_verified=False), dict(trajectory_verified=False)])
def test_pulling_over_plan_loss_beyond_the_grace_still_falls_back(lost):
    f=pulling();grace=f.c.planner_feedback_grace_s
    f.step(.7,observation(sample_time=.7,route_identity='temporary',**lost))
    assert f.state=='PULLING_OVER'
    command=f.step(.7+grace+1e-3,observation(sample_time=.8,route_identity='temporary',**lost))
    assert f.state=='FALLBACK_STOP' and command.kind=='request_stop'
    assert f.reason.startswith('planner/path/trajectory became unavailable or invalid')


def test_plan_loss_grace_never_advances_the_maneuver():
    f=pulling()
    # While the plan is unverified, a shoulder standstill is not confirmed.
    f.step(.7,observation(sample_time=.7,route_identity='temporary',path_verified=False,
                          ego_speed=0.,inside_shoulder=True,prearrival_stop_ready=True))
    assert f.state=='PULLING_OVER' and not f.prearrival_stop_requested and f.stop_since is None


def test_critical_distance_does_not_abort_an_ongoing_pull_over():
    # 2026-11-18: the ambulance reached 50 m 2.5 m before the refuge goal; the
    # pull-over completes instead of stopping across the lane edge.
    f=pulling()
    f.step(.7,observation(sample_time=.7,route_identity='temporary',distance=40.))
    assert f.state=='PULLING_OVER'
    # Every other PULLING_OVER check still applies.
    f.step(.8,observation(sample_time=.8,route_identity='temporary',distance=40.,path_verified=False))
    f.step(1.4,observation(sample_time=.9,route_identity='temporary',distance=40.,path_verified=False))
    assert f.state=='FALLBACK_STOP' and f.reason.startswith('planner/path/trajectory became unavailable or invalid')


def test_critical_distance_still_aborts_the_approach_before_the_refuge_path():
    f=requested()
    f.step(.6,observation(sample_time=.6,rpc_key='1:pull_over',rpc_state='pending',distance=40.))
    assert f.state=='FALLBACK_STOP' and f.reason=='ambulance critically close during maneuver'


def test_plan_loss_grace_applies_only_while_pulling_over():
    f=waiting()
    f.step(2.,observation(sample_time=2.,ego_speed=0.,inside_shoulder=True,stop_observed=True,
                          stop_accepted=True,route_identity='temporary',path_verified=False))
    assert f.state=='FALLBACK_STOP'


# ---- arrival in the refuge: ARRIVED + STOP mode is the end of the pull-over (2026-11-16) ----

def arrived_input(t, **kw):
    # Live: ego 0.47 m past the refined goal, fully in the refuge; Autoware ARRIVED
    # and STOP mode; the plan ends behind the ego and readiness is not published.
    values=dict(sample_time=t,route_identity='temporary',route_state='ARRIVED',autonomous=False,
                inside_shoulder=True,at_refuge_goal=True,ego_speed=0.,path_verified=False,
                trajectory_verified=False,planner_ready=False,reroute_ready=False)
    values.update(kw)
    return observation(**values)


def arrived_waiting():
    f=pulling()
    assert f.step(.7,arrived_input(.7)).kind=='request_stop' and f.state=='PULLING_OVER'
    assert f.step(1.8,arrived_input(1.8)).kind=='request_stop' and f.state=='PULLING_OVER'
    f.step(1.9,arrived_input(1.9,stop_observed=True,stop_accepted=True))
    assert f.state=='WAITING_FOR_AMBULANCE' and f.arrived
    assert f.reason.startswith('arrived at the refuge goal')
    return f


def test_arrival_in_the_refuge_is_accepted_without_a_pre_arrival_stop():
    f=arrived_waiting()
    assert not f.prearrival_stop_requested
    # Waiting holds the stop with STOP mode, ARRIVED and no forward plan.
    assert f.step(2.,arrived_input(2.,stop_observed=True,stop_accepted=True)).kind=='request_stop'
    assert f.state=='WAITING_FOR_AMBULANCE'


def test_arrived_ego_releases_its_hold_after_the_ambulance_passed_and_completes():
    f=arrived_waiting()
    passed=dict(stop_observed=True,stop_accepted=True,passed_evidence=True,distance=160.)
    f.step(2.,arrived_input(2.,**passed))
    command=f.step(4.1,arrived_input(4.1,**passed))
    assert command.kind=='release_stop' and f.state=='COMPLETED' and f.release_requested
    assert 'restore the original mission and engage autonomous' in f.reason


@pytest.mark.parametrize('change,reason', [
    (dict(inside_shoulder=False,at_refuge_goal=False), 'arrived refuge position'),
    (dict(at_refuge_goal=False), 'arrived refuge position'),
    (dict(route_identity='other'), 'arrived refuge position'),
    (dict(ego_speed=1.), 'shoulder standstill/hold lost'),
])
def test_arrived_waiting_fails_closed_when_position_ownership_or_standstill_is_lost(change,reason):
    f=arrived_waiting()
    f.step(2.,arrived_input(2.,stop_observed=True,stop_accepted=True,**change))
    assert f.state=='ERROR' and f.reason.startswith(reason)


def test_arrived_outside_the_refuge_is_still_an_error():
    f=pulling()
    f.step(.7,arrived_input(.7,inside_shoulder=False,at_refuge_goal=False))
    assert f.state=='ERROR'


def test_at_the_goal_before_arrived_the_missing_forward_plan_is_not_a_fallback():
    f=pulling()
    at_goal=dict(route_state='SET',autonomous=True,ego_speed=.5)
    f.step(.7,arrived_input(.7,**at_goal))
    f.step(1.5,arrived_input(1.5,**at_goal))      # beyond the plan-loss grace
    assert f.state=='PULLING_OVER'


def test_autonomy_is_still_required_before_arrival():
    f=pulling()
    f.step(.7,observation(sample_time=.7,route_identity='temporary',autonomous=False))
    assert f.state=='ERROR' and f.reason.startswith('autonomous mode lost; never force reengagement')


def test_completed_after_arrival_keeps_releasing_until_the_own_hold_is_gone():
    f=arrived_waiting()
    passed=dict(stop_observed=True,stop_accepted=True,passed_evidence=True,distance=160.)
    f.step(2.,arrived_input(2.,**passed));f.step(4.1,arrived_input(4.1,**passed))
    assert f.state=='COMPLETED'
    assert f.step(4.2,arrived_input(4.2,**passed)).kind=='release_stop'
    assert f.step(4.3,arrived_input(4.3,stop_observed=False,passed_evidence=True,distance=170.)).kind=='none'


# ---- automatic resume after an arrival (auto_resume_after_pass, 2026-11-16) ----

PASSED = dict(stop_observed=True,stop_accepted=True,passed_evidence=True,distance=160.)


def resuming():
    f=arrived_waiting();f.auto_resume=True
    f.step(2.,arrived_input(2.,**PASSED))
    command=f.step(4.1,arrived_input(4.1,**PASSED))
    assert f.state=='RESTORING_MISSION' and command.kind=='clear' and command.key=='1:clear'
    return f


def restored(f):
    command=f.step(4.2,arrived_input(4.2,rpc_key='1:clear',rpc_state='accepted',route_state='UNSET',**PASSED))
    assert command.kind=='set_return' and command.key=='1:set_return' and f.state=='RESTORING_MISSION'
    command=f.step(4.3,arrived_input(4.3,rpc_key='1:set_return',rpc_state='accepted',route_state='SET',
                                     route_identity='restored',route_verified=True,**PASSED))
    assert f.state=='ENGAGING' and command.kind=='release_stop' and f.owned_route_id=='restored'
    return f


def engaged_input(t, **kw):
    values=dict(rpc_key='1:set_return',rpc_state='accepted',route_state='SET',route_identity='restored',
                route_verified=True,path_verified=True,trajectory_verified=True,autonomous_available=True,
                stop_observed=False,stop_accepted=False,passed_evidence=True,distance=170.)
    values.update(kw)
    return arrived_input(t,**values)


def test_automatic_resume_restores_the_mission_releases_engages_and_completes():
    f=restored(resuming())
    command=f.step(4.4,engaged_input(4.4))
    assert command.kind=='engage' and command.key=='1:engage' and f.state=='ENGAGING'
    assert f.step(4.5,engaged_input(4.5,rpc_key='1:engage',autonomous=True)).kind=='none'
    f.step(6.,engaged_input(6.,rpc_key='1:engage',autonomous=True,ego_speed=2.,
                            inside_shoulder=False,at_refuge_goal=False,
                            movement_confirmed=True,inside_return_road=True))
    assert f.state=='COMPLETED' and f.reason.startswith('automatic resume: departed')


def test_without_auto_resume_the_operator_completes_as_before():
    f=arrived_waiting()
    f.step(2.,arrived_input(2.,**PASSED))
    assert f.step(4.1,arrived_input(4.1,**PASSED)).kind=='release_stop' and f.state=='COMPLETED'


def test_engage_waits_for_a_verified_return_plan_and_autonomous_availability():
    f=restored(resuming())
    for missing in (dict(path_verified=False),dict(trajectory_verified=False),dict(autonomous_available=False)):
        assert f.step(4.4,engaged_input(4.4,**missing)).kind=='none' and f.state=='ENGAGING'
    f.step(4.3+f.c.planning_timeout_s+.1,engaged_input(9.5,path_verified=False))
    assert f.state=='ERROR' and 'return plan or autonomous mode not available' in f.reason


@pytest.mark.parametrize('step,change,reason', [
    ('clear', dict(rpc_key='1:clear',rpc_state='rejected'), 'automatic resume clear rejected'),
    ('clear', dict(distance=140.), 'ambulance back inside the yield radius'),
    ('clear', dict(ego_speed=1.), 'standstill/hold lost'),
    ('clear', dict(other_stop=True), 'stop or routing outcome unknown/conflicting'),
    ('engage', dict(route_identity='other'), 'restored original mission lost'),
    ('engage', dict(route_verified=False), 'restored original mission lost'),
])
def test_automatic_resume_fails_closed(step,change,reason):
    f=resuming()
    if step=='clear':
        f.step(4.2,arrived_input(4.2,**dict(PASSED,**change)))
    else:
        restored(f);f.step(4.4,engaged_input(4.4,**change))
    assert f.state=='ERROR' and f.reason.startswith(reason)


def test_restoration_not_observed_in_time_is_an_error():
    f=resuming()
    f.step(4.1+f.c.planning_timeout_s+.1,arrived_input(9.3,**PASSED))
    assert f.state=='ERROR' and 'mission restoration not observed in time' in f.reason


# ---- no re-trigger by the completed encounter's ambulance (2026-11-17/18) ----

def completed():
    f=restored(resuming())
    f.step(4.4,engaged_input(4.4))
    f.step(4.5,engaged_input(4.5,rpc_key='1:engage',autonomous=True))
    f.step(6.,engaged_input(6.,rpc_key='1:engage',autonomous=True,ego_speed=2.,inside_shoulder=False,
                            at_refuge_goal=False,movement_confirmed=True,inside_return_road=True))
    assert f.state=='COMPLETED'
    return f


@pytest.mark.parametrize('rate,generation,restarts', [
    (0., 0, False),            # passed ambulance stopped ahead; ego approaching it: no new yield
    (2., 0, False),            # moving away
    (-.4, 0, False),           # closing slower than the threshold (ego's own creep)
    (-3., 0, True),            # the same ambulance closing again: yield again
    (math.nan, 0, True),       # unknown motion: conservative
    (0., 1, True),             # a new SRM acquisition: yield again
])
def test_completed_encounter_retriggers_only_for_an_approaching_or_new_ambulance(rate,generation,restarts):
    f=completed()
    command=f.step(7.,observation(sample_time=7.,distance=140.,opening_rate_mps=rate,track_generation=generation,
                                 route_identity='restored'))
    assert command.kind=='none'
    assert (f.state=='NORMAL') is restarts
    if not restarts:
        assert f.state=='COMPLETED' and 'not approaching' in f.reason


# ---- automatic resume from an in-lane fallback after a route attempt (2026-11-18) ----

CLEAR = dict(distance=160.,stop_observed=True,stop_accepted=True,ego_speed=0.,return_anchor_id=1,
             route_identity='temporary')


def fallen_back(auto=True,dwell=.3):
    """In-lane fallback after a pull-over request. ``dwell`` shortens the
    standstill dwell before the restoration clear so the timeline below fits
    (the default 2 s dwell has its own tests)."""
    f=requested();f.auto_resume=auto
    f.c=replace(f.c,fallback_restore_standstill_s=dwell)
    f.step(.6,observation(sample_time=.6,rpc_key='1:pull_over',rpc_state='pending',distance=40.))
    assert f.state=='FALLBACK_STOP' and f.route_attempted
    return f


def dwell(f,**obs):
    """Standstill under the own accepted stop starts the dwell (t=0.7)."""
    command=f.step(.7,observation(sample_time=.7,**dict(dict(HELD,distance=40.),**obs)))
    assert command.kind=='request_stop' and f.fallback_restore is None


HELD = dict(stop_observed=True,stop_accepted=True,ego_speed=0.,return_anchor_id=1,route_identity='temporary')


def fallback_restored(f, distance=40.):
    """Fallback after a pull-over request: the original mission is put back at
    standstill under the own stop (clear, then set_return), with the ambulance
    still close (2026-12-03: change_route is refused while the Goal Planner of
    the pull-over route is active)."""
    dwell(f,distance=distance)
    command=f.step(1.,observation(sample_time=1.,**dict(HELD,distance=distance)))
    assert f.state=='FALLBACK_STOP' and command.kind=='clear' and command.key=='1:clear'
    assert f.fallback_restore=='clear' and f.inlane_resume and f.return_anchor==1
    command=f.step(1.1,observation(sample_time=1.1,**dict(HELD,distance=distance,rpc_key='1:clear',
                                                          rpc_state='accepted',route_state='UNSET')))
    assert command.kind=='set_return' and command.key=='1:set_return' and f.fallback_restore=='set'
    command=f.step(1.2,observation(sample_time=1.2,**dict(HELD,distance=distance,rpc_key='1:set_return',
                                                          rpc_state='accepted',route_identity='restored')))
    assert command.kind=='request_stop' and f.fallback_restore=='done' and f.owned_route_id=='restored'
    assert f.state=='FALLBACK_STOP' and 'holding as an in-lane stop' in f.reason
    return f


RESTORED = dict(CLEAR,route_identity='restored',rpc_key='1:set_return',rpc_state='accepted')


def test_in_lane_fallback_restores_the_mission_then_resumes_automatically():
    f=fallback_restored(fallen_back())
    # Ambulance outside the radius: confirmed for passed_confirmation_s first.
    assert f.step(2.,observation(sample_time=2.,**RESTORED)).kind=='request_stop' and f.state=='FALLBACK_STOP'
    command=f.step(4.1,observation(sample_time=4.1,**RESTORED))
    # No reroute: the restored route is released in place. Still AUTONOMOUS:
    # the hold stays until the plan on the restored route is verified.
    assert f.state=='ENGAGING' and command.kind=='request_stop'
    assert f.step(4.2,observation(sample_time=4.2,**dict(RESTORED,path_verified=False))).kind=='request_stop'
    assert f.step(4.3,observation(sample_time=4.3,**RESTORED)).kind=='release_stop'
    assert f.step(4.4,observation(sample_time=4.4,**dict(RESTORED,stop_observed=False))).kind=='none'
    f.step(7.,observation(sample_time=7.,**dict(RESTORED,stop_observed=False,ego_speed=3.,
                                               movement_confirmed=True,inside_return_road=True)))
    assert f.state=='COMPLETED' and 'in-lane stop' in f.reason


@pytest.mark.parametrize('change', [dict(ego_speed=1.), dict(stop_observed=False), dict(stop_accepted=False),
                                    dict(return_anchor_id=None), dict(stop_pending=True), dict(routing_pending=True),
                                    dict(other_stop=True), dict(context_valid=False), dict(route_state='ARRIVED')])
def test_fallback_restoration_starts_only_at_standstill_under_the_own_hold(change):
    f=fallen_back()
    f.step(.7,observation(sample_time=.7,**dict(HELD,distance=40.,**change)))
    command=f.step(1.,observation(sample_time=1.,**dict(HELD,distance=40.,**change)))
    assert command.kind=='request_stop' and f.fallback_restore is None and f.state=='FALLBACK_STOP'


@pytest.mark.parametrize('step,obs,why', [
    # Refused with the route no longer SET: not a no-op refusal, no retry.
    ('clear', dict(rpc_key='1:clear',rpc_state='rejected'), 'clear rejected'),
    ('clear', dict(rpc_key='1:clear',rpc_state='unknown'), 'clear unknown'),
    ('set', dict(rpc_key='1:set_return',rpc_state='rejected'), 'set_return rejected'),
    ('clear', dict(ego_speed=1.), 'standstill/hold lost'),
    ('set', dict(stop_observed=False), 'standstill/hold lost'),
    ('set', dict(routing_unknown=True), 'outcome unknown'),
])
def test_fallback_restoration_failures_are_errors(step,obs,why):
    f=fallen_back()
    dwell(f)
    f.step(1.,observation(sample_time=1.,**dict(HELD,distance=40.)))
    if step=='set':
        f.step(1.1,observation(sample_time=1.1,**dict(HELD,distance=40.,rpc_key='1:clear',
                                                      rpc_state='accepted',route_state='UNSET')))
        assert f.fallback_restore=='set'
    f.step(1.2,observation(sample_time=1.2,**dict(HELD,distance=40.,route_state='UNSET',**obs)))
    assert f.state=='ERROR' and why in f.reason


def test_fallback_restoration_times_out_into_error():
    f=fallen_back()
    dwell(f)
    f.step(1.,observation(sample_time=1.,**dict(HELD,distance=40.)))
    f.step(1.+f.c.planning_timeout_s+.1,observation(sample_time=7.,**dict(HELD,distance=40.)))
    assert f.state=='ERROR' and 'not observed in time' in f.reason


def test_fallback_restoration_rejects_an_unverified_route():
    f=fallen_back()
    dwell(f)
    f.step(1.,observation(sample_time=1.,**dict(HELD,distance=40.)))
    f.step(1.1,observation(sample_time=1.1,**dict(HELD,distance=40.,rpc_key='1:clear',rpc_state='accepted',
                                                  route_state='UNSET')))
    command=f.step(1.2,observation(sample_time=1.2,**dict(HELD,distance=40.,rpc_key='1:set_return',
                                   rpc_state='accepted',route_identity='other',route_verified=False)))
    assert command.kind=='request_stop' and f.fallback_restore=='set'      # never adopted


@pytest.mark.parametrize('change', [dict(distance=140.), dict(stop_observed=False), dict(ego_speed=1.),
                                    dict(route_state='ARRIVED'), dict(fresh=False)])
def test_restored_fallback_holds_until_every_resume_condition_holds(change):
    f=fallback_restored(fallen_back())
    f.step(2.,observation(sample_time=2.,**dict(RESTORED,**change)))
    f.step(4.1,observation(sample_time=4.1,**dict(RESTORED,**change)))
    assert f.state=='FALLBACK_STOP'


def test_restored_fallback_release_needs_the_restored_route():
    f=fallback_restored(fallen_back())
    f.step(2.,observation(sample_time=2.,**RESTORED))
    f.step(4.1,observation(sample_time=4.1,**dict(RESTORED,route_identity='someone_else')))
    assert f.state=='ERROR' and 'restored original mission lost' in f.reason


def test_in_lane_fallback_without_auto_resume_restores_and_keeps_the_hold():
    f=fallback_restored(fallen_back(auto=False))
    f.step(2.,observation(sample_time=2.,**RESTORED))
    assert f.step(4.1,observation(sample_time=4.1,**RESTORED)).kind=='request_stop' and f.state=='FALLBACK_STOP'


def test_in_lane_resume_fails_closed_when_the_ambulance_returns():
    f=fallback_restored(fallen_back())
    f.step(2.,observation(sample_time=2.,**RESTORED));f.step(4.1,observation(sample_time=4.1,**RESTORED))
    assert f.state=='ENGAGING'
    f.step(4.2,observation(sample_time=4.2,**dict(RESTORED,distance=120.)))
    assert f.state=='ERROR' and 'back inside the yield radius' in f.reason


def test_fallback_restoration_waits_for_the_adapi_stop_check():
    """2026-12-03 sim: a clear sent on the first standstill sample was refused
    ("The route cannot be cleared while it is in use"; ADAPI needs 1 s stopped)."""
    f=fallen_back(dwell=2.)
    assert f.c.fallback_restore_standstill_s==NativeConfig().fallback_restore_standstill_s==2.
    for t in (1.,2.,2.9):
        assert f.step(t,observation(sample_time=t,**dict(HELD,distance=40.))).kind=='request_stop'
        assert f.fallback_restore is None
    assert 'confirming standstill' in f.reason
    command=f.step(3.,observation(sample_time=3.,**dict(HELD,distance=40.)))
    assert command.kind=='clear' and command.key=='1:clear'


def test_motion_restarts_the_standstill_dwell():
    f=fallen_back(dwell=2.)
    f.step(1.,observation(sample_time=1.,**dict(HELD,distance=40.)))
    f.step(2.5,observation(sample_time=2.5,**dict(HELD,distance=40.,ego_speed=.5)))
    assert f.step(3.,observation(sample_time=3.,**dict(HELD,distance=40.))).kind=='request_stop'
    assert f.step(4.9,observation(sample_time=4.9,**dict(HELD,distance=40.))).kind=='request_stop'
    assert f.step(5.,observation(sample_time=5.,**dict(HELD,distance=40.))).kind=='clear'


def test_refused_clear_is_retried_after_a_fresh_dwell_then_restores():
    f=fallen_back()
    dwell(f)
    assert f.step(1.,observation(sample_time=1.,**dict(HELD,distance=40.))).key=='1:clear'
    # Refused, route unchanged (still SET): no ERROR, wait for a new dwell.
    command=f.step(1.1,observation(sample_time=1.1,**dict(HELD,distance=40.,rpc_key='1:clear',rpc_state='rejected')))
    assert command.kind=='request_stop' and f.state=='FALLBACK_STOP' and f.fallback_restore is None
    assert 'attempt 1 of 3' in f.reason
    f.step(1.2,observation(sample_time=1.2,**dict(HELD,distance=40.,rpc_key='1:clear',rpc_state='rejected')))
    command=f.step(1.5,observation(sample_time=1.5,**dict(HELD,distance=40.,rpc_key='1:clear',rpc_state='rejected')))
    assert command.kind=='clear' and command.key=='1:clear#2'      # new ledger key
    command=f.step(1.6,observation(sample_time=1.6,**dict(HELD,distance=40.,rpc_key='1:clear#2',
                                                          rpc_state='accepted',route_state='UNSET')))
    assert command.kind=='set_return' and f.fallback_restore=='set'
    command=f.step(1.7,observation(sample_time=1.7,**dict(HELD,distance=40.,rpc_key='1:set_return',
                                                          rpc_state='accepted',route_identity='restored')))
    assert f.fallback_restore=='done' and f.state=='FALLBACK_STOP'


def test_clear_refused_on_every_attempt_ends_in_error():
    f=fallen_back()
    dwell(f)
    t=1.
    for attempt in range(1,f.c.fallback_restore_clear_attempts+1):
        command=f.step(t,observation(sample_time=t,**dict(HELD,distance=40.)))
        if command.kind!='clear':
            t+=.3;command=f.step(t,observation(sample_time=t,**dict(HELD,distance=40.)))
        assert command.kind=='clear'
        t+=.1;f.step(t,observation(sample_time=t,**dict(HELD,distance=40.,rpc_key=command.key,rpc_state='rejected')))
        t+=.1
    assert f.state=='ERROR' and 'clear rejected' in f.reason and f.fallback_clear_attempts==3


def test_unknown_clear_outcome_is_not_retried():
    f=fallen_back()
    dwell(f)
    f.step(1.,observation(sample_time=1.,**dict(HELD,distance=40.)))
    f.step(1.1,observation(sample_time=1.1,**dict(HELD,distance=40.,rpc_key='1:clear',rpc_state='unknown')))
    assert f.state=='ERROR' and 'clear unknown' in f.reason


def test_clear_attempts_must_be_whole():
    with pytest.raises(ValueError):
        NativeConfig(fallback_restore_clear_attempts=2.5)


def failed_in_refuge():
    """ERROR while parked in the refuge on the owned temporary route."""
    f=waiting()
    f.fail('autonomous mode lost; never force reengagement',2.,True)
    assert f.state=='ERROR'
    return f


def held(**kw):
    values=dict(ego_fresh=True,ego_speed=0.,stop_observed=True,stop_accepted=True,distance=300.,
                route_identity='temporary',route_version=2,inside_shoulder=True,autonomous=False)
    values.update(kw)
    return observation(**values)


def test_operator_recovery_from_refuge_restores_mission_releases_and_engages():
    f=failed_in_refuge()
    accepted,message=f.begin_recovery(held(),3.)
    assert accepted and f.state=='RECOVERING' and f.recover_step=='clear', message
    assert f.recover_anchor==2                                   # road beside the refuge
    command=f.step(3.1,held(sample_time=3.1))
    assert command.kind=='clear' and command.key==f'{f.session}:clear'
    command=f.step(3.2,held(sample_time=3.2,route_state='UNSET',rpc_key=f'{f.session}:clear',rpc_state='accepted'))
    assert command.kind=='set_return' and f.recover_step=='set'
    command=f.step(3.3,held(sample_time=3.3,route_identity='restored',route_version=3,
                            rpc_key=f'{f.session}:set_return',rpc_state='accepted',route_verified=True))
    assert command.kind=='request_stop' and f.recover_step=='release'
    restored=dict(route_identity='restored',route_version=3,route_verified=True)
    assert f.step(3.4,held(sample_time=3.4,**restored)).kind=='release_stop'   # STOP mode holds the ego
    command=f.step(3.5,held(sample_time=3.5,stop_observed=False,autonomous_available=True,**restored))
    assert command.kind=='none' and f.recover_step=='engage'
    command=f.step(3.6,held(sample_time=3.6,stop_observed=False,autonomous_available=True,**restored))
    assert command.kind=='engage'
    f.step(3.7,held(sample_time=3.7,stop_observed=False,autonomous=True,**restored))
    assert f.state=='NORMAL' and f.mission is None and not f.route_attempted


def test_operator_recovery_in_lane_releases_only_after_a_valid_trajectory():
    f=NativePullOver()
    f.fail('stale SRM/localization or changed projection/map/acquisition',1.,True)
    o=held(route_identity=route_id(route()),autonomous=True,inside_shoulder=False,fresh=False,
           distance=math.inf,trajectory_verified=False)
    accepted,_=f.begin_recovery(o,2.)
    assert accepted and f.recover_step=='release' and f.mission is not None    # current route captured
    assert f.step(2.1,o).kind=='request_stop'                                     # no trajectory yet
    assert f.step(2.2,replace(o,trajectory_verified=True)).kind=='release_stop'
    f.step(2.3,replace(o,trajectory_verified=True,stop_observed=False))
    assert f.state=='NORMAL'


@pytest.mark.parametrize('change,why',[
    (dict(ego_fresh=False),'localization'),
    (dict(fresh=True,distance=100.),'yield radius'),
    (dict(ego_speed=1.),'standstill'),
    (dict(autonomous=True,stop_observed=False),'hold'),
    (dict(routing_unknown=True),'pending or unknown'),
    (dict(other_stop=True),'another stop source'),
])
def test_operator_recovery_refused_when_unsafe(change,why):
    f=failed_in_refuge()
    accepted,message=f.begin_recovery(held(**change),3.)
    assert not accepted and why in message and f.state=='ERROR'


def test_operator_recovery_refused_without_a_known_original_mission():
    f=NativePullOver()
    f.fail('existing refuge destination has no preserved original mission; operator recovery required',1.,True)
    accepted,message=f.begin_recovery(held(restoration_context_valid=False),2.)
    assert not accepted and 'original mission unknown' in message
    accepted,_=NativePullOver().begin_recovery(held(),2.)
    assert not accepted                                     # NORMAL: nothing to clear


def test_operator_recovery_aborts_to_error_when_the_ambulance_returns():
    f=failed_in_refuge()
    assert f.begin_recovery(held(),3.)[0]
    f.step(3.1,held(sample_time=3.1,fresh=True,distance=90.))
    assert f.state=='ERROR' and 'ambulance inside the yield radius' in f.reason


def test_original_goal_orientation_survives_autoware_float32_round_trip():
    from cuip_v2x_emergency_yield.native_mission import same_goal
    original=pose(400.)
    original['orientation'].update(z=.9777230185469196, w=.20989899601832035)
    returned=copy.deepcopy(original)
    returned['orientation'].update(z=.9777230326708072, w=.2098989929861837)
    assert same_goal(returned, original)
    # A coordinate change is still a changed destination, at any precision.
    returned['position']['z'] += 1e-8
    assert not same_goal(returned, original)
    returned=copy.deepcopy(original)
    returned['orientation'].update(z=math.sin(1.35),w=math.cos(1.35))
    assert not same_goal(returned, original)


def test_path_clearance_is_measured_and_gated_only_when_asked():
    # Vehicle team decision 2026-12-30 (vehicle_hil_pullover): the planned pull-in path's corridor clearance is
    # measured for information (corridor_gate=False); occupancy, velocity and gaps still gate.
    polygon=[[-10,-2],[100,-2],[100,2],[-10,2]]   # width 4 m, body 2.02 m -> 0.99 m each side
    points=[dict(pose=pose(float(x)),longitudinal_velocity_mps=2.) for x in range(20)]
    measured={}
    assert safe_path(points,[polygon],limits(),.3,[],clearance=measured)
    assert abs(measured['min_m']-.99)<.01
    near=copy.deepcopy(points)
    for pt in near:pt['pose']['position']['y']=.85   # left side 0.14 m: inside, under 0.30 m
    assert not safe_path(near,[polygon],limits(),.3,[])
    diag=checks(9)
    info={}
    assert safe_path(near,[polygon],limits(),.3,[],diagnostics=diag,corridor_gate=False,clearance=info)
    assert abs(info['min_m']-.14)<.02
    assert diag['swept_body']['status']=='OK' and diag['swept_body']['evidence']['corridor_gate'] is False
    assert 'corridor_exceeded' in diag['swept_body']['evidence']
    out=copy.deepcopy(points)
    for pt in out:pt['pose']['position']['y']=1.2   # 0.21 m outside
    info={}
    assert safe_path(out,[polygon],limits(),.3,[],corridor_gate=False,clearance=info)
    assert info['min_m']<-.15
    # Everything else still gates.
    assert not safe_path(near,[polygon],limits(),.3,[(15.,0.,1.)],corridor_gate=False)
    assert not safe_path(near,[polygon],limits(),.3,None,corridor_gate=False)
    assert not safe_path(near[::2],[polygon],limits(),.3,[],corridor_gate=False)
    # A reverse manoeuvre is never accepted, gate or not (decision 2026-12-30, second).
    reverse=copy.deepcopy(near)
    reverse[5]['longitudinal_velocity_mps']=-.5
    assert not safe_path(reverse,[polygon],limits(),.3,[],corridor_gate=False)


def test_pull_in_path_clearance_gate_defaults_on():
    from cuip_v2x_emergency_yield.native_bridge import DEFAULTS
    assert DEFAULTS['native_pull_over.pull_in_path_clearance_gate'] is True
    assert DEFAULTS['native_pull_over.return_path_clearance_gate'] is True
    assert DEFAULTS['native_pull_over.return_goal_tail_reach_m'] == 0.
    assert DEFAULTS['native_pull_over.return_trajectory_clearance_m'] == 0.   # 0.29 m only in vehicle_hil_pullover


def test_clearance_counts_a_corridor_corner_poking_into_the_sweep():
    # Map v3 (2026-12-30): where the shoulder ends, a concave corridor corner reaches into the side of the swept
    # body; every vertex of the outside sliver lies on the corridor edge, which used to report the full margin.
    # Corridor: lane y 0..4 for x >= 10, plus a shoulder y -4..4 for x < 10 -> corner (10, 0).
    polygon=[[-10,-4],[10,-4],[10,0],[100,0],[100,4],[-10,4]]
    pts=[dict(pose=pose(float(x)),longitudinal_velocity_mps=2.) for x in range(30)]
    for pt in pts:pt['pose']['position']['y']=1.29   # body right side at 1.29-1.01 = 0.28 m above y 0
    info={}
    assert safe_path(pts,[polygon],limits(),.3,[],corridor_gate=False,clearance=info)
    assert abs(info['min_m']-.28)<.005, info
    assert not safe_path(pts,[polygon],limits(),.3,[])
    assert safe_path(pts,[polygon],limits(),.27,[])
