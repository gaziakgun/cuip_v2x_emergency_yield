"""Run the real node methods with a fully mocked ROS boundary: no DDS or RPC."""
from types import SimpleNamespace as NS
import builtins
import json

import pytest
from rclpy.node import Node
from builtin_interfaces.msg import Time
from autoware_map_msgs.msg import MapProjectorInfo
from nav_msgs.msg import Odometry
from autoware_planning_msgs.msg import LaneletRoute, LaneletSegment, LaneletPrimitive
from autoware_adapi_v1_msgs.msg import OperationModeState, RouteState
from tier4_control_msgs.msg import IsStopped

from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
from cuip_v2x_emergency_yield.native_pull_over import Intent
from cuip_v2x_emergency_yield.routing_adapter import Outcome


class Client:
    def __init__(self):self.requests=[]
    def service_is_ready(self):return True
    def call_async(self,request):
        self.requests.append(request)
        raise AssertionError('no command permitted in a node dry-run test')


@pytest.fixture
def boundary(monkeypatch):
    overrides={};clients={};publications={};clock=[1.];publisher_count=[1]
    monkeypatch.setattr(Node,'__init__',lambda self,*a,**kw:None)
    monkeypatch.setattr(Node,'declare_parameter',lambda self,key,value:NS(value=overrides.get(key,value)))
    def client(self,cls,name):
        value=Client();clients[name]=value;return value
    monkeypatch.setattr(Node,'create_client',client)
    monkeypatch.setattr(Node,'create_subscription',lambda *a,**kw:NS())
    monkeypatch.setattr(Node,'create_service',lambda *a,**kw:NS())
    monkeypatch.setattr(Node,'create_timer',lambda *a,**kw:NS())
    def publisher(self,cls,name,qos):
        publications[name]=[]
        return NS(publish=publications[name].append)
    monkeypatch.setattr(Node,'create_publisher',publisher)
    monkeypatch.setattr(Node,'get_logger',lambda *a:NS(info=lambda *a:None))
    monkeypatch.setattr(Node,'get_clock',lambda *a:NS(now=lambda:NS(
        nanoseconds=int(clock[0]*1e9),to_msg=lambda:Time(sec=int(clock[0]),nanosec=int(clock[0]%1*1e9)))))
    monkeypatch.setattr(Node,'count_publishers',lambda *a:publisher_count[0])
    from rclpy.qos import QoSProfile, DurabilityPolicy
    monkeypatch.setattr(Node, 'get_publishers_info_by_topic', lambda self, topic: [
        NS(endpoint_gid=[i+1], qos_profile=QoSProfile(depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)) for i in range(publisher_count[0])])
    return NS(overrides=overrides,clients=clients,pubs=publications,clock=clock,publisher_count=publisher_count)


def feed(node,boundary,now,*,ego_x=100.,ambulance_x=None,ambulance_y=0.):
    boundary.clock[0]=now
    info=MapProjectorInfo(projector_type='TransverseMercator',vertical_datum='WGS84',scale_factor=1.)
    info.map_origin.latitude=35.;info.map_origin.longitude=-85.
    node.on_info(info)
    if ambulance_x is not None:
        node.projection.forward=lambda lat,lon:(ambulance_x,ambulance_y)
    route=LaneletRoute();route.header.frame_id='map';route.goal_pose.orientation.w=1.
    route.goal_pose.position.x=390.;route.uuid.uuid[0]=1
    section=LaneletSegment();p=LaneletPrimitive(id=1,primitive_type='lane')
    section.preferred_primitive=p;section.primitives=[p];route.segments=[section]
    node.on_route(route)
    node.on_mode(OperationModeState(mode=OperationModeState.AUTONOMOUS,is_autoware_control_enabled=True))
    node.on_route_state(RouteState(state=RouteState.SET))
    node.on_stop(IsStopped())
    ego=Odometry();ego.header.frame_id='map';ego.header.stamp=node.get_clock().now().to_msg()
    ego.child_frame_id='base_link';ego.pose.pose.position.x=ego_x;ego.pose.pose.orientation.w=1.
    node.on_ego(ego)
    from std_msgs.msg import String
    # At the projector origin in either supported projection mode.
    payload=dict(intersection='fixture',vehicle_type='emergency',lat=35.,lon=-85.,
        request_type='preemptionRequest',srm={'value':['SignalRequestMessage',{
        'requestor':{'id':['stationID',19]},'requests':[{'request':{'inBoundLane':['lane',159],'signalGroup':2}}]}]})
    node.on_srm(String(data=json.dumps(payload)))
    node.tick()


@pytest.mark.parametrize('mode',['carla_gnss','autoware_map'])
@pytest.mark.parametrize('execute,dry_run',[(True,True),(False,False),(False,True)])
def test_real_node_dry_run_or_execute_false_never_commands_and_never_imports_carla(boundary,monkeypatch,mode,execute,dry_run):
    original=builtins.__import__
    def guarded(name,*a,**kw):
        if name=='carla':raise AssertionError('production coordinator must be CARLA independent')
        return original(name,*a,**kw)
    monkeypatch.setattr(builtins,'__import__',guarded)
    boundary.overrides.update({'native_pull_over.enabled':True,'native_pull_over.dry_run':dry_run,
        'native_pull_over.route_actions_enabled':True,'execute_actions':execute,'projection_mode':mode})
    node=EmergencyYieldNode()
    for t in (1.,1.6,1.7):feed(node,boundary,t)
    assert node.native.policy.state=='FALLBACK_STOP'
    assert not any(client.requests for client in boundary.clients.values())
    result=json.loads(boundary.pubs['/v2x/emergency_yield/status'][-1].data)
    assert result['state']=='FALLBACK_STOP' and not result['native_pull_over']['execution_authorized']
    assert not result['planning_available']


def test_default_native_extension_is_disabled_and_legacy_state_retained(boundary):
    node=EmergencyYieldNode()
    assert node.p['execute_actions'] is False
    assert node.p['native_pull_over.dry_run'] is True
    assert node.native is None
    assert not any('/api/routing' in name for name in boundary.clients)
    feed(node,boundary,1.);feed(node,boundary,1.6)
    assert node.policy.state=='STOPPING'
    assert not any(client.requests for client in boundary.clients.values())


def test_unmatched_fresh_srm_reaches_screening_without_native_authorization(boundary):
    from std_msgs.msg import String
    from autoware_perception_msgs.msg import PredictedObjects
    from test_shoulder_search import adjacent_snapshot, lane, limits
    boundary.overrides['native_pull_over.enabled'] = True
    node = EmergencyYieldNode()
    source = adjacent_snapshot()
    source['lanes']['1'] = lane(-500, 200, 0, [2], [10])
    source['lanes']['1']['adjacent'] = [3]
    source['lanes']['3'] = lane(-500, 200, 3.5)
    source['lanes']['3']['adjacent'] = [1]
    node.on_active_map(String(data=json.dumps(source)))
    node.shoulder_limits = limits()
    for now in (1., 1.2, 1.4, 1.6):
        objects = PredictedObjects()
        objects.header.frame_id = 'map'
        objects.header.stamp = Time(sec=int(now), nanosec=int(now%1*1e9))
        node.on_objects(objects)
        feed(node, boundary, now, ego_x=0., ambulance_x=-450.+5.*(now-1.), ambulance_y=1.75)
    node.ego.twist.twist.linear.x = 3.
    node.tick()
    result = json.loads(boundary.pubs['/v2x/emergency_yield/status'][-1].data)
    track = node.tracker.estimate(boundary.clock[0])
    assert node.shoulder_search.geometry.match(track.x, track.y, 0.) is None
    assert result['relative_motion']['approaching_from_behind']
    assert result['selected_shoulder_candidate'] is not None, [
        r['rejection_reasons'] for r in result['shoulder_search']['candidates']]
    assert result['selected_shoulder_candidate']['lanelet_id'] == 10
    assert result['execute_actions'] is False and node.p['native_pull_over.dry_run'] is True
    assert not result['native_pull_over']['execution_authorized']
    assert not result['planning_available']
    assert not any(client.requests for client in boundary.clients.values())


@pytest.mark.parametrize('stale_srm',[False,True])
def test_stationary_geometry_status_never_bypasses_native_validation(boundary,stale_srm):
    import time
    from std_msgs.msg import String
    from autoware_perception_msgs.msg import PredictedObjects
    from test_shoulder_search import snapshot,limits
    boundary.overrides.update({'native_pull_over.enabled':True,
                              'native_pull_over.dry_run':True,'execute_actions':False})
    node=EmergencyYieldNode()
    node.on_active_map(String(data=json.dumps(snapshot())))
    node.shoulder_limits=limits()
    for now in (1.,1.2,1.4,1.6):
        objects=PredictedObjects();objects.header.frame_id='map'
        objects.header.stamp=Time(sec=int(now),nanosec=int(now%1*1e9))
        node.on_objects(objects)
        feed(node,boundary,now,ego_x=0.,ambulance_x=-125.)
    if stale_srm:
        node.srm_receipt=time.monotonic()-node.p['srm_timeout_s']-1.
        node.tick()
    result=json.loads(boundary.pubs['/v2x/emergency_yield/status'][-1].data)
    screening=result['shoulder_search']
    assert screening['geometry_evaluated'] is (not stale_srm)
    assert screening['geometry_suitable'] is (not stale_srm)
    assert (screening['geometry_target'] is None) is stale_srm
    assert result['selected_shoulder_candidate'] is None
    assert not result['relative_motion'].get('reliable',False)
    assert not result['native_pull_over']['candidate_verified']
    assert not result['native_pull_over']['execution_authorized']
    assert result['planning_blocker'] in ('no_runtime_safe_shoulder_candidate',
                                        'fresh_ambulance_localization_and_route_required')
    assert not any(client.requests for client in boundary.clients.values())


def test_duplicate_coordinators_inhibit_new_stop_actions(boundary):
    boundary.overrides.update({'native_pull_over.enabled':True,'native_pull_over.dry_run':False})
    boundary.publisher_count[0]=2
    node=EmergencyYieldNode()
    for t in (1.,1.6,1.7):feed(node,boundary,t)
    assert not any(client.requests for client in boundary.clients.values())


def test_prepare_reset_does_not_authorize_release_after_unknown_route_outcome(boundary):
    from std_srvs.srv import Trigger
    boundary.overrides.update({'native_pull_over.enabled':True})
    node=EmergencyYieldNode()
    node.native.router.ledger['unknown']=Outcome('unknown','pull_over','unknown',0.)
    response=node.prepare_reset(Trigger.Request(),Trigger.Response())
    assert node.actions_inhibited and not response.success
    assert not any(client.requests for client in boundary.clients.values())


def test_validated_mock_native_intent_still_cannot_send_in_real_node_dry_run(boundary):
    from rosidl_runtime_py.convert import message_to_ordereddict
    from cuip_v2x_emergency_yield.native_pull_over import NativeInput, NativePullOver
    from cuip_v2x_emergency_yield.native_mission import route_id
    boundary.overrides.update({'native_pull_over.enabled':True,'native_pull_over.dry_run':True,
                              'native_pull_over.route_actions_enabled':True})
    node=EmergencyYieldNode();feed(node,boundary,1.)
    node.native.policy=NativePullOver()
    original=message_to_ordereddict(node.route)
    candidate=dict(lanelet_id=70,road_lanelet_id=1,target=dict(x=150.,y=-4.,yaw=0.),
        goal_pose=dict(position=dict(x=150.,y=-4.,z=2.),orientation=dict(x=0.,y=0.,z=0.,w=1.)))
    def observe(now,base):
        return NativeInput(fresh=True,autonomous=True,context_valid=True,planner_ready=True,
            reroute_ready=True,candidate=candidate,candidate_verified=True,route=original,
            route_identity=route_id(original),route_version=1,route_state='SET',
            distance=140.,sample_time=now,ego_speed=3.)
    node.native.make_input=observe
    feed(node,boundary,1.1);feed(node,boundary,1.7)
    assert node.native.policy.state=='REQUESTING_PULL_OVER'
    assert node.native.router.outcome.state=='suppressed'
    assert node.native.router.last_intent['request']['goal']==candidate['goal_pose']
    assert not any(client.requests for client in boundary.clients.values())


def test_prepare_reset_cannot_release_hold_of_uncompleted_native_mission(boundary):
    from std_srvs.srv import Trigger
    from cuip_v2x_emergency_yield.native_mission import Mission
    from test_native_pull_over import route
    boundary.overrides['native_pull_over.enabled']=True
    node=EmergencyYieldNode()
    node.native.policy.mission=Mission.capture(route());node.native.policy.route_attempted=True
    node.native.policy.state='ERROR'
    response=node.prepare_reset(Trigger.Request(),Trigger.Response())
    assert not response.success and node.actions_inhibited
    assert not any(client.requests for client in boundary.clients.values())


def prepare_route_observer(node,boundary):
    import copy
    from std_msgs.msg import String
    from rosidl_runtime_py.convert import message_to_ordereddict
    from cuip_v2x_emergency_yield.native_mission import Mission
    from cuip_v2x_emergency_yield.yield_decision import Observation
    from test_shoulder_search import snapshot,limits
    feed(node,boundary,1.)
    source=snapshot();source['shoulders']['10']['center3d']=[[100.,-3.5,0.],[190.,-3.5,0.]]
    source['lanes']['1']['right_shoulder_permissions']={'10':True}
    node.on_active_map(String(data=json.dumps(source)));node.shoulder_limits=limits()
    original=copy.deepcopy(node.route);original.goal_pose.position.x=150.
    node.on_route(original)
    f=node.native.policy
    f.mission=Mission.capture(message_to_ordereddict(original));f.route_attempted=True
    f.candidate=dict(lanelet_id=10,road_lanelet_id=1,target=dict(x=110.,y=-3.5,yaw=0.),
        goal_pose=dict(position=dict(x=110.,y=-3.5,z=0.),orientation=dict(x=0.,y=0.,z=0.,w=1.)))
    f.state='REQUESTING_PULL_OVER';f.request_route_version=node.native.route_version
    base=Observation(valid=True,sample_time=1.,distance=140.,ego_speed=0.,autonomous=True,route_ready=True)
    return original,base


def test_real_route_observation_checks_modified_goal_and_external_route_identity(boundary):
    import copy
    boundary.overrides['native_pull_over.enabled']=True
    node=EmergencyYieldNode();original,base=prepare_route_observer(node,boundary)
    temporary=copy.deepcopy(original);temporary.uuid.uuid[0]=2
    temporary.goal_pose.position.x=110.;temporary.goal_pose.position.y=-3.5
    node.on_route(temporary)
    observed=node.native.make_input(1.,base)
    assert observed.route_verified
    version=node.native.route_version
    timestamp_only=copy.deepcopy(temporary);timestamp_only.header.stamp.sec=2
    node.on_route(timestamp_only)
    assert node.native.route_version==version
    node.native.policy.owned_route_id=observed.route_identity;node.native.policy.state='PULLING_OVER'
    unsafe=copy.deepcopy(temporary);unsafe.goal_pose.position.y=0.  # goal moved back to traffic lane
    node.on_route(unsafe)
    observed=node.native.make_input(1.,base)
    assert not observed.route_verified and observed.unexpected_route
    assert not any(c.requests for c in boundary.clients.values())


def test_real_return_observation_requires_exact_original_goal_and_corridor(boundary):
    import copy
    boundary.overrides['native_pull_over.enabled']=True
    node=EmergencyYieldNode();original,base=prepare_route_observer(node,boundary)
    node.native.policy.state='REQUESTING_RETURN'
    returned=copy.deepcopy(original);returned.uuid.uuid[0]=3
    node.on_route(returned)
    assert node.native.make_input(1.,base).route_verified
    refined=copy.deepcopy(returned);refined.goal_pose.position.z+=1e-8
    node.on_route(refined)
    assert not node.native.make_input(1.,base).route_verified
    assert not any(c.requests for c in boundary.clients.values())


@pytest.mark.parametrize('fault',[
    None,'missing_event','uuid','publishers','old_stamp','future_stamp','old_receipt',
    'frame','pose','unauthorized_request','other_shoulder','invalid_geometry',
    'missing_pin','other_session','rejected_rpc'])
def test_native_goal_refinement_requires_owned_uuid_and_observed_event(
        boundary,monkeypatch,fault):
    import copy,time
    from autoware_planning_msgs.msg import PoseWithUuidStamped
    boundary.overrides['native_pull_over.enabled']=True
    node=EmergencyYieldNode();original,base=prepare_route_observer(node,boundary)
    # Model a future authorization provider only in this mocked correlation test.
    monkeypatch.setattr(node.native,'request_scope_verified',lambda:fault!='unauthorized_request')
    f=node.native.policy;f.session=1;f.route_requested_at=time.monotonic()-2.
    node.native.request_ros_time=.5
    node.native.router.outcome=Outcome('1:pull_over','pull_over','accepted',time.monotonic())
    temporary=copy.deepcopy(original);temporary.uuid.uuid[0]=2
    temporary.goal_pose.position.x=110.;temporary.goal_pose.position.y=-3.5
    node.on_route(temporary);observed=node.native.make_input(1.,base)
    assert observed.route_verified
    f.owned_route_id=observed.route_identity;f.state='PULLING_OVER'
    refined=copy.deepcopy(temporary);refined.goal_pose.position.x+=.1
    if fault!='missing_event':
        event=PoseWithUuidStamped();event.header.frame_id='map';event.pose=refined.goal_pose
        event.header.stamp=Time(sec=1)
        event.uuid=copy.deepcopy(refined.uuid)
        if fault=='uuid':event.uuid.uuid[0]=3
        if fault=='old_stamp':event.header.stamp=Time(sec=0)
        if fault=='future_stamp':event.header.stamp=Time(sec=2)
        if fault=='frame':event.header.frame_id='odom'
        if fault=='pose':event.pose=copy.deepcopy(event.pose);event.pose.position.x+=.01
        node.native.on_modified_goal(event)
    if fault=='old_receipt':node.native.modified_goal_receipt=f.route_requested_at-1.
    if fault=='publishers':boundary.publisher_count[0]=2
    if fault=='missing_pin':node.native.temporary_route_uuid=None
    if fault=='other_session':f.session+=1
    if fault=='rejected_rpc':node.native.router.outcome.state='rejected'
    shoulder=node.shoulder_search.shoulders[10]
    if fault in ('other_shoulder','invalid_geometry'):
        shoulder=copy.deepcopy(shoulder)
        shoulder['polygon']=([[100,8],[190,8],[190,12],[100,12]] if fault=='other_shoulder'
                             else [[100,-5],[190,-2],[100,-2],[190,-5]])
        from rosidl_runtime_py.convert import message_to_ordereddict
        assert not node.native.modified_goal_owned(1.,message_to_ordereddict(refined),shoulder)
        assert not any(c.requests for c in boundary.clients.values())
        return
    node.on_route(refined);observed=node.native.make_input(1.,base)
    assert observed.unexpected_route is (fault is not None)
    assert (f.owned_route_id==observed.route_identity) is (fault is None)
    if fault is None:
        from rosidl_runtime_py.convert import message_to_ordereddict
        # A durable event stays valid for its unchanged owned route; sensor and
        # swept-body freshness are checked separately on every observation.
        assert node.native.modified_goal_owned(30.,message_to_ordereddict(refined),shoulder)
    assert not any(c.requests for c in boundary.clients.values())


def test_temporary_route_uuid_cannot_be_rebound_while_pending(boundary):
    import copy,time
    boundary.overrides['native_pull_over.enabled']=True
    node=EmergencyYieldNode();original,base=prepare_route_observer(node,boundary)
    f=node.native.policy;f.session=1
    node.native.router.outcome=Outcome('1:pull_over','pull_over','accepted',time.monotonic())
    temporary=copy.deepcopy(original);temporary.uuid.uuid[0]=2
    temporary.goal_pose.position.x=110.;temporary.goal_pose.position.y=-3.5
    node.on_route(temporary);assert node.native.make_input(1.,base).route_verified
    replacement=copy.deepcopy(temporary);replacement.uuid.uuid[0]=3
    node.on_route(replacement)
    assert not node.native.make_input(1.,base).route_verified
    assert node.native.temporary_route_uuid['uuid'][0]==2
    assert not any(c.requests for c in boundary.clients.values())


def test_native_state_events_are_not_mistaken_for_periodic_heartbeats(boundary):
    boundary.overrides['native_pull_over.enabled']=True
    node=EmergencyYieldNode();original,base=prepare_route_observer(node,boundary)
    node.native.policy.mission=None;node.native.policy.route_attempted=False
    node.mode_receipt=node.route_state_receipt=node.stop_receipt=-float('inf')
    assert node.native.make_input(1.,base).context_valid
    boundary.publisher_count[0]=0
    assert not node.native.make_input(1.,base).context_valid


def test_native_current_plan_accepts_history_but_not_sparse_future(boundary):
    import copy
    from rosidl_runtime_py.convert import message_to_ordereddict
    from autoware_internal_planning_msgs.msg import PathWithLaneId,PathPointWithLaneId
    from autoware_planning_msgs.msg import Trajectory,TrajectoryPoint
    boundary.overrides['native_pull_over.enabled']=True
    node=EmergencyYieldNode();original,base=prepare_route_observer(node,boundary)
    node.obstacle_regions=lambda now:[]
    def plans(step):
        path=PathWithLaneId();path.header=copy.deepcopy(node.ego.header)
        trajectory=Trajectory();trajectory.header=copy.deepcopy(node.ego.header)
        for i in range(int(20/step)+1):
            x=90.+i*step
            point=PathPointWithLaneId();point.point.pose.orientation.w=1.
            point.point.pose.position.x=x;point.point.longitudinal_velocity_mps=2.
            point.lane_ids=[1];path.points.append(point)
            t=TrajectoryPoint();t.pose=copy.deepcopy(point.point.pose)
            t.longitudinal_velocity_mps=2.;trajectory.points.append(t)
        node.native.on_path(path);node.on_trajectory(trajectory)
    route=message_to_ordereddict(original)
    shoulder=node.shoulder_search.shoulders[10]
    ego=message_to_ordereddict(node.ego.pose.pose)
    plans(.5)
    assert node.native.current_plan_safe(1.,route,shoulder,ego)
    plans(2.)
    assert not node.native.current_plan_safe(1.,route,shoulder,ego)


def test_native_critical_fallback_cannot_be_vetoed_by_smaller_legacy_radius(boundary):
    boundary.overrides.update({'native_pull_over.enabled':True,'yield_trigger_distance_m':50.,
                              'pull_over.enabled':True,'pull_over.fallback_to_in_lane_stop':False})
    node=EmergencyYieldNode()
    for t in (1.,1.6):feed(node,boundary,t)
    assert node.native.policy.state=='FALLBACK_STOP'
    assert node.policy.c.yield_trigger_distance_m==150. and node.policy.active
    assert not node.policy.enabled  # native coordinator owns the optional layer
    assert not any(c.requests for c in boundary.clients.values())


def native_confirmation_fixture(boundary,monkeypatch):
    """Mock native geometry/plan observations, never a validation record or RPC."""
    from dataclasses import replace
    from test_phase1_readiness import ready_node
    from test_native_pull_over import return_observed
    boundary.overrides['native_pull_over.enabled']=True
    node=ready_node(boundary)
    node.p.update({'execute_actions':True,'native_pull_over.dry_run':False})
    node.policy.active=False
    f,o,_=return_observed()
    node.native.policy=f
    outcome=Outcome('1:return','return','accepted',0.)
    node.native.router.outcome=outcome
    node.native.router.ledger[outcome.key]=outcome
    current=[o]
    monkeypatch.setattr(node.native,'_make_input',lambda now,base: replace(current[0],
        continuation_ready=node.release_checks_ready))
    return node,current


def confirm(node):
    from std_srvs.srv import Trigger
    return node.confirm_resume(Trigger.Request(),Trigger.Response())


def test_native_confirmation_service_only_grants_bound_permission(boundary,monkeypatch):
    node,current=native_confirmation_fixture(boundary,monkeypatch)
    assert not node.observe(1.).resume_ready  # NativeBridge is never authorization.
    assert confirm(node).success
    assert node.native.policy.state=='AWAITING_RESUME_CONFIRMATION'
    assert not any(c.requests for c in boundary.clients.values())
    o=node.native.make_input(1.,node.observe(1.))
    assert o.resume_authorization==node.native.policy.resume_context(o)
    assert node.native.policy.step(4.3,o).kind=='release_stop'
    status=node.native.status()
    assert status['resume_confirmation_required'] and status['resume_confirmed']


@pytest.mark.parametrize('fault',['state','clearance','hold','stop_pending','stop_unknown',
    'route_pending','route_unknown','plan','route','mode','context','generation','moving','dry_run'])
def test_native_confirmation_service_rejects_invalid_or_uncertain_context(boundary,monkeypatch,fault):
    from dataclasses import replace
    node,current=native_confirmation_fixture(boundary,monkeypatch)
    if fault=='state':node.native.policy.state='REQUESTING_RETURN'
    elif fault=='clearance':current[0]=replace(current[0],passed_evidence=False)
    elif fault=='hold':node.adapter.observe(IsStopped())
    elif fault=='stop_pending':node.adapter.future=object()
    elif fault=='stop_unknown':node.adapter.outcome_unknown=True
    elif fault=='route_pending':node.native.router.future=object()
    elif fault=='route_unknown':node.native.router.ledger['old']=Outcome('old','pull_over','unknown',0.)
    elif fault=='plan':current[0]=replace(current[0],trajectory_verified=False)
    elif fault=='route':current[0]=replace(current[0],route_identity='unowned')
    elif fault=='mode':current[0]=replace(current[0],autonomous=False)
    elif fault=='context':current[0]=replace(current[0],context_valid=False)
    elif fault=='generation':current[0]=replace(current[0],track_generation=2)
    elif fault=='moving':current[0]=replace(current[0],ego_speed=1.)
    elif fault=='dry_run':node.p['native_pull_over.dry_run']=True
    assert not confirm(node).success and not node.resume_confirmed
    assert not any(c.requests for c in boundary.clients.values())


@pytest.mark.parametrize('change',[dict(route_version=4),dict(route_identity='unowned'),
    dict(track_generation=2),dict(context_valid=False),dict(path_verified=False),
    dict(stop_unknown=True),dict(other_stop=True)])
def test_native_bridge_revokes_permission_after_context_change(boundary,monkeypatch,change):
    from dataclasses import replace
    node,current=native_confirmation_fixture(boundary,monkeypatch)
    assert confirm(node).success
    current[0]=replace(current[0],**change)
    o=node.native.make_input(1.,node.observe(1.))
    assert not node.resume_confirmed and not node.resume_binding and not o.resume_authorization
    assert node.native.policy.step(4.3,o).kind=='request_stop'


def test_native_new_session_cannot_reuse_service_confirmation(boundary,monkeypatch):
    node,current=native_confirmation_fixture(boundary,monkeypatch)
    assert confirm(node).success
    node.native.policy.session+=1
    o=node.native.make_input(1.,node.observe(1.))
    assert not node.resume_confirmed and not o.resume_authorization
    assert node.native.policy.step(4.3,o).kind=='request_stop'


@pytest.mark.parametrize('other_stop',[False,True])
def test_native_enabled_legacy_fallback_requires_confirmation_and_protects_other_sources(
        boundary,monkeypatch,other_stop):
    from test_phase1_readiness import ready_node
    boundary.overrides['native_pull_over.enabled']=True
    node=ready_node(boundary)
    node.p.update({'execute_actions':True,'native_pull_over.dry_run':False})
    node.native.policy.state='FALLBACK_STOP'
    node.policy.state='WAITING_FOR_AMBULANCE'
    node.policy.passed=True
    node.policy.stopped_since=0.
    node.policy.pass_since=-2.
    if other_stop:
        node.on_stop(IsStopped(data=True,requested_sources=[node.adapter.source,'safety']))
    assert not node.observe(1.).resume_ready
    assert confirm(node).success is (not other_stop)
    commands=[]
    monkeypatch.setattr(node.adapter,'request',commands.append)
    node.tick()
    assert (False in commands) is (not other_stop)
    assert node.adapter.other_sources==(['safety'] if other_stop else [])
    status=json.loads(boundary.pubs['/v2x/emergency_yield/status'][-1].data)
    assert status['resume_confirmation_required']
    assert status['native_pull_over']['resume_confirmation_required']


def test_attempted_failed_native_route_never_uses_legacy_confirmation(boundary,monkeypatch):
    node,current=native_confirmation_fixture(boundary,monkeypatch)
    node.native.policy.state='FALLBACK_STOP'
    node.policy.active=True
    node.policy.state='WAITING_FOR_AMBULANCE'
    node.policy.passed=True
    assert not confirm(node).success
    assert node.native.policy.step(5.,current[0]).kind=='request_stop'
    assert not any(c.requests for c in boundary.clients.values())


def test_native_fallback_captures_original_context_before_hold_events(boundary):
    boundary.overrides.update({'native_pull_over.enabled':True,'execute_actions':False})
    node=EmergencyYieldNode()
    feed(node,boundary,1.)
    feed(node,boundary,1.6)
    assert node.native.policy.state=='FALLBACK_STOP' and node.policy.active
    assert node.saved_route_id==node.route_id and node.saved_map_id==node.map_id


def test_native_wait_state_verifies_original_return_route_and_current_plans(boundary):
    import copy
    from autoware_internal_planning_msgs.msg import PathWithLaneId,PathPointWithLaneId
    from autoware_planning_msgs.msg import Trajectory,TrajectoryPoint
    from cuip_v2x_emergency_yield.native_mission import route_id
    from rosidl_runtime_py.convert import message_to_ordereddict
    boundary.overrides['native_pull_over.enabled']=True
    node=EmergencyYieldNode()
    original,base=prepare_route_observer(node,boundary)
    f=node.native.policy
    f.state='AWAITING_RESUME_CONFIRMATION'
    returned=copy.deepcopy(original)
    returned.uuid.uuid[0]=3
    node.on_route(returned)
    f.owned_route_id=route_id(message_to_ordereddict(returned))
    node.obstacle_regions=lambda now:[]
    path=PathWithLaneId(header=copy.deepcopy(node.ego.header))
    trajectory=Trajectory(header=copy.deepcopy(node.ego.header))
    for i in range(41):
        pt=PathPointWithLaneId()
        pt.point.pose.position.x=100.+i*.5
        pt.point.pose.orientation.w=1.
        pt.point.longitudinal_velocity_mps=2.
        pt.lane_ids=[1]
        path.points.append(pt)
        trajectory.points.append(TrajectoryPoint(pose=copy.deepcopy(pt.point.pose),longitudinal_velocity_mps=2.))
    node.native.on_path(path)
    node.on_trajectory(trajectory)
    observed=node.native.make_input(1.,base)
    assert observed.route_verified and not observed.unexpected_route
    assert observed.path_verified and observed.trajectory_verified
    status=node.native.status()
    assert status['awaiting_resume_confirmation'] and status['resume_confirmation_required']
    changed=copy.deepcopy(returned)
    changed.goal_pose.position.x+=.01
    node.on_route(changed)
    observed=node.native.make_input(1.,base)
    assert observed.unexpected_route and not observed.route_verified


@pytest.mark.parametrize('fault',['route','acquisition','localization','publisher_restart','mode','ownership'])
def test_native_confirmation_revoked_by_node_feedback(boundary,monkeypatch,fault):
    import copy
    from rclpy.node import Node
    node,current=native_confirmation_fixture(boundary,monkeypatch)
    assert confirm(node).success and node.resume_binding
    if fault=='route':
        changed=copy.deepcopy(node.route)
        changed.uuid.uuid[0]=42
        node.on_route(changed)
    elif fault=='acquisition':
        node.tracker.reset('new SRM acquisition')
        node.tracker.update(1.,300.,0.)
    elif fault=='localization':node.ego_receipt=-float('inf')
    elif fault=='publisher_restart':
        original=Node.get_publishers_info_by_topic
        def endpoints(self,topic):
            result=original(self,topic)
            if topic=='/control/vehicle_cmd_gate/is_stopped':result[0].endpoint_gid=[42]
            return result
        monkeypatch.setattr(Node,'get_publishers_info_by_topic',endpoints)
    elif fault=='mode':node.on_mode(OperationModeState(mode=OperationModeState.STOP))
    elif fault=='ownership':node.adapter.invalidate_status()
    assert not node.observe(1.).resume_ready
    assert not node.resume_confirmed and not node.resume_binding


def test_native_writer_rejects_unconfirmed_release_intent(boundary,monkeypatch):
    node,current=native_confirmation_fixture(boundary,monkeypatch)
    commands=[]
    monkeypatch.setattr(node.adapter,'request',commands.append)
    monkeypatch.setattr(node.native,'tick',lambda *a:Intent('release_stop'))
    node.tick()
    assert commands==[True]
    status=json.loads(boundary.pubs['/v2x/emergency_yield/status'][-1].data)
    assert status['selected_action']=='request_stop' and status['resume_confirmation_required']


def test_native_node_tick_releases_only_after_service_confirmation(boundary,monkeypatch):
    node,current=native_confirmation_fixture(boundary,monkeypatch)
    commands=[]
    monkeypatch.setattr(node.adapter,'request',commands.append)
    node.tick()
    assert commands==[True] and node.native.policy.state=='AWAITING_RESUME_CONFIRMATION'
    assert confirm(node).success
    assert commands==[True]  # The confirmation callback cannot command motion.
    node.tick()
    assert commands==[True,False] and node.native.policy.state=='RETURNING'
    assert not node.adapter.other_sources
    assert not any(c.requests for c in boundary.clients.values())
