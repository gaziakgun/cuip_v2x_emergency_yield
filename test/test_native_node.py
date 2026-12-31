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
    monkeypatch.setattr(Node,'declare_parameter',lambda self,key,value=None,descriptor=None:NS(value=overrides.get(key,value)))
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
    monkeypatch.setattr(Node,'get_logger',lambda *a:NS(info=lambda *a:None,warn=lambda *a:None,error=lambda *a:None))
    monkeypatch.setattr(Node,'get_clock',lambda *a:NS(now=lambda:NS(
        nanoseconds=int(clock[0]*1e9),to_msg=lambda:Time(sec=int(clock[0]),nanosec=int(clock[0]%1*1e9)))))
    monkeypatch.setattr(Node,'count_publishers',lambda *a:publisher_count[0])
    param_callbacks=[]
    monkeypatch.setattr(Node,'add_on_set_parameters_callback',lambda self,cb:param_callbacks.append(cb))
    # The graph of a running Autoware: every service this package may call is served.
    # Inert stand-ins of a passive process read readiness from here (action_authority.py).
    from cuip_v2x_emergency_yield.routing_adapter import SERVICES
    from cuip_v2x_emergency_yield.ev_node import PREFERRED_LANE_SERVICE
    served=[name for name,_ in SERVICES.values()]+['/control/vehicle_cmd_gate/set_stop',PREFERRED_LANE_SERVICE]
    monkeypatch.setattr(Node,'get_service_names_and_types',lambda self:[(n,['srv']) for n in served+list(clients)])
    from rclpy.qos import QoSProfile, DurabilityPolicy
    monkeypatch.setattr(Node, 'get_publishers_info_by_topic', lambda self, topic: [
        NS(endpoint_gid=[i+1], qos_profile=QoSProfile(depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)) for i in range(publisher_count[0])])
    return NS(overrides=overrides,clients=clients,pubs=publications,clock=clock,publisher_count=publisher_count,
              param_callbacks=param_callbacks)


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
    # At the projector origin.
    payload=dict(intersection='fixture',vehicle_type='emergency',lat=35.,lon=-85.,
        request_type='preemptionRequest',srm={'value':['SignalRequestMessage',{
        'requestor':{'id':['stationID',19]},'requests':[{'request':{'inBoundLane':['lane',159],'signalGroup':2}}]}]})
    node.on_srm(String(data=json.dumps(payload)))
    node.tick()


@pytest.mark.parametrize('execute,dry_run',[(True,True),(False,False),(False,True)])
def test_real_node_dry_run_or_execute_false_never_commands_and_never_imports_carla(boundary,monkeypatch,execute,dry_run):
    original=builtins.__import__
    def guarded(name,*a,**kw):
        if name=='carla':raise AssertionError('production coordinator must be CARLA independent')
        return original(name,*a,**kw)
    monkeypatch.setattr(builtins,'__import__',guarded)
    boundary.overrides.update({'native_pull_over.enabled':True,'native_pull_over.dry_run':dry_run,
        'native_pull_over.route_actions_enabled':True,'execute_actions':execute})
    node=EmergencyYieldNode()
    for t in (1.,1.6,1.7):feed(node,boundary,t,ego_x=50.)   # at the critical distance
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
    # A stationary SRM is admitted on distance alone, but only while fresh.
    assert (result['selected_shoulder_candidate'] is None) is stale_srm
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


def test_native_current_plan_accepts_history_and_validated_sparse_future_only(boundary):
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
    # Planner spacing above 1 m is validated through resampling up to the source
    # limit (2.5 m); beyond it, or with resampling disabled, it is rejected.
    plans(2.)
    assert node.native.current_plan_safe(1.,route,shoulder,ego)
    plans(3.)
    assert not node.native.current_plan_safe(1.,route,shoulder,ego)
    node.p['native_pull_over.maximum_source_path_gap_m']=1.
    plans(2.)
    assert not node.native.current_plan_safe(1.,route,shoulder,ego)


def test_native_critical_fallback_cannot_be_vetoed_by_smaller_legacy_radius(boundary):
    boundary.overrides.update({'native_pull_over.enabled':True,'yield_trigger_distance_m':50.,
                              'pull_over.enabled':True,'pull_over.fallback_to_in_lane_stop':False})
    node=EmergencyYieldNode()
    for t in (1.,1.6):feed(node,boundary,t,ego_x=50.)      # at the critical distance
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
    node=ready_node(boundary,execute=True,**{'native_pull_over.dry_run':False})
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


def test_classifier_confirmation_does_not_require_legacy_srm_tracker(boundary,monkeypatch):
    from types import SimpleNamespace
    from test_phase1_readiness import ready_node
    node=ready_node(boundary,execute=True)
    node.ev_pullover=True
    node.ev_decision=SimpleNamespace(clear=True)
    node.pullover_mode=SimpleNamespace(mode='IN_LANE')
    node.ev_available=lambda:True
    node.ev_release_block=lambda:False
    node.pullover_entry=lambda:None  # BSM clearance remains after the legacy SRM timeout.
    node.policy.active=True
    node.policy.state='WAITING_FOR_AMBULANCE'
    node.policy.passed=True
    node.release_checks_ready=False
    monkeypatch.setattr(type(node.adapter),'hold_confirmed',property(lambda self:True))
    node.routing_settled=lambda:True
    node.count_publishers=lambda topic:1
    assert confirm(node).success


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
    node=ready_node(boundary,execute=True,**{'native_pull_over.dry_run':False})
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
    feed(node,boundary,1.,ego_x=50.)                       # at the critical distance
    feed(node,boundary,1.6,ego_x=50.)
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


def test_current_plan_is_validated_only_up_to_the_refuge_horizon(boundary):
    # Live 2026-11-16: Autoware's lane path to the far mission goal carried a
    # 0.4 m backtracking kink (2.70 rad yaw step) just before that goal.
    import copy, math
    from rosidl_runtime_py.convert import message_to_ordereddict
    from autoware_internal_planning_msgs.msg import PathWithLaneId,PathPointWithLaneId
    from autoware_planning_msgs.msg import Trajectory,TrajectoryPoint
    boundary.overrides['native_pull_over.enabled']=True
    node=EmergencyYieldNode();original,base=prepare_route_observer(node,boundary)
    node.obstacle_regions=lambda now:[]
    def plans(kink_at):
        path=PathWithLaneId();path.header=copy.deepcopy(node.ego.header)
        trajectory=Trajectory();trajectory.header=copy.deepcopy(node.ego.header)
        xs=[90.+i*.5 for i in range(81)]                         # 90 .. 130 m
        k=xs.index(kink_at);xs[k+1:k+1]=[kink_at+.45,kink_at+.05]  # overshoot, back
        for i,x in enumerate(xs):
            point=PathPointWithLaneId();point.point.pose.position.x=x
            backward=i==k+1
            point.point.pose.orientation.z=math.sin(math.pi/2) if backward else 0.
            point.point.pose.orientation.w=math.cos(math.pi/2) if backward else 1.
            point.point.longitudinal_velocity_mps=2.;point.lane_ids=[1];path.points.append(point)
            t=TrajectoryPoint();t.pose=copy.deepcopy(point.point.pose)
            t.longitudinal_velocity_mps=2.;trajectory.points.append(t)
        node.native.on_path(path);node.on_trajectory(trajectory)
    route=message_to_ordereddict(original)
    shoulder=node.shoulder_search.shoulders[10]
    ego=message_to_ordereddict(node.ego.pose.pose)
    ex=node.ego.pose.pose.position.x
    plans(125.)
    assert not node.native.current_plan_safe(1.,route,shoulder,ego)              # whole plan
    assert node.native.current_plan_safe(1.,route,shoulder,ego,125.-ex-5.)        # kink beyond horizon
    assert not node.native.current_plan_safe(1.,route,shoulder,ego,125.-ex+5.)    # kink inside horizon


def test_truncate_by_arc_keeps_the_first_point_beyond_the_horizon():
    import math
    from cuip_v2x_emergency_yield.native_safety import truncate_by_arc
    pts=[dict(pose=dict(position=dict(x=float(i),y=0.,z=0.),orientation=dict(x=0.,y=0.,z=0.,w=1.)))
         for i in range(10)]
    assert [p['pose']['position']['x'] for p in truncate_by_arc(pts,3.5)]==[0.,1.,2.,3.,4.]
    assert [p['pose']['position']['x'] for p in truncate_by_arc(pts,3.)]==[0.,1.,2.,3.,4.]
    assert truncate_by_arc(pts,math.inf)==pts and truncate_by_arc([],5.)==[]


@pytest.mark.parametrize('route_state,mode,arrived,released', [
    (RouteState.ARRIVED, OperationModeState.STOP, True, True),         # live 2026-11-16
    (RouteState.ARRIVED, OperationModeState.AUTONOMOUS, True, False),  # could move: needs confirmation
    (RouteState.SET, OperationModeState.STOP, True, False),
    (RouteState.ARRIVED, OperationModeState.STOP, False, False),       # not an arrival completion
])
def test_arrival_completion_release_needs_arrived_route_and_non_autonomous_mode(
        boundary,monkeypatch,route_state,mode,arrived,released):
    node,current=native_confirmation_fixture(boundary,monkeypatch)
    commands=[]
    monkeypatch.setattr(node.adapter,'request',commands.append)
    monkeypatch.setattr(node.native,'tick',lambda *a:Intent('release_stop'))
    node.native.policy.state='COMPLETED';node.native.policy.arrived=arrived
    node.route_state=RouteState(state=route_state);node.mode=OperationModeState(mode=mode)
    node.tick()
    assert commands==[not released]


@pytest.mark.parametrize('state,route_state,changed', [
    ('WAITING_FOR_AMBULANCE', RouteState.ARRIVED, False),   # live 2026-11-16
    ('PULLING_OVER', RouteState.ARRIVED, False),
    ('WAITING_FOR_AMBULANCE', RouteState.SET, True),        # STOP mode without arrival
    ('REQUESTING_PULL_OVER', RouteState.ARRIVED, True),
])
def test_stop_mode_on_refuge_arrival_is_not_a_context_change(boundary,state,route_state,changed):
    boundary.overrides['native_pull_over.enabled']=True
    node=EmergencyYieldNode();original,base=prepare_route_observer(node,boundary)
    node.native.policy.state=state;node.native.policy.owned_route_id='temporary'
    node.context_changed=False
    node.route_state=RouteState(state=route_state)
    node.on_mode(OperationModeState(mode=OperationModeState.STOP))
    assert node.context_changed is changed


def test_parked_in_refuge_after_arrival_relative_motion_is_measured_for_passage(boundary,monkeypatch):
    # Live 2026-11-16: after ARRIVED the route is not SET and the parked ego lies
    # outside every road lanelet; relative motion (and so passage) was never evaluated.
    import copy
    from types import SimpleNamespace as NS
    from cuip_v2x_emergency_yield.yield_decision import Observation
    from cuip_v2x_emergency_yield.shoulder_search import passage_evidence
    boundary.overrides['native_pull_over.enabled']=True
    node=EmergencyYieldNode();original,base=prepare_route_observer(node,boundary)
    refuge=copy.deepcopy(original);refuge.uuid.uuid[0]=2
    refuge.goal_pose.position.x=110.;refuge.goal_pose.position.y=-3.5
    from autoware_planning_msgs.msg import LaneletSegment, LaneletPrimitive
    mission=copy.deepcopy(original)               # original mission continues on lane 2
    section=LaneletSegment();p=LaneletPrimitive(id=2,primitive_type='lane')
    section.preferred_primitive=p;section.primitives=[p];mission.segments.append(section)
    node.saved_route=mission;node.route=refuge
    f=node.native.policy;f.state='WAITING_FOR_AMBULANCE';f.owned_route_id='temporary';f.arrived=True
    node.route_state=RouteState(state=RouteState.ARRIVED)
    node.ego.pose.pose.position.x=110.;node.ego.pose.pose.position.y=-3.5     # parked in shoulder 10
    # Ambulance passed: 170 m ahead along lane 1/2, moving away at 4 m/s.
    monkeypatch.setattr(node.tracker,'estimate',lambda now:NS(x=280.,y=0.,vx=4.,vy=0.,speed=4.,reliable=True))
    observation=Observation(valid=True,sample_time=1.,distance=170.,ego_speed=0.,autonomous=False,route_ready=False)
    node.evaluate_shoulders(1.,observation)
    assert node.motion['reliable'] and node.motion['receding_ahead']
    assert node.motion['longitudinal_m']==pytest.approx(170.,abs=.5)
    assert passage_evidence(node.motion,150.,'behind')['passed']
    # Not arrived: without a SET route nothing is evaluated, as before.
    node.route_state=RouteState(state=RouteState.SET);node.route=refuge
    node.evaluate_shoulders(1.,observation)
    assert node.motion=={}


def test_approach_velocity_limit_follows_the_issued_pull_over_and_is_cleared_after(boundary,monkeypatch):
    # Live 2026-11-16: at 5.4 m/s Goal Planner walked the goal forward and chose a
    # lateral candidate half in the lane. Limit to its pull_over_velocity meanwhile.
    from cuip_v2x_emergency_yield.routing_adapter import Outcome
    boundary.overrides.update({'native_pull_over.enabled':True,'native_pull_over.dry_run':False,
                               'native_pull_over.route_actions_enabled':True,'execute_actions':True})
    import test_deployment_completion as harness
    harness.sim_clock(monkeypatch)
    node=EmergencyYieldNode();original,base=prepare_route_observer(node,boundary)
    limits=boundary.pubs['/planning/scenario_planning/max_velocity_candidates']
    clears=boundary.pubs['/planning/scenario_planning/clear_velocity_limit']
    # 2026-12-02: no clear at start. On an empty selector table a clear makes
    # Autoware's external_velocity_limit_selector publish max_velocity 0.0.
    assert not limits and not clears and not node.own_velocity_limit
    f=node.native.policy;f.session=1
    node.native.router.ledger['1:pull_over']=Outcome('1:pull_over','pull_over','accepted',0.)
    node.update_velocity_limit(True)
    assert limits[-1].max_velocity==pytest.approx(node.shoulder_limits['velocity'])
    assert limits[-1].sender=='cuip_v2x_emergency_yield' and node.velocity_limit==node.shoulder_limits['velocity']
    node.update_velocity_limit(True)
    assert len(limits)==1                                                   # published on change only
    assert node.own_velocity_limit
    for state in ('PULLING_OVER','WAITING_FOR_AMBULANCE'):
        f.state=state;node.update_velocity_limit(True)
    assert node.velocity_limit is None and len(clears)==1 and not node.own_velocity_limit
    assert clears[-1].sender=='cuip_v2x_emergency_yield'
    f.state='PULLING_OVER';node.update_velocity_limit(False)               # dry-run/inhibited: never
    assert node.velocity_limit is None and len(limits)==2-1 and len(clears)==1
    node.release_own_velocity_limit_on_shutdown()                          # nothing owned: no clear
    assert len(clears)==1


def test_velocity_limit_clear_only_for_an_own_published_limit(boundary):
    """Fix 2026-12-02: startup, repeated clears and shutdown never send a clear
    unless this process published a limit that is still in the selector."""
    boundary.overrides['execute_actions']=True   # ownership applies to an acting node
    node=EmergencyYieldNode()
    limits=boundary.pubs['/planning/scenario_planning/max_velocity_candidates']
    clears=boundary.pubs['/planning/scenario_planning/clear_velocity_limit']
    assert not limits and not clears                                       # startup
    assert node.publish_velocity_limit(None) is False and not clears       # nothing owned
    node.release_own_velocity_limit_on_shutdown()
    assert not clears                                                      # shutdown, nothing owned
    assert node.publish_velocity_limit(2.5) and node.own_velocity_limit
    assert node.publish_velocity_limit(None) and len(clears)==1 and not node.own_velocity_limit
    assert node.publish_velocity_limit(None) is False and len(clears)==1   # second clear suppressed
    node.publish_velocity_limit(3.)                                         # owned again
    node.release_own_velocity_limit_on_shutdown()                          # shutdown clears own limit
    assert len(clears)==2 and clears[-1].command and not node.own_velocity_limit


def test_no_velocity_limit_without_an_issued_request(boundary,monkeypatch):
    from cuip_v2x_emergency_yield.routing_adapter import Outcome
    boundary.overrides.update({'native_pull_over.enabled':True,'execute_actions':True})
    node=EmergencyYieldNode();original,base=prepare_route_observer(node,boundary)
    f=node.native.policy;f.session=1
    node.native.router.ledger['1:pull_over']=Outcome('1:pull_over','pull_over','suppressed',0.)
    node.update_velocity_limit(True)
    assert node.velocity_limit is None
    assert not boundary.pubs['/planning/scenario_planning/max_velocity_candidates']


@pytest.mark.parametrize('ambulance,passed,reason', [
    (dict(x=280.,vx=4.), True, ''),                                   # 170 m ahead, opening
    (dict(x=280.,vx=0.), False, 'ambulance_not_moving_away'),         # stationary beyond the radius
    (dict(x=200.,vx=4.), False, 'insufficient_separation'),           # 90 m
    (dict(x=-60.,vx=-4.), True, ''),                                  # behind, opening: never needs the map
    (dict(x=280.,y=60.,vx=0.,vy=4.), True, ''),                       # off every mapped lanelet
])
def test_parked_passage_is_distance_and_opening_range_only(boundary,monkeypatch,ambulance,passed,reason):
    import math
    from types import SimpleNamespace as NS
    boundary.overrides['native_pull_over.enabled']=True
    node=EmergencyYieldNode();original,base=prepare_route_observer(node,boundary)
    node.native.policy.state='WAITING_FOR_AMBULANCE'
    node.ego.pose.pose.position.x=110.;node.ego.pose.pose.position.y=-3.5;node.ego.twist.twist.linear.x=0.
    a=dict(x=0.,y=0.,vx=0.,vy=0.);a.update(ambulance)
    monkeypatch.setattr(node.tracker,'estimate',lambda now:NS(speed=math.hypot(a['vx'],a['vy']),reliable=True,**a))
    result=node.native.parked_passage(1.)
    assert result['passed'] is passed and result['reason']==reason and result['method']=='parked_range_rate'


def test_engaging_release_is_allowed_only_without_autonomous_mode(boundary,monkeypatch):
    for mode,released in ((OperationModeState.STOP,True),(OperationModeState.AUTONOMOUS,False)):
        node,current=native_confirmation_fixture(boundary,monkeypatch)
        commands=[]
        monkeypatch.setattr(node.adapter,'request',commands.append)
        monkeypatch.setattr(node.native,'tick',lambda *a:Intent('release_stop'))
        node.native.policy.state='ENGAGING';node.native.policy.arrived=True
        node.mode=OperationModeState(mode=mode)
        node.tick()
        assert commands==[not released]


def _objects(node, positions, speed=4.):
    from autoware_perception_msgs.msg import PredictedObjects, PredictedObject, PredictedPath
    from geometry_msgs.msg import Pose
    msg=PredictedObjects();msg.header=node.ego.header
    for x,y in positions:
        o=PredictedObject();o.shape.type=o.shape.BOUNDING_BOX
        o.shape.dimensions.x,o.shape.dimensions.y=6.,2.
        o.kinematics.initial_pose_with_covariance.pose.position.x=x
        o.kinematics.initial_pose_with_covariance.pose.position.y=y
        o.kinematics.initial_twist_with_covariance.twist.linear.x=speed
        path=PredictedPath()
        for k in range(1,9):
            p=Pose();p.position.x=x+speed*k;p.position.y=y;path.path.append(p)
        o.kinematics.predicted_paths.append(path);msg.objects.append(o)
    node.on_objects(msg)


@pytest.mark.parametrize('positions,enabled,excluded', [
    ([(20.,0.)], True, 0),                     # the SRM ambulance itself: excluded
    ([(20.,0.),(60.,0.)], True, 0),            # ambulance excluded, the other car kept
    ([(20.,0.),(24.,1.)], True, None),         # two candidates near the SRM track: none
    ([(60.,0.)], True, None),                  # nothing near the SRM track
    ([(20.,0.)], False, None),                 # disabled
])
def test_srm_ambulance_is_excluded_from_occupancy_only_when_unambiguous(boundary,monkeypatch,positions,enabled,excluded):
    from types import SimpleNamespace as NS
    boundary.overrides['pull_over.exclude_ambulance_from_occupancy']=enabled
    node=EmergencyYieldNode();feed(node,boundary,1.)
    monkeypatch.setattr(node.tracker,'estimate',lambda now:NS(x=21.,y=0.,vx=4.,vy=0.,speed=4.,reliable=True))
    _objects(node,positions)
    regions=node.obstacle_regions(node.get_clock().now().nanoseconds/1e9)
    assert regions is not None
    flags=[o['excluded_as_srm_ambulance'] for o in node.occupancy_objects]
    assert flags==[i==excluded for i in range(len(positions))]
    kept=[o for o in node.occupancy_objects if not o['excluded_as_srm_ambulance']]
    assert len(regions)==sum(o['region']['disk_count'] for o in kept)
    assert all(o['distance_to_srm_ambulance_m'] is not None for o in node.occupancy_objects)


def test_without_a_reliable_srm_track_no_object_is_excluded(boundary,monkeypatch):
    node=EmergencyYieldNode();feed(node,boundary,1.)
    monkeypatch.setattr(node.tracker,'estimate',lambda now:None)
    _objects(node,[(20.,0.)])
    regions=node.obstacle_regions(node.get_clock().now().nanoseconds/1e9)
    assert len(regions)==node.occupancy_objects[0]['region']['disk_count']
    assert node.occupancy_objects[0]['distance_to_srm_ambulance_m'] is None


def test_legacy_in_lane_fallback_auto_resume_needs_the_parameter(boundary):
    for enabled in (True, False):
        boundary.overrides.update({'native_pull_over.enabled':True,'native_pull_over.auto_resume_after_pass':enabled})
        node=EmergencyYieldNode()
        node.native.policy.state='FALLBACK_STOP'      # no route attempt: legacy in-lane policy
        assert node.auto_legacy_resume() is enabled
        node.native.policy.route_attempted=True
        assert not node.auto_legacy_resume()


def test_return_anchor_is_the_ego_lanelet_only_for_an_in_lane_resume(boundary):
    boundary.overrides['native_pull_over.enabled']=True
    node=EmergencyYieldNode();original,base=prepare_route_observer(node,boundary)
    f=node.native.policy
    assert node.native.return_anchor_id()==f.candidate['road_lanelet_id']
    f.inlane_resume=True;f.return_anchor=7
    assert node.native.return_anchor_id()==7
    o=node.native.make_input(1.,base)
    assert o.return_anchor_id==1          # the ego is on original-route lanelet 1


def test_occupancy_is_a_band_along_the_predicted_path_not_one_enclosing_disk(boundary,monkeypatch):
    # 2026-11-17: one 18 m disk enclosing a whole predicted path rejected an
    # approach far from it. The band covers the path (and a capsule around it) only.
    import math
    from shapely.geometry import Point, LineString
    from shapely.ops import unary_union
    node=EmergencyYieldNode();feed(node,boundary,1.)
    monkeypatch.setattr(node.tracker,'estimate',lambda now:None)
    _objects(node,[(20.,0.)],speed=4.)          # predicted 20 -> 52 m along y=0
    disks=node.obstacle_regions(node.get_clock().now().nanoseconds/1e9)
    band=unary_union([Point(x,y).buffer(r) for x,y,r in disks])
    r=math.hypot(6.,2.)/2+node.search_config.boundary_margin_m
    # Covers the whole capsule of radius r around the predicted segment ...
    assert band.covers(LineString([(20.,0.),(52.,0.)]).buffer(r,resolution=16))
    # ... but not a point beside its middle that the old enclosing disk covered.
    assert not band.covers(Point(36.,r+3.))
    old_radius=r+16.
    assert Point(36.,r+3.).distance(Point(36.,0.))<old_radius


def test_failure_record_keeps_the_cause_of_fallback_and_error(boundary):
    """Diagnostics only: the tick that entered FALLBACK_STOP/ERROR stays visible."""
    boundary.overrides.update({'native_pull_over.enabled':True})
    node=EmergencyYieldNode()
    for t in (1.,1.6,1.7):feed(node,boundary,t,ego_x=50.)   # at the critical distance
    native=json.loads(boundary.pubs['/v2x/emergency_yield/status'][-1].data)['native_pull_over']
    failure=native['last_failure']
    assert failure['state']=='FALLBACK_STOP' and failure['from_state']=='EVALUATING'
    assert failure['reason']=='ambulance critically close'
    assert failure['inputs']['distance_m']<=failure['inputs']['critical_distance_m']
    assert [r['state'] for r in native['failure_history']]==['FALLBACK_STOP']
    # Repeated ticks in the same failure do not add records.
    feed(node,boundary,1.8,ego_x=50.)
    native=json.loads(boundary.pubs['/v2x/emergency_yield/status'][-1].data)['native_pull_over']
    assert native['last_failure']['seq']==failure['seq']
    # A context change records its own cause for the next failure.
    node.mark_context_changed('route state left SET')
    node.mark_context_changed('route state left SET')
    assert node.context_change_reasons==['route state left SET']


def test_clear_failure_service_starts_gated_operator_recovery(boundary,monkeypatch):
    from std_srvs.srv import Trigger
    monkeypatch.setattr(EmergencyYieldNode,'uses_simulation_clock',lambda self:True)
    boundary.overrides.update({'native_pull_over.enabled':True,'native_pull_over.dry_run':False,
        'native_pull_over.route_actions_enabled':True,'execute_actions':True})
    node=EmergencyYieldNode()
    for t in (1.,1.6,1.7):feed(node,boundary,t,ego_x=50.)   # critical distance: FALLBACK_STOP
    assert node.native.policy.state=='FALLBACK_STOP'
    feed(node,boundary,2.,ego_x=300.)                         # ambulance 300 m away, ego stopped
    # Without the own hold an AUTONOMOUS ego is not cleared.
    result=node.clear_failure(Trigger.Request(),Trigger.Response())
    assert not result.success and 'own stop hold' in result.message
    node.on_stop(IsStopped(data=True,requested_sources=['cuip_v2x_emergency_yield']))
    # Model the own stop call as answered and confirmed (the mock client refuses calls).
    adapter=node.adapter
    adapter.future=None;adapter.outcome_unknown=False;adapter.error=''
    adapter.command_state=True
    node.mark_context_changed('route state left SET')
    result=node.clear_failure(Trigger.Request(),Trigger.Response())
    assert result.success, result.message
    assert node.native.policy.state=='RECOVERING' and node.native.policy.recover_step=='release'
    assert not node.context_changed and node.context_change_reasons==[]
    assert not node.policy.active                             # legacy in-lane decision reset
    # No valid trajectory in this fixture: the hold is never released.
    requests=sum(len(c.requests) for c in boundary.clients.values())
    node.tick()
    assert node.native.policy.state=='RECOVERING'
    assert sum(len(c.requests) for c in boundary.clients.values())==requests   # no release, no route call


def test_clear_failure_refused_in_dry_run(boundary):
    from std_srvs.srv import Trigger
    boundary.overrides.update({'native_pull_over.enabled':True,'native_pull_over.dry_run':True})
    node=EmergencyYieldNode()
    result=node.clear_failure(Trigger.Request(),Trigger.Response())
    assert not result.success and 'dry-run' in result.message


@pytest.mark.parametrize('state,contained',[('ENGAGING',True),('RETURNING',True),('PULLING_OVER',True),
                                            ('WAITING_FOR_AMBULANCE',False),('REQUESTING_PULL_OVER',False)])
def test_live_footprint_uses_the_sweep_margin_only_while_driving_the_maneuver(boundary,state,contained):
    # Ego 0.25 m from the corridor edge (lane 1: |y| <= 1.5, width 2.02): inside the
    # 0.2 m maneuver sweep margin, outside the 0.3 m parked margin (2026-12-03).
    # Planning-simulator localization budget 0 (see the next test for the vehicle default).
    boundary.overrides['native_pull_over.enabled']=True
    boundary.overrides['pull_over.localization_uncertainty_m']=0.
    node=EmergencyYieldNode();original,base=prepare_route_observer(node,boundary)
    import copy
    ego=copy.deepcopy(node.ego);ego.pose.pose.position.x=60.;ego.pose.pose.position.y=.24
    node.on_ego(ego)
    node.native.policy.state=state
    node.native.make_input(1.,base)
    check=node.native.runtime_safety['safety_checks']['full_footprint']
    record=next(v for v in [check]+check.get('validations',[])
                if v.get('reason')=='Current ego full-footprint corridor containment')
    assert (record['status']=='OK')==contained
    assert record['evidence']['margin_m']==(.2 if contained else .3)


@pytest.mark.parametrize('state,speed,expected',[('ENGAGING',0.,.3),
    ('WAITING_FOR_AMBULANCE',0.,.4), ('REQUESTING_PULL_OVER',3.,.3), ('REQUESTING_PULL_OVER',0.,.4)])
def test_live_footprint_margin_adds_the_localization_budget(boundary,state,speed,expected):
    """Safety review 2026-12-03: margin = sweep (or parked) margin + localization
    uncertainty. The 0.24 m pose inside the bare 0.2 m sweep margin is rejected
    with the default 0.1 m budget."""
    boundary.overrides['native_pull_over.enabled']=True
    node=EmergencyYieldNode();original,base=prepare_route_observer(node,boundary)
    assert node.p['pull_over.localization_uncertainty_m']==.1
    import copy
    ego=copy.deepcopy(node.ego);ego.pose.pose.position.x=60.;ego.pose.pose.position.y=.24
    node.on_ego(ego)
    node.native.policy.state=state
    base.ego_speed=speed
    node.native.make_input(1.,base)
    check=node.native.runtime_safety['safety_checks']['full_footprint']
    record=next(v for v in [check]+check.get('validations',[])
                if v.get('reason')=='Current ego full-footprint corridor containment')
    assert record['status']=='REJECT'
    assert record['evidence']['margin_m']==pytest.approx(expected)
    assert record['evidence']['localization_uncertainty_m']==.1


# ---- in-lane fallback after a pull-over request: restore the mission in place (2026-12-03) ----

def test_fallback_restored_route_is_verified_as_the_original_mission(boundary):
    import copy
    boundary.overrides['native_pull_over.enabled']=True
    node=EmergencyYieldNode();original,base=prepare_route_observer(node,boundary)
    f=node.native.policy
    f.state='FALLBACK_STOP';f.inlane_resume=True;f.return_anchor=1;f.fallback_restore='set'
    restored=copy.deepcopy(original);restored.uuid.uuid[0]=4
    node.on_route(restored)
    o=node.native.make_input(1.,base)
    assert o.route_verified and not o.unexpected_route
    moved=copy.deepcopy(restored);moved.goal_pose.position.x=140.       # not the original goal
    node.on_route(moved)
    assert not node.native.make_input(1.,base).route_verified


@pytest.mark.parametrize('state,restore,changed', [
    ('FALLBACK_STOP','clear',False), ('FALLBACK_STOP','set',False), ('FALLBACK_STOP','done',False),
    ('ENGAGING','done',False), ('FALLBACK_STOP',None,True)])
def test_mode_change_during_fallback_restoration_is_expected(boundary,state,restore,changed):
    boundary.overrides['native_pull_over.enabled']=True
    node=EmergencyYieldNode();original,base=prepare_route_observer(node,boundary)
    f=node.native.policy;f.state=state;f.fallback_restore=restore
    node.context_changed=False
    node.on_mode(OperationModeState(mode=OperationModeState.STOP))
    assert node.context_changed is changed


@pytest.mark.parametrize('authorized,hold,submitted', [(True,True,True),(True,False,False),(False,True,False)])
def test_fallback_restoration_intents_reach_the_router_only_when_authorized(
        boundary,monkeypatch,authorized,hold,submitted):
    boundary.overrides['native_pull_over.enabled']=True
    node=EmergencyYieldNode();original,base=prepare_route_observer(node,boundary)
    f=node.native.policy;f.state='FALLBACK_STOP';f.inlane_resume=True;f.return_anchor=1;f.fallback_restore='set'
    calls=[]
    monkeypatch.setattr(node.native.router,'submit',lambda key,kind,data,now,authorized,stop_pending:
                        calls.append((key,kind,data,authorized)))
    monkeypatch.setattr(f,'step',lambda now,o:Intent('set_return','1:set_return'))
    real=node.native._make_input
    def make(ros_now,b):
        o=real(ros_now,b);o.stop_observed=o.stop_accepted=hold;o.context_valid=True
        return o
    monkeypatch.setattr(node.native,'_make_input',make)
    node.native.tick(1.,base,authorized)
    assert len(calls)==1
    key,kind,data,ok=calls[0]
    assert key=='1:set_return' and kind=='set_return' and ok is submitted
    assert data==f.mission.remaining(1)


@pytest.mark.parametrize('horizon,starts',[(100.,True),(80.,False)])
def test_return_horizon_invariant_is_enforced_at_startup(boundary,monkeypatch,horizon,starts):
    """Safety review 2026-12-03: return_check_horizon_m >= return shift (Goal Planner
    approximate_pull_over_distance, 20 m) + stopping distance at return_speed_mps."""
    from test_shoulder_search import limits
    import cuip_v2x_emergency_yield.emergency_yield_node as module
    monkeypatch.setattr(module,'load_limits',lambda *a:limits())
    boundary.overrides.update({'native_pull_over.enabled':True,'native_pull_over.return_check_horizon_m':horizon})
    if starts:
        assert EmergencyYieldNode().native is not None
    else:
        with pytest.raises(ValueError,match='return_check_horizon_m'):
            EmergencyYieldNode()


# Return path, doubled-back tail at the mission goal (vehicle team decision 2026-12-30, sixth; map v3 L=8:
# yaw flip of pi over the last points, all within 1.74 m of the mission goal). Mission goal here: (150, 0).
@pytest.mark.parametrize('reach,tail,fault,verified,dropped',[
    (2.0,[(149.4,3.1416),(149.0,3.1416),(149.5,3.1416),(150.,3.1416)],None,True,4),
    (0.,[(149.4,3.1416),(149.0,3.1416),(149.5,3.1416),(150.,3.1416)],None,False,0),   # off: refused as before
    (2.0,[(149.4,3.1416),(147.9,3.1416),(150.,3.1416)],None,False,0),                  # 2.1 m from the goal: kept
    (2.0,[(149.4,3.1416),(150.,3.1416)],'reverse',False,0),   # reverse anywhere: path_from_ego refuses it first
    (2.0,[(149.4,3.1416),(150.,3.1416)],'yaw_step',False,2),                           # yaw step before it: refused
    (2.0,[],None,True,0),                                                              # no tail: unchanged
])
def test_return_path_drops_only_a_mission_goal_tail_within_reach(boundary,reach,tail,fault,verified,dropped):
    import copy
    import math
    from autoware_internal_planning_msgs.msg import PathWithLaneId,PathPointWithLaneId
    from autoware_planning_msgs.msg import Trajectory,TrajectoryPoint
    from cuip_v2x_emergency_yield.native_mission import route_id
    from rosidl_runtime_py.convert import message_to_ordereddict
    boundary.overrides['native_pull_over.enabled']=True
    boundary.overrides['native_pull_over.return_goal_tail_reach_m']=reach
    node=EmergencyYieldNode()
    original,base=prepare_route_observer(node,boundary)
    f=node.native.policy
    f.state='AWAITING_RESUME_CONFIRMATION'
    returned=copy.deepcopy(original);returned.uuid.uuid[0]=3
    node.on_route(returned)
    f.owned_route_id=route_id(message_to_ordereddict(returned))
    node.obstacle_regions=lambda now:[]
    path=PathWithLaneId(header=copy.deepcopy(node.ego.header))
    trajectory=Trajectory(header=copy.deepcopy(node.ego.header))
    def point(x,yaw):
        pt=PathPointWithLaneId()
        pt.point.pose.position.x=x
        pt.point.pose.orientation.z=math.sin(yaw/2);pt.point.pose.orientation.w=math.cos(yaw/2)
        pt.point.longitudinal_velocity_mps=2.;pt.lane_ids=[1]
        return pt
    forward=[point(100.+i*.5,0.) for i in range(97)]   # up to x=148.0, 2.0 m before the mission goal
    if fault=='reverse':forward[60].point.longitudinal_velocity_mps=-.5
    if fault=='yaw_step':forward[60].point.pose.orientation.z=math.sin(.2);forward[60].point.pose.orientation.w=math.cos(.2)
    path.points=forward+[point(x,yaw) for x,yaw in tail]
    for pt in forward:
        trajectory.points.append(TrajectoryPoint(pose=copy.deepcopy(pt.point.pose),longitudinal_velocity_mps=2.))
    node.native.on_path(path)
    node.on_trajectory(trajectory)
    observed=node.native.make_input(1.,base)
    pc=node.native.plan_checks
    assert pc['kind']=='return'
    assert observed.path_verified is verified
    assert pc['return_goal_tail_dropped_points']==dropped
    assert all(d['to_mission_goal_m']<=2.0 for d in pc['return_goal_tail_dropped'])
    if dropped and not fault:
        assert [round(d['to_mission_goal_m'],1) for d in pc['return_goal_tail_dropped']]==[.6,1.,.5,0.]
    assert not any(c.requests for c in boundary.clients.values())


# Return trajectory clearance 0.29 m in vehicle_hil_pullover only (decision 2026-12-30, seventh): the value reaches
# the RETURN trajectory check only; 0 keeps the sweep margin (0.30 m here: 0.2 + 0.1).
@pytest.mark.parametrize('required,expected',[(0.29,0.29),(0.,0.3)])
def test_return_trajectory_uses_its_own_required_clearance(boundary,required,expected):
    import copy
    from autoware_internal_planning_msgs.msg import PathWithLaneId,PathPointWithLaneId
    from autoware_planning_msgs.msg import Trajectory,TrajectoryPoint
    from cuip_v2x_emergency_yield.native_mission import route_id
    from rosidl_runtime_py.convert import message_to_ordereddict
    boundary.overrides['native_pull_over.enabled']=True
    boundary.overrides['native_pull_over.return_path_clearance_gate']=False
    boundary.overrides['native_pull_over.return_trajectory_clearance_m']=required
    node=EmergencyYieldNode()
    original,base=prepare_route_observer(node,boundary)
    f=node.native.policy
    f.state='AWAITING_RESUME_CONFIRMATION'
    returned=copy.deepcopy(original);returned.uuid.uuid[0]=3
    node.on_route(returned)
    f.owned_route_id=route_id(message_to_ordereddict(returned))
    node.obstacle_regions=lambda now:[]
    path=PathWithLaneId(header=copy.deepcopy(node.ego.header))
    trajectory=Trajectory(header=copy.deepcopy(node.ego.header))
    for i in range(41):
        pt=PathPointWithLaneId();pt.point.pose.position.x=100.+i*.5;pt.point.pose.orientation.w=1.
        pt.point.longitudinal_velocity_mps=2.;pt.lane_ids=[1];path.points.append(pt)
        trajectory.points.append(TrajectoryPoint(pose=copy.deepcopy(pt.point.pose),longitudinal_velocity_mps=2.))
    node.native.on_path(path)
    node.on_trajectory(trajectory)
    observed=node.native.make_input(1.,base)
    pc=node.native.plan_checks
    assert pc['kind']=='return' and observed.trajectory_verified
    assert pc['trajectory_clearance_required_m']==pytest.approx(expected)
    assert pc['path_clearance_required_m']==pytest.approx(.3)   # the planned path keeps the sweep margin
