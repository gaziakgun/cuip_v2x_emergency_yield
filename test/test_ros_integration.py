"""Real DDS/service boundary test on a private domain; no CARLA RPC or vehicle.

Run separately from a shell sourced with ROS and the built package. The fixture
publishes route/projection/ego/SRM; no road geometry or observer is present.
The only stop server is this test's server.
"""
import json
import os
import time
from types import SimpleNamespace as NS

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from autoware_map_msgs.msg import MapProjectorInfo
from autoware_planning_msgs.msg import LaneletRoute, LaneletSegment, LaneletPrimitive, Trajectory, TrajectoryPoint
from autoware_adapi_v1_msgs.msg import OperationModeState, RouteState
from tier4_control_msgs.msg import IsStopped
from tier4_control_msgs.srv import SetStop
from std_srvs.srv import Trigger

from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode


def wait_matched(executor, publishers, limit_s=5.):
    """Deterministic start: spin until discovery has matched every publisher with
    a subscription before one-shot (latched) inputs are published. Relying on
    transient-local late-joiner delivery alone lost all latched inputs in about 1 of
    10 colcon runs (only the volatile ego/trajectory arrived). ``limit_s`` bounds a
    broken graph only; the condition, not the time, ends the wait."""
    end = time.monotonic()+limit_s
    while time.monotonic() < end and not all(p.get_subscription_count() > 0 for p in publishers):
        executor.spin_once(timeout_sec=.02)
    assert all(p.get_subscription_count() > 0 for p in publishers), \
        [(p.topic_name, p.get_subscription_count()) for p in publishers]


@pytest.fixture(scope='module', autouse=True)
def isolated_domain():
    """Refuse shared/live graphs; never silently replace the caller's domain."""
    assert os.environ.get('ROS_DOMAIN_ID') == '128', 'explicit isolated ROS_DOMAIN_ID=128 required'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1', 'ROS_LOCALHOST_ONLY=1 required'
    assert not os.environ.get('CYCLONEDDS_URI'), 'unset CYCLONEDDS_URI for this fixture'
    context = rclpy.context.Context()
    rclpy.init(args=[], context=context)
    probe = rclpy.create_node('emergency_yield_isolation_probe', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(probe)
    try:
        deadline = time.monotonic()+2.
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.05)
            nodes = probe.get_node_names_and_namespaces()
            assert all(name == probe.get_name() and ns == '/' for name, ns in nodes), nodes
            services = probe.get_service_names_and_types()
            assert all(name.startswith('/'+probe.get_name()+'/') for name, _ in services), services
    finally:
        executor.remove_node(probe)
        probe.destroy_node()
        executor.shutdown()
        context.shutdown()


@pytest.mark.parametrize('enable_shoulder', [False, True])
def test_stationary_side_road_radius_entry_timeout_exit_release_and_route_guard(monkeypatch, enable_shoulder):
    from cuip_v2x_emergency_yield.map_info_projection import MapInfoProjection
    from pyproj.enums import TransformDirection
    src = NS(map_origin=NS(latitude=35., longitude=-85.), scale_factor=1.,
             projector_type='TransverseMercator', vertical_datum='WGS84')
    projection = MapInfoProjection(src)
    def coordinates(x, y):
        lon, lat = projection.transformer.transform(x, y, direction=TransformDirection.INVERSE)
        return lat, lon
    # Execution is off by default; this fixture owns a private fake stop server.
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=false', '-p', 'execute_actions:=true',
                    '-p', 'yield_confirmation_s:=0.1', '-p', 'passed_confirmation_s:=0.25',
                    '-p', 'stopped_confirmation_s:=0.1',
                    '-p', 'pull_over.ambulance_confirmation_sec:=0.1',
                    '-p', 'pull_over.enabled:='+str(enable_shoulder).lower()])
    coordinator = EmergencyYieldNode()
    fixture = rclpy.create_node('yield_fixture')
    executor = SingleThreadedExecutor()
    executor.add_node(coordinator); executor.add_node(fixture)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pubs = {}
    def pub(cls, topic, latched_message=False):
        result = fixture.create_publisher(cls, topic, latched if latched_message else 10)
        pubs[topic] = result
        return result
    info_pub = pub(MapProjectorInfo, '/map/map_projector_info', True)
    route_pub = pub(LaneletRoute, '/planning/mission_planning/route', True)
    route_state_pub = pub(RouteState, '/api/routing/state', True)
    mode_pub = pub(OperationModeState, '/api/operation_mode/state', True)
    stop_pub = pub(IsStopped, '/control/vehicle_cmd_gate/is_stopped', True)
    ego_pub = pub(Odometry, '/localization/kinematic_state')
    traj_pub = pub(Trajectory, '/planning/scenario_planning/trajectory')
    srm_pub = pub(String, '/v2x/srm')
    requests = []
    reject_first = [True]
    stop_status = IsStopped()
    stop_sources = set()
    def stop(req, res):
        requests.append((req.stop, req.request_source))
        # Exercise a negative service response followed by a serialized retry.
        if reject_first[0]:
            reject_first[0] = False
            res.status.success = False
            res.status.message = 'fixture transient rejection'
            return res
        if req.stop:
            stop_sources.add(req.request_source)
        else:
            stop_sources.discard(req.request_source)
        stop_status.data = bool(stop_sources)
        stop_status.requested_sources = sorted(stop_sources)
        stop_pub.publish(stop_status)
        res.status.success = True
        return res
    server = fixture.create_service(SetStop, '/control/vehicle_cmd_gate/set_stop', stop)
    states = []
    status_sub = fixture.create_subscription(String, '/v2x/emergency_yield/status',
        lambda m: states.append(json.loads(m.data)), 10)
    wait_matched(executor, list(pubs.values()))
    info = MapProjectorInfo(projector_type='TransverseMercator', vertical_datum='WGS84', scale_factor=1.)
    info.map_origin.latitude, info.map_origin.longitude = 35., -85.
    info_pub.publish(info)
    route = LaneletRoute(); route.header.frame_id = 'map'; route.uuid.uuid[0] = 1
    segment = LaneletSegment()
    segment.primitives = [LaneletPrimitive(id=1, primitive_type='lane')]
    segment.preferred_primitive = segment.primitives[0]
    route.segments = [segment]; route.goal_pose.position.x = 390.
    route_pub.publish(route)
    route_state_pub.publish(RouteState(state=RouteState.SET))
    mode_pub.publish(OperationModeState(mode=OperationModeState.AUTONOMOUS,
        is_autoware_control_enabled=True, is_autonomous_mode_available=True))
    stop_pub.publish(stop_status)
    # A stationary ambulance to the side, outside the fixture road polygon, must
    # still trigger. No Lanelet2 map or heartbeat is published at all. Inside the
    # 100 m trigger radius by default; the shoulder layer keeps its own 150 m.
    inside_y = 120. if enable_shoulder else 90.
    ambulance_x, ambulance_y = [200.], [inside_y]
    emit_srm = [True]
    started = time.monotonic()
    def feed():
        now = fixture.get_clock().now().to_msg()
        ego = Odometry(); ego.header.stamp = now; ego.header.frame_id = 'map'; ego.child_frame_id = 'base_link'
        ego.pose.pose.position.x = 200.; ego.pose.pose.orientation.w = 1.
        ego_pub.publish(ego)
        trajectory = Trajectory(); trajectory.header = ego.header
        for x in (200., 210., 230.):
            point = TrajectoryPoint(); point.pose.position.x = x; point.pose.orientation.w = 1.
            point.longitudinal_velocity_mps = 5.; trajectory.points.append(point)
        traj_pub.publish(trajectory)
        if emit_srm[0]:
            lat, lon = coordinates(ambulance_x[0], ambulance_y[0])
            payload = dict(intersection='fixture', vehicle_type='emergency', lat=lat,
                lon=lon, request_type='preemptionRequest', srm={'value': ['SignalRequestMessage',
                {'requestor': {'id': ['stationID', 19]}, 'requests': [{'request': {
                'inBoundLane': ['lane', 159], 'signalGroup': 2}}]}]})
            srm_pub.publish(String(data=json.dumps(payload)))
    timer = fixture.create_timer(.05, feed)
    def until(predicate, timeout):
        end = time.monotonic()+timeout
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=.02)
            if predicate():
                return
        pytest.fail('condition timed out; last status: ' + str(states[-1] if states else None))
    try:
        until(lambda: coordinator.policy.state == 'WAITING_FOR_AMBULANCE', 7.)
        assert requests[0] == (True, 'cuip_v2x_emergency_yield')
        assert len([r for r in requests if r[0]]) >= 2
        assert not any(not r[0] for r in requests)
        assert states[-1]['decision_policy'] == ('distance_with_optional_shoulder_screening'
                                                if enable_shoulder else 'distance_only')
        if enable_shoulder:
            assert any(s['state']=='SEARCHING_SHOULDER' for s in states)
            assert states[-1]['fallback_reason']
        assert states[-1]['inside_yield_radius'] is True
        # Lose the stream while holding. Distance growth without SRM must not release.
        emit_srm[0] = False
        until(lambda: states and 'SRM timeout' in states[-1]['reason'], 3.)
        assert coordinator.policy.active and stop_status.data
        # Reacquire outside the 150 m release radius, still stationary on the side.
        ambulance_y[0] = 200.
        emit_srm[0] = True
        until(lambda: coordinator.policy.passed and coordinator.release_checks_ready, 7.)
        assert not any(not r[0] for r in requests)  # clearance cannot bypass confirmation
        confirm_client = fixture.create_client(Trigger, '/v2x/emergency_yield/confirm_resume')
        until(confirm_client.service_is_ready, 2.)
        confirmation = confirm_client.call_async(Trigger.Request())
        until(confirmation.done, 2.)
        assert confirmation.result().success
        until(lambda: coordinator.policy.resumed, 7.)
        assert requests[-1] == (False, 'cuip_v2x_emergency_yield')
        assert not stop_status.data
        assert coordinator.saved_route_id == coordinator.route_id
        assert states[-1]['radius_clearance_confirmed']
        # The completed yield suppresses the same station: re-entry starts nothing.
        assert coordinator.retrigger.active and coordinator.retrigger.cause == 'completed'
        ambulance_y[0] = inside_y
        until(lambda: states and 're-trigger suppressed' in states[-1]['reason'], 3.)
        assert not coordinator.policy.active
        # A new encounter (stands in for retrigger.srm_silence_s without SRM).
        coordinator.retrigger.clear('new fixture encounter')
        # Reenter, then change the external route: radius exit cannot override it.
        coordinator.tracker.reset('new fixture encounter')
        until(lambda: coordinator.policy.state == 'WAITING_FOR_AMBULANCE', 7.)
        route.uuid.uuid[0] = 2
        route_pub.publish(route)
        until(lambda: coordinator.context_changed, 2.)
        releases = len([r for r in requests if not r[0]])
        ambulance_y[0] = 200.
        until(lambda: coordinator.policy.passed, 7.)
        assert stop_status.data and coordinator.policy.active
        assert len([r for r in requests if not r[0]]) == releases
        # Replace the ownership publisher without publishing a new sample. A
        # cached sample from its former endpoint must no longer authorize release.
        fixture.destroy_publisher(stop_pub)
        stop_pub = pub(IsStopped, '/control/vehicle_cmd_gate/is_stopped', True)
        until(lambda: not coordinator.adapter.seen_status, 2.)
        stop_pub.publish(stop_status)
        until(lambda: coordinator.adapter.seen_status, 2.)
        assert coordinator.context_changed
        assert len([r for r in requests if not r[0]]) == releases
        # Explicit recovery first inhibits the writer, then clears only its source.
        reset_client = fixture.create_client(Trigger, '/v2x/emergency_yield/prepare_reset')
        stop_client = fixture.create_client(SetStop, '/control/vehicle_cmd_gate/set_stop')
        future = reset_client.call_async(Trigger.Request())
        until(future.done, 2.)
        assert future.result().success and coordinator.actions_inhibited
        future = stop_client.call_async(SetStop.Request(stop=True, request_source='other_guard'))
        until(future.done, 2.)
        future = stop_client.call_async(SetStop.Request(stop=False, request_source='cuip_v2x_emergency_yield'))
        until(future.done, 2.)
        until(lambda:not coordinator.adapter.own_hold, 2.)
        before = len(requests)
        end = time.monotonic()+.5
        until(lambda:time.monotonic()>=end, 2.)
        assert len(requests) == before
        assert stop_status.data and stop_status.requested_sources == ['other_guard']
        print('ROS boundary verified:', requests, 'elapsed', round(time.monotonic()-started, 1))
    finally:
        fixture.destroy_timer(timer)
        executor.remove_node(coordinator); executor.remove_node(fixture)
        coordinator.destroy_node(); fixture.destroy_node(); executor.shutdown(); rclpy.shutdown()


def test_optional_shoulder_screening_monitoring_only_never_calls_services(monkeypatch):
    """Real DDS inputs and marker output; synthetic map, no vehicle or CARLA RPC."""
    from pathlib import Path
    from visualization_msgs.msg import MarkerArray
    from autoware_perception_msgs.msg import PredictedObjects
    from std_msgs.msg import Empty
    from test_shoulder_search import snapshot
    from ament_index_python.packages import get_package_share_directory
    config=Path(__file__).resolve().parents[1]/'config/emergency_yield.yaml'
    # The config no longer carries machine paths; resolve the limits as the launch file does.
    vehicle=Path(get_package_share_directory('sample_vehicle_description'))/'config/vehicle_info.param.yaml'
    planner=Path(get_package_share_directory('autoware_launch'))/(
        'config/planning/scenario_planning/lane_driving/behavior_planning/'
        'behavior_path_planner/goal_planner/goal_planner.param.yaml')
    rclpy.init(args=['--ros-args','--params-file',str(config),'-p','use_sim_time:=false',
        '-p','pull_over.enabled:=true','-p','execute_actions:=false',
        '-p','pull_over.vehicle_info_file:='+str(vehicle),
        '-p','pull_over.planner_parameters_file:='+str(planner),
        '-p','pull_over.detection_distance_m:=500.0','-p','yield_confirmation_s:=0.1',
        '-p','pull_over.ambulance_confirmation_sec:=0.1'])
    coordinator=EmergencyYieldNode()
    coordinator.projection=NS(verify_autoware_info=lambda msg:None,
        forward=lambda lat,lon:(-450.+4*(time.monotonic()-started),0.))
    fixture=rclpy.create_node('shoulder_monitor_fixture')
    executor=SingleThreadedExecutor();executor.add_node(coordinator);executor.add_node(fixture)
    latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    def pub(cls,topic,qos=10):return fixture.create_publisher(cls,topic,qos)
    info=pub(MapProjectorInfo,'/map/map_projector_info',latched)
    route=pub(LaneletRoute,'/planning/mission_planning/route',latched)
    mode=pub(OperationModeState,'/api/operation_mode/state',latched)
    state=pub(RouteState,'/api/routing/state',latched)
    map_pub=pub(String,'/v2x/emergency_yield/active_map',latched)
    heart=pub(Empty,'/v2x/emergency_yield/map_heartbeat')
    ego=pub(Odometry,'/localization/kinematic_state')
    objects=pub(PredictedObjects,'/perception/object_recognition/objects')
    srm=pub(String,'/v2x/srm')
    trajectory=pub(Trajectory,'/planning/scenario_planning/trajectory')
    calls=[]
    def stop(request,response):
        calls.append(request.stop);response.status.success=True;return response
    server=fixture.create_service(SetStop,'/control/vehicle_cmd_gate/set_stop',stop)
    statuses=[];markers=[]
    status_sub=fixture.create_subscription(String,'/v2x/emergency_yield/status',
        lambda msg:statuses.append(json.loads(msg.data)),10)
    marker_sub=fixture.create_subscription(MarkerArray,'/v2x/emergency_yield/shoulder_candidates',markers.append,10)
    active=snapshot()
    active['lanes']['1']['center'][0][0]=-500.
    active['lanes']['1']['polygon'][0][0]=-500.
    active['lanes']['1']['polygon'][3][0]=-500.
    wait_matched(executor, [info, route, mode, state, map_pub])
    map_pub.publish(String(data=json.dumps(active)))
    info.publish(MapProjectorInfo())
    mission=LaneletRoute();mission.header.frame_id='map';mission.goal_pose.position.x=490.
    for ident in (1,2):
        segment=LaneletSegment();segment.preferred_primitive=LaneletPrimitive(id=ident,primitive_type='lane')
        segment.primitives=[segment.preferred_primitive];mission.segments.append(segment)
    route.publish(mission)
    state.publish(RouteState(state=RouteState.SET))
    mode.publish(OperationModeState(mode=OperationModeState.AUTONOMOUS,
        is_autoware_control_enabled=True))
    started=time.monotonic();emit=[True]
    def feed():
        header=Odometry().header;header.frame_id='map';header.stamp=fixture.get_clock().now().to_msg()
        odom=Odometry();odom.header=header;odom.child_frame_id='base_link'
        odom.pose.pose.orientation.w=1.;odom.twist.twist.linear.x=3.;ego.publish(odom)
        predictions=PredictedObjects();predictions.header=header;objects.publish(predictions)
        path=Trajectory();path.header=header
        pt=TrajectoryPoint();pt.pose.orientation.w=1.;pt.longitudinal_velocity_mps=3.;path.points=[pt]
        trajectory.publish(path);heart.publish(Empty())
        if emit[0]:
            data=dict(intersection='fixture',vehicle_type='emergency',lat=35.,lon=-85.,
                request_type='preemptionRequest',srm={'value':['SignalRequestMessage',{
                'requestor':{'id':['stationID',19]},'requests':[{'request':{'inBoundLane':['lane',159],'signalGroup':2}}]}]})
            srm.publish(String(data=json.dumps(data)))
    timer=fixture.create_timer(.05,feed)
    def until(predicate,timeout=7.):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            executor.spin_once(timeout_sec=.02)
            if predicate():return
        pytest.fail('monitor fixture timeout: '+str(statuses[-1] if statuses else None))
    try:
        # Admission is distance-only, so a candidate can be selected before the
        # stop policy confirms the SRM; the original route is saved on activation.
        until(lambda: any(s.get('selected_shoulder_candidate') for s in statuses)
              and coordinator.policy.active)
        until(lambda: markers and any(m.type==m.TEXT_VIEW_FACING for m in markers[-1].markers))
        assert not calls
        assert statuses[-1]['planning_result']=='not_requested'
        assert statuses[-1]['selected_yield_behavior']=='observation_only'
        assert coordinator.saved_route_id==coordinator.route_id
        assert coordinator.count_publishers('/planning/mission_planning/route')==1
        emit[0]=False
        until(lambda:'SRM timeout' in statuses[-1]['reason'],3.)
        assert not calls and coordinator.policy.active and not coordinator.policy.passed
        # Malformed/stale perception, map invalidation and observer loss clear targets.
        assert not statuses[-1]['selected_shoulder_candidate']
        map_pub.publish(String(data='{"valid":false}'))
        until(lambda:coordinator.shoulder_search is None,2.)
        assert not calls
    finally:
        fixture.destroy_timer(timer)
        executor.remove_node(coordinator);executor.remove_node(fixture)
        coordinator.destroy_node();fixture.destroy_node();executor.shutdown();rclpy.shutdown()


def test_simulated_ros_clock_pause_and_jump_keep_active_stop_held():
    """Synthetic /clock only, execute_actions=false; no stop server or RPC."""
    from rosgraph_msgs.msg import Clock
    from builtin_interfaces.msg import Time
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true', '-p', 'execute_actions:=false'])
    coordinator = EmergencyYieldNode()
    fixture = rclpy.create_node('yield_clock_fixture', use_global_arguments=False)
    executor = SingleThreadedExecutor()
    executor.add_node(coordinator)
    executor.add_node(fixture)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    def pub(cls, topic, qos=10): return fixture.create_publisher(cls, topic, qos)
    clock = pub(Clock, '/clock')
    ego = pub(Odometry, '/localization/kinematic_state')
    srm = pub(String, '/v2x/srm')
    info = pub(MapProjectorInfo, '/map/map_projector_info', latched)
    route = pub(LaneletRoute, '/planning/mission_planning/route', latched)
    mode = pub(OperationModeState, '/api/operation_mode/state', latched)
    state = pub(RouteState, '/api/routing/state', latched)
    stop = pub(IsStopped, '/control/vehicle_cmd_gate/is_stopped', latched)
    def spin(seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end: executor.spin_once(timeout_sec=.01)
    wait_matched(executor, [info, route, mode, state, stop])
    projection = MapProjectorInfo(projector_type='TransverseMercator', vertical_datum='WGS84', scale_factor=1.)
    projection.map_origin.latitude, projection.map_origin.longitude = 35., -85.
    mission = LaneletRoute()
    mission.header.frame_id = 'map'
    section = LaneletSegment()
    section.preferred_primitive = LaneletPrimitive(id=1, primitive_type='lane')
    section.primitives = [section.preferred_primitive]
    mission.segments = [section]
    payload = dict(intersection='fixture', vehicle_type='emergency', lat=35., lon=-85.,
        request_type='preemptionRequest', srm={'value': ['SignalRequestMessage', {
        'requestor': {'id': ['stationID', 19]}, 'requests': [{'request': {
        'inBoundLane': ['lane', 159], 'signalGroup': 2}}]}]})
    def feed(t):
        stamp = Time(sec=int(t), nanosec=round((t-int(t))*1e9))
        clock.publish(Clock(clock=stamp))
        spin(.03)
        odom = Odometry()
        odom.header.frame_id = 'map'
        odom.header.stamp = stamp
        odom.child_frame_id = 'base_link'
        odom.pose.pose.orientation.w = 1.
        ego.publish(odom)
        srm.publish(String(data=json.dumps(payload)))
        spin(.12)
    try:
        spin(.3)
        info.publish(projection)
        route.publish(mission)
        mode.publish(OperationModeState(mode=OperationModeState.AUTONOMOUS,
                                        is_autoware_control_enabled=True))
        state.publish(RouteState(state=RouteState.SET))
        stop.publish(IsStopped())
        for i in range(12): feed(10.+i*.1)
        assert coordinator.policy.active
        assert coordinator.get_clock().now().nanoseconds == 11_100_000_000
        assert coordinator.adapter.last_request is None
        spin(1.2)  # Frozen /clock cannot hide a missing SRM stream or localization.
        assert coordinator.policy.active and not coordinator.policy.resumed
        assert not coordinator.observe(11.1).valid
        clock.publish(Clock(clock=Time(sec=1)))
        spin(.3)
        assert coordinator.context_changed and not coordinator.tracker.samples
        assert coordinator.policy.active and coordinator.adapter.last_request is None
    finally:
        executor.remove_node(coordinator)
        executor.remove_node(fixture)
        coordinator.destroy_node()
        fixture.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
