"""Live CARLA/Autoware stop-pass-resume runner. Never commands the ego in CARLA."""
import argparse
import collections
import copy
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import carla
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields
from rosidl_runtime_py.utilities import get_message
from std_srvs.srv import Trigger
from std_msgs.msg import String
from autoware_adapi_v1_msgs.srv import SetRoutePoints, ChangeOperationMode
from autoware_internal_planning_msgs.msg import VelocityLimit, VelocityLimitClearCommand
from tier4_control_msgs.srv import SetStop

from .srm_subscriber import parse_srm
from .road_geometry import RoadGeometry
from .projection import CarlaProjection

SOURCE = 'cuip_v2x_emergency_yield'
TEST_LIMIT_SOURCE = SOURCE + '_integration'


def json_value(msg):
    return message_to_ordereddict(msg)


class IntegrationRunner(Node):
    def __init__(self, args):
        super().__init__('cuip_emergency_yield_integration')
        self.args = args
        self.output = Path(args.output).resolve()
        self.output.mkdir(parents=True, exist_ok=True)
        self.stream = (self.output/'events.jsonl').open('w', buffering=1)
        self.latest = {}; self.receipts = {}; self.counts = collections.Counter()
        self.processes = []; self.subs = []; self.samples = []; self.failures = []
        self.checks = {}; self.initial_route = None
        self.previous_default = self.previous_limit = None
        self.limit_applied = False; self.external_limit_change = False
        self.ambulance_spawned = False; self.encounter_started = False; self.yield_statuses = []
        self.last_status_key = None; self.phase = 'inspection'
        self.wall_start = time.monotonic()
        self.initial_mode = None
        self.scope = 'diagnostic'
        self.limit_pub = self.create_publisher(VelocityLimit,
            '/planning/scenario_planning/max_velocity_default', self.latched())
        self.clear_pub = self.create_publisher(VelocityLimitClearCommand,
            '/planning/scenario_planning/clear_velocity_limit', self.latched())
        topics = {
            'active_map': ('/v2x/emergency_yield/active_map', 'std_msgs/msg/String', True),
            'mode': ('/api/operation_mode/state', 'autoware_adapi_v1_msgs/msg/OperationModeState', True),
            'route_state': ('/api/routing/state', 'autoware_adapi_v1_msgs/msg/RouteState', True),
            'route': ('/planning/mission_planning/route', 'autoware_planning_msgs/msg/LaneletRoute', True),
            'ego': ('/localization/kinematic_state', 'nav_msgs/msg/Odometry', False),
            'trajectory': ('/planning/scenario_planning/trajectory', 'autoware_planning_msgs/msg/Trajectory', False),
            'gate': ('/control/vehicle_cmd_gate/is_stopped', 'tier4_control_msgs/msg/IsStopped', True),
            'limit': ('/planning/scenario_planning/current_max_velocity', 'autoware_internal_planning_msgs/msg/VelocityLimit', True),
            'default_limit': ('/planning/scenario_planning/max_velocity_default', 'autoware_internal_planning_msgs/msg/VelocityLimit', True),
            'ambulance': ('/ambulance/status', 'cuip_carla_ambulance_interfaces/msg/AmbulanceStatus', True),
            'ambulance_state': ('/ambulance/state', 'cuip_carla_ambulance_interfaces/msg/AmbulanceState', False),
            'gnss': ('/ambulance/gnss', 'sensor_msgs/msg/NavSatFix', False),
            'srm': ('/v2x/srm', 'std_msgs/msg/String', False),
            'yield': ('/v2x/emergency_yield/status', 'std_msgs/msg/String', True),
            'control_mode': ('/vehicle/status/control_mode', 'autoware_vehicle_msgs/msg/ControlModeReport', False),
        }
        for key, (topic, kind, latched) in topics.items():
            qos = self.latched() if latched else QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.subs.append(self.create_subscription(get_message(kind), topic,
                lambda msg, k=key: self.received(k, msg), qos))
        self.client = carla.Client(args.host, args.port); self.client.set_timeout(3.)
        self.world = self.client.get_world(); self.cmap = self.world.get_map()
        self.last_frame = None
        self.stop_position = None
        self.stop_request_motion_evidence = None
        self.timer = self.create_timer(.2, self.record)

    @staticmethod
    def latched():
        return QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def event(self, kind, **data):
        row = dict(utc=datetime.now(timezone.utc).isoformat(), elapsed_s=time.monotonic()-self.wall_start,
                   kind=kind, phase=self.phase, **data)
        self.stream.write(json.dumps(row, allow_nan=False, default=str)+'\n')
        if kind in ('check', 'phase', 'error', 'service', 'launch', 'transition'):
            print(json.dumps(row, default=str), flush=True)

    def received(self, key, msg):
        self.latest[key] = msg
        self.receipts[key] = time.monotonic(); self.counts[key] += 1
        if key == 'default_limit' and self.limit_applied and msg.sender != TEST_LIMIT_SOURCE:
            self.external_limit_change = True
            self.event('error', reason='external publisher changed default speed limit during test', value=json_value(msg))
        if key == 'yield':
            data = json.loads(msg.data); self.yield_statuses.append(data)
            if (self.stop_request_motion_evidence is None and
                    (data.get('stop_service_request') or {}).get('stop')):
                self.stop_request_motion_evidence = dict(
                    ego_moving=self.ego_moving(),
                    ros_speed_mps=self.ego_speed(),
                    physical=self.samples[-1].get('ego_vehicle') if self.samples else None)
                self.event('yield_stop_motion_context', **self.stop_request_motion_evidence)
            self.event('yield_status', status=data)
            state = (data['state'], data.get('reason'), data.get('error'))
            if state != self.last_status_key:
                self.event('transition', state=data['state'], reason=data.get('reason'), error=data.get('error'))
                self.last_status_key = state
        elif key == 'srm':
            try:
                parsed = parse_srm(msg.data)
                self.event('srm', lat=parsed.lat, lon=parsed.lon, station_id=parsed.station_id)
            except ValueError as exc:
                self.event('error', reason='invalid live SRM: '+str(exc))
        elif key == 'gate':
            self.event('gate', state=json_value(msg))

    def pump(self, seconds):
        end = time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(self, timeout_sec=min(.05, max(0., end-time.monotonic())))

    def wait(self, predicate, timeout, description):
        end = time.monotonic()+timeout
        next_note = time.monotonic()+10
        while time.monotonic()<end:
            rclpy.spin_once(self, timeout_sec=.05)
            if predicate():
                return
            if time.monotonic()>next_note:
                self.event('phase', waiting=description, remaining_s=round(end-time.monotonic(), 1))
                next_note = time.monotonic()+10
        raise RuntimeError('timeout: '+description)

    def call(self, kind, service, request, timeout=12):
        actual = dict(self.get_service_names_and_types()).get(service, [])
        expected = kind.__module__.split('.')[0]+'/srv/'+kind.__name__
        if actual and expected not in actual:
            raise RuntimeError(f'{service} actual type {actual}, expected {expected}')
        client = self.create_client(kind, service)
        try:
            if not client.wait_for_service(timeout_sec=4):
                raise RuntimeError('service unavailable: '+service)
            future = client.call_async(request)
            self.wait(future.done, timeout, service+' response')
            response = future.result()
            self.event('service', service=service, request=json_value(request), response=json_value(response))
            success = response.success if hasattr(response, 'success') else response.status.success
            if not success:
                raise RuntimeError(service+' rejected: '+str(response))
            return response
        finally:
            self.destroy_client(client)

    def node_counts(self):
        return collections.Counter('/'+('/'.join((ns.strip('/'), name))).strip('/')
                                   for name,ns in self.get_node_names_and_namespaces())

    def ensure(self, node, command):
        count = self.node_counts()[node]
        if count > 1:
            raise RuntimeError('duplicate component: '+node)
        if count == 1:
            self.event('component', node=node, reused=True)
            return False
        log=(self.output/(node.strip('/')+'.log')).open('w')
        proc=subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.processes.append((node,proc,log))
        self.event('launch', node=node, command=command, pid=proc.pid)
        self.wait(lambda:self.node_counts()[node]==1 or proc.poll() is not None, 20, node+' startup')
        if proc.poll() is not None:
            raise RuntimeError(node+' exited, see component log')
        return True

    def stop_owned_component(self, node):
        for entry in list(self.processes):
            name,proc,log=entry
            if name != node:
                continue
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:proc.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=4)
            log.close()
            self.processes.remove(entry)

    def check(self, name, passed, **evidence):
        self.checks[name] = dict(result='PASS' if passed else 'FAIL', **evidence)
        self.event('check', name=name, **self.checks[name])
        if not passed:
            raise RuntimeError(name+' failed')

    def fresh(self, key, timeout=1.):
        return key in self.latest and time.monotonic()-self.receipts[key]<timeout

    def ego_speed(self):
        if not self.fresh('ego'):return 0.
        v=self.latest['ego'].twist.twist.linear
        return math.hypot(v.x,v.y)

    def ego_moving(self):
        # Map constraints may legitimately hold speed below 2 m/s. Require
        # fresh localization and independent physical motion, not a cruise speed.
        return bool(self.auto() and self.fresh('ego') and self.ego_speed()>.5
                    and self.samples
                    and self.samples[-1].get('ego_vehicle',{}).get('speed_mps',0)>.5)

    def ego_resumed(self):
        return (self.ego_moving() and self.stop_position is not None
                and math.dist(self.samples[-1]['ego_vehicle']['xy'],
                              self.stop_position)>1.)

    def ambulance_stopped(self):
        # A service callback publishes an invalid/default state while its next
        # snapshot is pending. Neither default zero nor stale data proves rest.
        if not self.fresh('ambulance_state'):
            return False
        state=self.latest['ambulance_state']
        if not state.measurement_valid or state.speed_mps>=.15:
            return False
        actors=[a for a in self.world.get_actors().filter('vehicle.*')
                if a.attributes.get('role_name')=='emergency_vehicle']
        if len(actors)!=1 or actors[0].id!=state.actor_id:
            return False
        velocity=actors[0].get_velocity()
        return math.sqrt(velocity.x**2+velocity.y**2+velocity.z**2)<.15

    def auto(self):
        m=self.latest.get('mode')
        return m is not None and m.mode==2 and m.is_autoware_control_enabled and not m.is_in_transition

    def record(self):
        row = dict(phase=self.phase)
        if self.fresh('ego'):
            e=self.latest['ego']; p=e.pose.pose.position
            row.update(ego_speed_mps=self.ego_speed(), ego_xy=[p.x,p.y], ros_time=e.header.stamp.sec+e.header.stamp.nanosec/1e9)
        if self.fresh('ambulance_state'):
            a=self.latest['ambulance_state'];p=a.pose.position
            row.update(ambulance_speed_mps=a.speed_mps if a.measurement_valid else None,
                       ambulance_xy=[p.x,p.y] if a.measurement_valid else None,
                       ambulance_state=a.status)
        if 'gate' in self.latest:row['stop_sources']=list(self.latest['gate'].requested_sources)
        row['autonomous']=self.auto()
        try:
            snapshot=self.world.get_snapshot()
            row['carla_frame']=snapshot.frame;row['carla_elapsed_s']=snapshot.timestamp.elapsed_seconds
            vehicles=self.world.get_actors().filter('vehicle.*')
            actors={role:[a for a in vehicles if a.attributes.get('role_name')==role]
                    for role in ('ego_vehicle','emergency_vehicle')}
            for role,items in actors.items():
                if len(items)==1:
                    actor=items[0];p=actor.get_location();v=actor.get_velocity();wp=self.cmap.get_waypoint(p)
                    row[role]=dict(actor_id=actor.id, blueprint=actor.type_id, xy=[p.x,p.y],
                        speed_mps=math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z), road_id=wp.road_id,
                        lane_id=wp.lane_id, s=wp.s, yaw=wp.transform.rotation.yaw)
        except Exception as exc:row['carla_error']=str(exc)
        self.samples.append(row);self.event('sample', sample=row)

    def apply_speed_limit(self):
        self.previous_default=copy.deepcopy(self.latest.get('default_limit'))
        self.previous_limit=copy.deepcopy(self.latest.get('limit'))
        if self.previous_limit is None:
            raise RuntimeError('cannot snapshot existing effective speed limit')
        (self.output/'speed_restore.json').write_text(json.dumps(dict(
            previous_default=json_value(self.previous_default) if self.previous_default else None,
            previous_effective=json_value(self.previous_limit), test_source=TEST_LIMIT_SOURCE), indent=2))
        msg=VelocityLimit();msg.max_velocity=self.args.ego_kmh/3.6;msg.sender=TEST_LIMIT_SOURCE
        msg.stamp=self.latest['ego'].header.stamp
        self.limit_applied=True;self.limit_pub.publish(msg)
        self.wait(lambda:'limit' in self.latest and abs(self.latest['limit'].max_velocity-msg.max_velocity)<.05,
                  8, 'effective 20 km/h speed limit')
        self.check('ego_speed_limit', True, requested_mps=msg.max_velocity,
                   observed=json_value(self.latest['limit']), baseline=json_value(self.previous_limit))

    def prepare_route(self):
        self.wait(lambda:'route_state' in self.latest and self.fresh('ego'),10,'localization and route state')
        if self.latest['route_state'].state==1:
            actors=[a for a in self.world.get_actors().filter('vehicle.*') if a.attributes.get('role_name')=='ego_vehicle']
            if len(actors)!=1:raise RuntimeError('unique ego actor required')
            wp=self.cmap.get_waypoint(actors[0].get_location())
            for _ in range(int(self.args.goal_distance/2)):
                options=wp.next(2.)
                if len(options)!=1:raise RuntimeError('goal road ambiguous; set a mission route through ADAPI or RViz')
                wp=options[0]
            t=wp.transform;req=SetRoutePoints.Request();req.header=self.latest['ego'].header
            req.option.allow_goal_modification=False
            req.goal.position.x,req.goal.position.y,req.goal.position.z=t.location.x,-t.location.y,t.location.z
            yaw=math.radians(-t.rotation.yaw);req.goal.orientation.z=math.sin(yaw/2);req.goal.orientation.w=math.cos(yaw/2)
            self.call(SetRoutePoints,'/api/routing/set_route_points',req)
        self.wait(lambda:'route' in self.latest and bool(self.latest['route'].segments)
                  and self.latest['route'].header.frame_id=='map' and self.latest['route_state'].state==2,12,'active mission route')
        self.initial_route=json_value(self.latest['route']);self.initial_route.pop('header')
        self.check('mission_route',True,segments=len(self.latest['route'].segments),route=self.initial_route)
        self.wait(lambda:self.fresh('trajectory') and any(p.longitudinal_velocity_mps>.5 for p in self.latest['trajectory'].points),15,'valid moving trajectory')
        self.check('trajectory',True,points=len(self.latest['trajectory'].points))

    def reset_stop(self):
        # Caller must first establish scene clearance, e.g. remove its own ambulance.
        count=self.node_counts()['/emergency_yield']
        if count>1:raise RuntimeError('duplicate yield coordinators; cannot establish single-writer reset')
        if count==1:
            end=time.monotonic()+8
            while True:
                try:
                    self.call(Trigger,'/v2x/emergency_yield/prepare_reset',Trigger.Request(),4)
                    break
                except RuntimeError:
                    if time.monotonic()>end:raise
                    self.pump(.25)
        self.wait(lambda:'gate' in self.latest,4,'stop ownership status')
        before=list(self.latest['gate'].requested_sources)
        self.call(SetStop,'/control/vehicle_cmd_gate/set_stop',SetStop.Request(stop=False, request_source=SOURCE))
        self.wait(lambda:SOURCE not in self.latest['gate'].requested_sources,5,'own STOP removal observed')
        self.check('stop_reset', True, sources_before=before,
                   sources_after=list(self.latest['gate'].requested_sources))

    def run(self):
        self.scope = 'preflight' if self.args.preflight_only else ('stop_recovery' if self.args.reset_stop else 'stop_pass_resume')
        self.pump(3)
        duplicates={k:v for k,v in self.node_counts().items() if v>1}
        self.check('unique_nodes',not duplicates,duplicates=duplicates)
        snapshot=self.world.get_snapshot();self.pump(.5);new=self.world.get_snapshot()
        self.check('carla', 'MLKEdney' in self.cmap.name and new.frame>snapshot.frame,
            map=self.cmap.name,version=self.client.get_server_version(),frame_before=snapshot.frame,frame_after=new.frame)
        ego=[a for a in self.world.get_actors().filter('vehicle.*') if a.attributes.get('role_name')=='ego_vehicle']
        self.check('ego_actor',len(ego)==1 and ego[0].type_id=='vehicle.chrysler.pacifica',actors=[(a.id,a.type_id) for a in ego])
        if self.args.reset_stop:
            if not self.args.confirm_scene_clear:raise RuntimeError('--reset-stop requires --confirm-scene-clear')
            self.reset_stop();return
        # Validate the physical adjacent lane before changing route, speed or AUTO.
        # Reuse an existing observer; remove only the temporary one we launch.
        observer = '/emergency_yield_map_observer'
        owned_observer = False
        try:
            if 'active_map' not in self.latest:
                owned_observer = self.ensure(observer, ['ros2','run','cuip_v2x_emergency_yield','map_observer'])
            self.wait(lambda:'active_map' in self.latest,12,'active native map')
            geometry=RoadGeometry(json.loads(self.latest['active_map'].data))
            waypoint=self.cmap.get_waypoint(ego[0].get_location());left=waypoint.get_left_lane()
            if left is None or left.lane_type!=carla.LaneType.Driving:
                self.check('map_direction_consistency',False,
                           reason='CARLA has no adjacent left driving lane at the ego')
            transform=left.transform;yaw=math.radians(-transform.rotation.yaw)
            x,y=transform.location.x,-transform.location.y
            heading_error=abs(math.remainder(math.radians(
                left.transform.rotation.yaw-waypoint.transform.rotation.yaw),2*math.pi))
            match=geometry.match(x,y,yaw)
            self.check('map_direction_consistency',heading_error<.6 and match is not None,
                       carla_road_id=left.road_id,carla_lane_id=left.lane_id,carla_heading_rad=yaw,
                       carla_adjacent_heading_error_rad=heading_error,
                       map_xy=[x,y],containing_lanelets=geometry.match_details(x,y,yaw),
                       matched_lanelet=match,mapped_road_count=len(geometry.lanes),
                       reason='left same-direction driving lane must be contained in a same-direction active-map lanelet')
        finally:
            if owned_observer:
                self.stop_owned_component(observer)
        if self.args.preflight_only:
            return
        if self.node_counts()['/autoware_carla_interface']==0:
            self.ensure('/autoware_carla_interface', ['bash', self.args.autoware_script])
            self.wait(lambda:self.fresh('ego'),60,'Autoware localization startup')
        self.initial_mode = self.latest.get('mode').mode if self.latest.get('mode') else None
        if 'gate' in self.latest and SOURCE in self.latest['gate'].requested_sources:
            raise RuntimeError('pre-existing yield STOP requires explicit scene-clear recovery')
        self.phase='route_readiness';self.prepare_route()
        self.apply_speed_limit()
        if not self.auto():
            self.wait(lambda:'mode' in self.latest and self.latest['mode'].is_autonomous_mode_available,15,'AUTO availability')
            self.call(ChangeOperationMode,'/api/operation_mode/change_to_autonomous',ChangeOperationMode.Request())
        self.wait(self.ego_moving,20,'actual ego autonomous movement')
        self.check('autoware_autonomous_motion',True,mode=json_value(self.latest['mode']),speed_mps=self.ego_speed())
        self.phase='components'
        self.ensure('/ambulance_sim',['ros2','launch','cuip_carla_ambulance','ambulance_sim.launch.py'])
        self.wait(lambda:'ambulance' in self.latest,12,'ambulance status')
        from rcl_interfaces.srv import GetParameters
        client=self.create_client(GetParameters,'/ambulance_sim/get_parameters')
        if not client.wait_for_service(timeout_sec=3):raise RuntimeError('ambulance configuration service unavailable')
        future=client.call_async(GetParameters.Request(names=['target_speed_mps','max_speed_mps','spawn_lane_mode']))
        self.wait(future.done,5,'effective ambulance speed configuration')
        values=future.result().values
        self.event('ambulance_configuration',target_speed_mps=values[0].double_value,max_speed_mps=values[1].double_value,spawn_lane_mode=values[2].string_value)
        self.destroy_client(client)
        if self.latest['ambulance'].actor_id:
            raise RuntimeError('existing ambulance actor: stop/remove through its owner before starting a new encounter')
        self.call(Trigger,'/ambulance/spawn',Trigger.Request());self.ambulance_spawned=True
        self.encounter_started=True
        self.pump(.5);self.record()
        row=self.samples[-1];e=row.get('ego_vehicle');a=row.get('emergency_vehicle')
        if not e or not a:raise RuntimeError('spawned actors not observable')
        angle=abs(math.remainder(math.radians(a['yaw']-e['yaw']),2*math.pi))
        separation=math.hypot(a['xy'][0]-e['xy'][0],a['xy'][1]-e['xy'][1])
        fwd=math.radians(e['yaw'])
        longitudinal=(a['xy'][0]-e['xy'][0])*math.cos(fwd)+(a['xy'][1]-e['xy'][1])*math.sin(fwd)
        self.check('ambulance_spawn',a['blueprint']=='vehicle.ford.ambulance' and angle<.5
                   and a['lane_id']!=e['lane_id'] and 75<separation<130 and longitudinal < -60,
                   ego=e,ambulance=a,separation_m=separation,longitudinal_m=longitudinal)
        self.ensure('/emergency_yield',['ros2','launch','cuip_v2x_emergency_yield',
                    'emergency_yield.launch.py','start_map_observer:=true'])
        self.wait(lambda:'yield' in self.latest,15,'yield status')
        existing=json.loads(self.latest['yield'].data)
        if existing.get('context_changed') or existing.get('own_stop_observed'):
            raise RuntimeError('existing yield hold/context requires explicit reset before this encounter')
        self.wait(lambda:'active_map' in self.latest,10,'active map for spawn alignment check')
        geometry=RoadGeometry(json.loads(self.latest['active_map'].data))
        actor=self.world.get_actor(a['actor_id']);transform=actor.get_transform()
        projection=CarlaProjection(self.cmap,carla.Location)
        geo=self.cmap.transform_to_geolocation(transform.location)
        x,y=projection.forward(geo.latitude,geo.longitude);yaw=math.radians(-transform.rotation.yaw)
        match=geometry.match(x,y,yaw)
        self.check('map_direction_consistency',match is not None,ambulance_map_xy=[x,y],
                   carla_heading_rad=yaw,containing_lanelets=geometry.match_details(x,y,yaw),
                   reason='CARLA same-direction ambulance lane must agree with active Lanelet2 before movement')
        self.ensure('/fake_v2x_srm_publisher',['ros2','launch','cuip_fake_v2x','fake_v2x_srm.launch.py'])
        self.wait(lambda:self.fresh('srm'),10,'live station-19 SRM')
        self.check('srm_received',True,station_id=parse_srm(self.latest['srm'].data).station_id)
        self.phase='approach'
        self.call(Trigger,'/ambulance/start',Trigger.Request())
        self.wait(lambda:self.fresh('ambulance_state') and self.latest['ambulance_state'].speed_mps>1.,15,'actual ambulance movement')
        self.check('ambulance_motion',True,speed_mps=self.latest['ambulance_state'].speed_mps)
        self.wait(lambda:any(s.get('closing_speed_mps') is not None and s['closing_speed_mps']>.5 and s.get('relative_position')=='behind' for s in self.yield_statuses),self.args.timeout,'reliable closing ambulance behind')
        valid=[v for v in self.yield_statuses if v.get('longitudinal_m') is not None and v['longitudinal_m'] < -2 and (v.get('closing_speed_mps') or 0)>.5]
        self.check('yield_tracking',bool(valid),first_valid_status=valid[0],last_valid_status=valid[-1])
        self.wait(lambda:any(s['state']=='STOPPING' and s.get('maneuver_accepted') and (s.get('stop_service_response') or {}).get('success') for s in self.yield_statuses),15,'accepted own stop')
        self.check('yield_decision',True)
        self.phase='stop_pass_resume'
        self.wait(lambda:SOURCE in self.latest['gate'].requested_sources and self.ego_speed()<.15
                  and self.samples[-1].get('ego_vehicle',{}).get('speed_mps',99)<.15,20,'physical ego stop with own request')
        self.stop_position=self.samples[-1]['ego_vehicle']['xy']
        context=self.stop_request_motion_evidence or {}
        self.check('ego_physical_stop',bool(context.get('ego_moving')),
                   speed_mps=self.ego_speed(),carla=self.samples[-1]['ego_vehicle'],
                   pre_request_motion=context,
                   reason='ego must be moving at the yield request and then physically stop')
        self.wait(lambda:any(s.get('ambulance_has_passed') for s in self.yield_statuses),self.args.timeout,'ambulance physically ahead and pass confirmed')
        self.record();sample=self.samples[-1];e=sample.get('ego_vehicle');a=sample.get('emergency_vehicle')
        if not e or not a:raise RuntimeError('actors unavailable for physical passage validation')
        heading=math.radians(e['yaw']);ahead=(a['xy'][0]-e['xy'][0])*math.cos(heading)+(a['xy'][1]-e['xy'][1])*math.sin(heading)
        self.check('ambulance_pass',ahead>30,physical_longitudinal_m=ahead,ego=e,ambulance=a,status=json.loads(self.latest['yield'].data))
        self.wait(lambda:SOURCE not in self.latest['gate'].requested_sources and any(s.get('normal_driving_resumed') for s in self.yield_statuses),15,'automatic own STOP release')
        self.check('automatic_release',True,gate=json_value(self.latest['gate']))
        self.wait(self.ego_resumed,20,
                  'physical autonomous ego motion over one metre after release')
        current=json_value(self.latest['route']);current.pop('header')
        position=self.samples[-1]['ego_vehicle']['xy'];moved=math.hypot(position[0]-self.stop_position[0],position[1]-self.stop_position[1])
        self.check('physical_resume',current==self.initial_route and moved>1.,ego_speed_mps=self.ego_speed(),
                   carla=self.samples[-1]['ego_vehicle'],moved_since_stop_m=moved,route_preserved=current==self.initial_route)
        self.pump(1.)

    def cleanup(self):
        self.phase='cleanup'
        if (self.failures or self.initial_mode == 1) and self.auto():
            try:
                self.call(ChangeOperationMode,'/api/operation_mode/change_to_stop',ChangeOperationMode.Request())
                self.wait(lambda:self.ego_speed()<.15,15,'ego standstill during cleanup')
            except Exception as exc:
                self.failures.append('ego cleanup stop: '+str(exc))
                self.event('error',reason=self.failures[-1])
        # Finish/fail the encounter before clearing anything. Only remove an actor
        # spawned by this run through its controller's supported lifecycle services.
        if self.ambulance_spawned:
            try:
                self.call(Trigger,'/ambulance/stop',Trigger.Request())
                self.wait(self.ambulance_stopped,12,'valid physical ambulance standstill for cleanup')
                self.record()
                self.check('cleanup_ambulance_standstill',self.ambulance_stopped(),
                           measured=json_value(self.latest['ambulance_state']),
                           physical=self.samples[-1].get('emergency_vehicle'))
                self.call(Trigger,'/ambulance/remove',Trigger.Request())
                self.ambulance_spawned=False
            except Exception as exc:
                self.failures.append('ambulance cleanup: '+str(exc))
                self.event('error',reason=self.failures[-1])
        for name,_,_ in list(reversed(self.processes)):
            self.stop_owned_component(name)
        self.pump(.5)
        # After removal, a failed test may safely clear its own latched stop.
        if self.encounter_started and not self.ambulance_spawned and 'gate' in self.latest and SOURCE in self.latest['gate'].requested_sources:
            try:self.reset_stop()
            except Exception as exc:
                self.failures.append('own STOP cleanup: '+str(exc))
                self.event('error',reason=self.failures[-1])
        if self.limit_applied:
            if self.external_limit_change:
                self.event('error',reason='speed restore skipped: external user limit superseded test')
            else:
                try:
                    self.limit_applied=False
                    if self.previous_default is not None:
                        self.limit_pub.publish(self.previous_default)
                    else:
                        self.clear_pub.publish(VelocityLimitClearCommand(command=True,sender='api'))
                    self.wait(lambda:'limit' in self.latest and abs(self.latest['limit'].max_velocity-self.previous_limit.max_velocity)<.05,5,'original effective speed limit restoration')
                    self.event('speed_restored',previous_effective=json_value(self.previous_limit), observed=json_value(self.latest['limit']))
                except Exception as exc:
                    self.failures.append('speed restore: '+str(exc))
                    self.event('error',reason=self.failures[-1])
        for name in ('unique_nodes','carla','ego_actor','mission_route','trajectory','ego_speed_limit',
                     'autoware_autonomous_motion','ambulance_spawn','map_direction_consistency',
                     'srm_received','ambulance_motion','yield_tracking','yield_decision',
                     'ego_physical_stop','ambulance_pass','automatic_release','physical_resume'):
            self.checks.setdefault(name,dict(result='NOT TESTED'))
        preflight=getattr(self.args,'preflight_only',False)
        report=dict(result='FAIL' if self.failures else ('NOT TESTED' if preflight else 'PASS'),
                    scope=self.scope,failures=self.failures,checks=self.checks,
                    message_counts=dict(self.counts),elapsed_s=time.monotonic()-self.wall_start)
        (self.output/'result.json').write_text(json.dumps(report,indent=2))
        self.event('result',report=report)
        self.stream.close()


def main(args=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',default='/tmp/cuip_yield_integration_'+datetime.now().strftime('%Y%m%d_%H%M%S'))
    parser.add_argument('--host',default='127.0.0.1');parser.add_argument('--port',type=int,default=2950)
    parser.add_argument('--ego-kmh',type=float,default=20.);parser.add_argument('--goal-distance',type=float,default=300.)
    parser.add_argument('--timeout',type=float,default=70.)
    parser.add_argument('--autoware-script',default='/home/gazi/cuip_aai_ws/src/v2x_emergency_ws/run_autoware_center_pass_sim.sh')
    parser.add_argument('--preflight-only',action='store_true',help='Read-only CARLA/map alignment check; no vehicle commands.')
    parser.add_argument('--reset-stop',action='store_true');parser.add_argument('--confirm-scene-clear',action='store_true')
    options=parser.parse_args(args)
    if not (0 < options.ego_kmh <= 30 and 5 <= options.timeout <= 180 and 20 <= options.goal_distance <= 1000):
        parser.error('require ego speed (0,30] km/h, timeout 5..180 s, goal distance 20..1000 m')
    rclpy.init()
    try:
        runner=IntegrationRunner(options)
    except Exception as exc:
        output=Path(options.output);output.mkdir(parents=True,exist_ok=True)
        report=dict(result='FAIL',failures=['runner initialization: '+str(exc)])
        (output/'result.json').write_text(json.dumps(report,indent=2))
        print(json.dumps(report),flush=True)
        if rclpy.ok():rclpy.shutdown()
        raise SystemExit(1)
    try:
        runner.run()
    except (Exception,KeyboardInterrupt) as exc:
        runner.failures.append(str(exc) or 'interrupted');runner.event('error',reason=runner.failures[-1])
    finally:
        runner.cleanup();runner.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    if runner.failures:raise SystemExit(1)


if __name__=='__main__':main()
