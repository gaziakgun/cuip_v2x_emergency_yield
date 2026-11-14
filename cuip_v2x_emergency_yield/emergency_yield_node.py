"""V2X coordinator: Autoware retains all control and trajectory generation."""
import copy
import hashlib
import json
import math
import time
from shapely.errors import ShapelyError

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from autoware_perception_msgs.msg import PredictedObjects
from autoware_map_msgs.msg import MapProjectorInfo
from autoware_planning_msgs.msg import LaneletRoute, Trajectory
from autoware_adapi_v1_msgs.msg import OperationModeState, RouteState
from tier4_control_msgs.msg import IsStopped

from .srm_subscriber import parse_srm
from .emergency_tracker import EmergencyTracker
from .map_info_projection import MapInfoProjection
from .yield_decision import Config, Observation
from .autoware_adapter import AutowareAdapter
from .shoulder_search import (
    SearchConfig, ShoulderSearch, load_limits, relative_motion, geometry_status, PLANNING_BLOCKER)
from .shoulder_policy import ShoulderYieldDecision
from .native_bridge import NativeBridge, DEFAULTS as NATIVE_DEFAULTS
from .safety_diagnostics import (status_fields as safety_status_fields,
                                 candidate_key as safety_candidate_key, legacy_payload,
                                 unavailable_status as unavailable_safety_status)


def fingerprint(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


class EmergencyYieldNode(Node):
    def __init__(self):
        super().__init__('emergency_yield')
        defaults = dict(Config().__dict__, srm_topic='/v2x/srm', station_id=19,
                        srm_timeout_s=1., control_update_rate_hz=10., preferred_shoulder_side='right',
                        ego_topic='/localization/kinematic_state',
                        route_topic='/planning/mission_planning/route',
                        trajectory_topic='/planning/scenario_planning/trajectory',
                        stop_service='/control/vehicle_cmd_gate/set_stop',
                        request_source='cuip_v2x_emergency_yield', projection_mode='carla_gnss',
                        input_timeout_s=1., execute_actions=False)
        defaults.update({'pull_over.enabled': False, 'pull_over.detection_distance_m': 150.,
                         'pull_over.preferred_shoulder_side': 'right',
                         'pull_over.ambulance_confirmation_sec': .5,
                         'pull_over.fallback_to_in_lane_stop': True,
                         'pull_over.publish_candidates': True,
                         'pull_over.vehicle_info_file': '', 'pull_over.planner_parameters_file': '',
                         'pull_over.objects_topic': '/perception/object_recognition/objects',
                         'pull_over.map_timeout_s': 3.})
        defaults.update({'pull_over.'+k: v for k,v in SearchConfig().__dict__.items()})
        defaults.update(NATIVE_DEFAULTS)
        self.p = {key: self.declare_parameter(key, value).value for key, value in defaults.items()}
        for key in ('srm_timeout_s', 'control_update_rate_hz', 'input_timeout_s'):
            if not math.isfinite(self.p[key]) or self.p[key] <= 0:
                raise ValueError(key + ' must be finite and positive')
        if type(self.p['station_id']) is not int or not 0 <= self.p['station_id'] <= 4294967295:
            raise ValueError('invalid station_id')
        if self.p['projection_mode'] not in MapInfoProjection.MODES:
            raise ValueError('invalid projection_mode')
        if self.p['preferred_shoulder_side'] != 'right':
            raise ValueError('only right-side policy is supported; shoulder execution is unavailable')
        self.search_config = SearchConfig(**{key: self.p['pull_over.'+key]
                                            for key in SearchConfig.__dataclass_fields__})
        if self.p['pull_over.preferred_shoulder_side'] != 'right':
            raise ValueError('only native right-side shoulder screening is supported')
        for key in ('pull_over.detection_distance_m', 'pull_over.ambulance_confirmation_sec', 'pull_over.map_timeout_s'):
            if not math.isfinite(self.p[key]) or self.p[key] <= 0:
                raise ValueError(key+' must be finite and positive')
        policy_config = {key: self.p[key] for key in Config.__dataclass_fields__}
        if self.p['pull_over.enabled']:
            policy_config.update(yield_trigger_distance_m=self.p['pull_over.detection_distance_m'],
                                 yield_confirmation_s=self.p['pull_over.ambulance_confirmation_sec'])
        if self.p['native_pull_over.enabled']:
            # Native confirmation and its unchanged-route fallback must use the
            # same radius; a smaller legacy radius must not veto a critical stop.
            policy_config.update(yield_trigger_distance_m=self.p['native_pull_over.yield_radius_m'],
                yield_confirmation_s=self.p['native_pull_over.confirmation_s'],
                passed_confirmation_s=self.p['native_pull_over.passed_confirmation_s'],
                stopped_confirmation_s=self.p['native_pull_over.stopped_confirmation_s'])
        self.policy = ShoulderYieldDecision(Config(**policy_config),
            self.p['pull_over.enabled'] and not self.p['native_pull_over.enabled'],
            self.search_config.minimum_ambulance_distance_m, self.p['pull_over.fallback_to_in_lane_stop'])
        self.shoulder_search = None
        self.shoulder_map_id = None
        self.map_receipt = -math.inf
        self.objects = None
        self.objects_receipt = -math.inf
        self.shoulder_limits = None
        self.shoulder_error = ''
        self.shoulder_result = {}
        self.motion = {}
        self.screening_enabled = self.p['pull_over.enabled'] or self.p['native_pull_over.enabled']
        if not 0 < self.p['native_pull_over.maximum_path_gap_m'] <= 1.:
            raise ValueError('native maximum path gap must be positive and <=1 m')
        if self.screening_enabled:
            try:
                self.shoulder_limits = load_limits(self.p['pull_over.vehicle_info_file'],
                                                  self.p['pull_over.planner_parameters_file'])
            except (OSError, KeyError, TypeError, ValueError) as exc:
                self.shoulder_error = 'vehicle/planner limits unavailable: '+str(exc)
        self.tracker = EmergencyTracker(timeout=self.p['srm_timeout_s'])
        self.adapter = AutowareAdapter(self, self.p['stop_service'], self.p['request_source'])
        self.projection = self.info = self.route = self.mode = self.route_state = None
        self.ego = self.trajectory = None
        self.ego_receipt = self.trajectory_receipt = self.srm_receipt = -math.inf
        self.map_id = self.route_id = self.saved_route_id = self.saved_map_id = None
        self.saved_route = None
        self.context_changed = False
        self.last_ros_time = None
        self.last_srm = None
        self.parse_error = self.projection_error = ''
        self.last_log = None
        self.track_estimate = None
        self.last_generation = 0
        self.actions_inhibited = False
        self.mode_receipt = self.route_state_receipt = self.stop_receipt = -math.inf
        self.state_topics = dict(route=self.p['route_topic'], info='/map/map_projector_info',
            mode='/api/operation_mode/state', route_state='/api/routing/state',
            stop='/control/vehicle_cmd_gate/is_stopped')
        self.state_gids = {key: None for key in self.state_topics}
        self.resume_confirmed = False
        self.resume_binding = ()
        self.native = NativeBridge(self) if self.p['native_pull_over.enabled'] else None
        self.confirm_service = self.create_service(
            Trigger, '/v2x/emergency_yield/confirm_resume', self.confirm_resume)
        self.reset_service = self.create_service(
            Trigger, '/v2x/emergency_yield/prepare_reset', self.prepare_reset)
        self.subs = []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        def sub(cls, topic, callback, qos=latched):
            self.subs.append(self.create_subscription(cls, topic, callback, qos))
        sub(String, self.p['srm_topic'], self.on_srm, sensor)
        sub(Odometry, self.p['ego_topic'], self.on_ego, sensor)
        sub(Trajectory, self.p['trajectory_topic'], self.on_trajectory, sensor)
        sub(LaneletRoute, self.p['route_topic'], self.on_route)
        sub(MapProjectorInfo, '/map/map_projector_info', self.on_info)
        sub(OperationModeState, '/api/operation_mode/state', self.on_mode)
        sub(RouteState, '/api/routing/state', self.on_route_state)
        sub(IsStopped, '/control/vehicle_cmd_gate/is_stopped', self.on_stop)
        if self.screening_enabled:
            from std_msgs.msg import Empty
            sub(String, '/v2x/emergency_yield/active_map', self.on_active_map)
            sub(Empty, '/v2x/emergency_yield/map_heartbeat',
                lambda msg: setattr(self, 'map_receipt', time.monotonic()), 10)
            sub(PredictedObjects, self.p['pull_over.objects_topic'], self.on_objects, sensor)
        self.candidate_pub = self.create_publisher(MarkerArray, '/v2x/emergency_yield/shoulder_candidates', latched)
        self.status_pub = self.create_publisher(String, '/v2x/emergency_yield/status', latched)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(1/self.p['control_update_rate_hz'], self.tick, clock=self.steady)
        self.get_logger().info(
            f'Distance-only SRM policy; stop inside {self.policy.c.yield_trigger_distance_m:g} m, '
            'release outside the same radius; per-source moderate stop')

    def on_active_map(self, msg):
        try:
            snapshot = json.loads(msg.data)
            if not isinstance(snapshot,dict):raise ValueError('map snapshot must be an object')
            search = ShoulderSearch(snapshot, self.search_config)
            ident = fingerprint(snapshot)
            if (self.policy.active or self.native and self.native.policy.owns_maneuver) and self.shoulder_map_id != ident:
                self.context_changed = True
            self.shoulder_map_id = ident
            self.shoulder_search = search
            self.map_receipt = time.monotonic()
        except (ValueError, KeyError, TypeError) as exc:
            self.shoulder_search = None
            self.shoulder_error = 'active shoulder map unavailable: '+str(exc)
            if self.policy.active or self.native and self.native.policy.owns_maneuver:
                self.context_changed = True

    def on_objects(self, msg):
        self.objects, self.objects_receipt = msg, time.monotonic()

    def obstacle_regions(self, now):
        self.occupancy_safety = dict(status='WAIT', reason='Fresh occupancy message is unavailable',
            evidence={}, ros_now=now, receipt=time.monotonic())
        if not self.fresh(self.objects, self.objects_receipt, now):
            return None
        regions = []
        for obj in self.objects.objects:
            shape = obj.shape
            if shape.type == shape.POLYGON:
                radius = max((math.hypot(p.x,p.y) for p in shape.footprint.points), default=0.)
            else:
                radius = math.hypot(shape.dimensions.x,shape.dimensions.y)/2
            poses = [obj.kinematics.initial_pose_with_covariance.pose]
            for path in obj.kinematics.predicted_paths:
                poses.extend(path.path)
            if not math.isfinite(radius) or radius <= 0 or any(
                    not math.isfinite(v) for p in poses for v in (p.position.x,p.position.y)):
                self.occupancy_safety.update(status='REJECT',
                    reason='Occupancy input has invalid dimensions or nonfinite predicted positions',
                    evidence=dict(bounding_radius_m=radius))
                return None
            # Bounding disk encloses the complete predicted sweep, including between
            # samples and all orientations; conservative rejection of the whole region.
            x = sum(p.position.x for p in poses)/len(poses)
            y = sum(p.position.y for p in poses)/len(poses)
            radius += max(math.hypot(p.position.x-x,p.position.y-y) for p in poses)
            regions.append((x,y,radius+self.search_config.boundary_margin_m))
        self.occupancy_safety.update(status='OK',reason='Fresh occupancy regions constructed',
                                    evidence=dict(region_count=len(regions)))
        return regions

    def evaluate_shoulders(self, now, observation):
        self.motion = {}
        if not self.screening_enabled:
            self.shoulder_result = dict(reason='pull_over_disabled', candidates=[], selected=None,
                                        **geometry_status())
            return
        reason = ''
        if self.shoulder_search is None or time.monotonic()-self.map_receipt > self.p['pull_over.map_timeout_s']:
            reason = 'active_map_or_observer_heartbeat_unavailable'
        elif not observation.valid or not observation.route_ready:
            reason = 'fresh_ambulance_localization_and_route_required'
        elif not self.shoulder_limits:
            reason = self.shoulder_error
        if reason:
            self.shoulder_result = dict(reason=reason, candidates=[], selected=None,
                                        **geometry_status(reasons=[reason]))
        else:
            p = self.ego.pose.pose.position
            q = self.ego.pose.pose.orientation
            norm = q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
            if not math.isfinite(norm) or abs(norm-1.) > .01:
                self.shoulder_result = dict(reason='invalid_ego_orientation', candidates=[], selected=None,
                                            **geometry_status(reasons=['invalid_ego_orientation']))
            else:
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                ids = [s.preferred_primitive.id for s in self.route.segments]
                self.motion = relative_motion(self.shoulder_search, self.tracker.estimate(now),p,yaw,
                                              self.ego.twist.twist.linear.x, observation.distance,
                                              route_ids=ids)
                goal = self.route.goal_pose.position
                self.shoulder_result = self.shoulder_search.evaluate(ids,
                    (p.x,p.y,yaw,observation.ego_speed), (goal.x,goal.y), self.motion,
                    self.shoulder_limits, self.obstacle_regions(now),
                    geometry_observation=observation,
                    detection_radius_m=self.policy.c.yield_trigger_distance_m)
        self.policy.search_reason = self.shoulder_result['reason']
        if self.p['pull_over.publish_candidates']:
            self.publish_candidates()

    def publish_candidates(self):
        markers = MarkerArray()
        clear = Marker(); clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        for index, row in enumerate(self.shoulder_result.get('candidates', [])):
            lane = self.shoulder_search.shoulders.get(row['lanelet_id']) if self.shoulder_search else None
            if lane is None:
                continue
            marker = Marker(); marker.header.frame_id = 'map'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'shoulder_screening'; marker.id = index*2
            marker.type = Marker.LINE_STRIP; marker.action = Marker.ADD
            marker.pose.orientation.w = 1.; marker.scale.x = .15
            marker.color.a = .9
            marker.color.r = 0. if row['accepted'] else 1.
            marker.color.g = 1. if row['accepted'] else .2
            marker.lifetime.sec = 2
            z = self.ego.pose.pose.position.z if self.ego else 0.
            marker.points = [Point(x=float(x),y=float(y),z=z+.2)
                             for x,y in lane['polygon']+lane['polygon'][:1]]
            markers.markers.append(marker)
            if row['target']:
                target = copy.deepcopy(marker); target.id += 1
                target.type = Marker.TEXT_VIEW_FACING; target.points = []
                target.pose.position = Point(x=row['target']['x'],y=row['target']['y'],z=z+2.)
                target.scale.z = .8
                target.text = f"{row['lanelet_id']}: {row['route_distance_m']:.1f} m; screening only"
                if row.get('native_lane_type') == 'parking':
                    target.text += '; simulation parking refuge'
                if row == self.shoulder_result.get('selected'):
                    target.text += '; selected'
                markers.markers.append(target)
        self.candidate_pub.publish(markers)

    def state_endpoint(self, key):
        endpoints = self.get_publishers_info_by_topic(self.state_topics[key])
        if len(endpoints) != 1:
            return None
        endpoint = endpoints[0]
        gid = tuple(endpoint.endpoint_gid)
        if (not any(gid) or endpoint.qos_profile.reliability != ReliabilityPolicy.RELIABLE
                or endpoint.qos_profile.durability != DurabilityPolicy.TRANSIENT_LOCAL):
            return None
        return gid

    def invalidate_state(self, key):
        self.clear_resume_confirmation()
        if self.policy.active or self.native and self.native.policy.owns_maneuver:
            self.context_changed = True
        if key == 'stop':
            self.adapter.invalidate_status()
        else:
            setattr(self, key, None)
        self.state_gids[key] = None

    def accept_state(self, key):
        gid = self.state_endpoint(key)
        previous = self.state_gids[key]
        if previous is not None and previous != gid:
            self.invalidate_state(key)
        if gid is None:
            return False
        self.state_gids[key] = gid
        return True

    def state_sessions_ready(self):
        ready = True
        for key, previous in list(self.state_gids.items()):
            if previous is None:
                ready = False  # Initial event acquisition has no prior context to lose.
            elif self.state_endpoint(key) != previous:
                self.invalidate_state(key)
                ready = False
        return ready

    def clear_resume_confirmation(self):
        self.resume_confirmed = False
        self.resume_binding = ()

    def routing_settled(self):
        return self.native is None or (self.native.router.future is None and
            not any(o.state == 'unknown' for o in self.native.router.ledger.values()))

    def legacy_fallback(self):
        if self.native is None:
            return True
        f, router = self.native.policy, self.native.router
        return (f.state == 'FALLBACK_STOP' and not f.route_attempted and f.mission is None
                and router.outcome is None and not router.ledger)

    def confirm_resume(self, request, response):
        # Permission only: effects remain in the ordinary, continuously gated tick.
        self.clear_resume_confirmation()
        now = self.get_clock().now().nanoseconds/1e9
        observation = self.observe(now)
        eligible = bool(observation.valid and observation.distance > self.policy.c.yield_trigger_distance_m
            and self.release_checks_ready and self.adapter.hold_confirmed
            and self.routing_settled() and self.p['execute_actions'] and not self.actions_inhibited
            and self.count_publishers('/v2x/emergency_yield/status') == 1
            and (self.native is None or not self.p['native_pull_over.dry_run']))
        response.success = False
        if eligible and self.legacy_fallback():
            response.success = (self.policy.active and self.policy.state == 'WAITING_FOR_AMBULANCE'
                                and self.policy.passed)
        elif eligible and self.native:
            try:
                native = self.native.make_input(now, observation)
                response.success = self.native.policy.can_confirm_resume(native)
                if response.success:
                    self.resume_binding = self.native.policy.resume_context(native)
            except (ValueError, KeyError, TypeError, OverflowError, ShapelyError):
                response.success = False
        self.resume_confirmed = response.success
        response.message = ('resume confirmed for this encounter; continuous gates still apply'
            if response.success else 'resume refused: require confirmed clearance, own stop and ready unchanged context')
        return response

    def prepare_reset(self, request, response):
        # Explicit operator recovery latches inhibition before checking pending RPC.
        self.actions_inhibited = True
        response.success = self.adapter.future is None and not self.adapter.outcome_unknown and (self.native is None or
            self.native.router.future is None and not any(o.state=='unknown' for o in self.native.router.ledger.values()))
        if self.native and self.native.policy.owns_maneuver and self.native.policy.state != 'COMPLETED':
            response.success = False
        response.message = ('actions inhibited; no pending stop RPC; own source may now be released'
                            if response.success else
                            'actions inhibited; pending/unknown RPC or uncompleted native mission prevents release')
        return response

    def on_info(self, msg):
        if not self.accept_state('info'):
            return
        try:
            if self.projection is None:
                self.projection = MapInfoProjection(
                    msg, self.p['projection_mode']
                )
            else:
                self.projection.verify_autoware_info(msg)
            ident = fingerprint(message_to_ordereddict(msg))
            if (self.policy.active or self.native and self.native.policy.owns_maneuver) and self.saved_map_id != ident:
                self.context_changed = True
            self.map_id = ident
            self.info = msg
            self.projection_error = ''
        except (ValueError, ImportError) as exc:
            self.info = None
            self.projection_error = str(exc)
            if self.policy.active or self.native and self.native.policy.owns_maneuver:
                self.context_changed = True

    def on_srm(self, msg):
        try:
            srm = parse_srm(msg.data, self.p['station_id'])
            if self.projection is None or self.info is None:
                return
            x, y = self.projection.forward(srm.lat, srm.lon)
            self.tracker.update(self.get_clock().now().nanoseconds/1e9, x, y)
            self.srm_receipt = time.monotonic()
            self.last_srm = srm
            self.parse_error = ''
        except ValueError as exc:
            self.parse_error = str(exc)

    def on_ego(self, msg):
        self.ego, self.ego_receipt = msg, time.monotonic()

    def on_trajectory(self, msg):
        self.trajectory, self.trajectory_receipt = msg, time.monotonic()

    def on_route(self, msg):
        if not self.accept_state('route'):
            return
        data = message_to_ordereddict(msg)
        data.pop('header', None)
        ident = fingerprint(data)
        if self.route_id is not None and ident != self.route_id:
            self.clear_resume_confirmation()
        if self.policy.active and self.saved_route_id != ident:
            self.context_changed = True
        self.route, self.route_id = msg, ident
        if self.native:self.native.on_route()

    def on_mode(self, msg):
        if not self.accept_state('mode'):
            return
        self.mode = msg
        self.mode_receipt = time.monotonic()
        if (self.policy.active or self.native and self.native.policy.owns_maneuver) and not self.autonomous():
            self.context_changed = True

    def on_route_state(self, msg):
        if not self.accept_state('route_state'):
            return
        self.route_state = msg
        self.route_state_receipt = time.monotonic()
        if self.policy.active and msg.state != RouteState.SET:
            self.context_changed = True

    def on_stop(self, msg):
        if not self.accept_state('stop'):
            return
        self.stop_receipt = time.monotonic()
        self.adapter.observe(msg)
        if not self.adapter.seen_status:
            self.invalidate_state('stop')
        if self.native and self.native.policy.owns_maneuver:
            return
        if self.adapter.seen_status and self.adapter.own_hold and not self.policy.active:
            self.policy.adopt_hold()
            # After a coordinator restart, route ownership context is unknown.
            self.context_changed = True

    def autonomous(self):
        return (self.mode is not None and self.mode.mode == OperationModeState.AUTONOMOUS
                and self.mode.is_autoware_control_enabled and not self.mode.is_in_transition)

    def fresh(self, msg, receipt, now):
        if msg is None or time.monotonic()-receipt > self.p['input_timeout_s']:
            return False
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        return msg.header.frame_id == 'map' and -.05 <= now-stamp <= self.p['input_timeout_s']

    def trajectory_ready(self, now):
        if not self.fresh(self.trajectory, self.trajectory_receipt, now):
            return False
        points = self.trajectory.points
        if len(points) < 2:
            return False
        # A positive velocity somewhere in the history, or a nonfinite pose, is
        # not evidence of a usable current forward trajectory.
        for point in points:
            p, q = point.pose.position, point.pose.orientation
            if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w,
                                                 point.longitudinal_velocity_mps,
                                                 point.lateral_velocity_mps, point.acceleration_mps2,
                                                 point.heading_rate_rps, point.front_wheel_angle_rad,
                                                 point.rear_wheel_angle_rad)):
                return False
            if abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.) > .01:
                return False
        ego = self.ego.pose.pose.position
        index = min(range(len(points)), key=lambda i: math.hypot(
            points[i].pose.position.x-ego.x, points[i].pose.position.y-ego.y))
        nearest = points[index]
        if math.hypot(nearest.pose.position.x-ego.x, nearest.pose.position.y-ego.y) >= 3.:
            return False
        return nearest.longitudinal_velocity_mps > .2 and any(
            math.hypot(pt.pose.position.x-nearest.pose.position.x,
                       pt.pose.position.y-nearest.pose.position.y) > .1
            and pt.longitudinal_velocity_mps > .2 for pt in points[index+1:])

    def observe(self, now):
        self.track_estimate = None
        sessions_ready = self.state_sessions_ready()
        self.release_checks_ready = False
        o = Observation(autonomous=self.autonomous(), context_changed=self.context_changed,
                        hold_observed=self.adapter.seen_status and self.adapter.own_hold,
                        stop_accepted=self.adapter.hold_confirmed,
                        released=self.adapter.released)
        if not self.fresh(self.ego, self.ego_receipt, now):
            self.clear_resume_confirmation()
            o.reason = 'localization stale/invalid frame'
            return o
        try:
            p = self.ego.pose.pose.position
            v = self.ego.twist.twist.linear
            if not all(math.isfinite(x) for x in (p.x, p.y, v.x, v.y)):
                raise ValueError('nonfinite ego state')
            if self.ego.child_frame_id != 'base_link':
                raise ValueError('ego twist frame is not base_link')
            o.ego_speed = math.hypot(v.x, v.y)
            o.route_ready = bool(self.route is not None and self.route.header.frame_id == 'map'
                                 and self.route.segments and self.route_state is not None
                                 and self.route_state.state == RouteState.SET)
            trajectory_ok = self.trajectory_ready(now)
            self.release_checks_ready = bool(o.route_ready and o.autonomous and trajectory_ok
                                  and not self.context_changed and not self.policy.context_changed
                                  and sessions_ready and self.adapter.release_path_ready
                                  and not self.adapter.other_sources
                                  and self.adapter.client.service_is_ready()
                                  and self.info is not None and self.routing_settled())
            o.resume_ready = self.release_checks_ready and self.resume_confirmed
            if not self.release_checks_ready:
                self.clear_resume_confirmation()
            if self.info is None:
                raise ValueError(self.projection_error or 'map projection metadata unavailable')
            track = self.tracker.estimate(now)
            if time.monotonic()-self.srm_receipt > self.p['srm_timeout_s'] or track is None:
                raise ValueError('SRM timeout/unknown ambulance position')
            o.distance = math.hypot(track.x-p.x, track.y-p.y)
            self.track_estimate = dict(speed_mps=track.speed, vx_mps=track.vx, vy_mps=track.vy, reliable=track.reliable)
            if self.last_generation != track.generation:
                # A new acquisition cannot inherit clearance time from an old track.
                self.policy.trigger_since = None
                self.policy.pass_since = None
                self.last_generation = track.generation
                self.clear_resume_confirmation()
                o.resume_ready = False
            if o.distance <= self.policy.c.yield_trigger_distance_m:
                self.clear_resume_confirmation()
                o.resume_ready = False
            o.valid = True
            o.sample_time = track.time
            o.reason = 'fresh ambulance and ego positions; distance-only policy'
        except ValueError as exc:
            self.clear_resume_confirmation()
            o.resume_ready = False
            o.reason = str(exc)
        return o

    def tick(self):
        now = self.get_clock().now().nanoseconds/1e9
        if self.last_ros_time is not None and (now < self.last_ros_time or now-self.last_ros_time > 2.):
            self.tracker.reset('ROS clock discontinuity')
            self.policy.trigger_since = self.policy.pass_since = self.policy.stopped_since = None
            self.clear_resume_confirmation()
            if self.policy.active or self.native and self.native.policy.owns_maneuver:
                self.context_changed = True
        self.last_ros_time = now
        observation = self.observe(now)
        was_active = self.policy.active
        action = 'none' if self.native else self.policy.step(now, observation)
        if not was_active and self.policy.active:
            self.clear_resume_confirmation()
            self.saved_route = copy.deepcopy(self.route)
            self.saved_route_id, self.saved_map_id = self.route_id, self.map_id
        if not self.native and self.p['execute_actions'] and not self.actions_inhibited:
            if self.count_publishers('/v2x/emergency_yield/status') > 1:
                self.adapter.error = 'multiple coordinators detected; actions inhibited'
            elif action in ('request_stop', 'release_stop'):
                self.adapter.request(action == 'request_stop')
        # Optional diagnostics must never delay or prevent the existing stop writer.
        try:
            self.evaluate_shoulders(now, observation)
        except (ValueError, KeyError, TypeError, OverflowError) as exc:
            self.shoulder_result = dict(reason='shoulder_screening_invalid_input: '+str(exc),
                                        candidates=[], selected=None,
                                        **geometry_status(reasons=['shoulder_screening_invalid_input']))
            self.policy.search_reason = self.shoulder_result['reason']
            if self.screening_enabled and self.p['pull_over.publish_candidates']:
                self.publish_candidates()
        self.shoulder_safety_context = dict(result=self.shoulder_result, receipt=time.monotonic(),
            ros_now=now, map_id=self.shoulder_map_id, route_id=self.route_id,
            candidate_keys=[safety_candidate_key(r) for r in self.shoulder_result.get('candidates',[])])
        if self.native:
            allowed = (self.p['execute_actions'] and not self.p['native_pull_over.dry_run'] and
                       not self.actions_inhibited and self.count_publishers('/v2x/emergency_yield/status') == 1)
            try:
                had_mission = self.native.policy.mission is not None
                intent = self.native.tick(now, observation, allowed)
                action = intent.kind
                if not had_mission and self.native.policy.mission:
                    self.saved_route = copy.deepcopy(self.route)
                    self.saved_route_id, self.saved_map_id = self.route_id, self.map_id
                if self.native.policy.state == 'FALLBACK_STOP' and not self.native.policy.route_attempted:
                    # The original route has not changed: retain the proven legacy
                    # stop/clearance/release policy. Do not repeat SRM entry
                    # confirmation; explicit operator resume permission is still required.
                    if not self.policy.active and self.policy.trigger_since is None:
                        self.policy.trigger_since = now-self.policy.c.yield_confirmation_s
                    fallback_was_active = self.policy.active
                    action = self.policy.step(now, observation)
                    if not fallback_was_active and self.policy.active:
                        self.clear_resume_confirmation()
                        self.saved_route = copy.deepcopy(self.route)
                        self.saved_route_id, self.saved_map_id = self.route_id, self.map_id
                    if self.policy.resumed:
                        self.native.policy.transition('COMPLETED', 'legacy fallback completed on unchanged mission', time.monotonic())
                if action == 'release_stop' and not (self.resume_confirmed and observation.resume_ready):
                    self.clear_resume_confirmation()
                    action = 'request_stop'
                if allowed and action in ('request_stop', 'release_stop'):
                    self.adapter.request(action == 'request_stop')
            except (ValueError, KeyError, TypeError, OverflowError, ShapelyError) as exc:
                self.native.policy.fail('native observation/intent rejected: '+str(exc), time.monotonic(), True)
                action = 'request_stop'
                if allowed:self.adapter.request(True)
        status = dict(state=self.policy.state, station_id=self.p['station_id'],
                      decision_policy='distance_only',
                      yield_radius_m=self.policy.c.yield_trigger_distance_m,
                      inside_yield_radius=(observation.distance <= self.policy.c.yield_trigger_distance_m)
                          if observation.valid else None,
                      autonomous=observation.autonomous, route_ready=observation.route_ready,
                      resume_ready=observation.resume_ready and self.resume_confirmed,
                      resume_confirmation_required=True,
                      resume_confirmed=self.resume_confirmed,
                      release_checks_ready=self.release_checks_ready,
                      stop_outcome_unknown=self.adapter.outcome_unknown,
                      distance_m=observation.distance if math.isfinite(observation.distance) else None,
                      longitudinal_m=None, relative_position='not_evaluated',
                      closing_speed_mps=None, tta_s=None,
                      selected_action=action, shoulder_available=False,
                      shoulder_reason='no verified right-shoulder yield-and-return interface',
                      mapped_shoulder_count=None,
                      maneuver_accepted=self.adapter.command_state is True,
                      own_stop_observed=self.adapter.own_hold,
                      ambulance_has_passed=self.policy.passed,
                      radius_clearance_confirmed=self.policy.passed,
                      normal_driving_resumed=self.policy.resumed,
                      execute_actions=self.p['execute_actions'],
                      actions_inhibited=self.actions_inhibited,
                      stop_service_response=self.adapter.last_response,
                      stop_service_request=self.adapter.last_request,
                      original_route_id=self.saved_route_id, current_route_id=self.route_id,
                      context_changed=self.context_changed or self.policy.context_changed,
                      reason=self.policy.reason, error=self.adapter.error or self.projection_error,
                      last_rejected_srm=self.parse_error,
                      tracker=dict(self.tracker.diagnostics(), estimate=self.track_estimate),
                      road_match={},
                      srm_age_s=time.monotonic()-self.srm_receipt if math.isfinite(self.srm_receipt) else None,
                      intersection=self.last_srm.intersection if self.last_srm else None,
                      srm_requests=self.last_srm.requests if self.last_srm else None)
        status.update(pull_over_enabled=self.p['pull_over.enabled'],
                      selected_yield_behavior=('observation_only' if not self.p['execute_actions'] else
                          'none' if self.p['pull_over.enabled'] and not self.p['pull_over.fallback_to_in_lane_stop']
                          and not self.policy.active else 'in_lane_stop'),
                      shoulder_candidate_count=len(self.shoulder_result.get('candidates', [])),
                      selected_shoulder_candidate=self.shoulder_result.get('selected'),
                      shoulder_search=self.shoulder_result, relative_motion=self.motion,
                      planning_available=False, planning_result='not_requested',
                      planning_blocker=PLANNING_BLOCKER,
                      fallback_reason=self.policy.fallback_reason)
        if self.screening_enabled:
            status.update(shoulder_reason=self.shoulder_result.get('reason', ''),
                          mapped_shoulder_count=self.shoulder_search.geometry.shoulder_count
                              if self.shoulder_search else None,
                          longitudinal_m=self.motion.get('longitudinal_m'),
                          closing_speed_mps=self.motion.get('closing_speed_mps'),
                          tta_s=self.motion.get('conflict_time_s'),
                          decision_policy='distance_with_optional_shoulder_screening')
        if self.native:
            native_status = self.native.status()
            status.update(native_pull_over=native_status,state=native_status['state'],reason=native_status['reason'],
                          planning_available=native_status['planning_available'],planning_result=native_status['route_result'],
                          planning_blocker=native_status['blocker'],
                          selected_yield_behavior='native_pull_over' if self.native.policy.owns_maneuver else 'in_lane_stop',
                          normal_driving_resumed=self.native.policy.state=='COMPLETED')
        try:
            status.update(safety_status_fields(self, now))
        except (ValueError, KeyError, TypeError, OverflowError, AttributeError) as exc:
            status.update(unavailable_safety_status(now, 'Diagnostic evidence unavailable: '+str(exc),
                                                   self.p['input_timeout_s']))
        for key in ('shoulder_search', 'selected_shoulder_candidate', 'native_pull_over'):
            if key in status:
                status[key] = legacy_payload(status[key])
        self.status_pub.publish(String(data=json.dumps(status, allow_nan=False)))
        log = (status['state'], status['reason'], status['error'])
        if log != self.last_log:
            self.get_logger().info(status['state'] + ': ' + status['reason'] + ('; '+status['error'] if status['error'] else ''))
            self.last_log = log


def main(args=None):
    rclpy.init(args=args)
    node = EmergencyYieldNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Never release a yield merely because this process exits.
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
