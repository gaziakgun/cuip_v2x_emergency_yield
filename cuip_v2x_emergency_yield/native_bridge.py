"""ROS observation/effect boundary for the optional, default dry-run native lifecycle."""
import copy
import math
import time
from shapely.geometry import Point, Polygon
from shapely.ops import unary_union
from shapely.errors import ShapelyError

from rosidl_runtime_py.convert import message_to_ordereddict as asdict
from autoware_adapi_v1_msgs.msg import RouteState
from autoware_internal_planning_msgs.msg import PathWithLaneId
from autoware_planning_msgs.msg import PoseWithUuidStamped
from tier4_planning_msgs.msg import RerouteAvailability
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from .native_mission import digest, route_id
from .native_pull_over import NativeConfig, NativeInput, NativePullOver
from .native_safety import (target_pose, covered, pose_tuple, footprint, safe_path,
                            path_from_ego, prearrival_stop_ready)
from .routing_adapter import RoutingAdapter
from .safety_diagnostics import checks, record, candidate_key, combine


DEFAULTS = {
    'native_pull_over.enabled': False,
    'native_pull_over.dry_run': True,
    'native_pull_over.route_actions_enabled': False,
    'native_pull_over.behavior_path_topic': '/planning/scenario_planning/lane_driving/behavior_planning/path_with_lane_id',
    'native_pull_over.planner_ready_topic': '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/output/is_reroute_available',
    'native_pull_over.maximum_path_gap_m': 1.,
    'native_pull_over.modified_goal_topic': '/planning/scenario_planning/modified_goal',
}
DEFAULTS.update({'native_pull_over.'+k:v for k,v in NativeConfig().__dict__.items()})


class NativeBridge:
    def __init__(self,node):
        self.node=node
        p=node.p
        self.policy=NativePullOver(NativeConfig(**{k:p['native_pull_over.'+k] for k in NativeConfig.__dataclass_fields__}))
        self.safety_policy_id=digest(dict(search=node.search_config.__dict__,native=self.policy.c.__dict__,
                                         maximum_path_gap_m=p['native_pull_over.maximum_path_gap_m'],
                                         guard_revision='dynamic_preflight_request_authorization_v3'))
        self.router=RoutingAdapter(node,enabled=p['native_pull_over.route_actions_enabled'],
                                   dry_run=p['native_pull_over.dry_run'] or not p['execute_actions'],
                                   timeout_s=p['native_pull_over.planning_timeout_s'])
        self.path=self.ready=None
        self.modified_goal=None;self.modified_goal_receipt=-math.inf
        self.temporary_route_uuid=None
        self.temporary_route_key=None;self.request_ros_time=None
        self.path_receipt=self.ready_receipt=-math.inf
        self.route_receipt=-math.inf
        self.route_version=0
        self.last_route_identity=None
        self.blocker='request_scoped_shoulder_authorization_unavailable'
        self.last_pose=None;self.last_pose_stamp=None;self.localization_changed=False
        self.release_origin=None
        self.observation=NativeInput()
        self.candidate_assessments=[]
        self.runtime_safety=None
        self.safety_context=None
        self.safety_receipt=-math.inf
        self._active_safety_checks=None
        sensor=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.path_sub=node.create_subscription(PathWithLaneId,p['native_pull_over.behavior_path_topic'],self.on_path,sensor)
        # Native BPP publishes this with volatile QoS, every planning cycle.
        self.ready_sub=node.create_subscription(RerouteAvailability,p['native_pull_over.planner_ready_topic'],self.on_ready,1)
        self.goal_sub=node.create_subscription(PoseWithUuidStamped,p['native_pull_over.modified_goal_topic'],
            self.on_modified_goal,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_path(self,msg):self.path=msg;self.path_receipt=time.monotonic()
    def on_ready(self,msg):self.ready=msg;self.ready_receipt=time.monotonic()
    def on_modified_goal(self,msg):self.modified_goal=msg;self.modified_goal_receipt=time.monotonic()
    def on_route(self):
        identity=route_id(asdict(self.node.route))
        if identity!=self.last_route_identity:
            self.route_version+=1;self.route_receipt=time.monotonic()
            self.last_route_identity=identity

    def recent(self,receipt):return time.monotonic()-receipt<=self.node.p['input_timeout_s']

    def request_scope_verified(self):
        """No request-bound planner authorization interface is implemented yet.

        Map discovery and preflight cannot authorize a route RPC. There is no
        configuration override: native maneuver effects remain fail-closed.
        """
        return False

    def modified_goal_owned(self,ros_now,route,shoulder):
        """Correlate a native refinement with this request and selected shoulder.

        Receipt time alone cannot distinguish a replayed durable event. Require
        its ROS stamp too, and never learn a new UUID from a refinement.
        """
        n,f=self.node,self.policy
        try:
            if (self.modified_goal is None or self.request_ros_time is None or
                f.route_requested_at is None or
                self.modified_goal_receipt<=f.route_requested_at or
                n.count_publishers(n.p['native_pull_over.modified_goal_topic'])!=1 or
                not self.request_scope_verified() or n.shoulder_search is None or
                n.shoulder_search.shoulders.get(f.candidate['lanelet_id']) is not shoulder or
                n.shoulder_search.geometry.lanes.get(f.candidate['road_lanelet_id'],{}).get(
                    'right_shoulder_permissions',{}).get(str(f.candidate['lanelet_id'])) is not True):
                return False
            event=asdict(self.modified_goal)
            stamp=event['header']['stamp']
            emitted=stamp['sec']+stamp['nanosec']/1e9
            outcome=self.router.outcome
            return bool(outcome and outcome.state=='accepted' and
                outcome.key==self.temporary_route_key==f'{f.session}:pull_over' and
                self.request_ros_time<=emitted<=ros_now and
                event['header']['frame_id']==route['header']['frame_id']=='map' and
                self.temporary_route_uuid is not None and
                event['uuid']==route['uuid']==self.temporary_route_uuid and
                event['pose']==route['goal_pose'] and
                covered(event['pose'],shoulder['polygon'],n.shoulder_limits,
                        max(.30,n.search_config.boundary_margin_m)))
        except (ValueError,KeyError,TypeError,ShapelyError):
            return False

    def _checked_path(self, points, polygons, limits, margin, occupancy, gap, safety, input_name):
        detail = checks(next(iter(safety.values()))['candidate_lanelet_id']) if safety is not None else None
        passed = safe_path(points,polygons,limits,margin,occupancy,gap,diagnostics=detail)
        if safety is not None:
            for key in ('swept_body','obstacle_clearance'):
                detail[key]['evidence']['native_input'] = input_name
            safety.update(combine(safety,{key:detail[key] for key in ('swept_body','obstacle_clearance')}))
        return passed

    def current_plan_safe(self,ros_now,route,shoulder,pose):
        n=self.node
        safety=self._active_safety_checks
        if not self.path or not n.fresh(self.path,self.path_receipt,ros_now) or not n.fresh(n.trajectory,n.trajectory_receipt,ros_now):
            record(safety,'swept_body','WAIT','Fresh native path and trajectory are required',
                   dict(path_received=self.path is not None,trajectory_received=n.trajectory is not None),
                   source='native_bridge.NativeBridge.current_plan_safe',scope='runtime')
            return False
        ids={p['id'] for s in route['segments'] for p in s['primitives']}
        polygons=[n.shoulder_search.geometry.lanes[i]['polygon'] for i in ids if i in n.shoulder_search.geometry.lanes]+[shoulder['polygon']]
        margin=max(.30,n.search_config.boundary_margin_m)
        contained=unary_union([Polygon(p) for p in polygons]).covers(footprint(pose,n.shoulder_limits,margin))
        record(safety,'full_footprint','OK' if contained else 'REJECT',
               'Current ego footprint containment in the observed road/shoulder corridor',
               dict(margin_m=margin,required_margin_m=.30,pose=pose,vehicle_limits=n.shoulder_limits),
               source='native_bridge.NativeBridge.current_plan_safe',scope='runtime')
        if not contained:
            return False
        path=asdict(self.path)['points'];trajectory=asdict(n.trajectory)['points']
        if not path or any(not pt['lane_ids'] or not set(pt['lane_ids'])<=ids for pt in path):return False
        body=[pt['point'] for pt in path]
        for input_name,points in (('current_route_path',body),('current_route_trajectory',trajectory)):
            points=path_from_ego(points,pose,heading_tolerance=self.policy.c.heading_tolerance_rad)
            if not points:
                return False
            if not self._checked_path(points,polygons,n.shoulder_limits,margin,n.obstacle_regions(ros_now),n.p['native_pull_over.maximum_path_gap_m'],safety,input_name):
                return False
        return True

    def preflight_candidates(self, ros_now, route, pose):
        """Consider alternatives only before a route attempt; never probe a planner."""
        n, f = self.node, self.policy
        self.candidate_assessments = []
        self.safety_context=(id(n.shoulder_result),n.shoulder_map_id,n.route_id)
        self.safety_receipt=time.monotonic()
        if f.route_attempted or f.mission is not None or n.shoulder_search is None or not n.shoulder_limits:
            return None
        eligible = []
        for row in n.shoulder_result.get('candidates', []):
            ident, road_id = row['lanelet_id'], row['road_lanelet_id']
            reasons = list(row.get('rejection_reasons', []))
            check = dict(lanelet_id=ident, road_lanelet_id=road_id, preflight_ready=False,
                         candidate_key=candidate_key(row),
                         safety_checks=checks(ident,'BLOCKED','Candidate screening/preflight prerequisites prevent evaluation'),
                         current_plan_verified=False, planner_feasibility='not_assessed',
                         rejection_reasons=reasons)
            self.candidate_assessments.append(check)
            if not row.get('accepted') or not row.get('target'):
                if not reasons:reasons.append('geometry_and_timing_screen_not_accepted')
                continue
            shoulder = n.shoulder_search.shoulders.get(ident, {})
            road = n.shoulder_search.geometry.lanes.get(road_id, {})
            chosen = copy.deepcopy(row)
            chosen.pop('safety_checks', None)  # Diagnostics are not maneuver-policy inputs.
            safety=check['safety_checks']
            validation='native_elevation'
            try:
                chosen['goal_pose'] = target_pose(chosen, shoulder)
                record(safety,'native_elevation','OK','Native center3d elevation was validated and interpolated at the candidate target',
                       dict(goal_pose=chosen['goal_pose'],center3d_point_count=len(shoulder.get('center3d',[]))),
                       source='native_safety.target_pose',scope='map')
                validation=None
                if road.get('right_shoulder_permissions', {}).get(str(ident)) is not True:
                    reasons.append('shared_boundary_crossing_unknown_or_denied')
                validation='full_footprint'
                margin=max(.30,n.search_config.boundary_margin_m)
                contained=covered(chosen['goal_pose'], shoulder['polygon'], n.shoulder_limits,margin)
                record(safety,'full_footprint','OK' if contained else 'REJECT',
                       'Native target full-footprint containment check',
                       dict(goal_pose=chosen['goal_pose'],margin_m=margin,required_margin_m=.30,
                            vehicle_limits=n.shoulder_limits),source='native_safety.covered',scope='map')
                if not contained:
                    reasons.append('target_footprint_not_contained')
                validation=None
                if self.router.future is not None or any(v.state=='unknown' for v in self.router.ledger.values()):
                    reasons.append('routing_request_pending_or_unknown')
                if (n.p['execute_actions'] and not n.p['native_pull_over.dry_run']
                        and not n.p['native_pull_over.route_actions_enabled']):
                    reasons.append('native_route_actions_disabled')
                distance = row.get('route_distance_m')
                if distance is None or not math.isfinite(distance) or distance < 0:
                    reasons.append('invalid_screened_route_distance')
                if not reasons:
                    self._active_safety_checks=safety
                    check['current_plan_verified'] = self.current_plan_safe(ros_now, route, shoulder, pose)
                    self._active_safety_checks=None
                    if not check['current_plan_verified']:
                        reasons.append('current_plan_or_ego_footprint_unsafe')
                if not reasons:
                    check['preflight_ready'] = True
                    eligible.append(chosen)
            except (ValueError, KeyError, TypeError):
                if validation:
                    record(safety,validation,'REJECT','Existing native validator rejected elevation/target data',
                           dict(center3d_point_count=len(shoulder.get('center3d',[]))),
                           source='native_safety.target_pose' if validation=='native_elevation' else 'native_safety.covered',scope='map')
                reasons.append('native_target_elevation_or_clearance_unavailable')
            finally:
                self._active_safety_checks=None
        return min(eligible, key=lambda r:(r['route_distance_m'],r['road_lanelet_id'],r['lanelet_id'])) if eligible else None

    def planner_feasibility(self):
        """Describe observed plan evidence, never infer hypothetical target feasibility."""
        f, o = self.policy, self.observation
        state, feasible = 'not_assessed', None
        if f.route_attempted:
            kind = 'return' if f.state in ('REQUESTING_RETURN','AWAITING_RESUME_CONFIRMATION',
                                          'RETURNING','COMPLETED') else 'pull_over'
            if o.routing_unknown or o.rpc_state == 'unknown':state = 'routing_outcome_unknown'
            elif o.rpc_state == 'rejected':state = 'route_request_rejected'
            elif f.state in ('ERROR','FALLBACK_STOP'):state = 'held_after_failed_attempt'
            elif not f.active:state = 'not_active'
            elif o.routing_pending or o.rpc_state != 'accepted' or o.rpc_key != f'{f.session}:{kind}':
                state = 'awaiting_route_acceptance'
            elif o.route_version <= f.request_route_version or o.route_identity == f.request_previous_route_id:
                state = 'awaiting_route_observation'
            elif o.unexpected_route or not o.route_verified or o.route_identity != f.owned_route_id:
                state = 'unowned_route'
            elif not (o.fresh and o.autonomous and o.context_valid and o.planner_ready):state = 'context_invalid'
            elif not o.path_verified or not o.trajectory_verified:state = 'awaiting_path_and_trajectory'
            else:state, feasible = 'observed_plan_verified', True
        return dict(state=state, feasible=feasible, scope='current_owned_route_plan_only')

    def make_input(self,ros_now,base):
        o = self._make_input(ros_now, base)
        n, f = self.node, self.policy
        if n.resume_confirmed:
            if f.owns_maneuver:
                if n.resume_binding != f.resume_context(o) or not f.return_context_valid(o):
                    n.clear_resume_confirmation()
            elif not n.legacy_fallback():
                n.clear_resume_confirmation()
        o.resume_authorization = n.resume_binding if n.resume_confirmed else ()
        return o

    def _make_input(self,ros_now,base):
        self.candidate_assessments = []
        self.runtime_safety=None
        self._active_safety_checks=None
        n=self.node;p=n.p;f=self.policy
        self.safety_context=(id(n.shoulder_result),n.shoulder_map_id,n.route_id)
        self.safety_receipt=time.monotonic()
        outcome=self.router.poll(time.monotonic())
        data=asdict(n.route) if n.route is not None else {}
        o=NativeInput(fresh=base.valid,autonomous=base.autonomous,
            context_valid=n.info is not None and not n.context_changed,
            route=data,route_identity=route_id(data) if data else '',route_version=self.route_version,
            distance=base.distance,sample_time=base.sample_time,
            track_generation=n.last_generation,ego_speed=base.ego_speed,
            route_state={RouteState.SET:'SET',RouteState.ARRIVED:'ARRIVED',RouteState.UNSET:'UNSET',RouteState.CHANGING:'CHANGING'}.get(n.route_state.state,'UNKNOWN') if n.route_state else 'UNKNOWN',
            stop_observed=n.adapter.seen_status and n.adapter.own_hold,stop_accepted=n.adapter.hold_confirmed,
            release_accepted=n.adapter.released,
            stop_pending=n.adapter.future is not None,stop_unknown=n.adapter.outcome_unknown,
            routing_pending=self.router.future is not None,
            routing_unknown=any(v.state=='unknown' for v in self.router.ledger.values()),other_stop=bool(n.adapter.other_sources),
            existing_hold=n.adapter.own_hold,continuation_ready=n.release_checks_ready)
        if outcome:o.rpc_state=outcome.state;o.rpc_key=outcome.key
        search=n.shoulder_search
        map_fresh=search is not None and time.monotonic()-n.map_receipt<=p['pull_over.map_timeout_s']
        o.context_valid &= map_fresh
        if map_fresh and data.get('goal_pose') and not f.mission:
            goal=data['goal_pose']['position']
            # After a process restart, a current refuge route cannot be mistaken
            # for an original mission whose destination is now lost.
            o.restoration_context_valid=not any(Polygon(s['polygon']).covers(Point(goal['x'],goal['y']))
                for s in search.shoulders.values())
        # Route/mode/stop are durable state events, not periodic heartbeats. The
        # installed stop gate publishes only on a source-map change. Never age
        # those states as if they were sensor samples; require known state and a
        # single live publisher, plus fresh continuous planner/localization data.
        o.context_valid &= bool(n.mode is not None and n.route_state is not None and n.adapter.seen_status and
            all(n.count_publishers(topic)==1 for topic in
                (n.p['route_topic'],'/api/routing/state','/api/operation_mode/state',
                 '/control/vehicle_cmd_gate/is_stopped')))
        self.blocker=('request_scoped_shoulder_authorization_unavailable' if n.shoulder_limits
                      else 'vehicle/planner limits unavailable')
        if f.owns_maneuver and not self.request_scope_verified():o.context_valid=False
        ready_stamp=(self.ready.stamp.sec+self.ready.stamp.nanosec/1e9) if self.ready else -math.inf
        o.planner_ready=bool(self.ready and self.recent(self.ready_receipt)
                             and -.05<=ros_now-ready_stamp<=p['input_timeout_s'] and self.router.ready()
                             and n.adapter.client.service_is_ready())
        o.reroute_ready=bool(o.planner_ready and self.ready.availability)
        o.blocker=self.blocker
        motion=n.motion
        o.passed_evidence=bool(motion.get('reliable') and motion.get('longitudinal_m',-math.inf)>f.c.yield_radius_m
            and motion.get('heading_error_rad',math.inf)<n.search_config.heading_tolerance_rad)
        if not n.fresh(n.ego,n.ego_receipt,ros_now):
            self.blocker=o.blocker='localization_stale_or_invalid'
            return o
        pose=asdict(n.ego.pose.pose)
        try:
            x,y,_,yaw=pose_tuple(pose)
            stamp=n.ego.header.stamp.sec+n.ego.header.stamp.nanosec/1e9
            if self.last_pose_stamp is not None and stamp!=self.last_pose_stamp:
                dt=stamp-self.last_pose_stamp
                if dt<=0 or math.hypot(x-self.last_pose[0],y-self.last_pose[1])>max(base.ego_speed,self.last_pose[2])*dt+f.c.localization_jump_m:
                    self.localization_changed=f.active
            self.last_pose=(x,y,base.ego_speed);self.last_pose_stamp=stamp
            o.context_valid &= not self.localization_changed
        except (ValueError,KeyError,TypeError):o.context_valid=False;return o
        if not f.mission:
            chosen = self.preflight_candidates(ros_now, data, pose)
            if chosen:
                o.candidate = chosen
                o.candidate_verified = self.request_scope_verified()
            if not n.shoulder_limits:self.blocker='vehicle/planner limits unavailable'
            elif not o.context_valid:self.blocker='native_runtime_context_invalid'
            elif not chosen:
                self.blocker=('no_runtime_safe_shoulder_candidate' if self.candidate_assessments else
                              n.shoulder_result.get('reason') or 'no_shoulder_candidates')
            elif not o.planner_ready or not o.reroute_ready:self.blocker='native_planner_or_reroute_unavailable'
            o.blocker=self.blocker
            return o
        if not f.candidate or not map_fresh or not n.shoulder_limits:return o
        candidate=f.candidate;shoulder=search.shoulders.get(candidate['lanelet_id'])
        if not shoulder:o.context_valid=False;return o
        self.runtime_safety=dict(candidate_key=candidate_key(candidate),
            safety_checks=checks(candidate['lanelet_id'],'BLOCKED','Native maneuver prerequisites prevent evaluation'))
        safety=self.runtime_safety['safety_checks']
        margin=max(.30,n.search_config.boundary_margin_m);limits=n.shoulder_limits
        o.inside_shoulder=covered(pose,shoulder['polygon'],limits,margin)
        original=f.mission.data()
        pending=f.state in ('REQUESTING_PULL_OVER','REQUESTING_RETURN')
        kind='return' if f.state in ('REQUESTING_RETURN','AWAITING_RESUME_CONFIRMATION','RETURNING') else 'pull_over'
        allowed_id=f.owned_route_id or f.mission.identity
        if o.route_identity!=allowed_id and not (pending and o.route_version>f.request_route_version):o.unexpected_route=True
        if kind=='pull_over':
            goal=data.get('goal_pose',{})
            try:
                gx,gy,gz,ga=pose_tuple(goal);tx,ty,tz,ta=pose_tuple(candidate['goal_pose'])
                expected_ids={item['id'] for s in original['segments'] for item in s['primitives']}
                current_ids={item['id'] for s in data['segments'] for item in s['primitives']}
                goal_contained=covered(goal,shoulder['polygon'],limits,margin)
                record(safety,'full_footprint','OK' if goal_contained else 'REJECT',
                       'Observed native goal full-footprint containment',
                       dict(goal_pose=goal,margin_m=margin,required_margin_m=.30,vehicle_limits=limits),
                       source='native_safety.covered',scope='runtime')
                vertical_error=abs(gz-tz)
                record(safety,'native_elevation','OK' if vertical_error<=f.c.goal_vertical_tolerance_m else 'REJECT',
                       'Observed native goal elevation compared with the requested native-map target',
                       dict(observed_goal_z_m=gz,target_z_m=tz,vertical_error_m=vertical_error,
                            vertical_tolerance_m=f.c.goal_vertical_tolerance_m),
                       source='native_bridge.NativeBridge._make_input',scope='runtime')
                o.route_verified=bool(goal_contained and
                    math.hypot(gx-tx,gy-ty)<=f.c.goal_tolerance_m and
                    abs(gz-tz)<=f.c.goal_vertical_tolerance_m and
                    abs(math.remainder(ga-ta,2*math.pi))<=f.c.heading_tolerance_rad and
                    current_ids<=(expected_ids|{candidate['lanelet_id']}))
            except (ValueError,KeyError,TypeError):o.route_verified=False
            if (pending and o.route_verified and o.route_version>f.request_route_version and
                outcome and outcome.state=='accepted' and outcome.key==f'{f.session}:pull_over' and
                data.get('uuid')!=original.get('uuid')):
                # Pin only the unmodified requested goal; later observations
                # cannot replace this UUID while the request is still pending.
                uuid=data.get('uuid',{}).get('uuid',[])
                if (self.temporary_route_uuid is None and data['goal_pose']==candidate['goal_pose'] and
                    len(uuid)==16 and any(uuid) and
                    all(type(v) is int and 0<=v<=255 for v in uuid)):
                    self.temporary_route_uuid=copy.deepcopy(data['uuid'])
                    self.temporary_route_key=outcome.key
                o.route_verified &= (self.temporary_route_key==outcome.key and
                                     data['uuid']==self.temporary_route_uuid)
            # Native Goal Planner publishes a durable modified-goal event and
            # Mission Planner refines that same temporary UUID. Accept only a
            # matching observed native event, bounded goal and original corridor.
            # A fresh user/API route has a different UUID and remains unowned.
            if (o.unexpected_route and o.context_valid and o.route_verified and
                self.modified_goal_owned(ros_now,data,shoulder)):
                o.unexpected_route=False
                f.owned_route_id=o.route_identity
        else:
            o.route_verified=f.mission.matches_return(data,candidate['road_lanelet_id'])
        if f.owned_route_id and not pending and not o.route_verified:o.unexpected_route=True
        road_ids={item['id'] for s in original['segments'] for item in s['primitives']}
        road_polygons=[search.geometry.lanes[i]['polygon'] for i in road_ids if i in search.geometry.lanes]
        o.inside_return_road=any(covered(pose,poly,limits,margin) for poly in road_polygons)
        polygons=road_polygons+[shoulder['polygon']]
        contained=unary_union([Polygon(poly) for poly in polygons]).covers(footprint(pose,limits,margin))
        record(safety,'full_footprint','OK' if contained else 'REJECT','Current ego full-footprint corridor containment',
               dict(pose=pose,margin_m=margin,required_margin_m=.30,vehicle_limits=limits),
               source='native_bridge.NativeBridge._make_input',scope='runtime')
        o.context_valid &= contained
        occupancy=n.obstacle_regions(ros_now)
        min_receipt=max(self.route_receipt,f.route_requested_at or -math.inf)
        if self.path and n.fresh(self.path,self.path_receipt,ros_now) and self.path_receipt>min_receipt:
            points=asdict(self.path)['points']
            lane_ids={i for pt in points for i in pt['lane_ids']}
            body=path_from_ego([pt['point'] for pt in points],pose,
                               heading_tolerance=f.c.heading_tolerance_rad)
            near=bool(body)
            o.path_verified=bool(near and all(pt['lane_ids'] for pt in points) and lane_ids<=(road_ids|{candidate['lanelet_id']}) and
                self._checked_path(body,polygons,limits,margin,occupancy,p['native_pull_over.maximum_path_gap_m'],safety,'owned_candidate_path'))
            if kind=='pull_over':
                o.path_verified &= bool(body and candidate['lanelet_id'] in lane_ids and
                    covered(body[-1]['pose'],shoulder['polygon'],limits,margin) and
                    abs(body[-1]['longitudinal_velocity_mps'])<f.c.stopped_speed_mps)
            else:o.path_verified &= bool(lane_ids & road_ids)
        if n.fresh(n.trajectory,n.trajectory_receipt,ros_now) and n.trajectory_receipt>min_receipt:
            points=path_from_ego(asdict(n.trajectory)['points'],pose,
                                 heading_tolerance=f.c.heading_tolerance_rad)
            near=bool(points)
            o.trajectory_verified=bool(near and self._checked_path(points,polygons,limits,margin,occupancy,p['native_pull_over.maximum_path_gap_m'],safety,'owned_candidate_trajectory'))
            if kind=='pull_over':
                o.trajectory_verified &= bool(points and covered(points[-1]['pose'],shoulder['polygon'],limits,margin) and
                    abs(points[-1]['longitudinal_velocity_mps'])<f.c.stopped_speed_mps)
                if (o.context_valid and o.route_state=='SET' and o.route_verified and o.path_verified and o.trajectory_verified
                    and not o.unexpected_route and self.modified_goal_owned(ros_now,data,shoulder)):
                    modified=asdict(self.modified_goal)
                    mx,my,_,_=pose_tuple(modified['pose']);tx,ty,_,_=pose_tuple(points[-1]['pose'])
                    if (modified['uuid']==data['uuid'] and
                        math.hypot(mx-tx,my-ty)<=f.c.goal_tolerance_m):
                        o.prearrival_stop_ready=prearrival_stop_ready(points,pose,modified['pose'],
                            shoulder['polygon'],limits,margin,occupancy,base.ego_speed,
                            f.c.stop_deceleration_mps2,f.c.stop_response_time_s,
                            f.c.prearrival_reserve_m,p['native_pull_over.maximum_path_gap_m'],diagnostics=safety)
        if f.state=='RETURNING':
            if self.release_origin is None:self.release_origin=(x,y)
            o.movement_confirmed=math.hypot(x-self.release_origin[0],y-self.release_origin[1])>limits['length'] and base.ego_speed>f.c.stopped_speed_mps
        return o

    def tick(self,ros_now,base,authorized):
        if self.policy.state!='RETURNING':self.release_origin=None
        self.observation=self.make_input(ros_now,base)
        intent=self.policy.step(time.monotonic(),self.observation)
        if intent.kind in ('pull_over','return'):
            candidate=self.policy.candidate
            if intent.kind=='pull_over':
                self.temporary_route_uuid=None;self.temporary_route_key=None
                self.request_ros_time=ros_now
                self.modified_goal=None;self.modified_goal_receipt=-math.inf
                data=dict(goal=candidate['goal_pose'],waypoints=[],allow_goal_modification=True)
            else:data=self.policy.mission.remaining(candidate['road_lanelet_id'])
            route_authorized=authorized and self.request_scope_verified() and self.observation.context_valid
            if intent.kind=='pull_over':route_authorized &= self.observation.candidate_verified
            self.router.submit(intent.key,intent.kind,data,time.monotonic(),
                authorized=route_authorized,
                stop_pending=self.node.adapter.future is not None)
        return intent

    def status(self):
        f=self.policy;o=self.router.outcome
        return dict(state=f.state,reason=f.reason,dry_run=self.router.dry_run,
            resume_confirmation_required=True,resume_confirmed=self.node.resume_confirmed,
            awaiting_resume_confirmation=f.state=='AWAITING_RESUME_CONFIRMATION',
            route_actions_enabled=self.node.p['native_pull_over.route_actions_enabled'],
            execution_authorized=bool(self.request_scope_verified() and self.observation.context_valid),
            request_scope_verified=self.request_scope_verified(),
            candidate_preflight_ready=bool(self.observation.candidate),blocker=self.blocker,
            planning_available=bool(self.request_scope_verified() and self.observation.context_valid and self.observation.planner_ready and
                                    (self.observation.candidate_verified or f.owns_maneuver)),
            reroute_available=self.observation.reroute_ready,
            candidate_verified=self.observation.candidate_verified,
            candidate_selection_locked=f.route_attempted,
            selected_candidate=f.candidate if f.route_attempted else self.observation.candidate or None,
            candidate_assessments=self.candidate_assessments if not f.route_attempted else [],
            planner_feasibility=self.planner_feasibility(),
            runtime_context=dict(map_id=self.node.shoulder_map_id,projection_id=self.node.map_id,
                projection_mode=self.node.p['projection_mode'],
                vehicle_limits_id=digest(self.node.shoulder_limits) if self.node.shoulder_limits else None,
                safety_policy_id=self.safety_policy_id),
            route_result=o.state if o else 'not_requested',intent=self.router.last_intent,
            original_mission_id=f.mission.identity if f.mission else None,owned_route_id=f.owned_route_id,
            route_verified=self.observation.route_verified,path_verified=self.observation.path_verified,
            trajectory_verified=self.observation.trajectory_verified,inside_shoulder=self.observation.inside_shoulder,
            passed_evidence=self.observation.passed_evidence,
            prearrival_stop_ready=self.observation.prearrival_stop_ready,
            prearrival_stop_requested=f.prearrival_stop_requested)
