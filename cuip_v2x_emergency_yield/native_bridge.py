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

from .native_mission import digest, route_id, Mission, valid_pose, STAMP_ROUNDING_S
from .native_pull_over import NativeConfig, NativeInput, NativePullOver, DELEGATED
from .ev_pullover import classifier_motion
from .native_safety import (target_pose, elevation_at, covered, pose_tuple, footprint, safe_path, truncate_by_arc,
                            path_from_ego, prearrival_stop_ready, rejoins_route, ends_at,
                            arc_to_goal, trim_goal_connection_tail, truncate_at_stop)
from .shoulder_search import passage_evidence, available_time
from .shoulder_rules import intersection_conflict
from .routing_adapter import RoutingAdapter
from .safety_diagnostics import checks, record, candidate_key, combine


DEFAULTS = {
    'native_pull_over.enabled': False,
    'native_pull_over.dry_run': True,
    'native_pull_over.route_actions_enabled': False,
    # Limit the ego to Goal Planner's pull_over_velocity while a pull-over runs.
    'native_pull_over.approach_velocity_limit_enabled': True,
    # After an arrival in the refuge and confirmed passage: clear the refuge route,
    # set the remaining original mission and engage autonomous (no operator).
    'native_pull_over.auto_resume_after_pass': False,
    'native_pull_over.behavior_path_topic': '/planning/scenario_planning/lane_driving/behavior_planning/path_with_lane_id',
    'native_pull_over.planner_ready_topic': '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/output/is_reroute_available',
    'native_pull_over.maximum_path_gap_m': 1.,
    'native_pull_over.maximum_source_path_gap_m': 2.5,
    'native_pull_over.modified_goal_topic': '/planning/scenario_planning/modified_goal',
    # Preflight screen mirroring Autoware's reroute safety check (read only; the
    # values must match mission_planner.param.yaml: reroute_time_threshold,
    # minimum_reroute_length). A refuge closer than the required shared length
    # plus the margin is not requested: Mission Planner would refuse it.
    'native_pull_over.reroute_safety_screen': True,
    'native_pull_over.reroute_time_threshold_s': 10.,
    'native_pull_over.minimum_reroute_length_m': 30.,
    'native_pull_over.reroute_safety_margin_m': 5.,
    # The planned pull-in path (behavior path) must keep the 0.30 m corridor clearance (true), or that
    # clearance is measured and published only (false: vehicle_hil_pullover, vehicle team decision 2026-12-30;
    # the smoothed trajectory keeps the gate). The path's other checks (labels, lanelets, occupancy, end at the
    # goal) gate either way, and the return path is always gated.
    'native_pull_over.pull_in_path_clearance_gate': True,
    'native_pull_over.return_path_clearance_gate': True,
    # Return path only: a doubled-back tail at the MISSION goal (Autoware's lane path to the mission goal can end
    # with a few out-of-order points, a yaw flip of pi within ~1.7 m of that goal, map v3 2026-12-30) is dropped
    # when it and every later point lie within this distance of the mission goal; the path before it keeps every
    # check (velocity/no reverse, yaw step, gap, occupancy, lanes, rejoin). 0 = off. vehicle_hil_pullover only,
    # at most 2.0 m (deployment.py; vehicle team decision 2026-12-30, sixth).
    'native_pull_over.return_goal_tail_reach_m': 0.,
    # Required corridor clearance of the RETURN smoothed trajectory; 0 = the sweep margin (sweep + localization),
    # the rule everywhere else. vehicle_hil_pullover only: 0.29 m (vehicle team decision 2026-12-30, seventh).
    'native_pull_over.return_trajectory_clearance_m': 0.0,
}
DEFAULTS.update({'native_pull_over.'+k:v for k,v in NativeConfig().__dict__.items()})
# States in which the ego drives a validated refuge entry/exit plan.
MANEUVER_STATES=('PULLING_OVER','ENGAGING','RETURNING')
STATUS_TOPIC = '/v2x/emergency_yield/status'
FAILURE_STATES = ('ERROR', 'FALLBACK_STOP')
# Owned-scope reasons that only describe this session's own routing outcome.
ROUTING_OUTCOME_SCOPE_REASONS = frozenset(('pull_over_request_rejected', 'pull_over_request_unknown'))


def approach_side(motion):
    """'behind' or 'ahead' for a reliable converging ambulance, else None."""
    if not isinstance(motion, dict) or motion.get('reliable') is not True or motion.get('converging') is not True:
        return None
    behind = motion.get('approaching_from_behind') is True
    ahead = motion.get('approaching_from_ahead') is True
    return 'behind' if behind and not ahead else 'ahead' if ahead and not behind else None


# Floating-point round trip only: Autoware re-serialises the requested goal and
# its orientation can differ in the last bits (1e-16 seen live on 2026-11-15). Any
# real Goal Planner modification is many orders of magnitude larger.
GOAL_ROUNDING_POSITION_M = 1e-7
GOAL_ROUNDING_ORIENTATION = 1e-12


def same_requested_goal(published, requested, vertical_tolerance, alternative_z=()):
    """Is the published route goal the unmodified requested goal?

    Autoware republishes the requested x, y and orientation unchanged except for
    floating-point rounding, and recomputes z from the map (0.47 mm on the live
    refuge). Horizontal pose and orientation must match to rounding level; z only
    within the goal vertical tolerance of the requested z or of an alternative
    native-map elevation at that point (the route road lanelet: Mission Planner
    takes the route lanelet height, 0.155 m above a sloped edney_fhwa shoulder).
    """
    try:
        p, r = published['position'], requested['position']
        po, ro = published['orientation'], requested['orientation']
        values = [p[k] for k in ('x', 'y', 'z')]+[r[k] for k in ('x', 'y', 'z')]+\
                 [po[k] for k in ('x', 'y', 'z', 'w')]+[ro[k] for k in ('x', 'y', 'z', 'w')]
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values):
            return False
        return (all(abs(p[k]-r[k]) <= GOAL_ROUNDING_POSITION_M for k in ('x', 'y')) and
                all(abs(po[k]-ro[k]) <= GOAL_ROUNDING_ORIENTATION for k in ('x', 'y', 'z', 'w')) and
                any(abs(p['z']-z) <= vertical_tolerance for z in (r['z'], *alternative_z)
                    if isinstance(z, (int, float)) and math.isfinite(z)))
    except (KeyError, TypeError):
        return False


def candidate_identity(candidate):
    return digest({key: candidate[key] for key in ('lanelet_id', 'road_lanelet_id', 'goal_pose')})


def road_elevations(node, candidate, x, y):
    """Native elevation of the candidate's road lanelet at (x, y), as a tuple (empty if unknown)."""
    try:
        road = node.shoulder_search.geometry.lanes[int(candidate['road_lanelet_id'])]
        return (elevation_at(road, x, y, 'native road'),)
    except (AttributeError, KeyError, TypeError, ValueError):
        return ()


def _intersection_conflict(node, pose, limits, margin, road_margin):
    """Intersection-proximity conflict of the vehicle footprint at pose, else None (shoulder_rules)."""
    search = node.shoulder_search
    features = search.snapshot.get('intersection_features', []) if search is not None else []
    corners = [list(p) for p in footprint(pose, limits, margin, road_margin).exterior.coords][:-1]
    return intersection_conflict(corners, features, node.search_config.intersection_clearance_m)


class NativeBridge:
    def __init__(self,node):
        self.node=node
        p=node.p
        self.policy=NativePullOver(NativeConfig(**{k:p['native_pull_over.'+k] for k in NativeConfig.__dataclass_fields__}),
                                   auto_resume=p['native_pull_over.auto_resume_after_pass'])
        limits=node.shoulder_limits
        if limits:
            required=self.policy.c.return_horizon_required(limits['maneuver_length'])
            if self.policy.c.return_check_horizon_m<required:
                raise ValueError(f'native_pull_over.return_check_horizon_m ({self.policy.c.return_check_horizon_m:g} m) '
                                 f'must cover the return shift ({limits["maneuver_length"]:g} m) plus the stopping '
                                 f'distance at return_speed_mps: at least {required:.1f} m')
        self.safety_policy_id=digest(dict(search=node.search_config.__dict__,native=self.policy.c.__dict__,
                                         maximum_path_gap_m=p['native_pull_over.maximum_path_gap_m'],
                                         guard_revision='request_scope_evidence_binding_v4'))
        self.router=RoutingAdapter(node,enabled=p['native_pull_over.route_actions_enabled'],
                                   dry_run=p['native_pull_over.dry_run'] or not p['execute_actions'],
                                   timeout_s=p['native_pull_over.planning_timeout_s'],
                                   authority=node.action_authority)
        self.path=self.ready=None
        self.plan_checks={}
        self.modified_goal=None;self.modified_goal_receipt=-math.inf
        self.goal_refinement=None
        self.timed_goal=None;self.last_goal_arc=None
        self.temporary_route_uuid=None
        self.temporary_route_key=None;self.request_ros_time=None
        self.path_receipt=self.ready_receipt=-math.inf
        self.route_receipt=-math.inf
        self.route_version=0
        self.last_route_identity=None
        self.blocker=''
        # Request scope: evidence that a native request belongs to this encounter.
        self.scope=None
        self.scope_ok=False
        self.scope_phase='none'
        self.scope_reasons=['not_evaluated']
        self.passage=dict(passed=False,direction=None,reason='not_evaluated')
        self.failures=[];self.failure_seq=0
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
        """Is the native request bound to this encounter by current runtime evidence?

        The result is computed every tick from observed state (see
        _pre_request_scope and _owned_scope); it is False until then and whenever
        any bound field is missing, stale, mismatched or ambiguous. There is no
        configuration override. A True result is necessary for a route RPC, never
        sufficient: the published route, refined goal, path and trajectory are
        still verified after the request, and service success proves nothing.
        Autoware's Goal Planner is not told which refuge was selected; a refinement
        outside the selected refuge is rejected by those later checks.
        """
        return bool(self.scope_ok)

    def _pre_request_scope(self,o,data,chosen):
        """Reasons why a pull-over request could NOT be bound to this encounter."""
        n,f=self.node,self.policy;reasons=[]
        if f.state!='EVALUATING':reasons.append('no_encounter_under_evaluation')
        elif f.generation!=o.track_generation:reasons.append('srm_track_generation_changed')
        if not o.fresh:reasons.append('srm_or_localization_not_fresh')
        if not o.autonomous:reasons.append('operation_mode_not_autonomous')
        if o.route_state!='SET':reasons.append('route_state_not_set')
        try:Mission.capture(data)
        except (ValueError,KeyError,TypeError):reasons.append('original_route_identity_unavailable')
        if not o.restoration_context_valid:reasons.append('current_route_is_not_an_original_mission')
        if (not n.adapter.seen_status or o.existing_hold or o.stop_pending or o.stop_unknown or o.other_stop):
            reasons.append('stop_ownership_not_clean')
        if o.routing_pending or o.routing_unknown or f.route_attempted:
            reasons.append('routing_transaction_unsettled')
        if f'{f.session+1}:pull_over' in self.router.ledger:reasons.append('request_key_already_used')
        if not chosen or not valid_pose(chosen.get('goal_pose',{})):reasons.append('no_preflight_ready_candidate')
        if not o.context_valid:reasons.append('runtime_context_invalid')
        if not o.planner_ready or not o.reroute_ready:reasons.append('planner_or_reroute_unavailable')
        if n.count_publishers(STATUS_TOPIC)!=1:reasons.append('coordinator_not_unique')
        if n.shoulder_map_id is None or n.map_id is None or not n.shoulder_limits:
            reasons.append('map_projection_or_vehicle_limits_unknown')
        return reasons

    def return_anchor_id(self):
        """Original-route section the return starts from: the ego's lanelet for an
        in-lane resume, otherwise the road beside the selected refuge."""
        f=self.policy
        return f.return_anchor if f.inlane_resume else f.candidate['road_lanelet_id']

    def range_and_opening_rate(self,ros_now):
        """Straight-line range to the fresh SRM track and its rate (positive =
        opening), including the ego's own motion. (reason, range, rate)."""
        n=self.node
        track=n.tracker.estimate(ros_now) if n.tracker else None
        if track is None or not track.reliable or n.ego is None:
            return 'srm_track_unavailable',None,None
        try:
            ex,ey,_,eyaw=pose_tuple(asdict(n.ego.pose.pose))
            ev=float(n.ego.twist.twist.linear.x)
            values=(track.x,track.y,track.vx,track.vy,ex,ey,eyaw,ev)
        except (ValueError,KeyError,TypeError,AttributeError):
            return 'passage_inputs_missing_or_nonfinite',None,None
        if not all(math.isfinite(v) for v in values):
            return 'passage_inputs_missing_or_nonfinite',None,None
        dx,dy=track.x-ex,track.y-ey;rng=math.hypot(dx,dy)
        if rng<=0:return 'insufficient_separation',0.,None
        return '',rng,(dx*(track.vx-ev*math.cos(eyaw))+dy*(track.vy-ev*math.sin(eyaw)))/rng

    def parked_passage(self,ros_now):
        """Passage while parked in (or departing) the refuge, without road geometry:
        the fresh SRM track is beyond the yield radius in a straight line and the
        range is opening. A stationary ambulance never passes. Evidence only."""
        f=self.policy
        def result(passed,reason,**extra):
            return dict(passed=passed,direction='receding' if passed else None,reason=reason,
                        method='parked_range_rate',**extra)
        reason,rng,rate=self.range_and_opening_rate(ros_now)
        if reason:
            return result(False,reason,**({} if rng is None else dict(range_m=0.)))
        extra=dict(range_m=round(rng,2),opening_rate_mps=round(rate,3))
        if rng<=f.c.yield_radius_m:return result(False,'insufficient_separation',**extra)
        if rate<=f.c.parked_passage_min_opening_mps:return result(False,'ambulance_not_moving_away',**extra)
        return result(True,'',**extra)

    def _owned_scope(self,o):
        """Reasons why the running maneuver is no longer the one that was requested."""
        n,f,scope=self.node,self.policy,self.scope
        if not scope or scope['session']!=f.session:return ['request_scope_missing_for_session']
        reasons=[]
        if scope['track_generation']!=o.track_generation or f.generation!=scope['track_generation']:
            reasons.append('srm_track_generation_changed')
        if not f.mission or f.mission.identity!=scope['mission_id']:reasons.append('original_mission_changed')
        try:
            if candidate_identity(f.candidate)!=scope['candidate_id']:reasons.append('selected_refuge_changed')
        except (ValueError,KeyError,TypeError):reasons.append('selected_refuge_changed')
        limits=digest(n.shoulder_limits) if n.shoulder_limits else None
        if (n.shoulder_map_id!=scope['map_id'] or n.map_id!=scope['projection_id'] or limits!=scope['vehicle_limits_id']):
            reasons.append('map_projection_or_vehicle_limits_changed')
        outcome=self.router.ledger.get(scope['request_key'])
        if outcome is None or outcome.kind!='pull_over':reasons.append('pull_over_request_not_recorded')
        elif outcome.state not in ('pending','accepted'):reasons.append('pull_over_request_'+outcome.state)
        # Autoware switches to STOP mode on ARRIVED in the refuge: expected then.
        # The policy itself requires the full footprint at the owned refuge goal.
        if not o.autonomous and not (f.arrived or (o.route_state=='ARRIVED' and
                                                   f.state in ('PULLING_OVER','WAITING_FOR_AMBULANCE'))):
            reasons.append('operation_mode_not_autonomous')
        if o.other_stop or o.stop_unknown:reasons.append('stop_ownership_changed')
        if self.temporary_route_key is not None and self.temporary_route_key!=scope['request_key']:
            reasons.append('route_uuid_bound_to_other_request')
        if n.count_publishers(STATUS_TOPIC)!=1:reasons.append('coordinator_not_unique')
        return reasons

    def _set_scope(self,phase,reasons):
        self.scope_phase=phase;self.scope_reasons=list(reasons);self.scope_ok=not reasons

    def classifier_motion(self):
        return classifier_motion(self.node.pullover_entry()) if getattr(self.node, 'ev_pullover', False) else self.node.motion

    def _bind_scope(self,ros_now):
        """Record what the pull-over request of this session is bound to."""
        n,f=self.node,self.policy
        self.scope=dict(session=f.session,request_key=f'{f.session}:pull_over',
            track_generation=f.generation,mission_id=f.mission.identity if f.mission else None,
            candidate_id=candidate_identity(f.candidate),lanelet_id=f.candidate['lanelet_id'],
            approach_side=approach_side(self.classifier_motion()),request_ros_time=ros_now,
            map_id=n.shoulder_map_id,projection_id=n.map_id,
            vehicle_limits_id=digest(n.shoulder_limits) if n.shoulder_limits else None,
            safety_policy_id=self.safety_policy_id)

    def refinement_timing(self,gx,gy,heading,ego_speed):
        """Ambulance timing for a refined refuge goal: diagnostic only, never gates.

        Same model as shoulder screening: drive to the goal at the pull-over
        speed, accelerate/brake terms, maneuver length and the safety margin,
        against the catch-up time of the converging ambulance. The distance is
        the last arc measured along the plan to the route goal of that cycle,
        plus the shift from that goal to this one along the requested heading.
        Admission is distance-only, so ok is always True; the reason records
        what the timing comparison showed.
        """
        n=self.node;limits=n.shoulder_limits;motion=self.classifier_motion() or {}
        evidence=dict(ok=True,reason='',distance_m=None,required_s=None,available_s=None)
        last=self.last_goal_arc
        distance=(last[2]+(gx-last[0])*math.cos(heading)+(gy-last[1])*math.sin(heading)) if last else None
        if distance is None or not math.isfinite(distance) or not limits:
            evidence['reason']='timing_not_evaluable_refined_goal_distance_unknown';return evidence
        distance=max(0.,distance);evidence['distance_m']=round(distance,3)
        if not math.isfinite(ego_speed) or ego_speed<0:
            evidence['reason']='timing_not_evaluable_ego_speed_unknown';return evidence
        if motion.get('reliable') is not True or motion.get('converging') is not True:
            evidence['reason']='timing_not_evaluable_ambulance_not_converging';return evidence
        v,a=limits['velocity'],limits['deceleration']
        required=(distance/v+max(0.,v-ego_speed)/a+ego_speed/a+limits['maneuver_length']/v+
                  n.search_config.safety_margin_s)
        available=available_time(motion,ego_speed,v)
        evidence.update(required_s=round(required,3),available_s=None if available is None else round(available,3))
        evidence['reason']=('timing_holds_for_refined_goal' if available is not None and required<available
                            else 'timing_insufficient_for_refined_goal_diagnostic_only')
        return evidence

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
                same_requested_goal(route['goal_pose'],event['pose'],f.c.goal_vertical_tolerance_m,
                                    road_elevations(n,f.candidate,route['goal_pose']['position']['x'],
                                                    route['goal_pose']['position']['y'])+
                                    (target_pose(dict(target=dict(x=event['pose']['position']['x'],
                                        y=event['pose']['position']['y'],yaw=0.)),shoulder)['position']['z'],)) and
                covered(event['pose'],shoulder['polygon'],n.shoulder_limits,
                        max(.30,n.search_config.boundary_margin_m),
                        n.search_config.road_side_margin_m) and
                self.departure_ok(event['pose'],shoulder))
        except (ValueError,KeyError,TypeError,ShapelyError):
            return False

    def departure_ok(self, pose, shoulder):
        """Departure-length rule (shoulder_search.SearchConfig.departure_length_m): a refined goal must still
        leave that much shoulder after it. Off (True) when the length is 0."""
        need = self.node.search_config.departure_length_m
        if not need:
            return True
        from .road_geometry import project
        x, y = pose['position']['x'], pose['position']['y']
        p = project(shoulder['center'], x, y)
        check = dict(remaining_m=round(p['length']-p['station'], 2), required_m=need)
        # The return must also fit before the mission goal; the straight-line distance is a lower bound of the
        # route distance (conservative).
        mission = getattr(self.policy, 'mission', None) if hasattr(self, 'policy') else None
        goal = None
        try:
            goal = mission.data()['goal_pose']['position'] if mission is not None else None
        except (AttributeError, KeyError, TypeError):
            goal = None
        ok = p['length'] - p['station'] >= need
        if goal is not None:
            check['to_mission_goal_m'] = round(math.hypot(goal['x']-x, goal['y']-y), 2)
            ok = ok and check['to_mission_goal_m'] >= need
        self.last_departure_check = check
        return ok

    def _checked_path(self, points, polygons, limits, margin, occupancy, gap, safety, input_name,
                      corridor_gate=True, clearance=None):
        detail = checks(next(iter(safety.values()))['candidate_lanelet_id']) if safety is not None else None
        passed = safe_path(points,polygons,limits,margin,occupancy,gap,diagnostics=detail,
                           source_gap_limit=self.node.p['native_pull_over.maximum_source_path_gap_m'],
                           corridor_gate=corridor_gate,clearance=clearance)
        if safety is not None:
            for key in ('swept_body','obstacle_clearance'):
                detail[key]['evidence']['native_input'] = input_name
            safety.update(combine(safety,{key:detail[key] for key in ('swept_body','obstacle_clearance')}))
        return passed

    def current_plan_safe(self,ros_now,route,shoulder,pose,horizon_m=math.inf):
        """Current ego and route plan are safe up to horizon_m along the plan."""
        n=self.node
        safety=self._active_safety_checks
        if not self.path or not n.fresh(self.path,self.path_receipt,ros_now) or not n.fresh(n.trajectory,n.trajectory_receipt,ros_now):
            record(safety,'swept_body','WAIT','Fresh native path and trajectory are required',
                   dict(path_received=self.path is not None,trajectory_received=n.trajectory is not None),
                   source='native_bridge.NativeBridge.current_plan_safe',scope='runtime')
            return False
        ids={p['id'] for s in route['segments'] for p in s['primitives']}
        polygons=[n.shoulder_search.geometry.lanes[i]['polygon'] for i in ids if i in n.shoulder_search.geometry.lanes]+[shoulder['polygon']]
        # The current plan is a moving sweep: use its margin plus localization.
        margin=max(0.,n.p.get('pull_over.maneuver_sweep_margin_m', .2))
        margin+=max(0.,float(n.p.get('pull_over.localization_uncertainty_m',0.)))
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
            points=truncate_by_arc(points,horizon_m)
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
            if getattr(n, 'ev_pullover', False):
                from .ev_pullover import eligible_shoulders
                # The same timing model as this cycle's mode selection
                # (pullover_select): the simulator-only predicted timing when it
                # is attested, the conservative model otherwise (vehicle default).
                cycle_config = self.cycle_pullover_config()
                # Diagnostic only (status pullover.timing): which model the preflight used.
                n.pullover_preflight_timing = dict(
                    predicted_timing=bool(cycle_config.experimental_predicted_timing),
                    from_cycle=cycle_config is getattr(n, 'pullover_cycle_config', None))
                screened, _ = eligible_shoulders(cycle_config, [row],
                    n.pullover_scenes(ros_now), n.shoulder_polygons())
                from .ev_pullover import select
                mode = select(cycle_config, n.pullover_entry(), screened)
                if not screened or not mode.ready:
                    # Diagnostic: the classifier's own reason for this row.
                    check['classifier_mode'] = dict(screened=bool(screened), reason=mode.reason,
                                                    required_s=mode.required_s, available_s=mode.available_s)
                    reasons.append('not_a_classifier_eligible_shoulder_with_sufficient_time')
                    continue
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
                margin=max(.30,n.search_config.boundary_margin_m);road_margin=n.search_config.road_side_margin_m
                contained=covered(chosen['goal_pose'], shoulder['polygon'], n.shoulder_limits,margin,road_margin)
                record(safety,'full_footprint','OK' if contained else 'REJECT',
                       'Native target full-footprint containment check',
                       dict(goal_pose=chosen['goal_pose'],margin_m=margin,required_margin_m=.30,road_side_margin_m=road_margin,
                            vehicle_limits=n.shoulder_limits),source='native_safety.covered',scope='map')
                if not contained:
                    reasons.append('target_footprint_not_contained')
                conflict=_intersection_conflict(n,chosen['goal_pose'],n.shoulder_limits,margin,road_margin)
                if conflict:
                    reasons.append('near_intersection')
                validation=None
                if self.router.future is not None or any(v.state=='unknown' for v in self.router.ledger.values()):
                    reasons.append('routing_request_pending_or_unknown')
                if (n.p['execute_actions'] and not n.p['native_pull_over.dry_run']
                        and not n.p['native_pull_over.route_actions_enabled']):
                    reasons.append('native_route_actions_disabled')
                distance = row.get('route_distance_m')
                if distance is None or not math.isfinite(distance) or distance < 0:
                    reasons.append('invalid_screened_route_distance')
                else:
                    shortfall = self.reroute_safety_shortfall(distance)
                    if shortfall is not None:
                        reasons.append('reroute_safety_length_not_met')
                        check['reroute_safety'] = dict(route_distance_m=round(distance, 2),
                            required_m=round(shortfall, 2) if math.isfinite(shortfall) else None)
                if not reasons:
                    eligible.append((chosen, check, shoulder, distance))
            except (ValueError, KeyError, TypeError):
                if validation:
                    record(safety,validation,'REJECT','Existing native validator rejected elevation/target data',
                           dict(center3d_point_count=len(shoulder.get('center3d',[]))),
                           source='native_safety.target_pose' if validation=='native_elevation' else 'native_safety.covered',scope='map')
                reasons.append('native_target_elevation_or_clearance_unavailable')
            finally:
                self._active_safety_checks=None
        # The current-plan sweep is the expensive part (whole corridor, every
        # tick). Only the nearest passing candidate is ever selected, so check in
        # selection order and stop at the first pass: same choice, and farther
        # candidates are reported as not assessed rather than as rejected.
        eligible.sort(key=lambda e:(e[0].get('usable_start_route_distance_m', e[0]['route_distance_m']),
                                    e[0]['route_distance_m'], e[0]['road_lanelet_id'], e[0]['lanelet_id']))
        selected = None
        for chosen, check, shoulder, distance in eligible:
            if selected is not None:
                check['current_plan_assessment'] = 'not_assessed_nearer_candidate_selected'
                record(check['safety_checks'],'swept_body','NOT_ASSESSED',
                       'Current-route sweep not run: a nearer candidate passed preflight',
                       dict(selected_lanelet_id=selected['lanelet_id']),
                       source='native_bridge.NativeBridge.preflight_candidates',scope='runtime')
                continue
            try:
                self._active_safety_checks=check['safety_checks']
                check['current_plan_horizon_m'] = distance+f.c.current_plan_check_extra_m
                check['current_plan_verified'] = self.current_plan_safe(
                    ros_now, route, shoulder, pose, check['current_plan_horizon_m'])
                check['current_plan_assessment'] = 'assessed'
            except (ValueError, KeyError, TypeError):
                check['rejection_reasons'].append('native_target_elevation_or_clearance_unavailable')
                continue
            finally:
                self._active_safety_checks=None
            if not check['current_plan_verified']:
                check['rejection_reasons'].append('current_plan_or_ego_footprint_unsafe')
                continue
            check['preflight_ready'] = True
            selected = chosen
            if getattr(n, 'ev_pullover', False):
                from .ev_pullover import select
                n.pullover_mode = select(self.cycle_pullover_config(), n.pullover_entry(), [chosen])
        return selected

    def cycle_pullover_config(self):
        """PulloverConfig of this cycle: the one pullover_select used (cached on
        the node each tick), else the node's static configuration."""
        n = self.node
        cached = getattr(n, 'pullover_cycle_config', None)
        return cached if cached is not None else n.pullover_config

    def reroute_safety_shortfall(self, distance):
        """Autoware Mission Planner refuses a reroute while AUTONOMOUS when the
        length shared by the current and the new route, up to the new goal, is
        not above max(v * reroute_time_threshold, minimum_reroute_length)
        (MissionPlanner::check_reroute_safety; 2026-12-09: 48.81 m < 50.13 m at
        5.01 m/s refused the pull-over). Mission Planner skips the check below
        0.01 m/s. Returns the required length when this refuge is closer than
        that plus the configured margin, else None. A prediction only: a refusal
        that still happens is handled by the policy (in-lane handover or ERROR),
        so an unknown ego speed does not reject a candidate here."""
        p, n = self.node.p, self.node
        if not p.get('native_pull_over.reroute_safety_screen', True) or distance is None:
            return None
        try:
            v = n.ego.twist.twist.linear
            speed = math.hypot(float(v.x), float(v.y))
        except (AttributeError, TypeError, ValueError):
            return None
        if not math.isfinite(speed) or speed < .01:
            return None
        required = (max(speed*float(p.get('native_pull_over.reroute_time_threshold_s', 10.)),
                        float(p.get('native_pull_over.minimum_reroute_length_m', 30.)))
                    + float(p.get('native_pull_over.reroute_safety_margin_m', 5.)))
        return required if distance <= required else None

    def planner_feasibility(self):
        """Describe observed plan evidence, never infer hypothetical target feasibility."""
        f, o = self.policy, self.observation
        state, feasible = 'not_assessed', None
        if f.route_attempted:
            kind = 'return' if f.state in ('REQUESTING_RETURN','AWAITING_RESUME_CONFIRMATION',
                                          'RETURNING','COMPLETED','RESTORING_MISSION','ENGAGING') else 'pull_over'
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
            elif kind == 'pull_over' and o.approach_verified and not o.path_verified:state = 'approaching_refuge'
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
            elif not n.legacy_fallback() and not (getattr(n, 'ev_pullover', False)
                    and n.policy.active and f.state in ('NORMAL', 'COMPLETED', DELEGATED)):
                # The hybrid's in-lane policy owns this confirmation; an idle
                # native bridge must not revoke it between release and departure.
                n.clear_resume_confirmation()
        o.resume_authorization = n.resume_binding if n.resume_confirmed else ()
        o.ego_fresh = bool(n.ego is not None and n.fresh(n.ego, n.ego_receipt, ros_now))
        if f.state == 'RECOVERING' and f.mission is not None:
            # Operator recovery is independent of refuge geometry: the restored
            # route is the remaining original mission and the departure plan is
            # the node's own trajectory check (as for the in-lane release).
            try:
                o.route_verified = bool(o.route and (f.mission.matches_return(o.route, f.recover_anchor)
                    if f.recover_anchor is not None else o.route_identity == f.mission.identity))
            except (ValueError, KeyError, TypeError):
                o.route_verified = False
            o.trajectory_verified = bool(n.trajectory_ready(ros_now))
        return o

    def begin_recovery(self, ros_now, base):
        """Operator recovery request (clear_failure service). (accepted, message)."""
        o = self.make_input(ros_now, base)
        accepted, message = self.policy.begin_recovery(o, time.monotonic())
        if accepted:
            # The operator has acknowledged the failure; a sticky localization
            # jump of the failed encounter no longer applies.
            self.localization_changed = False
            self.passage = dict(passed=False, direction=None, reason='not_evaluated')
        return accepted, message

    def _make_input(self,ros_now,base):
        self.candidate_assessments = []
        self.runtime_safety=None
        self._active_safety_checks=None
        self.plan_checks={}
        n=self.node;p=n.p;f=self.policy
        self.safety_context=(id(n.shoulder_result),n.shoulder_map_id,n.route_id)
        self.safety_receipt=time.monotonic()
        outcome=self.router.poll(time.monotonic())
        data=asdict(n.route) if n.route is not None else {}
        entry=n.pullover_entry() if getattr(n, 'ev_pullover', False) else None
        facts=getattr(entry, 'facts', None)
        classifier_valid=bool(facts is not None and facts.valid)
        distance=(abs(facts.s_rel) if classifier_valid and math.isfinite(facts.s_rel) else
                  facts.distance if classifier_valid else base.distance)
        sample_time=base.sample_time
        if getattr(n, 'ev_pullover', False):
            # Confirmation requires distinct accepted source samples. A new policy
            # tick or extrapolated/coasting position is not a new V2X packet.
            sample_time=getattr(entry, 'sample_time', None)
            if sample_time is None:
                sample_time=ros_now
        o=NativeInput(fresh=classifier_valid if getattr(n, 'ev_pullover', False) else base.valid,
            autonomous=base.autonomous,
            autonomous_available=bool(n.mode is not None and n.mode.is_autonomous_mode_available),
            context_valid=n.info is not None and not n.context_changed,
            route=data,route_identity=route_id(data) if data else '',route_version=self.route_version,
            distance=distance,sample_time=sample_time,
            track_generation=n.native_track_generation(),ego_speed=base.ego_speed,
            trigger=getattr(n,'native_trigger',None),
            route_state={RouteState.SET:'SET',RouteState.ARRIVED:'ARRIVED',RouteState.UNSET:'UNSET',RouteState.CHANGING:'CHANGING'}.get(n.route_state.state,'UNKNOWN') if n.route_state else 'UNKNOWN',
            stop_observed=n.adapter.seen_status and n.adapter.own_hold,stop_accepted=n.adapter.hold_confirmed,
            release_accepted=n.adapter.released,
            stop_pending=n.adapter.future is not None,stop_unknown=n.adapter.outcome_unknown,
            routing_pending=self.router.future is not None,
            routing_unknown=any(v.state=='unknown' for v in self.router.ledger.values()),other_stop=bool(n.adapter.other_sources),
            existing_hold=n.adapter.own_hold,continuation_ready=n.release_checks_ready,
            # SRM-timeout hold / release grants, decided by the node (srm_hold.py, ~/release_yield).
            srm_hold=bool(getattr(n,'native_srm_hold',False)),
            yield_cleared=bool(getattr(n,'native_yield_cleared',False)))
        if outcome:
            o.rpc_state=outcome.state;o.rpc_key=outcome.key
            o.rpc_cause=getattr(outcome,'cause','') or '';o.rpc_message=getattr(outcome,'message','') or ''
        o.temporary_route_observed=bool(self.temporary_route_uuid is not None or self.temporary_route_key is not None
                                        or f.owned_route_id is not None)
        if getattr(n, 'ev_pullover', False):
            # In-lane delegation facts (pullover_node.py): the in-lane policy runs
            # beside the native lifecycle only in the classifier's pull-over mode.
            o.inlane_active=bool(n.policy.active)
            o.inlane_completed=bool(getattr(n,'delegated_inlane_completed',False))
            live=getattr(n,'delegated_encounter_live',None)
            o.encounter_live=bool(live()) if callable(live) else False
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
        self.blocker='' if n.shoulder_limits else 'vehicle/planner limits unavailable'
        if f.owns_maneuver:
            self._set_scope('owned',self._owned_scope(o))
            if not self.request_scope_verified():
                # A refused or unknown outcome of this session's own pull-over
                # request is a routing outcome, not a changed context: leave it to
                # the policy's specific handling (in-lane handover or ERROR with
                # the routing reason). Any other scope reason invalidates the context.
                routing_only=bool(f.state=='REQUESTING_PULL_OVER' and self.scope_reasons and
                    set(self.scope_reasons)<=ROUTING_OUTCOME_SCOPE_REASONS)
                # FALLBACK_STOP after a definitively refused request (sim 2026-12-10
                # S2: the classifier re-check aborted the pull-over in the same tick
                # the refusal arrived): Autoware refused before changing anything, so
                # with the route version unchanged, no temporary route and nothing
                # pending or unknown, the refusal is not a context change either.
                # Otherwise the fallback could never resume. An unknown outcome, or
                # any other scope reason, still invalidates the context.
                if not routing_only and f.state=='FALLBACK_STOP' and set(self.scope_reasons)=={'pull_over_request_rejected'}:
                    req=self.router.ledger.get(f'{f.session}:pull_over') if f.route_attempted else None
                    routing_only=bool(req is not None and getattr(req,'definitive_rejection',False)
                        and self.router.future is None
                        and not any(v.state=='unknown' for v in self.router.ledger.values())
                        and self.route_version==f.request_route_version
                        and not o.temporary_route_observed)
                if not routing_only:
                    o.context_valid=False
                self.blocker='request_scope_unverified: '+', '.join(self.scope_reasons or ['unknown'])
        else:
            self._set_scope('none',['no_native_request_under_evaluation'])
        ready_stamp=(self.ready.stamp.sec+self.ready.stamp.nanosec/1e9) if self.ready else -math.inf
        o.planner_ready=bool(self.ready and self.recent(self.ready_receipt)
                             and -(p['future_stamp_tolerance_s']+STAMP_ROUNDING_S)<=ros_now-ready_stamp<=p['input_timeout_s'] and self.router.ready()
                             and n.adapter.client.service_is_ready())
        o.reroute_ready=bool(o.planner_ready and self.ready.availability)
        o.blocker=self.blocker
        # Passage is bound to the approach side recorded for this session's request.
        bound=self.scope if self.scope and self.scope['session']==f.session and f.owns_maneuver else None
        if getattr(n, 'ev_pullover', False):
            passed=n.pullover_passage_ok()
            self.passage=dict(passed=bool(passed), direction=None,
                              reason='' if passed else 'classifier_not_clear', method='EmergencyVehicleObservation')
        else:
            self.passage=passage_evidence(n.motion,f.c.yield_radius_m,(bound['approach_side'] or 'unknown') if bound else None)
            if f.state in ('WAITING_FOR_AMBULANCE','RESTORING_MISSION','ENGAGING') and f.owns_maneuver:
                self.passage=self.parked_passage(ros_now)
        # Classifier pull-over mode: passage also needs the classifier's clear (no
        # vehicle asks for a yield; the yield vehicle is no longer a yield class, is
        # beyond the release distance and its track is not unreliable).
        o.passed_evidence=bool(self.passage['passed'] and n.pullover_passage_ok())
        if self.passage['passed'] and not o.passed_evidence:
            self.passage=dict(self.passage,passed=False,reason='classifier_not_clear')
        _,_,rate=self.range_and_opening_rate(ros_now)
        o.opening_rate_mps=rate if rate is not None else math.nan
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
            if f.mission is not None and search is not None:
                # In-lane resume anchor: the original-route lanelet holding the ego.
                ids={s['preferred_primitive']['id'] for s in f.mission.data()['segments']}
                hit=search.geometry.match(x,y,yaw,ids)
                o.return_anchor_id=hit['id'] if hit and hit['id'] in ids else None
        except (ValueError,KeyError,TypeError):o.context_valid=False;return o
        if not f.mission:
            chosen = self.preflight_candidates(ros_now, data, pose)
            if not f.owns_maneuver:
                self._set_scope('pre_request',self._pre_request_scope(o,data,chosen))
            if chosen:
                o.candidate = chosen
                o.candidate_verified = self.request_scope_verified()
            if not n.shoulder_limits:self.blocker='vehicle/planner limits unavailable'
            elif not o.context_valid:self.blocker='native_runtime_context_invalid'
            elif not chosen:
                self.blocker=('no_runtime_safe_shoulder_candidate' if self.candidate_assessments else
                              n.shoulder_result.get('reason') or 'no_shoulder_candidates')
            elif not o.planner_ready or not o.reroute_ready:self.blocker='native_planner_or_reroute_unavailable'
            elif not o.candidate_verified:
                self.blocker='request_scope_unverified: '+', '.join(self.scope_reasons or ['unknown'])
            o.blocker=self.blocker
            return o
        if not f.candidate or not map_fresh or not n.shoulder_limits:return o
        candidate=f.candidate;shoulder=search.shoulders.get(candidate['lanelet_id'])
        if not shoulder:o.context_valid=False;return o
        self.runtime_safety=dict(candidate_key=candidate_key(candidate),
            safety_checks=checks(candidate['lanelet_id'],'BLOCKED','Native maneuver prerequisites prevent evaluation'))
        safety=self.runtime_safety['safety_checks']
        margin=max(.30,n.search_config.boundary_margin_m);limits=n.shoulder_limits
        road_margin=n.search_config.road_side_margin_m   # shoulder containment only
        # Moving maneuver sweep (refuge entry/exit) against the road+refuge corridor:
        # Goal Planner's turn-in brought the front corner 0.25 m from the refuge's
        # outer edge (2026-11-17). Honor the configured sweep margin without capping it.
        # Localization budget (safety review 2026-12-03): every live-footprint and
        # swept-path margin adds pull_over.localization_uncertainty_m (0 in the
        # planning simulator, whose localization is exact).
        localization=max(0.,float(p.get('pull_over.localization_uncertainty_m',0.)))
        sweep_margin=max(0.,p['pull_over.maneuver_sweep_margin_m'])+localization
        o.inside_shoulder=covered(pose,shoulder['polygon'],limits,margin,road_margin)
        try:
            gx,gy,_,_=pose_tuple(data['goal_pose'])
            o.at_refuge_goal=bool(o.inside_shoulder and math.hypot(gx-x,gy-y)<=f.c.arrival_reach_m)
        except (ValueError,KeyError,TypeError):o.at_refuge_goal=False
        original=f.mission.data()
        # In-lane fallback after a pull-over request: the original mission is put
        # back in place (clear, set_return) and then verified as a return route.
        restoring=f.state=='FALLBACK_STOP' and getattr(f,'fallback_restore',None) in ('clear','set')
        restored=f.state=='FALLBACK_STOP' and getattr(f,'fallback_restore',None) in ('set','done')
        pending=f.state in ('REQUESTING_PULL_OVER','REQUESTING_RETURN','RESTORING_MISSION') or restoring
        kind='return' if f.state in ('REQUESTING_RETURN','AWAITING_RESUME_CONFIRMATION','RETURNING',
                                     'RESTORING_MISSION','ENGAGING') or restored else 'pull_over'
        allowed_id=f.owned_route_id or f.mission.identity
        if o.route_identity!=allowed_id and not (pending and o.route_version>f.request_route_version):o.unexpected_route=True
        if kind=='pull_over':
            goal=data.get('goal_pose',{})
            try:
                gx,gy,gz,ga=pose_tuple(goal);tx,ty,tz,ta=pose_tuple(candidate['goal_pose'])
                expected_ids={item['id'] for s in original['segments'] for item in s['primitives']}
                current_ids={item['id'] for s in data['segments'] for item in s['primitives']}
                goal_contained=covered(goal,shoulder['polygon'],limits,margin,road_margin)
                # A refined goal moved into the intersection clearance is not accepted either.
                goal_conflict=_intersection_conflict(n,goal,limits,margin,road_margin) if goal_contained else None
                goal_contained=bool(goal_contained and not goal_conflict)
                record(safety,'full_footprint','OK' if goal_contained else 'REJECT',
                       'Observed native goal full-footprint containment and intersection clearance',
                       dict(goal_pose=goal,margin_m=margin,required_margin_m=.30,road_side_margin_m=road_margin,vehicle_limits=limits,
                            intersection_conflict=None if not goal_conflict else
                            dict(kind=goal_conflict[0],distance_m=round(goal_conflict[1],2))),
                       source='native_safety.covered',scope='runtime')
                # Native-map elevation at the observed goal itself: a refined goal
                # lies elsewhere on a sloped refuge (0.23 m over 19.4 m seen live).
                ez=target_pose(dict(target=dict(x=gx,y=gy,yaw=ga)),shoulder)['position']['z']
                road_z=road_elevations(n,candidate,gx,gy)
                vertical_error=min(abs(gz-z) for z in (ez,*road_z))
                record(safety,'native_elevation','OK' if vertical_error<=f.c.goal_vertical_tolerance_m else 'REJECT',
                       'Observed native goal elevation compared with the native-map shoulder and route-road elevation at that goal',
                       dict(observed_goal_z_m=gz,map_z_m=ez,road_map_z_m=road_z[0] if road_z else None,
                            requested_target_z_m=tz,vertical_error_m=vertical_error,
                            vertical_tolerance_m=f.c.goal_vertical_tolerance_m),
                       source='native_bridge.NativeBridge._make_input',scope='runtime')
                shift=math.hypot(gx-tx,gy-ty)
                forward=(gx-tx)*math.cos(ta)+(gy-ty)*math.sin(ta)
                # Farther than the goal tolerance only as an owned Goal Planner
                # refinement: observed event, same pinned UUID, inside the refuge,
                # within its search window, and timing re-checked once per goal.
                refined=bool(f.c.goal_tolerance_m<shift and
                             -f.c.modified_goal_max_backward_m<=forward<=f.c.modified_goal_max_forward_m and
                             goal_contained and self.modified_goal_owned(ros_now,data,shoulder))
                timing=None
                if refined:
                    # Relative to the last goal whose timing was proven: the screened
                    # request, or a refinement proven here. Small extra shifts do not
                    # move that base, so they cannot accumulate past the limit.
                    bx,by=self.timed_goal if self.timed_goal else (tx,ty)
                    extra=(gx-bx)*math.cos(ta)+(gy-by)*math.sin(ta)
                    if extra<=f.c.modified_goal_untimed_extra_m:
                        timing=dict(ok=True,reason='within_untimed_extra_of_timed_goal',extra_m=round(extra,3),
                                    distance_m=None,required_s=None,available_s=None)
                    elif (self.classifier_motion() or {}).get('reliable') is not True:
                        # Relative motion is deliberately unreliable e.g. while the
                        # ambulance crosses an intersection: no evidence of danger.
                        # Window/containment/ownership still hold; the straight-line
                        # critical distance runs every cycle. The proven base stays.
                        timing=dict(ok=True,reason='timing_not_evaluable_motion_unreliable',extra_m=round(extra,3),
                                    distance_m=None,required_s=None,available_s=None)
                    else:
                        timing=self.refinement_timing(gx,gy,ta,base.ego_speed)
                        timing['extra_m']=round(extra,3)
                        if timing['ok']:self.timed_goal=(gx,gy)
                    refined=timing['ok']
                self.goal_refinement=dict(shift_m=round(shift,3),forward_m=round(forward,3),
                    accepted=shift<=f.c.goal_tolerance_m or refined,refined=refined,
                    max_forward_m=f.c.modified_goal_max_forward_m,max_backward_m=f.c.modified_goal_max_backward_m,
                    timing=timing)
                o.route_verified=bool(goal_contained and
                    (shift<=f.c.goal_tolerance_m or refined) and
                    vertical_error<=f.c.goal_vertical_tolerance_m and
                    abs(math.remainder(ga-ta,2*math.pi))<=f.c.heading_tolerance_rad and
                    current_ids<=(expected_ids|{candidate['lanelet_id']}))
            except (ValueError,KeyError,TypeError):o.route_verified=False
            if (pending and o.route_verified and o.route_version>f.request_route_version and
                outcome and outcome.state=='accepted' and outcome.key==f'{f.session}:pull_over' and
                data.get('uuid')!=original.get('uuid')):
                # Pin only the unmodified requested goal; later observations
                # cannot replace this UUID while the request is still pending.
                uuid=data.get('uuid',{}).get('uuid',[])
                if (self.temporary_route_uuid is None and
                    same_requested_goal(data['goal_pose'], candidate['goal_pose'], f.c.goal_vertical_tolerance_m,
                                        road_elevations(n,candidate,candidate['target']['x'],candidate['target']['y'])) and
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
            o.route_verified=f.mission.matches_return(data,self.return_anchor_id())
        if f.owned_route_id and not pending and not o.route_verified:o.unexpected_route=True
        road_ids={item['id'] for s in original['segments'] for item in s['primitives']}
        try:
            remaining_ids={item['id'] for s in f.mission.remaining(self.return_anchor_id())['segments']
                           for item in s['primitives']}
        except (ValueError,KeyError,TypeError):remaining_ids=set()
        road_polygons=[search.geometry.lanes[i]['polygon'] for i in road_ids if i in search.geometry.lanes]
        o.inside_return_road=any(covered(pose,poly,limits,margin) for poly in road_polygons)
        polygons=road_polygons+[shoulder['polygon']]
        # While the ego drives a validated refuge entry/exit, its live footprint
        # gets the margin that plan was swept with; otherwise (approach in lane,
        # parked, waiting) the parked/footprint margin. Returning from a shoulder
        # end the ego passed 0.25 m from an unmapped wedge and the 0.3 m check
        # ended the departure with no grace (edney_fhwa, 2026-12-03).
        moving=(f.state in MANEUVER_STATES or (f.state == 'REQUESTING_PULL_OVER'
                and math.isfinite(o.ego_speed) and abs(o.ego_speed) >= f.c.stopped_speed_mps))
        corridor_margin=sweep_margin if moving else margin+localization
        contained=unary_union([Polygon(poly) for poly in polygons]).covers(footprint(pose,limits,corridor_margin))
        record(safety,'full_footprint','OK' if contained else 'REJECT','Current ego full-footprint corridor containment',
               dict(pose=pose,margin_m=corridor_margin,required_margin_m=.30,parked_margin_m=margin,
                    maneuver_sweep_margin_applied=moving,localization_uncertainty_m=localization,vehicle_limits=limits),
               source='native_bridge.NativeBridge._make_input',scope='runtime')
        o.context_valid &= contained
        # The original driving corridor alone (no refuge): the in-lane handover
        # after a refused request needs the whole footprint on the original road.
        # Cached per map geometry and route lanelet set: rebuilding the union every
        # tick doubled the per-tick geometry cost (sim 2026-12-10: 0.15-0.2 s ticks).
        corridor_key=(id(search.geometry),frozenset(i for i in road_ids if i in search.geometry.lanes))
        if getattr(self,'_corridor_cache',(None,None))[0]!=corridor_key:
            self._corridor_cache=(corridor_key,unary_union([Polygon(poly) for poly in road_polygons])
                                  if road_polygons else None)
        corridor=self._corridor_cache[1]
        o.inside_original_corridor=bool(corridor is not None and corridor.covers(footprint(pose,limits,corridor_margin)))
        occupancy=n.obstacle_regions(ros_now)
        min_receipt=max(self.route_receipt,f.route_requested_at or -math.inf)
        approach_path=False
        # Diagnostics only: which sub-check decided path/trajectory verification.
        pc=self.plan_checks=dict(kind=kind,path_fresh=bool(self.path and n.fresh(self.path,self.path_receipt,ros_now)
                                                             and self.path_receipt>min_receipt))
        if pc['path_fresh']:
            points=asdict(self.path)['points']
            lane_ids={i for pt in points for i in pt['lane_ids']}
            body=path_from_ego([pt['point'] for pt in points],pose,
                               heading_tolerance=f.c.heading_tolerance_rad)
            near=bool(body)
            return_tail=[]
            if kind=='return':
                body=truncate_by_arc(body,f.c.return_check_horizon_m)
                tail_reach=p.get('native_pull_over.return_goal_tail_reach_m',0.)
                if (isinstance(tail_reach,(int,float)) and not isinstance(tail_reach,bool) and 0<tail_reach
                        and f.mission is not None):
                    try:mission_goal=f.mission.data()['goal_pose']
                    except (ValueError,KeyError,TypeError):mission_goal={}
                    kept,dropped=trim_goal_connection_tail(body,mission_goal,float(tail_reach))
                    if dropped:
                        gx,gy,_,_=pose_tuple(mission_goal)
                        for q in body[len(kept):]:
                            x,y,_,yaw=pose_tuple(q['pose'])
                            return_tail.append(dict(x=round(x,3),y=round(y,3),yaw=round(yaw,3),
                                                    to_mission_goal_m=round(math.hypot(x-gx,y-gy),3)))
                        body=kept
            trimmed=0
            if kind=='pull_over' and candidate['lanelet_id'] not in lane_ids:
                body,trimmed=trim_goal_connection_tail(body,data.get('goal_pose',{}),f.c.approach_goal_reach_m,
                                                       abort_goal_arc=f.c.approach_minimum_goal_arc_m)
            labelled=all(pt['lane_ids'] for pt in points)
            unexpected=sorted(lane_ids-(road_ids|{candidate['lanelet_id']}))
            prerequisites=bool(near and labelled and not unexpected)
            # Corridor clearance of the planned path: gated unless this kind's gate parameter is false
            # (vehicle_hil_pullover: the smoothed trajectory alone gates, decision 2026-12-30).
            gate_key=('native_pull_over.pull_in_path_clearance_gate' if kind=='pull_over'
                      else 'native_pull_over.return_path_clearance_gate')
            path_gate=bool(p.get(gate_key,True) is not False)
            path_clearance={} if not path_gate else None
            o.path_verified=bool(prerequisites and
                self._checked_path(body,polygons,limits,sweep_margin,occupancy,p['native_pull_over.maximum_path_gap_m'],safety,'owned_candidate_path',
                                   corridor_gate=path_gate,clearance=path_clearance))
            pc.update(path_clearance_gate=path_gate)
            if path_clearance:
                pc.update(path_clearance_m=path_clearance.get('min_m'),path_clearance_at=path_clearance.get('pose'),
                          path_clearance_required_m=round(sweep_margin,3))
            pc.update(path_point_count=len(points),path_near_ego=near,path_all_points_labelled=labelled,
                      approach_goal_tail_trimmed_points=trimmed,
                      return_goal_tail_dropped_points=len(return_tail),
                      return_goal_tail_dropped=return_tail,
                      path_lane_ids=sorted(lane_ids),path_unexpected_lane_ids=unexpected,
                      path_swept_ok=o.path_verified if prerequisites else None)
            if kind=='pull_over':
                # Before Goal Planner activates, the same checked path stays on the
                # original road and leads to the refuge goal.
                approach_path=bool(o.path_verified and candidate['lanelet_id'] not in lane_ids)
                o.goal_arc_m=arc_to_goal(body,data.get('goal_pose',{}),f.c.approach_goal_reach_m)
                if math.isfinite(o.goal_arc_m):
                    try:
                        ax,ay,_,_=pose_tuple(data['goal_pose']);self.last_goal_arc=(ax,ay,o.goal_arc_m)
                    except (ValueError,KeyError,TypeError):pass
                # The path must end, stopped, at the route's refuge goal inside the
                # selected refuge - not merely somewhere in the corridor.
                end_lane=bool(body and candidate['lanelet_id'] in lane_ids)
                end_in=bool(end_lane and covered(body[-1]['pose'],shoulder['polygon'],limits,margin,road_margin))
                end_stopped=bool(end_in and abs(body[-1]['longitudinal_velocity_mps'])<f.c.stopped_speed_mps)
                end_at=bool(end_stopped and ends_at(body[-1]['pose'],data.get('goal_pose',{}),f.c.goal_tolerance_m,f.c.heading_tolerance_rad))
                pc.update(path_reaches_refuge_lanelet=end_lane,path_end_in_refuge=end_in if end_lane else None,
                          path_end_stopped=end_stopped if end_in else None,path_end_at_goal=end_at if end_stopped else None)
                o.path_verified &= end_at
            else:
                # The return path starts at the stopped ego (path_from_ego) and must
                # end on the remaining original route, heading along that lane.
                o.path_verified &= bool(body and lane_ids & road_ids and
                    set(points[-1]['lane_ids'])<=remaining_ids and
                    rejoins_route(body[-1]['pose'],search.geometry.lanes,remaining_ids,f.c.heading_tolerance_rad))
        pc['trajectory_fresh']=bool(n.fresh(n.trajectory,n.trajectory_receipt,ros_now) and n.trajectory_receipt>min_receipt)
        if pc['trajectory_fresh']:
            points=path_from_ego(asdict(n.trajectory)['points'],pose,
                                 heading_tolerance=f.c.heading_tolerance_rad)
            near=bool(points)
            beyond_stop=0
            if kind=='return':
                points=truncate_by_arc(points,f.c.return_check_horizon_m)
            if kind=='pull_over' and approach_path:
                # Approach only (verified lane path, refuge path not yet output):
                # the ego stops at the trajectory's first stopped point.
                period=1./float(p['control_update_rate_hz'])
                points,beyond_stop=truncate_at_stop(points,f.c.stopped_speed_mps,
                    min_stop_arc=abs(base.ego_speed if math.isfinite(base.ego_speed) else 0.)*(period+f.c.stop_cut_latency_s))
            # Measured (and still gated) whenever the planned path's clearance is not gated for this kind.
            trajectory_clearance=({} if p.get('native_pull_over.pull_in_path_clearance_gate' if kind=='pull_over'
                                              else 'native_pull_over.return_path_clearance_gate',True) is False
                                  else None)
            trajectory_margin=sweep_margin
            required=p.get('native_pull_over.return_trajectory_clearance_m',0.)
            if (kind=='return' and isinstance(required,(int,float)) and not isinstance(required,bool)
                    and math.isfinite(required) and required>0):
                trajectory_margin=float(required)
            o.trajectory_verified=bool(near and self._checked_path(points,polygons,limits,trajectory_margin,occupancy,p['native_pull_over.maximum_path_gap_m'],safety,'owned_candidate_trajectory',
                                                                   clearance=trajectory_clearance))
            if trajectory_clearance:
                pc.update(trajectory_clearance_m=trajectory_clearance.get('min_m'),
                          trajectory_clearance_at=trajectory_clearance.get('pose'),
                          trajectory_clearance_required_m=round(trajectory_margin,3))
            pc.update(trajectory_near_ego=near,trajectory_swept_ok=o.trajectory_verified if near else None,
                      approach_trajectory_points_beyond_stop=beyond_stop)
            if kind=='pull_over':
                o.approach_verified=bool(approach_path and o.trajectory_verified and
                                         math.isfinite(o.goal_arc_m))
            if kind=='return':
                o.trajectory_verified &= bool(points and rejoins_route(points[-1]['pose'],
                    search.geometry.lanes,remaining_ids,f.c.heading_tolerance_rad))
            if kind=='pull_over':
                t_in=bool(points and covered(points[-1]['pose'],shoulder['polygon'],limits,margin,road_margin))
                t_stopped=bool(t_in and abs(points[-1]['longitudinal_velocity_mps'])<f.c.stopped_speed_mps)
                t_at=bool(t_stopped and ends_at(points[-1]['pose'],data.get('goal_pose',{}),f.c.goal_tolerance_m,f.c.heading_tolerance_rad))
                pc.update(trajectory_end_in_refuge=t_in,trajectory_end_stopped=t_stopped if t_in else None,
                          trajectory_end_at_goal=t_at if t_stopped else None)
                o.trajectory_verified &= t_at
                if (o.context_valid and o.route_state=='SET' and o.route_verified and o.path_verified and o.trajectory_verified
                    and not o.unexpected_route and self.modified_goal_owned(ros_now,data,shoulder)):
                    modified=asdict(self.modified_goal)
                    mx,my,_,_=pose_tuple(modified['pose']);tx,ty,_,_=pose_tuple(points[-1]['pose'])
                    if (modified['uuid']==data['uuid'] and
                        math.hypot(mx-tx,my-ty)<=f.c.goal_tolerance_m):
                        o.prearrival_stop_ready=prearrival_stop_ready(points,pose,modified['pose'],
                            shoulder['polygon'],limits,margin,occupancy,base.ego_speed,
                            f.c.stop_deceleration_mps2,f.c.stop_response_time_s,
                            f.c.prearrival_reserve_m,p['native_pull_over.maximum_path_gap_m'],diagnostics=safety,
                            source_gap_limit=p['native_pull_over.maximum_source_path_gap_m'],road_side_margin=road_margin)
        if f.state in ('RETURNING','ENGAGING'):
            if self.release_origin is None:self.release_origin=(x,y)
            o.movement_confirmed=math.hypot(x-self.release_origin[0],y-self.release_origin[1])>limits['length'] and base.ego_speed>f.c.stopped_speed_mps
        return o

    def arch_c_ok(self, kind):
        """Arch C gate (vehicle_hil_pullover; arch_c_node.arch_c_route_block): only where the node has an
        arming window. Every other profile is unchanged."""
        node = self.node
        if getattr(node, 'arming', None) is None:
            return True
        return not node.arch_c_route_block(kind)

    def tick(self,ros_now,base,authorized):
        if self.policy.state not in ('RETURNING','ENGAGING'):self.release_origin=None
        self.observation=self.make_input(ros_now,base)
        previous=(self.policy.state,self.policy.reason)
        intent=self.policy.step(time.monotonic(),self.observation)
        if (getattr(self.node, 'ev_pullover', False) and previous[0] == 'REQUESTING_PULL_OVER'
                and self.policy.state == 'FALLBACK_STOP'
                and not getattr(self.policy, 'lateral_move_started', False)):
            from dataclasses import replace
            from .ev_pullover import IN_LANE
            why = 'fallback: '+self.policy.reason
            self.node.pullover_mode = replace(self.node.pullover_mode, mode=IN_LANE, reason=why,
                                              text='IN-LANE: '+why, ready=False)
        restore_progress=(previous[0]==self.policy.state=='FALLBACK_STOP'
                          and getattr(self.policy,'fallback_restore',None) is not None)
        if (self.policy.state in FAILURE_STATES and (self.policy.state,self.policy.reason)!=previous
                and not restore_progress):
            self.record_failure(previous[0],ros_now,base)
        if intent.kind in ('pull_over','return'):
            candidate=self.policy.candidate
            # The scope result of this tick was computed before the step: the
            # pre-request evidence for a pull-over, the owned evidence for a return.
            route_authorized=bool(authorized and self.request_scope_verified() and self.observation.context_valid)
            if intent.kind=='pull_over':
                self.temporary_route_uuid=None;self.temporary_route_key=None
                self.request_ros_time=ros_now
                self.modified_goal=None;self.modified_goal_receipt=-math.inf
                self.goal_refinement=None
                self.timed_goal=None;self.last_goal_arc=None
                data=dict(goal=candidate['goal_pose'],waypoints=[],allow_goal_modification=True)
                route_authorized &= bool(self.observation.candidate_verified)
                self._bind_scope(ros_now)
            else:
                data=self.policy.mission.remaining(self.return_anchor_id())
                # Restoring the mission needs this session's own acknowledged hold
                # and passage evidence for the approach side bound to the request;
                # an in-lane resume has the policy's confirmed radius clearance.
                cleared=(self.passage['passed'] or (self.policy.inlane_resume and self.policy.auto_resume)
                         or self.observation.yield_cleared)
                route_authorized &= bool(cleared and self.observation.stop_observed
                                         and self.observation.stop_accepted)
            self.router.submit(intent.key,intent.kind,data,time.monotonic(),
                authorized=bool(route_authorized and self.arch_c_ok(intent.kind)),
                stop_pending=self.node.adapter.future is not None)
        elif intent.kind in ('clear','set_return','engage') and self.policy.state=='RECOVERING':
            # Operator recovery: the policy checked standstill, hold, ambulance
            # distance and pending calls for this step.
            f=self.policy
            data=(f.mission.remaining(f.recover_anchor) if intent.kind=='set_return' else {})
            self.router.submit(intent.key,intent.kind,data,time.monotonic(),
                authorized=bool(authorized and self.arch_c_ok(intent.kind)),
                stop_pending=self.node.adapter.future is not None)
        elif intent.kind in ('clear','set_return') and self.policy.state=='FALLBACK_STOP':
            # In-lane fallback after a pull-over request: the policy checked
            # standstill, the own accepted stop and that nothing is pending.
            f=self.policy
            restore_authorized=bool(authorized and self.observation.context_valid
                                    and self.observation.stop_observed and self.observation.stop_accepted)
            data=(f.mission.remaining(f.return_anchor) if intent.kind=='set_return' else {})
            self.router.submit(intent.key,intent.kind,data,time.monotonic(),
                authorized=bool(restore_authorized and self.arch_c_ok(intent.kind)),
                stop_pending=self.node.adapter.future is not None)
        elif intent.kind in ('clear','set_return','engage'):
            # Automatic resume after an arrival: only for this encounter's own
            # arrival, with confirmed passage and a fully valid context.
            f=self.policy
            resume_authorized=bool(authorized and f.auto_resume and f.arrived
                                   and (self.passage['passed'] or self.observation.yield_cleared)
                                   and self.observation.context_valid)
            data=(f.mission.remaining(f.candidate['road_lanelet_id']) if intent.kind=='set_return' else {})
            self.router.submit(intent.key,intent.kind,data,time.monotonic(),
                authorized=bool(resume_authorized and self.arch_c_ok(intent.kind)),
                stop_pending=self.node.adapter.future is not None)
        return intent

    def record_failure(self,from_state,ros_now,base):
        """Diagnostics only: the evidence of the tick in which ERROR or
        FALLBACK_STOP was entered, so the cause stays visible afterwards."""
        n,f,o=self.node,self.policy,self.observation
        finite=lambda v:round(v,3) if isinstance(v,(int,float)) and math.isfinite(v) else None
        self.failure_seq+=1
        record=dict(seq=self.failure_seq,state=f.state,from_state=from_state,reason=f.reason,
            ros_time_s=finite(ros_now),
            input_reason=getattr(base,'reason',''),
            blocker=o.blocker,
            context_change_reasons=list(getattr(n,'context_change_reasons',[])),
            stale_inputs=list(getattr(n,'stale_inputs',None) or []),
            scope_reasons=list(self.scope_reasons),
            plan_reason=f.plan_reason,
            plan_checks=dict(self.plan_checks),
            track_generation=dict(observed=o.track_generation,encounter=f.generation),
            inputs=dict(fresh=o.fresh,context_valid=o.context_valid,autonomous=o.autonomous,
                planner_ready=o.planner_ready,route_state=o.route_state,
                unexpected_route=o.unexpected_route,route_verified=o.route_verified,
                path_verified=o.path_verified,trajectory_verified=o.trajectory_verified,
                approach_verified=o.approach_verified,inside_shoulder=o.inside_shoulder,
                at_refuge_goal=o.at_refuge_goal,distance_m=finite(o.distance),
                critical_distance_m=finite(f.c.critical_distance_m),
                ego_speed_mps=finite(o.ego_speed),goal_arc_m=finite(o.goal_arc_m),
                stop_observed=o.stop_observed,stop_pending=o.stop_pending,stop_unknown=o.stop_unknown,
                routing_pending=o.routing_pending,routing_unknown=o.routing_unknown,
                other_stop=o.other_stop,existing_hold=o.existing_hold,rpc_state=o.rpc_state),
            other_stop_sources=sorted(str(v) for v in (getattr(n.adapter,'other_sources',None) or [])),
            routing=self.routing_snapshot(),
            handover=dict(f.handover) if getattr(f,'handover',None) else None,
            failure_class=self.failure_class(record_reason=f.reason,from_state=from_state))
        self.failures=(self.failures+[record])[-5:]

    def routing_snapshot(self):
        """Routing evidence of this session, to tell apart: service unavailable,
        explicit rejection, timeout/unknown, accepted request followed by an
        unexpected route, and no request at all."""
        f,router=self.policy,self.router
        key=f'{f.session}:pull_over' if f.route_attempted else None
        outcome=router.ledger.get(key) if key else None
        def ready(kind):
            client=router.clients.get(kind)
            try:return bool(client.service_is_ready()) if client is not None else None
            except Exception:return None  # noqa: BLE001 - diagnostics only
        return dict(request_key=key,
            outcome=outcome.as_dict() if outcome is not None and hasattr(outcome,'as_dict') else
                (dict(state=outcome.state,message=outcome.message) if outcome is not None else None),
            last_outcome=router.outcome.as_dict() if router.outcome is not None and hasattr(router.outcome,'as_dict') else None,
            pending=router.future is not None,
            unknown_keys=sorted(k for k,v in router.ledger.items() if v.state=='unknown'),
            service_ready=dict(pull_over=ready('pull_over'),return_=ready('return'),clear=ready('clear')),
            original_route_id=f.mission.identity if f.mission else None,
            current_route_id=self.observation.route_identity or None,
            route_version=self.route_version,request_route_version=f.request_route_version,
            route_changed_since_request=bool(f.route_attempted and (self.route_version!=f.request_route_version)),
            temporary_route_uuid_pinned=self.temporary_route_uuid is not None,
            temporary_route_key=self.temporary_route_key,
            owned_route_id=f.owned_route_id,
            temporary_route_observed=bool(self.temporary_route_uuid is not None or f.owned_route_id is not None))

    def failure_class(self,record_reason='',from_state=''):
        """One label for what ended the encounter (diagnostics only)."""
        f,o=self.policy,self.observation
        outcome=self.router.ledger.get(f'{f.session}:pull_over') if f.route_attempted else None
        # After arrival in the refuge the pull-over itself succeeded; a failure while
        # restoring/engaging/recovering is a return failure (sim 2026-12-10: return
        # trajectory failed the swept-corridor check during ENGAGING).
        if getattr(f,'arrived',False) and from_state in ('RESTORING_MISSION','ENGAGING','RECOVERING',
                'AWAITING_RESUME_CONFIRMATION','WAITING_FOR_AMBULANCE'):
            return 'return_not_verified' if from_state in ('ENGAGING','RECOVERING') else 'post_arrival_failure'
        if getattr(f,'operator_hold',False):return 'interrupted_lateral_maneuver'
        if outcome is not None:
            cause=getattr(outcome,'cause','')
            if outcome.state=='rejected':
                return 'routing_service_unavailable' if cause=='service_unavailable' else 'routing_rejected'
            if outcome.state=='unknown':return 'routing_outcome_unknown'
            if outcome.state=='accepted' and (o.unexpected_route or 'verification' in record_reason):
                return 'accepted_request_unexpected_route'
        if not o.fresh and not o.srm_hold:return 'observation_lost'
        if not o.context_valid:return 'context_invalidated'
        return 'other'

    def status(self):
        f=self.policy;o=self.router.outcome
        return dict(state=f.state,reason=f.reason,dry_run=self.router.dry_run,
            resume_confirmation_required=True,resume_confirmed=self.node.resume_confirmed,
            awaiting_resume_confirmation=f.state=='AWAITING_RESUME_CONFIRMATION',
            route_actions_enabled=self.node.p['native_pull_over.route_actions_enabled'],
            execution_authorized=bool(self.request_scope_verified() and self.observation.context_valid),
            request_scope_verified=self.request_scope_verified(),
            request_scope=dict(verified=self.request_scope_verified(),phase=self.scope_phase,
                reasons=list(self.scope_reasons),
                binding=dict(self.scope,temporary_route_uuid=self.temporary_route_uuid) if self.scope else None),
            passage=dict(self.passage),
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
                projection_mode='autoware_map',
                vehicle_limits_id=digest(self.node.shoulder_limits) if self.node.shoulder_limits else None,
                safety_policy_id=self.safety_policy_id),
            route_result=o.state if o else 'not_requested',
            route_result_message=getattr(o, 'message', None),
            route_result_cause=getattr(o, 'cause', None) or None,
            routing=self.routing_snapshot(),
            delegated_to_in_lane=f.delegated,
            rejection_handover=dict(f.handover) if getattr(f, 'handover', None) else None,
            intent=self.router.last_intent,
            original_mission_id=f.mission.identity if f.mission else None,owned_route_id=f.owned_route_id,
            route_verified=self.observation.route_verified,path_verified=self.observation.path_verified,
            plan_checks=dict(self.plan_checks),
            last_failure=self.failures[-1] if self.failures else None,
            failure_history=[dict(seq=r['seq'],state=r['state'],from_state=r['from_state'],
                reason=r['reason'],ros_time_s=r['ros_time_s']) for r in self.failures],
            resume_progress=dict(arrived=f.arrived,auto_resume=f.auto_resume,inlane_resume=f.inlane_resume,
                restore_step=f.restore_step if f.state=='RESTORING_MISSION' else None,
                engage_step=f.engage_step if f.state=='ENGAGING' else None,
                recover_step=f.recover_step if f.state=='RECOVERING' else None,
                return_anchor_id=f.return_anchor),
            trajectory_verified=self.observation.trajectory_verified,inside_shoulder=self.observation.inside_shoulder,
            inside_return_road=self.observation.inside_return_road,
            movement_confirmed=self.observation.movement_confirmed,
            approach_verified=self.observation.approach_verified,
            goal_refinement=self.goal_refinement,
            goal_arc_m=self.observation.goal_arc_m if math.isfinite(self.observation.goal_arc_m) else None,
            goal_planner_request_length_m=(lambda v:v if math.isfinite(v) else None)(
                self.policy.goal_planner_request_length(self.observation.ego_speed)),
            passed_evidence=self.observation.passed_evidence,
            prearrival_stop_ready=self.observation.prearrival_stop_ready,
            prearrival_stop_requested=f.prearrival_stop_requested)
