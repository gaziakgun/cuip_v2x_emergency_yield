"""V2X coordinator: Autoware retains all control and trajectory generation."""
import copy
import dataclasses
import os
import hashlib
import json
import math
import time
from shapely.errors import ShapelyError

import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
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
from autoware_internal_planning_msgs.msg import VelocityLimit, VelocityLimitClearCommand, VelocityLimitConstraints
from autoware_internal_planning_msgs.msg import PlanningFactorArray
from autoware_adapi_v1_msgs.msg import OperationModeState, RouteState
from tier4_control_msgs.msg import IsStopped

from .srm_adapter import read_srm
from .emergency_tracker import EmergencyTracker
from .map_info_projection import MapInfoProjection
from .yield_decision import Config, Observation
from .srm_hold import SrmHoldConfig, SrmHoldPolicy, classify as classify_ambulance
from .retrigger import RetriggerConfig, RetriggerSuppression
from .ev_node import EV_INPUT_QUEUE_DEPTH, EvNodeMixin
from .pullover_node import PulloverNodeMixin
from .ev_pullover import classifier_motion
from . import planning_factors as pf
from .autoware_adapter import AutowareAdapter, StopAckConfig
from . import stop_supervision as ss
from . import heartbeat as hb
from types import SimpleNamespace
from .road_geometry import project
from .shoulder_search import (
    SearchConfig, ShoulderSearch, load_limits, relative_motion, geometry_status, PLANNING_BLOCKER,
    motion_status, point_at)
from .deployment import (native_execution_blockers, native_execution_requested, startup_refusal,
                         deployment_profile_refusal, HIL_PROFILE, hil_domain_refusal,
                         VEHICLE_HIL_PROFILES, vehicle_hil_domain_refusal, VEHICLE_HIL_PULLOVER_PROFILE)
from .action_authority import (ActionAuthority, VELOCITY_LIMIT, STOP, ROUTE, LATERAL, LANE_CHANGE, SHADOW_FACTOR_TOPIC, SHADOW_WALL_TOPIC,
                               create_publisher as create_guarded_publisher, is_real,
                               reject_parameter_updates)
from .shoulder_policy import ShoulderYieldDecision
from . import hypothetical_shadow
from . import hil_safety
from . import status_split
from .arch_c_node import ArchCNodeMixin
from .native_bridge import NativeBridge, DEFAULTS as NATIVE_DEFAULTS
from .native_mission import FUTURE_STAMP_TOLERANCE_S, MAX_FUTURE_STAMP_TOLERANCE_S, STAMP_ROUNDING_S
from .safety_diagnostics import (status_fields as safety_status_fields,
                                 candidate_key as safety_candidate_key, legacy_payload,
                                 unavailable_status as unavailable_safety_status)


def fingerprint(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


VELOCITY_LIMIT_SENDER = 'cuip_v2x_emergency_yield'
# Native states in which an SRM loss is covered by the SRM-timeout hold policy
# instead of failing to ERROR (the yield is in progress or being released).
NATIVE_HOLD_STATES = ('REQUESTING_PULL_OVER', 'PULLING_OVER', 'WAITING_FOR_AMBULANCE', 'FALLBACK_STOP',
                      'REQUESTING_RETURN', 'AWAITING_RESUME_CONFIRMATION', 'RETURNING',
                      'RESTORING_MISSION', 'ENGAGING')


class EmergencyYieldNode(ArchCNodeMixin, EvNodeMixin, PulloverNodeMixin, Node):
    def __init__(self):
        super().__init__('emergency_yield')
        defaults = dict(Config().__dict__, srm_topic='/v2x/srm', station_id=19,
                        srm_timeout_s=1., control_update_rate_hz=10., preferred_shoulder_side='right',
                        ego_topic='/localization/kinematic_state',
                        route_topic='/planning/mission_planning/route',
                        trajectory_topic='/planning/scenario_planning/trajectory',
                        stop_service='/control/vehicle_cmd_gate/set_stop',
                        request_source='cuip_v2x_emergency_yield',
                        input_timeout_s=1., future_stamp_tolerance_s=FUTURE_STAMP_TOLERANCE_S,
                        execute_actions=False)
        # Watchdog (yield_supervisor.py): heartbeat every tick; a stop the supervisor
        # left under its own source is adopted at (re)start (heartbeat.py).
        defaults.update(hb.WATCHDOG_DEFAULTS)
        # SRM-timeout hold policy (srm_hold.py).
        defaults.update({'srm_hold.'+k: v for k, v in SrmHoldConfig().__dict__.items()})
        # Re-trigger suppression (retrigger.py): after a completed yield or an
        # operator release, the same station is ignored until seen ahead beyond
        # the release radius or silent for this long.
        defaults['retrigger.srm_silence_s'] = RetriggerConfig().srm_silence_s
        defaults.update({'pull_over.enabled': False, 'pull_over.detection_distance_m': 150.,
                         'pull_over.preferred_shoulder_side': 'right',
                         'pull_over.ambulance_confirmation_sec': .5,
                         'pull_over.fallback_to_in_lane_stop': True,
                         'pull_over.publish_candidates': True,
                         'pull_over.vehicle_info_file': '', 'pull_over.planner_parameters_file': '',
                         'pull_over.objects_topic': '/perception/object_recognition/objects',
                         # The SRM ambulance itself is not an obstacle to the yield it causes
                         # (2026-11-16: its predicted path along the ego lane rejected the approach).
                         'pull_over.exclude_ambulance_from_occupancy': True,
                         'pull_over.ambulance_object_match_m': 10.,
                         # Swept-body margin while entering/leaving the refuge (moving).
                         'pull_over.maneuver_sweep_margin_m': .2,
                         # Localization error budget added to every live-footprint and
                         # swept-path margin (safety review 2026-12-03); 0 in the planning sim.
                         'pull_over.localization_uncertainty_m': .1,
                         'pull_over.map_timeout_s': 3.})
        # Planning factors / RViz walls for this node's stops and slow-downs
        # (planning_factors.py). base_link to front: wheel_base 3.089 + front_overhang 0.96.
        defaults.update({'planning_factors.enabled': True,
                         'planning_factors.base_link_to_front_m': 4.049,
                         'planning_factors.marker_lifetime_s': 1.,
                         # Moderate-stop deceleration measured in the sim sweep 2026-12-03
                         # (62 m from 11.1 m/s, 14 m from 5 m/s): about 1.0 m/s^2.
                         'planning_factors.braking_decel_mps2': 1.})
        # Tuples become ROS string-array parameters (shoulder_rules type lists).
        defaults.update({'pull_over.'+k: (list(v) if isinstance(v, tuple) else v)
                         for k,v in SearchConfig().__dict__.items()})
        defaults.update(NATIVE_DEFAULTS)
        # Vehicle deployment profile (action_authority.py, deployment.py): '' for the
        # development/simulation configuration; set by every config/vehicle_*.yaml.
        defaults['deployment_profile'] = ''
        # SHADOW-only hypothetical decision evaluation (hypothetical_shadow.py); off by default
        # and refused outside the shadow profile in an isolated localhost test domain.
        defaults.update(hypothetical_shadow.DEFAULTS)
        # Stop acknowledgment deadlines (autoware_adapter.py; HIL_VALIDATION.md).
        defaults.update({'stop_ack.'+k: v for k, v in StopAckConfig().__dict__.items()})
        # Architecture C (arch_c_node.py, hil_safety.py): arming, H2 speed lock, Y6 context alarm;
        # all off by default, enabled only by config/vehicle_hil_stop_only.yaml.
        defaults.update(hil_safety.DEFAULTS)
        # Status split (status_split.py): publishing only; off (full status at 10 Hz) by default.
        defaults.update(status_split.DEFAULTS)
        self.p = {key: self.declare_parameter(key, value).value for key, value in defaults.items()}
        # Fixed for the life of the process, before any client or publisher exists.
        self.action_authority = ActionAuthority(self.p['deployment_profile'], self.p['execute_actions'])
        self.action_authority.logger = self.get_logger()
        # Emergency-vehicle classifier (ev_node.py); off by default.
        self.declare_ev_parameters()
        refusal = deployment_profile_refusal(self.p) or hypothetical_shadow.startup_refusal(self.p)
        if not refusal and self.p['deployment_profile'] == HIL_PROFILE:
            # Fail closed: the domain actually joined, not only the environment variable.
            try:
                domain = self.context.get_domain_id()
            except Exception:     # noqa: BLE001 - unknown domain refuses
                domain = None
            refusal = hil_domain_refusal(domain)
        if not refusal and self.p['deployment_profile'] in VEHICLE_HIL_PROFILES:
            try:
                domain = self.context.get_domain_id()
            except Exception:     # noqa: BLE001 - unknown domain refuses
                domain = None
            refusal = vehicle_hil_domain_refusal(domain, profile=self.p['deployment_profile'],
                                                 simulation=self.p['simulation.planning_simulator'] is True)
            if not refusal:
                from .deployment import vehicle_hil_approval_warnings
                for text in vehicle_hil_approval_warnings():
                    self.get_logger().warning('approved mode: ' + text)
        if refusal:
            raise ValueError(refusal)
        for key in ('srm_timeout_s', 'control_update_rate_hz', 'input_timeout_s'):
            if not math.isfinite(self.p[key]) or self.p[key] <= 0:
                raise ValueError(key + ' must be finite and positive')
        tolerance = self.p['future_stamp_tolerance_s']
        if (type(tolerance) is not float or not math.isfinite(tolerance) or not 0 < tolerance <= MAX_FUTURE_STAMP_TOLERANCE_S
                or tolerance >= self.p['input_timeout_s']):
            raise ValueError('future_stamp_tolerance_s must be in (0, %g] and below input_timeout_s'
                             % MAX_FUTURE_STAMP_TOLERANCE_S)
        if type(self.p['station_id']) is not int or not 0 <= self.p['station_id'] <= 4294967295:
            raise ValueError('invalid station_id')
        if self.p['preferred_shoulder_side'] != 'right':
            raise ValueError('only right-side policy is supported; shoulder execution is unavailable')
        self.search_config = SearchConfig(**{key: self.p['pull_over.'+key]
                                            for key in SearchConfig.__dataclass_fields__})
        if self.p['pull_over.preferred_shoulder_side'] != 'right':
            raise ValueError('only native right-side shoulder screening is supported')
        for key in ('pull_over.detection_distance_m', 'pull_over.ambulance_confirmation_sec', 'pull_over.map_timeout_s'):
            if not math.isfinite(self.p[key]) or self.p[key] <= 0:
                raise ValueError(key+' must be finite and positive')
        if (self.p['pull_over.enabled'] and self.p['pull_over.detection_distance_m']
                <= self.search_config.minimum_ambulance_distance_m):
            # Same rule the native mode enforces: at or inside the critical
            # distance only the in-lane fallback is allowed, so an equal or
            # smaller detection radius leaves no interval for shoulder planning.
            raise ValueError(
                'pull_over.detection_distance_m (%g m) must be greater than '
                'pull_over.minimum_ambulance_distance_m (%g m) when pull_over.enabled is true; '
                'raise the detection distance or lower the minimum ambulance distance'
                % (self.p['pull_over.detection_distance_m'],
                   self.search_config.minimum_ambulance_distance_m))
        policy_config = {key: self.p[key] for key in Config.__dataclass_fields__}
        if self.p['pull_over.enabled']:
            policy_config.update(yield_trigger_distance_m=self.p['pull_over.detection_distance_m'],
                                 yield_release_distance_m=self.p['pull_over.detection_distance_m'],
                                 yield_confirmation_s=self.p['pull_over.ambulance_confirmation_sec'])
        ev_pullover = bool(self.ev_enabled and self.p['pullover.enabled'])
        if self.p['native_pull_over.enabled'] and not ev_pullover:
            # Classifier pull-over mode: the in-lane yield keeps its own radius and
            # confirmation; the classifier decides the pull-over (ev_pullover.py).
            # Native confirmation and its unchanged-route fallback must use the
            # same radius; a smaller legacy radius must not veto a critical stop.
            policy_config.update(yield_trigger_distance_m=self.p['native_pull_over.yield_radius_m'],
                yield_release_distance_m=self.p['native_pull_over.yield_radius_m'],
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
        source_gap = self.p['native_pull_over.maximum_source_path_gap_m']
        if (not math.isfinite(source_gap) or
                not self.p['native_pull_over.maximum_path_gap_m'] <= source_gap <= 3.):
            raise ValueError('native_pull_over.maximum_source_path_gap_m must lie between '
                             'native_pull_over.maximum_path_gap_m and 3 m')
        # Fail closed before any subscription or client exists.
        self.simulation_clock = self.uses_simulation_clock()
        # Classifier pull-over mode on the host clock: execution is authorized per
        # cycle only with the planning simulator in the graph (simulation_attested).
        refusal = '' if ev_pullover else startup_refusal(self.p, self.simulation_clock)
        if refusal:
            raise ValueError(refusal)
        if self.screening_enabled:
            try:
                self.shoulder_limits = load_limits(self.p['pull_over.vehicle_info_file'],
                                                  self.p['pull_over.planner_parameters_file'])
            except (OSError, KeyError, TypeError, ValueError) as exc:
                self.shoulder_error = 'vehicle/planner limits unavailable: '+str(exc)
        self.tracker = EmergencyTracker(timeout=self.p['srm_timeout_s'])
        self.srm_hold = SrmHoldPolicy(SrmHoldConfig(**{key: float(self.p['srm_hold.'+key])
                                                        for key in SrmHoldConfig.__dataclass_fields__}))
        self.release_grant = ''
        self.release_blocked = None      # timeout release withheld (EV source conflict)
        self.manual_release = None        # dict while an operator release is in progress
        self.suppressed_generation = None # SRM acquisition at the last suppression arm (status only)
        self.retrigger = RetriggerSuppression(RetriggerConfig(
            srm_silence_s=float(self.p['retrigger.srm_silence_s']),
            release_radius_m=float(self.p['yield_release_distance_m'])))
        self.yield_was_completed = False
        self.native_srm_hold = self.native_yield_cleared = False
        self.release_checks_ready = False   # set by observe() every tick
        self.adapter = AutowareAdapter(self, self.p['stop_service'], self.p['request_source'],
                                       self.action_authority, StopAckConfig(
                                           float(self.p['stop_ack.response_timeout_s']),
                                           float(self.p['stop_ack.ownership_timeout_s'])))
        # Supervisor liveness and explicit fault indications (stop_supervision.py).
        self.supervisor = ss.SupervisorMonitor(self.p['watchdog.supervisor_timeout_s'], time.monotonic(),
                                               heartbeat_window_s=float(self.p['watchdog.supervisor_heartbeat_window_s']))
        self.faults, self.fault_pub_time = [], -math.inf
        self.projection = self.info = self.route = self.mode = self.route_state = None
        self.ego = self.trajectory = None
        self.ego_receipt = self.trajectory_receipt = self.srm_receipt = -math.inf
        self.map_id = self.route_id = self.saved_route_id = self.saved_map_id = None
        self.saved_route = None
        self.context_changed = False
        self.context_change_reasons = []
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
        self.setup_pullover()
        self.confirm_service = self.create_service(
            Trigger, '/v2x/emergency_yield/confirm_resume', self.confirm_resume)
        self.reset_service = self.create_service(
            Trigger, '/v2x/emergency_yield/prepare_reset', self.prepare_reset)
        self.clear_failure_service = self.create_service(
            Trigger, '/v2x/emergency_yield/clear_failure', self.clear_failure)
        # Operator release of an active yield (resolves to /emergency_yield/release_yield).
        self.release_yield_service = self.create_service(Trigger, '~/release_yield', self.release_yield)
        self.subs = []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        def sub(cls, topic, callback, qos=latched):
            self.subs.append(self.create_subscription(cls, topic, callback, qos))
        # Classifier mode: several emergency vehicles may send back-to-back; a depth-1
        # queue would keep only the last one (stale messages are rejected by age).
        # Legacy (classifier off): unchanged.
        sub(String, self.p['srm_topic'], self.on_srm,
            QoSProfile(depth=EV_INPUT_QUEUE_DEPTH, reliability=ReliabilityPolicy.BEST_EFFORT)
            if self.ev_enabled else sensor)
        sub(Odometry, self.p['ego_topic'], self.on_ego, sensor)
        sub(Trajectory, self.p['trajectory_topic'], self.on_trajectory, sensor)
        sub(LaneletRoute, self.p['route_topic'], self.on_route)
        sub(MapProjectorInfo, '/map/map_projector_info', self.on_info)
        sub(OperationModeState, '/api/operation_mode/state', self.on_mode)
        sub(RouteState, '/api/routing/state', self.on_route_state)
        sub(IsStopped, '/control/vehicle_cmd_gate/is_stopped', self.on_stop)
        if self.p['watchdog.enabled']:
            sub(String, ss.SUPERVISOR_STATUS_TOPIC,
                lambda m: self.supervisor.receive(time.monotonic(), m.data))
            if self.supervisor.heartbeat_window_s > 0:
                # Y2: release needs a supervisor heartbeat no older than one period (+ margin).
                sub(String, self.p['watchdog.supervisor_heartbeat_topic'],
                    lambda m: self.supervisor.receive_heartbeat(time.monotonic(), m.data), 10)
        if self.ev_enabled:
            self.subscribe_ev_inputs(latched)
        if self.screening_enabled:
            from std_msgs.msg import Empty
            sub(String, '/v2x/emergency_yield/active_map', self.on_active_map)
            sub(Empty, '/v2x/emergency_yield/map_heartbeat',
                lambda msg: setattr(self, 'map_receipt', time.monotonic()), 10)
            sub(PredictedObjects, self.p['pull_over.objects_topic'], self.on_objects, sensor)
        self.candidate_pub = self.create_publisher(MarkerArray, '/v2x/emergency_yield/shoulder_candidates', latched)
        self.status_pub = self.create_publisher(String, '/v2x/emergency_yield/status', latched)
        # Status split (status_split.py; publishing only). /status keeps exactly one publisher (this node).
        self.status_compact = bool(self.p['status.compact'])
        self.detail_pub = self.detail_schedule = None
        if self.status_compact and self.p['status.detail_enabled']:
            self.detail_schedule = status_split.DetailSchedule(self.p['status.detail_period_s'])
            self.detail_pub = self.create_publisher(String, self.p['status.detail_topic'], latched)
        self.fault_pub = self.create_publisher(String, ss.FAULT_TOPIC, latched)
        self.heartbeat_pub = (self.create_publisher(String, self.p['watchdog.heartbeat_topic'], 10)
                              if self.p['watchdog.enabled'] else None)
        self.heartbeat_seq = 0
        self.watchdog_stop_adopted = False
        self.setup_arch_c()
        # Same QoS as autoware_planning_factor_interface (depth 1, volatile).
        # A passive process never announces its hypothetical stops on the operator-facing
        # Autoware topic: they go to a shadow topic, marked as not executed.
        self.factor_topic = ('/planning/planning_factors/'+pf.MODULE if self.action_authority.active
                             else SHADOW_FACTOR_TOPIC)
        self.factor_pub = self.create_publisher(PlanningFactorArray, self.factor_topic, 1)
        self.wall_pub = self.create_publisher(MarkerArray, '/v2x/emergency_yield/virtual_wall'
                                              if self.action_authority.active else SHADOW_WALL_TOPIC, 1)
        self.factor_status = pf.StatusTracker()
        self.factor_binding = pf.BindingFilter()
        self.factor_summary = None
        self.velocity_limit_station = None
        self.velocity_limit_note = ''
        # Approach speed limit (2026-11-16): an ego faster than Goal Planner's
        # pull_over_velocity makes Goal Planner walk the goal forward and finally
        # choose a lateral candidate half in the lane. Autoware's external velocity
        # limit selector takes the minimum over senders, as the MRM comfortable stop does.
        self.velocity_limit_pub = create_guarded_publisher(self, self.action_authority, VELOCITY_LIMIT,
            VelocityLimit, '/planning/scenario_planning/max_velocity_candidates', latched)
        self.velocity_clear_pub = create_guarded_publisher(self, self.action_authority, VELOCITY_LIMIT,
            VelocityLimitClearCommand, '/planning/scenario_planning/clear_velocity_limit', latched)
        self.velocity_limit = None
        self.velocity_limit_hard = False
        # Autoware's external_velocity_limit_selector answers a clear command on an
        # EMPTY sender table by publishing its never-initialised hardest limit,
        # max_velocity 0.0, and the velocity smoother then stops the ego (seen in
        # the planning simulator 2026-12-02). A clear is therefore sent only for a
        # limit this process itself published and has not yet cleared: then this
        # sender's entry is in the table and the clear removes exactly it. No
        # clear at startup; a limit left by a crashed earlier process must be
        # removed by the operator (README, "Velocity limit ownership").
        self.own_velocity_limit = False
        # Second, isolated decision instance; reads this node, never commands anything.
        self.hypothetical = (hypothetical_shadow.HypotheticalEvaluation(self)
                             if self.p[hypothetical_shadow.ENABLE] else None)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(1/self.p['control_update_rate_hz'], self.tick, clock=self.steady)
        if native_execution_requested(self.p) and self.p['deployment_profile'] == VEHICLE_HIL_PULLOVER_PROFILE:
            self.get_logger().warn(
                'PULLOVER: native pull-over execution under the Arch C layers ('
                + ('planning-simulator mode, not approved' if self.p['simulation.planning_simulator'] is True
                   else 'vehicle clock') + '); not verified on a vehicle: '
                + ', '.join(name for name, _ in native_execution_blockers())
                + '; every unverified step fails into a held stop')
        elif native_execution_requested(self.p):
            self.get_logger().info(
                'SIMULATION CLOCK: native pull-over execution enabled for validation only; '
                'unverified capabilities: ' + ', '.join(name for name, _ in native_execution_blockers()))
        if self.ev_enabled:
            self.get_logger().info(
                f'Emergency-vehicle classifier enabled (in-lane yield): trigger_mode {self.p["trigger_mode"]}'
                f' (trigger_time_in_lane_s {self.p["trigger_time_in_lane_s"]:g}), stations '
                f'{self.p["monitored_station_ids"] or "all"}, srm_time_source {self.p["srm_time_source"]}, '
                f'oncoming {self.p["oncoming.enabled"]}, crossing {self.p["crossing.enabled"]}')
        self.get_logger().info(
            f'Distance-only SRM policy, any direction; trigger inside '
            f'{self.policy.c.yield_trigger_distance_m:g} m, release outside '
            f'{self.policy.c.yield_release_distance_m:g} m; per-source moderate stop')
        a = self.action_authority
        (self.get_logger().warn if a.active else self.get_logger().info)(
            f'EXECUTION MODE {a.execution_mode.upper()}: deployment profile {a.profile or "(development)"}, '
            f'execute_actions {a.execute_actions}; commandable interfaces: {", ".join(sorted(a.granted)) or "none"}'
            + ('' if a.active else '; decisions are recommendations only, nothing is sent to the vehicle'))
        # Last: every parameter is declared. A later `ros2 param set` is refused.
        reject_parameter_updates(self, 'the emergency yield node')

    def uses_simulation_clock(self):
        """use_sim_time as declared by rclpy; unknown counts as a vehicle clock."""
        try:
            return self.get_parameter('use_sim_time').value is True
        except Exception:
            return False

    def on_active_map(self, msg):
        try:
            snapshot = json.loads(msg.data)
            if not isinstance(snapshot,dict):raise ValueError('map snapshot must be an object')
            search = ShoulderSearch(snapshot, self.search_config)
            ident = fingerprint(snapshot)
            if (self.policy.active or self.native and self.native.policy.owns_maneuver) and self.shoulder_map_id != ident:
                self.mark_context_changed('shoulder map changed during the encounter')
            self.shoulder_map_id = ident
            self.shoulder_search = search
            self.map_receipt = time.monotonic()
        except (ValueError, KeyError, TypeError) as exc:
            self.shoulder_search = None
            self.shoulder_error = 'active shoulder map unavailable: '+str(exc)
            if self.policy.active or self.native and self.native.policy.owns_maneuver:
                self.mark_context_changed('shoulder map unavailable')

    def on_objects(self, msg):
        self.objects, self.objects_receipt = msg, time.monotonic()

    def obstacle_regions(self, now):
        self.occupancy_safety = dict(status='WAIT', reason='Fresh occupancy message is unavailable',
            evidence={}, ros_now=now, receipt=time.monotonic())
        self.occupancy_objects = []
        if not self.fresh(self.objects, self.objects_receipt, now):
            return None
        track = self.tracker.estimate(now)
        ambulance = ((track.x, track.y) if track is not None and track.reliable
                     and math.isfinite(track.x) and math.isfinite(track.y) else None)
        regions = []        # per object: list of (x, y, radius) disks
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
            # The object's band along each predicted path: overlapping disks of the
            # object's bounding radius plus margin, at most half a radius apart and
            # inflated 4 % so the union covers the whole capsule between samples
            # (2026-11-17: one 18 m disk enclosing a whole predicted path rejected
            # an approach far from that path). Still time-agnostic, hence conservative.
            r = radius+self.search_config.boundary_margin_m
            start_pose = obj.kinematics.initial_pose_with_covariance.pose
            chains = [[start_pose]+list(path.path) for path in obj.kinematics.predicted_paths] or [[start_pose]]
            disks = [(start_pose.position.x, start_pose.position.y, r*1.04)]
            for chain in chains:
                for a, b in zip(chain, chain[1:]):
                    ax, ay, bx, by = a.position.x, a.position.y, b.position.x, b.position.y
                    steps = max(1, math.ceil(math.hypot(bx-ax, by-ay)/(r/2)))
                    disks.extend((ax+(bx-ax)*k/steps, ay+(by-ay)*k/steps, r*1.04) for k in range(1, steps+1))
            regions.append(disks)
            xs = [d[0] for d in disks]; ys = [d[1] for d in disks]
            start = obj.kinematics.initial_pose_with_covariance.pose.position
            twist = obj.kinematics.initial_twist_with_covariance.twist.linear
            self.occupancy_objects.append(dict(
                label=[c.label for c in obj.classification][:1], x=round(start.x, 2), y=round(start.y, 2),
                speed_mps=round(math.hypot(twist.x, twist.y), 2), predicted_path_count=len(obj.kinematics.predicted_paths),
                region=dict(disk_count=len(disks), radius_m=round(r*1.04, 2),
                            extent=[round(min(xs), 1), round(min(ys), 1), round(max(xs), 1), round(max(ys), 1)]),
                distance_to_srm_ambulance_m=(round(math.hypot(start.x-ambulance[0], start.y-ambulance[1]), 2)
                                             if ambulance else None),
                excluded_as_srm_ambulance=False))
        # The SRM ambulance is the reason for the yield, not an obstacle to it: its
        # own predicted path along the ego lane must not reject the approach. Exclude
        # exactly one object matching the fresh SRM track; none if ambiguous. Safety
        # against the ambulance itself is the SRM critical distance.
        excluded = None
        if self.p['pull_over.exclude_ambulance_from_occupancy'] and ambulance:
            matches = [i for i, o in enumerate(self.occupancy_objects)
                       if o['distance_to_srm_ambulance_m'] <= self.p['pull_over.ambulance_object_match_m']]
            if len(matches) == 1:
                excluded = matches[0]
                self.occupancy_objects[excluded]['excluded_as_srm_ambulance'] = True
        kept = []
        for i, disks in enumerate(regions):
            if i == excluded:
                continue
            self.occupancy_objects[i]['region']['index_range'] = [len(kept), len(kept)+len(disks)-1]
            kept.extend(disks)
        self.occupancy_safety.update(status='OK',reason='Fresh occupancy regions constructed',
                                    evidence=dict(region_count=len(kept), object_count=len(regions),
                                                  srm_ambulance_excluded=excluded is not None))
        return kept

    def evaluate_shoulders(self, now, observation):
        self.motion = {}
        if not self.screening_enabled:
            self.shoulder_result = dict(reason='pull_over_disabled', candidates=[], selected=None,
                                        **geometry_status())
            return
        reason = ''
        entry = self.pullover_entry() if self.ev_pullover else None
        ev_facts = getattr(entry, 'facts', None)
        if self.shoulder_search is None or time.monotonic()-self.map_receipt > self.p['pull_over.map_timeout_s']:
            reason = 'active_map_or_observer_heartbeat_unavailable'
        elif self.ev_pullover and (entry is None or ev_facts is None or not ev_facts.valid):
            reason = 'fresh EmergencyVehicleObservation and route required'
        elif not self.ev_pullover and (not observation.valid or
                                       not (observation.route_ready or self.refuge_arrival_expected())):
            # Legacy native pull-over uses its SRM observation; classifier mode
            # uses the fused BSM/SRM EmergencyVehicleObservation above.
            reason = 'fresh_ambulance_localization_and_route_required'
        elif self.ev_pullover and not (observation.route_ready or self.refuge_arrival_expected()):
            reason = 'fresh_route_required'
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
                # Arrived: the refuge route ends beside the refuge, so a passing
                # ambulance soon leaves it. Measure motion along the original route
                # saved when the pull-over started.
                route = (self.saved_route if self.refuge_arrival_expected() and self.saved_route is not None
                         else self.route)
                ids = [s.preferred_primitive.id for s in route.segments]
                ego_ref, ego_yaw = p, yaw
                if route is not self.route:
                    # The parked ego lies in the refuge, outside every road lanelet:
                    # measure along the adjoining road lanelet at the ego's station.
                    # The separation distance stays the true straight-line distance.
                    road = self.shoulder_search.geometry.lanes.get(
                        (self.native.policy.candidate or {}).get('road_lanelet_id'))
                    if road:
                        x, y, ego_yaw = point_at(road['center'], project(road['center'], p.x, p.y)['station'])
                        ego_ref = SimpleNamespace(x=x, y=y)
                if self.ev_pullover:
                    self.motion = classifier_motion(entry)
                    screen_observation = copy.copy(observation)
                    screen_observation.valid = bool(ev_facts.valid)
                    screen_observation.distance = (abs(ev_facts.s_rel) if math.isfinite(ev_facts.s_rel)
                                                   else ev_facts.distance)
                    screen_observation.route_ready = True
                else:
                    self.motion = relative_motion(self.shoulder_search, self.tracker.estimate(now),ego_ref,ego_yaw,
                                                  self.ego.twist.twist.linear.x, observation.distance,
                                                  route_ids=ids)
                    screen_observation = observation
                goal = route.goal_pose.position
                self.shoulder_result = self.shoulder_search.evaluate(ids,
                    (p.x,p.y,yaw,observation.ego_speed), (goal.x,goal.y), self.motion,
                    self.shoulder_limits, self.obstacle_regions(now),
                    geometry_observation=screen_observation,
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
                    target.text += '; parking refuge'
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

    def publish_status(self, status):
        """Publishing only (status_split.py): the full status at every tick, or, with status.compact, the compact
        status at every tick and the full one on the detail topic at most every status.detail_period_s or on a
        change (disabled with status.detail_enabled false)."""
        if not self.status_compact:
            self.status_pub.publish(String(data=json.dumps(status, allow_nan=False)))
            return
        self.status_pub.publish(String(data=status_split.encode_compact(
            status, self.detail_pub is not None, self.p['status.detail_topic'])))
        if self.detail_pub is not None and self.detail_schedule.due(time.monotonic(),
                                                                    status_split.detail_change_key(status)):
            self.detail_pub.publish(String(data=json.dumps(status, allow_nan=False)))

    def mark_context_changed(self, reason):
        """Context change ends the encounter; the reason is kept for diagnostics."""
        self.context_changed = True
        if reason not in self.context_change_reasons:
            self.context_change_reasons = (self.context_change_reasons+[reason])[-5:]

    def invalidate_state(self, key):
        self.clear_resume_confirmation()
        if self.policy.active or self.native and self.native.policy.owns_maneuver:
            self.mark_context_changed(f'state invalidated: {key}')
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

    def publish_velocity_limit(self, value, hard=False):
        """Publish (value) or clear (None) this coordinator's velocity limit.

        A clear is sent only while this process owns a published limit (see
        own_velocity_limit in __init__); otherwise it is skipped. ``hard``: ask
        for the planner's limit constraints (follow.max_decel_mps2) instead of
        the normal ones (comfortable deceleration)."""
        stamp = self.get_clock().now().to_msg()
        previous = self.velocity_limit
        if value is None:
            if not self.own_velocity_limit:
                self.velocity_limit = None
                return False
            self.velocity_clear_pub.publish(VelocityLimitClearCommand(
                stamp=stamp, command=True, sender=VELOCITY_LIMIT_SENDER))
            self.own_velocity_limit = False
            self.drop_latched_velocity_history()
        else:
            msg = VelocityLimit(stamp=stamp, max_velocity=float(value), use_constraints=bool(hard),
                                sender=VELOCITY_LIMIT_SENDER)
            if hard:
                decel = float(self.p.get('follow.max_decel_mps2', 2.5))
                msg.constraints = VelocityLimitConstraints(max_acceleration=1., min_acceleration=-decel,
                                                           max_jerk=1.5, min_jerk=-1.5)
            self.velocity_limit_pub.publish(msg)
            self.own_velocity_limit = True
        text = 'velocity limit '+('cleared' if value is None else f'{value:.2f} m/s'+(' (hard)' if hard else ''))
        if previous is None or value is None or hard != self.velocity_limit_hard:
            self.get_logger().info(text)
        else:
            self.get_logger().debug(text)
        self.velocity_limit = value
        self.velocity_limit_hard = bool(hard) if value is not None else False
        return True

    def drop_latched_velocity_history(self, timeout_s=1.):
        """After a delivered clear, recreate both latched publishers so a selector
        that restarts later does not replay an old limit and clear in arbitrary
        order (a replayed clear on its empty table is the 0 m/s case above)."""
        wait = getattr(self.velocity_clear_pub, 'wait_for_all_acked', None)
        if wait is None:
            return  # no DDS publisher (offline tests): nothing is latched
        try:
            acked = wait(Duration(seconds=timeout_s))
        except Exception:  # noqa: BLE001 - diagnostics only; keep the publishers then
            acked = False
        if not acked:
            self.get_logger().warn('velocity limit clear not acknowledged within %.1f s; '
                                   'keeping latched publishers' % timeout_s)
            return
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        if not is_real(self.velocity_clear_pub):
            return
        self.destroy_publisher(self.velocity_limit_pub)
        self.destroy_publisher(self.velocity_clear_pub)
        self.velocity_limit_pub = create_guarded_publisher(self, self.action_authority, VELOCITY_LIMIT,
            VelocityLimit, '/planning/scenario_planning/max_velocity_candidates', latched)
        self.velocity_clear_pub = create_guarded_publisher(self, self.action_authority, VELOCITY_LIMIT,
            VelocityLimitClearCommand, '/planning/scenario_planning/clear_velocity_limit', latched)

    def release_own_velocity_limit_on_shutdown(self):
        """Same ownership rule at shutdown: clear only a limit this process set."""
        if not self.own_velocity_limit:
            return
        try:
            self.publish_velocity_limit(None)
        except Exception as exc:  # noqa: BLE001 - shutdown path must not raise
            self.get_logger().error('could not clear own velocity limit at shutdown: '+str(exc))

    def update_velocity_limit(self, allowed):
        """Limit to Goal Planner's pull_over_velocity while an issued pull-over
        request is being executed; clear it in every other state."""
        desired = None
        f = self.native.policy if self.native else None
        if (allowed and f is not None and self.p['native_pull_over.approach_velocity_limit_enabled']
                and f.state in ('REQUESTING_PULL_OVER', 'PULLING_OVER') and f.route_attempted
                and self.shoulder_limits):
            outcome = self.native.router.ledger.get(f'{f.session}:pull_over')
            # pull_over.approach_speed_mps: > 0 caps the approach (default 3.0 =
            # Goal Planner's pull_over_velocity); 0 keeps the current speed, the
            # screening then requires room for a comfortable deceleration.
            speed = float(self.search_config.approach_speed_mps)
            if outcome is not None and outcome.state in ('pending', 'accepted') and speed > 0:
                desired = speed
        hard = False
        station, note = None, (f'pull-over approach limit {desired:.1f} m/s' if desired is not None else '')
        if self.ev_enabled:
            # Classifier follow / hold-behind / junction-stop limit: same sender, minimum.
            ev_allowed = bool(self.may(VELOCITY_LIMIT) and self.autonomous()
                              and self.count_publishers('/v2x/emergency_yield/status') == 1)
            limit, ev_hard = self.ev_velocity_limit(ev_allowed)
            if limit is not None and (desired is None or limit < desired):
                desired, hard = limit, ev_hard
                station, note = self.ev_decision.limit_station, ''
        self.velocity_limit_station, self.velocity_limit_note = station, note
        if desired != self.velocity_limit or (desired is not None and hard != self.velocity_limit_hard):
            self.publish_velocity_limit(desired, hard)

    def clear_resume_confirmation(self):
        self.resume_confirmed = False
        self.resume_binding = ()

    def routing_settled(self):
        return self.native is None or (self.native.router.future is None and
            not any(o.state == 'unknown' for o in self.native.router.ledger.values()))

    def auto_legacy_resume(self):
        """auto_resume_after_pass also releases the in-lane fallback that never
        changed the route (legacy policy), without operator confirmation; every
        release check (radius clearance, unchanged route, mode, trajectory) holds."""
        return bool(self.native and self.p['native_pull_over.auto_resume_after_pass']
                    and self.legacy_fallback())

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
        if self.ev_pullover:
            # In classifier mode, confirmation follows the fused EmergencyVehicleObservation.
            # The legacy SRM tracker may be absent or stale even while BSM supplies
            # reliable clearance, so do not make it an authorization prerequisite.
            entry = self.pullover_entry()
            facts = getattr(entry, 'facts', None) if entry is not None else None
            classifier_clear = bool(self.ev_available() and self.ev_decision is not None
                and self.ev_decision.clear and not self.ev_release_block()
                and (entry is None or (facts is not None and facts.valid and facts.reliable)))
            clearance_ok = classifier_clear
            release_ready = True
        else:
            clearance_ok = bool(observation.valid and
                observation.distance > self.policy.c.yield_release_distance_m)
            release_ready = self.release_checks_ready
        eligible = bool(clearance_ok and release_ready and self.adapter.hold_confirmed
            and self.routing_settled() and self.may(STOP)
            and self.count_publishers('/v2x/emergency_yield/status') == 1
            and (self.native is None or not self.p['native_pull_over.dry_run']))
        response.success = False
        native_state = self.native.policy.state if self.native is not None else 'NORMAL'
        in_lane_owner = (self.policy.active and native_state in ('NORMAL', 'COMPLETED', 'IN_LANE_DELEGATED')
            and (not self.ev_pullover or getattr(self.pullover_mode, 'mode', None) == 'IN_LANE'))
        if eligible and in_lane_owner:
            response.success = (self.policy.state == 'WAITING_FOR_AMBULANCE' and self.policy.passed)
        elif eligible and self.legacy_fallback():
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

    def yield_in_progress(self):
        """A yield this node holds or is releasing (in-lane policy or native maneuver)."""
        if self.policy.active:
            return True
        return bool(self.native and self.native.policy.state in NATIVE_HOLD_STATES)

    def release_yield(self, request, response):
        """Operator release (~/release_yield, std_srvs/Trigger) from any yield state.

        The release replaces only the clearance evidence (radius or passage). The
        normal release path runs: the own stop must be accepted, route, mode and
        trajectory unchanged and valid; a native pull-over completes into the
        refuge first and then returns on the original mission. ERROR, and a
        native FALLBACK_STOP without automatic resume, use the operator recovery
        sequence (clear_failure). The ambulance of this SRM acquisition is then
        ignored until it is seen ahead of the ego beyond the release radius or no
        SRM arrives from it for retrigger.srm_silence_s (retrigger.py).
        std_srvs/Trigger carries no caller identity; time and context are logged.
        Move Over holding for insufficient clearance (no yield in progress): the release
        lets the ego pass at the pass speed with the maximum shift (logged with the
        same context as the operator note)."""
        if (getattr(self, 'ev_pullover', False) and self.native is not None
                and getattr(self.native.policy, 'operator_hold', False)):
            response.success = False
            response.message = ('release refused: interrupted lateral maneuver; keep stopped and inspect/restore '
                                'the original route in STOP mode, then reset/restart; no automatic return')
            return response
        now = self.get_clock().now().nanoseconds/1e9
        state = (self.native.policy.state if self.native and not (self.ev_pullover and self.policy.active)
                 else self.policy.state)
        distance = getattr(self, 'last_distance', None)
        srm_age = time.monotonic()-self.srm_receipt if math.isfinite(self.srm_receipt) else None
        context = (f'state={state} distance_m={distance} srm_age_s='
                   f'{None if srm_age is None else round(srm_age, 2)} ros_time={now:.3f} '
                   f'wall_time={time.strftime("%Y-%m-%dT%H:%M:%S%z")} caller=unknown (std_srvs/Trigger)')
        response.success = False
        if not self.may(STOP):
            response.message = 'release refused: actions disabled or inhibited; nothing is held by this node'
        elif self.native and (self.native.policy.state == 'ERROR' or (
                self.native.policy.state == 'FALLBACK_STOP' and self.native.policy.route_attempted
                and not self.native.policy.auto_resume)):
            self.clear_failure(request, response)
            response.message = 'operator recovery (clear_failure): '+response.message
        elif self.yield_in_progress() and (self.context_changed or self.policy.context_changed):
            # Restart-adopted stop or changed route/projection/control context:
            # the release checks cannot pass, so do not report an accepted release.
            response.message = ('release refused: route/projection/control context changed or the stop was '
                                'adopted after a restart (' + ', '.join(self.context_change_reasons or
                                                                        ['unknown prior context']) +
                                '); check the scene, then use: ros2 run cuip_v2x_emergency_yield reset_stop '
                                '--confirm-scene-clear')
        elif self.yield_in_progress():
            self.manual_release = dict(requested_ros_time=round(now, 3),
                                       requested_wall_time=time.strftime('%Y-%m-%dT%H:%M:%S%z'),
                                       state=state, generation=self.last_generation)
            self.arm_retrigger('manual_release')
            response.success = True
            response.message = ('release accepted; the normal release path runs (own stop accepted, unchanged '
                                'route, mode and trajectory)'
                                + ('; a pull-over in progress completes into the refuge first'
                                   if self.native and self.native.policy.state in
                                   ('REQUESTING_PULL_OVER', 'PULLING_OVER') else ''))
        elif (self.ev_enabled and getattr(self, 'move_over_enabled', False)
              and self.ev.move_over.state == 'HOLD_CLEARANCE'):
            # Move Over holding for insufficient clearance: the operator allows the pass.
            _, response.success, response.message = self.move_over_release(now, context)
        elif math.isfinite(self.srm_receipt) and time.monotonic()-self.srm_receipt <= self.p['srm_timeout_s']:
            self.arm_retrigger('manual_release')
            response.success = True
            response.message = ('no yield in progress; this station is ignored until it is seen ahead beyond the '
                                'release radius or sends no SRM for retrigger.srm_silence_s')
        else:
            response.message = 'nothing to release: no yield in progress and no tracked ambulance'
        self.get_logger().warn(f'~/release_yield called: {context} -> success={response.success}: '
                               f'{response.message}')
        return response

    def note_completion(self):
        """Arm re-trigger suppression once per completed yield (in-lane resume
        to IDLE, or native COMPLETED including the legacy fallback completion)."""
        if self.ev_pullover:
            # Either mode can complete a yield: edge on each separately.
            native_done = self.native.policy.state == 'COMPLETED'
            inlane_done = bool(self.policy.resumed and not self.policy.active)
            if (native_done and not getattr(self, 'native_was_completed', False)) or (
                    inlane_done and not self.yield_was_completed):
                self.arm_retrigger('completed')
                # A preflight failure belongs to this yield, not every future
                # encounter with the same station after re-trigger suppression.
                self.pullover_fallback_station = None
                self.pullover_fallback_reason = ''
            self.native_was_completed, self.yield_was_completed = native_done, inlane_done
            return
        completed = bool(self.native.policy.state == 'COMPLETED' if self.native else
                         (self.policy.resumed and not self.policy.active))
        if completed and not self.yield_was_completed:
            self.arm_retrigger('completed')
        self.yield_was_completed = completed

    def arm_retrigger(self, cause):
        """Suppress a new yield for the configured (classifier: yield/focus) station (retrigger.py)."""
        station = self.p['station_id']
        if self.ev_enabled:
            station = self.yield_station if self.yield_station is not None else self.focus_station
            if station is None:
                return
        self.retrigger.arm(station, cause, time.monotonic())
        self.suppressed_generation = self.last_generation
        self.get_logger().info(f're-trigger suppression armed for station {station} ({cause})')

    def apply_srm_hold(self, now, observation):
        """SRM-timeout hold policy, operator release and suppression for this tick.

        Runs after observe() and before the decision policies; it only adds the
        release grant / suppression to the observation and the native input."""
        mono = time.monotonic()
        track = self.tracker.estimate(now)
        srm_fresh = bool(math.isfinite(self.srm_receipt) and mono-self.srm_receipt <= self.p['srm_timeout_s']
                         and track is not None)
        ego_ok = bool(self.ego is not None and self.fresh(self.ego, self.ego_receipt, now))
        # Passage evidence belongs to one encounter: the classifier yield station
        # (else its focus), or the SRM tracker generation without the classifier.
        if getattr(self, 'ev_enabled', False):
            encounter = ('station', self.yield_station if self.yield_station is not None else self.focus_station)
        else:
            encounter = ('generation', self.last_generation)
        if srm_fresh and ego_ok:
            p, q = self.ego.pose.pose.position, self.ego.pose.pose.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            self.srm_hold.observe(*classify_ambulance(track, p.x, p.y, yaw, self.ego.twist.twist.linear.x,
                                                      self.srm_hold.c.min_opening_mps), now=mono, encounter=encounter)
        was_holding = self.srm_hold.status.active
        status = self.srm_hold.step(mono, self.yield_in_progress(), srm_fresh, encounter=encounter)
        log = self.get_logger()
        if status.event == 'started':
            log.warn('SRM timeout during an active yield: '+status.reason)
        elif status.event == 'released':
            log.warn('SRM timeout policy RELEASES the yield ('+status.case+'): '+status.reason
                     +'; the normal release path follows')
        elif status.event == 'escalated':
            log.error('SRM timeout hold ESCALATED, operator action required: '+status.reason)
        elif status.event == 'cancelled':
            log.info(status.reason)
        if status.warn and status.event != 'started':
            log.warn('SRM timeout hold: '+('%.1f s until operator escalation' % status.remaining_s
                                            if status.remaining_s is not None else 'holding for the operator')
                     +'; '+status.reason)
        if ((was_holding or status.event == 'cancelled') and self.native and self.native.policy.active
                and not self.ev_pullover):    # classifier mode: the encounter is the yield, not a generation
            # The same station re-acquired after an SRM gap during the hold: the
            # tracker starts a new generation; keep the maneuver bound to it.
            f = self.native.policy
            if (srm_fresh and f.generation is not None and f.generation != self.last_generation
                    and self.tracker.last_reset_reason == 'track time discontinuity/SRM gap'):
                log.info(f'native maneuver re-bound to SRM acquisition {self.last_generation} after the gap')
                f.generation = self.last_generation
                if self.native.scope and self.native.scope.get('session') == f.session:
                    self.native.scope['track_generation'] = self.last_generation
        grant = ''
        if self.manual_release is not None:
            grant = 'manual'
        elif status.release:
            blocked = self.ev_release_block()
            if blocked:
                # Source conflict: hold until it resolves or the operator releases.
                if not getattr(self, 'release_blocked', None):
                    log.warn(f'SRM timeout release withheld: {blocked}; operator release required '
                             'unless the conflict resolves')
                self.release_blocked = blocked
            elif status.case == 'passed_grace':
                # Only a confirmed passage of this encounter is released by the
                # timeout policy; the maximum hold never releases (srm_hold.py).
                grant = 'srm_timeout_grace'
        if not status.release or grant:
            self.release_blocked = None
        self.release_grant = grant
        observation.release_grant = grant
        if status.active and not grant and not observation.valid:
            # The in-lane policy reports its hold with this reason.
            observation.reason = status.reason
        if grant:
            # The grant replaces the clearance evidence; every release check
            # (route, mode, trajectory, own stop, single coordinator) still holds.
            observation.resume_ready = bool(self.release_checks_ready)
        longitudinal = None
        station, receipt, distance = self.p['station_id'], self.srm_receipt, observation.distance
        if self.ev_enabled:
            # The armed station's own data (it need not be the focus station).
            station = self.retrigger.station_id
            st = self.ev.station(station) if station is not None else None
            receipt = st.last_receipt if st else -math.inf
            armed_track = st.tracker.estimate(now) if st else None
            if armed_track is not None and ego_ok:
                p, q = self.ego.pose.pose.position, self.ego.pose.pose.orientation
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                longitudinal = (armed_track.x-p.x)*math.cos(yaw)+(armed_track.y-p.y)*math.sin(yaw)
                distance = math.hypot(armed_track.x-p.x, armed_track.y-p.y)
        elif srm_fresh and ego_ok and observation.valid:
            longitudinal = (track.x-p.x)*math.cos(yaw)+(track.y-p.y)*math.sin(yaw)
        suppressed = self.retrigger.step(mono, station, receipt, longitudinal,
                                         distance if longitudinal is not None else None)
        if not suppressed and self.retrigger.cleared_reason and self.suppressed_generation is not None:
            self.get_logger().info('re-trigger suppression cleared: '+self.retrigger.cleared_reason)
            self.suppressed_generation = None
        if suppressed and not self.yield_in_progress():
            observation.suppressed = True
            observation.valid = False
            observation.distance = math.inf
            observation.reason = ('ambulance released by the operator' if self.retrigger.cause == 'manual_release'
                                  else 'yield for this station already completed')+'; re-trigger suppressed'
        self.native_srm_hold = bool(status.active and not srm_fresh and ego_ok)
        self.native_yield_cleared = bool(grant)
        return observation

    def operator_action_status(self):
        """Why the coordinator cannot end its protective hold by itself, and the
        documented operator procedure (status only; changes nothing)."""
        reasons, procedure = [], None
        reset = ('verify the scene is clear; switch Autoware to STOP mode; '
                 'ros2 run cuip_v2x_emergency_yield reset_stop --confirm-scene-clear; restart the coordinator')
        f = self.native.policy if self.native else None
        if f is not None and getattr(f, 'operator_hold', False):
            reasons.append('interrupted lateral maneuver: hold in place, no automatic return')
            procedure = reset
        elif f is not None and f.state == 'ERROR':
            reasons.append('native pull-over ERROR: '+f.reason)
            procedure = 'clear_failure (RViz panel) when the ambulance is clear, or: '+reset
        elif (f is not None and f.state == 'FALLBACK_STOP'
              and not getattr(self.native.observation, 'context_valid', True)):
            # Held in place and unable to resume by itself (e.g. an unverified request scope).
            reasons.append('native FALLBACK_STOP cannot resume automatically: '
                           + (getattr(self.native, 'blocker', '') or 'context not verified'))
            procedure = 'clear_failure (RViz panel) when the ambulance is clear, or: '+reset
        adopted = [r for r in (getattr(self, 'context_change_reasons', None) or []) if 'adopted' in r]
        if adopted and self.policy.active:
            reasons.append('stop adopted from a previous coordinator process or the watchdog ('
                           + '; '.join(adopted) + '); its encounter and route context are unknown')
            procedure = reset
        elif self.policy.active and (self.context_changed or self.policy.context_changed):
            reasons.append('route/projection/control context changed during the yield: '
                           + ', '.join(getattr(self, 'context_change_reasons', None) or ['unknown']))
            procedure = procedure or reset
        if self.srm_hold.status.operator_required:
            reasons.append('SRM timeout without confirmed passage: '+self.srm_hold.status.reason)
            procedure = procedure or ('~/release_yield after confirming the ambulance has passed, '
                                      'or wait for a fresh observation')
        return dict(required=bool(reasons), reasons=reasons, procedure=procedure)

    def clear_failure(self, request, response):
        """Operator recovery from ERROR / FALLBACK_STOP (RViz panel button).

        Starts the native RECOVERING sequence: restore the original mission if a
        maneuver changed it, release only the own hold, engage AUTONOMOUS, then
        NORMAL. Every step is re-checked in the ordinary tick and fails closed."""
        response.success = False
        if (getattr(self, 'ev_pullover', False) and self.native is not None
                and getattr(self.native.policy, 'operator_hold', False)):
            response.message = ('recovery refused: interrupted lateral maneuver; keep stopped and inspect/restore '
                                'the original route in STOP mode, then reset/restart; no automatic Start Planner return')
            return response
        if not self.native:
            response.message = 'recovery refused: native pull-over disabled'
            return response
        if not (self.may(STOP) and self.may(ROUTE) and not self.p['native_pull_over.dry_run']
                and self.count_publishers('/v2x/emergency_yield/status') == 1):
            response.message = 'recovery refused: actions disabled, dry-run, inhibited or duplicate coordinator'
            return response
        now = self.get_clock().now().nanoseconds/1e9
        try:
            accepted, message = self.native.begin_recovery(now, self.observe(now))
        except (ValueError, KeyError, TypeError, OverflowError, ShapelyError) as exc:
            accepted, message = False, 'recovery refused: '+str(exc)
        if accepted:
            # The operator acknowledged the failure: its sticky context change and
            # the legacy in-lane decision of that encounter no longer apply.
            self.context_changed = False
            self.context_change_reasons = []
            self.clear_resume_confirmation()
            legacy = self.policy
            self.policy = ShoulderYieldDecision(legacy.c, legacy.enabled, legacy.minimum_distance, legacy.fallback)
        response.success, response.message = accepted, message
        self.get_logger().info('clear_failure: '+message)
        return response

    def prepare_reset(self, request, response):
        # Explicit operator recovery latches inhibition before checking pending RPC.
        self.actions_inhibited = True
        # An unknown outcome refuses for the life of this process (a timed-out request may
        # still apply). Recovery: restart the coordinator (the new process adopts its own
        # leftover stop), then reset_stop (HIL_VALIDATION.md, "Recovery procedures").
        response.success = self.adapter.future is None and not self.adapter.outcome_unknown and (self.native is None or
            self.native.router.future is None and not any(o.state=='unknown' for o in self.native.router.ledger.values()))
        if self.native and self.native.policy.owns_maneuver and self.native.policy.state != 'COMPLETED':
            response.success = False
        response.message = ('actions inhibited; no pending stop RPC; own source may now be released'
                            if response.success else
                            'actions inhibited; pending/unknown RPC or uncompleted native mission prevents release')
        dbw = self.dbw_release_refusal() if hasattr(self, 'dbw_release_refusal') else ''
        if dbw:                                  # Arch C DBW interlock: no operator release while not disabled
            response.success = False
            response.message = 'actions inhibited; ' + dbw
        if response.success and (self.adapter.outcome_unknown or self.adapter.faults):
            response.message += ('; stop acknowledgment faults ' + ', '.join(sorted(self.adapter.faults))
                                 + ': verify the gate state before and after the release')
        return response

    def on_info(self, msg):
        if not self.accept_state('info'):
            return
        try:
            if self.projection is None:
                self.projection = MapInfoProjection(msg)
            else:
                self.projection.verify_autoware_info(msg)
            ident = fingerprint(message_to_ordereddict(msg))
            if (self.policy.active or self.native and self.native.policy.owns_maneuver) and self.saved_map_id != ident:
                self.mark_context_changed('map projection metadata changed')
            self.map_id = ident
            self.info = msg
            self.projection_error = ''
        except (ValueError, ImportError) as exc:
            self.info = None
            self.projection_error = str(exc)
            if self.policy.active or self.native and self.native.policy.owns_maneuver:
                self.mark_context_changed('map projection metadata invalid')

    def on_srm(self, msg):
        """SRM input: adapter -> observation -> map XY. Classifier: fusion per station;
        otherwise the single-station tracker (legacy, unchanged)."""
        utc = time.time()
        try:
            if self.ev_enabled:
                if not self.input_config.srm_enabled:
                    self.input_stats.ignore('srm')
                    return
                try:
                    # Classifier mode: J2735 requestor.position when present (decision 6).
                    obs = read_srm(msg.data, utc, self.p['station_id'], tuple(self.p['monitored_station_ids']),
                                   prefer_j2735=True)
                    if self.projection is None or self.info is None:
                        return
                    x, y = self.projection.forward(obs.lat, obs.lon)
                    alt_xy = (self.projection.forward(obs.alt_lat, obs.alt_lon)
                              if obs.alt_lat is not None else None)
                except ValueError as exc:
                    self.input_stats.reject('srm', str(exc), utc)
                    raise
                if self.ev_ingest(obs, x, y, alt_xy):
                    self.parse_error = ''
                return
            obs = read_srm(msg.data, utc, self.p['station_id'])
            if self.projection is None or self.info is None:
                return
            x, y = self.projection.forward(obs.lat, obs.lon)
            self.tracker.update(self.get_clock().now().nanoseconds/1e9, x, y)
            self.srm_receipt = time.monotonic()
            self.last_srm = obs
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
            self.mark_context_changed('mission route changed by another source')
        self.route, self.route_id = msg, ident
        if self.native:self.native.on_route()

    def on_mode(self, msg):
        if not self.accept_state('mode'):
            return
        self.mode = msg
        self.mode_receipt = time.monotonic()
        if ((self.policy.active or self.native and self.native.policy.owns_maneuver) and not self.autonomous()
                and not self.refuge_arrival_expected()):
            self.mark_context_changed('operation mode left AUTONOMOUS')

    def on_route_state(self, msg):
        if not self.accept_state('route_state'):
            return
        self.route_state = msg
        self.route_state_receipt = time.monotonic()
        if self.policy.active and msg.state != RouteState.SET and not self.refuge_arrival_expected():
            self.mark_context_changed('route state left SET')

    def refuge_arrival_expected(self):
        """ARRIVED on the owned refuge route, and the STOP mode Autoware enters on
        it, are the intended end of a native pull-over, not a context change.
        The native policy itself requires the full footprint at the refuge goal
        and fails closed otherwise."""
        if not self.native:
            return False
        f = self.native.policy
        if f.state == 'RECOVERING':
            # Operator recovery changes the route and mode on purpose; the policy
            # checks every step itself.
            return True
        restore = getattr(f, 'fallback_restore', None)
        if (f.state == 'FALLBACK_STOP' and restore is not None) or (f.state == 'ENGAGING' and restore == 'done'):
            # In-lane fallback after a pull-over request: the pull-over route is
            # cleared and the original mission set again at standstill under the
            # own stop, then released; the policy checks every step itself.
            return True
        if f.arrived and f.state in ('RESTORING_MISSION', 'ENGAGING'):
            # Automatic resume: the refuge route is cleared/replaced and the ego is
            # in STOP mode until engaged; the policy checks every step itself.
            return True
        return bool(f.state in ('PULLING_OVER', 'WAITING_FOR_AMBULANCE', 'COMPLETED')
                    and f.owned_route_id
                    and self.route_state is not None and self.route_state.state == RouteState.ARRIVED)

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
            self.mark_context_changed('own stop hold adopted after a coordinator restart')
        elif (self.adapter.seen_status and self.p['watchdog.enabled'] and not self.policy.active
              and self.p['watchdog.source'] in self.adapter.other_sources):
            # The watchdog stopped the ego while this node was down (or stalled): hold an
            # own stop in its place (the supervisor then releases its source). As for an
            # adopted own stop, only the operator recovery (reset_stop) ends it.
            self.policy.adopt_hold()
            self.policy.reason = 'watchdog stop adopted; operator recovery (reset_stop) required'
            self.watchdog_stop_adopted = True
            self.mark_context_changed('watchdog stop adopted after a coordinator restart or stall')
            self.get_logger().error('watchdog stop found in the command gate: holding an own stop in its place; '
                                    'check the scene, then: ros2 run cuip_v2x_emergency_yield reset_stop '
                                    '--confirm-scene-clear')

    def autonomous(self):
        return (self.mode is not None and self.mode.mode == OperationModeState.AUTONOMOUS
                and self.mode.is_autoware_control_enabled and not self.mode.is_in_transition)

    def fresh(self, msg, receipt, now):
        if msg is None:
            return False
        age = time.monotonic()-receipt
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        result = (age <= self.p['input_timeout_s'] and msg.header.frame_id == 'map' and
                  -(self.p['future_stamp_tolerance_s']+STAMP_ROUNDING_S) <= now-stamp <= self.p['input_timeout_s'])
        if not result:
            self.record_stale_input(msg, now, stamp, age)
        return result

    def record_stale_input(self, msg, now, stamp, age):
        """Diagnostics only: why an input was not fresh in this tick."""
        inputs = getattr(self, 'stale_inputs', None)
        if inputs is None or len(inputs) >= 8:
            return
        finite = lambda v: round(v, 6) if math.isfinite(v) else None
        inputs.append(dict(type=type(msg).__name__, frame_id=msg.header.frame_id,
                           ros_now_s=finite(now), stamp_s=finite(stamp), now_minus_stamp_s=finite(now-stamp),
                           receipt_age_s=finite(age)))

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
        o.hil_integration = self.hil_integration_active(o.autonomous)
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
                                  and self.info is not None and self.routing_settled()
                                  and self.supervisor_allows_release() and self.arch_c_release_ok())
            o.resume_ready = self.release_checks_ready and (self.resume_confirmed or self.auto_legacy_resume())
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
            if o.distance <= self.policy.c.yield_release_distance_m:
                self.clear_resume_confirmation()
                o.resume_ready = False
            o.valid = True
            o.sample_time = track.time
            o.reason = ('fresh ambulance and ego positions; ' +
                        ('emergency-vehicle classifier' if self.ev_enabled and self.ev_available()
                         else 'distance-only policy'))
        except ValueError as exc:
            self.clear_resume_confirmation()
            o.resume_ready = False
            o.reason = str(exc)
        return o

    # ---------------------------------------------------- planning factors
    def supervisor_allows_release(self):
        """A vehicle profile with the stop grant releases its stop only while a live
        watchdog supervisor without alarm watches (HIL_VALIDATION.md, "Supervision").
        The development configuration ('' profile) keeps the earlier behaviour."""
        if not (self.action_authority.profile and self.action_authority.permits(STOP)
                and self.p['watchdog.enabled']):
            return True
        return self.supervisor.usable_for_release(time.monotonic())

    def stop_wanted(self):
        """This process wants its own stop held now (in-lane policy active and executing)."""
        return bool(self.policy.active and self.may(STOP) and self.policy.state != 'IDLE')

    def update_faults(self, observation):
        """Active fault indications (stop_supervision.py), published on change and at 1 Hz."""
        mono = time.monotonic()
        a = self.adapter
        faults = sorted(a.faults) + ss.condition_faults(
            stop_wanted=self.stop_wanted(), service_ready=a.client.service_is_ready(),
            supervisor_fault=self.supervisor.fault(mono),
            watchdog_in_gate=bool(a.seen_status and self.p['watchdog.source'] in a.other_sources),
            own_hold=bool(a.seen_status and a.own_hold), autonomous=observation.autonomous,
            watchdog_enabled=self.p['watchdog.enabled'])
        faults += [f for f in self.arch_c_faults(mono) if f not in faults]
        for name in faults:
            if name not in self.faults:
                self.get_logger().error('FAULT raised: '+name+('; '+a.faults[name]['detail'] if name in a.faults else ''))
        for name in self.faults:
            if name not in faults:
                self.get_logger().warn('fault cleared: '+name)
        changed = faults != self.faults
        self.faults = faults
        if changed or mono-self.fault_pub_time >= 1.:
            self.fault_pub.publish(String(data=json.dumps(dict(
                faults=faults, automatic_release_blocked=bool(a.faults or a.outcome_unknown),
                stop_acknowledgment_faults=a.ack_status(mono)["faults"]))))
            self.fault_pub_time = mono
        return faults

    def stop_acknowledgment_status(self, now, observation):
        """Service response, ownership acknowledgment and standstill, reported separately."""
        status = self.adapter.ack_status()
        speed = observation.ego_speed
        since = self.policy.stopped_since
        status['standstill'] = dict(
            source='localization', speed_mps=round(speed, 3) if math.isfinite(speed) else None,
            threshold_mps=.15, confirmation_s=self.policy.c.stopped_confirmation_s,
            below_threshold=bool(math.isfinite(speed) and abs(speed) < .15),
            confirmed_under_own_stop=bool(since is not None and now-since >= self.policy.c.stopped_confirmation_s
                                          and self.adapter.seen_status and self.adapter.own_hold))
        return status

    def own_stop_active(self):
        """This node's moderate stop is requested (executing) or observed held."""
        native_owns = bool(self.native and self.native.policy.owns_maneuver)
        executing = self.may(STOP)
        return bool(self.adapter.own_hold or (self.policy.active and executing and not native_owns))

    def heartbeat_mode(self, observation):
        """(mode, tracks summary) for the watchdog heartbeat (heartbeat.py)."""
        tracks, approaching, known, limit, mo_state = [], False, False, False, None
        if self.ev_enabled and self.ev_available():
            entries = list(self.ev.entries)
            known = bool(entries)
            horizon_s = 2*(self.p['trigger_time_pullover_s'] if self.ev_pullover else self.p['trigger_time_in_lane_s'])
            radius = self.policy.c.yield_release_distance_m
            for e in entries:
                if e.cls in hb.YIELD_CLASSES and not e.suppressed and (
                        e.trigger or e.tau <= horizon_s or e.facts.distance <= radius):
                    approaching = True
            d = self.ev.decision
            limit = d is not None and d.velocity_limit is not None
            if getattr(self, 'move_over_enabled', False):
                mo_state = self.ev.move_over.state
            from .ev_classifier import PRIORITY
            finite = lambda v: round(v, 1) if v is not None and math.isfinite(v) else None
            for e in sorted(entries, key=lambda e: (-PRIORITY[e.response], e.facts.distance))[:3]:
                tracks.append(dict(station=e.station, cls=e.cls, response=e.response,
                                   distance_m=finite(e.facts.distance), s_rel_m=finite(e.facts.s_rel),
                                   tau_s=finite(e.tau)))
        else:
            known = bool(observation.valid)
            approaching = hb.legacy_approaching(
                observation.valid, observation.distance, observation.closing_speed,
                self.policy.c.yield_release_distance_m, self.policy.trigger_since is not None)
            if observation.valid:
                tracks.append(dict(station=self.p['station_id'], distance_m=round(observation.distance, 1)
                                   if math.isfinite(observation.distance) else None))
        native = bool(self.native and self.native.policy.owns_maneuver)
        if self.ev_pullover and self.native_busy():
            native = True
        mode = hb.node_mode(
            inhibited=self.actions_inhibited, yield_active=bool(self.policy.active or native),
            yield_state=None if native else self.policy.state, srm_hold=self.srm_hold.status.active,
            native_state=self.native.policy.state if native and self.ev_pullover else None,
            move_over_state=mo_state, own_limit=bool(limit or self.own_velocity_limit),
            approaching=approaching, known=known)
        return mode, tracks

    def publish_heartbeat(self, observation):
        """One heartbeat per completed tick. A failure here is logged and the heartbeat
        is skipped: the watchdog then treats the node as dead (fail-safe)."""
        if self.heartbeat_pub is None:
            return
        try:
            mode, tracks = self.heartbeat_mode(observation)
            mode = self.arch_c_mode(mode)
            self.heartbeat_seq += 1
            self.heartbeat_pub.publish(String(data=hb.encode(
                self.heartbeat_seq, mode, own_stop=self.adapter.hold_confirmed,
                watchdog_stop_adopted=self.watchdog_stop_adopted, tracks=tracks,
                stop_fault=(sorted(self.adapter.faults)[0] if self.adapter.faults and self.stop_wanted() else ''),
                reason=(self.native.policy.reason if self.ev_pullover and self.native_busy() else self.policy.reason), pid=os.getpid(),
                extra=self.arch_c_heartbeat_extra())))
            self.heartbeat_last_mode = mode
        except (ValueError, KeyError, TypeError, AttributeError, OverflowError) as exc:
            self.get_logger().error('heartbeat not published: '+str(exc))

    def factor_positions(self, now):
        stations = (self.ev.stations.items() if self.ev_enabled else [(self.p['station_id'], None)])
        out = {}
        for sid, st in stations:
            tracker = st.tracker if st is not None else self.tracker
            track = tracker.estimate(now)
            if track is not None and math.isfinite(track.x) and math.isfinite(track.y):
                out[sid] = (track.x, track.y)
        return out

    def factor_specs(self, now, observation, stop_note=''):
        stop_station = (self.yield_station if self.ev_enabled and self.yield_station is not None else
                        self.focus_station if self.ev_enabled else self.p['station_id'])
        available = self.ev_available() if self.ev_enabled else False
        mode = pf.CLASSIFIER if available else pf.UNAVAILABLE if self.ev_enabled else pf.DISTANCE
        entries = {e.station: e for e in self.ev.entries} if available else {}
        hold = self.srm_hold.as_dict()
        note = stop_note or (hold['reason'] if hold['active'] and hold['reason'] else '')
        if getattr(self, 'ev_pullover', False) and self.pullover_mode.text and (
                self.policy.active or self.native_busy()):
            # The chosen mode and its reason ("PULL OVER: shoulder 2011728, 62 m ahead",
            # "IN-LANE: no eligible shoulder within 100 m").
            note = self.pullover_mode.text + (f'; {note}' if note else '')
        blocked = getattr(self, 'release_blocked', None)
        if blocked and not stop_note:
            # The timeout grant is withheld (EV source conflict): say so instead of "releasing".
            note = (f'{note}; ' if note else '') + f'release withheld: {blocked}; operator release required'
        limit = self.velocity_limit if self.own_velocity_limit else None
        distance = observation.distance if observation is not None else None
        positions = self.factor_positions(now)
        handover, same_yield = None, ()
        if available and stop_station is not None:
            h = self.ev.last_handover(stop_station)
            handover = (h['old'], h['new']) if h else None
            same_yield = self.ev.cluster_of(stop_station)
        mo = self.move_over_output() if self.ev_enabled else None
        limit_detail = None
        if available and mo is not None and self.ev_decision is not None and \
                self.ev_decision.limit_source == 'move over' and self.velocity_limit_station == mo.station:
            limit_detail = mo.text or None
        # Passive: the hypothetical stop (published only on the shadow topic, marked).
        stop = (self.own_stop_active() if self.action_authority.active else
                bool(self.policy.active or (self.native and self.native.policy.owns_maneuver)))
        specs = pf.build_specs(stop, stop_station, limit, self.velocity_limit_station,
                               entries, positions, mode, distance, note, self.velocity_limit_note,
                               handover, same_yield, limit_detail)
        # Steering factors for this node's lateral requests (Phase 2): the right-biased
        # stop (lateral offset) and the move to the rightmost lane before a yield.
        ego_v = abs(self.ego.twist.twist.linear.x) if self.ego is not None else 0.
        reach = max(20., ego_v*ego_v/(2.*self.p['planning_factors.braking_decel_mps2']))
        if getattr(self, 'lateral_offset_owned', False) and self.lateral_offset and \
                getattr(self, 'lateral_kind', None) == 'move_over' and mo is not None:
            specs.append(pf.steering_spec(entries.get(mo.station), mo.station, mode, 'move_over',
                                          self.lateral_offset, reach, positions.get(mo.station), mo.text))
        elif getattr(self, 'lateral_offset_owned', False) and self.lateral_offset:
            lead = None if self.policy.active else self.shift_lead_entry()
            sid = lead.station if lead is not None else stop_station
            specs.append(pf.steering_spec(entries.get(sid), sid, mode, 'right_bias',
                                          self.lateral_offset, reach, positions.get(sid)))
        if self.ev_pullover and self.native_busy():
            f = self.native.policy
            sid = stop_station
            if f.state in ('REQUESTING_PULL_OVER', 'PULLING_OVER'):
                arc = getattr(self.native.observation, 'goal_arc_m', math.inf)
                end = arc if math.isfinite(arc) and arc > 0 else max(reach, 20.)
                specs.append(pf.steering_spec(entries.get(sid), sid, mode, 'pull_over', -3.5, end,
                                              positions.get(sid), self.pullover_mode.text))
            elif f.state in ('RETURNING', 'ENGAGING') and not f.inlane_resume:
                specs.append(pf.steering_spec(entries.get(sid), sid, mode, 'return', 3.5, max(reach, 20.),
                                              positions.get(sid), self.pullover_mode.text))
        lc = getattr(self, 'lane_change', None) or {}
        if lc.get('state') == 'pending':
            sid = lc.get('station')
            specs.append(pf.steering_spec(entries.get(sid), sid, mode, 'lane_change', 0., max(reach, 4.*ego_v),
                                          positions.get(sid)))
        return specs

    def factor_items(self, now, specs):
        """[(spec, poses, status)] with poses on the current trajectory."""
        ego = self.ego if (self.ego is not None and time.monotonic()-self.ego_receipt <= self.p['input_timeout_s']) else None
        ego_xy = ego_speed = yaw = None
        z = 0.
        if ego is not None:
            p, q = ego.pose.pose.position, ego.pose.pose.orientation
            ego_xy, z = (p.x, p.y), p.z
            ego_speed = abs(ego.twist.twist.linear.x)
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        points = []
        if (self.trajectory is not None and
                time.monotonic()-self.trajectory_receipt <= self.p['input_timeout_s']):
            for tp in self.trajectory.points:
                pq = tp.pose.orientation
                points.append((tp.pose.position.x, tp.pose.position.y,
                               math.atan2(2*(pq.w*pq.z+pq.x*pq.y), 1-2*(pq.y*pq.y+pq.z*pq.z)),
                               tp.longitudinal_velocity_mps))
        items, distances = [], []
        self.factor_not_binding = []
        for spec in specs:
            if spec.behavior == pf.SLOW_DOWN and not self.factor_binding.keep(
                    spec.station, pf.limit_binding(points, ego_xy, spec.velocity), now):
                self.factor_not_binding.append(spec.detail)   # limit above the plan: no slow-down
                continue
            poses = None
            if spec.behavior in (pf.SHIFT_LEFT, pf.SHIFT_RIGHT):
                poses = pf.shift_poses(points, ego_xy, spec.shift_start_m, spec.shift_end_m, z)
                if poses is None and ego_xy is not None:   # no usable trajectory: straight ahead
                    poses = tuple(pf.ControlPose(ego_xy[0]+d*math.cos(yaw), ego_xy[1]+d*math.sin(yaw), z, yaw, d,
                                                 'ego_no_trajectory')
                                  for d in (spec.shift_start_m, spec.shift_end_m))
            elif ego_xy is not None:
                cp = pf.stop_pose(points, ego_xy, ego_speed, z, self.p['planning_factors.braking_decel_mps2'],
                                  at_ego=spec.behavior == pf.SLOW_DOWN)
                if cp is None:   # no usable trajectory: the ego pose; NaN distance unless stopped
                    cp = pf.ControlPose(ego_xy[0], ego_xy[1], z, yaw, 0. if ego_speed < pf.STANDSTILL_MPS
                                        else math.nan, 'ego_no_trajectory')
                poses = (cp,)
            poses = tuple(poses) if poses else ()
            items.append([spec, poses])
            distances.append(poses[0].distance if poses and spec.behavior in (pf.STOP, pf.SLOW_DOWN) else math.nan)
        self.factor_binding.forget_except({s.station for s in specs if s.behavior == pf.SLOW_DOWN})
        statuses = self.factor_status.update(now, ego_speed if ego_speed is not None else math.inf, distances)
        return [(spec, poses, status) for (spec, poses), status in zip(items, statuses)]

    def publish_planning_factors(self, now, observation, stop_note='', lifetime_s=None):
        items = self.factor_items(now, self.factor_specs(now, observation, stop_note))
        if not self.action_authority.active:
            # Hypothetical only: say so in every factor (shadow topic, never Autoware's).
            items = [(dataclasses.replace(s, detail='SHADOW, NOT EXECUTED: '+s.detail), p, st)
                     for s, p, st in items]
        stamp = self.get_clock().now().to_msg()
        self.factor_pub.publish(pf.to_msg([(s, p) for s, p, _ in items if p], stamp))
        life = self.p['planning_factors.marker_lifetime_s'] if lifetime_s is None else lifetime_s
        self.wall_pub.publish(pf.to_markers(items, stamp, self.p['planning_factors.base_link_to_front_m'], life))
        finite = lambda v: round(v, 2) if isinstance(v, float) and math.isfinite(v) else None
        self.factor_summary = dict(topic=self.factor_topic, hypothetical=not self.action_authority.active,
                                   count=len(items), factors=[
            dict(behavior=s.behavior, station=s.station, detail=s.detail, velocity_mps=finite(float(s.velocity)),
                 status=st, distance_m=finite(p[0].distance) if p else None,
                 pose_source=p[0].source if p else None) for s, p, st in items],
            limits_not_binding=list(getattr(self, 'factor_not_binding', [])))
        return items

    def publish_planning_factors_on_shutdown(self):
        """Empty array (cleared) unless this node's moderate stop is still held: it
        survives the process (README), so its reason stays published and the walls
        stay (lifetime 0) until the next start clears them."""
        if not self.p['planning_factors.enabled']:
            return
        try:
            now = self.get_clock().now().nanoseconds/1e9
            if self.adapter.own_hold:
                self.publish_planning_factors(now, None, 'node exited; own moderate stop still held '
                                              '(operator release required)', lifetime_s=0.)
            else:
                stamp = self.get_clock().now().to_msg()
                self.factor_pub.publish(pf.to_msg([], stamp))
                self.wall_pub.publish(pf.to_markers([], stamp, 0.))
        except Exception as exc:  # noqa: BLE001 - shutdown path must not raise
            self.get_logger().error('could not publish planning factors at shutdown: '+str(exc))

    def may(self, interface):
        """Central check before any vehicle-affecting call: granted to this process at
        start (action_authority.py) and not inhibited by a prepared operator reset."""
        return bool(self.action_authority.permits(interface) and not self.actions_inhibited)

    def executed_action(self, dispatch_before):
        """The stop command actually sent to the gate this cycle ('none' if nothing)."""
        if self.adapter.dispatch_count != dispatch_before:
            return self.adapter.last_dispatch
        return 'none'

    def action_inhibited_reason(self):
        """Why a recommended action is not (or would not be) executed; None if it would."""
        a, reasons = self.action_authority, []
        if not a.active:
            reasons.append('shadow mode: ' + a.denial_reason('stop'))
        if self.actions_inhibited:
            reasons.append('actions inhibited (operator reset prepared)')
        if self.adapter.error.startswith('multiple coordinators'):
            reasons.append(self.adapter.error)
        if self.native and self.native.router.dry_run:
            reasons.append('native pull-over dry-run: route requests are recorded, not sent')
        return '; '.join(reasons) or None

    def tick(self):
        tick_wall = time.monotonic()
        dispatch_before = self.adapter.dispatch_count
        previous_start = getattr(self, 'tick_wall_start', None)
        self.tick_wall_start = tick_wall
        self.stale_inputs = []
        now = self.get_clock().now().nanoseconds/1e9
        if self.last_ros_time is not None and (now < self.last_ros_time or now-self.last_ros_time > 2.):
            self.tracker.reset('ROS clock discontinuity')
            if self.ev_enabled:
                for st in self.ev.stations.values():
                    st.tracker.reset('ROS clock discontinuity')
            self.policy.trigger_since = self.policy.pass_since = self.policy.stopped_since = None
            self.clear_resume_confirmation()
            if self.policy.active or self.native and self.native.policy.owns_maneuver:
                self.mark_context_changed(f'ROS clock discontinuity ({now-self.last_ros_time:+.2f} s between ticks)')
        self.last_ros_time = now
        if self.ev_enabled:
            self.ev_update(now)
        self.adapter.poll()
        observation = self.observe(now)
        self.arch_c_tick(now)
        self.last_distance = round(observation.distance, 2) if math.isfinite(observation.distance) else None
        self.apply_srm_hold(now, observation)
        if self.ev_enabled:
            self.ev_apply(observation)
            if self.ev_available() and observation.trigger:
                self.lane_change_gate(observation, now)
        was_active = self.policy.active
        # Classifier pull-over mode: decide the mode of this yield before the policies.
        self.pullover_select(now, observation)
        # In-lane policy: always without native; in pull-over mode while no native yield runs.
        run_inlane = not self.native or (self.ev_pullover and not self.native_busy())
        action = self.policy.step(now, observation) if run_inlane else 'none'
        if not was_active and self.policy.active:
            self.note_yield_start()
            self.clear_resume_confirmation()
            self.saved_route = copy.deepcopy(self.route)
            self.saved_route_id, self.saved_map_id = self.route_id, self.map_id
        if self.ev_pullover and self.policy.active:
            self.native_trigger = False
        if run_inlane and self.may(STOP):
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
            allowed = (self.may(STOP) and not self.p['native_pull_over.dry_run'] and
                       self.count_publishers('/v2x/emergency_yield/status') == 1
                       and (not self.ev_pullover or self.simulation_attested()
                            # PULLOVER stage: the Arch C gate (arch_c_route_block, every route / engage
                            # request) replaces the simulator attestation; protective stops are not gated.
                            # Its not-approved simulation mode still needs the simulator in the graph.
                            or (self.p['deployment_profile'] == VEHICLE_HIL_PULLOVER_PROFILE
                                and (self.p['simulation.planning_simulator'] is not True
                                     or self.simulation_attested()))))
            inlane_action = action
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
                # Arrival in the refuge: the route is ARRIVED and Autoware is in STOP
                # mode, so releasing the own hold cannot move the ego; the operator
                # restores the original mission and engages. Re-checked every tick.
                arrived_release = bool(self.native.policy.arrived and self.mode is not None
                    and self.mode.mode != OperationModeState.AUTONOMOUS and (
                        (self.native.policy.state == 'COMPLETED' and self.route_state is not None
                         and self.route_state.state == RouteState.ARRIVED)
                        # Automatic resume releases before engaging; STOP mode holds the ego.
                        or self.native.policy.state == 'ENGAGING'))
                # In-lane automatic resume (auto_resume_after_pass): the policy has
                # restored and verified the original mission and plan before this release.
                arrived_release |= bool(self.native.policy.state == 'ENGAGING' and self.native.policy.inlane_resume
                                        and self.p['native_pull_over.auto_resume_after_pass'])
                # Operator recovery: the policy verified route, standstill and plan.
                arrived_release |= self.native.policy.state == 'RECOVERING'
                if action == 'release_stop' and not arrived_release and not (
                        (self.resume_confirmed or self.auto_legacy_resume() or observation.release_grant)
                        and observation.resume_ready):
                    self.clear_resume_confirmation()
                    action = 'request_stop'
                # Pull-over mode: while the in-lane yield runs it alone writes the stop.
                if allowed and action in ('request_stop', 'release_stop') and not (
                        self.ev_pullover and self.policy.active):
                    self.adapter.request(action == 'request_stop')
            except (ValueError, KeyError, TypeError, OverflowError, ShapelyError) as exc:
                self.native.policy.fail('native observation/intent rejected: '+str(exc), time.monotonic(), True)
                action = 'request_stop'
                if allowed:self.adapter.request(True)
            self.pullover_after_tick(now, observation)
            if self.ev_pullover and run_inlane and not self.native_busy() and action == 'none':
                action = inlane_action      # no native yield: report the in-lane policy's action
        self.update_velocity_limit(allowed if self.native else False)
        if self.ev_enabled:
            self.update_lateral_offset(self.may(LATERAL))
            self.move_over_actions(bool(self.may(LANE_CHANGE)
                                        and self.autonomous()))
        if self.p['planning_factors.enabled']:
            # Diagnostics only: must never delay or prevent the stop writer.
            try:
                self.publish_planning_factors(now, observation)
            except (ValueError, KeyError, TypeError, OverflowError, AttributeError) as exc:
                self.factor_summary = dict(error='planning factors not published: '+str(exc))
        self.note_completion()
        if self.manual_release is not None and not self.yield_in_progress():
            self.get_logger().warn('operator release completed: '+json.dumps(self.manual_release))
            self.manual_release = None
        hold = self.srm_hold.as_dict()
        status = dict(srm_hold=hold, release_grant=self.release_grant or None,
                      operator_action=self.operator_action_status(),
                      release_blocked=getattr(self, 'release_blocked', None),
                      hold_reason=hold['reason'] if hold['active'] else None,
                      hold_remaining_s=hold['remaining_s'] if hold['active'] else None,
                      manual_release=self.manual_release,
                      operator_suppressed_generation=self.suppressed_generation,
                      retrigger_suppression=self.retrigger.status(time.monotonic()),
                      own_velocity_limit_active=self.own_velocity_limit,state=self.policy.state,
                      station_id=self.focus_station if self.ev_enabled else self.p['station_id'],
                      decision_policy=('ev_classifier_'+self.p['trigger_mode'] if self.ev_enabled and
                                       self.ev_available() else 'distance_only'),
                      yield_radius_m=self.policy.c.yield_trigger_distance_m,
                      yield_release_radius_m=self.policy.c.yield_release_distance_m,
                      inside_yield_radius=(observation.distance <= self.policy.c.yield_trigger_distance_m)
                          if observation.valid else None,
                      autonomous=observation.autonomous, route_ready=observation.route_ready,
                      resume_ready=observation.resume_ready and self.resume_confirmed,
                      resume_confirmation_required=True,
                      resume_confirmed=self.resume_confirmed,
                      release_checks_ready=self.release_checks_ready,
                      stop_outcome_unknown=self.adapter.outcome_unknown,
                      stop_acknowledgment=self.stop_acknowledgment_status(now, observation),
                      supervisor=self.supervisor.status(time.monotonic()),
                      faults=self.update_faults(observation),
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
                      execution_mode=self.action_authority.execution_mode,
                      deployment_profile=self.action_authority.profile or None,
                      recommended_action=action,
                      executed_action=self.executed_action(dispatch_before),
                      action_inhibited_reason=self.action_inhibited_reason(),
                      action_authority=self.action_authority.as_dict(),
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
                      intersection=self.last_srm.intent['intersection'] if self.last_srm else None,
                      srm_requests=self.last_srm.intent['raw_requests'] if self.last_srm else None)
        status.update(pull_over_enabled=self.p['pull_over.enabled'],
                      selected_yield_behavior=('observation_only' if not self.p['execute_actions'] else
                          'none' if self.p['pull_over.enabled'] and not self.p['pull_over.fallback_to_in_lane_stop']
                          and not self.policy.active else 'in_lane_stop'),
                      shoulder_candidate_count=len(self.shoulder_result.get('candidates', [])),
                      selected_shoulder_candidate=self.shoulder_result.get('selected'),
                      shoulder_search=self.shoulder_result, relative_motion=motion_status(self.motion),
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
        status.update(ev_classifier=self.ev_status(), velocity_limit_hard=self.velocity_limit_hard,
                      planning_factors=self.factor_summary)
        status.update(approach_velocity_limit_mps=self.velocity_limit,
                      occupancy_objects=list(getattr(self, 'occupancy_objects', [])))
        status.update(native_execution=dict(
            requested=native_execution_requested(self.p), simulation_clock=self.simulation_clock,
            unverified_capabilities=[name for name, _ in native_execution_blockers()]))
        if self.native and self.ev_pullover and not self.native_busy():
            # Classifier pull-over mode, no native yield: the in-lane policy's state is the
            # yield state (IDLE ... RESUMING); the native lifecycle is reported below it.
            native_status = self.native.status()
            status.update(native_pull_over=native_status,planning_available=native_status['planning_available'],
                          planning_result=native_status['route_result'],planning_blocker=native_status['blocker'],
                          selected_yield_behavior='in_lane_stop' if self.policy.active else 'none')
        elif self.native:
            native_status = self.native.status()
            status.update(native_pull_over=native_status,state=native_status['state'],reason=native_status['reason'],
                          planning_available=native_status['planning_available'],planning_result=native_status['route_result'],
                          planning_blocker=native_status['blocker'],
                          selected_yield_behavior='native_pull_over' if self.native.policy.owns_maneuver else 'in_lane_stop',
                          normal_driving_resumed=self.native.policy.state=='COMPLETED')
        if self.ev_enabled:
            status['yield_mode'] = self.pullover_status()
        try:
            status.update(safety_status_fields(self, now))
        except (ValueError, KeyError, TypeError, OverflowError, AttributeError) as exc:
            status.update(unavailable_safety_status(now, 'Diagnostic evidence unavailable: '+str(exc),
                                                   self.p['input_timeout_s']))
        for key in ('shoulder_search', 'selected_shoulder_candidate', 'native_pull_over'):
            if key in status:
                status[key] = legacy_payload(status[key])
        status['watchdog'] = dict(enabled=self.p['watchdog.enabled'], last_mode=getattr(self, 'heartbeat_last_mode', None),
                                  watchdog_stop_adopted=self.watchdog_stop_adopted,
                                  watchdog_stop_in_gate=self.p['watchdog.source'] in self.adapter.other_sources)
        arch_c = self.arch_c_status()
        if arch_c is not None:
            status['hil_safety'] = arch_c
        status['timing'] = dict(
            ros_now_s=now if math.isfinite(now) else None,
            since_previous_tick_s=None if previous_start is None else round(tick_wall-previous_start, 6),
            previous_tick_duration_s=getattr(self, 'tick_duration_s', None),
            stale_inputs=self.stale_inputs)
        if self.hypothetical is not None:
            # After the real decision and every real field: reported, never executed.
            status['hypothetical_evaluation'] = self.hypothetical.step(now, observation)
        self.publish_status(status)
        self.publish_heartbeat(observation)
        self.tick_duration_s = round(time.monotonic()-tick_wall, 6)
        log = (status['state'], status['reason'], status['error'])
        if log != self.last_log:
            self.get_logger().info(status['state'] + ': ' + status['reason'] + ('; '+status['error'] if status['error'] else ''))
            self.last_log = log


def main(args=None):
    import signal
    # Own signal handling keeps the context valid in the shutdown path, so the
    # own velocity limit (if any) can still be cleared.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)

    def terminate(signum, frame):
        # Ignore further signals first: ros2 launch sends SIGINT to the child while a
        # signal to the process group may already have reached it, and a second
        # KeyboardInterrupt in the shutdown path would skip clearing the own limit.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        raise KeyboardInterrupt
    # Install both explicitly: a process started in the background (or by a
    # supervisor) may inherit SIGINT as ignored, and then Python raises no
    # KeyboardInterrupt by itself; ros2 launch stops its children with SIGINT.
    signal.signal(signal.SIGINT, terminate)
    signal.signal(signal.SIGTERM, terminate)
    node = EmergencyYieldNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Never release a yield (own stop) merely because this process exits.
        # The approach velocity limit is cleared only if this process set it.
        node.release_own_velocity_limit_on_shutdown()
        getattr(node, 'publish_planning_factors_on_shutdown', lambda: None)()
        getattr(node, 'stop_ev', lambda: None)()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
