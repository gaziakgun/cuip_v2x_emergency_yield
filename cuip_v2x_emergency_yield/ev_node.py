"""ROS glue of the emergency-vehicle classifier for EmergencyYieldNode (mixin).

Enabled by ``ev_classifier.enabled`` (default false: the node keeps the
single-station distance policy unchanged). With ``pullover.enabled`` each yield
chooses the native pull-over or the in-lane stop (pullover_node.py); native
pull-over without ``pullover.enabled`` is refused with the classifier.

Inputs: /v2x/bsm (primary) and /v2x/srm (all monitored stations), decoded only by
the adapters (bsm_adapter.py, srm_adapter.py) into EmergencyVehicleObservation and
fused per station (input_fusion.py), /map/vector_map (lanelet2 binary,
converted once), the mission route (corridor rebuilt on change), the ego
odometry. Outputs: the in-lane yield trigger/clear (Observation.trigger/clear),
the follow / hold-behind / junction-stop velocity limit (same single sender,
minimum of all), status ``ev_classifier``.
"""
import math
import threading
import time

from rcl_interfaces.msg import ParameterDescriptor, ParameterType

from .action_authority import (LANE_CHANGE, LATERAL, create_client as create_guarded_client,
                               create_publisher as create_guarded_publisher)
from .emergency_tracker import EmergencyTracker
from .ev_classifier import ClassifierConfig
from .ev_coordinator import CoordinatorConfig, EvCoordinator, SettleConfig
from .ev_input import InputStats, SOURCES
from .ev_time import TimeConfig, TIME_SOURCES, host_synced
from .input_fusion import InputConfig
from .follow_policy import FollowConfig, standstill_latch
from .move_over import MoveOverConfig
from .response_arbiter import TriggerConfig, TRIGGER_MODES

LATERAL_OFFSET_TOPIC = ('/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/'
                        'input/lateral_offset')
PREFERRED_LANE_SERVICE = '/planning/mission_planning/manual_lane_change_handler/set_preferred_lane'


def lane_right_bias(lane, x, y, ego_half_width, margin, cap):
    """Right shift (m, >= 0) that keeps ``margin`` to the lane's right bound."""
    if lane is None or len(lane.left) < 2 or len(lane.right) < 2:
        return 0.
    from .route_geometry import Segments
    import numpy as np
    d_left = float(np.min(Segments([(0, lane.left)]).project_all(x, y)[0]))
    d_right = float(np.min(Segments([(0, lane.right)]).project_all(x, y)[0]))
    width = d_left+d_right
    return max(0., min(cap, width/2-ego_half_width-margin))


def lane_change_plan(state, cls, tau, has_right_lane, now, min_tau, timeout, service_ready):
    """'request' | 'wait' | 'done' | 'timeout' | 'failed' | 'tau_low' | 'skip' (pure)."""
    if state['state'] == 'idle':
        if cls not in ('BEHIND_APPROACHING', 'ONCOMING') or not has_right_lane or not service_ready:
            return 'skip'
        return 'request' if tau >= min_tau else 'tau_low'
    if state['state'] != 'pending':
        return 'skip'
    if not has_right_lane:
        return 'done'
    if state.get('result') is not None and not state['result'][0]:
        return 'failed'
    if now-state['since'] >= timeout:
        return 'timeout'
    if tau < min_tau-timeout:
        return 'tau_low'
    return 'wait'


EV_INPUT_QUEUE_DEPTH = 20     # BSM/SRM subscription depth in classifier mode (several vehicles)
INPUT_KEYS = {'bsm_enabled': 'input.bsm.enabled', 'srm_enabled': 'input.srm.enabled'}
RELEVANCE_KEYS = ('corridor_half_width_m', 'corridor_hysteresis_m', 'max_time_to_conflict_s',
                  'conflict_window_s', 'conflict_radius_m', 'max_conflict_horizon_m')
HOST_CLOCK_CHECKS = ('auto', 'assume_synced', 'unsynced')


def ev_defaults():
    d = {'ev_classifier.enabled': False, 'max_tracks': 16, 'srm_time_source': 'auto',
         'host_clock_check': 'auto', 'host_max_clock_offset_s': .05, 'host_clock_period_s': 10.,
         'max_extrapolation_s': 1., 'lost_forget_s': 10.,
         'relevance.lookback_m': 1500., 'relevance.lookahead_m': 1500.,
         'trigger_mode': 'distance', 'trigger_time_in_lane_s': 15., 'trigger_time_pullover_s': 75., 'max_trigger_distance_m': 1500.,
         'oncoming.enabled': False, 'trigger_time_oncoming_s': 15., 'oncoming.max_undivided_gap_m': .5,
         'oncoming.shift_lead_s': 8.,
         'oncoming.right_bias_enabled': True, 'oncoming.right_bias_margin_m': .2,
         'oncoming.ego_half_width_m': 1.0, 'oncoming.max_right_bias_m': .8,
         'crossing.enabled': False, 'crossing.stop_margin_m': 10., 'crossing.entry_gap_m': 1., 'crossing.response_time_s': 1.5,
         'crossing.clear_m': 8., 'crossing.hold_max_s': 10.,
         'multilane.enabled': False, 'multilane.lane_change_timeout_s': 12.,
         'multilane.min_tau_for_lane_change_s': 12.,
         'bsm_topic': '/v2x/bsm'}
    from .pullover_node import PULLOVER_DEFAULTS
    d.update(PULLOVER_DEFAULTS)
    for key, value in InputConfig().__dict__.items():
        d[INPUT_KEYS.get(key, 'input.'+key)] = value
    t = TimeConfig()
    for key in ('max_srm_age_s', 'max_future_skew_s', 'max_clock_offset_s', 'max_latency_jitter_s',
                'clock_window_s', 'delay_window_s', 'latency_window_s'):
        d[key] = getattr(t, key)
    for key, value in SettleConfig().__dict__.items():
        d[key] = value
    for key, value in ClassifierConfig().__dict__.items():
        d[('relevance.' if key in RELEVANCE_KEYS else 'classify.')+key] = float(value)
    for key, value in FollowConfig().__dict__.items():
        if key != 'base_link_to_front_m':       # planning_factors.base_link_to_front_m
            d['follow.'+key] = float(value)
    for key, value in MoveOverConfig().__dict__.items():
        if key in ('comfort_decel_mps2', 'max_decel_mps2', 'base_link_to_front_m'):
            continue        # follow.* and planning_factors.base_link_to_front_m
        d['move_over.'+key] = value if isinstance(value, bool) else float(value)
    return d


def log_move_over_event(logger, level, text):
    """One Move Over event at its level. Separate call sites: an rclpy logger call site
    keeps the severity of its first call (switching raises ValueError)."""
    if level == 'warn':
        logger.warn(f'EV: {text}')
    else:
        logger.info(f'EV: {text}')


def move_over_config(p):
    """MoveOverConfig from the node parameters (decelerations from follow.*)."""
    kw = {}
    for key, value in MoveOverConfig().__dict__.items():
        if key in ('comfort_decel_mps2', 'max_decel_mps2'):
            kw[key] = float(p['follow.'+key])
        elif key == 'base_link_to_front_m':
            kw[key] = float(p.get('planning_factors.base_link_to_front_m', value))
        else:
            kw[key] = bool(p['move_over.'+key]) if isinstance(value, bool) else float(p['move_over.'+key])
    return MoveOverConfig(**kw)


class EvNodeMixin:
    """Mixed into EmergencyYieldNode; uses its parameters dict ``self.p``."""

    def declare_ev_parameters(self):
        for key, value in ev_defaults().items():
            self.p[key] = self.declare_parameter(key, value).value
        ids = self.declare_parameter('monitored_station_ids', descriptor=ParameterDescriptor(
            type=ParameterType.PARAMETER_INTEGER_ARRAY,
            description='SRM station ids handled by the classifier; empty: all stations')).value
        self.p['monitored_station_ids'] = list(ids or [])
        if any(type(i) is not int or not 0 <= i <= 4294967295 for i in self.p['monitored_station_ids']):
            raise ValueError('monitored_station_ids must be station ids (0..4294967295)')
        self.ev_enabled = bool(self.p['ev_classifier.enabled'])
        if self.p['srm_time_source'] not in TIME_SOURCES:
            raise ValueError(f'srm_time_source must be one of {TIME_SOURCES}')
        if self.p['trigger_mode'] not in TRIGGER_MODES:
            raise ValueError(f'trigger_mode must be one of {TRIGGER_MODES}')
        for key in ('trigger_time_in_lane_s', 'trigger_time_pullover_s', 'trigger_time_oncoming_s'):
            if not isinstance(self.p[key], (int, float)) or not 0. < float(self.p[key]) < 600.:
                raise ValueError(f'{key} must be in (0, 600) s')
        if self.p['host_clock_check'] not in HOST_CLOCK_CHECKS:
            raise ValueError(f'host_clock_check must be one of {HOST_CLOCK_CHECKS}')
        if self.p['input.primary'] not in SOURCES:
            raise ValueError(f'input.primary must be one of {SOURCES}')
        self.input_config = InputConfig(**{
            k: (self.p[INPUT_KEYS.get(k, 'input.'+k)] if k == 'primary' else
                bool(self.p[INPUT_KEYS[k]]) if k in INPUT_KEYS else float(self.p['input.'+k]))
            for k in InputConfig.__dataclass_fields__})
        self.input_stats = InputStats()
        if not self.ev_enabled:
            return
        if self.p['native_pull_over.enabled'] and not self.p['pullover.enabled']:
            raise ValueError('with ev_classifier.enabled the native pull-over runs only as the classifier\'s '
                             'pull-over mode: set pullover.enabled true, or disable native_pull_over.enabled')
        p = self.p
        self.ev_trigger_config = TriggerConfig(
            # In-lane trigger; the pull-over mode (pullover.enabled, trigger_time_pullover_s)
            # is decided per yield in ev_pullover.py.
            trigger_mode=p['trigger_mode'], trigger_time_s=float(p['trigger_time_in_lane_s']),
            max_trigger_distance_m=float(p['max_trigger_distance_m']),
            yield_trigger_distance_m=float(p['yield_trigger_distance_m']),
            yield_release_distance_m=float(p['yield_release_distance_m']),
            behind_close_yield_m=float(p['classify.behind_close_yield_m']),
            oncoming_enabled=bool(p['oncoming.enabled']),
            oncoming_trigger_time_s=float(p['trigger_time_oncoming_s']),
            crossing_enabled=bool(p['crossing.enabled']),
            crossing_stop_margin_m=float(p['crossing.stop_margin_m']),
            crossing_entry_gap_m=float(p['crossing.entry_gap_m']),
            crossing_response_time_s=float(p['crossing.response_time_s']),
            crossing_front_offset_m=float(p.get('planning_factors.base_link_to_front_m', 4.049)),
            crossing_comfort_decel_mps2=float(p['follow.comfort_decel_mps2']),
            crossing_max_decel_mps2=float(p['follow.max_decel_mps2']))
        self.ev = EvCoordinator(
            CoordinatorConfig(max_tracks=int(p['max_tracks']), srm_timeout_s=float(p['srm_timeout_s']),
                              max_extrapolation_s=float(p['max_extrapolation_s']),
                              lost_forget_s=float(p['lost_forget_s']),
                              crossing_clear_m=float(p['crossing.clear_m']),
                              crossing_hold_max_s=float(p['crossing.hold_max_s'])),
            TimeConfig(source=p['srm_time_source'], **{k: float(p[k]) for k in (
                'max_srm_age_s', 'max_future_skew_s', 'max_clock_offset_s', 'max_latency_jitter_s',
                'clock_window_s', 'delay_window_s', 'latency_window_s')}),
            ClassifierConfig(**{k: float(p[('relevance.' if k in RELEVANCE_KEYS else 'classify.')+k])
                                for k in ClassifierConfig.__dataclass_fields__}),
            self.ev_trigger_config,
            FollowConfig(**{k: float(p['planning_factors.base_link_to_front_m'] if k == 'base_link_to_front_m'
                                     else p['follow.'+k]) for k in FollowConfig.__dataclass_fields__}),
            SettleConfig(min_track_age_s=float(p['min_track_age_s']), min_track_samples=int(p['min_track_samples']),
                         speed_std_max_mps=float(p['speed_std_max_mps']),
                         speed_spread_window_s=float(p['speed_spread_window_s'])),
            self.input_config, move_over_config(p))
        self.move_over_enabled = bool(p['move_over.enabled'])
        self.move_over_lc = dict(state='idle', since=None, result=None, direction=None)
        self.lane_graph = None
        self.lane_graph_error = 'awaiting /map/vector_map'
        self.corridor_route_id = None
        self.yield_station = None
        self.focus_station = None
        self.ev_decision = None
        self.empty_tracker = EmergencyTracker(timeout=p['srm_timeout_s'])
        self.host_clock = dict(synced=False, offset_s=None, source='not checked yet')
        self.divided = {}
        self.odd_warning = None
        self.yield_class = None
        self.lateral_offset = 0.          # published by this node (0: none / reset)
        self.lateral_offset_owned = False
        self.lateral_kind = None          # 'right_bias' | 'move_over' while owned
        self.lateral_pub = None
        self.lane_change = dict(state='idle', station=None, since=None, result=None)
        self.lane_change_client = None
        self.host_stop = threading.Event()
        self.host_thread = threading.Thread(target=self.host_clock_loop, daemon=True)
        self.host_thread.start()

    # ------------------------------------------------------------ clock
    def host_clock_loop(self):
        while not self.host_stop.is_set():
            try:
                self.host_clock = dict(host_synced(self.p['host_clock_check'],
                                                   self.p['host_max_clock_offset_s']),
                                       checked_wall_time=round(time.time(), 1))
            except Exception as exc:  # noqa: BLE001 - diagnostics thread must not die
                self.host_clock = dict(synced=False, offset_s=None, source='error: '+str(exc))
            self.host_stop.wait(self.p['host_clock_period_s'])

    def stop_ev(self):
        if getattr(self, 'host_stop', None) is not None:
            self.host_stop.set()

    # -------------------------------------------------------------- map
    def subscribe_ev_inputs(self, latched):
        from autoware_map_msgs.msg import LaneletMapBin
        self.subs.append(self.create_subscription(LaneletMapBin, '/map/vector_map', self.on_vector_map, latched))
        if self.input_config.bsm_enabled:
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            from std_msgs.msg import String
            self.subs.append(self.create_subscription(
                String, self.p['bsm_topic'], self.on_bsm,
                QoSProfile(depth=EV_INPUT_QUEUE_DEPTH, reliability=ReliabilityPolicy.BEST_EFFORT)))
        mo = bool(self.p['move_over.enabled'] and self.ev_enabled)
        if self.p['oncoming.right_bias_enabled'] or mo:
            from tier4_planning_msgs.msg import LateralOffset
            self.lateral_msg = LateralOffset
            # Without the lateral grant: an inert stand-in (action_authority.py).
            self.lateral_pub = create_guarded_publisher(self, self.action_authority, LATERAL,
                                                        LateralOffset, LATERAL_OFFSET_TOPIC, 1)
        if self.p['multilane.enabled'] or (mo and self.p['move_over.lane_change_enabled']):
            from tier4_external_api_msgs.srv import SetPreferredLane
            self.lane_change_srv = SetPreferredLane
            self.lane_change_client = create_guarded_client(self, self.action_authority, LANE_CHANGE,
                                                            SetPreferredLane, PREFERRED_LANE_SERVICE)

    def on_vector_map(self, msg):
        try:
            import lanelet2  # noqa: F401 - registers the boost converters first
            from autoware_lanelet2_extension_python.utility import utilities
            from .route_geometry import from_lanelet2
            lanelet_map = utilities.fromBinMsg(msg)
            rules = lanelet2.traffic_rules.create(lanelet2.traffic_rules.Locations.Germany,
                                                  lanelet2.traffic_rules.Participants.Vehicle)
            graph = lanelet2.routing.RoutingGraph(lanelet_map, rules)
            self.lane_graph = from_lanelet2(lanelet_map, graph)
            self.lane_graph_error = ''
            self.get_logger().info(f'EV classifier: lanelet graph with {len(self.lane_graph.lanes)} lanelets')
        except Exception as exc:  # noqa: BLE001 - classifier unavailable -> distance rule
            self.lane_graph = None
            self.lane_graph_error = 'vector map unusable: '+str(exc)
            self.get_logger().error('EV classifier: '+self.lane_graph_error+'; distance rule for every station')
        self.corridor_route_id = None
        self.rebuild_corridor()

    def rebuild_corridor(self):
        if not self.ev_enabled:
            return
        from .route_geometry import RouteCorridor
        # The temporary shoulder route is a planner command. Classify V2X traffic
        # against the saved mission through its clear/set/return lifecycle.
        native = getattr(self, 'native', None)
        if (getattr(self, 'ev_pullover', False) and native is not None
                and native.policy.active and native.policy.mission is not None
                and self.ev.corridor is not None):
            return
        if self.lane_graph is None:
            self.ev.set_corridor(None, self.lane_graph_error)
            return
        if self.route is None or not self.route.segments:
            self.ev.set_corridor(None, 'awaiting mission route')
            self.corridor_route_id = None
            return
        if self.corridor_route_id == self.route_id:
            return
        ids = [s.preferred_primitive.id for s in self.route.segments]
        alternatives = [[p.id for p in s.primitives] for s in self.route.segments]
        try:
            corridor = RouteCorridor(self.lane_graph, ids, alternatives, self.p['relevance.lookback_m'],
                                     self.p['relevance.lookahead_m'])
            self.divided = {}
            for lid in ids:
                status, evidence = corridor.divided_status(lid, self.p['oncoming.max_undivided_gap_m'])
                self.divided[lid] = dict(status=status, **evidence)
            self.ev.set_corridor(corridor, 'ok')
            counts = {}
            for value in self.divided.values():
                counts[value['status']] = counts.get(value['status'], 0)+1
            self.get_logger().info(f'EV classifier: route corridor with {len(corridor.ids)} lanelets, '
                                   f'{corridor.route_length:.0f} m route; segments {counts}')
        except (ValueError, KeyError) as exc:
            self.ev.set_corridor(None, 'route corridor unavailable: '+str(exc))
            self.get_logger().error('EV classifier: route corridor unavailable: '+str(exc))
        self.corridor_route_id = self.route_id

    # -------------------------------------------------------------- SRM
    def ev_ingest(self, obs, x, y, alt_xy=None):
        """One adapter observation at map (x, y) into the coordinator."""
        accepted, reason = self.ev.ingest(
            obs, x, y, self.get_clock().now().nanoseconds/1e9, time.monotonic(),
            self.host_clock.get('synced', False), protected=(self.yield_station,), alt_xy=alt_xy)
        if accepted:
            self.input_stats.accept(obs.source, obs.arrival_time)
        else:
            self.input_stats.reject(obs.source, reason, obs.arrival_time)
            if obs.source == 'srm':
                self.parse_error = reason
        return accepted

    def on_bsm(self, msg):
        """BSM input (classifier only): adapter -> observation -> map XY -> fusion."""
        from .bsm_adapter import emergency_active, read_bsm
        utc = time.time()
        if not self.input_config.bsm_enabled:
            self.input_stats.ignore('bsm')
            return
        try:
            obs = read_bsm(msg.data, utc, tuple(self.p['monitored_station_ids']))
            counts, why = emergency_active(obs)
            if not counts:
                # Not an active emergency vehicle: no track, no yield.
                self.input_stats.ignore('bsm', why, obs.station_id, utc)
                return
            if self.projection is None or self.info is None:
                return
            x, y = self.projection.forward(obs.lat, obs.lon)
        except ValueError as exc:
            self.input_stats.reject('bsm', str(exc), utc)
            return
        self.ev_ingest(obs, x, y)

    def ev_release_block(self):
        """Reason an active yield must not be released by a timeout grant (the yield
        station's track is unreliable: source conflict), else None."""
        if not getattr(self, 'ev_enabled', False) or self.yield_station is None:
            return None
        st = self.ev.station(self.yield_station)
        return st.inputs.unreliable if st is not None else None

    # ------------------------------------------------------------- tick
    def ev_update(self, now):
        """Classify and arbitrate before observe(); points the legacy single-track
        fields (tracker, srm_receipt, last_srm) at the focus station."""
        self.rebuild_corridor()
        self.ev.rear_yield_enabled = bool(self.p.get('simulator.rear_yield.enabled', False)
                                          and self.simulation_attested())
        ego_xy, ego_speed = None, 0.
        if self.ego is not None and self.fresh(self.ego, self.ego_receipt, now):
            p, v = self.ego.pose.pose.position, self.ego.twist.twist.linear
            if all(math.isfinite(a) for a in (p.x, p.y, v.x, v.y)):
                ego_xy, ego_speed = (p.x, p.y), math.hypot(v.x, v.y)
        yield_active = self.yield_active_any()
        if not yield_active:
            self.yield_station = None
        suppressed = self.retrigger.station_id if self.retrigger.active else None
        decision = self.ev.step(now, time.monotonic(), ego_xy, ego_speed, yield_active,
                                self.yield_station, suppressed)
        for t, sid, old, new, why in self.ev.events:
            self.get_logger().info(f'EV station {sid}: {old} -> {new} ({why})')
        self.ev.events.clear()
        for t, text in self.ev.warnings:
            self.get_logger().warn(f'EV: {text}')
        self.ev.warnings.clear()
        for t, text, level in self.ev.mo_events:
            log_move_over_event(self.get_logger(), level, text)
        self.ev.mo_events.clear()
        # A re-merge after a split keeps the older track's key, and a yield handover after
        # an ambiguous id change moves the yield to a successor track: follow either.
        if self.yield_station is not None and self.ev.resolve(self.yield_station) != self.yield_station:
            self.get_logger().info(f'EV yield station {self.yield_station} now followed as '
                                   f'{self.ev.resolve(self.yield_station)} (re-merge or yield handover)')
            self.yield_station = self.ev.resolve(self.yield_station)
        if self.retrigger.active and self.retrigger.station_id is not None:
            self.retrigger.station_id = self.ev.resolve(self.retrigger.station_id)
        focus = decision.focus
        if not self.ev_available():
            # Fail-safe: the distance rule over the nearest live station.
            focus = self.nearest_station(now, ego_xy)
        if yield_active and self.yield_station is not None:
            focus = self.yield_station
        self.focus_station = focus
        st = self.ev.station(focus) if focus is not None else None
        self.tracker = st.tracker if st else self.empty_tracker
        self.srm_receipt = st.last_receipt if st else -math.inf
        self.last_srm = st.inputs.sources['srm'].last_obs if st else None
        self.ev_decision = decision
        self.update_odd_guard()

    def ev_available(self):
        return bool(self.ev_enabled and self.ev.corridor is not None and self.ev.ego_proj is not None)

    def nearest_station(self, now, ego_xy):
        best = None
        for sid, st in self.ev.stations.items():
            track = st.tracker.estimate(now)
            if track is None:
                continue
            d = math.hypot(track.x-ego_xy[0], track.y-ego_xy[1]) if ego_xy else 0.
            if best is None or d < best[0]:
                best = (d, sid)
        return best[1] if best else None

    def ev_apply(self, observation):
        """Set the classifier trigger/clear on the observation (after apply_srm_hold)."""
        if not self.ev_available() or not observation.valid:
            return observation
        d = self.ev_decision
        observation.trigger = bool(d.trigger) if not self.policy.active else None
        observation.clear = bool(d.clear) if self.policy.active else None
        if observation.suppressed and self.focus_station != self.retrigger.station_id:
            observation.suppressed = False
        return observation

    def note_yield_start(self):
        if self.ev_enabled:
            self.yield_station = self.focus_station
            st = self.ev.station(self.focus_station) if self.focus_station is not None else None
            self.yield_class = st.classifier.cls if st else None

    # ----------------------------------------------- right-biased stop (d)
    def right_bias_m(self):
        """Shift to the right edge inside the ego lane: half lane width - ego half
        width - margin, capped; 0 when the lane width is unknown."""
        lane = self.ev.ego_proj.lane_id if self.ev.ego_proj else None
        if lane is None or self.ego is None or self.lane_graph is None:
            return 0.
        p = self.ego.pose.pose.position
        return lane_right_bias(self.lane_graph.lanes.get(lane), p.x, p.y, self.p['oncoming.ego_half_width_m'],
                               self.p['oncoming.right_bias_margin_m'], self.p['oncoming.max_right_bias_m'])

    def shift_lead_entry(self):
        """An oncoming / wrong-way track whose meeting time is within
        ``oncoming.shift_lead_s`` of the trigger: start the right shift now, so it is
        complete before the slow-down (the side shift needs ~30 m at its planning
        speed, more than the stopping distance at 5 m/s)."""
        if not getattr(self, 'ev_enabled', False):
            return None
        lead = self.p['trigger_time_oncoming_s']+self.p['oncoming.shift_lead_s']
        for e in self.ev.entries:
            if e.suppressed or e.cls not in ('ONCOMING', 'WRONG_WAY'):
                continue
            st = self.ev.station(e.station)
            if e.cls == 'WRONG_WAY' or (math.isfinite(e.tau) and e.tau <= lead and st is not None
                                         and not st.settle.get('settling', True)):
                return e
        return None

    def move_over_output(self):
        d = getattr(self, 'ev_decision', None)
        return getattr(d, 'move_over', None) if d is not None else None

    def update_lateral_offset(self, allowed):
        """Publish a right shift while an oncoming / wrong-way yield is active, or the
        Move Over shift away from a scene (+ left); reset to 0 afterwards, only if this
        node published a shift. The oncoming right bias takes precedence."""
        if self.lateral_pub is None:
            return
        desired, kind = 0., None
        mo = self.move_over_output()
        if allowed and self.ev_available() and (
                (self.policy.active and self.yield_class in ('ONCOMING', 'WRONG_WAY'))
                or (not self.policy.active and self.shift_lead_entry() is not None)):
            kind = 'right_bias'
            desired = (self.lateral_offset if self.lateral_offset_owned and self.lateral_kind == kind
                       else -self.right_bias_m())
        elif allowed and self.ev_available() and mo is not None and abs(mo.shift_m) >= .05:
            kind = 'move_over'
            desired = round(mo.shift_m*20.)/20.
        if desired == self.lateral_offset or (desired == 0. and not self.lateral_offset_owned):
            return
        msg = self.lateral_msg(lateral_offset=float(desired))
        msg.stamp = self.get_clock().now().to_msg()
        self.lateral_pub.publish(msg)
        why = {'right_bias': '(right-biased yield)', 'move_over': '(move over: shift away from the scene)'}
        self.get_logger().info(f'lateral offset {desired:+.2f} m ' + (why[kind] if desired else '(reset)'))
        self.lateral_offset = desired
        self.lateral_offset_owned = desired != 0.
        self.lateral_kind = kind if desired else None

    def move_over_actions(self, allowed):
        """Option a: request the preferred lane LEFT (and RIGHT back after the pass)
        once per policy request; the lane change module checks safety."""
        if not getattr(self, 'move_over_enabled', False) or not self.ev_enabled:
            return
        self.ev.lane_change_ready = bool(self.lane_change_client is not None
                                         and self.lane_change_client.service_is_ready())
        mo = self.move_over_output()
        if mo is None or mo.lane_change is None or not allowed or self.lane_change_client is None:
            return
        lc = self.move_over_lc
        req = self.lane_change_srv.Request(lane_change_direction=(
            self.lane_change_srv.Request.LEFT if mo.lane_change == 'LEFT' else self.lane_change_srv.Request.RIGHT))
        future = self.lane_change_client.call_async(req)
        future.add_done_callback(lambda f: lc.update(result=(f.result().status.success, f.result().status.message)
                                                     if f.result() else (False, 'no response')))
        lc.update(state='requested', direction=mo.lane_change, since=time.monotonic(), result=None)
        self.get_logger().warn(f'move over: set_preferred_lane {mo.lane_change} requested')

    def move_over_release(self, now, context):
        """Operator release while Move Over holds for insufficient clearance:
        (handled, success, message)."""
        if not getattr(self, 'move_over_enabled', False) or not self.ev_enabled:
            return False, False, ''
        policy = self.ev.move_over
        if policy.state != 'HOLD_CLEARANCE':
            return False, False, ''
        ok, message = policy.operator_release(now, context)
        if ok:
            self.get_logger().warn(f'move over: OPERATOR allowed the pass ({context}); scene '
                                   f'{policy.last.scene}')
        return True, ok, message

    # ----------------------------------------------- multi-lane move right
    def lane_change_gate(self, observation, now):
        """Before an (a)/(d) yield starts on a multi-lane segment: ask for the
        rightmost lane first and delay the in-lane stop until the ego is there, the
        request fails or times out, or tau drops below the minimum."""
        lc = self.lane_change
        if self.lane_change_client is None or self.policy.active or not observation.trigger:
            if not self.policy.active and lc['state'] != 'idle' and not observation.trigger:
                lc.update(state='idle', station=None, since=None)
            return observation
        e = next((x for x in self.ev.entries if x.station == self.focus_station), None)
        lane = self.ev.ego_proj.lane_id if self.ev.ego_proj else None
        rights = self.lane_graph.lanes[lane].rights if lane in getattr(self.lane_graph, 'lanes', {}) else []
        plan = lane_change_plan(lc, e.cls if e else None, e.tau if e else 0., bool(rights), now,
                                self.p['multilane.min_tau_for_lane_change_s'],
                                self.p['multilane.lane_change_timeout_s'],
                                self.lane_change_client.service_is_ready())
        if plan == 'request' and not self.may(LANE_CHANGE):
            # Passive (or no lane-change grant): record the recommendation only. Nothing is
            # requested and the in-lane trigger is not delayed for a lane change that
            # will not happen.
            lc.update(state='recommended_not_executed', station=self.focus_station, since=now, result=None)
            return observation
        if plan == 'request':
            req = self.lane_change_srv.Request(lane_change_direction=self.lane_change_srv.Request.RIGHT)
            future = self.lane_change_client.call_async(req)
            future.add_done_callback(lambda f: lc.update(result=(f.result().status.success,
                                                                 f.result().status.message)
                                                         if f.result() else (False, 'no response')))
            lc.update(state='pending', station=self.focus_station, since=now, result=None)
            self.get_logger().warn('EV yield: moving to the rightmost lane first (set_preferred_lane RIGHT)')
        if plan in ('request', 'wait'):
            observation.trigger = False
            observation.reason = 'moving to the rightmost lane before the yield stop'
        elif plan in ('done', 'timeout', 'failed', 'tau_low'):
            if lc['state'] == 'pending':
                self.get_logger().info(f'EV yield: lane change {plan}; stopping in the current lane')
            lc.update(state=plan)
        return observation

    def ev_velocity_limit(self, allowed):
        """(limit, hard) from the classifier, or (None, False)."""
        if not (self.ev_enabled and allowed and self.ev_available() and self.ev_decision is not None):
            self.zero_limit_latched = False
            return None, False
        limit = self.ev_decision.velocity_limit
        if limit is None:
            self.zero_limit_latched = False
            return None, False
        # Floor to 0.25 m/s steps (conservative; avoids republishing every tick);
        # a published 0 stays 0 until the limit reaches 1 m/s (standstill_latch).
        value, self.zero_limit_latched = standstill_latch(
            math.floor(limit*4.)/4., getattr(self, 'zero_limit_latched', False))
        return value, bool(self.ev_decision.hard)

    def update_odd_guard(self):
        """WARN when the ego (or a yield) is on a segment classified divided/unknown."""
        lane = self.ev.ego_proj.lane_id if self.ev.ego_proj else None
        info = self.divided.get(lane)
        relevant = any(e.cls in ('ONCOMING', 'WRONG_WAY') for e in self.ev.entries)
        warning = None
        if info and info['status'] != 'undivided' and relevant:
            warning = (f'outside ODD: divided road (ego lanelet {lane}: {info["status"]}, '
                       f'{info.get("reason")}); undivided yield applied')
        if warning and warning != self.odd_warning:
            self.get_logger().warn(warning)
        self.odd_warning = warning

    def ev_status(self):
        if not self.ev_enabled:
            return dict(enabled=False)
        status = self.ev.status(time.monotonic())
        lane = self.ev.ego_proj.lane_id if self.ev.ego_proj else None
        status.update(ego_lateral_offset_m=(round(self.ev.ego_proj.d, 3) if self.ev.ego_proj else None),
                      lateral_offset_m=self.lateral_offset, lateral_kind=self.lateral_kind,
                      yield_class=self.yield_class, lane_change=dict(self.lane_change),
                      move_over_lane_change=dict(getattr(self, 'move_over_lc', {})))
        status.update(enabled=True, trigger_mode=self.p['trigger_mode'],
                      trigger_time_in_lane_s=self.p['trigger_time_in_lane_s'],
                      trigger_time_pullover_s=self.p['trigger_time_pullover_s'],
                      trigger_time_oncoming_s=self.p['trigger_time_oncoming_s'], oncoming_enabled=self.p['oncoming.enabled'],
                      crossing_enabled=self.p['crossing.enabled'],
                      srm_time_source=self.p['srm_time_source'], host_clock=self.host_clock,
                      yield_station=self.yield_station, lane_graph_error=self.lane_graph_error or None,
                      bsm_topic=self.p['bsm_topic'], input_stats=self.input_stats.status(),
                      zero_limit_latched=bool(getattr(self, 'zero_limit_latched', False)),
                      ego_segment=self.divided.get(lane, {}).get('status'), odd_warning=self.odd_warning)
        return status
