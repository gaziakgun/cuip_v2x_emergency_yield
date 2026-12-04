"""ROS glue of the emergency-vehicle classifier for EmergencyYieldNode (mixin).

Enabled by ``ev_classifier.enabled`` (default false: the node keeps the
single-station distance policy unchanged). In-lane mode only on this branch;
startup is refused together with native pull-over.

Inputs: /v2x/srm (all monitored stations), /map/vector_map (lanelet2 binary,
converted once), the mission route (corridor rebuilt on change), the ego
odometry. Outputs: the in-lane yield trigger/clear (Observation.trigger/clear),
the follow / hold-behind / junction-stop velocity limit (same single sender,
minimum of all), status ``ev_classifier``.
"""
import math
import threading
import time

from rcl_interfaces.msg import ParameterDescriptor, ParameterType

from .emergency_tracker import EmergencyTracker
from .ev_classifier import ClassifierConfig
from .ev_coordinator import CoordinatorConfig, EvCoordinator, SettleConfig
from .ev_time import TimeConfig, TIME_SOURCES, host_synced
from .follow_policy import FollowConfig
from .response_arbiter import TriggerConfig, TRIGGER_MODES

RELEVANCE_KEYS = ('corridor_half_width_m', 'corridor_hysteresis_m', 'max_time_to_conflict_s',
                  'conflict_window_s', 'conflict_radius_m', 'max_conflict_horizon_m')
HOST_CLOCK_CHECKS = ('auto', 'assume_synced', 'unsynced')


def ev_defaults():
    d = {'ev_classifier.enabled': False, 'max_tracks': 8, 'srm_time_source': 'auto',
         'host_clock_check': 'auto', 'host_max_clock_offset_s': .05, 'host_clock_period_s': 10.,
         'max_extrapolation_s': 1., 'lost_forget_s': 10.,
         'relevance.lookback_m': 1500., 'relevance.lookahead_m': 1500.,
         'trigger_mode': 'distance', 'trigger_time_in_lane_s': 15., 'trigger_time_pullover_s': 31., 'max_trigger_distance_m': 1500.,
         'oncoming.enabled': False, 'oncoming.trigger_time_s': 20., 'oncoming.max_undivided_gap_m': .5,
         'oncoming.right_bias_enabled': True, 'oncoming.right_bias_margin_m': .2,
         'oncoming.ego_half_width_m': 1.0, 'oncoming.max_right_bias_m': .8,
         'crossing.enabled': False, 'crossing.stop_margin_m': 10.,
         'multilane.enabled': False, 'multilane.lane_change_timeout_s': 12.,
         'multilane.min_tau_for_lane_change_s': 12.}
    t = TimeConfig()
    for key in ('max_srm_age_s', 'max_future_skew_s', 'max_clock_offset_s', 'max_latency_jitter_s',
                'clock_window_s', 'delay_window_s', 'latency_window_s'):
        d[key] = getattr(t, key)
    for key, value in SettleConfig().__dict__.items():
        d[key] = value
    for key, value in ClassifierConfig().__dict__.items():
        d[('relevance.' if key in RELEVANCE_KEYS else 'classify.')+key] = float(value)
    for key, value in FollowConfig().__dict__.items():
        d['follow.'+key] = float(value)
    return d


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
        for key in ('trigger_time_in_lane_s', 'trigger_time_pullover_s'):
            if not isinstance(self.p[key], (int, float)) or not 0. < float(self.p[key]) < 600.:
                raise ValueError(f'{key} must be in (0, 600) s')
        if self.p['host_clock_check'] not in HOST_CLOCK_CHECKS:
            raise ValueError(f'host_clock_check must be one of {HOST_CLOCK_CHECKS}')
        if not self.ev_enabled:
            return
        if self.p['native_pull_over.enabled']:
            raise ValueError('ev_classifier.enabled supports the in-lane yield only on this branch; '
                             'disable native_pull_over.enabled')
        p = self.p
        self.ev_trigger_config = TriggerConfig(
            # In-lane yield only on this branch: trigger_time_pullover_s is declared for the
            # pull-over mode and unused until that branch is rebased.
            trigger_mode=p['trigger_mode'], trigger_time_s=float(p['trigger_time_in_lane_s']),
            max_trigger_distance_m=float(p['max_trigger_distance_m']),
            yield_trigger_distance_m=float(p['yield_trigger_distance_m']),
            yield_release_distance_m=float(p['yield_release_distance_m']),
            behind_close_yield_m=float(p['classify.behind_close_yield_m']),
            oncoming_enabled=bool(p['oncoming.enabled']),
            oncoming_trigger_time_s=float(p['oncoming.trigger_time_s']),
            crossing_enabled=bool(p['crossing.enabled']),
            crossing_stop_margin_m=float(p['crossing.stop_margin_m']),
            crossing_comfort_decel_mps2=float(p['follow.comfort_decel_mps2']),
            crossing_max_decel_mps2=float(p['follow.max_decel_mps2']))
        self.ev = EvCoordinator(
            CoordinatorConfig(max_tracks=int(p['max_tracks']), srm_timeout_s=float(p['srm_timeout_s']),
                              max_extrapolation_s=float(p['max_extrapolation_s']),
                              lost_forget_s=float(p['lost_forget_s'])),
            TimeConfig(source=p['srm_time_source'], **{k: float(p[k]) for k in (
                'max_srm_age_s', 'max_future_skew_s', 'max_clock_offset_s', 'max_latency_jitter_s',
                'clock_window_s', 'delay_window_s', 'latency_window_s')}),
            ClassifierConfig(**{k: float(p[('relevance.' if k in RELEVANCE_KEYS else 'classify.')+k])
                                for k in ClassifierConfig.__dataclass_fields__}),
            self.ev_trigger_config,
            FollowConfig(**{k: float(p['follow.'+k]) for k in FollowConfig.__dataclass_fields__}),
            SettleConfig(min_track_age_s=float(p['min_track_age_s']), min_track_samples=int(p['min_track_samples']),
                         speed_std_max_mps=float(p['speed_std_max_mps']),
                         speed_spread_window_s=float(p['speed_spread_window_s'])))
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
    def ev_ingest(self, srm, x, y):
        accepted, reason = self.ev.ingest(
            srm, x, y, self.get_clock().now().nanoseconds/1e9, time.time(), time.monotonic(),
            self.host_clock.get('synced', False), protected=(self.yield_station,))
        if not accepted:
            self.parse_error = reason
        return accepted

    # ------------------------------------------------------------- tick
    def ev_update(self, now):
        """Classify and arbitrate before observe(); points the legacy single-track
        fields (tracker, srm_receipt, last_srm) at the focus station."""
        self.rebuild_corridor()
        ego_xy, ego_speed = None, 0.
        if self.ego is not None and self.fresh(self.ego, self.ego_receipt, now):
            p, v = self.ego.pose.pose.position, self.ego.twist.twist.linear
            if all(math.isfinite(a) for a in (p.x, p.y, v.x, v.y)):
                ego_xy, ego_speed = (p.x, p.y), math.hypot(v.x, v.y)
        if not self.policy.active:
            self.yield_station = None
        suppressed = self.retrigger.station_id if self.retrigger.active else None
        decision = self.ev.step(now, time.monotonic(), ego_xy, ego_speed, self.policy.active,
                                self.yield_station, suppressed)
        for t, sid, old, new, why in self.ev.events:
            self.get_logger().info(f'EV station {sid}: {old} -> {new} ({why})')
        self.ev.events.clear()
        focus = decision.focus
        if not self.ev_available():
            # Fail-safe: the distance rule over the nearest live station.
            focus = self.nearest_station(now, ego_xy)
        if self.policy.active and self.yield_station is not None:
            focus = self.yield_station
        self.focus_station = focus
        st = self.ev.station(focus) if focus is not None else None
        self.tracker = st.tracker if st else self.empty_tracker
        self.srm_receipt = st.last_receipt if st else -math.inf
        self.last_srm = st.last_srm if st else None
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

    def ev_velocity_limit(self, allowed):
        """(limit, hard) from the classifier, or (None, False)."""
        if not (self.ev_enabled and allowed and self.ev_available() and self.ev_decision is not None):
            return None, False
        limit = self.ev_decision.velocity_limit
        if limit is None:
            return None, False
        # Floor to 0.25 m/s steps (conservative; avoids republishing every tick).
        return math.floor(limit*4.)/4., bool(self.ev_decision.hard)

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
        status.update(enabled=True, trigger_mode=self.p['trigger_mode'],
                      trigger_time_in_lane_s=self.p['trigger_time_in_lane_s'],
                      trigger_time_pullover_s=self.p['trigger_time_pullover_s'], oncoming_enabled=self.p['oncoming.enabled'],
                      crossing_enabled=self.p['crossing.enabled'],
                      srm_time_source=self.p['srm_time_source'], host_clock=self.host_clock,
                      yield_station=self.yield_station, lane_graph_error=self.lane_graph_error or None,
                      ego_segment=self.divided.get(lane, {}).get('status'), odd_warning=self.odd_warning)
        return status
