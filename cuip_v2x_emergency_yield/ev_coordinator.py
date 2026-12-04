"""Multi-vehicle emergency-vehicle coordination (no ROS imports; the node feeds it).

Input: ``EmergencyVehicleObservation`` only (ev_input.py; the BSM / SRM adapters
are the only code that reads raw messages). Per monitored station:
``input_fusion.StationInputs`` (per source an ``ev_time.StationClock`` for source
time, latency and skew, and an ``EmergencyTracker`` doing the velocity regression on
corrected sample times; the station tracker follows the selected source) and an
``EvClassifier``. Each tick ``step`` classifies every live track against the
``RouteCorridor``, evaluates its yield trigger and follow/hold limit, and
``response_arbiter.arbitrate`` returns the focus station and the response.

Without a corridor (no map/route yet, or the route left the map) the
coordinator reports ``available = False``; the node then keeps the distance
rule for every station (fail-safe: nothing is ignored).
"""
from collections import deque
from dataclasses import dataclass
import math

from .ev_time import TimeConfig, LatencyMonitor
from .input_fusion import InputConfig, StationInputs
from .ev_classifier import ClassifierConfig, EvClassifier, track_facts, crossing_facts, RESPONSE
from .follow_policy import FollowBand, FollowConfig
from .response_arbiter import Entry, TriggerConfig, arbitrate, crossing_stop, follow_for, yield_trigger

YIELD_STARTERS = ('BEHIND_APPROACHING', 'ONCOMING', 'WRONG_WAY', 'CROSSING')


def j2735_velocity(heading_deg, speed_mps):
    """Map-frame (ENU) velocity from J2735 heading (clockwise from north) and speed."""
    if heading_deg is None or speed_mps is None:
        return None
    yaw = math.radians(90.-heading_deg)
    return speed_mps*math.cos(yaw), speed_mps*math.sin(yaw)


@dataclass(frozen=True)
class SettleConfig:
    """A track may start a speed-dependent yield only once settled."""
    min_track_age_s: float = 1.
    min_track_samples: int = 5
    speed_std_max_mps: float = 1.5
    speed_spread_window_s: float = 1.

    def __post_init__(self):
        if type(self.min_track_samples) is not int or self.min_track_samples < 1:
            raise ValueError('min_track_samples must be a positive integer')
        for name in ('min_track_age_s', 'speed_std_max_mps', 'speed_spread_window_s'):
            value = getattr(self, name)
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
                raise ValueError(f'{name} must be finite and non-negative')


def settle_state(c, now, started, count, speeds):
    """(settled, detail) from the track age, sample count and the spread
    (population std) of the speed estimates over the last window."""
    age = None if started is None else now-started
    values = [v for t, v in speeds if now-t <= c.speed_spread_window_s]
    std = None
    if len(values) >= 3:
        mean = sum(values)/len(values)
        std = math.sqrt(sum((v-mean)**2 for v in values)/len(values))
    why = []
    if age is None or age < c.min_track_age_s:
        why.append('age')
    if count < c.min_track_samples:
        why.append('samples')
    if std is None or std > c.speed_std_max_mps:
        why.append('speed_spread')
    return not why, dict(settling=bool(why), waiting_for=why,
                         age_s=None if age is None else round(age, 2), samples=count,
                         speed_std_mps=None if std is None else round(std, 2))


@dataclass(frozen=True)
class CoordinatorConfig:
    max_tracks: int = 8
    srm_timeout_s: float = 1.
    max_extrapolation_s: float = 1.
    lost_forget_s: float = 10.
    crossing_period_s: float = .5
    # After a junction conflict the ambulance stays a conflict until it is this far
    # (lateral) from the route centreline: the predicted path no longer meets the
    # corridor once it is conflict_radius_m past the centreline, while its body is
    # still in the ego lane (sim 2026-12-03: limit dropped 16 m before the conflict).
    crossing_clear_m: float = 8.
    crossing_hold_max_s: float = 10.

    def __post_init__(self):
        if type(self.max_tracks) is not int or self.max_tracks < 1:
            raise ValueError('max_tracks must be a positive integer')
        for name in ('srm_timeout_s', 'max_extrapolation_s', 'lost_forget_s', 'crossing_period_s',
                     'crossing_clear_m', 'crossing_hold_max_s'):
            value = getattr(self, name)
            if not math.isfinite(value) or value < 0:
                raise ValueError(f'{name} must be finite and non-negative')


class Station:
    def __init__(self, sid, coordinator):
        c = coordinator
        self.id = sid
        self.inputs = StationInputs(c.input_config, c.c.srm_timeout_s, c.time_config, c.latency_all)
        self.tracker = self.inputs.tracker
        self.classifier = EvClassifier(c.cls_config)
        self.follow_band = FollowBand(c.follow_config)
        self.last_receipt = -math.inf       # monotonic, any source
        self.last_obs = None                # latest accepted observation, any source
        self.s_hint = None
        self.first_classified = None
        self.late_detection = None          # dict when the first trigger evaluation already fired
        self.crossing = None
        self.crossing_time = -math.inf
        self.last_conflict = None           # (conflict_s, now) of the last found junction conflict
        self.entry = None
        self.generation = None
        self.last_class = None
        self.triggered = False              # time-trigger hysteresis
        self.speeds = deque()               # (now, speed estimate) for the settle check
        self.settle = dict(settling=True, waiting_for=['age', 'samples', 'speed_spread'])


class EvCoordinator:
    def __init__(self, config=CoordinatorConfig(), time_config=TimeConfig(), cls_config=ClassifierConfig(),
                 trigger_config=TriggerConfig(), follow_config=FollowConfig(), settle_config=SettleConfig(),
                 input_config=InputConfig()):
        self.c = config
        self.input_config = input_config
        self.settle_config = settle_config
        self.latency_all = LatencyMonitor(time_config.latency_window_s)   # survives forgotten stations
        self.time_config, self.cls_config = time_config, cls_config
        self.trigger_config, self.follow_config = trigger_config, follow_config
        self.stations = {}
        self.corridor = None
        self.corridor_reason = 'awaiting map and route'
        self.ego_s = None
        self.ego_proj = None
        self.decision = None
        self.entries = []
        self.rejected = 0
        self.last_reject = ''
        self.rejected_by_source = {'bsm': 0, 'srm': 0}
        self.events = []        # class transitions for logging (drained by the node)

    # ------------------------------------------------------------- input
    def set_corridor(self, corridor, reason=''):
        self.corridor = corridor
        self.corridor_reason = reason or ('ok' if corridor else 'unavailable')
        self.ego_s = None
        for st in self.stations.values():
            st.s_hint = None

    def _reject(self, source, reason):
        self.rejected += 1
        self.rejected_by_source[source] = self.rejected_by_source.get(source, 0)+1
        self.last_reject = reason
        return False, reason

    def ingest(self, obs, x, y, ros_now, mono_now, host_synced, protected=()):
        """Add one observation at map position (x, y). Returns (accepted, reason)."""
        sid = obs.station_id
        if not self.input_config.enabled(obs.source):
            return self._reject(obs.source, f'station {sid}: input {obs.source} disabled')
        st = self.stations.get(sid)
        if st is None:
            if len(self.stations) >= self.c.max_tracks:
                evictable = [s for s in self.stations.values() if s.id not in protected]
                if not evictable:
                    return self._reject(obs.source, f'station {sid}: max_tracks reached')
                oldest = min(evictable, key=lambda s: s.last_receipt)
                del self.stations[oldest.id]
            st = self.stations[sid] = Station(sid, self)
        src = st.inputs.sources[obs.source]
        verdict = src.clock.update(obs.arrival_time, obs.source_timestamp, obs.msg_count, host_synced)
        if not verdict.accepted:
            return self._reject(obs.source, f'station {sid} {obs.source}: {verdict.reason}')
        src.tracker.shift(verdict.rebase_s)
        t = ros_now-verdict.correction_s
        if st.inputs.check_conflict(obs.source, t, x, y, mono_now, obs.arrival_time) == 'onset':
            self.events.append((ros_now, sid, 'inputs', 'position_conflict',
                                f'BSM/SRM positions {st.inputs.conflict["distance_m"]} m apart '
                                f'(> {self.input_config.position_conflict_m:g} m); kinematics from '
                                f'{st.inputs.active}'))
        src.tracker.update(t, x, y, j2735_velocity(obs.heading_deg, obs.speed_mps))
        src.latency = verdict.latency_s
        src.verdict = verdict
        src.last_receipt = mono_now
        src.last_obs = obs
        if obs.source == 'srm' and obs.intent is not None:
            st.inputs.intent, st.inputs.intent_time = obs.intent, obs.arrival_time
        before = st.inputs.active
        st.inputs.select(mono_now)
        if st.inputs.active != before and st.last_obs is not None:
            self.events.append((ros_now, sid, 'source '+before, 'source '+st.inputs.active,
                                'input source switch'))
        st.last_receipt = mono_now
        st.last_obs = obs
        return True, verdict.mode

    # -------------------------------------------------------------- step
    def step(self, now, mono, ego_xy, ego_speed, yield_active=False, yield_station=None, suppressed=None):
        """Classify all live tracks and arbitrate. ``suppressed``: station whose
        yield trigger is ignored (re-trigger suppression)."""
        for sid in [sid for sid, st in self.stations.items()
                    if mono-st.last_receipt > self.c.lost_forget_s and sid != yield_station]:
            del self.stations[sid]
        entries = []
        corridor = self.corridor
        self.ego_proj = None
        if corridor is not None and ego_xy is not None:
            self.ego_proj = corridor.project(ego_xy[0], ego_xy[1], self.ego_s, prefer_route=True)
            self.ego_s = self.ego_proj.s if self.ego_proj else None
        for sid, st in sorted(self.stations.items()):
            before = st.inputs.active
            st.inputs.select(mono)
            if st.inputs.active != before:
                self.events.append((now, sid, 'source '+before, 'source '+st.inputs.active,
                                    'input source switch'))
            # A validated constant latency is extrapolated too (capped as a whole).
            track = st.tracker.estimate(now, self.c.max_extrapolation_s, st.inputs.active_source.latency)
            if track is None or ego_xy is None:
                st.entry = None
                continue
            if st.generation != track.generation:
                st.generation = track.generation
                st.s_hint = None
                st.speeds.clear()
            if track.reliable:
                st.speeds.append((now, track.speed))
            while st.speeds and now-st.speeds[0][0] > self.settle_config.speed_spread_window_s:
                st.speeds.popleft()
            settled, st.settle = settle_state(self.settle_config, now, st.tracker.started,
                                              st.tracker.count, st.speeds)
            if corridor is None or self.ego_proj is None:
                continue
            f = track_facts(corridor, track, ego_xy, ego_speed, self.cls_config,
                            ego_proj=self.ego_proj, track_hint=st.s_hint)
            if f.valid:
                st.s_hint = self.ego_proj.s+f.s_rel
            if self._needs_crossing(st, f) and f.valid:
                if mono-st.crossing_time >= self.c.crossing_period_s:
                    st.crossing = crossing_facts(corridor, track, f, self.cls_config, ego_speed,
                                                 self.trigger_config.crossing_entry_gap_m,
                                                 self.trigger_config.crossing_stop_margin_m)
                    st.crossing_time = mono
                f.crossing = st.crossing
            else:
                st.crossing = None
            f.crossing = self._sticky_crossing(st, f, now)
            if f.crossing and math.isfinite(f.ego_s):
                extra = {k+'_ahead_m': round(f.crossing[k+'_s']-f.ego_s, 1) for k in ('entry', 'margin')
                         if f.crossing.get(k+'_s') is not None}
                if extra:
                    f.crossing = dict(f.crossing, **extra)
            cls = st.classifier.step(now, f)
            if cls != st.last_class:
                self.events.append((now, sid, st.last_class, cls, st.classifier.state.reason))
                st.last_class = cls
            trigger, tau, why = yield_trigger(cls, f, self.trigger_config, st.triggered, settled)
            st.triggered = bool(trigger)
            if cls == 'CROSSING' and self.trigger_config.crossing_enabled:
                trigger = False      # stop before the junction entry instead (velocity limit)
            e = Entry(sid, cls, f, trigger, tau, why, suppressed=(sid == suppressed))
            if cls in YIELD_STARTERS and st.first_classified is None:
                st.first_classified = now
                if trigger and cls != 'WRONG_WAY':
                    st.late_detection = dict(time=round(now, 2), cls=cls,
                                             tau_s=round(tau, 2) if math.isfinite(tau) else None,
                                             distance_m=round(f.distance, 1), reason=why)
            if RESPONSE[cls] in ('FOLLOW', 'HOLD_BEHIND') and f.s_rel > 0:
                if st.follow_band.step(f.s_rel):
                    e.follow = follow_for(e, self.follow_config, ego_speed)
            else:
                st.follow_band.active = False
            if cls in ('CROSSING', 'ONCOMING', 'WRONG_WAY') and self.trigger_config.crossing_enabled and \
                    (cls == 'CROSSING' or (f.crossing or {}).get('overlap')):
                # An oncoming vehicle whose predicted path turns across the route
                # ahead: also stop before that junction entry.
                e.stop_limit = crossing_stop(f, self.trigger_config)
            st.entry = e
            entries.append(e)
        self.entries = entries
        self.decision = arbitrate(entries, yield_active, yield_station, self.trigger_config)
        return self.decision

    def _needs_crossing(self, st, f):
        if not f.valid or not f.reliable or f.speed < self.cls_config.moving_speed_mps:
            return False
        off_corridor = abs(f.d_lat) > self.cls_config.corridor_half_width_m
        incompatible = f.heading_rel is not None and min(abs(f.heading_rel), abs(abs(f.heading_rel)-math.pi)) \
            > self.cls_config.heading_tolerance_rad
        turning = st.classifier.cls in ('ONCOMING', 'WRONG_WAY') and self.trigger_config.crossing_enabled
        return off_corridor or incompatible or turning or st.classifier.cls == 'CROSSING'

    def _sticky_crossing(self, st, f, now=None):
        """Once CROSSING, keep the conflict (overlap) until the ambulance has cleared
        the conflict: a stopped ego no longer overlaps in time, and releasing then
        would oscillate. When the predicted path no longer meets the corridor (the
        ambulance is past the centreline by conflict_radius_m) the last conflict is
        kept while the ambulance is within crossing_clear_m of the centreline, the ego
        has not reached the conflict and at most crossing_hold_max_s."""
        x = f.crossing
        if st.classifier.cls != 'CROSSING':
            st.last_conflict = None
            return x
        if x is not None and x.get('conflict_s') is not None:
            st.last_conflict = (x['conflict_s'], now, x.get('entry_s'), x.get('margin_s'), x.get('entry_kind'))
            if x.get('eta_ambulance_s', math.inf) <= self.cls_config.max_time_to_conflict_s and \
                    x.get('conflict_ahead_m', -1) > 0:
                return dict(x, overlap=True, sticky=True)
            return x
        if st.last_conflict is None or now is None or not f.valid or not math.isfinite(f.ego_s):
            return x
        conflict_s, since, entry_s, margin_s, kind = (tuple(st.last_conflict)+(None,)*3)[:5]
        ahead = conflict_s-f.ego_s
        if (abs(f.d_lat) < self.c.crossing_clear_m and ahead > 0
                and now-since <= self.c.crossing_hold_max_s):
            return dict(x or {}, conflict_s=conflict_s, conflict_ahead_m=round(ahead, 1), eta_ambulance_s=0.,
                        entry_s=entry_s, margin_s=margin_s, entry_kind=kind, overlap=True, sticky=True,
                        clearing=True)
        st.last_conflict = None
        return x

    # ------------------------------------------------------------ access
    def station(self, sid):
        return self.stations.get(sid)

    def status(self, mono, limit=8):
        tracks = []
        for sid, st in sorted(self.stations.items()):
            e = st.entry
            f = e.facts if e else None
            def r(v, n=2):
                return round(v, n) if isinstance(v, (int, float)) and math.isfinite(v) else None
            tracks.append(dict(
                station=sid, cls=st.classifier.cls, candidate=st.classifier.state.candidate or None,
                class_reason=st.classifier.state.reason, response=RESPONSE[st.classifier.cls],
                trigger=e.trigger if e else False, trigger_reason=e.trigger_reason if e else '',
                tau_s=r(e.tau) if e else None, suppressed=e.suppressed if e else False,
                distance_m=r(f.distance, 1) if f else None, s_rel_m=r(f.s_rel, 1) if f else None,
                d_lat_m=r(f.d_lat) if f else None, v_along_mps=r(f.v_along) if f else None,
                speed_mps=r(f.speed) if f else None,
                heading_rel_rad=r(f.heading_rel) if f and f.heading_rel is not None else None,
                velocity_source=f.velocity_source if f else None, lane_id=f.lane_id if f else None,
                crossing=f.crossing if f else None,
                follow_limit_mps=r(e.follow.limit) if e and e.follow else None,
                follow_hard=e.follow.hard if e and e.follow else None,
                stop_limit=e.stop_limit if e else None,
                late_detection=st.late_detection, time=st.inputs.active_source.clock.status(), settle=st.settle,
                srm_age_s=r(mono-st.last_receipt) if math.isfinite(st.last_receipt) else None,
                inputs=st.inputs.status(mono, f.velocity_source if f else None),
                class_changes=st.classifier.transitions, history=st.classifier.state.history[-6:]))
        d = self.decision
        return dict(available=self.corridor is not None, corridor_reason=self.corridor_reason,
                    latency_monitor=self.latency_all.stats(),
                    ego_s_m=round(self.ego_s, 1) if self.ego_s is not None else None,
                    ego_lane_id=self.ego_proj.lane_id if self.ego_proj else None,
                    focus_station=d.focus if d else None, trigger=d.trigger if d else False,
                    clear=d.clear if d else False, decision_reason=d.reason if d else '',
                    velocity_limit_mps=d.velocity_limit if d else None,
                    velocity_limit_source=d.limit_source if d else None, hard_limit=d.hard if d else False,
                    flags=d.flags if d else [], rejected_srm=self.rejected, last_rejected=self.last_reject,
                    rejected_by_source=dict(self.rejected_by_source),
                    input=dict(primary=self.input_config.primary, bsm_enabled=self.input_config.bsm_enabled,
                               srm_enabled=self.input_config.srm_enabled,
                               fallback_after_s=self.input_config.fallback_after_s,
                               position_conflict_m=self.input_config.position_conflict_m),
                    tracks=tracks[:limit])
