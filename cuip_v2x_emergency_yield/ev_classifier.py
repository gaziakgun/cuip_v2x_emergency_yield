"""Per-vehicle emergency-vehicle classification with hysteresis (pure; design doc section 2).

``track_facts`` turns one track estimate and the ego state into route-relative
facts using a ``RouteCorridor``; ``EvClassifier`` turns successive facts into a
class with band hysteresis and confirmation times.

Classes and the response they ask for (``RESPONSE``):

- BEHIND_APPROACHING (a): YIELD, time-triggered (tau = gap / v_a);
- BEHIND_NOT_CLOSING: MONITOR (yields only inside ``behind_close_yield_m``);
- AHEAD_MOVING (b): FOLLOW (never overtake; keep min_follow_distance_m);
- AHEAD_STOPPED (b'): HOLD_BEHIND (stopped at a light or in traffic);
- ON_SCENE (c): stopped ahead and confirmed on scene (``on_scene``: stationary for
  ``onscene_min_stationary_s``, 0 s with a BSM responseType stationary; not within
  ``onscene_min_junction_dist_m`` of a stop line, crosswalk or junction area; at the
  right lane edge or on a shoulder; same direction): MOVE_OVER with
  ``move_over.enabled`` (move_over.py), else HOLD_BEHIND;
- ONCOMING (d): YIELD on the meeting time (Phase 2) or the distance rule;
- WRONG_WAY (d, in the ego's own lane, heading toward it): YIELD immediately;
- CROSSING (e'): YIELD (stop before the junction entry; Phase 2) when the arrival
  windows at a junction conflict overlap;
- PASSED: opposite direction behind the ego, moving away: NONE;
- IRRELEVANT (e): NONE;
- UNKNOWN_AHEAD / UNKNOWN_BEHIND: no reliable velocity, in the corridor within
  ``unknown_hold_distance_m``: HOLD_BEHIND / distance-rule YIELD (conservative);
- UNKNOWN: no reliable velocity elsewhere: NONE.
"""
from dataclasses import dataclass, field
import math

YIELD, HOLD_BEHIND, FOLLOW, MONITOR, NONE = 'YIELD', 'HOLD_BEHIND', 'FOLLOW', 'MONITOR', 'NONE'
MOVE_OVER = 'MOVE_OVER'
PRIORITY = {YIELD: 5, HOLD_BEHIND: 4, MOVE_OVER: 3, FOLLOW: 2, MONITOR: 1, NONE: 0}
RESPONSE = dict(ACQUIRING=NONE, IRRELEVANT=NONE, PASSED=NONE, UNKNOWN=NONE,
                BEHIND_NOT_CLOSING=MONITOR, AHEAD_MOVING=FOLLOW,
                AHEAD_STOPPED=HOLD_BEHIND, ON_SCENE=HOLD_BEHIND, UNKNOWN_AHEAD=HOLD_BEHIND,
                BEHIND_APPROACHING=YIELD, ONCOMING=YIELD, WRONG_WAY=YIELD, CROSSING=YIELD,
                UNKNOWN_BEHIND=YIELD)


def response_of(cls, move_over=False):
    """The response of a class; ON_SCENE is MOVE_OVER with move_over.enabled."""
    return MOVE_OVER if move_over and cls == 'ON_SCENE' else RESPONSE[cls]


@dataclass(frozen=True)
class ClassifierConfig:
    corridor_half_width_m: float = 8.
    corridor_hysteresis_m: float = 2.
    max_time_to_conflict_s: float = 60.
    conflict_window_s: float = 10.
    conflict_radius_m: float = 2.
    max_conflict_horizon_m: float = 900.
    heading_tolerance_rad: float = .6
    heading_hysteresis_rad: float = .15
    # Heading is never derived from positions below this speed (measured heading,
    # else the last valid heading label).
    min_speed_for_heading_mps: float = 1.
    stationary_speed_mps: float = 1.
    moving_speed_mps: float = 2.
    beside_band_m: float = 5.
    escalate_confirm_s: float = .5
    relax_confirm_s: float = 2.
    unknown_confirm_s: float = 1.5
    # ON_SCENE (Phase 3, Move Over): all of these must hold (see EvClassifier._on_scene).
    onscene_speed_max_mps: float = .5
    onscene_min_stationary_s: float = 10.      # 0 s with a BSM responseType stationary
    onscene_min_junction_dist_m: float = 30.
    onscene_edge_band_m: float = .75           # centre within this of the right lane bound (or beyond)
    onscene_edge_hysteresis_m: float = .5      # kept ON_SCENE: band + this
    onscene_junction_hysteresis_m: float = 5.  # kept ON_SCENE: min distance - this
    min_closing_mps: float = .5
    closing_hysteresis_mps: float = .5
    unknown_hold_distance_m: float = 150.
    behind_close_yield_m: float = 50.
    wrong_way_lane_half_width_m: float = 1.6
    wrong_way_hysteresis_m: float = .6

    def __post_init__(self):
        for name, value in self.__dict__.items():
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
                raise ValueError(f'classifier parameter {name} must be finite and non-negative')
        if self.moving_speed_mps < self.stationary_speed_mps:
            raise ValueError('moving_speed_mps must not be below stationary_speed_mps')


@dataclass
class Facts:
    """Route-relative facts of one track at one time (see track_facts)."""
    valid: bool = False
    reason: str = ''
    reliable: bool = False          # velocity known (regression or reported)
    velocity_source: str = 'none'
    distance: float = math.inf      # Euclidean ego-ambulance distance
    s_rel: float = math.nan         # ambulance station - ego station (> 0 ahead)
    d_lat: float = math.nan         # lateral offset from the corridor centerline (+ left)
    lane_id: object = None
    ego_lane_id: object = None
    heading_rel: object = None      # ambulance heading - corridor tangent (rad), None: unknown
    speed: float = 0.               # |v|
    v_along: float = 0.             # velocity along the corridor tangent
    ego_speed: float = 0.
    crossing: object = None         # dict when a junction conflict was evaluated
    ego_s: float = math.nan
    # On-scene geometry (move_over.scene_facts) of a stationary track ahead, else None:
    # dict(junction_m, junction_kind, edge_m, shoulder, stationary_response, ...).
    scene: object = None


def _heading_from(track, min_speed):
    """(yaw or None, velocity (vx, vy) or None, source). Measured (message) speed and
    heading take priority; the position regression fills in what is not measured
    (heading only above ``min_speed``). Sources: measured | measured_speed+derived_heading
    | derived_speed+measured_heading | regression | none."""
    mspd = getattr(track, 'measured_speed', None)
    myaw = getattr(track, 'measured_yaw', None)
    dspd = track.speed if track.reliable else None
    dyaw = math.atan2(track.vy, track.vx) if track.reliable and track.speed >= min_speed else None
    if mspd is None and myaw is None and track.reported_vx is not None:
        # Legacy reported velocity without the measured split (tests / old callers).
        mspd, myaw = math.hypot(track.reported_vx, track.reported_vy), math.atan2(track.reported_vy, track.reported_vx)
        if mspd < 1e-9:
            myaw = None
    if mspd is not None or myaw is not None:
        speed = mspd if mspd is not None else dspd
        yaw = myaw if myaw is not None else dyaw
        source = ('measured' if mspd is not None and myaw is not None else
                  'measured_speed+derived_heading' if mspd is not None else 'derived_speed+measured_heading')
        if speed is None:
            return yaw, None, source
        if yaw is None:
            # Direction unknown: only a standstill is a usable velocity.
            return None, ((0., 0.) if speed < min_speed else None), source
        return yaw, (speed*math.cos(yaw), speed*math.sin(yaw)), source
    if track.reliable:
        return dyaw, (track.vx, track.vy), 'regression'
    return None, None, 'none'


def derived_only(track):
    """The same track with the measured kinematics removed (regression only)."""
    from dataclasses import replace
    return replace(track, reported_vx=None, reported_vy=None, measured_yaw=None, measured_speed=None)


def track_facts(corridor, track, ego_xy, ego_speed, config, ego_hint=None, track_hint=None,
                ego_proj=None):
    """Facts for one ``Track`` (emergency_tracker) against the ``RouteCorridor``."""
    f = Facts(ego_speed=float(ego_speed))
    if track is None:
        f.reason = 'no track'
        return f
    f.distance = math.hypot(track.x-ego_xy[0], track.y-ego_xy[1])
    yaw, velocity, source = _heading_from(track, config.min_speed_for_heading_mps)
    f.velocity_source = source
    f.reliable = velocity is not None
    if velocity is not None:
        f.speed = math.hypot(*velocity)
    ego = ego_proj or corridor.project(ego_xy[0], ego_xy[1], ego_hint, prefer_route=True)
    if ego is None:
        f.reason = 'ego not on the route corridor'
        return f
    f.ego_s, f.ego_lane_id = ego.s, ego.lane_id
    p = corridor.project(track.x, track.y, track_hint)
    if p is None:
        f.reason = 'no corridor projection'
        return f
    f.valid = True
    f.s_rel = p.s-ego.s
    f.d_lat = p.d
    f.lane_id = p.lane_id
    if velocity is not None:
        f.v_along = velocity[0]*math.cos(p.yaw)+velocity[1]*math.sin(p.yaw)
    if yaw is not None:
        f.heading_rel = math.remainder(yaw-p.yaw, 2*math.pi)
    f.reason = 'projected'
    return f


def crossing_facts(corridor, track, facts, config, ego_speed, entry_gap_m=1., stop_margin_m=10.):
    """Junction conflict of a moving track whose path leaves or crosses the corridor:
    dict(conflict_s, eta_ambulance_s, eta_ego_s, overlap, lane_id) or None."""
    if not facts.reliable or facts.speed < config.moving_speed_mps:
        return None
    yaw, velocity, _ = _heading_from(track, config.min_speed_for_heading_mps)
    if velocity is None:
        return None
    if yaw is None:
        yaw = math.atan2(velocity[1], velocity[0])
    horizon = min(config.max_conflict_horizon_m, facts.speed*config.max_time_to_conflict_s)
    paths, start = corridor.predicted_paths(track.x, track.y, yaw, horizon,
                                            heading_tolerance=config.heading_tolerance_rad)
    best = None
    for path in paths:
        hit = corridor.first_conflict(path, facts.ego_s, facts.ego_s+horizon+200.,
                                      radius=config.conflict_radius_m)
        if hit and (best is None or hit[0] < best[0]):
            best = hit
    if best is None:
        return dict(conflict_s=None, start_lane=start, overlap=False)
    path_distance, conflict_s, lane_id = best
    eta_a = path_distance/max(facts.speed, .1)
    ahead = conflict_s-facts.ego_s
    eta_e = ahead/ego_speed if ego_speed > .5 else math.inf
    overlap = bool(ahead > 0 and eta_a <= config.max_time_to_conflict_s
                   and abs(eta_a-eta_e) <= config.conflict_window_s)
    # Front-bumper stop stations: before the junction entry (stop line, crosswalk or
    # junction area) and the margin point before the conflict, never inside a
    # crosswalk or the junction area.
    target = corridor.stop_target(conflict_s, entry_gap_m, stop_margin_m)
    return dict(conflict_s=round(conflict_s, 1), conflict_ahead_m=round(ahead, 1),
                entry_s=round(target['entry_s'], 1) if target['entry_s'] is not None else None,
                entry_kind=target['entry_kind'], margin_s=round(target['margin_s'], 1),
                eta_ambulance_s=round(eta_a, 2), eta_ego_s=round(eta_e, 2) if math.isfinite(eta_e) else None,
                lane_id=lane_id, start_lane=start, overlap=overlap)


@dataclass
class TrackClass:
    cls: str = 'ACQUIRING'
    since: float = 0.
    candidate: str = ''
    candidate_since: object = None
    reason: str = ''
    history: list = field(default_factory=list)   # (time, old, new) transitions, bounded


class EvClassifier:
    """Hysteresis and confirmation for one track."""

    def __init__(self, config=ClassifierConfig(), move_over=False):
        self.c = config
        self.move_over = bool(move_over)
        self.state = TrackClass()
        self.in_corridor = None
        self.heading = None          # 'same' | 'opposite' | 'incompatible' | None
        self.moving = None
        self.side = None             # 'ahead' | 'behind'
        self.closing = None
        self.own_lane = None         # wrong-way lateral band
        self.stationary_since = None
        self.onscene_since = None    # speed below onscene_speed_max_mps since
        self.onscene = None          # last on-scene evaluation: dict(ok, reasons, ...)
        self.last_time = None
        self.transitions = 0

    # ------------------------------------------------------------ bands
    def _band_corridor(self, d):
        c = self.c
        if not math.isfinite(d):
            self.in_corridor = False
        elif abs(d) <= c.corridor_half_width_m:
            self.in_corridor = True
        elif abs(d) > c.corridor_half_width_m+c.corridor_hysteresis_m:
            self.in_corridor = False
        elif self.in_corridor is None:
            self.in_corridor = False
        return self.in_corridor

    def _band_heading(self, rel):
        c = self.c
        if rel is None:
            # No heading this tick (slow, no reported heading): keep the last label.
            return self.heading
        tol, out = c.heading_tolerance_rad, c.heading_tolerance_rad+c.heading_hysteresis_rad
        opposite = abs(abs(rel)-math.pi)
        if abs(rel) < tol:
            self.heading = 'same'
        elif opposite < tol:
            self.heading = 'opposite'
        elif self.heading == 'same' and abs(rel) < out or self.heading == 'opposite' and opposite < out:
            pass
        else:
            self.heading = 'incompatible'
        return self.heading

    def _band_speed(self, speed):
        if speed < self.c.stationary_speed_mps:
            self.moving = False
        elif speed > self.c.moving_speed_mps:
            self.moving = True
        elif self.moving is None:
            self.moving = speed >= (self.c.stationary_speed_mps+self.c.moving_speed_mps)/2
        return self.moving

    def _band_side(self, s_rel):
        if abs(s_rel) >= self.c.beside_band_m or self.side is None:
            self.side = 'ahead' if s_rel >= 0 else 'behind'
        return self.side

    def _band_closing(self, closing_speed):
        c = self.c
        if closing_speed > c.min_closing_mps:
            self.closing = True
        elif closing_speed < c.min_closing_mps-c.closing_hysteresis_mps or self.closing is None:
            self.closing = False
        return self.closing

    def _band_own_lane(self, d):
        c = self.c
        if abs(d) <= c.wrong_way_lane_half_width_m:
            self.own_lane = True
        elif abs(d) > c.wrong_way_lane_half_width_m+c.wrong_way_hysteresis_m or self.own_lane is None:
            self.own_lane = False
        return self.own_lane

    # --------------------------------------------------------- on scene
    def _on_scene(self, now, f, heading):
        """(ok, reason) for ON_SCENE (design doc section 14): stationary long enough,
        away from junctions, at the right edge or on a shoulder, same direction. An
        ON_SCENE track keeps the class with relaxed bands (hysteresis)."""
        c, sc = self.c, f.scene
        held = self.state.cls == 'ON_SCENE'
        if sc is None:
            self.onscene = dict(ok=False, reasons=['no scene geometry'])
            return False, 'stopped ahead; not confirmed on scene (no scene geometry)'
        fails = []
        need = 0. if sc.get('stationary_response') else c.onscene_min_stationary_s
        still = 0. if self.onscene_since is None else now-self.onscene_since
        if self.onscene_since is None or still < need:
            fails.append(f'stationary {still:.0f}/{need:g} s')
        jd = sc.get('junction_m')
        jmin = c.onscene_min_junction_dist_m-(c.onscene_junction_hysteresis_m if held else 0.)
        if jd is not None and math.isfinite(jd) and jd < jmin:
            fails.append(f'{sc.get("junction_kind") or "junction"} {jd:.0f} m away')
        edge = sc.get('edge_m')
        band = c.onscene_edge_band_m+(c.onscene_edge_hysteresis_m if held else 0.)
        if sc.get('shoulder') is None and not (edge is not None and edge <= band):
            fails.append('mid-lane' if edge is not None else 'lane edge unknown')
        if heading != 'same':
            fails.append('direction '+('unknown' if heading is None else heading))
        self.onscene = dict(ok=not fails, reasons=fails, stationary_s=round(still, 1), required_s=need)
        if fails:
            return False, 'stopped ahead; not confirmed on scene: '+', '.join(fails)
        where = f'shoulder {sc["shoulder"]}' if sc.get('shoulder') is not None else 'right edge'
        return True, (f'on scene: stationary {still:.0f} s'
                      + (' (BSM responseType stationary)' if sc.get('stationary_response') else '')
                      + f', {where}, junction ' + (f'{jd:.0f} m' if jd is not None and math.isfinite(jd) else 'none'))

    # -------------------------------------------------------- candidate
    def candidate(self, now, f):
        """Raw class from the banded facts (no confirmation time)."""
        if not f.valid:
            return 'IRRELEVANT', f.reason or 'not projected'
        corridor = self._band_corridor(f.d_lat)
        side = self._band_side(f.s_rel)
        if not f.reliable:
            self.stationary_since = self.onscene_since = None
            if corridor and abs(f.s_rel) <= self.c.unknown_hold_distance_m:
                return ('UNKNOWN_AHEAD' if side == 'ahead' else 'UNKNOWN_BEHIND'), 'no reliable velocity; conservative'
            return 'UNKNOWN', 'no reliable velocity'
        moving = self._band_speed(f.speed)
        heading = self._band_heading(f.heading_rel)
        if moving:
            self.stationary_since = None
        elif self.stationary_since is None:
            self.stationary_since = now
        limit = self.c.onscene_speed_max_mps if self.state.cls != 'ON_SCENE' else self.c.stationary_speed_mps
        if f.speed >= limit or moving:
            self.onscene_since = None
        elif self.onscene_since is None:
            self.onscene_since = now
        if f.crossing and f.crossing.get('overlap') and not (corridor and heading in ('same', 'opposite')):
            return 'CROSSING', 'arrival windows at a junction conflict overlap'
        if not corridor:
            return 'IRRELEVANT', 'outside the route corridor; no junction conflict'
        if not moving and heading != 'opposite':
            if side == 'behind':
                return 'BEHIND_NOT_CLOSING', 'stationary behind'
            ok, why = self._on_scene(now, f, heading)
            return ('ON_SCENE' if ok else 'AHEAD_STOPPED'), why
        if heading == 'same':
            if side == 'ahead':
                return 'AHEAD_MOVING', 'ahead, same direction'
            if self._band_closing(f.v_along-f.ego_speed):
                return 'BEHIND_APPROACHING', 'behind, same direction, closing'
            return 'BEHIND_NOT_CLOSING', 'behind, same direction, not closing'
        if heading == 'opposite':
            if side == 'behind':
                return 'PASSED', 'opposite direction behind the ego, moving away'
            if not moving:
                return 'AHEAD_STOPPED', 'stationary ahead (opposite heading)'
            if self._band_own_lane(f.d_lat):
                return 'WRONG_WAY', "in the ego's lane, heading toward the ego"
            return 'ONCOMING', 'ahead, opposite direction, closing'
        if heading is None:
            return ('AHEAD_STOPPED' if side == 'ahead' else 'BEHIND_NOT_CLOSING'), 'heading unknown'
        return 'IRRELEVANT', 'heading incompatible with the route; no junction conflict'

    def step(self, now, f):
        """Advance; returns the confirmed class."""
        if self.last_time is not None and now < self.last_time:
            self.state.candidate_since = None
        self.last_time = now
        cand, why = self.candidate(now, f)
        s = self.state
        s.reason = why
        if cand == s.cls:
            s.candidate, s.candidate_since = '', None
            return s.cls
        if cand != s.candidate:
            s.candidate, s.candidate_since = cand, now
        old, new = PRIORITY[response_of(s.cls, self.move_over)], PRIORITY[response_of(cand, self.move_over)]
        if s.cls == 'ACQUIRING':
            hold = self.c.escalate_confirm_s if new > 0 else 0.
        elif new > old:
            hold = self.c.escalate_confirm_s
        elif new < old:
            hold = self.c.relax_confirm_s
        else:
            hold = self.c.escalate_confirm_s
        if s.cls == 'AHEAD_STOPPED' and cand == 'ON_SCENE':
            # The on-scene conditions carry their own dwell and bands: confirm like a
            # class change, not with the relax time.
            hold = self.c.escalate_confirm_s
        if cand.startswith('UNKNOWN') and new > 0:
            hold = max(hold, self.c.unknown_confirm_s)
        if cand == 'WRONG_WAY':
            hold = min(hold, self.c.escalate_confirm_s)
        if now-s.candidate_since >= hold:
            s.history = (s.history+[(round(now, 2), s.cls, cand)])[-20:]
            s.cls, s.since = cand, now
            s.candidate, s.candidate_since = '', None
            self.transitions += 1
        return s.cls

    @property
    def cls(self):
        return self.state.cls

    @property
    def response(self):
        return response_of(self.state.cls, self.move_over)
