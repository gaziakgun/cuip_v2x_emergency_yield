"""Per-yield mode selection for the emergency-vehicle classifier: native pull-over
onto a shoulder, or the in-lane stop (pure; no ROS imports). Design doc section 15.

A yield uses the pull-over only if all of these hold:

- ``pullover.enabled``;
- the yield vehicle's class is BEHIND_APPROACHING (ONCOMING too, only with
  ``pullover.oncoming_enabled``, default false);
- an eligible shoulder (shoulder screening: line-type boundary rule, relaxed
  turn_direction rule, intersection clearance, ...) starts within
  ``pull_over.max_shoulder_distance_m`` along the route, and is not where an
  ON_SCENE / Move Over vehicle is (``pullover.scene_clearance_m`` around every
  scene vehicle and every track of its ambiguous cluster);
- tau <= ``trigger_time_pullover_s``, while there is still time to complete it:
  the screening's required time (approach at the approach speed, slowing down,
  the maneuver and its ``safety_margin_s``) is at most the time until the
  ambulance is within the native critical distance (50 m).

The default-off ``simulator.rear_yield.enabled`` policy also admits a moving,
reliable, same-direction BEHIND_NOT_CLOSING request when simulator-attested.
Its class and measured relative motion stay unchanged. The same shoulder and
native safety checks apply; rejection uses the ordinary in-lane stop within the
pull-over request window. No convergence, passage or resume check is bypassed.

Otherwise the yield waits for ``trigger_time_in_lane_s`` and stops in its lane.
Before the lateral move (native EVALUATING / REQUESTING_PULL_OVER) the same
checks run every cycle with the remaining approach; when one fails the
pull-over falls back to the in-lane stop (native FALLBACK_STOP, never ERROR).
"""
from dataclasses import dataclass
import math

PULL_OVER, IN_LANE = 'PULL_OVER', 'IN_LANE'
PULLOVER_CLASSES = ('BEHIND_APPROACHING',)
SCENE_CLASSES = ('ON_SCENE',)


def classifier_motion(entry):
    """Translate a fused classifier entry to the motion fields the native
    shoulder preflight needs. No SRM adapter or legacy SRM tracker is consulted."""
    if entry is None:
        return dict(reliable=False, converging=False, distance_m=None, longitudinal_m=None,
                    closing_speed_mps=None, conflict_time_s=None, approaching_from_behind=False,
                    approaching_from_ahead=False)
    f = entry.facts
    gap = abs(f.s_rel) if math.isfinite(f.s_rel) else f.distance
    closing = f.v_along-f.ego_speed
    behind = entry.cls == 'BEHIND_APPROACHING' and f.s_rel < 0 and closing > 0.
    ahead = entry.cls == 'ONCOMING' and f.s_rel > 0 and closing < 0.
    converging = bool(f.valid and f.reliable and (behind or ahead))
    rate = abs(closing)
    conflict = gap/max(rate, .1) if math.isfinite(gap) and converging else None
    return dict(reliable=bool(f.valid and f.reliable), converging=converging, distance_m=f.distance,
                longitudinal_m=f.s_rel, closing_speed_mps=closing, conflict_time_s=conflict,
                approaching_from_behind=behind, approaching_from_ahead=ahead,
                ambulance_speed_mps=f.v_along, ego_speed_mps=f.ego_speed, source='EmergencyVehicleObservation')
# Native states before the lateral move: an abort there is a clean in-lane fallback.
BEFORE_LATERAL_MOVE = ('EVALUATING', 'REQUESTING_PULL_OVER')
# Native heartbeat phases (heartbeat.py).
PULLING_OVER_STATES = ('EVALUATING', 'REQUESTING_PULL_OVER', 'PULLING_OVER')
ON_SHOULDER_STATES = ('WAITING_FOR_AMBULANCE', 'REQUESTING_RETURN', 'AWAITING_RESUME_CONFIRMATION',
                      'RESTORING_MISSION')
RETURNING_STATES = ('RETURNING', 'ENGAGING')


@dataclass(frozen=True)
class PulloverConfig:
    enabled: bool = False
    oncoming_enabled: bool = False
    trigger_time_s: float = 75.          # trigger_time_pullover_s (same default as ev_node)
    max_shoulder_distance_m: float = 100.
    critical_distance_m: float = 50.     # native_pull_over.critical_distance_m
    scene_clearance_m: float = 30.
    approach_speed_mps: float = 3.       # pull_over.approach_speed_mps (0: current speed)
    maneuver_length_m: float = 20.       # Goal Planner approximate_pull_over_distance
    maneuver_speed_mps: float = 3.       # Goal Planner pull_over_velocity
    goal_search_forward_m: float = 40.  # reserve the native planner's forward refinement window
    safety_margin_s: float = 5.
    deceleration_mps2: float = 1.
    experimental_predicted_timing: bool = False

    def __post_init__(self):
        for k, v in self.__dict__.items():
            if k in ('enabled', 'oncoming_enabled', 'experimental_predicted_timing'):
                continue
            if not isinstance(v, (int, float)) or not math.isfinite(v) or v < 0:
                raise ValueError(f'pullover {k} must be finite and non-negative')
        if self.trigger_time_s <= 0 or self.maneuver_speed_mps <= 0 or self.deceleration_mps2 <= 0:
            raise ValueError('trigger_time_pullover_s and the maneuver speed must be positive')


@dataclass
class ModeDecision:
    mode: str = IN_LANE
    reason: str = 'no yield vehicle'
    text: str = ''
    ready: bool = False              # PULL_OVER: request it now
    station: object = None
    shoulder_id: object = None
    shoulder_ahead_m: object = None
    required_s: object = None        # time the pull-over needs (screening estimate, incl. margin)
    available_s: object = None       # time until the ambulance is within the critical distance
    excluded: tuple = ()             # shoulders rejected near a scene vehicle
    predicted_available_s: object = None
    conservative_available_s: object = None

    def as_dict(self):
        r = lambda v: round(v, 2) if isinstance(v, float) and math.isfinite(v) else v
        return dict(mode=self.mode, reason=self.reason, text=self.text, ready=self.ready, station=self.station,
                    shoulder_id=self.shoulder_id, shoulder_ahead_m=r(self.shoulder_ahead_m),
                    required_s=r(self.required_s), available_s=r(self.available_s),
                    excluded_shoulders=list(self.excluded),
                    predicted_available_s=r(self.predicted_available_s),
                    conservative_available_s=r(self.conservative_available_s))


def _in_lane(reason, station=None, **kw):
    return ModeDecision(IN_LANE, reason, f'IN-LANE: {reason}', False, station, **kw)


def time_to_critical(entry, critical_m):
    """Seconds until the yield vehicle is within ``critical_m`` of the ego at the
    conservative closing speed along the route (assume the ego is stopped for a vehicle
    behind); inf when not closing, None when unknown."""
    f = entry.facts
    gap = abs(f.s_rel) if math.isfinite(f.s_rel) else f.distance
    if not math.isfinite(gap):
        return None
    if entry.cls == 'ONCOMING':
        closing = max(0., -f.v_along)+max(0., f.ego_speed)
    else:
        # The ego may still be moving during approach, but it must stop before the
        # critical distance; using ambulance speed alone is conservative for that
        # stopping case and matches the classifier's tau = gap / ambulance speed.
        closing = max(0., f.v_along)
    if closing <= 1e-6:
        return math.inf
    return max(0., gap-critical_m)/closing



def predicted_time_to_critical(entry, critical_m, deceleration_mps2):
    """Diagnostic prediction with immediate constant ego deceleration."""
    f = entry.facts
    a = deceleration_mps2
    ve = f.v_along
    vh = max(0., f.ego_speed)

    if not all(math.isfinite(v) for v in
               (f.s_rel, ve, f.ego_speed, critical_m, a)):
        return None

    if f.s_rel >= 0 or ve <= 0 or a <= 0 or critical_m < 0:
        return None

    g = max(0., -f.s_rel-critical_m)
    if g == 0:
        return 0.

    ts = vh/a
    ds = vh**2/(2*a)

    if g <= ve*ts-ds:
        dv = ve-vh
        root = math.sqrt(dv**2+2*a*g)
        return 2*g/(root+dv) if dv >= 0 else (root-dv)/a

    return (g+ds)/ve



def decision_time_to_critical(entry, config):
    """Select the timing model for simulation experiments."""
    conservative = time_to_critical(
        entry, config.critical_distance_m)

    station = getattr(entry, 'station', None)

    if not config.experimental_predicted_timing:
        return conservative

    # Reserved synthetic station IDs only.
    if not isinstance(station, int):
        return conservative

    if not 4026531840 <= station <= 4294967295:
        return conservative

    if entry.cls not in (
        'BEHIND_APPROACHING', 'BEHIND_NOT_CLOSING'
    ):
        return conservative

    predicted = predicted_time_to_critical(
        entry,
        config.critical_distance_m,
        config.deceleration_mps2
    )

    if predicted is None or not math.isfinite(predicted):
        return conservative

    return predicted


def scene_points(entries, positions, cluster_of, alternatives=None):
    """(x, y) of every ON_SCENE / Move Over vehicle and of the tracks of its ambiguous
    cluster (the same scene may be reported by several tracks)."""
    out = []
    for e in entries:
        if e.cls in SCENE_CLASSES or getattr(e, 'response', None) == 'MOVE_OVER':
            for sid in set(cluster_of(e.station)) | {e.station}:
                points = [positions.get(sid)] + list((alternatives or {}).get(sid, ()))
                for xy in points:
                    if xy is not None and all(math.isfinite(v) for v in xy):
                        out.append((sid, xy))
    return out


def shoulder_near_scene(candidate, scenes, clearance_m, polygon=None):
    """Station of a scene vehicle that is on this shoulder or within ``clearance_m``
    of its requested target, else None."""
    target = candidate.get('target') or {}
    tx, ty = target.get('x'), target.get('y')
    for sid, (x, y) in scenes:
        if tx is not None and math.hypot(x-tx, y-ty) <= clearance_m:
            return sid
        if polygon:
            if _inside(polygon, x, y):
                return sid
            for (ax, ay), (bx, by) in zip(polygon, polygon[1:]+polygon[:1]):
                dx, dy = bx-ax, by-ay
                t = max(0., min(1., ((x-ax)*dx+(y-ay)*dy)/max(dx*dx+dy*dy, 1e-12)))
                if math.hypot(x-ax-t*dx, y-ay-t*dy) <= clearance_m:
                    return sid
    return None


def _inside(polygon, x, y):
    inside = False
    for (x1, y1), (x2, y2) in zip(polygon, polygon[1:]+polygon[:1]):
        if (y1 > y) != (y2 > y) and x < (x2-x1)*(y-y1)/(y2-y1)+x1:
            inside = not inside
    return inside


def eligible_shoulders(c, candidates, scenes, polygons=None):
    """(eligible ranked candidates, excluded [(shoulder, scene station)])."""
    kept, excluded = [], []
    for cand in candidates:
        start = cand.get('usable_start_route_distance_m', cand.get('route_distance_m'))
        if start is None or not math.isfinite(start) or start > c.max_shoulder_distance_m:
            continue
        sid = shoulder_near_scene(cand, scenes, c.scene_clearance_m, (polygons or {}).get(cand.get('lanelet_id')))
        if sid is not None:
            excluded.append((cand.get('lanelet_id'), sid))
            continue
        kept.append(cand)
    kept.sort(key=lambda c: (c.get('usable_start_route_distance_m', c.get('route_distance_m')),
                             c.get('route_distance_m', math.inf), c.get('lanelet_id', 0)))
    return kept, excluded


def select(c, entry, candidates, scenes=(), polygons=None, screening_reason=''):
    """Mode for the yield vehicle ``entry`` (arbiter Entry) given the screened,
    accepted shoulder candidates (ranked by route distance)."""
    if not c.enabled:
        return _in_lane('pull-over disabled')
    if entry is None:
        return _in_lane('no yield vehicle')
    station = entry.station
    if getattr(entry, 'suppressed', False):
        return _in_lane('yield re-trigger suppressed', station)
    if getattr(entry, 'unreliable', None):
        return _in_lane(f'yield observation unreliable: {entry.unreliable}', station)
    facts = getattr(entry, 'facts', None)
    if facts is None or not facts.valid or not facts.reliable:
        return _in_lane('yield motion is not reliable', station)
    allowed = PULLOVER_CLASSES+(('ONCOMING',) if c.oncoming_enabled else ())
    if entry.cls not in allowed and not getattr(entry, 'rear_yield_request', False):
        return _in_lane(f'class {entry.cls}' + (' (pullover.oncoming_enabled false)'
                                                if entry.cls == 'ONCOMING' else ''), station)
    if getattr(entry, 'coasting', False):
        return _in_lane('yield observation coasting', station)
    if not getattr(entry, 'settled', True):
        return _in_lane('yield speed estimate still settling', station)
    kept, excluded = eligible_shoulders(c, candidates, scenes, polygons)
    ex = tuple(f'{a} (scene vehicle {b})' for a, b in excluded)
    if not kept:
        if excluded:
            return _in_lane(f'shoulder {excluded[0][0]} excluded: on-scene vehicle {excluded[0][1]} '
                            f'within {c.scene_clearance_m:g} m', station, excluded=ex)
        why = f'no eligible shoulder within {c.max_shoulder_distance_m:g} m'
        return _in_lane(why, station, excluded=ex)
    cand = kept[0]
    ahead = cand.get('usable_start_route_distance_m', cand.get('route_distance_m'))
    required = cand.get('estimated_required_time_s')
    if required is not None and math.isfinite(required):
        speed = c.approach_speed_mps if c.approach_speed_mps > 0 else max(facts.ego_speed, c.maneuver_speed_mps)
        required += c.goal_search_forward_m/max(speed, .1)
    available = decision_time_to_critical(entry, c)
    common = dict(station=station, shoulder_id=cand.get('lanelet_id'), shoulder_ahead_m=ahead,
                  required_s=required, available_s=available,
                  conservative_available_s=time_to_critical(
                      entry, c.critical_distance_m),
                  predicted_available_s=predicted_time_to_critical(
                      entry, c.critical_distance_m, c.deceleration_mps2),
                  excluded=ex)
    if available is None or required is None or not math.isfinite(required):
        return _in_lane('pull-over timing unknown', **common)
    tau = entry.tau
    text = f'PULL OVER: shoulder {cand.get("lanelet_id")}, {ahead:.0f} m ahead'
    if not (math.isfinite(tau) and tau <= c.trigger_time_s):
        return ModeDecision(PULL_OVER, f'planned; waiting for tau <= {c.trigger_time_s:g} s', text, False, **common)
    if required > available:
        return _in_lane(f'pull-over cannot complete: needs {required:.0f} s, ambulance within '
                        f'{c.critical_distance_m:g} m in {available:.0f} s', **common)
    return ModeDecision(PULL_OVER, f'tau {tau:.1f} s <= {c.trigger_time_s:g} s; '
                        f'needs {required:.0f} s of {available:.0f} s', text, True, **common)


def remaining_time(c, goal_arc_m, ego_speed):
    """Conservative remaining approach, braking, maneuver and safety reserve."""
    v = c.approach_speed_mps if c.approach_speed_mps > 0 else max(ego_speed, c.maneuver_speed_mps)
    arc = goal_arc_m if goal_arc_m is not None and math.isfinite(goal_arc_m) else None
    if arc is None:
        return None
    return (max(0., arc)/max(v, .1)+max(0., ego_speed)/c.deceleration_mps2
            + c.maneuver_length_m/c.maneuver_speed_mps + c.safety_margin_s)


def abort_reason(c, entry, shoulder_id, scenes, polygons, goal_arc_m, ego_speed, candidate=None):
    """Reason to abandon a pull-over not yet in its lateral move, else ''."""
    if entry is None:
        return ''        # the yield vehicle is coasting / lost: the native checks decide
    if getattr(entry, 'unreliable', None):
        return f'yield observation unreliable: {entry.unreliable}'
    allowed = PULLOVER_CLASSES+(('ONCOMING',) if c.oncoming_enabled else ())
    if entry.cls not in allowed and not getattr(entry, 'rear_yield_request', False):
        return f'yield vehicle is now {entry.cls}'
    if candidate is not None:
        sid = shoulder_near_scene(candidate, scenes, c.scene_clearance_m, (polygons or {}).get(shoulder_id))
        if sid is not None:
            return f'on-scene vehicle {sid} at shoulder {shoulder_id}'
    need = remaining_time(c, goal_arc_m, ego_speed)
    available = decision_time_to_critical(entry, c)
    if need is not None and available is not None and need > available:
        return (f'pull-over can no longer complete: needs {need:.0f} s, ambulance within '
                f'{c.critical_distance_m:g} m in {available:.0f} s')
    return ''


def heartbeat_phase(native_state):
    """Heartbeat mode name for a native pull-over state (None: not a pull-over phase)."""
    if native_state in PULLING_OVER_STATES:
        return 'pulling_over'
    if native_state in ON_SHOULDER_STATES:
        return 'on_shoulder'
    if native_state in RETURNING_STATES:
        return 'returning'
    return None
