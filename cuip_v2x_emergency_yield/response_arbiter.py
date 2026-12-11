"""Yield triggers and arbitration across tracked emergency vehicles (pure).

Per track, ``yield_trigger`` decides whether its class asks the in-lane yield to
start now:

- ``trigger_mode: distance``: today's rule, Euclidean distance <=
  ``yield_trigger_distance_m``, but only for yield classes (irrelevant vehicles
  are ignored);
- ``trigger_mode: time``:
  - BEHIND_APPROACHING (a): tau = gap / v_a <= ``trigger_time_s`` (gap along the
    route, v_a the ambulance speed along it) and gap <= ``max_trigger_distance_m``;
    the distance rule still applies as a backstop;
  - ONCOMING (d): with ``oncoming.enabled`` tau = gap / (v_a + v_e) <=
    ``oncoming.trigger_time_s``; otherwise the distance rule;
  - WRONG_WAY: immediately; CROSSING with ``crossing.enabled``: a velocity limit
    that stops ``crossing.stop_margin_m`` before the conflict (crossing_stop), not
    the in-lane stop; otherwise the distance rule; UNKNOWN_BEHIND:
    distance rule; BEHIND_NOT_CLOSING: only inside ``behind_close_yield_m``.

``arbitrate`` picks the focus track and the response: YIELD > HOLD_BEHIND >
FOLLOW > MONITOR > NONE. Follow/hold limits of all tracks combine by minimum.
A yield in progress keeps its station as focus; it may release only when no
track asks for a yield and the focus track is no longer a yield class and is
beyond ``yield_release_distance_m``.
"""
from dataclasses import dataclass, field
import math

from .ev_classifier import PRIORITY, RESPONSE, YIELD, HOLD_BEHIND, FOLLOW, response_of
from .follow_policy import follow_limit, stop_limit_behind

TRIGGER_MODES = ('distance', 'time')


@dataclass(frozen=True)
class TriggerConfig:
    trigger_mode: str = 'distance'
    trigger_time_s: float = 31.
    max_trigger_distance_m: float = 1500.
    yield_trigger_distance_m: float = 100.
    yield_release_distance_m: float = 150.
    behind_close_yield_m: float = 50.
    oncoming_enabled: bool = False
    oncoming_trigger_time_s: float = 15.
    trigger_hysteresis_s: float = 2.
    crossing_enabled: bool = False
    crossing_stop_margin_m: float = 10.
    crossing_comfort_decel_mps2: float = 1.
    crossing_response_time_s: float = 1.5
    crossing_max_decel_mps2: float = 2.5
    crossing_front_offset_m: float = 4.049     # base_link to front bumper
    crossing_entry_gap_m: float = 1.           # front bumper this far before the junction entry

    def __post_init__(self):
        if self.trigger_mode not in TRIGGER_MODES:
            raise ValueError(f'trigger_mode must be one of {TRIGGER_MODES}')
        for name, value in self.__dict__.items():
            if name in ('trigger_mode', 'oncoming_enabled', 'crossing_enabled'):
                continue
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
                raise ValueError(f'{name} must be finite and non-negative')


@dataclass
class Entry:
    station: int
    cls: str
    facts: object
    trigger: bool = False
    tau: float = math.inf
    trigger_reason: str = ''
    follow: object = None          # FollowLimit or None
    stop_limit: object = None      # (limit, hard, reason) for a stop before a junction entry
    suppressed: bool = False
    unreliable: object = None      # reason (source conflict): never released while set
    unconfirmed: object = None     # e.g. 'SRM-only after split': still triggers, marked
    sources: object = None         # source conflict: dict(used=label, distances={label: m})
    flags: list = field(default_factory=list)
    move_over: bool = False        # move_over.enabled: ON_SCENE answers MOVE_OVER
    settled: bool = True           # shared speed-estimate gate for per-yield mode choice
    sample_time: object = None     # accepted fused tracker sample, not the policy tick
    coasting: bool = False
    rear_yield_request: bool = False  # simulator policy only; class/motion stay measured

    @property
    def response(self):
        return YIELD if self.rear_yield_request else response_of(self.cls, self.move_over)


def _distance_rule(f, c):
    return bool(f.valid or math.isfinite(f.distance)) and f.distance <= c.yield_trigger_distance_m


def crossing_stop(f, c):
    """Velocity limit for a full stop before a junction conflict: at the junction
    entry when one is mapped (``target`` stop_line / crosswalk / junction_area), else
    ``crossing_stop_margin_m`` before the conflict (front bumper):
    dict(limit, hard, feasible, stop_distance_m (base_link), target, ...).

    ``feasible`` is judged against the conflict point itself: an ego that is late
    for the margin point but can still stop before the conflict at
    ``crossing_max_decel_mps2`` keeps braking (limit toward 0, hard); only an ego
    that cannot stop before the conflict at all proceeds (sim 2026-12-03: the limit
    was dropped 13 m before an occupied conflict). A standing ego always holds."""
    x = f.crossing or {}
    ahead = x.get('conflict_ahead_m')
    if ahead is None:
        return None
    # Stop targets are front-bumper stations (entry_ahead_m, margin_ahead_m from the
    # corridor: crossing.entry_gap_m before the stop line / crosswalk / junction area,
    # or crossing.stop_margin_m before the conflict, never inside a crosswalk or the
    # junction area). Prefer the junction entry while the ego is still before it.
    front = c.crossing_front_offset_m
    margin = x.get('margin_ahead_m')
    stop = (ahead-c.crossing_stop_margin_m if margin is None else margin)-front
    target = 'conflict_margin'
    entry = x.get('entry_ahead_m')
    if entry is not None and entry-front > -.5:
        stop, target = max(0., entry-front), x.get('entry_kind') or 'junction_entry'

    v = max(0., f.ego_speed)
    # Largest speed that still stops within ``stop`` after a response time
    # (v*t_r + v^2/2a <= stop): the planner lags a falling limit (sim 2026-12-04: the
    # ego was 1-2 m/s above the plain sqrt(2 a d) profile and crossed the margin point
    # at 4.5 m/s).
    a, tr = c.crossing_comfort_decel_mps2, c.crossing_response_time_s
    limit = -a*tr+math.sqrt((a*tr)**2+2*a*max(0., stop))
    need = 0. if v < .3 else v*v/(2*stop) if stop > .1 else math.inf            # to the margin point
    need_conflict = 0. if v < .3 else v*v/(2*ahead) if ahead > .1 else math.inf  # to the conflict
    return dict(limit=0. if limit < .5 else limit, hard=need > c.crossing_comfort_decel_mps2,
                feasible=need_conflict <= c.crossing_max_decel_mps2, stop_distance_m=round(stop, 1), target=target,
                required_decel_mps2=round(need, 2) if math.isfinite(need) else None,
                conflict_decel_mps2=round(need_conflict, 2) if math.isfinite(need_conflict) else None)


def rear_yield_candidate(cls, f, config):
    """Moving, reliable, same-direction rear EV; never invent closing motion.

    Emergency activity and station filtering have already run at input ingestion.
    This predicate changes response eligibility, not the motion classifier.
    """
    return bool(cls in ('BEHIND_APPROACHING', 'BEHIND_NOT_CLOSING')
                and f.valid and f.reliable
                and all(isinstance(v, (int, float)) and math.isfinite(v)
                        for v in (f.s_rel, f.speed, f.v_along, f.heading_rel))
                and f.s_rel < -config.beside_band_m
                and f.speed > config.stationary_speed_mps and f.v_along > 0.
                and abs(f.heading_rel) <= config.heading_tolerance_rad)


def yield_trigger(cls, f, c, was_triggered=False, settled=True, rear_yield=False):
    """(trigger, tau, reason) for one track. ``was_triggered``: a time trigger,
    once met, holds until tau exceeds the threshold by ``trigger_hysteresis_s``
    (tau estimates jitter with the velocity estimate). ``settled`` False: the
    speed estimate is not settled yet, so the speed-dependent triggers (tau,
    oncoming meeting time) cannot start a yield; the distance backstop and the
    wrong-way yield are not gated, and an active trigger is not withdrawn."""
    speed_ok = settled or was_triggered
    hold = c.trigger_hysteresis_s if was_triggered else 0.
    if RESPONSE.get(cls) != YIELD and cls != 'BEHIND_NOT_CLOSING':
        return False, math.inf, ''
    distance = _distance_rule(f, c)
    if cls == 'BEHIND_NOT_CLOSING' and not rear_yield:
        gap = -f.s_rel
        close = f.valid and 0 <= gap <= c.behind_close_yield_m
        return close, math.inf, (f'behind within {c.behind_close_yield_m:g} m' if close else '')
    if cls == 'WRONG_WAY':
        # Immediate in either trigger mode and regardless of oncoming.enabled.
        return True, 0., "wrong-way overtake in the ego's lane"
    if c.trigger_mode == 'distance' or cls == 'UNKNOWN_BEHIND':
        return distance, math.inf, ('inside the yield radius' if distance else 'outside the yield radius')
    if cls == 'BEHIND_APPROACHING' or rear_yield:
        gap = -f.s_rel
        tau = gap/f.v_along if f.v_along > .1 else math.inf
        timed = tau <= c.trigger_time_s+hold and gap <= c.max_trigger_distance_m
        if timed and not speed_ok:
            return distance, tau, ('inside the yield radius (backstop)' if distance
                                   else f'tau {tau:.1f} s; speed estimate settling')
        reason = (f'tau {tau:.1f} s <= {c.trigger_time_s:g} s' if timed else
                  'inside the yield radius (backstop)' if distance else f'tau {tau:.1f} s')
        return timed or distance, tau, reason
    if cls == 'ONCOMING':
        if not c.oncoming_enabled:
            return distance, math.inf, ('inside the yield radius (oncoming.enabled false)' if distance
                                        else 'oncoming.enabled false; distance rule')
        closing = -f.v_along+max(0., f.ego_speed)
        tau = f.s_rel/closing if closing > .1 else math.inf
        timed = tau <= c.oncoming_trigger_time_s+hold and f.s_rel <= c.max_trigger_distance_m
        if timed and not speed_ok:
            return distance, tau, ('inside the yield radius' if distance
                                   else f'meeting in {tau:.1f} s; speed estimate settling')
        return timed or distance, tau, (f'meeting in {tau:.1f} s <= {c.oncoming_trigger_time_s:g} s'
                                        if timed else 'inside the yield radius' if distance
                                        else f'meeting in {tau:.1f} s')
    if cls == 'CROSSING':
        x = f.crossing or {}
        if not c.crossing_enabled:
            return distance, math.inf, ('inside the yield radius (crossing.enabled false)' if distance
                                        else 'crossing.enabled false; distance rule')
        eta = x.get('eta_ambulance_s', math.inf)
        return bool(x.get('overlap')), eta, 'arrival windows at the junction overlap; stop before the entry'
    return distance, math.inf, 'distance rule'


@dataclass
class Decision:
    focus: object = None
    trigger: bool = False
    clear: bool = False
    velocity_limit: object = None
    hard: bool = False
    limit_source: object = None
    limit_station: object = None   # station whose follow/hold/junction limit is the minimum
    reason: str = 'no tracked emergency vehicle'
    flags: list = field(default_factory=list)
    move_over: object = None       # move_over.MoveOverOutput (Phase 3) or None


FOCUS_HYSTERESIS_S = 1.     # keep the previous asking focus unless another is this much more urgent


def arbitrate(entries, yield_active, yield_station, config, prev_focus=None):
    """Decision over all entries (one per tracked station). ``prev_focus``: the
    previous decision's focus; while it still asks for a yield it stays the focus unless
    another station's tau is more than ``FOCUS_HYSTERESIS_S`` smaller (two vehicles
    with nearly equal tau must not alternate: the yield confirmation follows the focus)."""
    d = Decision()
    by_station = {e.station: e for e in entries}
    asking = [e for e in entries if e.trigger and not e.suppressed]
    # Velocity limit: minimum over follow/hold limits and junction stops.
    for e in entries:
        candidates = []
        if e.follow is not None and e.response in (FOLLOW, HOLD_BEHIND):
            candidates.append((e.follow.limit, e.follow.hard, f'{e.cls.lower()} station {e.station}'))
        if e.stop_limit is not None and e.stop_limit.get('feasible'):
            candidates.append((e.stop_limit['limit'], e.stop_limit['hard'],
                               f'stop before the junction, station {e.station}'))
        for limit, hard, source in candidates:
            if d.velocity_limit is None or limit < d.velocity_limit:
                d.velocity_limit, d.hard, d.limit_source, d.limit_station = limit, hard, source, e.station
        if e.stop_limit is not None and not e.stop_limit.get('feasible'):
            d.flags.append(f'station {e.station}: cannot stop before the junction at max deceleration; proceeding')
    if yield_active:
        focus = by_station.get(yield_station)
        d.focus = yield_station
        others = [e for e in asking if e.station != yield_station]
        if focus is None:
            d.reason = 'yield station not tracked'
            d.clear = False
        elif focus.unreliable:
            # Source conflict: never release; hold until it resolves or the operator releases.
            d.clear = False
            d.reason = f'{focus.unreliable}: holding the yield until it resolves or the operator releases'
            d.flags.append(f'station {yield_station}: source conflict, release blocked')
        else:
            relevant = focus.trigger or focus.response == YIELD
            far = focus.facts.distance > config.yield_release_distance_m
            d.clear = bool(not relevant and far and not others)
            d.reason = (f'other station(s) {sorted(e.station for e in others)} ask for a yield' if others else
                        f'{focus.cls}; ' + ('beyond the release distance' if far else 'inside the release distance'))
        d.trigger = True
        return d
    if asking:
        best = min(asking, key=lambda e: (e.tau, e.facts.distance))
        prev = next((e for e in asking if e.station == prev_focus), None)
        if prev is not None and not prev.tau-best.tau > FOCUS_HYSTERESIS_S:
            best = prev
        d.focus, d.trigger = best.station, True
        d.reason = f'{best.cls} station {best.station}: {best.trigger_reason}'
        return d
    if entries:
        best = max(entries, key=lambda e: (PRIORITY[e.response], -e.facts.distance))
        d.focus = best.station
        d.reason = f'{best.cls} station {best.station}' + (f': {best.trigger_reason}' if best.trigger_reason else '')
    return d


STOPPED_CLASSES = ('AHEAD_STOPPED', 'ON_SCENE')    # ON_SCENE holds here only with Move Over off


def follow_for(entry, follow_config, ego_speed, length_m=None):
    """FollowLimit for a FOLLOW/HOLD_BEHIND entry: a stopped vehicle is queued behind
    (``stop_limit_behind``, 20 m from its rear edge; ``length_m`` from the BSM size
    field); a moving one is followed at ``min_follow_distance_m``; an unknown one
    (UNKNOWN_AHEAD) is held at ``min_follow_distance_m`` (v_a 0)."""
    f = entry.facts
    if entry.cls in STOPPED_CLASSES:
        return stop_limit_behind(f.s_rel, length_m, ego_speed, follow_config)
    v_a = f.v_along if entry.cls == 'AHEAD_MOVING' else 0.
    return follow_limit(f.s_rel, v_a, ego_speed, follow_config)
