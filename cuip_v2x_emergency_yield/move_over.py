"""Move Over for an emergency vehicle on scene ahead (Phase 3, case c; pure).

Design doc section 14, EV_CLASSIFIER.md "Move Over". The classifier labels a stopped
vehicle ahead ON_SCENE only when it is confirmed on scene (ev_classifier._on_scene);
``scene_facts`` supplies the geometry for that check. ``MoveOverPolicy`` then plans
the pass of the whole SCENE (on-scene vehicles within ``scene_cluster_gap_m`` of each
other along the route):

- **approach**: from max(``slowdown_min_m``, the distance to reach the pass speed at
  ``comfort_decel_mps2`` + ``slowdown_margin_m``) before the scene's rear edge the
  velocity limit falls along a fixed profile to ``pass_speed`` =
  min(``pass_speed_mps``, lane speed limit - ``speed_reduction_mps``), reached
  ``reach_before_m`` before the scene;
- **pass options**, in this order:
  a) a lane change away (``set_preferred_lane`` LEFT) to a same-direction lane not
     adjacent to the scene, when one exists (Autoware's lane change module checks
     safety); after a timeout the in-lane shift;
  b) an in-lane shift away from the scene (side_shift lateral offset, capped by the
     lane: half width - ego half width - ``shift_margin_m``, at most ``max_shift_m``),
     started with the slow-down, then the pass at the pass speed;
  c) predicted clearance below ``min_clearance_m``: stop ``stop_behind_m`` behind the
     scene ("HOLD BEHIND: insufficient clearance", operator notified). An operator
     release lets the ego pass at the pass speed with the maximum shift;
- clearance = scene vehicle near edge to the shifted ego near edge, minus
  ``sigma_k`` * the position uncertainty (BSM accuracy, else ``default_sigma_m``);
  the narrowest vehicle decides. Sizes from the BSM size field, else the defaults;
- **resume**: once the ego's rear is ``clearance_after_m`` past the scene's front edge:
  shift back to 0, the limit ramps up at ``resume_accel_mps2`` and is then removed;
- **edge cases**: a scene vehicle that starts moving during the approach ends the
  Move Over (the classifier's follow rule applies); while the ego is alongside the ego
  stops at once (limit 0, hard) and lets it pull out; after the pass the normal rules
  apply. Hold behind has no timeout.

Encroaching into the opposite lane is not implemented (``encroach_opposite`` must stay
false).
"""
from dataclasses import dataclass, field
import math

CANDIDATE_CLASSES = ('ON_SCENE', 'AHEAD_STOPPED')
IDLE, APPROACH, HOLD, PASSING, STOP_ALONGSIDE, RESUME = (
    'IDLE', 'APPROACH', 'HOLD_CLEARANCE', 'PASSING', 'STOP_ALONGSIDE', 'RESUME')
ACTIVE_STATES = (APPROACH, HOLD, PASSING, STOP_ALONGSIDE, RESUME)


@dataclass(frozen=True)
class MoveOverConfig:
    enabled: bool = False
    slowdown_min_m: float = 250.
    slowdown_margin_m: float = 30.
    pass_speed_mps: float = 4.5
    speed_reduction_mps: float = 9.
    min_pass_speed_mps: float = 1.5     # floor when speed limit - reduction is lower
    reach_before_m: float = 10.         # pass speed reached this far before the scene (ego front)
    stop_behind_m: float = 15.
    min_clearance_m: float = 1.
    clearance_hysteresis_m: float = .2
    max_shift_m: float = .5
    shift_margin_m: float = .1
    ego_half_width_m: float = 1.01
    base_link_to_front_m: float = 4.049
    base_link_to_rear_m: float = 1.13
    clearance_after_m: float = 20.
    scene_cluster_gap_m: float = 30.
    default_width_m: float = 2.4
    default_length_m: float = 7.
    default_sigma_m: float = 1.         # position uncertainty without a BSM accuracy
    sigma_k: float = 1.
    comfort_decel_mps2: float = 1.
    max_decel_mps2: float = 2.5
    response_time_s: float = 1.5
    resume_accel_mps2: float = .5
    restart_speed_mps: float = 1.       # a scene vehicle at or above this has started moving
    hold_still_speed_mps: float = .5    # clearance hold decided only while every scene vehicle is below this
    pull_out_clear_m: float = 5.
    lane_change_enabled: bool = True
    lane_change_timeout_s: float = 12.
    encroach_opposite: bool = False     # not implemented: must stay false

    def __post_init__(self):
        for name, value in self.__dict__.items():
            if isinstance(value, bool):
                continue
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
                raise ValueError(f'move_over.{name} must be finite and non-negative')
        if self.encroach_opposite:
            raise ValueError('move_over.encroach_opposite is not implemented; it must be false')
        if self.comfort_decel_mps2 <= 0 or self.max_decel_mps2 < self.comfort_decel_mps2:
            raise ValueError('move_over decelerations must satisfy 0 < comfort <= max')
        if self.pass_speed_mps <= 0 or self.min_pass_speed_mps <= 0:
            raise ValueError('move_over pass speeds must be > 0')


# ------------------------------------------------------------------ geometry
def scene_facts(corridor, x, y, s_hint=None, bsm_obs=None, bsm_fresh=False):
    """On-scene geometry of a vehicle at (x, y) (pure; corridor: RouteCorridor):
    dict(s, d (+ left, ego-lane frame), lane_id, right_d, edge_m (centre to the right
    lane bound, + inside the lane), shoulder (lanelet id or None), junction_m,
    junction_kind, speed_limit, width_m, length_m, sigma_m, size_source, sigma_source,
    stationary_response) or None without a route frame."""
    rf = corridor.route_frame(x, y, s_hint)
    if rf is None:
        return None
    jd, jk = corridor.junction_distance(rf['s'])
    acc = getattr(bsm_obs, 'accuracy', None) if bsm_obs is not None else None
    width = getattr(bsm_obs, 'vehicle_width_m', None) if bsm_obs is not None else None
    length = getattr(bsm_obs, 'vehicle_length_m', None) if bsm_obs is not None else None
    return dict(
        s=rf['s'], d=rf['d'], lane_id=rf['lane_id'], right_d=rf['right_d'], left_d=rf['left_d'],
        edge_m=(rf['d']-rf['right_d']) if rf['right_d'] is not None else None,
        shoulder=corridor.graph.shoulder_at(x, y) if hasattr(corridor.graph, 'shoulder_at') else None,
        junction_m=jd, junction_kind=jk, speed_limit=rf['speed_limit'],
        width_m=width, length_m=length, sigma_m=acc['semi_major_m'] if acc else None,
        size_source='bsm' if width or length else 'default', sigma_source='bsm accuracy' if acc else 'default',
        stationary_response=bool(bsm_fresh and getattr(bsm_obs, 'response_type', None) == 'stationary'))


@dataclass
class Member:
    """One scene vehicle this tick (route stations / ego-lane lateral offsets)."""
    station: object
    cls: str
    s: float
    d: float
    speed: float
    width: float
    length: float
    sigma: float
    size_source: str = 'default'
    sigma_source: str = 'default'
    speed_limit: object = None

    @property
    def rear(self):
        return self.s-self.length/2

    @property
    def front(self):
        return self.s+self.length/2

    @property
    def right(self):
        return self.d <= 0.


def member_from(station, cls, speed, facts, config):
    """Member from scene_facts (``facts``) with the size / sigma defaults."""
    c = config
    return Member(station, cls, facts['s'], facts['d'], float(speed),
                  facts.get('width_m') or c.default_width_m, facts.get('length_m') or c.default_length_m,
                  facts['sigma_m'] if facts.get('sigma_m') is not None else c.default_sigma_m,
                  facts.get('size_source', 'default'), facts.get('sigma_source', 'default'),
                  facts.get('speed_limit'))


def clearance(m, shift, config):
    """Lateral clearance (m) between scene vehicle ``m`` and the ego shifted by
    ``shift`` (+ left) from its lane centre, minus sigma_k * sigma."""
    c = config
    if m.right:
        gap = (shift-c.ego_half_width_m)-(m.d+m.width/2)
    else:
        gap = (m.d-m.width/2)-(shift+c.ego_half_width_m)
    return gap-c.sigma_k*m.sigma


def clusters(members, gap_m):
    """Members grouped along the route: consecutive vehicles whose edges are within
    ``gap_m`` form one scene. Sorted by rear edge."""
    out = []
    for m in sorted(members, key=lambda m: m.rear):
        if out and m.rear-max(x.front for x in out[-1]) <= gap_m:
            out[-1].append(m)
        else:
            out.append([m])
    return out


def pass_speed(config, speed_limit):
    """min(pass_speed_mps, speed limit - speed_reduction_mps), floored at min_pass_speed_mps."""
    c = config
    v = c.pass_speed_mps
    if speed_limit is not None and math.isfinite(speed_limit) and speed_limit > 0:
        v = min(v, speed_limit-c.speed_reduction_mps)
    return max(c.min_pass_speed_mps, v)


def slowdown_start(config, ego_speed, v_pass):
    """Gap (ego front to scene rear) at which the slow-down starts."""
    c = config
    need = max(0., ego_speed*ego_speed-v_pass*v_pass)/(2*c.comfort_decel_mps2)
    return max(c.slowdown_min_m, need+c.slowdown_margin_m+c.reach_before_m)


def stop_limit(config, gap_to_stop):
    """Velocity limit that stops ``gap_to_stop`` ahead after a response time (as the
    junction stop: v*t_r + v^2/2a <= d); 0 below 0.5 m/s."""
    a, tr = config.comfort_decel_mps2, config.response_time_s
    v = -a*tr+math.sqrt((a*tr)**2+2*a*max(0., gap_to_stop))
    return 0. if v < .5 else v


@dataclass
class EgoState:
    s: float
    speed: float
    lane_id: object = None
    d: object = None                # ego lateral offset from the route lane centre (+ left)
    right_d: object = None          # ego lane bounds (ego-lane frame), right_d < 0
    left_d: object = None
    speed_limit: object = None
    left_lane: object = None        # same-direction left neighbour lanelet id, None: none
    lane_change_ready: bool = False  # preferred-lane service available

    @property
    def front(self):
        return self.s

    def shift_cap(self, config):
        """Largest left shift inside the lane (>= 0)."""
        if self.left_d is None:
            return 0.
        return max(0., min(config.max_shift_m, self.left_d-config.ego_half_width_m-config.shift_margin_m))


@dataclass
class MoveOverOutput:
    state: str = IDLE
    limit: object = None
    hard: bool = False
    shift_m: float = 0.
    lane_change: object = None       # 'LEFT' | 'RIGHT' request this tick, else None
    text: str = ''
    station: object = None           # lead scene station (factor anchor)
    scene: object = None             # status dict
    unconfirmed: object = None       # text for a stopped vehicle ahead not confirmed on scene
    events: list = field(default_factory=list)   # (level 'info'|'warn', text)


class MoveOverPolicy:
    def __init__(self, config=MoveOverConfig()):
        self.c = config
        self.state = IDLE
        self.since = None
        self.members = {}            # station -> last Member of the latched scene
        self.option = None           # 'shift' | 'lane_change'
        self.shift = 0.
        self.operator_pass = None    # dict(time, note) after an operator release
        self.profile = None          # (v0, gap0, a) slow-down profile latched at entry
        self.v_pass = None
        self.lc_since = None
        self.lc_done = False
        self.resume_since = None
        self.resume_target = None
        self.passed = set()          # stations passed while stationary (no close-behind yield)
        self.stats = {}
        self.last = MoveOverOutput()

    # --------------------------------------------------------------- helpers
    def _to(self, state, now, out, why, level='info'):
        if state != self.state:
            out.events.append((level, f'move over {self.state} -> {state}: {why}'))
            self.state, self.since = state, now

    def _reset(self):
        self.members, self.option, self.shift, self.operator_pass = {}, None, 0., None
        self.profile, self.v_pass, self.lc_since, self.lc_done = None, None, None, False
        self.resume_since = self.resume_target = None

    def latched(self):
        return set(self.members) if self.state in ACTIVE_STATES else set()

    def operator_release(self, now, note):
        """Operator release (~/release_yield) while holding for insufficient clearance:
        pass at the pass speed with the maximum shift. (ok, message)."""
        if self.state != HOLD:
            return False, f'move over: nothing to release (state {self.state})'
        self.operator_pass = dict(time=round(now, 2), note=note)
        return True, 'move over: operator allows the pass at the pass speed with the maximum shift'

    @staticmethod
    def _gap(scene, ego, c):
        """Ego front bumper to the scene rear edge (route stations)."""
        return min(m.rear for m in scene)-(ego.s+c.base_link_to_front_m)

    def _clearance(self, scene, shift):
        return min(clearance(m, shift, self.c) for m in scene)

    def _scene_dict(self, scene, ego, shift):
        c = self.c
        cl = self._clearance(scene, shift) if scene else None
        return dict(
            stations=[m.station for m in scene], vehicles=len(scene),
            rear_s=round(min(m.rear for m in scene), 1), front_s=round(max(m.front for m in scene), 1),
            gap_m=round(self._gap(scene, ego, c), 1), clearance_m=None if cl is None else round(cl, 2),
            narrowest=min(scene, key=lambda m: clearance(m, shift, c)).station,
            pass_speed_mps=None if self.v_pass is None else round(self.v_pass, 2),
            shift_m=round(shift, 2), option=self.option,
            sizes={str(m.station): dict(width_m=round(m.width, 2), length_m=round(m.length, 2),
                                         size_source=m.size_source, sigma_m=round(m.sigma, 2),
                                         sigma_source=m.sigma_source, d_m=round(m.d, 2),
                                         clearance_m=round(clearance(m, shift, c), 2)) for m in scene})

    def _label(self, scene):
        return ('on-scene ambulance' if len(scene) == 1 else f'scene of {len(scene)} vehicles')

    # ------------------------------------------------------------------ step
    def step(self, now, candidates, ego, speeds=None):
        """``candidates``: Members of every tracked vehicle that is stopped ahead
        (ON_SCENE / AHEAD_STOPPED) or belongs to the latched scene (any class).
        ``speeds``: station -> speed of every tracked vehicle (passed vehicles that move
        again or are no longer tracked leave ``passed``). Returns a MoveOverOutput (also
        kept as ``last``)."""
        c = self.c
        out = MoveOverOutput(state=self.state)
        if not c.enabled or ego is None:
            self.last = out
            return out
        by_station = {m.station: m for m in candidates}
        speeds = speeds if speeds is not None else {m.station: m.speed for m in candidates}
        for sid in list(self.passed):
            if sid not in speeds or speeds[sid] >= c.restart_speed_mps:
                self.passed.discard(sid)
        if self.state == IDLE:
            self._idle(now, candidates, ego, out)
        if self.state in ACTIVE_STATES:
            self._active(now, candidates, by_station, ego, out)
        out.state = self.state
        if self.state in ACTIVE_STATES and self.members:
            scene = list(self.members.values())
            out.scene = dict(self._scene_dict(scene, ego, self.shift), state=self.state,
                             operator_pass=self.operator_pass, **self.stats)
            out.station = min(scene, key=lambda m: m.rear).station
            out.shift_m = self.shift if self.state != RESUME else 0.
        self.last = out
        return out

    def _idle(self, now, candidates, ego, out):
        c = self.c
        ahead = [m for m in candidates if m.cls in CANDIDATE_CLASSES and m.speed < c.restart_speed_mps
                 and m.front > ego.s-c.base_link_to_rear_m]
        if not ahead:
            return
        scene = clusters(ahead, c.scene_cluster_gap_m)[0]
        gap = self._gap(scene, ego, c)
        unconfirmed = [m for m in scene if m.cls != 'ON_SCENE']
        if unconfirmed:
            m = unconfirmed[0]
            out.unconfirmed = (f'HOLD BEHIND: stopped ambulance {m.station} (not confirmed on scene), '
                               f'{max(0., gap):.0f} m')
            out.station = m.station
            return
        limit = scene[0].speed_limit if scene[0].speed_limit is not None else ego.speed_limit
        v_pass = pass_speed(c, limit)
        start = slowdown_start(c, ego.speed, v_pass)
        out.text = f'MOVE OVER: {self._label(scene)}, {max(0., gap):.0f} m (slow-down from {start:.0f} m)'
        out.station = scene[0].station
        if gap > start:
            return
        self.members = {m.station: m for m in scene}
        self.v_pass = v_pass
        v0 = max(ego.speed, v_pass)
        span = max(1., gap-c.reach_before_m)
        a = min(c.max_decel_mps2, max(.05, (v0*v0-v_pass*v_pass)/(2*span)))
        self.profile = (v0, gap, a)
        self.stats = dict(slowdown_start_gap_m=round(gap, 1), slowdown_decel_mps2=round(a, 2),
                          slowdown_start_time=round(now, 2), planned_start_m=round(start, 1))
        self._plan(now, scene, ego, out)
        self._to(APPROACH, now, out, f'{self._label(scene)} {gap:.0f} m ahead; pass {v_pass:.1f} m/s, '
                 f'option {self.option}')

    def _plan(self, now, scene, ego, out):
        """Pass option a (lane change) or b (shift); c is decided in _active."""
        c = self.c
        right = all(m.right for m in scene)
        near = max(m.d+m.width/2 for m in scene) if right else None
        adjacent = right and ego.right_d is not None and ego.left_d is not None and \
            near >= ego.right_d-(ego.left_d-ego.right_d)
        if (c.lane_change_enabled and adjacent and ego.left_lane is not None and ego.lane_change_ready):
            self.option, self.lc_since = 'lane_change', now
            out.lane_change = 'LEFT'
            out.events.append(('info', f'move over: lane change LEFT requested (lane {ego.left_lane}, not '
                                       f'adjacent to the scene)'))
            self.shift = 0.
        else:
            self.option = 'shift'
            self.shift = ego.shift_cap(c) if right else 0.

    def _active(self, now, candidates, by_station, ego, out):
        c = self.c
        # Refresh the latched scene; a lost track keeps its last geometry (conservative).
        for sid in list(self.members):
            if sid in by_station:
                self.members[sid] = by_station[sid]
        # A new stopped vehicle joining the scene.
        for m in candidates:
            if m.station not in self.members and m.cls in CANDIDATE_CLASSES and m.speed < c.restart_speed_mps:
                scene = list(self.members.values())
                if m.rear-max(x.front for x in scene) <= c.scene_cluster_gap_m and \
                        min(x.rear for x in scene)-m.front <= c.scene_cluster_gap_m:
                    self.members[m.station] = m
                    out.events.append(('info', f'move over: vehicle {m.station} joins the scene'))
        scene = list(self.members.values())
        if not scene or not any(m.station in by_station for m in scene):
            self._to(IDLE, now, out, 'scene vehicles no longer tracked')
            self._reset()
            return
        gap = self._gap(scene, ego, c)
        ego_rear = ego.s-c.base_link_to_rear_m
        front = max(m.front for m in scene)
        alongside = gap <= 0. and ego_rear <= front
        moving = [m for m in scene if m.speed >= c.restart_speed_mps or m.cls == 'AHEAD_MOVING']
        if moving and self.state in (APPROACH, HOLD) and not alongside:
            m = moving[0]
            self._to(IDLE, now, out, f'vehicle {m.station} started moving ({m.speed:.1f} m/s) during the '
                     'approach: follow rule')
            self._reset()
            return
        if moving and (alongside or self.state == PASSING) and self.state != STOP_ALONGSIDE:
            self._to(STOP_ALONGSIDE, now, out, f'vehicle {moving[0].station} started moving while the ego is '
                     'alongside: stopping, letting it pull out', 'warn')
        if self.state in (APPROACH, HOLD):
            unconfirmed = [m for m in scene if m.cls != 'ON_SCENE' and m.station in by_station]
            if unconfirmed:
                self._to(IDLE, now, out, f'vehicle {unconfirmed[0].station} no longer confirmed on scene '
                         f'({unconfirmed[0].cls}): hold behind')
                self._reset()
                return
        if self.state == STOP_ALONGSIDE:
            still = [m for m in scene if m.speed >= c.restart_speed_mps]
            if not still:
                if self.stats.get('stopped_again_since') is None:
                    self.stats['stopped_again_since'] = round(now, 2)
                if now-self.stats['stopped_again_since'] >= 3.:
                    self.stats.pop('stopped_again_since', None)
                    self._to(PASSING, now, out, 'scene vehicles stationary again: passing')
            else:
                self.stats.pop('stopped_again_since', None)
            if still and all(m.rear > ego.s+c.base_link_to_front_m+c.pull_out_clear_m for m in still):
                self._to(IDLE, now, out, f'vehicle {still[0].station} pulled out ahead: follow rule')
                self._reset()
                return
            if self.state == STOP_ALONGSIDE:
                out.limit, out.hard = 0., True
                out.text = f'STOP: scene vehicle {scene[0].station if not still else still[0].station} pulling out'
                return
        # Lane change progress (option a): done once the ego centre is beyond the route
        # lane's left bound (in the left lane); not done in time: the in-lane shift.
        if self.option == 'lane_change' and self.state in (APPROACH, HOLD) and not self.lc_done:
            if ego.d is not None and ego.left_d is not None and ego.d > ego.left_d:
                self.lc_done = True
                out.events.append(('info', 'move over: lane change done'))
            elif now-self.lc_since >= c.lane_change_timeout_s:
                self.option, self.shift = 'shift', ego.shift_cap(c)
                out.events.append(('warn', 'move over: lane change not done within '
                                           f'{c.lane_change_timeout_s:g} s; in-lane shift instead'))
        shift = self.shift
        if self.operator_pass is not None and self.option == 'shift':
            shift = self.shift = ego.shift_cap(c)
        planned = shift
        if self.option == 'lane_change' and ego.left_d is not None and ego.right_d is not None:
            planned = ego.left_d+(ego.left_d-ego.right_d)/2      # left lane centre
        cl = self._clearance(scene, planned)
        self.stats['min_predicted_clearance_m'] = round(min(cl, self.stats.get('min_predicted_clearance_m', math.inf)), 2)
        if self.state in (APPROACH, HOLD) and self.operator_pass is None:
            # Only on still vehicles: a vehicle creeping off (below restart_speed_mps) has no
            # averaged position yet, and a spurious hold would warn the operator.
            still = all(m.speed < c.hold_still_speed_mps for m in scene)
            if self.state == APPROACH and cl < c.min_clearance_m and still:
                self._to(HOLD, now, out, f'insufficient clearance {cl:.2f} m < {c.min_clearance_m:g} m: stop '
                         f'{c.stop_behind_m:g} m behind; operator release allows the pass', 'warn')
            elif self.state == HOLD and cl >= c.min_clearance_m+c.clearance_hysteresis_m:
                self._to(APPROACH, now, out, f'clearance {cl:.2f} m: passing')
        if self.state == HOLD and self.operator_pass is not None:
            v0 = max(ego.speed, self.v_pass)
            self.profile = (v0, gap, min(c.max_decel_mps2, max(.05, (v0*v0-self.v_pass**2)/(2*max(1., gap)))))
            self._to(APPROACH, now, out, f'operator allowed the pass ({self.operator_pass["note"]}); max shift '
                     f'{shift:.2f} m, clearance {cl:.2f} m', 'warn')
        if self.state == APPROACH and gap <= 0.:
            self._to(PASSING, now, out, f'alongside the scene (clearance {cl:.2f} m)')
            self.stats['pass_start_time'] = round(now, 2)
        if self.state == PASSING:
            self.passed |= {m.station for m in scene if m.speed < c.restart_speed_mps}
            if ego_rear >= front+c.clearance_after_m:
                self.resume_since = now
                self.resume_target = ego.speed_limit if ego.speed_limit else 30.
                self.stats['resume_start_time'] = round(now, 2)
                if self.option == 'lane_change' and self.lc_done:
                    out.lane_change = 'RIGHT'
                self._to(RESUME, now, out, f'ego rear {c.clearance_after_m:g} m past the scene: back to the lane '
                         'centre, speeding up')
        label = self._label(scene)
        clear_txt = f', clearance {cl:.1f} m'
        if self.state == HOLD:
            out.limit = stop_limit(c, gap-c.stop_behind_m)
            need = ego.speed**2/(2*max(.1, gap-c.stop_behind_m)) if ego.speed > .3 else 0.
            out.hard = need > c.comfort_decel_mps2
            out.text = (f'HOLD BEHIND: insufficient clearance ({cl:.1f} m < {c.min_clearance_m:g} m), {label}, '
                        f'{max(0., gap):.0f} m; operator release allows the pass')
        elif self.state == APPROACH:
            v0, gap0, a = self.profile
            v = math.sqrt(self.v_pass**2+2*a*max(0., gap-c.reach_before_m))
            out.limit, out.hard = min(v, max(v0, self.v_pass)), a > c.comfort_decel_mps2
            out.text = f'MOVE OVER: {label}, {max(0., gap):.0f} m{clear_txt}, pass {self.v_pass:.1f} m/s'
        elif self.state == PASSING:
            out.limit, out.hard = self.v_pass, False
            out.text = f'MOVE OVER: passing {label}{clear_txt}, pass {self.v_pass:.1f} m/s'
        elif self.state == RESUME:
            v = self.v_pass+c.resume_accel_mps2*(now-self.resume_since)
            if v >= self.resume_target:
                self.stats['resume_done_time'] = round(now, 2)
                self._to(IDLE, now, out, 'speed restored: move over complete')
                self._reset()
                return
            out.limit, out.hard = v, False
            out.text = f'MOVE OVER: passed {label}, resuming ({v:.1f} m/s)'
        if self.operator_pass is not None and self.state in (APPROACH, PASSING):
            out.text += ' (operator release)'
