"""Planning factors and RViz walls for this node's stops and slow-downs (Phase 1.5).

Autoware modules explain their stops with an
``autoware_internal_planning_msgs/PlanningFactorArray`` on
``/planning/planning_factors/<module>``; RViz draws a wall plus text from it and the
AD API aggregator turns it into ``/api/planning/velocity_factors``. This node's
in-lane stop is a vehicle_cmd_gate moderate stop and its follow/hold limits are an
external velocity limit: neither publishes a factor, so without this module the
car stops "for no reason" on every display.

Published (``emergency_yield_node.publish_planning_factors``):
- ``/planning/planning_factors/v2x_emergency_yield``: one factor per active stop or
  slow-down, an empty ``factors`` list when nothing is active (that is how Autoware
  modules clear);
- ``/v2x/emergency_yield/virtual_wall``: ``MarkerArray`` in the style of
  ``autoware_motion_utils`` virtual walls. Every message starts with DELETEALL and
  the markers live 1 s, so walls disappear when the yield ends or the node dies.

The AD API aggregator in our Autoware has a compiled-in topic list and module map,
so these factors do not reach ``/api/planning/velocity_factors`` without the
aggregator patch (``~/ev_classifier_work/adapi_v2x_factor.patch``, not applied).
``PlanningFactor`` has no status field: APPROACHING/STOPPED is computed here with
the aggregator's rule (stopped for >= 1 s within 1 m of the factor pose) and shown
in the marker text and the node status.

Everything except ``to_msg``/``to_markers`` is pure (no ROS imports).
"""
from dataclasses import dataclass
import math

MODULE = 'v2x_emergency_yield'
STOP, SLOW_DOWN, SHIFT_LEFT, SHIFT_RIGHT = 'STOP', 'SLOW_DOWN', 'SHIFT_LEFT', 'SHIFT_RIGHT'
BEHAVIORS = (STOP, SLOW_DOWN, SHIFT_LEFT, SHIFT_RIGHT)
APPROACHING, STOPPED = 'APPROACHING', 'STOPPED'
ZERO_VELOCITY_MPS = 1e-3      # the velocity smoother's stop threshold
STANDSTILL_MPS = .1
STOPPED_HOLD_S = 1.           # aggregator rule: stopped for this long ...
STOPPED_DISTANCE_M = 1.       # ... within this distance of the factor pose
TEXT_Z_M, TEXT_SIZE_M = 2.8, .6
WALL_COLORS = {STOP: (1., 0., 0., .5), SLOW_DOWN: (1., 1., 0., .5),
               SHIFT_LEFT: (0., 1., 1., .5), SHIFT_RIGHT: (0., 1., 1., .5)}


@dataclass
class FactorSpec:
    behavior: str
    station: object
    detail: str
    velocity: float = 0.                 # target velocity at the control point
    ambulance_xy: object = None          # (x, y) for the safety factor / marker line
    shift_length: float = 0.             # steering factors
    shift_start_m: float = 0.            # steering factors: arc length from the ego
    shift_end_m: float = 0.

    def __post_init__(self):
        if self.behavior not in BEHAVIORS:
            raise ValueError(f'unknown behavior {self.behavior!r}')


@dataclass
class ControlPose:
    x: float
    y: float
    z: float
    yaw: float
    distance: float      # arc length from the ego base_link along the trajectory
    source: str          # trajectory_zero | braking_distance | ego | trajectory


def _finite(v):
    return v is not None and isinstance(v, (int, float)) and math.isfinite(v)


def _m(v):
    return f'{v:.0f} m'


CLASSIFIER, UNAVAILABLE, DISTANCE = 'classifier', 'unavailable', 'distance'


def describe(entry, station, mode=CLASSIFIER, distance_m=None, limit=None):
    """``_describe`` plus ", source conflict" while the sources disagree and
    "; unconfirmed: ..." for an unconfirmed track (SRM-only after a split). During a
    source conflict the distance part shows every source and the one used, e.g.
    ``ambulance 19 behind, 120 m (used: SRM) / BSM 135 m, tau 8.0 s, source conflict``."""
    text = _describe(entry, station, mode, distance_m, limit)
    if entry is not None and mode == CLASSIFIER:
        if getattr(entry, 'unreliable', None) or getattr(entry, 'sources', None):
            text += ', source conflict'
        if getattr(entry, 'unconfirmed', None):
            text += f'; unconfirmed: {entry.unconfirmed}'
    return text


def _distances(entry, fallback):
    """'120 m (used: SRM) / BSM 135 m' during a source conflict, else ``fallback``."""
    src = getattr(entry, 'sources', None)
    if not src or not src.get('distances') or not _finite(src['distances'].get(src.get('used'))):
        return fallback
    used = src['used']
    others = ''.join(f' / {k} {_m(v) if _finite(v) else "n/a"}' for k, v in src['distances'].items() if k != used)
    return f'{_m(src["distances"][used])} (used: {used}){others}'


def _describe(entry, station, mode=CLASSIFIER, distance_m=None, limit=None):
    """Human-readable reason, e.g. ``ambulance 19 behind, 120 m, tau 12.0 s``.
    ``mode``: classifier (EV classifier active), unavailable (classifier enabled
    but without map/route/ego: distance rule) or distance (distance-only policy)."""
    where = _m(distance_m) if _finite(distance_m) else 'position unknown'
    if mode == CLASSIFIER and entry is None:
        return f'ambulance {station}, not tracked (SRM lost)'
    if entry is None or mode != CLASSIFIER:
        why = 'distance rule' + (', classifier unavailable' if mode == UNAVAILABLE else '')
        return f'ambulance {station}, {where} ({why})'
    f, cls, sid = entry.facts, entry.cls, entry.station
    along = abs(f.s_rel) if _finite(f.s_rel) else f.distance
    dist = _distances(entry, _m(along) if _finite(along) else 'distance unknown')
    tau = entry.tau if _finite(entry.tau) else None
    lim = f' (limit {limit:.1f} m/s)' if _finite(limit) and limit > ZERO_VELOCITY_MPS else ''
    if cls == 'BEHIND_APPROACHING':
        return f'ambulance {sid} behind, {dist}' + (f', tau {tau:.1f} s' if tau is not None else '')
    if cls == 'BEHIND_NOT_CLOSING':
        return f'ambulance {sid} behind (not closing), {dist}'
    if cls == 'UNKNOWN_BEHIND':
        return f'ambulance {sid} behind (motion unknown), {dist}'
    if cls == 'AHEAD_MOVING':
        return f'ambulance {sid} ahead, following at {dist}{lim}'
    if cls == 'AHEAD_STOPPED':
        return f'HOLD BEHIND: stopped ambulance {sid} (not confirmed on scene), holding {dist} behind{lim}'
    if cls == 'ON_SCENE':
        # Only with move_over.enabled false (else the Move Over text is used).
        return f'HOLD BEHIND: on-scene ambulance {sid} (move over disabled), holding {dist} behind{lim}'
    if cls == 'UNKNOWN_AHEAD':
        return f'ambulance {sid} ahead (motion unknown), holding {dist} behind{lim}'
    if cls == 'ONCOMING':
        return f'ambulance {sid} oncoming, {dist}' + (f', meeting in {tau:.1f} s' if tau is not None else '')
    if cls == 'WRONG_WAY':
        return f'ambulance {sid} wrong-way in ego lane, {dist}'
    if cls == 'CROSSING':
        ahead = (f.crossing or {}).get('conflict_ahead_m')
        return (f'ambulance {sid} crossing at junction {_m(ahead)} ahead' if _finite(ahead)
                else f'ambulance {sid} crossing, {_m(f.distance) if _finite(f.distance) else dist}')
    if cls == 'PASSED':
        return f'ambulance {sid} passed, {dist} ahead'
    return f'ambulance {sid} {cls.lower()}, ' + (_m(f.distance) if _finite(f.distance) else dist)


def build_specs(stop_active, stop_station, limit, limit_station, entries, positions,
                mode=CLASSIFIER, fallback_distance_m=None, stop_note='', limit_note='',
                handover=None, same_yield=(), limit_detail=None):
    """Factor specs for the current tick.

    ``stop_active``: this node's moderate stop is requested or held.
    ``limit``: the velocity limit this node currently publishes (None: none);
    ``limit_station``: the station that caused it (None: not a classifier limit,
    then ``limit_note`` is the reason). ``entries``: station -> arbiter Entry.
    ``positions``: station -> (x, y). ``handover``: (old, new) when the yield was handed
    over to ``stop_station`` ("; handover 19 -> 1023"). ``same_yield``: the stations of
    the yield track's ambiguous cluster (possibly the same vehicle; given: one entry per
    active yield, showing only the deciding track): a limit from the yield track or another
    track of its cluster is noted in that entry ("; limit 3.0 m/s") instead of a second
    entry. ``limit_detail``: the limit's detail text when given (Move Over: "MOVE OVER:
    scene of 2 vehicles, clearance 1.4 m, pass 4.5 m/s", "HOLD BEHIND: insufficient
    clearance ...")."""
    specs = []
    folded = (stop_active and _finite(limit) and limit_station is not None
              and limit_station in set(same_yield) | ({stop_station} if same_yield else set()))
    if stop_active:
        detail = describe(entries.get(stop_station), stop_station, mode, fallback_distance_m)
        if handover:
            detail += f'; handover {handover[0]} -> {handover[1]}'
        if folded and limit >= ZERO_VELOCITY_MPS:
            detail += f'; limit {limit:.1f} m/s'
        specs.append(FactorSpec(STOP, stop_station, detail + (f'; {stop_note}' if stop_note else ''),
                                0., positions.get(stop_station)))
    if _finite(limit) and not folded:
        behavior = STOP if limit < ZERO_VELOCITY_MPS else SLOW_DOWN
        if not (stop_active and behavior == STOP and limit_station == stop_station):
            if limit_detail:
                detail = limit_detail
            elif limit_station is None:
                detail = limit_note or f'velocity limit {limit:.1f} m/s'
            else:
                detail = describe(entries.get(limit_station), limit_station, mode, None, limit)
            specs.append(FactorSpec(behavior, limit_station, detail, max(0., float(limit)),
                                    positions.get(limit_station)))
    return specs


def steering_spec(entry, station, mode, kind, shift_m, end_m, position=None, text=None):
    """Steering factor for this node's lateral request: ``kind`` 'right_bias'
    (lateral offset ``shift_m``, negative = right), 'lane_change' (preferred
    lane RIGHT requested; the lane change module plans the path), 'move_over'
    (shift away from a scene; ``text`` the Move Over reason), 'pull_over' (the
    native pull-over onto a shoulder; ``text`` the mode text) or 'return' (back
    into the lane on the original route)."""
    reason = describe(entry, station, mode)
    if kind == 'move_over':
        behavior = SHIFT_RIGHT if shift_m < 0 else SHIFT_LEFT
        detail = f'{text or reason}; shift {abs(shift_m):.2f} m {"right" if shift_m < 0 else "left"}'
    elif kind == 'right_bias':
        behavior = SHIFT_RIGHT if shift_m < 0 else SHIFT_LEFT
        detail = f'{reason}: {"right" if shift_m < 0 else "left"} bias {abs(shift_m):.1f} m'
    elif kind == 'lane_change':
        behavior, detail = SHIFT_RIGHT, f'{reason}: moving to the rightmost lane'
    elif kind == 'pull_over':
        # Classifier pull-over mode: the Goal Planner maneuver onto the shoulder.
        behavior, detail = SHIFT_RIGHT, f'{text or "PULL OVER"}; {reason}'
    elif kind == 'return':
        behavior, detail = SHIFT_LEFT, f'RETURN to the lane and the original route; {reason}'
    else:
        raise ValueError(f'unknown steering kind {kind!r}')
    return FactorSpec(behavior, station, detail, 0., position, float(shift_m), 0., max(1., float(end_m)))


# ---------------------------------------------------------------- geometry
def _arc(points):
    s = [0.]
    for a, b in zip(points, points[1:]):
        s.append(s[-1] + math.hypot(b[0]-a[0], b[1]-a[1]))
    return s


def _project(points, s, xy):
    """(arc length, segment index) of the ego's projection onto the polyline."""
    best = (math.inf, 0., 0)
    for i, (a, b) in enumerate(zip(points, points[1:])):
        dx, dy = b[0]-a[0], b[1]-a[1]
        L2 = dx*dx + dy*dy
        t = 0. if L2 < 1e-12 else max(0., min(1., ((xy[0]-a[0])*dx + (xy[1]-a[1])*dy)/L2))
        px, py = a[0]+t*dx, a[1]+t*dy
        d = math.hypot(xy[0]-px, xy[1]-py)
        if d < best[0]:
            best = (d, s[i] + t*math.sqrt(L2), i)
    return best[1], best[2]


def _at(points, s, target, z, source, s_ego):
    """Interpolated pose at arc length ``target`` (clamped to the polyline)."""
    target = max(0., min(target, s[-1]))
    for i in range(len(points)-1):
        if s[i+1] >= target:
            seg = s[i+1]-s[i]
            t = 0. if seg < 1e-9 else (target-s[i])/seg
            a, b = points[i], points[i+1]
            x, y = a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1])
            yaw = math.atan2(b[1]-a[1], b[0]-a[0]) if seg >= 1e-9 else a[2]
            return ControlPose(x, y, z, yaw, max(0., target-s_ego), source)
    p = points[-1]
    return ControlPose(p[0], p[1], z, p[2], max(0., s[-1]-s_ego), source)


def stop_pose(points, ego_xy, ego_speed, z=0., decel_mps2=1., at_ego=False):
    """Predicted stop pose on the trajectory ``points`` [(x, y, yaw, v), ...].

    - ego at standstill (or ``at_ego``, used for slow-downs): the ego's projection;
    - otherwise the nearer of the first zero-velocity point ahead of the ego (the
      smoother's stop for a 0 m/s limit, or any planner stop) and the point at the
      braking distance v^2 / (2 decel) (the moderate stop: the planner still plans
      forward, the gate stops the ego at about that distance).
    Returns None without a usable trajectory or ego position."""
    if ego_xy is None or not points or len(points) < 2:
        return None
    s = _arc(points)
    s_ego, i_ego = _project(points, s, ego_xy)
    if at_ego or ego_speed < STANDSTILL_MPS:
        return _at(points, s, s_ego, z, 'ego', s_ego)
    braking = ego_speed*ego_speed/(2.*decel_mps2)
    for i in range(i_ego, len(points)):
        if s[i] >= s_ego - .5 and abs(points[i][3]) < ZERO_VELOCITY_MPS:
            if s[i] - s_ego <= braking:
                p = points[i]
                return ControlPose(p[0], p[1], z, p[2], max(0., s[i]-s_ego), 'trajectory_zero')
            break
    return _at(points, s, s_ego + braking, z, 'braking_distance', s_ego)


def limit_binding(points, ego_xy, limit, tolerance_mps=.1):
    """True when the velocity limit caps the planned trajectory ahead of the ego (its
    maximum velocity reaches the limit), i.e. it really slows the ego down. A limit
    above every planned velocity explains nothing. Without a trajectory: True."""
    if ego_xy is None or not points or len(points) < 2:
        return True
    s = _arc(points)
    _, i_ego = _project(points, s, ego_xy)
    ahead = [abs(p[3]) for p in points[i_ego:]]
    return not ahead or max(ahead) >= limit - tolerance_mps


def shift_poses(points, ego_xy, start_m, end_m, z=0.):
    """(start, end) poses at ``start_m`` / ``end_m`` ahead of the ego, for a steering factor."""
    if ego_xy is None or not points or len(points) < 2:
        return None
    s = _arc(points)
    s_ego, _ = _project(points, s, ego_xy)
    return (_at(points, s, s_ego+max(0., start_m), z, 'trajectory', s_ego),
            _at(points, s, s_ego+max(start_m, end_m), z, 'trajectory', s_ego))


class BindingFilter:
    """A slow-down factor stays published until its limit was not binding for
    ``hold_s`` (the plan lags a raised limit by a tick or two)."""

    def __init__(self, hold_s=1.):
        self.hold_s = hold_s
        self.last = {}

    def keep(self, key, binding, now):
        if binding:
            self.last[key] = now
        t = self.last.get(key)
        return t is not None and now - t <= self.hold_s

    def forget_except(self, keys):
        self.last = {k: v for k, v in self.last.items() if k in keys}


class StatusTracker:
    """APPROACHING/STOPPED per factor key with the AD API aggregator's rule."""

    def __init__(self):
        self.stopped_since = None

    def update(self, now, ego_speed, distances):
        if ego_speed < STANDSTILL_MPS:
            if self.stopped_since is None:
                self.stopped_since = now
        else:
            self.stopped_since = None
        held = self.stopped_since is not None and now - self.stopped_since >= STOPPED_HOLD_S
        return [STOPPED if held and _finite(d) and d <= STOPPED_DISTANCE_M else APPROACHING
                for d in distances]


# ---------------------------------------------------------------- messages
def _quat(yaw):
    from geometry_msgs.msg import Quaternion
    return Quaternion(x=0., y=0., z=math.sin(yaw/2.), w=math.cos(yaw/2.))


def _pose(cp, forward=0.):
    from geometry_msgs.msg import Pose, Point
    return Pose(position=Point(x=cp.x+forward*math.cos(cp.yaw), y=cp.y+forward*math.sin(cp.yaw), z=cp.z),
                orientation=_quat(cp.yaw))


def to_msg(items, stamp, frame_id='map'):
    """``PlanningFactorArray`` from [(spec, poses)], poses a tuple of ControlPose
    (one for STOP/SLOW_DOWN, two for SHIFT_*). Empty ``items``: the cleared array."""
    from autoware_internal_planning_msgs.msg import (ControlPoint, PlanningFactor, PlanningFactorArray,
                                                     SafetyFactor, SafetyFactorArray)
    from geometry_msgs.msg import Point
    from std_msgs.msg import Header
    header = Header(stamp=stamp, frame_id=frame_id)
    out = PlanningFactorArray(header=header)
    for spec, poses in items:
        f = PlanningFactor(module=MODULE, is_driving_forward=True, behavior=getattr(PlanningFactor, spec.behavior),
                           detail=spec.detail)
        for cp in poses:
            f.control_points.append(ControlPoint(pose=_pose(cp), velocity=float(spec.velocity),
                                                 shift_length=float(spec.shift_length),
                                                 distance=float(cp.distance)))
        safety = SafetyFactorArray(header=header, is_safe=False, detail=spec.detail)
        if spec.ambulance_xy is not None:
            safety.factors.append(SafetyFactor(
                type=SafetyFactor.OBJECT, ttc_begin=math.nan, ttc_end=math.nan, is_safe=False,
                points=[Point(x=float(spec.ambulance_xy[0]), y=float(spec.ambulance_xy[1]),
                              z=float(poses[0].z) if poses else 0.)]))
        f.safety_factors = safety
        out.factors.append(f)
    return out


def to_markers(items, stamp, base_link_to_front_m, lifetime_s=1., frame_id='map'):
    """``MarkerArray``: DELETEALL, then per item a wall (CUBE 0.1 x 5 x 2 m at the
    stop pose shifted to the vehicle front), the text
    ``v2x_emergency_yield (<detail>) [<status>]`` and, with a known ambulance
    position, a sphere plus a line to it. ``items``: [(spec, poses, status)].
    ``lifetime_s`` 0: markers stay until the next DELETEALL."""
    from builtin_interfaces.msg import Duration
    from geometry_msgs.msg import Point, Vector3
    from std_msgs.msg import ColorRGBA, Header
    from visualization_msgs.msg import Marker, MarkerArray
    header = Header(stamp=stamp, frame_id=frame_id)
    life = Duration(sec=int(lifetime_s), nanosec=int(round((lifetime_s % 1.)*1e9)))
    out = MarkerArray(markers=[Marker(header=header, ns=MODULE, action=Marker.DELETEALL)])

    def marker(ns, mid, kind, color, scale, pose=None):
        m = Marker(header=header, ns=f'{MODULE}/{ns}', id=mid, type=kind, action=Marker.ADD,
                   lifetime=life, color=ColorRGBA(r=color[0], g=color[1], b=color[2], a=color[3]),
                   scale=Vector3(x=scale[0], y=scale[1], z=scale[2]))
        if pose is not None:
            m.pose = pose
        else:
            m.pose.orientation.w = 1.
        out.markers.append(m)
        return m

    for i, (spec, poses, status) in enumerate(items):
        if not poses:
            continue
        color = WALL_COLORS[spec.behavior]
        cp = poses[-1] if spec.behavior in (SHIFT_LEFT, SHIFT_RIGHT) else poses[0]
        wall = _pose(cp, base_link_to_front_m)
        wall.position.z += 1.
        marker('wall', i, Marker.CUBE, color, (.1, 5., 2.), wall)
        # Above the planning-factor plugin's and the smoother's texts (both at z + 2).
        text = _pose(cp, base_link_to_front_m)
        text.position.z += TEXT_Z_M
        t = marker('text', i, Marker.TEXT_VIEW_FACING, (1., 1., 1., .999), (0., 0., TEXT_SIZE_M), text)
        t.text = f'{MODULE} ({spec.detail}) [{status}]'
        if spec.ambulance_xy is not None:
            ax, ay = float(spec.ambulance_xy[0]), float(spec.ambulance_xy[1])
            amb = _pose(ControlPose(ax, ay, cp.z+1., 0., 0., 'ambulance'))
            marker('ambulance', i, Marker.SPHERE, (color[0], color[1], color[2], .8), (2., 2., 2.), amb)
            line = marker('line', i, Marker.LINE_STRIP, (color[0], color[1], color[2], .8), (.2, 0., 0.))
            line.points = [Point(x=wall.position.x, y=wall.position.y, z=cp.z+1.), Point(x=ax, y=ay, z=cp.z+1.)]
    return out
