"""Footprint/path checks against actual map polygons and predicted occupancy."""
import copy
import math

from shapely.geometry import Polygon, Point
from shapely.ops import unary_union
from shapely.errors import ShapelyError

from .shoulder_search import envelope, project
from .safety_diagnostics import record


def _observed_count(value):
    try:
        return len(value)
    except (TypeError, OverflowError):
        return None


def pose_tuple(pose):
    p, q = pose['position'], pose['orientation']
    values = [p[k] for k in ('x','y','z')]+[q[k] for k in ('x','y','z','w')]
    if not all(math.isfinite(v) for v in values) or abs(sum(q[k]**2 for k in ('x','y','z','w'))-1) > .01:
        raise ValueError('invalid pose/quaternion')
    yaw = math.atan2(2*(q['w']*q['z']+q['x']*q['y']),1-2*(q['y']**2+q['z']**2))
    return p['x'], p['y'], p['z'], yaw


COVERAGE_TOLERANCE_M = 1e-6


def footprint(pose, limits, margin, road_side_margin=None):
    x,y,_,yaw = pose_tuple(pose)
    return Polygon(envelope(x,y,yaw,limits,margin,road_side_margin))


def covered(pose, polygon, limits, margin, road_side_margin=None):
    """Footprint containment. Pass road_side_margin only for shoulder containment."""
    region = Polygon(polygon)
    return region.is_valid and region.covers(footprint(pose,limits,margin,road_side_margin))


COINCIDENT_SAMPLE_M = .01


def path_from_ego(points, ego_pose, maximum_distance=.75, heading_tolerance=.3):
    """Validation-only forward suffix of a native path containing a history prefix.

    Never publish or interpolate a replacement plan. Include the actual ego pose
    so safe_path also checks the connector to the next native sample. Ambiguous
    crossings, reverse paths and an ego remote from the native path are rejected.
    Sparse future samples remain subject to safe_path's unchanged gap limit.
    """
    if len(points) < 2:
        return []
    try:
        ex,ey,_,ea=pose_tuple(ego_pose)
        poses=[pose_tuple(p['pose']) for p in points]
        if any(not math.isfinite(p['longitudinal_velocity_mps']) or
               p['longitudinal_velocity_mps'] < 0 for p in points):
            return []
        matches=[];station=0.
        for i,(a,b) in enumerate(zip(poses,poses[1:])):
            dx,dy=b[0]-a[0],b[1]-a[1];length=math.hypot(dx,dy)
            if length > 1e-8:
                t=max(0.,min(1.,((ex-a[0])*dx+(ey-a[1])*dy)/(length*length)))
                distance=math.hypot(ex-a[0]-t*dx,ey-a[1]-t*dy)
                if (distance <= maximum_distance and
                    abs(math.remainder(math.atan2(dy,dx)-ea,2*math.pi)) <= heading_tolerance and
                    abs(math.remainder(a[3]-ea,2*math.pi)) <= heading_tolerance):
                    matches.append((distance,i,t,station+t*length))
            station+=length
        if not matches:
            return []
        best=min(matches)
        if any(m[0] <= best[0]+.05 and abs(m[3]-best[3]) > 2. for m in matches):
            return []
        _,index,t,_=best
        # The next original sample is forward of the nearest projection.
        tail=points[index+1:]
        def behind(value):
            end=pose_tuple(value['pose'])
            return (end[0]-ex)*math.cos(ea)+(end[1]-ey)*math.sin(ea)
        # A sample within 1 cm behind the ego coincides with the ego pose that
        # replaces it (Goal Planner: ego on a 0.03 m segment's vertex, offset
        # 0.06 m, heading 0.01 rad off => the next sample reads 0.5 mm behind,
        # 2026-12-03). Start from the following sample; never further back.
        if tail and -COINCIDENT_SAMPLE_M <= behind(tail[0]) < -1e-6:
            tail=tail[1:]
        if not tail:
            return []
        if behind(tail[0]) < -1e-6:
            return []
        first=copy.deepcopy(points[index]);first['pose']=copy.deepcopy(ego_pose)
        return [first]+tail
    except (ValueError, KeyError, TypeError):
        return []


def prearrival_stop_ready(points, ego_pose, goal_pose, shoulder, limits, margin,
                          obstacles, speed, deceleration, response_time, reserve,
                          max_gap=1., *, diagnostics=None, source_gap_limit=None,
                          road_side_margin=None):
    """Prove a conservative stop remains in the shoulder, before ARRIVED bounds.

    This is a stop-request eligibility check, never a synthetic trajectory or a
    guarantee about the physical gate response. The validation record must cover
    the configured braking/response bounds and the actual arrival-check settings.
    """
    evidence = dict(speed_mps=speed, deceleration_mps2=deceleration,
                    response_time_s=response_time, reserve_m=reserve, margin_m=margin,
                    max_gap_m=max_gap, point_count=_observed_count(points))
    def finish(passed, reason):
        record(diagnostics, 'pre_arrival_timing', 'OK' if passed else
               'WAIT' if obstacles is None else 'REJECT', reason, evidence,
               source='native_safety.prearrival_stop_ready', scope='runtime')
        return passed
    try:
        values=(speed,deceleration,response_time,reserve,max_gap)
        if (not all(math.isfinite(v) for v in values) or speed < 0 or
            min(deceleration,response_time,reserve,max_gap) <= 0):
            return finish(False, 'Invalid native pre-arrival stopping inputs')
        ex,ey,_,ea=pose_tuple(ego_pose);gx,gy,_,ga=pose_tuple(goal_pose)
        if abs(math.remainder(ea-ga,2*math.pi)) > .3:
            return finish(False, 'Ego and native goal headings differ by more than 0.30 rad')
        stopping_distance=speed*response_time+speed*speed/(2*deceleration)
        # Mission Planner's ARRIVED check uses longitudinal offset in goal frame.
        goal_gap=(gx-ex)*math.cos(ga)+(gy-ey)*math.sin(ga)
        evidence.update(goal_gap_m=goal_gap, stopping_distance_m=stopping_distance,
                        required_gap_m=reserve+stopping_distance)
        if goal_gap < reserve+stopping_distance:
            return finish(False, 'Native goal gap is below reserve plus response/braking distance')
        if not covered(ego_pose,shoulder,limits,margin,road_side_margin) or obstacles is None:
            return finish(False, 'Shoulder containment or fresh occupancy prerequisite unavailable')
        tail=path_from_ego(points,ego_pose)
        if not tail:
            return finish(False, 'Native forward path suffix is unavailable or ambiguous')
        prefix=[tail[0]];distance=0.
        for value in tail[1:]:
            a=pose_tuple(prefix[-1]['pose']);b=pose_tuple(value['pose'])
            distance+=math.dist(a[:2],b[:2]);prefix.append(value)
            if distance >= stopping_distance:
                return finish(safe_path(prefix,[shoulder],limits,margin,obstacles,max_gap,
                                        source_gap_limit=source_gap_limit,
                                        road_side_margin=road_side_margin),
                              'Native pre-arrival stop-prefix containment and clearance check')
        return finish(False, 'Native path does not cover the required stopping distance')
    except (ValueError, KeyError, TypeError, ShapelyError):
        return finish(False, 'Native pre-arrival stopping validator rejected invalid geometry/data')


def elevation_at(lane, x, y, what='native shoulder'):
    """Native centerline elevation of a lanelet at the projection of (x, y)."""
    center = lane.get('center3d', [])
    if len(center) < 2 or any(len(p)!=3 or not all(math.isfinite(v) for v in p) for p in center):
        raise ValueError(what+' elevation unavailable')
    station = project(lane['center'],x,y)['station']
    z = center[-1][2]
    for a,b in zip(center,center[1:]):
        length = math.dist(a[:2],b[:2])
        if length > 0 and station <= length:
            z=a[2]+(b[2]-a[2])*station/length;break
        station-=length
    return z


def target_pose(candidate, shoulder):
    target = candidate['target']
    z = elevation_at(shoulder, target['x'], target['y'])
    yaw=target['yaw']
    return dict(position=dict(x=target['x'],y=target['y'],z=z),
                orientation=dict(x=0.,y=0.,z=math.sin(yaw/2),w=math.cos(yaw/2)))


MAX_YAW_STEP_RAD = .25


def resample_for_validation(points, max_gap, source_gap_limit):
    """Validation-only densification of a sparse native path; never a replacement plan.

    Every original sample is kept, in order. A segment longer than max_gap (but
    not longer than source_gap_limit) receives linearly interpolated poses so the
    footprint and swept-body checks are evaluated at no more than max_gap apart.
    The original segment must still satisfy the yaw-step bound, and the chord
    approximation is paid for: each inserted sub-segment carries the sagitta of
    a constant-curvature arc over the ORIGINAL segment as an extra outward sweep
    allowance. Returns (points, evidence) or raises ValueError.
    """
    values = (max_gap, source_gap_limit)
    if not all(type(v) in (int, float) and math.isfinite(v) for v in values) or not 0 < max_gap <= source_gap_limit:
        raise ValueError('invalid resampling limits')
    result = [points[0]]
    resampled = 0
    longest = 0.
    for previous, value in zip(points, points[1:]):
        ax, ay, az, ayaw = pose_tuple(previous['pose'])
        bx, by, bz, byaw = pose_tuple(value['pose'])
        gap = math.hypot(bx-ax, by-ay)
        longest = max(longest, gap)
        if gap <= max_gap:
            result.append(value)
            continue
        turn = math.remainder(byaw-ayaw, 2*math.pi)
        if gap > source_gap_limit or abs(turn) > MAX_YAW_STEP_RAD:
            raise ValueError('native path gap or yaw step exceeds the source bound')
        velocities = [previous['longitudinal_velocity_mps'], value['longitudinal_velocity_mps']]
        if any(not math.isfinite(v) or v < 0 for v in velocities):
            raise ValueError('invalid or reverse native path velocity')
        count = math.ceil(gap/max_gap)
        if gap/count > max_gap*(1-1e-9):
            count += 1      # rounding must never leave a sub-segment above max_gap
        allowance = (gap/2)*math.tan(abs(turn)/4)
        resampled += 1
        for index in range(1, count+1):
            t = index/count
            if index == count:
                item = copy.copy(value)
            else:
                yaw = ayaw+turn*t
                item = dict(pose=dict(
                    position=dict(x=ax+(bx-ax)*t, y=ay+(by-ay)*t, z=az+(bz-az)*t),
                    orientation=dict(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2))),
                    longitudinal_velocity_mps=velocities[0]+(velocities[1]-velocities[0])*t,
                    validation_interpolated=True)
            item['validation_sweep_allowance_m'] = allowance
            result.append(item)
    return result, dict(resampled_segment_count=resampled, source_max_gap_m=longest,
                        source_gap_limit_m=source_gap_limit,
                        inserted_point_count=len(result)-len(points))


def rejoins_route(end_pose, lanes, lane_ids, heading_tolerance):
    """Is this pose on one of the given route lanes, pointing along its centerline?"""
    try:
        x, y, _, yaw = pose_tuple(end_pose)
        for ident in lane_ids:
            lane = lanes.get(ident)
            if not lane or not Polygon(lane['polygon']).covers(Point(x, y)):
                continue
            tangent = project(lane['center'], x, y)['yaw']
            if abs(math.remainder(yaw-tangent, 2*math.pi)) <= heading_tolerance:
                return True
        return False
    except (ValueError, KeyError, TypeError, ShapelyError):
        return False


def ends_at(end_pose, goal_pose, position_tolerance, heading_tolerance):
    """Does a path end at the intended goal, within the existing goal tolerances?"""
    try:
        x, y, _, yaw = pose_tuple(end_pose)
        gx, gy, _, gyaw = pose_tuple(goal_pose)
        return (math.hypot(x-gx, y-gy) <= position_tolerance and
                abs(math.remainder(yaw-gyaw, 2*math.pi)) <= heading_tolerance)
    except (ValueError, KeyError, TypeError):
        return False


def truncate_by_arc(points, max_arc):
    """Prefix of a path up to max_arc metres from its first point.

    Keeps every point within max_arc and the first point beyond it, so the
    validated prefix always covers the whole horizon. Never interpolates.
    """
    if not points or not math.isfinite(max_arc):
        return list(points)
    kept = [points[0]]
    arc = 0.
    for previous, value in zip(points, points[1:]):
        a, b = pose_tuple(previous['pose']), pose_tuple(value['pose'])
        arc += math.hypot(b[0]-a[0], b[1]-a[1])
        kept.append(value)
        if arc > max_arc:
            break
    return kept


def trim_goal_connection_tail(points, goal_pose, reach, abort_goal_arc=None):
    """Approach-phase lane path: drop a reversed goal-connection tail at the end.

    Behavior Path Planner's lane-following path to a refuge goal off the lane
    can overshoot the goal's projection and double back (edney_fhwa 2026-12-03:
    +2.3 m, heading flipped 179 deg). Returns (prefix, trimmed_count): the path
    before the first reversed point (heading flipped by more than 90 deg from the
    previous point, or reached by a step against the previous heading) when it
    and every later point lie within ``reach`` of the goal; otherwise unchanged
    (a reversal anywhere else is still rejected by safe_path). The approach
    ends before approach_minimum_goal_arc_m, so the tail is never driven
    under the approach; the Goal Planner refuge path is validated in full.

    ``abort_goal_arc`` (safety review 2026-12-03): the approach aborts once the ego
    is closer than this to the goal along the path (approach_minimum_goal_arc_m).
    The tail is trimmed only if it starts beyond that abort point, i.e. at least
    (goal arc - abort_goal_arc) along the path; otherwise the path is validated in
    full (a reversal the ego could still reach under the approach is never hidden)."""
    try:
        gx, gy, _, _ = pose_tuple(goal_pose)
        poses = [pose_tuple(p['pose']) for p in points]
    except (ValueError, KeyError, TypeError):
        return list(points), 0
    for i, (a, b) in enumerate(zip(poses, poses[1:]), 1):
        dx, dy = b[0]-a[0], b[1]-a[1]
        backward = math.hypot(dx, dy) > 1e-6 and dx*math.cos(a[3])+dy*math.sin(a[3]) < 0
        if not backward and abs(math.remainder(b[3]-a[3], 2*math.pi)) <= math.pi/2:
            continue
        if all(math.hypot(x-gx, y-gy) <= reach for x, y, _, _ in poses[i:]):
            if abort_goal_arc is not None:
                start = sum(math.hypot(q[0]-p[0], q[1]-p[1]) for p, q in zip(poses[:i], poses[1:i]))
                goal_arc = arc_to_goal(points, goal_pose, reach)
                if not (math.isfinite(goal_arc) and start >= goal_arc-abort_goal_arc):
                    break
            return list(points[:i]), len(points)-i
        break
    return list(points), 0


def truncate_at_stop(points, stopped_speed, min_stop_arc=0.):
    """Approach-phase trajectory: the prefix up to and including the first stopped
    point after the start (the ego stops there; later points are not driven by
    this trajectory). Returns (prefix, trimmed_count); unchanged if no point
    after the first is stopped. Goal Planner inserts such a stop while it
    decides the refuge path (DECIDING, 1 s on edney_fhwa 2026-12-03).

    ``min_stop_arc`` (safety review 2026-12-03): the cut applies only if that stop is
    at least this far ahead along the trajectory (the ego's travel in one control
    cycle plus the planning/communication latency). A nearer stop could be lifted
    by Autoware before the next check while the ego is already past it, so the
    trajectory is then validated in full."""
    arc = 0.
    for i in range(1, len(points)):
        try:
            a, b = pose_tuple(points[i-1]['pose']), pose_tuple(points[i]['pose'])
            arc += math.hypot(b[0]-a[0], b[1]-a[1])
        except (ValueError, KeyError, TypeError):
            return list(points), 0
        velocity = points[i].get('longitudinal_velocity_mps')
        if isinstance(velocity, (int, float)) and math.isfinite(velocity) and abs(velocity) < stopped_speed:
            if arc < min_stop_arc:
                return list(points), 0
            return list(points[:i+1]), len(points)-i-1
    return list(points), 0


def arc_to_goal(points, goal_pose, reach):
    """Distance along a path from its first point to the goal.

    The goal is taken at the path point nearest to it, plus that point's signed
    offset towards the goal along its heading. If no path point lies within
    ``reach`` of the goal, the path does not lead there: the result is inf.
    """
    try:
        gx, gy, _, _ = pose_tuple(goal_pose)
        poses = [pose_tuple(p['pose']) for p in points]
    except (ValueError, KeyError, TypeError):
        return math.inf
    if not poses:
        return math.inf
    nearest = min(range(len(poses)), key=lambda i: math.hypot(poses[i][0]-gx, poses[i][1]-gy))
    x, y, _, yaw = poses[nearest]
    if not math.hypot(x-gx, y-gy) <= reach:
        return math.inf
    arc = sum(math.hypot(b[0]-a[0], b[1]-a[1]) for a, b in zip(poses[:nearest], poses[1:nearest+1]))
    return arc+(gx-x)*math.cos(yaw)+(gy-y)*math.sin(yaw)


def _protrusion(index, x, y, yaw, body, sweep, corridor, hull):
    """Diagnostics only: where and how far a rejected sweep leaves the corridor."""
    outside = sweep.difference(corridor)
    parts = [g for g in getattr(outside, 'geoms', [outside]) if not g.is_empty and hasattr(g, 'exterior')]
    depth = max((corridor.distance(Point(c)) for g in parts for c in g.exterior.coords), default=0.)
    result = dict(failed_point_index=index, failed_pose=dict(x=round(x, 3), y=round(y, 3), yaw=round(yaw, 4)),
                  outside_area_m2=outside.area, outside_depth_m=depth,
                  footprint_outside_area_m2=body.difference(corridor).area, sweep_is_segment_hull=hull)
    if not outside.is_empty:
        c = outside.centroid
        dx, dy = c.x-x, c.y-y
        result.update(outside_ahead_m=round(dx*math.cos(yaw)+dy*math.sin(yaw), 3),
                      outside_left_m=round(-dx*math.sin(yaw)+dy*math.cos(yaw), 3))
    return result


def _swept_clearance(sweep, corridor, margin):
    """Signed clearance of the unexpanded body (sweep minus margin) to the corridor edge: positive inside,
    negative = depth outside."""
    if corridor.covers(sweep):
        return corridor.boundary.distance(sweep)+margin
    parts = [g for g in getattr(sweep.difference(corridor), 'geoms', [sweep.difference(corridor)]) if not g.is_empty
             and hasattr(g, 'exterior')]
    depth = max((corridor.distance(Point(c)) for g in parts for c in g.exterior.coords), default=0.)
    # A corridor corner that pokes into the sweep (a concave corridor corner, e.g. where a shoulder ends): every
    # vertex of the outside sliver lies on the corridor edge, so the depth is how far that corner reaches into the
    # sweep (map v3 2026-12-30: 0.30 was reported for a true 0.28 m).
    rings = getattr(corridor.boundary, 'geoms', [corridor.boundary])
    depth = max([depth]+[sweep.exterior.distance(Point(c)) for ring in rings for c in ring.coords
                         if sweep.contains(Point(c))])
    return margin-depth


def safe_path(points, polygons, limits, margin, obstacles, max_gap=1., *, diagnostics=None,
              source_gap_limit=None, road_side_margin=None, corridor_gate=True, clearance=None):
    """Check footprints and conservative linear-position/yaw-interpolated sweeps.

    source_gap_limit=None keeps the strict max_gap rule for the supplied samples.
    A larger limit validates a sparser native path through resample_for_validation;
    nothing is relaxed for a path that already satisfies max_gap.
    clearance: a dict filled with the minimum signed clearance of the body to the corridor edge (min_m, at
    point index/pose; information only). corridor_gate=False (vehicle_hil_pullover, planned pull-in path only:
    vehicle team decision 2026-12-30) measures the corridor clearance without failing on it; every other
    check (velocity, gap, yaw step, occupancy) still gates.
    This check cannot authorize a region or replace Autoware safety.
    """
    evidence = dict(point_count=_observed_count(points), polygon_count=_observed_count(polygons), margin_m=margin,
                    max_gap_m=max_gap, max_yaw_step_rad=MAX_YAW_STEP_RAD,
                    obstacle_region_count=_observed_count(obstacles), corridor_gate=bool(corridor_gate))
    if not corridor_gate and clearance is None:
        clearance = {}
    def fail(reason):
        record(diagnostics, 'swept_body', 'REJECT', reason, evidence,
               source='native_safety.safe_path', scope='runtime')
        return False
    record(diagnostics, 'swept_body', 'BLOCKED', 'Complete native swept path has not been validated',
           evidence, source='native_safety.safe_path', scope='runtime')
    record(diagnostics, 'obstacle_clearance', 'BLOCKED', 'Complete native path clearance has not been validated',
           evidence, source='native_safety.safe_path', scope='runtime')
    if len(points)<2 or not polygons or obstacles is None:
        if obstacles is None:
            record(diagnostics, 'obstacle_clearance', 'WAIT', 'Fresh occupancy is unavailable', evidence,
                   source='native_safety.safe_path', scope='runtime')
            record(diagnostics, 'swept_body', 'BLOCKED', 'Fresh occupancy is required before path validation',
                   evidence, source='native_safety.safe_path', scope='runtime')
            return False
        return fail('Native path needs at least two points and a map corridor')
    if source_gap_limit is not None:
        try:
            points, resampling = resample_for_validation(points, max_gap, source_gap_limit)
            evidence.update(resampling)
        except (ValueError, KeyError, TypeError) as exc:
            return fail('Native path cannot be resampled for validation: '+str(exc))
    try:
        shapes=[Polygon(p) for p in polygons]
        if any(not p.is_valid or p.area<=0 for p in shapes):return fail('Invalid native corridor polygon')
        corridor=unary_union(shapes)
        # Floating-point noise only: a sweep exactly at the margin touched the
        # corridor edge by 1.2e-14 m (2026-11-17). 1 um never changes a real margin.
        covering=corridor.buffer(COVERAGE_TOLERANCE_M)
        regions=[(x,y,radius) for x,y,radius in obstacles]
        obstacles=[Point(x,y).buffer(radius) for x,y,radius in regions]
        previous=None
        radius=math.hypot(max(limits['front'],limits['length']-limits['rear'])+margin,limits['width']/2+margin)
        for index,value in enumerate(points):
            pose=value['pose'];velocity=value['longitudinal_velocity_mps']
            if not math.isfinite(velocity) or velocity<0:return fail('Invalid or reverse native path velocity')
            for key in ('lateral_velocity_mps','acceleration_mps2','heading_rate_rps',
                        'front_wheel_angle_rad','rear_wheel_angle_rad'):
                if key in value and not math.isfinite(value[key]):return fail('Nonfinite native path field: '+key)
            x,y,_,yaw=pose_tuple(pose);body=footprint(pose,limits,margin,road_side_margin)
            sweep=body
            if previous:
                px,py,pyaw,pbody=previous;angle=abs(math.remainder(yaw-pyaw,2*math.pi))
                gap=math.hypot(x-px,y-py)
                evidence.update(observed_gap_m=gap, observed_yaw_step_rad=angle)
                if gap>max_gap or angle>MAX_YAW_STEP_RAD:return fail('Native path gap or yaw step exceeds the existing bound')
                # Convex swept hull plus the maximum angular sagitta bounds corner
                # arcs for this segment's linear translation and shortest rotation.
                sweep=unary_union([pbody,body]).convex_hull
                # Stable sagitta avoids cancellation for near-identical headings.
                # GEOS can collapse a polygon to EMPTY when buffering by less
                # than a coordinate ULP. Round the *outward* allowance up; never
                # shrink the footprint or relax containment to hide this failure.
                allowance=2*radius*math.sin(angle/4)**2
                if angle>0:
                    magnitude=max(1.,*(abs(v) for v in sweep.bounds))
                    sweep=sweep.buffer(max(allowance,1e-8,16*math.ulp(magnitude)))
                extra=value.get('validation_sweep_allowance_m',0.)
                if extra>0:
                    # Same outward rounding as above: a sub-ULP buffer can collapse
                    # the polygon, and the allowance must never shrink the sweep.
                    magnitude=max(1.,*(abs(v) for v in sweep.bounds))
                    sweep=sweep.buffer(max(extra,1e-8,16*math.ulp(magnitude)))
                if sweep.is_empty or not sweep.is_valid:return fail('Swept hull is empty or invalid')
            if clearance is not None:
                c = _swept_clearance(sweep, covering, margin)
                if 'min_m' not in clearance or c < clearance['min_m']:
                    clearance.update(min_m=round(c, 3), point_index=index,
                                     pose=dict(x=round(x, 3), y=round(y, 3), yaw=round(yaw, 4)))
            if not covering.covers(sweep):
                if corridor_gate:
                    evidence.update(_protrusion(index,x,y,yaw,body,sweep,corridor,previous is not None))
                    return fail('Swept vehicle body leaves the native map corridor')
                if 'corridor_exceeded' not in evidence:
                    evidence['corridor_exceeded'] = _protrusion(index,x,y,yaw,body,sweep,corridor,previous is not None)
            hits=[i for i,o in enumerate(obstacles) if sweep.intersects(o)]
            if hits:
                # Diagnostics: which occupancy regions (node status occupancy_objects).
                evidence.update(intersecting_regions=[dict(index=i,x=round(regions[i][0],2),y=round(regions[i][1],2),
                    radius_m=round(regions[i][2],2)) for i in hits],intersection_point_index=index)
                record(diagnostics, 'obstacle_clearance', 'REJECT', 'Predicted occupancy intersects the swept body',
                       evidence, source='native_safety.safe_path', scope='runtime')
                record(diagnostics, 'swept_body', 'BLOCKED',
                       'Occupancy rejection stopped validation of the remaining swept path', evidence,
                       source='native_safety.safe_path', scope='runtime')
                return False
            previous=(x,y,yaw,body)
        if clearance is not None:
            evidence['clearance'] = dict(clearance)
        record(diagnostics, 'swept_body', 'OK', 'All evaluated swept hulls remain inside the native corridor'
               if corridor_gate else 'Corridor clearance measured, not gated (information only); occupancy checked',
               evidence, source='native_safety.safe_path', scope='runtime')
        record(diagnostics, 'obstacle_clearance', 'OK', 'All evaluated swept hulls clear supplied predicted occupancy',
               evidence, source='native_safety.safe_path', scope='runtime')
        return True
    except (ValueError, KeyError, TypeError, ShapelyError):return fail('Native path validator rejected invalid geometry/data')
