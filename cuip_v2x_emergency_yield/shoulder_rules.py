"""Map eligibility rules for right-shoulder refuges (ROS-free, 2026-12-03).

The map observer publishes raw lanelet2 facts; these rules turn them into the
per-lane verdicts used by screening (shoulder_search) and the native bridge:

* Shared road <-> shoulder boundary (the road's right bound = the shoulder's
  left bound): a painted line may be crossed to yield to an emergency vehicle,
  solid edge lines included. Physical barriers (road_border, curbstone,
  guard_rail, wall, fence, ...) and virtual or unknown types are rejected.
  This replaced the earlier requirement of an explicit ``lane_change=yes`` tag,
  which no mapped boundary on the test maps carried.
* turn_direction: left/right (configurable) and any unknown value reject the
  lanelet; ``straight`` and no tag are accepted. A lanelet that references an
  intersection_area is rejected.
* Intersection proximity is checked per vehicle footprint (a long shoulder that
  starts at an intersection still has admissible poses further on): a footprint
  closer than ``intersection_clearance_m`` to an intersection_area polygon, a
  stop line or a lanelet conflict area (where two unrelated road lanelets
  overlap, i.e. paths cross or merge) is not admissible. Whole left/right
  lanelets are not used here: maps tag long approach lanes 'left' (edney_fhwa). A footprint that
  overlaps any other road lanelet (a side road or driveway crossing the
  shoulder) is not admissible either.

Snapshots from an older observer (no raw fields) keep their explicit
``intersection`` / ``right_shoulder_permissions`` values; an unknown boundary
fails closed.
"""
import math

DEFAULT_ALLOWED_BOUNDARY_TYPES = ('line_thin', 'line_thick')
DEFAULT_ALLOWED_BOUNDARY_SUBTYPES = ('solid', 'dashed')
DEFAULT_REJECTED_BOUNDARY_TYPES = ('road_border', 'curbstone', 'guard_rail', 'wall', 'fence',
                                   'virtual', 'keepout', 'stop_line', 'zebra_marking',
                                   'pedestrian_marking', 'bike_marking')
DEFAULT_REJECTED_TURN_DIRECTIONS = ('left', 'right')
PHYSICAL_BARRIER_TYPES = ('road_border', 'curbstone', 'guard_rail', 'wall', 'fence')
KNOWN_TURN_DIRECTIONS = ('straight', 'left', 'right')


def boundary_verdict(boundary, allowed_types, allowed_subtypes, rejected_types):
    """(permitted, reason) for the shared road <-> shoulder boundary.

    reason is '' when permitted, otherwise a rejection_reasons entry."""
    if not isinstance(boundary, dict):
        return False, 'shoulder_boundary_type_unknown'
    kind = str(boundary.get('type') or '')
    subtype = str(boundary.get('subtype') or '')
    if not kind:
        return False, 'shoulder_boundary_type_unknown'
    if kind in rejected_types:
        label = ('physical_barrier' if kind in PHYSICAL_BARRIER_TYPES else
                 'virtual' if kind == 'virtual' else 'rejected_type')
        return False, f'shoulder_boundary_{label}:{kind}'
    if kind not in allowed_types:
        return False, f'shoulder_boundary_type_not_allowed:{kind}'
    if subtype not in allowed_subtypes:
        return False, f'shoulder_boundary_subtype_not_allowed:{kind}/{subtype or "none"}'
    return True, ''


def turn_verdict(lane, rejected_turn_directions):
    """'' when the lanelet may carry/hold a refuge, else a rejection reason."""
    if lane.get('intersection_area'):
        return 'intersection_area_lanelet'
    value = str(lane.get('turn_direction') or '')
    if value in rejected_turn_directions:
        return f'turn_direction_{value}'
    if value and value not in KNOWN_TURN_DIRECTIONS:
        return f'turn_direction_unknown:{value}'
    return ''


def has_raw_fields(lane):
    return 'turn_direction' in lane or 'intersection_area' in lane


def apply_map_rules(snapshot, config):
    """Annotate a map snapshot in place.

    Per road lane: ``intersection`` (bool, new rule), ``intersection_reason``,
    ``right_shoulder_permissions`` {shoulder_id: bool} and
    ``right_shoulder_boundary_reasons`` {shoulder_id: reason}. Per shoulder:
    ``intersection``/``intersection_reason``. Top level: ``intersection_features``
    (polygons and polylines used for the footprint proximity check)."""
    rejected_turns = tuple(config.rejected_turn_directions)
    features = []
    for polygon in snapshot.get('intersection_areas', []) or []:
        features.append(dict(kind='intersection_area', points=polygon, closed=True))
    for line in snapshot.get('stop_lines', []) or []:
        features.append(dict(kind='stop_line', points=line, closed=False))
    for ident, lane in (snapshot.get('lanes') or {}).items():
        if not has_raw_fields(lane):
            continue      # older observer: explicit legacy values are kept
        reason = turn_verdict(lane, rejected_turns)
        lane['intersection'] = bool(reason)
        lane['intersection_reason'] = reason
        permissions, reasons = {}, {}
        for sid, boundary in (lane.get('right_shoulder_boundaries') or {}).items():
            permitted, why = boundary_verdict(boundary, config.allowed_boundary_types,
                                              config.allowed_boundary_subtypes,
                                              config.rejected_boundary_types)
            permissions[str(sid)] = permitted
            reasons[str(sid)] = why
        for sid in lane.get('right_shoulders', []):
            if str(sid) not in permissions:
                permissions[str(sid)] = False
                reasons[str(sid)] = 'shoulder_boundary_type_unknown'
        lane['right_shoulder_permissions'] = permissions
        lane['right_shoulder_boundary_reasons'] = reasons
    if any(has_raw_fields(lane) for lane in (snapshot.get('lanes') or {}).values()):
        features.extend(conflict_areas(snapshot.get('lanes') or {}))
    for shoulder in (snapshot.get('shoulders') or {}).values():
        if has_raw_fields(shoulder):
            reason = turn_verdict(shoulder, rejected_turns)
            shoulder['intersection'] = bool(reason)
            shoulder['intersection_reason'] = reason
    snapshot['intersection_features'] = features
    return snapshot


def conflict_areas(lanes, minimum_area_m2=.5):
    """Overlap regions of road lanelets that are not predecessor, successor or
    lateral neighbours of each other: where paths cross or merge (junctions).

    Geometric, so it does not depend on how a map uses turn_direction: a long
    approach lane tagged 'left' that overlaps nothing is not an intersection."""
    from shapely.geometry import Polygon
    shapes, related = {}, {}
    for ident, lane in lanes.items():
        key = int(ident)
        polygon = Polygon(lane.get('polygon', []))
        if len(lane.get('polygon', [])) >= 3:
            shapes[key] = polygon if polygon.is_valid else polygon.buffer(0)
        related.setdefault(key, set()).update(int(v) for v in lane.get('following', []))
        related[key].update(int(v) for v in lane.get('adjacent', []))
        for nxt in lane.get('following', []):
            related.setdefault(int(nxt), set()).add(key)
    features, keys = [], sorted(shapes)
    for i, a in enumerate(keys):
        for b in keys[i+1:]:
            if b in related.get(a, ()) or a in related.get(b, ()):
                continue
            if not shapes[a].intersects(shapes[b]):
                continue
            overlap = shapes[a].intersection(shapes[b])
            if overlap.area < minimum_area_m2:
                continue
            for part in getattr(overlap, 'geoms', [overlap]):
                if part.geom_type == 'Polygon' and part.area >= minimum_area_m2:
                    features.append(dict(kind='lanelet_conflict_area', points=[list(p) for p in part.exterior.coords][:-1],
                                         closed=True, lanelets=[a, b]))
    return features


def _segment_distance(p, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    length2 = dx*dx+dy*dy
    if length2 <= 0:
        return math.dist(p, a)
    u = max(0., min(1., ((p[0]-a[0])*dx+(p[1]-a[1])*dy)/length2))
    return math.dist(p, (a[0]+u*dx, a[1]+u*dy))


def _segments(points, closed):
    pairs = list(zip(points, points[1:]))
    if closed and len(points) > 2:
        pairs.append((points[-1], points[0]))
    return pairs


def _cross(a, b, c, d):
    def orient(p, q, r):
        return (q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0])
    return (orient(a, b, c)*orient(a, b, d) < 0) and (orient(c, d, a)*orient(c, d, b) < 0)


def _inside(polygon, x, y):
    inside = False
    for (x1, y1), (x2, y2) in _segments(polygon, True):
        if (y1 > y) != (y2 > y) and x < (x2-x1)*(y-y1)/(y2-y1)+x1:
            inside = not inside
    return inside


def distance_to_feature(footprint, feature, limit=math.inf):
    """Minimum distance between a closed footprint polygon and a feature (0 if they overlap).

    With a finite limit, feature segments and points whose bounding box is at
    least limit away from the footprint's are skipped: the exact distance is
    returned whenever it is below limit, otherwise some value >= limit (inf)."""
    points, closed = feature['points'], feature.get('closed', True)
    if len(points) < 2:
        return math.inf
    fp = _segments(footprint, True)
    fs = _segments(points, closed)
    if math.isfinite(limit):
        box = _bbox(footprint)
        fs = [(c, d) for c, d in fs if _bbox_gap(box, _bbox((c, d))) < limit]
        near_points = [p for p in points if _bbox_gap(box, (p[0], p[1], p[0], p[1])) < limit]
    else:
        near_points = points
    if any(_cross(a, b, c, d) for a, b in fp for c, d in fs):
        return 0.
    if any(_inside(footprint, *p) for p in near_points):
        return 0.
    if closed and len(points) > 2 and any(_inside(points, *p) for p in footprint):
        return 0.
    return min(min((_segment_distance(p, c, d) for c, d in fs for p in footprint), default=math.inf),
               min((_segment_distance(p, a, b) for a, b in fp for p in near_points), default=math.inf))


def _bbox(points):
    xs, ys = [p[0] for p in points], [p[1] for p in points]
    return min(xs), min(ys), max(xs), max(ys)


def _bbox_gap(a, b):
    return math.hypot(max(0., a[0]-b[2], b[0]-a[2]), max(0., a[1]-b[3], b[1]-a[3]))


def intersection_conflict(footprint, features, clearance_m):
    """The nearest feature closer than clearance_m as (kind, distance), else None."""
    nearest = None
    box = _bbox(footprint)
    for feature in features:
        if len(feature['points']) < 2 or _bbox_gap(box, feature.get('bbox') or _bbox(feature['points'])) >= clearance_m:
            continue
        d = distance_to_feature(footprint, feature, clearance_m)
        if d < clearance_m and (nearest is None or d < nearest[1]):
            nearest = (feature['kind'], d)
    return nearest


def nearby_map_context(region, features, lanes, clearance_m):
    """Features within clearance_m and road lanelets touching the bounding box of
    region (a polygon), each with a cached 'bbox'. A footprint inside region
    can only conflict with these, so screening its samples against this subset
    gives the same answer as the whole map at a fraction of the cost."""
    box = _bbox(region)
    near = []
    for feature in features:
        if len(feature['points']) < 2:
            continue
        fbox = _bbox(feature['points'])
        if _bbox_gap(box, fbox) < clearance_m:
            near.append(dict(feature, bbox=fbox))
    roads = {}
    for ident, lane in lanes.items():
        if len(lane.get('polygon', [])) < 3:
            continue
        lbox = _bbox(lane['polygon'])
        if _bbox_gap(box, lbox) <= 0.:
            roads[ident] = dict(polygon=lane['polygon'], bbox=lbox)
    return near, roads


def crossing_road(footprint, lanes, adjacent_id):
    """Id of a road lanelet (other than the adjacent road) overlapping the footprint, else None."""
    box = _bbox(footprint)
    for ident, lane in lanes.items():
        if int(ident) == int(adjacent_id) or len(lane.get('polygon', [])) < 3:
            continue
        if _bbox_gap(box, lane.get('bbox') or _bbox(lane['polygon'])) > 0.:
            continue
        # Only contact matters: a tiny limit keeps 0 exact and skips distant edges.
        if distance_to_feature(footprint, dict(points=lane['polygon'], closed=True), 1e-9) == 0.:
            return int(ident)
    return None
