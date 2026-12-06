"""Route corridor geometry for emergency-vehicle classification (pure; numpy only).

``LaneGraph`` holds the lanelets the classifier needs (centerline, bounds and
their line types, successors, predecessors, same-direction neighbours). It is
built from a lanelet2 map by ``from_lanelet2`` (lanelet2 objects are passed in;
this module does not import lanelet2) or from plain dicts in tests.

``RouteCorridor`` is the ego route as one station axis: the preferred route
lanelets, their same-segment alternatives, predecessors back to ``lookback_m``
before the route start and successors to ``lookahead_m`` past its end. Every
corridor lanelet gets a start station, so a point projects to
``(s, d_lat, tangent yaw, lanelet)``; ``s`` differences are distances along the
route, also for lanelets beside the preferred one.

Also here: the ambulance's predicted paths along successor lanelets and their
first conflict with the corridor ahead of the ego (junction crossing or merge),
and the divided/undivided classification of corridor lanelets (Phase 2 ODD
guard).
"""
from dataclasses import dataclass, field
import math

import numpy as np

BARRIER_TYPES = ('road_border', 'fence', 'curbstone', 'guard_rail', 'wall', 'virtual_barrier')


def polyline_length(points):
    return float(sum(math.dist(a, b) for a, b in zip(points, points[1:])))


def _dedupe(points, eps=1e-3):
    out = []
    for p in points:
        if not out or math.dist(p, out[-1]) > eps:
            out.append((float(p[0]), float(p[1])))
    return out


@dataclass
class Lane:
    id: int
    center: list
    left: list = field(default_factory=list)
    right: list = field(default_factory=list)
    left_type: str = ''
    right_type: str = ''
    succ: list = field(default_factory=list)
    pred: list = field(default_factory=list)
    lefts: list = field(default_factory=list)     # same-direction neighbours
    rights: list = field(default_factory=list)
    subtype: str = 'road'
    turn_direction: str = ''
    stop_lines: list = field(default_factory=list)   # polylines: traffic-light / sign / marking stop lines
    conflicts: list = field(default_factory=list)    # lanelet2 conflicting lanelets (crossing / merging)
    speed_limit: object = None                       # m/s (lanelet2 traffic rules), None: unknown

    def __post_init__(self):
        self.center = _dedupe(self.center)
        if len(self.center) < 2:
            raise ValueError(f'lanelet {self.id}: centerline has fewer than 2 points')
        self.length = polyline_length(self.center)


def _line_station(center, line):
    """Arc length along ``center`` where polyline ``line`` crosses it (first
    crossing), else None."""
    run = 0.
    for a, b in zip(center, center[1:]):
        seg = math.dist(a, b)
        for c, d in zip(line, line[1:]):
            den = (b[0]-a[0])*(d[1]-c[1])-(b[1]-a[1])*(d[0]-c[0])
            if abs(den) < 1e-12:
                continue
            u = ((c[0]-a[0])*(d[1]-c[1])-(c[1]-a[1])*(d[0]-c[0]))/den
            w = ((c[0]-a[0])*(b[1]-a[1])-(c[1]-a[1])*(b[0]-a[0]))/den
            if -1e-9 <= u <= 1+1e-9 and -1e-9 <= w <= 1+1e-9:
                return run+u*seg
        run += seg
    return None


def _point_in_polygon(x, y, poly):
    inside = False
    for (x1, y1), (x2, y2) in zip(poly, poly[1:]+poly[:1]):
        if (y1 > y) != (y2 > y) and x < x1+(y-y1)*(x2-x1)/(y2-y1):
            inside = not inside
    return inside


def _inside_intervals(center, poly):
    """Arc-length intervals [(a, b)] of polyline ``center`` inside polygon ``poly``."""
    xs, ys = [p[0] for p in poly], [p[1] for p in poly]
    cx, cy = [p[0] for p in center], [p[1] for p in center]
    if max(cx) < min(xs) or min(cx) > max(xs) or max(cy) < min(ys) or min(cy) > max(ys):
        return []
    cuts, run, segs = [0.], 0., []
    for a, b in zip(center, center[1:]):
        seg = math.dist(a, b)
        segs.append((run, a, b, seg))
        for c, d in zip(poly, poly[1:]+poly[:1]):
            den = (b[0]-a[0])*(d[1]-c[1])-(b[1]-a[1])*(d[0]-c[0])
            if abs(den) < 1e-12:
                continue
            u = ((c[0]-a[0])*(d[1]-c[1])-(c[1]-a[1])*(d[0]-c[0]))/den
            w = ((c[0]-a[0])*(b[1]-a[1])-(c[1]-a[1])*(b[0]-a[0]))/den
            if 0 <= u <= 1 and 0 <= w <= 1:
                cuts.append(run+u*seg)
        run += seg
    cuts = sorted(set(cuts+[run]))
    def at(s):
        for r0, a, b, seg in segs:
            if s <= r0+seg or (r0, a, b, seg) == segs[-1]:
                t = 0. if seg == 0 else min(1., max(0., (s-r0)/seg))
                return a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1])
    out = []
    for s0, s1 in zip(cuts, cuts[1:]):
        if s1-s0 > 1e-6 and _point_in_polygon(*at((s0+s1)/2), poly):
            out.append((s0, s1))
    return _merge_intervals(out)


def _merge_intervals(intervals, tol=.05):
    out = []
    for a, b in sorted(intervals):
        if out and a <= out[-1][1]+tol:
            out[-1] = (out[-1][0], max(out[-1][1], b))
        else:
            out.append((a, b))
    return out


class Segments:
    """Vectorised point-to-polyline projection over many polylines."""

    def __init__(self, polylines, s0=None, open_start=(), open_end=(), max_extension_m=0.):
        """polylines: list of (key, points); s0: optional station of each start.
        open_start / open_end: polyline indices whose first / last segment is
        extended straight by up to ``max_extension_m`` (a route that starts or
        ends at the map edge)."""
        ax, ay, dx, dy, ln, st, key, lo, hi = [], [], [], [], [], [], [], [], []
        for index, (k, pts) in enumerate(polylines):
            base = 0. if s0 is None else s0[index]
            run = 0.
            first = len(ax)
            for a, b in zip(pts, pts[1:]):
                length = math.dist(a, b)
                if length < 1e-6:
                    continue
                ax.append(a[0]); ay.append(a[1]); dx.append(b[0]-a[0]); dy.append(b[1]-a[1])
                ln.append(length); st.append(base+run); key.append(index); lo.append(0.); hi.append(1.)
                run += length
            if len(ax) > first:
                if index in open_start:
                    lo[first] = -max_extension_m/ln[first]
                if index in open_end:
                    hi[-1] = 1.+max_extension_m/ln[-1]
        self.keys = [k for k, _ in polylines]
        self.ax, self.ay = np.array(ax), np.array(ay)
        self.dx, self.dy = np.array(dx), np.array(dy)
        self.len, self.s0 = np.array(ln), np.array(st)
        self.index = np.array(key, dtype=int)
        self.lo, self.hi = np.array(lo), np.array(hi)
        self.yaw = np.arctan2(self.dy, self.dx) if len(ln) else np.array([])

    def __len__(self):
        return len(self.len)

    def project_all(self, x, y, mask=None):
        """Per segment: (distance, station, signed lateral (+left), clamped t)."""
        t = ((x-self.ax)*self.dx+(y-self.ay)*self.dy)/(self.len**2)
        t = np.clip(t, self.lo, self.hi)
        px, py = self.ax+t*self.dx, self.ay+t*self.dy
        dist = np.hypot(x-px, y-py)
        cross = (self.dx*(y-self.ay)-self.dy*(x-self.ax))/self.len
        if mask is not None:
            dist = np.where(mask, dist, np.inf)
        return dist, self.s0+t*self.len, cross, t


@dataclass(frozen=True)
class Projection:
    s: float
    d: float            # signed lateral offset, + left of the corridor direction
    yaw: float          # corridor tangent
    lane_id: int
    distance: float     # unsigned distance to the centerline


class LaneGraph:
    def __init__(self, lanes, crosswalks=(), intersection_areas=()):
        self.lanes = {lane.id: lane for lane in lanes}
        # Polygons [(x, y), ...]: crosswalk lanelets and intersection_area polygons.
        self.crosswalks = [list(p) for p in crosswalks if len(p) >= 3]
        self.intersection_areas = [list(p) for p in intersection_areas if len(p) >= 3]
        # Shoulder lanelets as polygons (left bound + reversed right bound): on-scene check.
        self.shoulders = [(lane.id, lane.left+list(reversed(lane.right))) for lane in lanes
                          if lane.subtype == 'road_shoulder' and len(lane.left) >= 2 and len(lane.right) >= 2]
        self.segments = Segments([(lane.id, lane.center) for lane in self.lanes.values()])

    def __contains__(self, lid):
        return lid in self.lanes

    def shoulder_at(self, x, y):
        """Id of the shoulder lanelet containing (x, y), else None."""
        for lid, poly in self.shoulders:
            if _point_in_polygon(x, y, poly):
                return lid
        return None

    def matching_lanes(self, x, y, yaw=None, max_distance=4., heading_tolerance=.6):
        """[(distance, lane_id, station_in_lane)] of lanes whose centerline passes
        within ``max_distance`` (heading within tolerance when ``yaw`` given), nearest first."""
        if not len(self.segments):
            return []
        dist, s, _, _ = self.segments.project_all(x, y)
        ok = dist <= max_distance
        if yaw is not None:
            ok &= np.abs(np.remainder(self.segments.yaw-yaw+math.pi, 2*math.pi)-math.pi) <= heading_tolerance
        best = {}
        for i in np.nonzero(ok)[0]:
            lid = self.segments.keys[self.segments.index[i]]
            if lid not in best or dist[i] < best[lid][0]:
                best[lid] = (float(dist[i]), lid, float(s[i]))
        return sorted(best.values())


def from_lanelet2(lanelet_map, routing_graph, subtypes=('road', 'road_shoulder')):
    """LaneGraph from a lanelet2 LaneletMap and RoutingGraph (objects passed in)."""
    def attr(primitive, key):
        return primitive.attributes[key] if key in primitive.attributes else ''
    def stop_lines(ll):
        # Stop lines that apply to this lanelet: the ref_line of its regulatory
        # elements (traffic light, traffic sign, right of way, ...) and road-marking
        # stop lines.
        out = []
        for re in ll.regulatoryElements:
            try:
                params = re.parameters
                lines = list(params['ref_line']) if 'ref_line' in params else []
                if 'refers' in params:
                    lines += [x for x in params['refers'] if attr(x, 'type') == 'stop_line']
            except (KeyError, TypeError, AttributeError, RuntimeError):
                continue
            for ls in lines:
                try:
                    pts = [(p.x, p.y) for p in ls]
                except (TypeError, AttributeError):
                    continue
                if len(pts) >= 2:
                    out.append(pts)
        return out
    def conflicts(ll):
        try:
            return [x.id for x in routing_graph.conflicting(ll)]
        except (AttributeError, RuntimeError, TypeError):
            return []
    rules = None
    try:
        import lanelet2
        rules = lanelet2.traffic_rules.create(lanelet2.traffic_rules.Locations.Germany,
                                              lanelet2.traffic_rules.Participants.Vehicle)
    except (ImportError, AttributeError, RuntimeError):
        pass
    def speed_limit(ll):
        try:
            # speedLimitMPS: m/s (the plain .speedLimit is the tag's km/h number).
            v = float(rules.speedLimit(ll).speedLimitMPS)
            return v if math.isfinite(v) and v > 0 else None
        except (AttributeError, RuntimeError, TypeError, ValueError):
            return None
    lanes, crosswalks = [], []
    for ll in lanelet_map.laneletLayer:
        subtype = attr(ll, 'subtype')
        if subtype == 'crosswalk':
            crosswalks.append([(p.x, p.y) for p in ll.leftBound]+[(p.x, p.y) for p in reversed(ll.rightBound)])
            continue
        if subtypes and subtype not in subtypes:
            continue
        try:
            lanes.append(Lane(
                id=ll.id, center=[(p.x, p.y) for p in ll.centerline],
                left=[(p.x, p.y) for p in ll.leftBound], right=[(p.x, p.y) for p in ll.rightBound],
                left_type=attr(ll.leftBound, 'type'), right_type=attr(ll.rightBound, 'type'),
                succ=[x.id for x in routing_graph.following(ll)],
                pred=[x.id for x in routing_graph.previous(ll)],
                lefts=[x.id for x in routing_graph.lefts(ll)],
                rights=[x.id for x in routing_graph.rights(ll)],
                subtype=subtype, turn_direction=attr(ll, 'turn_direction'), stop_lines=stop_lines(ll), conflicts=conflicts(ll),
                speed_limit=speed_limit(ll)))
        except ValueError:
            continue
    areas = []
    for poly in lanelet_map.polygonLayer:
        if attr(poly, 'type') == 'intersection_area':
            areas.append([(p.x, p.y) for p in poly])
    return LaneGraph(lanes, crosswalks, areas)


class RouteCorridor:
    """The route as one station axis (see module docstring)."""

    def __init__(self, graph, route_ids, segment_ids=None, lookback_m=1500., lookahead_m=1500.):
        if not route_ids:
            raise ValueError('empty route')
        missing = [lid for lid in route_ids if lid not in graph]
        if missing:
            raise ValueError(f'route lanelets not in the map: {missing}')
        self.graph = graph
        self.route_ids = list(route_ids)
        self.s0 = {}            # lanelet id -> station of its start
        self.role = {}          # 'route' | 'alternative' | 'lookback' | 'lookahead'
        station = 0.
        for k, lid in enumerate(route_ids):
            self.s0[lid] = station
            self.role[lid] = 'route'
            for alt in (segment_ids[k] if segment_ids and k < len(segment_ids) else ()):
                if alt in graph and alt not in self.s0:
                    self.s0[alt], self.role[alt] = station, 'alternative'
            for alt in graph.lanes[lid].lefts+graph.lanes[lid].rights:
                if alt in graph and alt not in self.s0:
                    self.s0[alt], self.role[alt] = station, 'alternative'
            station += graph.lanes[lid].length
        self.route_length = station
        # Predecessor tree back to -lookback_m, successor tree to end+lookahead_m.
        frontier = [route_ids[0]]
        while frontier:
            lid = frontier.pop()
            for pid in graph.lanes[lid].pred:
                if pid in self.s0 or pid not in graph:
                    continue
                start = self.s0[lid]-graph.lanes[pid].length
                self.s0[pid], self.role[pid] = start, 'lookback'
                if start > -lookback_m:
                    frontier.append(pid)
        frontier = [route_ids[-1]]
        while frontier:
            lid = frontier.pop()
            end = self.s0[lid]+graph.lanes[lid].length
            for sid in graph.lanes[lid].succ:
                if sid in self.s0 or sid not in graph:
                    continue
                self.s0[sid], self.role[sid] = end, 'lookahead'
                if end+graph.lanes[sid].length < station+lookahead_m:
                    frontier.append(sid)
        ids = list(self.s0)
        self.ids = ids
        # Map edge: a route without predecessors / successors is extended straight,
        # so a vehicle approaching from beyond the map projects onto the route line.
        first, last = ids.index(route_ids[0]), ids.index(route_ids[-1])
        open_start = {first} if not any(p in graph for p in graph.lanes[route_ids[0]].pred) else set()
        open_end = {last} if not any(n in graph for n in graph.lanes[route_ids[-1]].succ) else set()
        self.open_ends = dict(start=bool(open_start), end=bool(open_end))
        self.segments = Segments([(lid, graph.lanes[lid].center) for lid in ids], [self.s0[lid] for lid in ids],
                                 open_start, open_end, max(lookback_m, lookahead_m))
        self.s_min = min(self.s0.values())
        self.s_max = max(self.s0[lid]+graph.lanes[lid].length for lid in ids)
        self.route_set = set(route_ids)
        # Stations where a stop line crosses a route / lookahead lanelet centreline.
        self.stop_line_s = sorted({round(s, 2) for lid in ids if self.role[lid] in ('route', 'lookahead')
                                   for line in graph.lanes[lid].stop_lines
                                   for s in [_line_station(graph.lanes[lid].center, line)] if s is not None
                                   for s in [self.s0[lid]+s]})
        # Station intervals where the route centreline is inside a crosswalk, and inside
        # the junction area: a conflicting lanelet (lanelet2 'conflicting', i.e. a crossing
        # or merging lane), a lanelet with turn_direction left/right, or an
        # intersection_area polygon. turn_direction 'straight' is not used: some maps
        # (edney_fhwa) tag every road lanelet 'straight'.
        ahead_ids = [lid for lid in ids if self.role[lid] in ('route', 'lookahead')]
        def polygon(lane):
            return (lane.left+list(reversed(lane.right))) if len(lane.left) >= 2 and len(lane.right) >= 2 else None
        cw, ju = [], []
        for lid in ahead_ids:
            lane, base = graph.lanes[lid], self.s0[lid]
            for poly in graph.crosswalks:
                cw += [(base+a, base+b) for a, b in _inside_intervals(lane.center, poly)]
            for poly in graph.intersection_areas:
                ju += [(base+a, base+b) for a, b in _inside_intervals(lane.center, poly)]
            if lane.turn_direction in ('left', 'right'):
                ju.append((base, base+lane.length))
            near = set(lane.pred+lane.succ+lane.lefts+lane.rights+[lid])
            for cid in lane.conflicts:
                other = graph.lanes.get(cid)
                poly = polygon(other) if other is not None and cid not in near else None
                if poly:
                    ju += [(base+a, base+b) for a, b in _inside_intervals(lane.center, poly)]
        self.crosswalk_intervals = _merge_intervals(cw)
        self.junction_intervals = _merge_intervals(ju)

    def project(self, x, y, hint_s=None, prefer_route=False, hint_window_m=50.):
        """Nearest corridor projection. Near-ties (within 1 m) prefer the station
        nearest ``hint_s`` (a track's previous station), then route lanelets."""
        if not len(self.segments):
            return None
        dist, s, cross, _ = self.segments.project_all(x, y)
        best = int(np.argmin(dist))
        if not math.isfinite(dist[best]):
            return None
        near = np.nonzero(dist <= dist[best]+1.)[0]
        if len(near) > 1:
            def rank(i):
                lid = self.segments.keys[self.segments.index[i]]
                return ((abs(s[i]-hint_s) > hint_window_m) if hint_s is not None else 0,
                        0 if (lid in self.route_set or not prefer_route) else 1,
                        abs(s[i]-hint_s) if hint_s is not None else 0., dist[i])
            best = int(min(near, key=rank))
        lid = self.segments.keys[self.segments.index[best]]
        return Projection(float(s[best]), float(cross[best]), float(self.segments.yaw[best]), lid, float(dist[best]))

    def lane_at(self, s):
        """Route lanelet containing station s (None outside the route)."""
        for lid in self.route_ids:
            if self.s0[lid] <= s < self.s0[lid]+self.graph.lanes[lid].length:
                return lid
        return None

    # ----------------------------------------------------------- crossing
    def predicted_paths(self, x, y, yaw, horizon_m, max_paths=16, heading_tolerance=.6, max_offset=4.):
        """Polylines from (x, y) along successor lanelets for ``horizon_m``.

        The start lanelet is the nearest one whose direction matches ``yaw``.
        Without one (off the map) a straight line along ``yaw``."""
        matches = self.graph.matching_lanes(x, y, yaw, max_offset, heading_tolerance)
        if not matches:
            return [[(x, y), (x+horizon_m*math.cos(yaw), y+horizon_m*math.sin(yaw))]], None
        _, start, station = matches[0]
        lane = self.graph.lanes[start]
        head = [(x, y)]
        run = 0.
        for a, b in zip(lane.center, lane.center[1:]):
            seg = math.dist(a, b)
            if run+seg > station:
                head.append(b)
            run += seg
        paths = []
        stack = [(head, polyline_length(head), start, {start})]
        while stack and len(paths) < max_paths:
            pts, length, lid, seen = stack.pop()
            nexts = [n for n in self.graph.lanes[lid].succ if n in self.graph and n not in seen]
            if length >= horizon_m or not nexts:
                paths.append(pts)
                continue
            for n in nexts:
                c = self.graph.lanes[n].center
                stack.append((_dedupe(pts+c), length+self.graph.lanes[n].length, n, seen | {n}))
        paths.extend(pts for pts, _, _, _ in stack[:max(0, max_paths-len(paths))])
        return paths, start

    def junction_entry(self, s, window_m=50.):
        """(entry station, kind) of the junction containing the conflict at station
        ``s``, in this order: the last mapped stop line in ``[s - window_m, s + 0.5]``
        ('stop_line'); else the start of the last crosswalk starting in that window
        ('crosswalk'); else the start of the junction area containing ``s`` or the last
        one starting in the window ('junction_area'). (None, None) if none."""
        lines = [x for x in self.stop_line_s if s-window_m <= x <= s+.5]
        if lines:
            return lines[-1], 'stop_line'
        walks = [a for a, b in self.crosswalk_intervals if s-window_m <= a <= s+.5]
        if walks:
            return walks[-1], 'crosswalk'
        areas = [a for a, b in self.junction_intervals if a <= s+.5 and (b >= s or a >= s-window_m)]
        areas = [a for a in areas if a >= s-window_m]
        if areas:
            return areas[-1], 'junction_area'
        return None, None

    def junction_distance(self, s):
        """(distance, kind) from station ``s`` to the nearest stop line, crosswalk or
        junction area of the route (0 inside a crosswalk / junction area), or
        (inf, None) when none is mapped."""
        best = (math.inf, None)
        for x in self.stop_line_s:
            if abs(s-x) < best[0]:
                best = (abs(s-x), 'stop_line')
        for kind, intervals in (('crosswalk', self.crosswalk_intervals), ('junction_area', self.junction_intervals)):
            for a, b in intervals:
                d = 0. if a <= s <= b else min(abs(s-a), abs(s-b))
                if d < best[0]:
                    best = (d, kind)
        return best

    def route_frame(self, x, y, s_hint=None):
        """Lateral geometry of (x, y) against the ROUTE lanelet at its station:
        dict(s, d (+ left of the route lane centreline), lane_id, right_d, left_d (the
        lane bounds' lateral offsets, right_d < 0), width, speed_limit) or None. Unlike
        ``project`` it never uses a neighbour lanelet, so offsets of a vehicle in a right
        lane or on a shoulder are in the ego's lane frame."""
        p = self.project(x, y, s_hint, prefer_route=True)
        if p is None:
            return None
        lid = self.lane_at(p.s)
        if lid is None and self.role.get(p.lane_id) in ('route', 'lookahead', 'lookback'):
            lid = p.lane_id
        if lid is None:
            return None
        lane = self.graph.lanes[lid]
        seg = Segments([(lid, lane.center)])
        dist, st, cross, tt = seg.project_all(x, y)
        i = int(np.argmin(dist))
        d = float(cross[i])
        out = dict(s=self.s0[lid]+float(st[i]), d=d, lane_id=lid, right_d=None, left_d=None, width=None,
                   speed_limit=lane.speed_limit)
        if len(lane.left) >= 2 and len(lane.right) >= 2:
            # Bound offsets at the foot point on the centreline.
            t = float(tt[i])
            fx, fy = seg.ax[i]+t*seg.dx[i], seg.ay[i]+t*seg.dy[i]
            dl = float(np.min(Segments([(0, lane.left)]).project_all(fx, fy)[0]))
            dr = float(np.min(Segments([(0, lane.right)]).project_all(fx, fy)[0]))
            out.update(right_d=-dr, left_d=dl, width=dl+dr)
        return out

    def junction_entry_s(self, s, window_m=50.):
        return self.junction_entry(s, window_m)[0]

    def clear_of_junction(self, x, gap_m):
        """Move a front-bumper stop station ``x`` back until it is not inside a
        crosswalk or the junction area (``gap_m`` before the interval it was in)."""
        forbidden = self.crosswalk_intervals+self.junction_intervals
        for _ in range(50):
            hit = next((a for a, b in forbidden if a+1e-6 < x < b-1e-6), None)
            if hit is None:
                return x
            x = hit-gap_m
        return x

    def stop_target(self, conflict_s, gap_m=1., margin_m=10., window_m=50.):
        """Front-bumper stop stations for a junction conflict at ``conflict_s``:
        dict(entry_s, entry_kind, margin_s). ``entry_s``: ``gap_m`` before the
        junction entry (see junction_entry), None if no entry is mapped; ``margin_s``:
        ``margin_m`` before the conflict. Neither is ever inside a crosswalk or the
        junction area, and neither is past ``conflict_s - gap_m``."""
        entry, kind = self.junction_entry(conflict_s, window_m)
        cap = conflict_s-gap_m
        entry_s = None if entry is None else self.clear_of_junction(min(entry-gap_m, cap), gap_m)
        margin_s = self.clear_of_junction(min(conflict_s-margin_m, cap), gap_m)
        return dict(entry_s=entry_s, entry_kind=kind, margin_s=margin_s)

    def first_conflict(self, path, s_from, s_to, radius=2., step=2.):
        """First point of ``path`` within ``radius`` of a corridor centerline with a
        station in [s_from, s_to]: (path distance, corridor station, lane id) or None."""
        if not len(self.segments):
            return None
        mask_lane = (self.segments.s0+self.segments.len >= s_from) & (self.segments.s0 <= s_to)
        run = 0.
        for a, b in zip(path, path[1:]):
            seg = math.dist(a, b)
            n = max(1, int(math.ceil(seg/step)))
            for k in range(0 if run == 0. else 1, n+1):
                t = k/n
                px, py = a[0]+(b[0]-a[0])*t, a[1]+(b[1]-a[1])*t
                dist, s, _, _ = self.segments.project_all(px, py, mask_lane)
                i = int(np.argmin(dist))
                if dist[i] <= radius and s_from <= s[i] <= s_to:
                    return run+seg*t, float(s[i]), self.segments.keys[self.segments.index[i]]
            run += seg
        return None

    # ------------------------------------------------- divided-road guard
    def opposite_lanes(self, lid, heading_tolerance=.6, max_centre_m=12.):
        """Opposite-direction lanelets alongside ``lid`` to its left."""
        lane = self.graph.lanes[lid]
        out = []
        probes = [lane.center[0], lane.center[len(lane.center)//2], lane.center[-1]]
        own_yaw = math.atan2(lane.center[-1][1]-lane.center[0][1], lane.center[-1][0]-lane.center[0][0])
        for other in self.graph.lanes.values():
            if other.id == lid or other.subtype != 'road':
                continue
            yaw = math.atan2(other.center[-1][1]-other.center[0][1], other.center[-1][0]-other.center[0][0])
            if abs(abs(math.remainder(yaw-own_yaw, 2*math.pi))-math.pi) > heading_tolerance:
                continue
            seg = Segments([(other.id, other.center)])
            if min(float(np.min(seg.project_all(*p)[0])) for p in probes) <= max_centre_m:
                out.append(other.id)
        return out

    def divided_status(self, lid, max_gap_m=.5, sample_m=5., heading_tolerance=.6, max_centre_m=12.):
        """('undivided' | 'divided' | 'no_opposite', evidence) for corridor lanelet ``lid``.

        Sampled along the lanelet's left bound: an opposite-direction lanelet whose
        own left bound lies within ``max_gap_m`` (shared or coincident painted line)
        and no barrier line type -> undivided; a larger gap, a barrier type, or no
        opposite lanelet beside a sample -> divided / no_opposite."""
        lane = self.graph.lanes[lid]
        if lane.left_type in BARRIER_TYPES:
            return 'divided', dict(reason=f'left bound type {lane.left_type}')
        bound = lane.left or lane.center
        opposite = [self.graph.lanes[o] for o in self.opposite_lanes(lid, heading_tolerance, max_centre_m)]
        if not opposite:
            return 'no_opposite', dict(reason='no opposite-direction lanelet alongside')
        bounds = Segments([(o.id, o.left or o.center) for o in opposite])
        types = {o.id: o.left_type for o in opposite}
        length = polyline_length(bound)
        samples, gaps, barrier, uncovered = 0, [], [], 0
        targets = [min(length, sample_m*(k+.5)) for k in range(max(1, int(length//sample_m)))]
        for target in targets:
            # point at arc length target along the bound
            run = 0.
            for a, b in zip(bound, bound[1:]):
                seg = math.dist(a, b)
                if run+seg >= target:
                    t = (target-run)/seg if seg else 0.
                    px, py = a[0]+(b[0]-a[0])*t, a[1]+(b[1]-a[1])*t
                    break
                run += seg
            else:
                px, py = bound[-1]
            samples += 1
            dist, _, _, tt = bounds.project_all(px, py)
            i = int(np.argmin(dist))
            interior = 0. < tt[i] < 1. or dist[i] <= max_gap_m
            if not interior or dist[i] > 3*max_centre_m:
                uncovered += 1
                continue
            gaps.append(float(dist[i]))
            if types[bounds.keys[bounds.index[i]]] in BARRIER_TYPES:
                barrier.append(bounds.keys[bounds.index[i]])
        evidence = dict(samples=samples, covered=len(gaps), opposite=[o.id for o in opposite],
                        gap_median_m=round(float(np.median(gaps)), 2) if gaps else None,
                        gap_max_m=round(max(gaps), 2) if gaps else None)
        if barrier:
            return 'divided', dict(evidence, reason='barrier line type on the opposite lanelet')
        if not gaps:
            return 'no_opposite', dict(evidence, reason='no opposite lanelet beside the left bound')
        if max(gaps) > max_gap_m:
            return 'divided', dict(evidence, reason=f'gap to the opposite lanelet > {max_gap_m:g} m')
        if uncovered > samples//2:
            return 'no_opposite', dict(evidence, reason='opposite lanelet beside less than half the lanelet')
        return 'undivided', dict(evidence, reason='painted line shared with the opposite lanelet')
