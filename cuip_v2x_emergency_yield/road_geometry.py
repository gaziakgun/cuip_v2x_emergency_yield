"""Road-relative positions from the active binary Lanelet2 map, never SRM lane IDs."""
import heapq
import math


def project(points, x, y):
    best = None
    station = 0.
    for a, b in zip(points, points[1:]):
        dx, dy = b[0]-a[0], b[1]-a[1]
        length = math.hypot(dx, dy)
        if length < 1e-6:
            continue
        t = max(0., min(1., ((x-a[0])*dx+(y-a[1])*dy)/(length*length)))
        distance = math.hypot(x-a[0]-t*dx, y-a[1]-t*dy)
        if best is None or distance < best['distance']:
            best = dict(station=station+t*length, distance=distance, yaw=math.atan2(dy, dx))
        station += length
    if best is None:
        raise ValueError('degenerate active-map centerline')
    return dict(best, length=station)


def in_polygon(points, x, y):
    inside = False
    for a, b in zip(points, points[1:]+points[:1]):
        if (a[1] > y) != (b[1] > y):
            if x < (b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]:
                inside = not inside
    return inside


class RoadGeometry:
    def __init__(self, snapshot):
        if snapshot.get('frame_id') != 'map' or not snapshot.get('valid'):
            raise ValueError('active map invalid/frame mismatch')
        self.lanes = {int(key): value for key, value in snapshot['lanes'].items()}
        for lane in self.lanes.values():
            if len(lane['center']) < 2 or len(lane['polygon']) < 3:
                raise ValueError('degenerate map geometry')
            if any(not math.isfinite(v) for key in ('center', 'polygon') for p in lane[key] for v in p):
                raise ValueError('nonfinite map geometry')
        self.shoulder_count = snapshot['shoulder_count']

    def match(self, x, y, yaw, allowed=None):
        candidates = []
        for ident, lane in self.lanes.items():
            if allowed is not None and ident not in allowed:
                continue
            if not in_polygon(lane['polygon'], x, y):
                continue
            p = project(lane['center'], x, y)
            if p['distance'] <= 5 and abs(math.remainder(p['yaw']-yaw, 2*math.pi)) < .6:
                candidates.append(dict(p, id=ident))
        candidates.sort(key=lambda p: p['distance'])
        if not candidates or (len(candidates) > 1 and
                              candidates[1]['distance']-candidates[0]['distance'] < .15):
            return None
        return candidates[0]

    def match_details(self, x, y, yaw):
        """Explain a rejection without relaxing polygon or direction checks."""
        rows = []
        for ident, lane in self.lanes.items():
            if in_polygon(lane['polygon'], x, y):
                p = project(lane['center'], x, y)
                rows.append(dict(lanelet_id=ident, distance_m=p['distance'],
                                 heading_error_rad=math.remainder(p['yaw']-yaw, 2*math.pi)))
        return rows

    def forward(self, source, target, limit):
        if source['id'] == target['id']:
            delta = target['station']-source['station']
            return delta if 0 <= delta <= limit else None
        queue = [(source['length']-source['station'], source['id'])]
        visited = {}
        while queue:
            distance, ident = heapq.heappop(queue)
            if distance > limit or distance >= visited.get(ident, math.inf):
                continue
            visited[ident] = distance
            for nxt in self.lanes[ident]['following']:
                if nxt not in self.lanes:
                    continue
                if nxt == target['id']:
                    result = distance+target['station']
                    return result if result <= limit else None
                length = project(self.lanes[nxt]['center'], 0, 0)['length']
                heapq.heappush(queue, (distance+length, nxt))
        return None

    def relative(self, ego, ambulance, x, y, limit=500.):
        if ego['id'] == ambulance['id']:
            return ambulance['station']-ego['station']
        if ambulance['id'] in self.lanes[ego['id']]['adjacent']:
            p = project(self.lanes[ego['id']]['center'], x, y)
            if p['distance'] < 8 and abs(math.remainder(p['yaw']-ambulance['yaw'], 2*math.pi)) < .6:
                return p['station']-ego['station']
        def references(match, px, py):
            yield match
            for ident in self.lanes[match['id']]['adjacent']:
                if ident not in self.lanes:
                    continue
                p = project(self.lanes[ident]['center'], px, py)
                if (p['distance'] < 8 and
                        abs(math.remainder(p['yaw']-match['yaw'], 2*math.pi)) < .6):
                    yield dict(p, id=ident)

        # Projecting an ambulance onto a directly adjacent lane can connect its
        # upstream segment to the ego route without inventing a lateral path.
        candidates = []
        for reference in references(ambulance, x, y):
            ahead = self.forward(ego, reference, limit)
            behind = self.forward(reference, ego, limit)
            if ahead is not None and behind is not None:
                return None
            if ahead is not None:
                candidates.append(ahead)
            if behind is not None:
                candidates.append(-behind)
        if not candidates:
            return None
        if min(candidates) < -2 and max(candidates) > 2:
            return None
        if max(candidates)-min(candidates) > 5:
            return None
        return sum(candidates)/len(candidates)
