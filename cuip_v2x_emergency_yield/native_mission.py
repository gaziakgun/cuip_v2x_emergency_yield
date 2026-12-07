"""Immutable mission preservation and native-route ownership checks; no ROS calls."""
import copy
import hashlib
import json
import math
from dataclasses import dataclass


# A message may carry the next simulation tick before this node's clock has
# advanced to it. The bound is one 0.05 s tick; the simulator's clock steps of
# 0.050000001 s must not turn that tick into a rejection, hence the 1 us margin.
# Default for the future_stamp_tolerance_s parameter. Inputs can carry stamps a
# few sim ticks ahead of the node clock: each node cycle takes ~0.2 s and the
# node's own /clock update is processed after the data (measured 2 ticks, 0.1 s,
# live on 2026-11-15). 0.2 s is twice that; a real clock-source mismatch is far
# larger. Validated at startup to at most MAX_FUTURE_STAMP_TOLERANCE_S.
FUTURE_STAMP_TOLERANCE_S = .2
MAX_FUTURE_STAMP_TOLERANCE_S = .5
# Added to the tolerance in every comparison: the sim clock steps 0.050000001 s.
STAMP_ROUNDING_S = 1e-6


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


def same_segments(published, expected):
    """Same route sections: preferred lanelet IDs in order and the same set of
    (id, type) primitives per section. Autoware republishes a set route with the
    preferred primitive typed 'lane' (the planning route leaves it '') and may
    reorder alternatives (2026-11-16, after set_route); neither changes the route.
    """
    try:
        if len(published) != len(expected):
            return False
        for a, b in zip(published, expected):
            if a['preferred_primitive']['id'] != b['preferred_primitive']['id']:
                return False
            if (sorted((p['id'], p['primitive_type']) for p in a['primitives']) !=
                    sorted((p['id'], p['primitive_type']) for p in b['primitives'])):
                return False
        return True
    except (KeyError, TypeError):
        return False


def route_id(route):
    data = copy.deepcopy(route)
    data.pop('header', None)
    return digest(data)


def valid_pose(pose):
    try:
        p, q = pose['position'], pose['orientation']
        return (all(math.isfinite(p[k]) for k in ('x', 'y', 'z')) and
                all(math.isfinite(q[k]) for k in ('x', 'y', 'z', 'w')) and
                abs(sum(q[k]**2 for k in ('x', 'y', 'z', 'w'))-1.) < .01)
    except (KeyError, TypeError, ValueError):
        return False


def same_goal(published, expected):
    """Exact destination coordinates, equivalent orientation at float32 precision.

    Autoware's tf2 conversion rounds a restored quaternion through float32
    (observed yaw change 1.2e-8 rad). Normalize only for comparison; the saved
    mission and outgoing request retain the original values.
    """
    if not valid_pose(published) or not valid_pose(expected):
        return False
    if published['position'] != expected['position']:
        return False
    a=[published['orientation'][k] for k in ('x','y','z','w')]
    b=[expected['orientation'][k] for k in ('x','y','z','w')]
    na,nb=math.sqrt(sum(v*v for v in a)),math.sqrt(sum(v*v for v in b))
    sign=1. if sum(x*y for x,y in zip(a,b)) >= 0 else -1.
    return max(abs(x/na-sign*y/nb) for x,y in zip(a,b)) <= 2.**-23


@dataclass(frozen=True)
class Mission:
    # Serialized bytes prevent mutations through aliases to a ROS message or dict.
    payload: str
    identity: str

    @classmethod
    def capture(cls, route):
        if (not route or route.get('header', {}).get('frame_id') != 'map' or
                not route.get('segments') or not valid_pose(route.get('goal_pose', {}))):
            raise ValueError('original mission unavailable/invalid')
        uuid=route.get('uuid',{}).get('uuid',[])
        if len(uuid)!=16 or not any(uuid) or any(type(v) is not int or not 0<=v<=255 for v in uuid):
            raise ValueError('original mission UUID unavailable/invalid')
        ids = []
        for segment in route['segments']:
            preferred = segment['preferred_primitive']
            # Autoware's Mission Planner publishes preferred_primitive with an
            # empty primitive_type; the type is on the matching primitives entry.
            matches = [p for p in segment['primitives'] if p.get('id') == preferred.get('id')]
            if (len(matches) != 1 or matches[0].get('primitive_type') != 'lane'
                    or preferred.get('primitive_type') not in ('', 'lane')):
                raise ValueError('invalid original route primitive')
            ids.append(preferred['id'])
        if len(set(ids)) != len(ids):
            raise ValueError('ambiguous repeated original route sections')
        return cls(json.dumps(route, sort_keys=True, allow_nan=False), route_id(route))

    def data(self):
        return json.loads(self.payload)

    def remaining(self, road_id):
        route = self.data()
        indices = [i for i, s in enumerate(route['segments']) if s['preferred_primitive']['id'] == road_id]
        if len(indices) != 1:
            raise ValueError('return anchor is not a unique original preferred route section')
        # Preserve every remaining preferred primitive AND every alternative.
        return dict(goal=route['goal_pose'], segments=route['segments'][indices[0]:],
                    allow_goal_modification=bool(route.get('allow_modification', False)))

    def matches_return(self, route, road_id):
        expected = self.remaining(road_id)
        return (same_goal(route.get('goal_pose', {}), expected['goal']) and
                same_segments(route.get('segments'), expected['segments']) and
                bool(route.get('allow_modification', False)) == expected['allow_goal_modification'])

