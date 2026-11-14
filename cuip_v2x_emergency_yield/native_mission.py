"""Immutable mission preservation and native-route ownership checks; no ROS calls."""
import copy
import hashlib
import json
import math
from dataclasses import dataclass


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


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
            if preferred not in segment['primitives'] or preferred.get('primitive_type') != 'lane':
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
        return (route.get('goal_pose') == expected['goal'] and
                route.get('segments') == expected['segments'] and
                bool(route.get('allow_modification', False)) == expected['allow_goal_modification'])

