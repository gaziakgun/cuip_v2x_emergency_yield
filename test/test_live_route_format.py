"""Autoware 0.48 publishes preferred_primitive with an empty primitive_type.

Recorded from the live /planning/mission_planning/route on 2026-11-15: every
segment's preferred_primitive has primitive_type '' while the same lanelet ID
appears in primitives with primitive_type 'lane'.
"""
import copy

import pytest
from builtin_interfaces.msg import Time

from cuip_v2x_emergency_yield.native_mission import Mission
from cuip_v2x_emergency_yield.routing_adapter import request_message

LIVE_SEGMENTS = [(-530, [-530]), (-1428, [-1428]), (-566, [-565, -566]),
                 (-8005, [-8003, -8005]), (-8006, [-8004, -8006])]


def pose(x=0.):
    return dict(position=dict(x=x, y=0., z=0.), orientation=dict(x=0., y=0., z=0., w=1.))


def live_route():
    return dict(header=dict(frame_id='map', stamp=dict(sec=1, nanosec=0)),
                start_pose=pose(), goal_pose=pose(390.), allow_modification=False,
                uuid=dict(uuid=[53, 187, 124, 246, 49, 46, 130, 170, 159, 1, 241, 203, 123, 152, 204, 173]),
                segments=[dict(preferred_primitive=dict(id=preferred, primitive_type=''),
                               primitives=[dict(id=i, primitive_type='lane') for i in ids])
                          for preferred, ids in LIVE_SEGMENTS])


def test_live_route_is_captured_as_the_original_mission():
    mission = Mission.capture(live_route())
    assert mission.identity and mission.data() == live_route()


def test_return_request_from_the_live_route_keeps_preferred_and_alternatives():
    mission = Mission.capture(live_route())
    request = request_message('return', mission.remaining(-566), Time(sec=5))
    assert [s.preferred.id for s in request.segments] == [-566, -8005, -8006]
    assert [s.preferred.type for s in request.segments] == ['lane']*3
    assert [[a.id for a in s.alternatives] for s in request.segments] == [[-565], [-8003], [-8004]]
    assert request.goal.position.x == 390.


def test_return_matches_the_route_autoware_republishes():
    mission = Mission.capture(live_route())
    returned = live_route(); returned['segments'] = returned['segments'][2:]
    assert mission.matches_return(returned, -566)


@pytest.mark.parametrize('fault', ['preferred_missing', 'preferred_twice', 'not_lane', 'preferred_typed_other'])
def test_malformed_preferred_primitive_is_still_rejected(fault):
    route = live_route()
    segment = route['segments'][2]
    if fault == 'preferred_missing':
        segment['primitives'] = [dict(id=-565, primitive_type='lane')]
    elif fault == 'preferred_twice':
        segment['primitives'].append(dict(id=-566, primitive_type='lane'))
    elif fault == 'not_lane':
        segment['primitives'][1]['primitive_type'] = 'crosswalk'
    else:
        segment['preferred_primitive']['primitive_type'] = 'crosswalk'
    with pytest.raises(ValueError, match='invalid original route primitive'):
        Mission.capture(route)


@pytest.mark.parametrize('primitives', [[dict(id=-565, primitive_type='lane')],
                                        [dict(id=-566, primitive_type='lane')]*2])
def test_return_request_refuses_an_ambiguous_preferred_primitive(primitives):
    data = dict(goal=pose(390.), allow_goal_modification=False,
                segments=[dict(preferred_primitive=dict(id=-566, primitive_type=''), primitives=primitives)])
    with pytest.raises(ValueError, match='exactly one'):
        request_message('return', data, Time(sec=5))


def test_typed_preferred_primitive_still_works():
    route = live_route()
    for segment in route['segments']:
        segment['preferred_primitive']['primitive_type'] = 'lane'
    assert Mission.capture(copy.deepcopy(route)).data() == route


def test_return_set_after_clear_matches_despite_typed_preferred_and_reordered_alternatives():
    # Live 2026-11-16 after clear_route + set_route: preferred typed 'lane' and the
    # alternatives listed preferred-first; still the same route sections.
    mission = Mission.capture(live_route())
    returned = live_route(); returned['segments'] = copy.deepcopy(returned['segments'][3:])
    for segment in returned['segments']:
        segment['preferred_primitive']['primitive_type'] = 'lane'
        segment['primitives'].reverse()
    assert mission.matches_return(returned, -8005)
    # A different section, an extra/missing alternative or another goal still fails.
    for mutate in (lambda r: r['segments'][0]['preferred_primitive'].update(id=-8003),
                   lambda r: r['segments'][0]['primitives'].append(dict(id=-9999, primitive_type='lane')),
                   lambda r: r['segments'][1]['primitives'].pop(),
                   lambda r: r['segments'].pop(),
                   lambda r: r['goal_pose']['position'].update(x=391.)):
        changed = copy.deepcopy(returned); mutate(changed)
        assert not mission.matches_return(changed, -8005)
