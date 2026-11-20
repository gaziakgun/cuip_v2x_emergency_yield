"""Ambulance behind the route start, and refuge timing with the ego driving on.

The map reproduces the live CARLA case: the route starts 81.5 m behind the ego,
the ambulance is 25 m before the route start in the left lane, an oncoming lane
lies on its other side, and the refuge is further along the route.
"""
import math
from types import SimpleNamespace as NS

import pytest

from cuip_v2x_emergency_yield.shoulder_search import ShoulderSearch, available_time, relative_motion
from test_shoulder_search import lane, limits

EGO = NS(x=81.5, y=0.)


def live_map(diamond=False):
    lanes = {
        '1': lane(0, 117, 0, [2]),                 # route start, ego lane (-530)
        '2': lane(117, 400, 0, [], [10]),          # route continues; refuge beside it
        '3': lane(0, 117, 3.5),                    # left lane beside the route start (-529)
        '4': lane(-16, 0, 0, [1]),                 # connector into the route start (-1411)
        '5': lane(-70, -16, 0, [4]),               # upstream ego lane (-384)
        '6': lane(-70, -16, 3.5, [7]),             # upstream left lane (-383)
        '7': lane(-16, 0, 3.5, [3]),               # connector into the left lane (-1410)
        '8': lane(-70, 400, 6.85),                 # oncoming lane on the far side (-79)
    }
    lanes['8']['center'].reverse()
    for a, b in (('1', '3'), ('5', '6')):
        lanes[a]['adjacent'], lanes[b]['adjacent'] = [int(b)], [int(a)]
    if diamond:
        # Lanelet 11 reaches the route start directly and through connector 12:
        # two route stations for the same lanelet.
        lanes['11'] = lane(-130, -70, 0, [5, 12])
        lanes['12'] = lane(-75, -16, -0.2, [4])
    shoulder = dict(center=[[230, -3.5], [300, -3.5]],
                    polygon=[[230, -1.5], [300, -1.5], [300, -5.5], [230, -5.5]],
                    left=[[230, -1.5], [300, -1.5]], right=[[230, -5.5], [300, -5.5]])
    return dict(valid=True, frame_id='map', shoulder_count=1, crosswalks=[], lanes=lanes,
                shoulders={'10': shoulder})


def motion_at(x, y, vx, *, ego_speed=0., source=None, route_ids=(1, 2)):
    track = NS(x=x, y=y, vx=vx, vy=0., speed=abs(vx), reliable=True)
    search = ShoulderSearch(source or live_map())
    return relative_motion(search, track, EGO, 0., ego_speed, math.hypot(x-EGO.x, y-EGO.y),
                           route_ids=list(route_ids))


# ---------------------------------------------------------------- behind the route start

@pytest.mark.parametrize('y,lane_name', [(3.5, 'left lane, via the adjacent lane'), (0., 'ego lane')])
def test_ambulance_before_the_route_start_is_measured_along_the_road(y, lane_name):
    result = motion_at(-25., y, 4.5)
    assert result['reliable'] and result['reason'] == '', lane_name
    assert result['converging'] and result['approaching_from_behind']
    assert result['longitudinal_m'] == pytest.approx(-106.5, abs=.01)
    assert result['closing_speed_mps'] == pytest.approx(4.5)


def test_upstream_measurement_matches_the_same_position_on_the_route():
    # Same 106.5 m gap whether the ambulance is upstream or the route had begun there.
    upstream = motion_at(-25., 0., 4.5)
    source = live_map()
    source['lanes']['1'] = lane(-70, 117, 0, [2])
    source['lanes']['1']['adjacent'] = []       # lane 3 does not extend back to x=-25
    for overlapping in ('4', '5'):              # now part of lanelet 1 itself
        del source['lanes'][overlapping]
    source['lanes']['6']['adjacent'] = []
    on_route = motion_at(-25., 0., 4.5, source=source)
    assert on_route['reliable'], on_route['reason']
    assert upstream['longitudinal_m'] == pytest.approx(on_route['longitudinal_m'], abs=.01)
    assert upstream['conflict_time_s'] == pytest.approx(on_route['conflict_time_s'])


@pytest.mark.parametrize('vx,reason', [(-4.5, 'ambulance_heading_incompatible'),   # driving away behind
                                       (0., 'relative_motion_speed_below_minimum')])
def test_upstream_ambulance_that_is_not_approaching_is_still_rejected(vx, reason):
    result = motion_at(-25., 3.5, vx)
    assert result['reason'] == reason and not result['converging'] and result['conflict_time_s'] is None


def test_ambulance_on_the_oncoming_lane_is_never_taken_as_the_route():
    result = motion_at(-25., 6.85, -4.5)
    assert not result['converging']


def test_route_without_upstream_is_unchanged_when_no_route_is_given():
    track = NS(x=-25., y=0., vx=4.5, vy=0., speed=4.5, reliable=True)
    result = relative_motion(ShoulderSearch(live_map()), track, EGO, 0., 0., 106.5)
    assert not result['reliable']


def test_lanelet_reached_by_paths_of_different_length_is_ambiguous():
    result = motion_at(-100., 0., 4.5, source=live_map(diamond=True))
    assert not result['reliable'] and result['reason'] == 'relative_motion_geometry_ambiguous'
    # Lanelets on a single path are unaffected.
    assert motion_at(-25., 0., 4.5, source=live_map(diamond=True))['converging']


def test_upstream_walk_stops_at_the_reach_the_straight_line_distance_allows():
    # Ambulance 10 m from the ego but on lanelet 6, about 100 m upstream by road:
    # the arc is far longer than 1.2 x 10 m + 5 m, so it is not this road.
    source = live_map()
    source['lanes']['6'] = lane(70, 90, 3.5, [7])
    source['lanes']['6']['center'] = [[70, 3.5], [90, 3.5]]
    result = motion_at(85., 3.5, 4.5, source=source)
    assert not (result['converging'] and result['longitudinal_m'] < -50)


# ---------------------------------------------------------------- refuge timing

def screen(motion, ego_speed=0.):
    return ShoulderSearch(live_map()).evaluate([1, 2], (EGO.x, EGO.y, 0., ego_speed), (390., 0.),
                                               motion, limits(), [])


def test_stopped_ego_with_the_live_ambulance_speed_gets_a_refuge():
    motion = motion_at(-60., 3.5, 4.5)              # 141.6 m behind along the road
    assert motion['converging']
    result = screen(motion)
    row = result['candidates'][0]
    assert result['selected'] is not None, row['rejection_reasons']
    assert result['selected']['lanelet_id'] == 10
    # Required: drive at 3 m/s + accelerate from 0 + no braking term + shift + 5 s margin.
    distance = result['selected']['route_distance_m']
    assert distance >= 100.
    expected = distance/3. + 3./1. + 0. + 20./3. + 5.
    assert result['selected']['estimated_required_time_s'] == pytest.approx(expected)
    # The ambulance catches the ego driving at 3 m/s after 141.6 / (4.5 - 3) s.
    assert row['available_time_s'] == pytest.approx(141.6/1.5, rel=1e-3)
    assert row['safety_checks']['pre_arrival_timing']['status'] == 'OK'


@pytest.mark.parametrize('vx', [12., 20.])
def test_fast_ambulance_from_behind_is_reported_late_but_not_rejected(vx):
    result = screen(motion_at(-60., 3.5, vx))
    row = result['candidates'][0]
    assert result['selected'] is not None and row['rejection_reasons'] == []
    timing = row['safety_checks']['pre_arrival_timing']
    assert timing['status'] == 'OK' and timing['evidence']['ambulance_timing'] == 'insufficient'


def test_head_on_ambulance_closes_at_its_speed_plus_the_ego_speed():
    motion = motion_at(390., 0., -10.)
    assert motion['approaching_from_ahead']
    gap = min(motion['distance_m'], abs(motion['longitudinal_m']))
    row = screen(motion)['candidates'][0]
    assert row['available_time_s'] == pytest.approx(gap/(10.+3.))
    # 23.7 s is not enough: reported, never used to reject.
    assert screen(motion)['selected'] is not None
    assert row['safety_checks']['pre_arrival_timing']['evidence']['ambulance_timing'] == 'insufficient'


def test_stationary_ego_conflict_time_is_kept_as_evidence():
    motion = motion_at(-60., 3.5, 4.5)
    result = screen(motion)
    timing = result['candidates'][0]['safety_checks']['pre_arrival_timing']['evidence']
    assert timing['stationary_ego_conflict_time_s'] == pytest.approx(motion['conflict_time_s'])
    assert timing['available_time_s'] > timing['stationary_ego_conflict_time_s']


# ---------------------------------------------------------------- available_time

BEHIND = dict(approaching_from_behind=True, approaching_from_ahead=False, conflict_time_s=30.,
              closing_speed_mps=4.5, distance_m=150., longitudinal_m=-150.)


def test_available_time_behind_and_head_on():
    assert available_time(BEHIND, 0., 3.) == pytest.approx(150./1.5)
    # The ego already driving at 4 m/s: the ambulance moves at 8.5 along the route.
    assert available_time(dict(BEHIND, closing_speed_mps=4.5), 4., 3.) == pytest.approx(150./5.5)
    ahead = dict(BEHIND, approaching_from_behind=False, approaching_from_ahead=True,
                 closing_speed_mps=-10., longitudinal_m=150.)
    assert available_time(ahead, 0., 3.) == pytest.approx(150./13.)


def test_slower_ambulance_is_capped_not_infinite():
    slow = dict(BEHIND, closing_speed_mps=2.)
    assert available_time(slow, 0., 3.) == pytest.approx(150./.1)
    assert math.isfinite(available_time(slow, 0., 3.))


@pytest.mark.parametrize('missing', ['closing_speed_mps', 'distance_m', 'longitudinal_m'])
def test_partial_evidence_falls_back_to_the_stationary_ego_time(missing):
    motion = dict(BEHIND); motion.pop(missing)
    assert available_time(motion, 0., 3.) == 30.
    motion[missing] = math.nan
    assert available_time(motion, 0., 3.) == 30.


def test_no_conflict_time_or_no_direction_gives_no_available_time():
    assert available_time(dict(BEHIND, conflict_time_s=None), 0., 3.) is None
    assert available_time(dict(BEHIND, approaching_from_behind=False), 0., 3.) is None
