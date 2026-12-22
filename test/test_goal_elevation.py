"""Route-goal elevation (2026-12-03): Mission Planner gives the refuge goal the
height of the route road lanelet; edney_fhwa's shoulder slopes 0.155 m lower."""
import math
from types import SimpleNamespace as NS

import pytest

from cuip_v2x_emergency_yield.native_bridge import road_elevations, same_requested_goal
from cuip_v2x_emergency_yield.native_safety import elevation_at, target_pose


def pose(x=1., y=2., z=-1.9546, yaw=2.727):
    return dict(position=dict(x=x, y=y, z=z), orientation=dict(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2)))


ROAD = dict(center=[[0., 0.], [10., 0.]], center3d=[[0., 0., -1.797], [10., 0., -1.797]])
SHOULDER = dict(center=[[0., -3.], [10., -3.]], center3d=[[0., -3., -1.90], [10., -3., -2.00]])


def test_elevation_interpolates_along_the_centerline():
    assert elevation_at(SHOULDER, 5., -3.) == pytest.approx(-1.95)
    assert elevation_at(ROAD, 5., -3.) == pytest.approx(-1.797)
    assert target_pose(dict(target=dict(x=5., y=-3., yaw=0.)), SHOULDER)['position']['z'] == pytest.approx(-1.95)


@pytest.mark.parametrize('lane', [dict(center=[[0, 0], [1, 0]]), dict(center=[[0, 0], [1, 0]], center3d=[[0, 0, math.nan], [1, 0, 0]])])
def test_missing_or_nonfinite_elevation_raises(lane):
    with pytest.raises(ValueError):
        elevation_at(lane, 0., 0.)


def test_published_goal_at_road_height_matches_only_with_the_road_alternative():
    requested, published = pose(z=-1.9546), pose(z=-1.797)
    assert not same_requested_goal(published, requested, .1)
    assert same_requested_goal(published, requested, .1, (-1.797,))
    assert not same_requested_goal(published, requested, .1, (-1.5,))          # unrelated height
    assert not same_requested_goal(published, requested, .1, (math.nan,))


def test_horizontal_or_heading_change_is_never_excused_by_elevation():
    assert not same_requested_goal(pose(x=1.001, z=-1.797), pose(), .1, (-1.797,))
    assert not same_requested_goal(pose(yaw=2.7, z=-1.797), pose(), .1, (-1.797,))


def test_road_elevation_of_the_candidate_road():
    node = NS(shoulder_search=NS(geometry=NS(lanes={7: ROAD})))
    assert road_elevations(node, dict(road_lanelet_id=7), 5., -3.) == pytest.approx((-1.797,))
    assert road_elevations(node, dict(road_lanelet_id=8), 5., -3.) == ()             # unknown road
    assert road_elevations(NS(shoulder_search=NS(geometry=NS(lanes={7: dict(center=ROAD['center'])}))),
                           dict(road_lanelet_id=7), 5., -3.) == ()                  # older observer: no road z
