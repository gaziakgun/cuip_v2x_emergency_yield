"""Shoulder eligibility rules (2026-12-03): boundary line types, turn_direction,
intersection proximity and crossing roads. ROS-free."""
import copy

import pytest

from cuip_v2x_emergency_yield.shoulder_rules import (
    apply_map_rules, boundary_verdict, crossing_road, distance_to_feature, intersection_conflict,
    turn_verdict, DEFAULT_ALLOWED_BOUNDARY_SUBTYPES as SUB, DEFAULT_ALLOWED_BOUNDARY_TYPES as TYPES,
    DEFAULT_REJECTED_BOUNDARY_TYPES as REJECTED)
from cuip_v2x_emergency_yield.shoulder_search import SearchConfig, ShoulderSearch

import test_shoulder_search as base


def verdict(kind, subtype=''):
    return boundary_verdict(dict(type=kind, subtype=subtype), TYPES, SUB, REJECTED)


# ---------------------------------------------------------------- line types

@pytest.mark.parametrize('kind', ['line_thin', 'line_thick'])
@pytest.mark.parametrize('subtype', ['solid', 'dashed'])
def test_painted_lines_solid_or_dashed_may_be_crossed(kind, subtype):
    assert verdict(kind, subtype) == (True, '')


@pytest.mark.parametrize('kind', ['line_thin', 'line_thick'])
@pytest.mark.parametrize('subtype', ['solid_solid', 'dashed_solid', 'solid_dashed', '', 'unknown'])
def test_other_painted_subtypes_are_rejected(kind, subtype):
    ok, reason = verdict(kind, subtype)
    assert not ok and reason == f'shoulder_boundary_subtype_not_allowed:{kind}/{subtype or "none"}'


@pytest.mark.parametrize('kind', ['road_border', 'curbstone', 'guard_rail', 'wall', 'fence'])
@pytest.mark.parametrize('subtype', ['', 'high', 'low', 'solid'])
def test_physical_barriers_are_rejected(kind, subtype):
    assert verdict(kind, subtype) == (False, f'shoulder_boundary_physical_barrier:{kind}')


def test_virtual_boundary_is_rejected():
    assert verdict('virtual', 'solid') == (False, 'shoulder_boundary_virtual:virtual')


@pytest.mark.parametrize('kind', ['keepout', 'stop_line', 'zebra_marking', 'pedestrian_marking', 'bike_marking'])
def test_other_listed_rejected_types(kind):
    assert verdict(kind, 'solid') == (False, f'shoulder_boundary_rejected_type:{kind}')


@pytest.mark.parametrize('kind', ['parking_lot', 'traffic_sign', 'light_bulbs', 'mystery'])
def test_unlisted_types_fail_closed(kind):
    assert verdict(kind, 'solid') == (False, f'shoulder_boundary_type_not_allowed:{kind}')


@pytest.mark.parametrize('boundary', [None, {}, dict(type=''), dict(subtype='solid'), 'line_thin'])
def test_missing_type_is_unknown(boundary):
    assert boundary_verdict(boundary, TYPES, SUB, REJECTED) == (False, 'shoulder_boundary_type_unknown')


def test_type_lists_are_configurable():
    ok, _ = boundary_verdict(dict(type='curbstone', subtype='low'), ('line_thin', 'curbstone'), ('low',), ('wall',))
    assert ok
    assert not boundary_verdict(dict(type='line_thin', subtype='dashed'), ('line_thick',), SUB, REJECTED)[0]


@pytest.mark.parametrize('kw', [dict(allowed_boundary_types=('line_thin',), rejected_boundary_types=('line_thin',)),
                                dict(allowed_boundary_types=()), dict(allowed_boundary_subtypes=()),
                                dict(rejected_turn_directions=('straight',)), dict(allowed_boundary_types='line_thin'),
                                dict(intersection_clearance_m=0.), dict(rejected_boundary_types=('',))])
def test_invalid_rule_configuration_is_rejected(kw):
    with pytest.raises(ValueError):
        SearchConfig(**kw)


def test_lists_from_ros_parameters_become_tuples():
    c = SearchConfig(allowed_boundary_types=['line_thin'], rejected_turn_directions=['left'])
    assert c.allowed_boundary_types == ('line_thin',) and c.rejected_turn_directions == ('left',)


# ---------------------------------------------------------------- turn_direction

@pytest.mark.parametrize('value,reason', [
    (None, ''), ('', ''), ('straight', ''),
    ('left', 'turn_direction_left'), ('right', 'turn_direction_right'),
    ('uturn', 'turn_direction_unknown:uturn'), ('Straight', 'turn_direction_unknown:Straight'),
])
def test_turn_direction_values(value, reason):
    lane = {} if value is None else dict(turn_direction=value)
    assert turn_verdict(lane, ('left', 'right')) == reason


def test_intersection_area_reference_rejects_even_when_straight():
    assert turn_verdict(dict(turn_direction='straight', intersection_area='42'), ('left', 'right')) == \
        'intersection_area_lanelet'


def test_rejected_turn_directions_are_configurable():
    assert turn_verdict(dict(turn_direction='right'), ('left',)) == ''


# ---------------------------------------------------------------- snapshot normalisation

def raw_snapshot(boundary=('line_thin', 'dashed'), turn='straight', shoulder_turn='', extra_lanes=None,
                 areas=(), stop_lines=()):
    s = base.snapshot()
    for lane in s['lanes'].values():
        lane.pop('right_shoulder_permissions')
        lane.update(turn_direction=turn, intersection_area='')
    s['lanes']['1']['right_shoulder_boundaries'] = {'10': dict(type=boundary[0], subtype=boundary[1])}
    s['shoulders']['10'].update(turn_direction=shoulder_turn, intersection_area='')
    s['lanes'].update(extra_lanes or {})
    s['intersection_areas'] = [list(a) for a in areas]
    s['stop_lines'] = [list(line) for line in stop_lines]
    return s


def crossing_lane(x0, x1, y0=-20., y1=20., turn=''):
    lane = dict(center=[[x0, y0], [x0, y1]], polygon=[[x0, y0], [x1, y0], [x1, y1], [x0, y1]],
                following=[], adjacent=[], right_shoulders=[], turn_direction=turn, intersection_area='')
    return lane


def test_raw_snapshot_is_annotated_with_verdicts_and_features():
    left = base.lane(0, 50, 20)
    left.update(turn_direction='left', intersection_area='')
    s = apply_map_rules(raw_snapshot(extra_lanes={'5': left, '7': crossing_lane(300, 304)},
                                     stop_lines=[[[0, 30], [0, 40]]]), SearchConfig())
    assert s['lanes']['1']['right_shoulder_permissions'] == {'10': True}
    assert s['lanes']['1']['intersection'] is False and s['lanes']['5']['intersection'] is True
    kinds = sorted(f['kind'] for f in s['intersection_features'])
    assert kinds == ['lanelet_conflict_area', 'stop_line']        # the parallel left lane overlaps nothing
    area = next(f for f in s['intersection_features'] if f['kind'] == 'lanelet_conflict_area')
    assert area['lanelets'] == [2, 7]


def test_successor_and_neighbour_overlaps_are_not_conflicts():
    s = raw_snapshot()
    s['lanes']['2']['polygon'] = [[195, -1.5], [500, -1.5], [500, 1.5], [195, 1.5]]   # overlaps its predecessor
    assert apply_map_rules(s, SearchConfig())['intersection_features'] == []


def test_missing_boundary_facts_fail_closed():
    s = raw_snapshot()
    del s['lanes']['1']['right_shoulder_boundaries']
    apply_map_rules(s, SearchConfig())
    assert s['lanes']['1']['right_shoulder_permissions'] == {'10': False}
    assert s['lanes']['1']['right_shoulder_boundary_reasons'] == {'10': 'shoulder_boundary_type_unknown'}


def test_legacy_snapshot_keeps_its_explicit_values():
    s = base.snapshot()
    s['lanes']['1']['intersection'] = True
    before = copy.deepcopy(s['lanes'])
    apply_map_rules(s, SearchConfig())
    assert s['lanes'] == before and s['intersection_features'] == []


# ---------------------------------------------------------------- candidates through the search

def evaluate(s, config=SearchConfig()):
    return ShoulderSearch(s, config).evaluate(route_ids=[1, 2], ego=(0., 0., 0., 3.), goal=(490., 0.),
                                              motion=base.motion(), limits=base.limits(), obstacles=[])


def row(result):
    return next(r for r in result['candidates'] if r['lanelet_id'] == 10)


@pytest.mark.parametrize('kind,subtype', [('line_thin', 'solid'), ('line_thin', 'dashed'),
                                          ('line_thick', 'solid'), ('line_thick', 'dashed')])
def test_shoulder_behind_a_painted_line_is_selected(kind, subtype):
    result = evaluate(raw_snapshot(boundary=(kind, subtype)))
    assert result['selected']['lanelet_id'] == 10 and row(result)['rejection_reasons'] == []


@pytest.mark.parametrize('kind,reason', [
    ('road_border', 'shoulder_boundary_physical_barrier:road_border'),
    ('curbstone', 'shoulder_boundary_physical_barrier:curbstone'),
    ('guard_rail', 'shoulder_boundary_physical_barrier:guard_rail'),
    ('wall', 'shoulder_boundary_physical_barrier:wall'),
    ('fence', 'shoulder_boundary_physical_barrier:fence'),
    ('virtual', 'shoulder_boundary_virtual:virtual'),
    ('mystery', 'shoulder_boundary_type_not_allowed:mystery'),
])
def test_shoulder_behind_a_barrier_or_unknown_line_is_rejected_with_reason(kind, reason):
    result = evaluate(raw_snapshot(boundary=(kind, 'solid')))
    assert result['selected'] is None and reason in row(result)['rejection_reasons']
    assert row(result)['crossing_permission'] is False


@pytest.mark.parametrize('turn,reason', [('straight', None), ('', None), ('left', 'turn_direction_left'),
                                         ('right', 'turn_direction_right'),
                                         ('uturn', 'turn_direction_unknown:uturn')])
def test_turn_direction_of_the_road(turn, reason):
    r = row(evaluate(raw_snapshot(turn=turn)))
    if reason is None:
        assert r['accepted']
    else:
        assert not r['accepted'] and reason in r['rejection_reasons']


@pytest.mark.parametrize('turn,reason', [('straight', None), ('left', 'turn_direction_left'),
                                         ('right', 'turn_direction_right')])
def test_turn_direction_of_the_shoulder(turn, reason):
    r = row(evaluate(raw_snapshot(shoulder_turn=turn)))
    assert r['accepted'] if reason is None else reason in r['rejection_reasons']


def test_straight_tagged_lane_is_no_longer_an_intersection_for_relative_motion():
    s = apply_map_rules(raw_snapshot(), SearchConfig())
    assert not s['lanes']['1']['intersection'] and not s['lanes']['2']['intersection']


# Shoulder 10: x 100..190, y -1.5..-5.5; footprint targets run along y=-3.5.

def test_intersection_area_covering_the_whole_shoulder_rejects_it():
    area = [[90, -10], [200, -10], [200, 5], [90, 5]]
    r = row(evaluate(raw_snapshot(areas=[area])))
    assert not r['accepted'] and 'near_intersection' in r['rejection_reasons']
    assert r['nearest_intersection_feature']['kind'] == 'intersection_area'


def test_intersection_at_one_end_only_moves_the_target_away():
    # Area ends at x=125: footprints within 10 m (x < ~136 + rear) are excluded, later ones remain.
    area = [[80, -10], [125, -10], [125, 5], [80, 5]]
    result = evaluate(raw_snapshot(areas=[area]))
    r = row(result)
    assert r['accepted'] and r['samples_near_intersection'] > 0
    assert r['target']['x']-1.13-.3 >= 125+10-1e-6


@pytest.mark.parametrize('clearance,accepted,near', [(5., True, False), (30., True, True), (120., False, True)])
def test_conflict_area_proximity_uses_the_configured_clearance(clearance, accepted, near):
    # A road crossing the following lane at x=205..209 (15 m beyond the shoulder end).
    r = row(evaluate(raw_snapshot(extra_lanes={'7': crossing_lane(205, 209)}),
                     SearchConfig(intersection_clearance_m=clearance)))
    assert r['accepted'] is accepted and bool(r['samples_near_intersection']) is near
    if near:
        assert r['nearest_intersection_feature']['kind'] == 'lanelet_conflict_area'
    if not accepted:
        assert 'near_intersection' in r['rejection_reasons']


def test_long_parallel_left_tagged_lane_does_not_reject_the_shoulder():
    # edney_fhwa: the opposite-direction approach lane is tagged 'left' along its
    # whole length, 3.6 m from the shoulder; it crosses nothing.
    left = base.lane(100, 190, -10)
    left.update(turn_direction='left', intersection_area='', polygon=[[100, -9], [190, -9], [190, -12], [100, -12]])
    r = row(evaluate(raw_snapshot(extra_lanes={'5': left})))
    assert r['accepted'] and r['samples_near_intersection'] == 0


def test_stop_line_next_to_the_shoulder_is_an_intersection_feature():
    line = [[0, -2], [0, -6]]
    near = [[150, -1.5], [150, -5.5]]   # across the middle of the shoulder
    assert row(evaluate(raw_snapshot(stop_lines=[line])))['accepted']
    r = row(evaluate(raw_snapshot(stop_lines=[near])))
    assert r['samples_near_intersection'] > 0


def test_road_lanelet_crossing_the_shoulder_rejects_the_affected_poses():
    driveway = base.lane(0, 1, 0)
    driveway.update(turn_direction='', intersection_area='', polygon=[[95, -12], [195, -12], [195, -2], [95, -2]])
    r = row(evaluate(raw_snapshot(extra_lanes={'9': driveway})))
    assert not r['accepted'] and 'shoulder_crossed_by_road_lanelet' in r['rejection_reasons']
    assert r['crossing_road_lanelet_id'] == 9


def test_distance_helpers():
    square = [[0, 0], [2, 0], [2, 2], [0, 2]]
    assert distance_to_feature(square, dict(points=[[5, 0], [5, 2]], closed=False)) == 3.
    assert distance_to_feature(square, dict(points=[[1, 1], [1, 5]], closed=False)) == 0.
    assert distance_to_feature(square, dict(points=[[-1, -1], [3, -1], [3, 3], [-1, 3]], closed=True)) == 0.
    assert intersection_conflict(square, [dict(kind='a', points=[[5, 0], [5, 2]], closed=False)], 3.) is None
    assert intersection_conflict(square, [dict(kind='a', points=[[5, 0], [5, 2]], closed=False)], 3.5) == ('a', 3.)
    assert crossing_road(square, {1: dict(polygon=[[1, 1], [9, 1], [9, 9]]), 2: dict(polygon=square)}, 2) == 1


# --- Pruned geometry (2026-12-03): same answers as the brute-force forms --------
import math
import random as _random

from cuip_v2x_emergency_yield.shoulder_rules import nearby_map_context
from cuip_v2x_emergency_yield.shoulder_search import boxed_edges, edges, edges_cross, intersects


def _random_polygon(rng, cx, cy, n, r):
    angles = sorted(rng.uniform(0, 2*math.pi) for _ in range(n))
    return [[cx+r*rng.uniform(.5, 1)*math.cos(a), cy+r*rng.uniform(.5, 1)*math.sin(a)] for a in angles]


def test_edges_cross_matches_all_pairs():
    rng = _random.Random(7)
    for _ in range(400):
        a = _random_polygon(rng, rng.uniform(-5, 5), rng.uniform(-5, 5), 4, 3)
        b = _random_polygon(rng, 0, 0, rng.randint(3, 12), 6)
        brute = any(intersects(p, q, c, d) for p, q in edges(a) for c, d in edges(b))
        assert edges_cross(a, boxed_edges(b)) == brute


def test_edges_cross_touching_collinear_edge_still_counts():
    square = [[0, 0], [2, 0], [2, 2], [0, 2]]
    touching = [[2, .5], [3, .5], [3, 1.5], [2, 1.5]]
    assert edges_cross(touching, boxed_edges(square))


def test_distance_limit_is_exact_below_the_limit():
    rng = _random.Random(11)
    for _ in range(300):
        fp = _random_polygon(rng, 0, 0, 4, 2)
        feature = dict(points=_random_polygon(rng, rng.uniform(-15, 15), rng.uniform(-15, 15), rng.randint(3, 9), 4),
                       closed=rng.random() < .7)
        full = distance_to_feature(fp, feature)
        for limit in (1e-9, 1., 5., 10.):
            pruned = distance_to_feature(fp, feature, limit)
            if full < limit:
                assert pruned == pytest.approx(full, abs=1e-12)
            else:
                assert pruned >= limit


def test_nearby_map_context_keeps_every_feature_within_reach():
    region = [[0, 0], [20, 0], [20, 4], [0, 4]]
    near = dict(kind='stop_line', points=[[25, 2], [26, 2]], closed=False)          # 5 m away
    far = dict(kind='stop_line', points=[[40, 2], [41, 2]], closed=False)           # 20 m away
    lanes = {1: dict(polygon=[[0, 4], [20, 4], [20, 8], [0, 8]]),                    # touching
             2: dict(polygon=[[0, 20], [20, 20], [20, 24], [0, 24]])}                # far
    features, roads = nearby_map_context(region, [near, far], lanes, 10.)
    assert [f['points'] for f in features] == [near['points']]
    assert list(roads) == [1] and roads[1]['bbox'] == (0, 4, 20, 8)
