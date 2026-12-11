"""Nearby shoulders only: max_shoulder_distance_m, target_distance_policy and
approach_speed_mps (2026-12-03). Screening tests are ROS-free; the node tests use
the mocked ROS boundary of test_native_node (no DDS, no RPC)."""
import pytest

from cuip_v2x_emergency_yield.native_pull_over import NativePullOver
from cuip_v2x_emergency_yield.shoulder_search import SearchConfig, ShoulderSearch

from test_shoulder_search import limits, motion, snapshot
from test_native_node import boundary, prepare_route_observer  # noqa: F401
import test_native_pull_over as native

# Shoulder 10 spans x = 100..190 beside road 1; its usable segment starts at
# x = 100 + rear 1.13 + margin 0.3 = 101.43.


def screen(ego_x=0., speed=3., window=None, **config):
    lim = limits()
    if window:
        lim['goal_search_forward'] = window
    return ShoulderSearch(snapshot(), SearchConfig(**config)).evaluate(
        route_ids=[1, 2], ego=(ego_x, 0., 0., speed), goal=(490., 0.), motion=motion(),
        limits=lim, obstacles=[])


def row(result):
    return next(r for r in result['candidates'] if r['lanelet_id'] == 10)


def test_candidate_beyond_the_maximum_shoulder_distance_is_too_far():
    result = screen(max_shoulder_distance_m=100.)
    assert row(result)['usable_start_route_distance_m'] == pytest.approx(101.43, abs=.01)
    assert 'too_far' in row(result)['rejection_reasons'] and result['selected'] is None
    assert screen(max_shoulder_distance_m=102.)['selected']['lanelet_id'] == 10


def test_shoulder_that_already_started_counts_from_zero():
    result = screen(ego_x=120., max_shoulder_distance_m=30., target_distance_policy='goal_planner_request',
                    window=40.)
    assert row(result)['usable_start_route_distance_m'] == 0.
    assert 'too_far' not in row(result)['rejection_reasons']


def test_legacy_prepare_length_puts_the_target_100_m_ahead():
    result = screen(ego_x=60., window=40.)
    assert result['selected'] and result['route_distance_m'] >= 100.


def test_goal_planner_request_policy_selects_the_nearest_admissible_target():
    result = screen(ego_x=60., target_distance_policy='goal_planner_request', window=40.)
    timing = next(c for c in row(result)['safety_checks']['pre_arrival_timing']['validations']
                  if 'minimum_target_distance_m' in c.get('evidence', {})) \
        if 'validations' in row(result)['safety_checks']['pre_arrival_timing'] else \
        row(result)['safety_checks']['pre_arrival_timing']['evidence']
    # 1.2 x 3^2/2 + 20 = 25.4 m; the shoulder's first fit is ~42 m ahead.
    assert timing['minimum_target_distance_m'] == pytest.approx(25.4)
    assert timing['target_selection_rule'] == 'nearest_goal_planner_forward_window'
    assert 40. < result['route_distance_m'] < 45.


@pytest.mark.parametrize('approach,expected', [(3., (121.-9.)/2+1.2*4.5+20.), (0., 1.2*60.5+20.)])
def test_minimum_target_distance_includes_the_comfortable_deceleration(approach, expected):
    # Ego at 11 m/s, Goal Planner maximum_deceleration 1.0 m/s^2.
    result = screen(ego_x=40., speed=11., target_distance_policy='goal_planner_request', window=40.,
                    approach_speed_mps=approach)
    assert result['selected'] and result['route_distance_m'] >= expected
    assert result['route_distance_m'] < expected+3.


def test_too_close_shoulder_is_rejected_at_high_speed():
    # Ego 11 m/s already beside the shoulder: 92.6 m needed, its last fit is ~75 m ahead.
    result = screen(ego_x=110., speed=11., target_distance_policy='goal_planner_request', window=40.,
                    approach_speed_mps=0., max_shoulder_distance_m=60.)
    assert result['selected'] is None
    assert 'insufficient_time_or_prepare_distance' in row(result)['rejection_reasons']


@pytest.mark.parametrize('kw', [dict(target_distance_policy='closest'), dict(approach_speed_mps=-1.),
                                dict(max_shoulder_distance_m=0.)])
def test_invalid_nearby_configuration_is_rejected(kw):
    with pytest.raises(ValueError):
        SearchConfig(**kw)


def test_no_candidate_at_trigger_goes_to_the_in_lane_stop_without_a_route_request():
    f = NativePullOver()
    f.step(0., native.observation(candidate={}, candidate_verified=False, blocker='no_runtime_safe_shoulder_candidate'))
    commands = [f.step(t, native.observation(sample_time=t, candidate={}, candidate_verified=False,
                                             blocker='no_runtime_safe_shoulder_candidate'))
                for t in (.5, .8, 1.1)]
    assert f.state == 'FALLBACK_STOP' and not f.route_attempted and f.mission is None
    assert all(c.kind in ('none', 'request_stop') for c in commands)
    assert 'no_runtime_safe_shoulder_candidate' in f.reason


@pytest.mark.parametrize('speed,published', [(3., 3.), (5.5, 5.5), (0., None)])
def test_approach_speed_parameter_sets_or_omits_the_velocity_limit(boundary, monkeypatch, speed, published):
    from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
    from cuip_v2x_emergency_yield.routing_adapter import Outcome
    import test_deployment_completion as harness
    boundary.overrides.update({'native_pull_over.enabled': True, 'native_pull_over.dry_run': False,
                               'native_pull_over.route_actions_enabled': True, 'execute_actions': True,
                               'pull_over.approach_speed_mps': speed})
    harness.sim_clock(monkeypatch)
    node = EmergencyYieldNode(); prepare_route_observer(node, boundary)
    limits_pub = boundary.pubs['/planning/scenario_planning/max_velocity_candidates']
    f = node.native.policy; f.session = 1
    node.native.router.ledger['1:pull_over'] = Outcome('1:pull_over', 'pull_over', 'accepted', 0.)
    node.update_velocity_limit(True)
    if published is None:
        assert not limits_pub and node.velocity_limit is None and not node.own_velocity_limit
    else:
        assert limits_pub[-1].max_velocity == pytest.approx(published) and node.velocity_limit == published
