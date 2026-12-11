"""One-tick-ahead stamps and planner-readiness flicker seen live on 2026-11-15."""
import time
from types import SimpleNamespace as NS

import pytest
from builtin_interfaces.msg import Time
from tier4_planning_msgs.msg import RerouteAvailability

from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
from cuip_v2x_emergency_yield.native_mission import FUTURE_STAMP_TOLERANCE_S
from test_native_node import boundary  # noqa: F401
from test_native_pull_over import observation, requested, pulling

STEP = .050000001          # measured /clock step


def stamped(seconds):
    sec = int(seconds)
    return NS(header=NS(frame_id='map', stamp=Time(sec=sec, nanosec=int(round((seconds-sec)*1e9)))))


def test_default_tolerance_covers_the_measured_two_tick_lag_twice():
    # Live 2026-11-15: inputs stamped exactly 2 ticks ahead of the node clock.
    from cuip_v2x_emergency_yield.native_mission import STAMP_ROUNDING_S
    assert FUTURE_STAMP_TOLERANCE_S == .2 and FUTURE_STAMP_TOLERANCE_S+STAMP_ROUNDING_S > 4*STEP


@pytest.mark.parametrize('ahead,fresh', [(0., True), (STEP, True), (2*STEP, True), (.2, True),
                                         (.2001, False), (5*STEP, False)])
def test_node_freshness_accepts_exactly_one_tick_ahead(boundary, ahead, fresh):
    node = EmergencyYieldNode()
    now = 100.
    assert node.fresh(stamped(now+ahead), time.monotonic(), now) is fresh


@pytest.mark.parametrize('ahead,ready', [(STEP, True), (2*STEP, True), (5*STEP, False)])
def test_planner_readiness_accepts_exactly_one_tick_ahead(boundary, ahead, ready):
    from test_phase1_readiness import ready_node
    boundary.overrides['native_pull_over.enabled'] = True
    node = ready_node(boundary)
    now = 1.
    stamp = now+ahead
    node.native.on_ready(RerouteAvailability(stamp=Time(sec=int(stamp), nanosec=int(round((stamp % 1)*1e9))),
                                             availability=True))
    observed = node.native._make_input(now, node.observe(now))
    assert observed.planner_ready is ready


def test_one_cycle_without_planner_feedback_does_not_end_the_request():
    f = requested()
    assert f.step(.6, observation(sample_time=.6, planner_ready=False)).kind == 'none'
    assert f.state == 'REQUESTING_PULL_OVER'
    f.step(.7, observation(sample_time=.7, rpc_key='1:pull_over', rpc_state='accepted',
                           route_identity='temporary', route_version=2))
    assert f.state == 'PULLING_OVER'


def test_planner_feedback_lost_for_the_grace_time_ends_the_maneuver():
    f = requested()
    f.step(.6, observation(sample_time=.6, planner_ready=False))
    f.step(1.0, observation(sample_time=1.0, planner_ready=False))
    assert f.state == 'REQUESTING_PULL_OVER'
    intent = f.step(1.1, observation(sample_time=1.1, planner_ready=False))
    assert f.state == 'FALLBACK_STOP' and f.reason == 'native planner/readiness feedback lost'
    assert intent.kind == 'request_stop'


def test_grace_restarts_after_feedback_returns():
    f = requested()
    f.step(.6, observation(sample_time=.6, planner_ready=False))
    f.step(.9, observation(sample_time=.9))                       # feedback back
    f.step(1.0, observation(sample_time=1.0, planner_ready=False))
    f.step(1.4, observation(sample_time=1.4, planner_ready=False))
    assert f.state == 'REQUESTING_PULL_OVER' and f.planner_lost_since == 1.0


def test_pulling_over_needs_path_and_trajectory_beyond_the_grace():
    # Since 2026-11-16 a plan loss shorter than planner_feedback_grace_s is
    # tolerated while pulling over; a longer one still falls back.
    f = pulling()
    f.step(.8, observation(sample_time=.8, planner_ready=False, route_identity='temporary'))
    assert f.state == 'PULLING_OVER'
    f.step(.9, observation(sample_time=.9, path_verified=False, route_identity='temporary'))
    assert f.state == 'PULLING_OVER'
    f.step(.9+f.c.planner_feedback_grace_s+1e-3, observation(sample_time=1., path_verified=False,
                                                        route_identity='temporary'))
    assert f.state == 'FALLBACK_STOP'
    assert f.reason.startswith('planner/path/trajectory became unavailable or invalid')
    assert f.operator_hold and f.lateral_move_started
    assert 'no automatic return' in f.reason
    # Restored planner feedback cannot authorize an automatic route restore/return.
    for now in (2., 10., 40.):
        intent = f.step(now, observation(sample_time=now, route_identity='temporary'))
        assert f.state == 'FALLBACK_STOP' and intent.kind not in ('request_return', 'restore_mission')


# ---------------------------------------------------------------- diagnostics only

@pytest.mark.parametrize('ahead,field', [(5*STEP, 'now_minus_stamp_s'), (-1.5, 'now_minus_stamp_s')])
def test_stale_input_is_recorded_with_its_timing(boundary, ahead, field):
    node = EmergencyYieldNode()
    node.stale_inputs = []
    now = 100.
    assert node.fresh(stamped(now+ahead), time.monotonic(), now) is False
    entry, = node.stale_inputs
    assert entry[field] == pytest.approx(-ahead, abs=1e-6)
    assert entry['receipt_age_s'] < 1. and entry['ros_now_s'] == now


def test_old_receipt_is_recorded_and_fresh_input_is_not(boundary):
    node = EmergencyYieldNode()
    node.stale_inputs = []
    assert node.fresh(stamped(100.), time.monotonic(), 100.)
    assert node.stale_inputs == []
    assert node.fresh(stamped(100.), time.monotonic()-1.5, 100.) is False
    assert node.stale_inputs[0]['receipt_age_s'] == pytest.approx(1.5, abs=.05)
    assert node.fresh(None, time.monotonic(), 100.) is False and len(node.stale_inputs) == 1


def test_status_carries_tick_timing_and_never_changes_freshness_results(boundary):
    import json
    node = EmergencyYieldNode()
    node.tick(); node.tick()
    timing = json.loads(boundary.pubs['/v2x/emergency_yield/status'][-1].data)['timing']
    assert set(timing) == {'ros_now_s', 'since_previous_tick_s', 'previous_tick_duration_s', 'stale_inputs'}
    assert timing['since_previous_tick_s'] >= 0 and timing['previous_tick_duration_s'] >= 0
    assert isinstance(timing['stale_inputs'], list)


@pytest.mark.parametrize('value', [0., -.1, .51, float('nan'), float('inf'), 1.])
def test_future_stamp_tolerance_is_bounded_at_startup(boundary, value):
    boundary.overrides['future_stamp_tolerance_s'] = value
    with pytest.raises(ValueError, match='future_stamp_tolerance_s'):
        EmergencyYieldNode()


def test_future_stamp_tolerance_parameter_is_used(boundary):
    boundary.overrides['future_stamp_tolerance_s'] = .06
    node = EmergencyYieldNode()
    assert node.fresh(stamped(100.+STEP), time.monotonic(), 100.)
    assert not node.fresh(stamped(100.+2*STEP), time.monotonic(), 100.)
