"""Approach to a far refuge before Autoware Goal Planner activates (live run 2026-11-15).

Goal Planner plans the refuge path only once the goal is within its request
length (about 47 m at 3 m/s). A refuge selected 120 m ahead was followed by a
lane path for longer than the 5 s planning timeout, so the maneuver ended in
ERROR although nothing was wrong.
"""
import copy
import math

import pytest

from cuip_v2x_emergency_yield.native_pull_over import NativeConfig, NativePullOver
from cuip_v2x_emergency_yield.native_safety import arc_to_goal
from test_deployment_completion import Encounter, requesting, pull_over_plan
from test_native_node import boundary  # noqa: F401
from test_native_pull_over import observation, requested


def accepted(now, **kw):
    values = dict(sample_time=now, rpc_key='1:pull_over', rpc_state='accepted',
                  route_identity='temporary', route_version=2,
                  path_verified=False, trajectory_verified=False,
                  approach_verified=True, goal_arc_m=110.)
    values.update(kw)
    return observation(**values)


# ---------------------------------------------------------------- request length

def test_request_length_matches_goal_planner_formula_upper_bound():
    f = NativePullOver()
    assert f.goal_planner_request_length(0.) == pytest.approx(40.)
    assert f.goal_planner_request_length(3.) == pytest.approx(1.2*(4.5+1.5)+40.)
    assert f.goal_planner_request_length(-3.) == f.goal_planner_request_length(3.)
    assert f.goal_planner_request_length(math.nan) == math.inf
    assert f.goal_planner_request_length(math.inf) == math.inf


@pytest.mark.parametrize('speed', [.5, 1., 3., 8., 14.])
def test_stop_distance_estimate_never_below_the_jerk_limited_stop(speed):
    # Integrate a stop with deceleration ramping at 1 m/s^3 up to 1 m/s^2.
    v, a, x, dt = speed, 0., 0., 1e-4
    while v > 0:
        a = min(1., a+dt)
        x += v*dt
        v -= a*dt
    f = NativePullOver()
    assert (f.goal_planner_request_length(speed)-40.)/1.2 >= x


# ---------------------------------------------------------------- policy

def test_far_refuge_approach_outlasts_the_planning_timeout():
    f = requested()
    for now in [.6+i*.5 for i in range(30)]:           # 15 s
        assert f.step(now, accepted(now)).kind == 'none'
    assert f.state == 'REQUESTING_PULL_OVER'
    assert f.reason == ('approaching refuge on verified lane path; goal 110.0 m ahead, '
                        'awaiting the Goal Planner refuge path')


def test_approach_continues_after_goal_planner_activation_until_its_path_is_output():
    # Live 2026-11-16: Goal Planner activated 77 m before the goal but outputs a lane
    # stop path until the ego is within decide_path_distance of the pull-over start.
    f = requested()
    for now, arc in ((.6, 110.), (10., 76.8), (20., 45.), (30., 25.), (34., 11.)):
        assert f.step(now, accepted(now, goal_arc_m=arc)).kind == 'none'
        assert f.state == 'REQUESTING_PULL_OVER', (now, f.reason)
    assert f.reason.endswith('awaiting the Goal Planner refuge path')


def test_lane_path_this_close_to_the_goal_without_the_refuge_path_falls_back():
    f = requested()
    f.step(.6, accepted(.6))
    intent = f.step(20., accepted(20., goal_arc_m=9.9))
    assert f.state == 'FALLBACK_STOP' and intent.kind == 'request_stop'
    assert f.reason == 'Goal Planner refuge path not output before the refuge goal'


def test_lane_path_that_stops_leading_to_the_goal_restarts_the_planning_timeout():
    f = requested()
    f.step(.6, accepted(.6))
    f.step(10., accepted(10.))                            # last cycle leading to the goal
    f.step(14.9, accepted(14.9, goal_arc_m=math.inf))
    assert f.state == 'REQUESTING_PULL_OVER' and f.reason == 'awaiting the Goal Planner refuge path'
    f.step(15.1, accepted(15.1, goal_arc_m=math.inf))
    assert f.state == 'ERROR' and f.reason.startswith('route/path observation timeout')


def test_refuge_path_after_handoff_starts_the_pull_over():
    f = requested()
    f.step(.6, accepted(.6))
    f.step(19.5, accepted(19.5, goal_arc_m=48.))
    f.step(20., accepted(20., goal_arc_m=30.))
    f.step(21., accepted(21., goal_arc_m=42., path_verified=True, trajectory_verified=True,
                         approach_verified=False))
    assert f.state == 'PULLING_OVER'


def test_one_cycle_without_approach_evidence_is_tolerated_longer_is_not():
    f = requested()
    f.step(.6, accepted(.6))
    f.step(.7, accepted(.7, approach_verified=False))
    f.step(.8, accepted(.8))
    assert f.state == 'REQUESTING_PULL_OVER' and f.approach_lost_since is None
    f.step(.9, accepted(.9, approach_verified=False))
    f.step(1.3, accepted(1.3, approach_verified=False))
    assert f.state == 'REQUESTING_PULL_OVER'
    intent = f.step(1.5, accepted(1.5, approach_verified=False))
    assert f.state == 'FALLBACK_STOP' and intent.kind == 'request_stop'
    assert f.reason == 'approach lane path/trajectory lost before the Goal Planner refuge path'


def test_a_progressing_approach_outlasts_the_maneuver_timeout_up_to_the_approach_bound():
    # Live 2026-11-16: a 145 m approach slowing to ~1 m/s took more than 60 s.
    f = requested()
    t, arc = .6, 175.
    while t < 180.:
        f.step(t, accepted(t, goal_arc_m=arc))
        assert f.state == 'REQUESTING_PULL_OVER', (t, f.reason)
        t, arc = round(t+5., 6), arc-1.5
    f.step(180.6, accepted(180.6, goal_arc_m=arc))
    assert f.state == 'FALLBACK_STOP' and f.reason == 'refuge approach timeout'


def test_an_approach_without_progress_is_a_stall():
    f = requested()
    f.step(.6, accepted(.6, goal_arc_m=110.))
    f.step(20., accepted(20., goal_arc_m=109.5))       # less than 1 m: no progress
    assert f.state == 'REQUESTING_PULL_OVER'
    f.step(20.7, accepted(20.7, goal_arc_m=109.4))
    assert f.state == 'FALLBACK_STOP'
    assert f.reason == 'refuge approach stalled: no progress towards the refuge goal'


def test_a_goal_moved_forward_restarts_the_progress_baseline():
    f = requested()
    f.step(.6, accepted(.6, goal_arc_m=110.))
    f.step(15., accepted(15., goal_arc_m=140.))         # Goal Planner moved the goal 30 m on
    f.step(34., accepted(34., goal_arc_m=139.5))
    assert f.state == 'REQUESTING_PULL_OVER'
    f.step(35.1, accepted(35.1, goal_arc_m=139.5))
    assert f.state == 'FALLBACK_STOP' and f.reason.startswith('refuge approach stalled')


@pytest.mark.parametrize('change,state', [
    (dict(distance=49.), 'FALLBACK_STOP'),                  # critical distance
    (dict(autonomous=False), 'ERROR'),
    (dict(unexpected_route=True), 'ERROR'),
    (dict(route_verified=False), 'ERROR'),
    (dict(context_valid=False), 'ERROR'),
    (dict(route_state='ARRIVED'), 'ERROR'),
])
def test_approach_bypasses_no_other_check(change, state):
    f = requested()
    f.step(.6, accepted(.6))
    f.step(.7, accepted(.7, **change))
    assert f.state == state


@pytest.mark.parametrize('change', [dict(goal_arc_m=math.inf), dict(goal_arc_m=math.nan)])
def test_unknown_goal_distance_never_suspends_the_timeout(change):
    f = requested()
    f.step(.6, accepted(.6, **change))
    f.step(5.6, accepted(5.6, **change))
    assert f.state == 'ERROR' and f.reason.startswith('route/path observation timeout')


def test_approach_needs_an_accepted_and_observed_route_first():
    f = requested()
    pending = accepted(.6, rpc_state='pending')
    f.step(.6, pending)
    f.step(5.6, copy.copy(pending))
    assert f.state == 'ERROR' and f.plan_wait_since is None


def test_approach_settings_are_validated():
    with pytest.raises(ValueError):
        NativeConfig(goal_planner_jerk_mps3=0.)
    with pytest.raises(ValueError):
        NativeConfig(approach_goal_reach_m=math.inf)


# ---------------------------------------------------------------- arc to goal

def pose(x, y=0., yaw=0.):
    return dict(position=dict(x=x, y=y, z=0.),
                orientation=dict(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2)))


def path(xs, y=0.):
    return [dict(pose=pose(x, y), longitudinal_velocity_mps=2.) for x in xs]


def test_arc_to_goal_along_the_path_and_beside_it():
    points = path([10.+i for i in range(100)])          # x = 10 .. 109
    assert arc_to_goal(points, pose(80., -3.24), 6.) == pytest.approx(70.)
    assert arc_to_goal(points, pose(111.5, -3.), 6.) == pytest.approx(101.5)  # beyond the end


def test_path_that_does_not_lead_to_the_goal_has_no_arc():
    points = path([10.+i for i in range(50)])           # ends at x = 59
    assert arc_to_goal(points, pose(140., -3.5), 6.) == math.inf
    assert arc_to_goal(path([0., 1.]), pose(0., 7.), 6.) == math.inf
    assert arc_to_goal([], pose(0.), 6.) == math.inf
    assert arc_to_goal(points, {}, 6.) == math.inf


# ---------------------------------------------------------------- whole node

def lane_to(goal_x, spacing=.5, start=20.):
    """Lane-following path on the road, ending beside the refuge goal."""
    return [(start+i*spacing, 0., 0., 2., [1]) for i in range(int((goal_x+1.-start)/spacing)+1)]


def approach(boundary, monkeypatch):
    e = Encounter(boundary, monkeypatch, execute=True)
    now, _ = e.run_until(requesting)
    goal_x = e.node.native.policy.candidate['goal_pose']['position']['x']
    # Autoware accepts and publishes the temporary route; Goal Planner is not
    # active yet, so the plan is still the lane path to beside the goal.
    e.accept_and_publish_refuge_route(round(now+.1, 6), plan=lambda c: lane_to(c['goal_pose']['position']['x']))
    assert e.node.native.policy.state == 'REQUESTING_PULL_OVER'
    return e, round(now+.2, 6), goal_x


def test_node_approaches_a_far_refuge_on_a_verified_lane_path(boundary, monkeypatch):
    e, now, goal_x = approach(boundary, monkeypatch)
    for i in range(80):                                  # 8 s: beyond the 5 s timeout
        status = e.tick(round(now+i*.1, 6))
    native = status['native_pull_over']
    assert status['state'] == 'REQUESTING_PULL_OVER', (status['reason'], native['blocker'])
    assert native['approach_verified'] is True and not native['path_verified']
    assert native['goal_arc_m'] == pytest.approx(goal_x-40., abs=.6)
    assert native['goal_planner_request_length_m'] == pytest.approx(1.2*(2.+1.)+40.)
    assert native['planner_feasibility']['state'] == 'approaching_refuge'
    assert status['reason'].startswith('approaching refuge on verified lane path')
    assert not e.stop.requests
    # Goal Planner takes over: the refuge path ends at the goal.
    e.plan = pull_over_plan(goal_x)
    status = e.tick(round(now+8.1, 6))
    assert status['state'] == 'PULLING_OVER', status['reason']


def test_node_lane_path_that_does_not_reach_the_refuge_does_not_suspend_the_timeout(boundary, monkeypatch):
    e, now, _ = approach(boundary, monkeypatch)
    suspended_until = e.node.native.policy.plan_wait_since
    e.plan = lane_to(90.)                                # stops 50 m short of the goal
    for i in range(10):
        status = e.tick(round(now+i*.1, 6))
    native = status['native_pull_over']
    assert native['approach_verified'] is False and native['goal_arc_m'] is None
    assert native['planner_feasibility']['state'] == 'awaiting_path_and_trajectory'
    assert status['reason'] == 'awaiting the Goal Planner refuge path'
    # The planning timeout (wall clock) runs again from the last approach cycle.
    assert e.node.native.policy.plan_wait_since == suspended_until


def test_node_lane_path_entering_the_refuge_is_not_an_approach(boundary, monkeypatch):
    # A path into the refuge belongs to Goal Planner and must pass the full checks.
    e, now, goal_x = approach(boundary, monkeypatch)
    e.plan = pull_over_plan(goal_x, stop_short=5.)       # enters the refuge, ends short
    for i in range(10):
        status = e.tick(round(now+i*.1, 6))
    native = status['native_pull_over']
    assert native['approach_verified'] is False and not native['path_verified']
    assert status['state'] == 'FALLBACK_STOP'
    assert status['reason'] == 'approach lane path/trajectory lost before the Goal Planner refuge path'


# ---------------------------------------------------------------- Goal Planner refinement

def refine(e, now, shift, *, event=True, event_shift=None, y=-3.5, stamp_offset=0., plan=None, z=None):
    """Goal Planner moves the goal along the refuge; Mission Planner refines the same UUID."""
    from autoware_planning_msgs.msg import PoseWithUuidStamped
    from test_deployment_completion import stamp
    route = copy.deepcopy(e.node.route)
    route.goal_pose.position.x += shift; route.goal_pose.position.y = y
    if z is not None:
        route.goal_pose.position.z = z(route.goal_pose.position.x)
    if event:
        msg = PoseWithUuidStamped(); msg.header.frame_id = 'map'; msg.header.stamp = stamp(now+stamp_offset)
        msg.pose = copy.deepcopy(route.goal_pose); msg.uuid = copy.deepcopy(route.uuid)
        if event_shift:
            msg.pose.position.x += event_shift
        e.node.native.on_modified_goal(msg)
    e.node.on_route(route)
    e.plan = (plan or pull_over_plan)(route.goal_pose.position.x)
    return e.tick(round(now, 6))


@pytest.mark.parametrize('shift', [-1.93, 1.93, 4.9, 19.42, 39.5, -19.5])
def test_owned_goal_planner_refinement_inside_the_refuge_is_followed(boundary, monkeypatch, shift):
    e, now, goal_x = approach(boundary, monkeypatch)
    e.tick(now)
    status = refine(e, now+.1, shift)
    native = status['native_pull_over']
    assert status['state'] == 'PULLING_OVER', (status['reason'], native['goal_refinement'])
    assert native['goal_refinement']['refined'] is True
    assert native['goal_refinement']['shift_m'] == pytest.approx(abs(shift), abs=1e-3)
    assert native['goal_refinement']['forward_m'] == pytest.approx(shift, abs=1e-3)
    assert native['goal_refinement']['timing']['ok'] is True
    assert native['route_verified'] and native['path_verified']
    assert e.routing_requests() == 1 and not e.stop.requests


@pytest.mark.parametrize('case', ['no_event', 'too_far', 'too_far_back', 'event_differs', 'outside_refuge',
                                  'stale_event'])
def test_unowned_or_unbounded_refinement_still_fails_closed(boundary, monkeypatch, case):
    e, now, goal_x = approach(boundary, monkeypatch)
    e.tick(now)
    kwargs = dict(no_event=dict(event=False), too_far=dict(), too_far_back=dict(), event_differs=dict(event_shift=.01),
                  outside_refuge=dict(y=-1.2), stale_event=dict(stamp_offset=-100.))[case]
    shift = dict(too_far=40.5, too_far_back=-20.5).get(case, 1.93)
    status = refine(e, now+.1, shift, **kwargs)
    assert status['state'] == 'ERROR', (case, status['reason'])
    assert status['reason'] == 'published route/modified goal failed verification'
    assert status['native_pull_over']['goal_refinement']['refined'] is False


def test_route_goal_rounding_against_the_event_is_tolerated():
    from cuip_v2x_emergency_yield.native_bridge import same_requested_goal
    event = dict(position=dict(x=-79.92068830408732, y=31.528479997999785, z=-1.0326402245107946),
                 orientation=dict(x=0., y=0., z=.9819364635742166, w=.18921094445977774))
    route = copy.deepcopy(event); route['orientation']['w'] += 3e-17; route['position']['z'] += .0005
    assert same_requested_goal(route, event, .1)



def test_node_follows_goal_planner_from_refinement_through_its_stop_path_to_the_refuge(boundary, monkeypatch):
    # Live sequence 2026-11-16: refinement 77 m before the goal, then a lane stop
    # path beside the refined goal for many seconds, then the decided refuge path.
    e, now, goal_x = approach(boundary, monkeypatch)
    e.tick(now)
    status = refine(e, now+.1, 1.93, plan=lane_to)
    for i in range(1, 81):                               # 8 s: beyond the 5 s timeout
        status = e.tick(round(now+.1+i*.1, 6))
    native = status['native_pull_over']
    assert status['state'] == 'REQUESTING_PULL_OVER', status['reason']
    assert native['goal_refinement']['refined'] and native['approach_verified']
    assert status['reason'].endswith('awaiting the Goal Planner refuge path')
    assert native['planner_feasibility']['state'] == 'approaching_refuge'
    # Goal Planner decides: the output path now enters the refuge and stops at the goal.
    e.plan = pull_over_plan(e.node.route.goal_pose.position.x)
    status = e.tick(round(now+8.2, 6))
    assert status['state'] == 'PULLING_OVER', status['reason']
    assert e.routing_requests() == 1 and not e.stop.requests


@pytest.mark.parametrize('fault,reason', [
    ('late', 'timing_insufficient_for_refined_goal_diagnostic_only'),
    ('no_arc', 'timing_not_evaluable_refined_goal_distance_unknown')])
def test_refinement_timing_is_diagnostic_and_never_rejects_the_refined_goal(boundary, monkeypatch, fault, reason):
    import cuip_v2x_emergency_yield.native_bridge as bridge
    e, now, goal_x = approach(boundary, monkeypatch)
    e.tick(now)
    if fault == 'late':
        monkeypatch.setattr(bridge, 'available_time', lambda *a: 10.)
    elif fault == 'unreliable':
        original = e.node.native.refinement_timing
        def unreliable(*a):
            e.node.motion = dict(e.node.motion, reliable=False)
            return original(*a)
        monkeypatch.setattr(e.node.native, 'refinement_timing', unreliable)
    else:
        e.node.native.last_goal_arc = None
        monkeypatch.setattr(bridge, 'arc_to_goal', lambda *a: math.inf)
    status = refine(e, now+.1, 19.42)
    refinement = status['native_pull_over']['goal_refinement']
    assert status['state'] == 'PULLING_OVER', status['reason']
    assert refinement['refined'] is True
    assert refinement['timing']['ok'] is True and refinement['timing']['reason'] == reason


def test_refinement_timing_is_checked_once_and_then_held_for_that_goal(boundary, monkeypatch):
    import cuip_v2x_emergency_yield.native_bridge as bridge
    e, now, goal_x = approach(boundary, monkeypatch)
    e.tick(now)
    status = refine(e, now+.1, 19.42, plan=lane_to)
    assert status['native_pull_over']['goal_refinement']['refined'] is True
    # The ambulance closes in later: the accepted refinement is not withdrawn
    # mid-maneuver; critical distance and every other check still apply.
    monkeypatch.setattr(bridge, 'available_time', lambda *a: 1.)
    for i in range(1, 11):
        status = e.tick(round(now+.1+i*.1, 6))
    assert status['state'] == 'REQUESTING_PULL_OVER', status['reason']
    assert status['native_pull_over']['goal_refinement']['refined'] is True


def test_ambulance_not_converging_needs_no_timing_for_the_refinement(boundary, monkeypatch):
    e, now, goal_x = approach(boundary, monkeypatch)
    e.tick(now)
    original = e.node.native.refinement_timing
    def receding(*a):
        e.node.motion = dict(e.node.motion, converging=False)
        return original(*a)
    monkeypatch.setattr(e.node.native, 'refinement_timing', receding)
    status = refine(e, now+.1, 19.42)
    refinement = status['native_pull_over']['goal_refinement']
    assert status['state'] == 'PULLING_OVER', status['reason']
    assert refinement['timing']['reason'] == 'timing_not_evaluable_ambulance_not_converging'


SLOPE = -.013                                            # m per m along the refuge


def sloped_refuge(monkeypatch):
    import test_deployment_completion as harness
    flat = harness.refuge_map
    def sloped():
        source = flat()
        source['shoulders']['10']['center3d'] = [[100., -3.5, 0.], [190., -3.5, 90*SLOPE]]
        return source
    monkeypatch.setattr(harness, 'refuge_map', sloped)
    return lambda x: (x-100.)*SLOPE


@pytest.mark.parametrize('use_map_height,accepted', [(True, True), (False, False)])
def test_refined_goal_height_is_checked_against_the_map_at_the_refined_goal(boundary, monkeypatch,
                                                                             use_map_height, accepted):
    # Live 2026-11-16: 19.4 m forward on a sloped refuge, goal 0.23 m lower.
    height = sloped_refuge(monkeypatch)
    e, now, goal_x = approach(boundary, monkeypatch)
    requested_z = e.node.native.policy.candidate['goal_pose']['position']['z']
    assert requested_z == pytest.approx(height(goal_x))
    e.tick(now)
    status = refine(e, now+.1, 19.42, z=height if use_map_height else (lambda x: requested_z))
    assert abs(height(goal_x+19.42)-requested_z) > .1     # the old comparison would reject it
    assert (status['state'] == 'PULLING_OVER') is accepted, status['reason']
    if not accepted:
        assert status['reason'] == 'published route/modified goal failed verification'


# ---------------------------------------------------------------- re-refinement

def unreliable_motion(e, monkeypatch):
    """Ambulance motion is unreliable (live: relative_motion_geometry_ambiguous)."""
    import cuip_v2x_emergency_yield.emergency_yield_node as node_module
    original = node_module.relative_motion
    monkeypatch.setattr(node_module, 'relative_motion',
                        lambda *a, **k: dict(original(*a, **k), reliable=False, converging=False,
                                             reason='relative_motion_geometry_ambiguous'))


def test_small_re_refinement_of_a_timed_goal_needs_no_new_timing(boundary, monkeypatch):
    # Live 2026-11-16: accepted 19.42 m goal moved 1.8 m further, motion unreliable.
    e, now, goal_x = approach(boundary, monkeypatch)
    e.tick(now)
    status = refine(e, now+.1, 19.42, plan=lane_to)
    assert status['native_pull_over']['goal_refinement']['timing']['reason'] == 'timing_holds_for_refined_goal'
    unreliable_motion(e, monkeypatch)
    status = refine(e, now+.2, 1.98, plan=lane_to)
    refinement = status['native_pull_over']['goal_refinement']
    assert status['state'] == 'REQUESTING_PULL_OVER', status['reason']
    assert refinement['refined'] and refinement['timing']['reason'] == 'within_untimed_extra_of_timed_goal'
    assert refinement['timing']['extra_m'] == pytest.approx(1.98, abs=1e-3)
    # ... and back to the timed goal.
    status = refine(e, now+.3, -1.98, plan=lane_to)
    assert status['state'] == 'REQUESTING_PULL_OVER' and status['native_pull_over']['goal_refinement']['refined']


def test_refined_shift_beyond_the_untimed_extra_is_accepted_with_diagnostic_timing(boundary, monkeypatch):
    import cuip_v2x_emergency_yield.native_bridge as bridge
    e, now, goal_x = approach(boundary, monkeypatch)
    e.tick(now)
    monkeypatch.setattr(bridge, 'available_time', lambda *a: 10.)   # reliable, but late
    status = refine(e, now+.1, 7., plan=lane_to)          # 7 m past the screened request
    assert status['native_pull_over']['goal_refinement']['refined']
    status = refine(e, now+.2, 1., plan=lane_to)          # 8 m past it: timing is reported only
    refinement = status['native_pull_over']['goal_refinement']
    assert status['state'] == 'REQUESTING_PULL_OVER', status['reason']
    assert refinement['refined']
    assert refinement['timing']['reason'] == 'timing_insufficient_for_refined_goal_diagnostic_only'
    assert refinement['timing']['extra_m'] == pytest.approx(8., abs=1e-3)


def test_chained_refinement_distance_is_measured_from_the_last_arc(boundary, monkeypatch):
    e, now, goal_x = approach(boundary, monkeypatch)
    e.tick(now)
    refine(e, now+.1, 5., plan=lane_to)                   # untimed; plan now ends beside it
    for i in range(2, 5):
        e.tick(round(now+i*.1, 6))
    last_x, last_y, last_arc = e.node.native.last_goal_arc
    assert last_x == pytest.approx(goal_x+5.)
    status = refine(e, now+.5, 14.42, plan=lane_to)       # 19.42 past the request: proof needed
    timing = status['native_pull_over']['goal_refinement']['timing']
    assert timing['reason'] == 'timing_holds_for_refined_goal'
    assert timing['distance_m'] == pytest.approx(last_arc+14.42, abs=.6)
    assert status['state'] == 'REQUESTING_PULL_OVER', status['reason']


def test_goal_walk_while_motion_is_unreliable_is_followed_within_the_window(boundary, monkeypatch):
    # Live 2026-11-16: 19.4 -> 21.4 -> 25.4 -> 29.3 m while the ambulance crossed
    # an intersection behind (relative motion deliberately unreliable).
    e, now, goal_x = approach(boundary, monkeypatch)
    e.tick(now)
    status = refine(e, now+.1, 19.42, plan=lane_to)       # proven: the base
    unreliable_motion(e, monkeypatch)
    for i, step in enumerate((1.98, 3.97, 3.95), start=2):
        status = refine(e, now+i*.1, step, plan=lane_to)
        assert status['state'] == 'REQUESTING_PULL_OVER', status['reason']
    refinement = status['native_pull_over']['goal_refinement']
    assert refinement['forward_m'] == pytest.approx(29.32, abs=.01)
    assert refinement['timing']['reason'] == 'timing_not_evaluable_motion_unreliable'
    assert e.node.native.timed_goal[0] == pytest.approx(goal_x+19.42)   # base unchanged
    # Still bounded by Goal Planner's window.
    status = refine(e, now+.6, 11., plan=lane_to)         # 40.3 m past the request
    assert status['state'] == 'ERROR'


def test_corridor_rejection_records_where_and_how_far_the_sweep_leaves():
    from cuip_v2x_emergency_yield.native_safety import safe_path
    from cuip_v2x_emergency_yield.safety_diagnostics import checks
    from test_shoulder_search import limits as vehicle_limits
    corridor = [[[-10, -2.], [100, -2.], [100, 2.], [-10, 2.]]]
    points = path([float(i) for i in range(10)], y=.7)      # 0.7 m left: 1.01+0.3 > 2-0.7
    diag = checks(10)
    assert not safe_path(points, corridor, vehicle_limits(), .3, [], 1., diagnostics=diag)
    evidence = diag['swept_body']['evidence']
    assert evidence['failed_point_index'] == 0 and evidence['sweep_is_segment_hull'] is False
    assert evidence['outside_depth_m'] == pytest.approx(.7+1.01+.3-2., abs=.02)
    assert evidence['outside_left_m'] > 0 and evidence['outside_area_m2'] > 0


@pytest.mark.parametrize('localization', [0., .1])
@pytest.mark.parametrize('sweep', [.2, .35])
def test_moving_refuge_maneuver_is_swept_with_the_maneuver_margin(boundary, monkeypatch, localization, sweep):
    # 2026-11-17: Goal Planner's turn-in brought the front corner 0.25 m from the
    # refuge's outer edge; the moving sweep uses maneuver_sweep_margin_m (0.2 m),
    # parked/goal footprint checks keep 0.3 m.
    import cuip_v2x_emergency_yield.native_bridge as bridge
    seen = []
    original = bridge.NativeBridge._checked_path
    def spy(self, points, polygons, limits, margin, occupancy, gap, safety, input_name, **kw):
        seen.append((input_name, margin))
        return original(self, points, polygons, limits, margin, occupancy, gap, safety, input_name, **kw)
    monkeypatch.setattr(bridge.NativeBridge, '_checked_path', spy)
    boundary.overrides['pull_over.localization_uncertainty_m'] = localization
    boundary.overrides['pull_over.maneuver_sweep_margin_m'] = sweep
    e, now, goal_x = approach(boundary, monkeypatch)
    e.tick(now)
    owned = {name: margin for name, margin in seen if name.startswith('owned_candidate')}
    # Safety review 2026-12-03: every margin adds the localization budget.
    assert owned and all(m == pytest.approx(sweep+localization) for m in owned.values())
    current = [margin for name, margin in seen if name.startswith('current_route')]
    assert current and all(m == pytest.approx(sweep+localization) for m in current)


def test_approach_stall_is_timed_on_the_ros_clock_not_the_wall_clock():
    # 2026-11-17: the simulator ran at half real time; 20 s of wall clock were
    # only ~10 s of sim time for an ego still waiting to move.
    f = requested()
    f.step(.6, accepted(.6, goal_arc_m=110.))
    wall, sim = .6, .6
    for _ in range(30):                       # 30 s wall, 15 s sim, no progress
        wall, sim = wall+1., sim+.5
        o = accepted(wall, goal_arc_m=110.); o.sample_time = sim
        f.step(wall, o)
    assert f.state == 'REQUESTING_PULL_OVER'
    for _ in range(12):                       # beyond 20 s of sim time
        wall, sim = wall+1., sim+.5
        o = accepted(wall, goal_arc_m=110.); o.sample_time = sim
        f.step(wall, o)
    assert f.state == 'FALLBACK_STOP' and f.reason.startswith('refuge approach stalled')
