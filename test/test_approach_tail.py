"""Approach lane path with a reversed goal-connection tail (edney_fhwa, 2026-12-03)."""
import pytest
import math

from cuip_v2x_emergency_yield.native_safety import arc_to_goal, trim_goal_connection_tail


def pt(x, y, yaw, v=11.11):
    return dict(pose=dict(position=dict(x=x, y=y, z=0.), orientation=dict(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2))),
                longitudinal_velocity_mps=v)


def goal(x, y):
    return dict(position=dict(x=x, y=y, z=0.), orientation=dict(x=0., y=0., z=0., w=1.))


# Recorded tail (path_with_lane_id, lanelet 2007858); refuge goal (-149.67, 53.17).
RECORDED = [pt(-144.47, 47.93, 2.794), pt(-146.35, 48.61, 2.791), pt(-148.23, 49.29, 2.766),
            pt(-150.09, 50.03, 2.75), pt(-152.35, 50.96, -.376), pt(-151.18, 50.5, -.388), pt(-150.82, 50.35, -.388)]
GOAL = goal(-149.67, 53.17)


def test_recorded_tail_is_trimmed_and_goal_arc_uses_the_forward_prefix():
    prefix, trimmed = trim_goal_connection_tail(RECORDED, GOAL, 6.)
    assert trimmed == 3 and prefix == RECORDED[:4]
    assert math.isfinite(arc_to_goal(prefix, GOAL, 6.))


def test_forward_path_is_unchanged():
    path = [pt(-10.*i, 0., math.pi) for i in range(10)]
    assert trim_goal_connection_tail(path, goal(-90., 3.), 6.) == (path, 0)


def test_reversal_away_from_the_goal_is_not_trimmed():
    path = [pt(-10.*i, 0., math.pi) for i in range(5)]+[pt(-35., 0., 0.), pt(-30., 0., 0.)]
    assert trim_goal_connection_tail(path, goal(-90., 3.), 6.) == (path, 0)


def test_tail_reaching_beyond_the_goal_reach_is_not_trimmed():
    tail = RECORDED[:5]+[pt(-151.18, 50.5, -.388), pt(-140., 46., -.388)]   # last point 11 m from the goal
    assert trim_goal_connection_tail(tail, GOAL, 6.) == (tail, 0)


def test_invalid_goal_leaves_the_path_unchanged():
    assert trim_goal_connection_tail(RECORDED, {}, 6.) == (RECORDED, 0)


def test_backward_step_without_heading_flip_is_detected():
    path = [pt(-148.23, 49.29, 2.766), pt(-150.09, 50.03, 2.75), pt(-149.5, 49.8, 2.75)]
    assert trim_goal_connection_tail(path, GOAL, 6.) == (path[:2], 1)


# --- Approach trajectory up to its first stop (Goal Planner DECIDING) -----------
from cuip_v2x_emergency_yield.native_safety import truncate_at_stop


def test_trajectory_is_validated_up_to_its_first_stop():
    traj = [pt(-117.7-i, 40., 2.89, v) for i, v in enumerate([3., 2.9, 1.4, 0.05, 0., 0., 0.])]
    prefix, beyond = truncate_at_stop(traj, .1)
    assert prefix == traj[:4] and beyond == 3


def test_moving_trajectory_and_stopped_start_are_handled():
    moving = [pt(-i, 0., math.pi, 3.) for i in range(5)]
    assert truncate_at_stop(moving, .1) == (moving, 0)
    stopped = [pt(-i, 0., math.pi, 0.) for i in range(5)]
    assert truncate_at_stop(stopped, .1) == (stopped[:2], 3)       # ego pose + first stopped sample


def test_nonfinite_velocity_is_not_a_stop():
    traj = [pt(0, 0, 0, 3.), pt(1, 0, 0, math.nan), pt(2, 0, 0, 3.)]
    assert truncate_at_stop(traj, .1) == (traj, 0)


# --- path_from_ego at a vertex tie (Goal Planner refuge trajectory, 2026-12-03) ---
from cuip_v2x_emergency_yield.native_safety import path_from_ego


# Recorded: /planning/scenario_planning/trajectory samples 40-55 and the ego pose
# (x, y, qz, qw[, v]) right after Goal Planner DECIDED (run pullover_run1_moving).
EGO = (-126.07140177796846, 42.460414976985135, 0.9919052830944814, 0.12690701399061188)
TRAJ = [(-125.96301275226516, 42.372314819070745, 0.9926150326684905, 0.12122816057417397, 2.995),
        (-126.06007344265291, 42.396381858387045, 0.9925923283345444, 0.12141392198728385, 2.994),
        (-126.08582291080977, 42.40277689347586, 0.9925271056306122, 0.12194690150827861, 2.994),
        (-126.37522713160448, 42.474982225767015, 0.9924464231341545, 0.12260179230655942, 2.992),
        (-126.66453634412206, 42.54756955456691, 0.992336179404744, 0.1234924648441674, 2.990),
        (-126.95371438584606, 42.62067595871818, 0.9921996566171755, 0.12458461430295602, 2.989)]


def qpt(x, y, qz, qw, v=3.):
    return dict(pose=dict(position=dict(x=x, y=y, z=0.), orientation=dict(x=0., y=0., z=qz, w=qw)),
                longitudinal_velocity_mps=v)


def test_ego_on_a_vertex_of_a_short_segment_is_matched():
    out = path_from_ego([qpt(*p) for p in TRAJ], qpt(*EGO)['pose'])
    assert len(out) == 4                       # ego pose + samples 3..5 (sample 2 coincides with the ego)
    assert out[1]['pose']['position']['x'] == TRAJ[3][0]


def test_sample_more_than_a_centimetre_behind_is_still_rejected():
    x, y, qz, qw = EGO
    yaw = 2*math.atan2(qz, qw)
    ahead = (x+.02*math.cos(yaw), y+.02*math.sin(yaw), qz, qw)    # ego 2 cm past the vertex sample
    traj = [qpt(*TRAJ[0]), qpt(*TRAJ[1]), qpt(*TRAJ[2])]
    assert path_from_ego(traj, qpt(*ahead)['pose']) == []


def test_ego_before_the_path_or_behind_its_end_is_still_rejected():
    traj = [pt(-i*1., 0., math.pi, 3.) for i in range(10)]
    assert path_from_ego(traj, pt(-9.5, 0., math.pi)['pose']) == []       # past the last sample


# --- Safety review 2026-12-03: abort-point condition for the tail trim ----------
def _loop_path():
    """Straight to x=-23, then a reversed tail (heading 0, stepping -x) past a goal
    at (-29, 3): the trimmed span starts at arc 25, the goal arc is 29."""
    prefix = [pt(-2.*i, 0., math.pi) for i in range(12)]            # x 0 .. -22
    tail = [pt(-25.-2.*i, 0., 0.) for i in range(5)]                # x -25 .. -33, reversed
    return prefix+tail, goal(-29., 3.)


def test_tail_beyond_the_abort_point_is_trimmed():
    path, g = _loop_path()
    assert trim_goal_connection_tail(path, g, 6., abort_goal_arc=10.) == (path[:12], 5)


def test_tail_before_the_abort_point_is_validated_in_full():
    # Abort point 2 m before the goal (arc 27): the reversal at arc 25 is reachable.
    path, g = _loop_path()
    assert trim_goal_connection_tail(path, g, 6., abort_goal_arc=2.) == (path, 0)


def test_recorded_tail_is_still_trimmed_with_the_default_abort_point():
    prefix, trimmed = trim_goal_connection_tail(RECORDED, GOAL, 6., abort_goal_arc=10.)
    assert trimmed == 3 and prefix == RECORDED[:4]


# --- Safety review 2026-12-03: stop cut only one cycle + latency ahead ----------
def test_stop_closer_than_cycle_plus_latency_is_not_cut():
    traj = [pt(-117.7-i, 40., math.pi, v) for i, v in enumerate([11., 9., 6., 0., 0., 0.])]
    # Stop 3 m ahead; at 11 m/s one 0.1 s cycle + 0.5 s latency is 6.6 m of travel.
    assert truncate_at_stop(traj, .1, min_stop_arc=6.6) == (traj, 0)
    assert truncate_at_stop(traj, .1, min_stop_arc=3.) == (traj[:4], 2)


# --- Safety review 2026-12-03: return horizon invariant -------------------------
from cuip_v2x_emergency_yield.native_pull_over import NativeConfig


def test_return_horizon_invariant_value():
    c = NativeConfig()
    # 20 m shift + 11.1 m/s x 1 s + 11.1^2 / (2 x 1.0) = 92.7 m <= the 100 m default.
    assert c.return_horizon_required(20.) == pytest.approx(20.+11.1+11.1**2/2)
    assert c.return_check_horizon_m >= c.return_horizon_required(20.)


# --- Return path: doubled-back tail at the MISSION goal (decision 2026-12-30, sixth) ---------------------------
# Recorded on pullover map v3 L=8 (run P5_tL8b, path_with_lane_id after the mission route was restored): a yaw flip
# of pi over the last points, all within 1.74 m of the mission goal; only these points may be dropped (reach 2.0 m).
MISSION_GOAL = goal(0., 0.)
L8_TAIL_DISTANCES = [1.74, .74, 1., .5, 0.]


def test_recorded_mission_goal_tail_is_dropped_within_two_metres():
    path = [pt(-10.+i*.5, 0., 0.) for i in range(17)]+[pt(-.74, 0., math.pi), pt(-1., 0., math.pi),
                                                       pt(-.5, 0., math.pi), pt(0., 0., math.pi)]
    assert math.isclose(math.hypot(path[16]['pose']['position']['x'], 0.), 2.)
    prefix, dropped = trim_goal_connection_tail(path, MISSION_GOAL, 2.)
    assert dropped == 4 and prefix == path[:17]


def test_mission_goal_tail_reaching_past_two_metres_is_kept():
    path = [pt(-10.+i*.5, 0., 0.) for i in range(17)]+[pt(-.74, 0., math.pi), pt(-2.01, 0., math.pi),
                                                       pt(0., 0., math.pi)]
    assert trim_goal_connection_tail(path, MISSION_GOAL, 2.) == (path, 0)
