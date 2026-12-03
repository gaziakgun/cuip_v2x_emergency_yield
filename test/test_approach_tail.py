"""Approach lane path with a reversed goal-connection tail (edney_fhwa, 2026-12-03)."""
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
