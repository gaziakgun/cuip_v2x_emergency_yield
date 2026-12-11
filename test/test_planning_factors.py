"""Phase 1.5: planning factors and RViz walls (planning_factors.py and the node hook)."""
import json
import math

import pytest
from autoware_internal_planning_msgs.msg import PlanningFactor, SafetyFactor
from visualization_msgs.msg import Marker
from builtin_interfaces.msg import Time

from cuip_v2x_emergency_yield import planning_factors as pf
from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
from cuip_v2x_emergency_yield.ev_classifier import Facts
from cuip_v2x_emergency_yield.response_arbiter import Entry
from test_native_node import boundary  # noqa: F401  (mocked ROS boundary fixture)
from test_radius_trigger import step

FACTOR_TOPIC = '/planning/planning_factors/v2x_emergency_yield'
WALL_TOPIC = '/v2x/emergency_yield/virtual_wall'


def entry(cls, s_rel=-120., tau=math.inf, distance=None, crossing=None, station=19):
    f = Facts(valid=True, distance=abs(s_rel) if distance is None else distance, s_rel=s_rel, crossing=crossing)
    return Entry(station, cls, f, tau=tau)


def straight(n=101, step_m=1., v=11., zero_at=None):
    """Trajectory along +x: [(x, y, yaw, v)], velocity 0 from ``zero_at`` on."""
    return [(i*step_m, 0., 0., 0. if zero_at is not None and i*step_m >= zero_at else v) for i in range(n)]


# ------------------------------------------------------------------ detail
@pytest.mark.parametrize('e,limit,text', [
    (entry('BEHIND_APPROACHING', -120., 12.), None, 'ambulance 19 behind, 120 m, tau 12.0 s'),
    (entry('BEHIND_APPROACHING', -120.), None, 'ambulance 19 behind, 120 m'),
    (entry('AHEAD_MOVING', 152.), 6.2, 'ambulance 19 ahead, following at 152 m (limit 6.2 m/s)'),
    (entry('AHEAD_STOPPED', 152.), 0., 'HOLD BEHIND: stopped ambulance 19 (not confirmed on scene), holding 152 m behind'),
    (entry('ON_SCENE', 60.), 0., 'HOLD BEHIND: on-scene ambulance 19 (move over disabled), holding 60 m behind'),
    (entry('ONCOMING', 300., 14., station=21), None, 'ambulance 21 oncoming, 300 m, meeting in 14.0 s'),
    (entry('WRONG_WAY', -80., 0.), None, 'ambulance 19 wrong-way in ego lane, 80 m'),
    (entry('CROSSING', 90., 5., distance=110., crossing=dict(conflict_ahead_m=85.), station=20), None,
     'ambulance 20 crossing at junction 85 m ahead'),
    (entry('BEHIND_NOT_CLOSING', -40.), None, 'ambulance 19 behind (not closing), 40 m'),
    (entry('PASSED', 30.), None, 'ambulance 19 passed, 30 m ahead'),
])
def test_detail_strings(e, limit, text):
    assert pf.describe(e, e.station, pf.CLASSIFIER, None, limit) == text


def test_detail_distance_rule_fallbacks():
    assert pf.describe(None, 19, pf.DISTANCE, 85.2) == 'ambulance 19, 85 m (distance rule)'
    assert pf.describe(entry('BEHIND_APPROACHING'), 19, pf.UNAVAILABLE, 85.) == \
        'ambulance 19, 85 m (distance rule, classifier unavailable)'
    assert pf.describe(None, 19, pf.DISTANCE, None) == 'ambulance 19, position unknown (distance rule)'
    # Classifier active but the station is no longer tracked (SRM lost during a hold).
    assert pf.describe(None, 19, pf.CLASSIFIER, None) == 'ambulance 19, not tracked (SRM lost)'


# ------------------------------------------------------------------- specs
def test_specs_cleared_when_nothing_active():
    assert pf.build_specs(False, 19, None, None, {}, {}) == []


def test_specs_stop_and_slowdown():
    entries = {19: entry('BEHIND_APPROACHING', -120., 12.), 20: entry('AHEAD_MOVING', 152., station=20)}
    specs = pf.build_specs(True, 19, 6.2, 20, entries, {19: (1., 2.), 20: (3., 4.)}, stop_note='SRM lost')
    assert [(s.behavior, s.station, s.velocity) for s in specs] == [('STOP', 19, 0.), ('SLOW_DOWN', 20, 6.2)]
    assert specs[0].detail == 'ambulance 19 behind, 120 m, tau 12.0 s; SRM lost'
    assert specs[0].ambulance_xy == (1., 2.)
    assert specs[1].detail == 'ambulance 20 ahead, following at 152 m (limit 6.2 m/s)'


def test_specs_zero_limit_is_a_stop_and_not_duplicated():
    entries = {19: entry('AHEAD_STOPPED', 40.)}
    only = pf.build_specs(False, None, 0., 19, entries, {})
    assert [s.behavior for s in only] == ['STOP']
    both = pf.build_specs(True, 19, 0., 19, entries, {})
    assert [s.behavior for s in both] == ['STOP']           # same station: one wall
    other = pf.build_specs(True, 21, 0., 19, entries, {})
    assert [(s.behavior, s.station) for s in other] == [('STOP', 21), ('STOP', 19)]


def test_specs_non_classifier_limit_uses_note():
    specs = pf.build_specs(False, None, 2.8, None, {}, {}, limit_note='pull-over approach limit 2.8 m/s')
    assert specs[0].behavior == 'SLOW_DOWN' and specs[0].detail == 'pull-over approach limit 2.8 m/s'


def test_spec_rejects_unknown_behavior():
    with pytest.raises(ValueError):
        pf.FactorSpec('EMERGENCY', 19, '')


# ---------------------------------------------------------------- geometry
def test_stop_pose_first_zero_velocity_point_ahead():
    cp = pf.stop_pose(straight(zero_at=50.), (10.3, .4), 11., decel_mps2=1.5)
    assert cp.source == 'trajectory_zero' and cp.x == 50. and cp.distance == pytest.approx(39.7)


def test_stop_pose_far_zero_point_is_not_our_stop():
    # A planner stop 90 m ahead (stop line, goal) is beyond the moderate stop's braking distance.
    cp = pf.stop_pose(straight(n=201, zero_at=100.), (10., 0.), 11., decel_mps2=1.5)
    assert cp.source == 'braking_distance' and cp.distance == pytest.approx(121./3., abs=1e-6)


def test_limit_binding():
    assert pf.limit_binding(straight(v=7.2), (5., 0.), 7.25)          # plan capped at the limit
    assert not pf.limit_binding(straight(v=11.1), (5., 0.), 17.8)      # limit above the plan
    assert pf.limit_binding([], (5., 0.), 17.8)                        # no trajectory: keep it


def test_limit_binding_tolerance_and_hold():
    assert not pf.limit_binding(straight(v=11.11), (5., 0.), 11.25)    # route limit 40 km/h < limit
    f = pf.BindingFilter(1.)
    assert not f.keep(19, False, 0.)                                   # never binding
    assert f.keep(19, True, 1.) and f.keep(19, False, 1.9)             # plan lags a raised limit
    assert not f.keep(19, False, 2.1)
    f.forget_except(set())
    assert not f.keep(19, False, 2.2)


def test_stop_pose_zero_point_behind_ego_is_ignored():
    pts = straight()
    pts[2] = (2., 0., 0., 0.)                         # stale stop behind the ego
    cp = pf.stop_pose(pts, (20., 0.), 11., decel_mps2=1.5)
    assert cp.source == 'braking_distance'


def test_stop_pose_moderate_stop_uses_braking_distance():
    cp = pf.stop_pose(straight(), (10., 0.), 11., decel_mps2=1.5)
    assert cp.source == 'braking_distance'
    assert cp.distance == pytest.approx(121./3., abs=1e-6) and cp.x == pytest.approx(10.+121./3.)


def test_stop_pose_standstill_and_slowdown_at_ego():
    assert pf.stop_pose(straight(), (10., 0.), 0.05).source == 'ego'
    cp = pf.stop_pose(straight(zero_at=50.), (10., 0.), 11., at_ego=True)
    assert cp.source == 'ego' and cp.distance == pytest.approx(0.) and cp.x == pytest.approx(10.)


def test_stop_pose_clamps_to_trajectory_end_and_needs_inputs():
    cp = pf.stop_pose(straight(n=11), (0., 0.), 11.)      # 10 m trajectory, 40 m braking distance
    assert cp.x == 10. and cp.distance == pytest.approx(10.)
    assert pf.stop_pose([], (0., 0.), 1.) is None and pf.stop_pose(straight(), None, 1.) is None


def test_shift_poses():
    start, end = pf.shift_poses(straight(), (5., 0.), 10., 40.)
    assert (start.x, start.distance, end.x, end.distance) == pytest.approx((15., 10., 45., 40.))


def test_status_tracker_stopped_rule():
    t = pf.StatusTracker()
    assert t.update(0., 5., [0.]) == ['APPROACHING']
    assert t.update(1., 0., [0.5]) == ['APPROACHING']     # standstill starts
    assert t.update(1.9, 0., [0.5]) == ['APPROACHING']
    assert t.update(2., 0., [0.5, 3., math.nan]) == ['STOPPED', 'APPROACHING', 'APPROACHING']
    assert t.update(2.1, 1., [0.]) == ['APPROACHING']     # moving again


# ---------------------------------------------------------------- messages
def test_to_msg_fields_and_cleared_array():
    spec = pf.FactorSpec('STOP', 19, 'ambulance 19 behind, 120 m, tau 12.0 s', 0., (-110., 2.))
    cp = pf.ControlPose(30., 0., 1.5, 0., 20., 'trajectory_zero')
    msg = pf.to_msg([(spec, (cp,))], Time(sec=5))
    assert msg.header.frame_id == 'map' and len(msg.factors) == 1
    f = msg.factors[0]
    assert (f.module, f.behavior, f.detail) == ('v2x_emergency_yield', PlanningFactor.STOP, spec.detail)
    assert f.control_points[0].distance == pytest.approx(20.) and f.control_points[0].pose.position.x == 30.
    sf = f.safety_factors
    assert not sf.is_safe and sf.factors[0].type == SafetyFactor.OBJECT
    assert (sf.factors[0].points[0].x, sf.factors[0].points[0].y) == (-110., 2.)
    slow = pf.to_msg([(pf.FactorSpec('SLOW_DOWN', 20, 'x', 6.2), (cp,))], Time())
    assert slow.factors[0].behavior == PlanningFactor.SLOW_DOWN
    assert slow.factors[0].control_points[0].velocity == pytest.approx(6.2)
    assert pf.to_msg([], Time()).factors == []


def test_to_msg_steering_factor_two_points():
    spec = pf.FactorSpec('SHIFT_RIGHT', 21, 'ambulance 21 oncoming: right bias 0.6 m', shift_length=-.6,
                         shift_start_m=10., shift_end_m=40.)
    poses = pf.shift_poses(straight(), (0., 0.), 10., 40.)
    f = pf.to_msg([(spec, poses)], Time()).factors[0]
    assert f.behavior == PlanningFactor.SHIFT_RIGHT and len(f.control_points) == 2
    assert [c.shift_length for c in f.control_points] == pytest.approx([-.6, -.6])


def test_steering_specs():
    e = entry('ONCOMING', 300., 14., station=21)
    bias = pf.steering_spec(e, 21, pf.CLASSIFIER, 'right_bias', -.6, 40.)
    assert (bias.behavior, bias.shift_length, bias.shift_end_m) == ('SHIFT_RIGHT', -.6, 40.)
    assert bias.detail == 'ambulance 21 oncoming, 300 m, meeting in 14.0 s: right bias 0.6 m'
    lc = pf.steering_spec(entry('BEHIND_APPROACHING', -300., 20.), 19, pf.CLASSIFIER, 'lane_change', 0., 60.)
    assert lc.behavior == 'SHIFT_RIGHT' and lc.detail.endswith(': moving to the rightmost lane')
    with pytest.raises(ValueError):
        pf.steering_spec(e, 21, pf.CLASSIFIER, 'park', 0., 1.)
    # Classifier pull-over mode: the maneuver onto the shoulder and the return.
    po = pf.steering_spec(entry('BEHIND_APPROACHING', -300., 20.), 19, pf.CLASSIFIER, 'pull_over', -3.5, 62.,
                          text='PULL OVER: shoulder 2011728, 62 m ahead')
    assert po.behavior == 'SHIFT_RIGHT' and po.detail.startswith('PULL OVER: shoulder 2011728, 62 m ahead; ')
    assert po.shift_end_m == 62.
    back = pf.steering_spec(entry('AHEAD_MOVING', 300., 20.), 19, pf.CLASSIFIER, 'return', 3.5, 40.)
    assert back.behavior == 'SHIFT_LEFT' and back.detail.startswith('RETURN to the lane and the original route')


def test_node_steering_factor_for_own_lateral_offset(boundary):
    node = make(boundary, execute_actions=True)
    step(node, boundary, 1., (600., 0.))
    node.lateral_offset, node.lateral_offset_owned = -.6, True
    node.publish_planning_factors(1.1, None)
    f = factors(boundary)
    assert len(f) == 1 and f[0].behavior == PlanningFactor.SHIFT_RIGHT
    assert [c.shift_length for c in f[0].control_points] == pytest.approx([-.6, -.6])
    assert f[0].control_points[1].distance == pytest.approx(32., abs=.5)   # 8 m/s: v^2/2 = 32 m
    node.lateral_offset, node.lateral_offset_owned = 0., False
    node.publish_planning_factors(1.2, None)
    assert factors(boundary) == []


def test_markers_deleteall_wall_text_lifetime():
    spec = pf.FactorSpec('STOP', 19, 'ambulance 19 behind, 120 m, tau 12.0 s', 0., (-110., 0.))
    cp = pf.ControlPose(30., 0., 1., 0., 20., 'trajectory_zero')
    out = pf.to_markers([(spec, (cp,), 'APPROACHING')], Time(), 4.049).markers
    assert out[0].action == Marker.DELETEALL
    kinds = {m.ns: m for m in out[1:]}
    wall = kinds['v2x_emergency_yield/wall']
    assert wall.type == Marker.CUBE and (wall.scale.x, wall.scale.y, wall.scale.z) == (.1, 5., 2.)
    assert wall.pose.position.x == pytest.approx(34.049) and wall.pose.position.z == pytest.approx(2.)
    assert (wall.color.r, wall.color.g, wall.color.a) == (1., 0., .5)
    assert wall.lifetime.sec == 1 and wall.lifetime.nanosec == 0
    text = kinds['v2x_emergency_yield/text']
    assert text.text == 'v2x_emergency_yield (ambulance 19 behind, 120 m, tau 12.0 s) [APPROACHING]'
    assert text.pose.position.z == pytest.approx(1.+pf.TEXT_Z_M) and text.scale.z == pf.TEXT_SIZE_M
    assert 'v2x_emergency_yield/ambulance' in kinds and len(kinds['v2x_emergency_yield/line'].points) == 2
    slow = pf.to_markers([(pf.FactorSpec('SLOW_DOWN', 20, 'x', 3.), (cp,), 'APPROACHING')], Time(), 4., 0.)
    assert slow.markers[1].color.g == 1. and slow.markers[1].lifetime.sec == 0
    cleared = pf.to_markers([], Time(), 4.).markers
    assert [m.action for m in cleared] == [Marker.DELETEALL]


# -------------------------------------------------------------------- node
def make(boundary, **overrides):
    boundary.overrides.update(overrides)
    return EmergencyYieldNode()


def factors(boundary):
    return boundary.pubs[FACTOR_TOPIC][-1].factors


def test_node_publishes_empty_array_every_tick_when_idle(boundary):
    node = make(boundary, execute_actions=True)
    step(node, boundary, 1., (600., 0.))                     # 500 m away: idle
    assert factors(boundary) == []
    assert [m.action for m in boundary.pubs[WALL_TOPIC][-1].markers] == [Marker.DELETEALL]
    status = json.loads(boundary.pubs['/v2x/emergency_yield/status'][-1].data)
    assert status['planning_factors']['count'] == 0


def test_node_stop_factor_during_yield_then_cleared(boundary):
    node = make(boundary, execute_actions=True)
    for i in range(8):
        step(node, boundary, 1.+.1*i, (20.+1.5*i, 0.))
    assert node.policy.active
    f = factors(boundary)
    assert len(f) == 1 and f[0].behavior == PlanningFactor.STOP and f[0].module == 'v2x_emergency_yield'
    assert f[0].detail.startswith('ambulance 19, ') and f[0].detail.endswith('m (distance rule)')
    assert f[0].safety_factors.factors[0].points[0].x == pytest.approx(30.5)
    status = json.loads(boundary.pubs['/v2x/emergency_yield/status'][-1].data)
    assert status['planning_factors']['factors'][0]['pose_source'] == 'ego_no_trajectory'
    assert status['planning_factors']['factors'][0]['status'] == 'APPROACHING'
    # Release: the yield ends -> the next tick publishes the cleared array.
    node.policy.active = False
    node.adapter.own_hold = False
    node.publish_planning_factors(2., None)
    assert factors(boundary) == []


def test_node_observation_only_publishes_no_stop_factor(boundary):
    """Passive (2026-12-10 hardening): nothing on Autoware's planning-factor topic or the
    operator's virtual-wall topic; the hypothetical STOP goes to the shadow topic, marked."""
    from cuip_v2x_emergency_yield.action_authority import SHADOW_FACTOR_TOPIC, SHADOW_WALL_TOPIC
    node = make(boundary)                                    # execute_actions False
    for i in range(8):
        step(node, boundary, 1.+.1*i, (20., 0.))
    assert node.policy.active
    assert FACTOR_TOPIC not in boundary.pubs and WALL_TOPIC not in boundary.pubs
    shadow = boundary.pubs[SHADOW_FACTOR_TOPIC][-1].factors
    assert shadow and all(f.detail.startswith('SHADOW, NOT EXECUTED: ') for f in shadow)
    assert boundary.pubs[SHADOW_WALL_TOPIC]
    assert node.factor_summary['hypothetical'] is True


def test_node_shutdown_clears_or_keeps_held_stop(boundary):
    node = make(boundary, execute_actions=True)
    step(node, boundary, 1., (600., 0.))
    node.publish_planning_factors_on_shutdown()
    assert factors(boundary) == []
    node.adapter.own_hold = True                             # the moderate stop survives the process
    node.publish_planning_factors_on_shutdown()
    f = factors(boundary)
    assert len(f) == 1 and f[0].behavior == PlanningFactor.STOP
    assert f[0].detail.endswith('node exited; own moderate stop still held (operator release required)')
    walls = [m for m in boundary.pubs[WALL_TOPIC][-1].markers if m.action == Marker.ADD]
    assert walls and all(m.lifetime.sec == 0 and m.lifetime.nanosec == 0 for m in walls)


def test_node_factors_can_be_disabled(boundary):
    node = make(boundary, execute_actions=True, **{'planning_factors.enabled': False})
    step(node, boundary, 1., (600., 0.))
    assert boundary.pubs[FACTOR_TOPIC] == []
