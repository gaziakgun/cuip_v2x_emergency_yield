"""Re-trigger suppression after a completed yield or an operator release (2026-12-03).

Policy tests are ROS-free; node tests use the mocked ROS boundary of
test_native_node (no DDS, no RPC)."""
from types import SimpleNamespace as NS
import math

import pytest

from cuip_v2x_emergency_yield.retrigger import RetriggerConfig, RetriggerSuppression
from cuip_v2x_emergency_yield.yield_decision import Observation, YieldDecision

from test_native_node import boundary  # noqa: F401  (mocked ROS boundary fixture)

READY = dict(autonomous=True, route_ready=True)


# ---------------------------------------------------------------- policy

def armed(**kw):
    r = RetriggerSuppression(RetriggerConfig(**kw))
    r.arm(19, 'completed', 100.)
    return r


def test_nothing_is_suppressed_before_arming():
    r = RetriggerSuppression()
    assert not r.step(100., 19, 100., -50., 50.) and not r.active


def test_same_station_behind_or_inside_the_radius_stays_suppressed():
    r = armed()
    assert r.step(101., 19, 101., -40., 40.)        # behind
    assert r.step(102., 19, 102., 30., 30.)         # ahead but inside the release radius
    assert r.step(103., 19, 103., -200., 200.)      # behind, beyond the radius: not "ahead"
    assert r.step(104., 19, 104., None, None)       # position unknown
    assert r.active


def test_seen_ahead_beyond_the_release_radius_clears():
    r = armed(release_radius_m=150.)
    assert r.step(101., 19, 101., 140., 150.)        # exactly at the radius: not beyond
    assert not r.step(102., 19, 102., 151., 151.)
    assert not r.active and 'ahead' in r.cleared_reason


def test_srm_silence_clears_after_n_seconds():
    r = armed(srm_silence_s=10.)
    assert r.step(109.9, 19, 100., -20., 20.)
    assert not r.step(110., 19, 100., -20., 20.)
    assert not r.active and 'no SRM' in r.cleared_reason


def test_no_srm_ever_clears():
    r = armed()
    assert not r.step(101., 19, math.nan) and not r.active


def test_other_station_is_not_suppressed_and_does_not_clear():
    r = armed()
    assert not r.step(101., 20, 101., -20., 20.)
    assert r.active and r.station_id == 19


@pytest.mark.parametrize('kw', [dict(srm_silence_s=0.), dict(srm_silence_s=math.inf), dict(release_radius_m=-1.)])
def test_invalid_config_is_rejected(kw):
    with pytest.raises(ValueError):
        RetriggerConfig(**kw)


def test_suppressed_observation_does_not_start_an_in_lane_yield():
    d = YieldDecision()
    for t in (0., 1., 2.):
        assert d.step(t, Observation(valid=False, distance=math.inf, suppressed=True, **READY)) == 'none'
    assert d.state == 'IDLE' and not d.active


# ---------------------------------------------------------------- node

@pytest.fixture
def clock(monkeypatch):
    now = [1000.]
    import cuip_v2x_emergency_yield.emergency_yield_node as module
    monkeypatch.setattr(module.time, 'monotonic', lambda: now[0])
    return now


def make_node(boundary, **params):
    from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
    boundary.overrides.update(dict(dict(execute_actions=True), **params))
    return EmergencyYieldNode()


def place(node, clock, amb_x, amb_y=0.):
    """Ego at the origin heading +x; fresh SRM with the ambulance at (amb_x, amb_y)."""
    node.ego = NS(pose=NS(pose=NS(position=NS(x=0., y=0., z=0.), orientation=NS(x=0., y=0., z=0., w=1.))),
                  twist=NS(twist=NS(linear=NS(x=0., y=0., z=0.))))
    node.fresh = lambda *a: True
    node.srm_receipt = clock[0]
    node.tracker.estimate = lambda now: NS(x=amb_x, y=amb_y, vx=5., vy=0., speed=5., reliable=True,
                                           generation=node.last_generation, time=0.)
    return Observation(valid=True, distance=math.hypot(amb_x, amb_y), **READY)


def test_parameter_reaches_the_policy(boundary):
    node = make_node(boundary, **{'retrigger.srm_silence_s': 4.5})
    assert node.retrigger.c.srm_silence_s == 4.5
    assert node.retrigger.c.release_radius_m == node.policy.c.yield_release_distance_m


def test_completed_in_lane_yield_arms_once_and_suppresses_a_catch_up(boundary, clock):
    node = make_node(boundary)
    node.policy.resumed, node.policy.active = True, False
    node.note_completion()
    assert node.retrigger.active and node.retrigger.cause == 'completed'
    node.retrigger.clear('test')
    node.note_completion()                      # still the same completion: no re-arm
    assert not node.retrigger.active
    node.policy.resumed = False
    node.note_completion()
    node.policy.resumed = True
    node.note_completion()                      # a new completion arms again
    assert node.retrigger.active
    # The ego catches up with the slow ambulance from behind (ambulance 40 m ahead).
    obs = node.apply_srm_hold(0., place(node, clock, 40.))
    assert obs.suppressed and not obs.valid and 're-trigger suppressed' in obs.reason
    d = YieldDecision(node.policy.c)
    assert d.step(0., obs) == 'none' and d.state == 'IDLE'


def test_native_completed_arms_suppression(boundary, clock):
    node = make_node(boundary)
    node.native = NS(policy=NS(state='COMPLETED'))
    node.note_completion()
    assert node.retrigger.active and node.retrigger.cause == 'completed'


def test_release_yield_arms_suppression_by_station(boundary, clock):
    node = make_node(boundary)
    node.srm_receipt = clock[0]
    r = node.release_yield(None, NS(success=None, message=''))
    assert r.success and node.retrigger.active and node.retrigger.cause == 'manual_release'
    assert node.retrigger.station_id == node.p['station_id']


def test_new_srm_acquisition_of_the_same_station_stays_suppressed(boundary, clock):
    node = make_node(boundary)
    node.arm_retrigger('completed')
    node.last_generation = 5                    # a new acquisition after an SRM gap < N s
    clock[0] += 3.
    obs = node.apply_srm_hold(0., place(node, clock, -60.))
    assert obs.suppressed and node.retrigger.active


def test_ahead_beyond_release_radius_clears_and_a_later_approach_triggers(boundary, clock):
    node = make_node(boundary)
    node.arm_retrigger('completed')
    obs = node.apply_srm_hold(0., place(node, clock, 160.))
    assert not obs.suppressed and obs.valid and not node.retrigger.active
    obs = node.apply_srm_hold(0., place(node, clock, -60.))
    assert not obs.suppressed and obs.valid


def test_behind_beyond_release_radius_does_not_clear(boundary, clock):
    node = make_node(boundary)
    node.arm_retrigger('manual_release')
    obs = node.apply_srm_hold(0., place(node, clock, -160.))
    assert obs.suppressed and node.retrigger.active


def test_srm_silence_clears_suppression(boundary, clock):
    node = make_node(boundary, **{'retrigger.srm_silence_s': 10.})
    node.arm_retrigger('completed')
    place(node, clock, -60.)
    clock[0] += 10.                             # last SRM 10 s ago
    obs = node.apply_srm_hold(0., Observation(valid=False, **READY))
    assert not obs.suppressed and not node.retrigger.active
    obs = node.apply_srm_hold(0., place(node, clock, -60.))
    assert not obs.suppressed and obs.valid


def test_suppression_does_not_hide_the_ambulance_during_a_yield(boundary, clock):
    node = make_node(boundary)
    node.arm_retrigger('manual_release')
    node.policy.active = True                   # the release path still needs the position
    obs = node.apply_srm_hold(0., place(node, clock, 40.))
    assert not obs.suppressed and obs.valid and node.retrigger.active


def test_status_reports_the_suppression(boundary, clock):
    node = make_node(boundary)
    node.arm_retrigger('completed')
    st = node.retrigger.status(clock[0]+2.)
    assert st['active'] and st['cause'] == 'completed' and st['age_s'] == 2. and st['station_id'] == 19
