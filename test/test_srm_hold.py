"""SRM-timeout hold, operator release and velocity-limit ownership (2026-12-02).

The policy tests are ROS-free; the node tests use the mocked ROS boundary of
test_native_node (no DDS, no RPC)."""
from types import SimpleNamespace as NS
import json
import math

import pytest

from cuip_v2x_emergency_yield.srm_hold import (NOT_PASSED, PASSED, UNKNOWN, SrmHoldConfig, SrmHoldPolicy,
                                                classify)
from cuip_v2x_emergency_yield.yield_decision import Observation, YieldDecision

import test_native_pull_over as native
from test_native_node import boundary  # noqa: F401  (mocked ROS boundary fixture)


def track(x, y, vx, vy, reliable=True):
    return NS(x=x, y=y, vx=vx, vy=vy, reliable=reliable)


# ---------------------------------------------------------------- classify

def test_ambulance_ahead_and_moving_away_is_passed():
    label, detail = classify(track(130., 0., 15., 0.), 100., 0., 0., 0., .5)
    assert label == PASSED and detail['longitudinal_m'] == 30. and detail['opening_rate_mps'] == 15.


def test_passed_ambulance_against_a_moving_ego_uses_relative_velocity():
    # Ahead, but slower than the ego: range closes, not "moving away".
    assert classify(track(130., 0., 5., 0.), 100., 0., 0., 8., .5)[0] == NOT_PASSED
    # Ahead and faster than the ego by more than min_opening.
    assert classify(track(130., 0., 10., 0.), 100., 0., 0., 8., .5)[0] == PASSED


@pytest.mark.parametrize('amb', [
    track(60., 0., 15., 0.),     # behind, approaching
    track(60., 0., -15., 0.),    # behind, moving away (head-on that already passed): conservative
    track(100., 3.5, 15., 0.),   # beside
    track(130., 0., 0., 0.),     # ahead, stationary
    track(130., 0., -15., 0.),   # ahead, oncoming
])
def test_everything_else_is_not_passed(amb):
    assert classify(amb, 100., 0., 0., 0., .5)[0] == NOT_PASSED


def test_heading_is_taken_from_the_ego_yaw():
    # Ego heading +y; ambulance 30 m along +y and moving away.
    assert classify(track(0., 30., 0., 15.), 0., 0., math.pi/2, 0., .5)[0] == PASSED
    # Same ambulance with the ego facing -y: it is behind.
    assert classify(track(0., 30., 0., 15.), 0., 0., -math.pi/2, 0., .5)[0] == NOT_PASSED


@pytest.mark.parametrize('amb,ego', [
    (None, (0., 0., 0., 0.)),
    (track(30., 0., 15., 0., reliable=False), (0., 0., 0., 0.)),
    (track(math.nan, 0., 15., 0.), (0., 0., 0., 0.)),
    (track(30., 0., 15., 0.), (0., 0., math.inf, 0.)),
    (track(0., 0., 15., 0.), (0., 0., 0., 0.)),
])
def test_unreliable_or_invalid_state_is_unknown(amb, ego):
    assert classify(amb, *ego, .5)[0] == UNKNOWN


@pytest.mark.parametrize('kw', [dict(passed_release_grace_s=-1.), dict(passed_release_grace_s=math.nan),
                                dict(max_hold_s=math.inf), dict(min_opening_mps=-.1),
                                dict(warn_period_s=0.)])
def test_invalid_configuration_is_rejected(kw):
    with pytest.raises(ValueError):
        SrmHoldConfig(**kw)


# ---------------------------------------------------------------- policy

def holding(label=NOT_PASSED, **config):
    policy = SrmHoldPolicy(SrmHoldConfig(**config))
    policy.observe(label, dict(reason='fixture'))
    assert not policy.step(0., True, True).active          # fresh SRM: no hold
    return policy


def test_case1_passed_and_moving_away_releases_after_the_grace():
    p = holding(PASSED)
    s = p.step(10., True, False)
    assert s.active and s.case == 'passed_grace' and s.event == 'started' and not s.release
    assert s.remaining_s == 2. and not s.warn
    s = p.step(11.9, True, False)
    assert not s.release and abs(s.remaining_s-.1) < 1e-9
    s = p.step(12., True, False)
    assert s.release and s.event == 'released' and s.remaining_s == 0.
    s = p.step(12.1, True, False)
    assert s.release and s.event == ''                      # latched, reported once


def test_case2_holds_for_max_hold_warning_each_second_then_escalates_without_release():
    # Changed 2026-12-10 (requirement: never release solely because the maximum
    # hold elapsed). Before: the maximum hold granted a release.
    p = holding(NOT_PASSED)
    warns, events = [], []
    for i in range(0, 601):
        t = 10.+i*.1
        s = p.step(t, True, False)
        events.append(s.event)
        if s.warn:
            warns.append(round(t, 1))
        if t < 40.-1e-9:
            assert not s.release and s.case == 'max_hold' and not s.operator_required
            assert abs(s.remaining_s-(40.-t)) < 1e-6
        else:
            assert not s.release and s.operator_required and s.remaining_s is None
    assert events.count('escalated') == 1 and 'released' not in events
    assert s.active and 'maximum hold elapsed' in s.reason and 'operator release' in s.reason
    assert 'communication loss is not passage' in s.reason
    assert warns == [10.+i for i in range(61)]               # keeps warning: the hold persists


def test_unknown_last_state_also_uses_max_hold():
    s = holding(UNKNOWN).step(0., True, False)
    assert s.case == 'max_hold'


def test_never_seen_ambulance_uses_max_hold():
    p = SrmHoldPolicy()
    assert p.step(0., True, False).case == 'max_hold'


def test_max_hold_zero_or_negative_holds_indefinitely():
    for value in (0., -1.):
        p = holding(NOT_PASSED, max_hold_s=value)
        s = p.step(0., True, False)
        assert s.case == 'indefinite' and s.remaining_s is None
        assert s.operator_required                           # escalated at once
        s = p.step(1e6, True, False)
        assert s.active and not s.release and s.warn and 'operator release' in s.reason


def test_passed_grace_is_independent_of_an_indefinite_max_hold():
    p = holding(PASSED, max_hold_s=0.)
    p.step(0., True, False)
    assert p.step(2., True, False).release


def test_new_valid_srm_cancels_the_hold_and_restarts_it_from_zero():
    p = holding(NOT_PASSED)
    p.step(0., True, False)
    p.step(20., True, False)
    s = p.step(21., True, True)
    assert not s.active and s.event == 'cancelled' and 'timeout cancelled' in s.reason
    p.observe(NOT_PASSED, {})
    s = p.step(22., True, False)
    assert s.event == 'started' and s.remaining_s == 30.     # full hold again


def test_new_srm_after_the_release_cancels_the_grant():
    p = holding(PASSED)
    p.step(0., True, False)
    assert p.step(2., True, False).release
    s = p.step(2.5, True, True)
    assert not s.release and s.event == 'cancelled'


def test_the_case_is_fixed_at_the_start_of_the_hold():
    p = holding(NOT_PASSED)
    p.step(0., True, False)
    p.observe(PASSED, {})                                   # no fresh SRM can do this, but be explicit
    assert p.step(5., True, False).case == 'max_hold'


def test_hold_ends_silently_when_the_yield_ends():
    p = holding(NOT_PASSED)
    p.step(0., True, False)
    s = p.step(1., False, False)
    assert not s.active and s.event == '' and p.since is None


def test_no_hold_without_an_active_yield():
    p = holding(NOT_PASSED)
    for t in range(100):
        assert not p.step(float(t), False, False).active


def test_status_dictionary_reports_reason_and_remaining_time():
    p = holding(NOT_PASSED)
    p.step(0., True, False)
    p.step(12.25, True, False)
    d = p.as_dict()
    assert d['active'] and d['case'] == 'max_hold' and d['remaining_s'] == 17.75
    assert d['last_known_ambulance'] == NOT_PASSED and 'protective hold' in d['reason']
    assert d['operator_required'] is False and d['passage_basis'] == 'no_passage_evidence'
    json.dumps(d)


# ---------------------------------------------------------------- in-lane decision

READY = dict(autonomous=True, route_ready=True, hold_observed=True, stop_accepted=True,
             ego_speed=0., resume_ready=True)


def waiting_decision():
    d = YieldDecision()
    for t in (0., .6):
        d.step(t, Observation(valid=True, distance=80., sample_time=t, **READY))
    for t in (.7, 1.8):
        d.step(t, Observation(valid=True, distance=80., sample_time=t, **READY))
    assert d.state == 'WAITING_FOR_AMBULANCE'
    return d


def lost(**kw):
    values = dict(READY, valid=False, reason='SRM stale')
    values.update(kw)
    return Observation(**values)


def test_without_a_grant_an_srm_timeout_keeps_holding():
    d = waiting_decision()
    for t in range(2, 100):
        assert d.step(float(t), lost()) != 'release_stop'
    assert d.state == 'WAITING_FOR_AMBULANCE' and 'holding yield' in d.reason


@pytest.mark.parametrize('grant', ['srm_timeout_grace', 'srm_timeout_max_hold', 'manual'])
def test_grant_releases_through_resuming_to_idle(grant):
    d = waiting_decision()
    assert d.step(2., lost(release_grant=grant)) == 'release_stop' and d.state == 'RESUMING'
    assert d.step(2.1, lost(release_grant=grant)) == 'release_stop' and d.state == 'RESUMING'
    d.step(2.2, lost(release_grant=grant, released=True))
    assert d.state == 'IDLE' and d.resumed and not d.active


def test_timeout_grant_waits_for_standstill_but_manual_does_not():
    for grant, released in (('srm_timeout_max_hold', False), ('manual', True)):
        d = YieldDecision()
        for t in (0., .6):
            d.step(t, Observation(valid=True, distance=80., sample_time=t, **dict(READY, ego_speed=5.)))
        assert d.state == 'STOPPING'
        action = d.step(1., lost(release_grant=grant, ego_speed=5.))
        assert (action == 'release_stop') is released
        assert (d.state == 'RESUMING') is released


@pytest.mark.parametrize('change,text', [
    (dict(resume_ready=False), 'awaiting valid unchanged route'),
    (dict(stop_accepted=False), 'awaiting standstill'),
    (dict(context_changed=True), 'automatic release inhibited'),
])
def test_grant_never_bypasses_the_release_checks(change, text):
    d = waiting_decision()
    assert d.step(2., lost(release_grant='manual', **change)) != 'release_stop'
    assert d.state != 'RESUMING' and text in d.reason


def test_losing_the_grant_while_resuming_reasserts_the_stop():
    d = waiting_decision()
    d.step(2., lost(release_grant='srm_timeout_max_hold'))
    assert d.step(2.1, lost()) == 'request_stop' and d.state == 'STOPPING'


def test_suppressed_ambulance_does_not_retrigger():
    d = YieldDecision()
    for t in (0., .3, .6, 1.):
        assert d.step(t, Observation(valid=False, distance=math.inf, suppressed=True, **READY)) == 'none'
    assert d.state == 'IDLE' and 're-trigger suppressed' in d.reason and not d.active


# ---------------------------------------------------------------- native pull-over policy

STALE = dict(fresh=False, distance=math.inf)


def test_maneuver_continues_under_the_srm_hold_instead_of_failing():
    f = native.pulling()
    f.step(.7, native.observation(sample_time=.7, route_identity='temporary', srm_hold=True, **STALE))
    assert f.state == 'PULLING_OVER'
    f = native.pulling()
    f.step(.7, native.observation(sample_time=.7, route_identity='temporary', **STALE))
    assert f.state == 'ERROR'                                 # no hold: unchanged fail-closed behaviour


def test_waiting_in_the_refuge_is_held_under_the_srm_hold():
    f = native.arrived_waiting()
    for t in (2., 5., 20.):
        cmd = f.step(t, native.arrived_input(t, stop_observed=True, stop_accepted=True, srm_hold=True, **STALE))
        assert cmd.kind == 'request_stop' and f.state == 'WAITING_FOR_AMBULANCE'


def test_cleared_yield_in_the_refuge_resumes_on_the_original_mission():
    f = native.arrived_waiting()
    f.auto_resume = True
    cmd = f.step(2., native.arrived_input(2., stop_observed=True, stop_accepted=True, srm_hold=True,
                                         yield_cleared=True, **STALE))
    assert f.state == 'RESTORING_MISSION' and cmd.kind == 'clear'


def test_cleared_yield_without_auto_resume_requests_the_return():
    f = native.arrived_waiting()
    f.step(2., native.arrived_input(2., stop_observed=True, stop_accepted=True, srm_hold=True,
                                   yield_cleared=True, **STALE))
    assert f.state in ('REQUESTING_RETURN', 'COMPLETED', 'RESTORING_MISSION')
    assert f.state != 'ERROR'


def test_in_lane_fallback_resumes_with_a_grant_without_the_timing():
    f = native.fallback_restored(native.fallen_back())
    obs = native.observation(sample_time=2., srm_hold=True, yield_cleared=True,
                             **dict(native.RESTORED, **STALE))
    cmd = f.step(2., obs)
    assert f.state == 'ENGAGING' and cmd.kind == 'request_stop'     # no reroute; plan check, then release


def test_in_lane_fallback_does_not_resume_on_a_hold_alone():
    f = native.fallback_restored(native.fallen_back())
    for t in (2., 5., 30.):
        f.step(t, native.observation(sample_time=t, srm_hold=True, **dict(native.RESTORED, **STALE)))
    assert f.state == 'FALLBACK_STOP'


def test_grant_without_hold_or_fresh_srm_does_not_resume_the_fallback():
    f = native.fallback_restored(native.fallen_back())
    f.step(2., native.observation(sample_time=2., yield_cleared=True, **dict(native.RESTORED, **STALE)))
    assert f.state == 'FALLBACK_STOP'


# ---------------------------------------------------------------- node

@pytest.fixture
def clock(monkeypatch):
    now = [1000.]
    import cuip_v2x_emergency_yield.emergency_yield_node as module
    monkeypatch.setattr(module.time, 'monotonic', lambda: now[0])
    return now


def make_node(boundary, **params):
    from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
    boundary.overrides.update(params)
    return EmergencyYieldNode()


def call_release(node):
    return node.release_yield(None, NS(success=None, message=''))


@pytest.mark.parametrize('execute', [True, False])
def test_node_starts_without_any_velocity_limit_message(boundary, execute):
    make_node(boundary, execute_actions=execute)
    topics = ('/planning/scenario_planning/clear_velocity_limit',
              '/planning/scenario_planning/max_velocity_candidates')
    if execute:
        assert not any(boundary.pubs[t] for t in topics)
    else:
        # Passive: the publishers do not even exist (action_authority.py).
        assert not any(t in boundary.pubs for t in topics)


def test_srm_hold_parameters_reach_the_policy(boundary):
    node = make_node(boundary, **{'srm_hold.max_hold_s': 0., 'srm_hold.passed_release_grace_s': 3.5})
    assert node.srm_hold.c.max_hold_s == 0. and node.srm_hold.c.passed_release_grace_s == 3.5


def test_release_yield_is_refused_when_actions_are_disabled(boundary, clock):
    node = make_node(boundary)
    node.policy.active = True
    r = call_release(node)
    assert not r.success and 'actions disabled' in r.message and node.manual_release is None


def test_release_yield_with_nothing_held(boundary, clock):
    node = make_node(boundary, execute_actions=True)
    r = call_release(node)
    assert not r.success and 'nothing to release' in r.message


def test_release_yield_during_a_yield_grants_manual_release(boundary, clock):
    node = make_node(boundary, execute_actions=True)
    node.policy.active = True
    node.last_generation = 7
    r = call_release(node)
    assert r.success and node.manual_release['generation'] == 7 and node.suppressed_generation == 7
    obs = node.apply_srm_hold(0., Observation(valid=False))
    assert obs.release_grant == 'manual' and node.native_yield_cleared
    assert obs.resume_ready is bool(node.release_checks_ready)


def test_release_yield_without_a_yield_suppresses_a_fresh_ambulance(boundary, clock):
    node = make_node(boundary, execute_actions=True)
    node.srm_receipt = clock[0]
    node.last_generation = 3
    r = call_release(node)
    assert r.success and node.manual_release is None and node.suppressed_generation == 3


def test_srm_max_hold_escalates_to_the_operator_and_never_grants_a_release(boundary, clock):
    # Changed 2026-12-10: before, the maximum hold produced 'srm_timeout_max_hold'.
    node = make_node(boundary, execute_actions=True, **{'srm_hold.max_hold_s': 5.})
    node.policy.active = True                               # yield held, no SRM at all
    obs = node.apply_srm_hold(0., Observation(valid=False))
    assert node.srm_hold.status.active and node.srm_hold.status.case == 'max_hold' and not obs.release_grant
    for _ in range(20):
        clock[0] += 5.
        obs = node.apply_srm_hold(0., Observation(valid=False))
        assert not obs.release_grant and not node.release_grant and not node.native_yield_cleared
    assert node.srm_hold.status.operator_required and 'operator release' in obs.reason
    action = node.operator_action_status()
    assert action['required'] and '~/release_yield' in action['procedure']
    node.policy.active = False                              # yield ended: hold ends
    obs = node.apply_srm_hold(0., Observation(valid=False))
    assert not obs.release_grant and not node.srm_hold.status.active


def test_srm_loss_after_a_confirmed_passage_grants_the_grace_release_through_the_node(boundary, clock):
    # Node-level counterpart of the replaced max-hold grant test: the only timeout
    # grant left is srm_timeout_grace, after a passage of the same encounter was
    # observed for passage_confirmation_s; never before the grace elapses.
    node = make_node(boundary, execute_actions=True)
    encounter = ('generation', node.last_generation)
    start = clock[0]
    for i in range(16):                                     # 1.5 s of passed-and-opening samples
        node.srm_hold.observe(PASSED, dict(reason='ahead of the ego and moving away'),
                              now=start+i*.1, encounter=encounter)
    clock[0] = start+1.6
    node.policy.active = True                               # yield held, SRMs now lost
    obs = node.apply_srm_hold(0., Observation(valid=False))
    assert node.srm_hold.status.case == 'passed_grace' and not obs.release_grant
    clock[0] += node.srm_hold.c.passed_release_grace_s-.1
    obs = node.apply_srm_hold(0., Observation(valid=False))
    assert not obs.release_grant                            # grace not over yet
    clock[0] += .2
    obs = node.apply_srm_hold(0., Observation(valid=False))
    assert obs.release_grant == 'srm_timeout_grace' and node.release_grant == 'srm_timeout_grace'
    assert not node.srm_hold.status.operator_required


def test_status_reports_hold_reason_and_remaining_time(boundary, clock):
    node = make_node(boundary, execute_actions=True, **{'srm_hold.max_hold_s': 30.})
    node.policy.active = True
    node.apply_srm_hold(0., Observation(valid=False))
    clock[0] += 10.
    node.apply_srm_hold(0., Observation(valid=False))
    d = node.srm_hold.as_dict()
    assert d['active'] and d['remaining_s'] == 20. and 'SRM timeout' in d['reason']


@pytest.mark.parametrize('signame', ['SIGINT', 'SIGTERM'])
def test_main_handles_sigint_and_sigterm_and_clears_only_an_own_limit(monkeypatch, signame):
    """SIGINT may be inherited as ignored (background/supervisor start); main must
    still install a handler for it, and the shutdown path must run."""
    import signal
    import cuip_v2x_emergency_yield.emergency_yield_node as module
    handlers, calls = {}, []
    monkeypatch.setattr(signal, 'signal', lambda sig, h: handlers.__setitem__(sig, h))
    monkeypatch.setattr(module.rclpy, 'init', lambda **kw: calls.append('init'))
    monkeypatch.setattr(module.rclpy, 'ok', lambda: False)
    node = NS(release_own_velocity_limit_on_shutdown=lambda: calls.append('release_own'),
              destroy_node=lambda: calls.append('destroy'))
    monkeypatch.setattr(module, 'EmergencyYieldNode', lambda: node)

    def spin(n):
        handlers[getattr(signal, signame)](getattr(signal, signame), None)
    monkeypatch.setattr(module.rclpy, 'spin', spin)
    module.main()
    assert signal.SIGINT in handlers and signal.SIGTERM in handlers
    assert calls == ['init', 'release_own', 'destroy']
    # A second signal (launch + process group) must not interrupt the shutdown path.
    assert handlers[signal.SIGINT] is signal.SIG_IGN and handlers[signal.SIGTERM] is signal.SIG_IGN


def test_release_yield_refuses_an_adopted_or_context_changed_stop(boundary, clock):
    node = make_node(boundary, execute_actions=True)
    node.policy.adopt_hold()
    node.policy.context_changed = True
    r = call_release(node)
    assert not r.success and 'reset_stop --confirm-scene-clear' in r.message and node.manual_release is None


def test_reset_stop_waits_for_the_coordinator_service_not_a_graph_snapshot():
    """reset_stop must not miss a running coordinator because its own participant
    has just started (sim: the stop was released without prepare_reset and the
    coordinator stopped again at once)."""
    from types import SimpleNamespace
    from cuip_v2x_emergency_yield.reset_stop import StopReset
    waits = []

    class Client:
        def __init__(self, up):
            self.up = up

        def wait_for_service(self, timeout_sec):
            waits.append(timeout_sec)
            return self.up
    for up, snapshot, expected in ((True, [], True), (False, [], False),
                                   (False, [('emergency_yield', '/')], True)):
        fake = SimpleNamespace(create_client=lambda kind, name, up=up: Client(up),
                               destroy_client=lambda c: None,
                               get_node_names_and_namespaces=lambda snapshot=snapshot: snapshot)
        assert StopReset.present(fake, '/v2x/emergency_yield/prepare_reset', 'emergency_yield') is expected
    assert waits and all(w >= 3. for w in waits)
