"""Rejected pull-over request recovery, routing outcome classes and SRM-loss handling (2026-12-10).

Background: on 2026-12-09 Autoware's Mission Planner refused a pull-over reroute
("Length of lane where original and B target (= 48.81) is less than safety
length (= 50.13), so reroute is not safe."; ADAPI ERROR_REROUTE_FAILED "New route
is not safe. Reroute failed."). The refused request invalidated the owned request
scope, which made the runtime context invalid, so the generic "stale
SRM/localization or changed projection/map/acquisition" ERROR fired before the
specific routing handling; the ERROR then held the stop indefinitely.

Every test checks state transitions AND the emitted intents (no unintended stop
release, no route request, no premature acceleration). No ROS graph, no RPC."""
from dataclasses import replace
from types import SimpleNamespace as NS
import math

import pytest

from cuip_v2x_emergency_yield.native_pull_over import NativePullOver, DELEGATED
from cuip_v2x_emergency_yield.routing_adapter import RoutingAdapter
from cuip_v2x_emergency_yield.srm_hold import NOT_PASSED, PASSED, SrmHoldConfig, SrmHoldPolicy
from cuip_v2x_emergency_yield.yield_decision import Observation, YieldDecision

import test_native_pull_over as native

AUTOWARE_MESSAGE = 'New route is not safe. Reroute failed.'
ROUTE_INTENTS = ('pull_over', 'return', 'clear', 'set_return', 'engage')
REJECTED = dict(trigger=True, rpc_key='1:pull_over', rpc_state='rejected', rpc_cause='explicit_rejection',
                rpc_message=AUTOWARE_MESSAGE, inside_original_corridor=True)


def obs(t, **kw):
    values = dict(trigger=True, inside_original_corridor=True)
    values.update(kw)
    return native.observation(sample_time=t, **values)


def requested():
    """Classifier pull-over mode: REQUESTING_PULL_OVER for session 1."""
    f = NativePullOver()
    assert f.step(0., obs(0.)).kind == 'none'
    intent = f.step(.5, obs(.5))
    assert f.state == 'REQUESTING_PULL_OVER' and intent.kind == 'pull_over' and intent.key == '1:pull_over'
    return f


def delegated():
    f = requested()
    intent = f.step(.7, obs(.7, **REJECTED))
    assert f.state == DELEGATED and intent.kind == 'none', f.reason
    return f


def kinds(f, steps):
    return [f.step(t, o).kind for t, o in steps]


# 1 + 2 ------------------------------------------------------ definitive rejection
def test_definitive_rejection_with_unchanged_mission_hands_over_to_in_lane_without_any_action():
    f = requested()
    intent = f.step(.7, obs(.7, **REJECTED))
    assert f.state == DELEGATED and intent.kind == 'none'
    assert AUTOWARE_MESSAGE in f.reason and 'explicit_rejection' in f.reason
    assert 'stale SRM' not in f.reason
    assert f.handover['accepted'] and f.handover['blockers'] == [] and not f.handover['stop_transferred']
    assert f.handover['original_route_id'] == f.mission.identity
    # The native machine no longer owns a maneuver: the in-lane policy owns stop/release.
    assert f.active and f.delegated and not f.owns_maneuver
    assert not f.lateral_move_started and not f.operator_hold and f.owned_route_id is None


def test_rejected_request_continues_as_in_lane_yield_and_completes_with_it():
    f = delegated()
    steps = [(1.+i*.1, obs(1.+i*.1, encounter_live=True)) for i in range(20)]
    steps += [(3.+i*.1, obs(3.+i*.1, encounter_live=True, inlane_active=True)) for i in range(50)]
    assert set(kinds(f, steps)) == {'none'}                 # never a stop, release or route intent
    assert f.state == DELEGATED and 'in-lane yield active' in f.reason
    assert f.step(9., obs(9., inlane_active=False, inlane_completed=True)).kind == 'none'
    assert f.state == 'COMPLETED' and 'in-lane yield completed' in f.reason
    assert f.mission is None and not f.route_attempted


def test_delegation_ends_without_release_when_the_encounter_stops_asking_before_the_in_lane_trigger():
    f = delegated()
    assert f.step(1., obs(1., encounter_live=False)).kind == 'none'
    assert f.state == DELEGATED                              # confirmation interval first
    assert f.step(1.+f.c.passed_confirmation_s+.01, obs(3.1, encounter_live=False)).kind == 'none'
    assert f.state == 'NORMAL' and 'nothing held, nothing released' in f.reason
    assert f.mission is None and not f.route_attempted


def test_delegation_idle_timer_restarts_when_the_encounter_asks_again():
    f = delegated()
    f.step(1., obs(1., encounter_live=False))
    f.step(2., obs(2., encounter_live=True))
    f.step(2.5, obs(2.5, encounter_live=False))
    f.step(4., obs(4., encounter_live=False))
    assert f.state == DELEGATED


# 3 ---------------------------------------------------------- routing outcome classes
class Future:
    def __init__(self):self.callbacks = [];self.value = None
    def add_done_callback(self, cb):self.callbacks.append(cb)
    def result(self):
        if isinstance(self.value, Exception):raise self.value
        return self.value
    def finish(self, value):
        self.value = value
        for cb in self.callbacks:cb(self)


class Client:
    def __init__(self, ready=True):self.ready = ready;self.calls = [];self.future = None
    def service_is_ready(self):return self.ready
    def call_async(self, request):
        self.calls.append(request);self.future = Future()
        return self.future


def router(ready=True):
    clients = {}
    def create_client(service, name):
        clients[name] = Client(ready)
        return clients[name]
    clock = NS(now=lambda: NS(to_msg=lambda: __import__('builtin_interfaces.msg', fromlist=['Time']).Time()))
    node = NS(create_client=create_client, get_clock=lambda: clock)
    return RoutingAdapter(node, enabled=True, dry_run=False, timeout_s=5.), clients


GOAL = dict(goal=native.pose(150., -4.), waypoints=[], allow_goal_modification=True)


def test_service_unavailable_before_dispatch_is_a_definitive_rejection_and_is_never_retried():
    r, clients = router(ready=False)
    outcome = r.submit('1:pull_over', 'pull_over', GOAL, 0., authorized=True)
    assert outcome.state == 'rejected' and outcome.cause == 'service_unavailable'
    assert not outcome.dispatched and outcome.definitive_rejection
    assert not any(c.calls for c in clients.values())
    assert r.submit('1:pull_over', 'pull_over', GOAL, 1., authorized=True) is outcome   # key used once
    f = requested()
    intent = f.step(.7, obs(.7, **dict(REJECTED, rpc_cause='service_unavailable',
                                      rpc_message='routing service unavailable')))
    assert f.state == DELEGATED and intent.kind == 'none'


def test_explicit_autoware_rejection_is_recorded_with_message_and_code():
    r, clients = router()
    outcome = r.submit('1:pull_over', 'pull_over', GOAL, 0., authorized=True)
    assert outcome.state == 'pending' and outcome.dispatched
    client = clients['/api/routing/change_route_points']
    client.future.finish(NS(status=NS(success=False, code=50003, message=AUTOWARE_MESSAGE)))
    assert outcome.state == 'rejected' and outcome.cause == 'explicit_rejection' and outcome.definitive_rejection
    assert outcome.message == AUTOWARE_MESSAGE and outcome.code == 50003 and r.future is None
    assert outcome.as_dict()['dispatched'] is True


# 4 ------------------------------------------------------------- unknown outcome
def test_routing_timeout_is_unknown_never_definitive_and_a_late_answer_cannot_change_that():
    r, clients = router()
    outcome = r.submit('1:pull_over', 'pull_over', GOAL, 0., authorized=True)
    assert r.poll(4.9).state == 'pending'
    assert r.poll(5.1).state == 'unknown' and outcome.cause == 'timeout' and not outcome.definitive_rejection
    clients['/api/routing/change_route_points'].future.finish(NS(status=NS(success=False, code=1, message='late')))
    assert outcome.state == 'unknown' and not outcome.definitive_rejection
    assert r.submit('2:pull_over', 'pull_over', GOAL, 6., authorized=True) is None      # nothing after unknown


@pytest.mark.parametrize('changes', [
    dict(rpc_state='unknown', rpc_cause='timeout', routing_unknown=True),
    dict(rpc_state='unknown', rpc_cause='transport_error', routing_unknown=True),
    dict(rpc_state='pending', routing_pending=True, routing_unknown=True)])
def test_unknown_routing_outcome_retains_the_protective_hold(changes):
    f = requested()
    intent = f.step(.7, obs(.7, rpc_key='1:pull_over', **changes))
    assert f.state == 'ERROR' and intent.kind == 'request_stop'
    assert 'routing outcome unknown' in f.reason and 'stale SRM' not in f.reason
    later = kinds(f, [(t, obs(t, encounter_live=False, inlane_completed=True, yield_cleared=True,
                              passed_evidence=True, distance=500.)) for t in (1., 5., 60., 600.)])
    assert later == ['request_stop']*4                       # no timer ends it


# 5 + 16 ---------------------------------------- handover blockers keep the protective hold
@pytest.mark.parametrize('changes,blocker', [
    (dict(rpc_cause=''), 'rejection_cause_not_definitive'),
    (dict(rpc_cause='timeout'), 'rejection_cause_not_definitive'),
    (dict(route_identity='external'), 'original_route_identity_not_verified'),
    (dict(route_version=2), 'route_changed_since_request'),
    (dict(temporary_route_observed=True), 'temporary_route_observed'),
    (dict(unexpected_route=True), 'unexpected_route'),
    (dict(inside_original_corridor=False), 'ego_outside_original_corridor'),
    (dict(fresh=False), 'observation_not_fresh_or_encounter_changed'),
    (dict(track_generation=7), 'observation_not_fresh_or_encounter_changed'),
    (dict(other_stop=True), 'stop_ownership_not_clean'),
    (dict(stop_unknown=True), 'stop_ownership_not_clean'),
    (dict(stop_pending=True), 'stop_ownership_not_clean'),
    (dict(autonomous=False), 'operation_mode_not_autonomous'),
    (dict(context_valid=False), 'runtime_context_invalid'),
    (dict(planner_ready=False), 'planner_not_ready'),
    (dict(route_state='CHANGING'), 'route_state_not_set'),
    (dict(trigger=None), 'in_lane_delegation_requires_classifier_pull_over_mode'),
])
def test_uncertain_or_unsafe_rejection_keeps_the_protective_hold_with_the_specific_reason(changes, blocker):
    f = requested()
    intent = f.step(.7, obs(.7, **dict(REJECTED, **changes)))
    assert f.state == 'ERROR' and intent.kind == 'request_stop'
    assert 'pull-over routing rejected' in f.reason and blocker in f.reason, f.reason
    assert 'stale SRM' not in f.reason and blocker in f.handover['blockers'] and not f.handover['accepted']
    # Never a release, a route call or a silent return to NORMAL afterwards.
    later = kinds(f, [(t, obs(t, **REJECTED)) for t in (1., 10., 100.)])
    assert later == ['request_stop']*3 and f.state == 'ERROR'


def test_lateral_move_started_rejection_requires_the_operator_hold():
    f = requested()
    f.lateral_move_started = True
    assert f.step(.7, obs(.7, **REJECTED)).kind == 'request_stop'
    assert f.state == 'ERROR' and f.operator_hold and 'lateral_move_started' in f.reason


@pytest.mark.parametrize('changes', [dict(route_identity='external'), dict(routing_pending=True),
                                     dict(routing_unknown=True), dict(route_identity='', route_state='UNSET')])
def test_route_or_routing_activity_during_delegation_is_ownership_uncertainty(changes):
    f = delegated()
    intent = f.step(1., obs(1., inlane_active=True, **changes))
    assert f.state == 'ERROR' and intent.kind == 'request_stop'
    assert f.step(5., obs(5., inlane_completed=True)).kind == 'request_stop'


def test_delegated_state_never_emits_a_release_or_route_intent_whatever_the_inputs():
    f = delegated()
    seen = set()
    for i, extra in enumerate([dict(stop_observed=True, stop_accepted=True), dict(yield_cleared=True),
                               dict(passed_evidence=True, distance=500.), dict(other_stop=True),
                               dict(srm_hold=True, fresh=False), dict(inlane_active=True)]):
        seen.add(f.step(1.+i*.1, obs(1.+i*.1, encounter_live=True, **extra)).kind)
    assert seen == {'none'} and f.state == DELEGATED


# 6 + 7 ------------------------------------------------- SRM loss before the yield maneuver
def test_srm_loss_before_the_yield_trigger_starts_nothing():
    f = NativePullOver()
    assert kinds(f, [(t, obs(t, fresh=False)) for t in (0., .5, 1.)]) == ['none']*3
    assert f.state == 'NORMAL' and not f.route_attempted
    d = YieldDecision()
    for t in (0., .5, 1., 5.):
        assert d.step(t, Observation(valid=False, reason='SRM timeout/unknown ambulance position',
                                     autonomous=True, route_ready=True)) == 'none'
    assert not d.active and d.state == 'IDLE'
    hold = SrmHoldPolicy()
    assert not hold.step(0., False, False).active            # no yield, no hold


def test_srm_loss_during_pull_over_evaluation_cancels_it_without_a_request_or_stop():
    f = NativePullOver()
    f.step(0., obs(0.))
    assert f.state == 'EVALUATING'
    assert f.step(.3, obs(.3, fresh=False)).kind == 'none'
    assert f.state == 'NORMAL' and 'no route requested' in f.reason and not f.route_attempted
    assert f.session == 0 and f.mission is None


# 8 + 9 ------------------------------------------------ SRM loss with the ambulance approaching
def waiting_in_lane():
    d = YieldDecision()
    for t in (0., .6):
        d.step(t, Observation(valid=True, distance=80., sample_time=t, trigger=True, autonomous=True,
                              route_ready=True))
    for t in (1., 2.2):
        d.step(t, Observation(valid=True, distance=60., sample_time=t, clear=False, autonomous=True,
                              route_ready=True, hold_observed=True, stop_accepted=True, ego_speed=0.))
    assert d.state == 'WAITING_FOR_AMBULANCE'
    return d


def test_srm_loss_while_approaching_holds_and_the_maximum_hold_never_releases():
    d = waiting_in_lane()
    hold = SrmHoldPolicy(SrmHoldConfig(max_hold_s=30.))
    hold.observe(NOT_PASSED, dict(reason='behind (or beside) the ego'), now=0., encounter=('station', 1))
    actions = []
    for i in range(0, 1201):                                 # 120 s without SRM, 4x the maximum hold
        t = 3.+i*.1
        s = hold.step(t, True, False, encounter=('station', 1))
        grant = 'srm_timeout_grace' if s.release else ''
        actions.append(d.step(t, Observation(valid=False, reason=s.reason, autonomous=True, route_ready=True,
                                             hold_observed=True, stop_accepted=True, ego_speed=0.,
                                             resume_ready=True, release_grant=grant)))
    assert 'release_stop' not in actions and d.active and d.state == 'WAITING_FOR_AMBULANCE'
    assert hold.status.operator_required and not hold.status.release
    assert 'operator release' in d.reason and 'communication loss is not passage' in d.reason


def test_operator_release_still_ends_an_escalated_hold_through_the_normal_release_path():
    d = waiting_in_lane()
    o = Observation(valid=False, reason='hold', autonomous=True, route_ready=True, hold_observed=True,
                    stop_accepted=True, ego_speed=0., resume_ready=True, release_grant='manual')
    assert d.step(10., o) == 'release_stop' and d.state == 'RESUMING'


# 10 ---------------------------------------------------- SRM loss after a confirmed passage
def passed_hold(duration, encounter=('station', 1), hold_encounter=('station', 1)):
    hold = SrmHoldPolicy(SrmHoldConfig(passage_confirmation_s=1.))
    for i in range(int(round(duration/.1))+1):
        hold.observe(PASSED, dict(reason='ahead of the ego and moving away'), now=i*.1, encounter=encounter)
    return hold, hold.step(50., True, False, encounter=hold_encounter)


def test_srm_loss_after_confirmed_passage_releases_after_the_grace_through_the_normal_path():
    hold, s = passed_hold(1.5)
    assert s.case == 'passed_grace' and not s.release and hold.passage_basis == 'confirmed_passage'
    d = waiting_in_lane()
    base = dict(valid=False, reason='SRM timeout', autonomous=True, route_ready=True, hold_observed=True,
                stop_accepted=True, ego_speed=0., resume_ready=True)
    assert d.step(51., Observation(**base)) != 'release_stop'          # grace not over: no release
    s = hold.step(52., True, False, encounter=('station', 1))
    assert s.release and s.event == 'released'
    assert d.step(52., Observation(**base, release_grant='srm_timeout_grace')) == 'release_stop'
    # The grant still needs every release check: an inhibited context keeps holding.
    d2 = waiting_in_lane();d2.context_changed = True
    assert d2.step(52., Observation(**base, release_grant='srm_timeout_grace')) != 'release_stop'


@pytest.mark.parametrize('duration,encounter,basis', [
    (.3, ('station', 1), 'passage_not_confirmed'),             # one glimpse is not a confirmed passage
    (2., ('station', 2), 'passage_of_another_encounter')])     # another encounter's passage never transfers
def test_unconfirmed_or_foreign_passage_is_treated_as_not_passed(duration, encounter, basis):
    hold, s = passed_hold(duration, encounter=encounter)
    assert s.case == 'max_hold' and hold.passage_basis == basis
    assert not hold.step(500., True, False, encounter=('station', 1)).release


def test_a_non_passed_sample_resets_the_passage_confirmation():
    hold = SrmHoldPolicy(SrmHoldConfig(passage_confirmation_s=1.))
    for t in (0., .5, .9):
        hold.observe(PASSED, {}, now=t, encounter=1)
    hold.observe(NOT_PASSED, {}, now=1., encounter=1)
    hold.observe(PASSED, {}, now=1.1, encounter=1)
    assert not hold.passage_confirmed(1)


# 11 --------------------------------------------------- SRM loss during a lateral maneuver
def test_srm_loss_during_the_lateral_move_continues_into_the_verified_refuge_under_the_hold():
    f = native.pulling()
    intents = kinds(f, [(t, native.observation(sample_time=t, fresh=False, srm_hold=True, route_identity='temporary'))
                        for t in (.8, .9, 1.)])
    assert f.state == 'PULLING_OVER' and not set(intents) & set(ROUTE_INTENTS+('release_stop',))


def test_srm_loss_without_a_hold_during_the_lateral_move_is_an_operator_hold_with_no_return():
    f = native.pulling()
    assert f.step(.8, native.observation(sample_time=.8, fresh=False, route_identity='temporary')).kind == 'request_stop'
    assert f.state == 'ERROR' and f.operator_hold and 'no automatic return' in f.reason
    later = kinds(f, [(t, native.observation(sample_time=t, yield_cleared=True, passed_evidence=True, distance=500.,
                                             stop_observed=True, stop_accepted=True, ego_speed=0.))
                      for t in (2., 30., 300.)])
    assert later == ['request_stop']*3


# 12 ---------------------------------------------------- reacquisition during a hold
def test_reacquisition_cancels_an_escalated_hold_and_the_normal_clearance_decides():
    hold = SrmHoldPolicy(SrmHoldConfig(max_hold_s=5.))
    hold.observe(NOT_PASSED, {}, now=0., encounter=1)
    hold.step(0., True, False, encounter=1)
    assert hold.step(6., True, False, encounter=1).operator_required
    s = hold.step(7., True, True, encounter=1)
    assert s.event == 'cancelled' and not s.active and not s.operator_required
    d = waiting_in_lane()
    ready = dict(valid=True, autonomous=True, route_ready=True, hold_observed=True, stop_accepted=True,
                 ego_speed=0., resume_ready=True)
    # Still asking for a yield after reacquisition: hold.
    assert d.step(7., Observation(**ready, distance=40., sample_time=7., clear=False)) != 'release_stop'
    # Clear: confirmed for passed_confirmation_s on distinct samples before the release.
    assert d.step(7.5, Observation(**ready, distance=300., sample_time=7.5, clear=True)) != 'release_stop'
    assert d.step(9.6, Observation(**ready, distance=300., sample_time=9.6, clear=True)) == 'release_stop'


# 15 ------------------------------------------- stop ownership native -> in-lane at the handover
def handover_host(own_hold, trigger=False):
    from cuip_v2x_emergency_yield.pullover_node import PulloverNodeMixin
    from cuip_v2x_emergency_yield.ev_pullover import ModeDecision, PULL_OVER
    f = delegated()
    host = NS(ev_pullover=True, native=NS(policy=f), policy=YieldDecision(), native_was_busy=True,
              pullover_mode=ModeDecision(PULL_OVER, 'x', 'x', True, 19), pullover_generation=3,
              adapter=NS(seen_status=True, own_hold=own_hold), native_trigger=True,
              get_logger=lambda: NS(warn=lambda *a: None, info=lambda *a: None))
    host.native_busy = lambda: PulloverNodeMixin.native_busy(host)
    host.inlane_handover = lambda now, o: PulloverNodeMixin.inlane_handover(host, now, o)
    host.note_yield_start = lambda: None
    PulloverNodeMixin.pullover_after_tick(host, 10., NS(trigger=trigger))
    return host


def test_held_own_stop_is_transferred_to_the_in_lane_yield_not_released():
    host = handover_host(own_hold=True)
    d = host.policy
    assert d.active and d.state == 'STOPPING' and 'transferred' in d.reason
    assert host.pullover_fallback_station == 19 and host.native_trigger is False
    assert host.pullover_generation == 4 and host.delegated_station == 19
    # Held until clearance: no release while the vehicle still asks for the yield.
    ready = dict(valid=True, autonomous=True, route_ready=True, hold_observed=True, stop_accepted=True,
                 ego_speed=0., resume_ready=True)
    actions = [d.step(10.+i*.2, Observation(**ready, distance=60., sample_time=10.+i*.2, clear=False))
               for i in range(30)]
    assert 'release_stop' not in actions


def test_in_lane_stops_on_the_next_tick_when_its_trigger_already_holds_at_the_handover():
    host = handover_host(own_hold=False, trigger=True)
    d = host.policy
    assert not d.active and d.trigger_since == 10.-d.c.yield_confirmation_s
    action = d.step(10.1, Observation(valid=True, distance=90., sample_time=10.1, trigger=True,
                                      autonomous=True, route_ready=True))
    assert action == 'request_stop' and d.active


def test_in_lane_stops_on_the_next_tick_even_though_the_trigger_was_withheld_at_the_handover():
    """Sim 2026-12-10 S2: at the handover tick observation.trigger is still False (the
    pull-over owned the encounter). The in-lane stop must follow on the next tick, not
    after a new yield_confirmation_s (252 ms without protection were observed)."""
    host = handover_host(own_hold=False, trigger=False)
    d = host.policy
    assert not d.active and d.trigger_since == 10.-d.c.yield_confirmation_s
    action = d.step(10.1, Observation(valid=True, distance=90., sample_time=10.1, trigger=True,
                                      autonomous=True, route_ready=True))
    assert action == 'request_stop' and d.active


def test_seeded_handover_trigger_is_cleared_when_no_yield_is_requested():
    host = handover_host(own_hold=False, trigger=False)
    d = host.policy
    action = d.step(10.1, Observation(valid=True, distance=90., sample_time=10.1, trigger=False,
                                      autonomous=True, route_ready=True))
    assert action != 'request_stop' and not d.active and d.trigger_since is None


def test_delegation_never_withholds_the_in_lane_trigger_for_another_pull_over():
    """No protection gap: while delegated, a pull-over selection (e.g. a second
    vehicle) must not suppress the in-lane trigger, because no native maneuver can run."""
    from cuip_v2x_emergency_yield.pullover_node import PulloverNodeMixin
    from test_ev_pullover import behind, config, shoulder
    f = delegated()
    entry = behind(tau=10., gap=250., amb=10., ego=5., station=20)
    observation = NS(ego_speed=5., trigger=True, suppressed=False, valid=True)
    host = NS(ev_pullover=True, policy=NS(active=False), native=NS(policy=f, observation=NS(goal_arc_m=math.inf)),
              pullover_config=config(), pullover_mode=None, native_trigger=None, delegated_station=19,
              shoulder_result={'ranked_candidates': [shoulder(62., required=4.)]},
              ev_available=lambda: True, pullover_entry=lambda: entry,
              pullover_scenes=lambda now: [], shoulder_polygons=lambda: {})
    host.native_busy = lambda: PulloverNodeMixin.native_busy(host)
    PulloverNodeMixin.pullover_select(host, 1., observation)
    assert host.native_trigger is False and observation.trigger is True
    assert host.pullover_mode.mode == 'IN_LANE' and 'rejected pull-over' in host.pullover_mode.reason


def test_fallback_latch_survives_a_short_observation_gap():
    from cuip_v2x_emergency_yield.pullover_node import PulloverNodeMixin
    from test_ev_pullover import config, shoulder
    f = NativePullOver()
    host = NS(ev_pullover=True, policy=NS(active=False), native=NS(policy=f, observation=NS(goal_arc_m=math.inf)),
              pullover_config=config(), pullover_mode=None, native_trigger=None,
              pullover_fallback_station=19, pullover_fallback_reason='fallback: rejected', p={'retrigger.srm_silence_s': 10.},
              shoulder_result={'ranked_candidates': [shoulder(62., required=4.)]},
              ev_available=lambda: True, pullover_entry=lambda: None,
              pullover_scenes=lambda now: [], shoulder_polygons=lambda: {})
    host.native_busy = lambda: PulloverNodeMixin.native_busy(host)
    PulloverNodeMixin.pullover_select(host, 1., NS(ego_speed=5., trigger=False))
    assert host.pullover_fallback_station == 19               # one tick without the vehicle


# 17 ------------------------------------------------------- predicted timing consistency
def test_native_preflight_uses_the_same_timing_model_as_the_mode_selection(monkeypatch):
    from cuip_v2x_emergency_yield.pullover_node import PulloverNodeMixin
    from cuip_v2x_emergency_yield.native_bridge import NativeBridge
    from test_ev_pullover import behind, config, shoulder
    monkeypatch.setenv('EV_SIM_DYNAMIC_TIMING', '1')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    entry = behind(tau=10., gap=250., amb=10., ego=5., station=0xf0000001)
    host = NS(ev_pullover=True, policy=NS(active=False), native=NS(policy=NativePullOver()),
              pullover_config=config(), pullover_mode=None, native_trigger=None,
              context=NS(get_domain_id=lambda: 180), simulation_clock=False, simulation_attested=lambda: True,
              shoulder_result={'ranked_candidates': [shoulder(62., required=4.)]},
              ev_available=lambda: True, pullover_entry=lambda: entry,
              pullover_scenes=lambda now: [], shoulder_polygons=lambda: {})
    host.native_busy = lambda: PulloverNodeMixin.native_busy(host)
    PulloverNodeMixin.pullover_select(host, 1., NS(ego_speed=5., trigger=False))
    assert host.pullover_cycle_config.experimental_predicted_timing is True
    assert NativeBridge.cycle_pullover_config(NS(node=host)) is host.pullover_cycle_config
    # Outside the attested simulator (vehicle default) both use the conservative model.
    monkeypatch.setenv('EV_SIM_DYNAMIC_TIMING', '0')
    PulloverNodeMixin.pullover_select(host, 2., NS(ego_speed=5., trigger=False))
    assert host.pullover_cycle_config.experimental_predicted_timing is False
    assert NativeBridge.cycle_pullover_config(NS(node=NS(pullover_config=host.pullover_config))) \
        is host.pullover_config


def test_preflight_select_receives_the_cycle_config(boundary, monkeypatch):
    """The real preflight passes the cycle's config (not the static one) to select."""
    import cuip_v2x_emergency_yield.ev_pullover as ev_pullover
    from test_generic_shoulders import preflight_node, pose
    from test_ev_pullover import behind, config
    node = preflight_node(boundary, monkeypatch)
    node.ev_pullover = True
    node.pullover_config = config()
    node.pullover_cycle_config = replace(config(), experimental_predicted_timing=True)
    node.pullover_entry = lambda: behind(station=0xf0000001)
    node.pullover_scenes = lambda now: []
    node.shoulder_polygons = lambda: {}
    seen = []
    real = ev_pullover.select
    def spy(c, *a, **kw):
        seen.append(c.experimental_predicted_timing)
        return real(c, *a, **kw)
    monkeypatch.setattr(ev_pullover, 'select', spy)
    node.native.preflight_candidates(1., {}, pose())
    assert seen and all(seen)
    # The status diagnostic used by the closed-loop validation reports the same.
    assert node.pullover_preflight_timing == dict(predicted_timing=True, from_cycle=True)


# Reroute safety screen (prediction of Autoware's check; the refusal itself is handled above)
def test_preflight_reroute_safety_screen_mirrors_mission_planner():
    from cuip_v2x_emergency_yield.native_bridge import NativeBridge
    def bridge(speed, **p):
        params = {'native_pull_over.reroute_safety_screen': True, 'native_pull_over.reroute_time_threshold_s': 10.,
                  'native_pull_over.minimum_reroute_length_m': 30., 'native_pull_over.reroute_safety_margin_m': 5.}
        params.update(p)
        ego = NS(twist=NS(twist=NS(linear=NS(x=speed, y=0.))))
        return NS(node=NS(p=params, ego=ego))
    shortfall = NativeBridge.reroute_safety_shortfall
    # 2026-12-09: refuge 48.8 m ahead at 5.013 m/s -> Autoware needs > 50.13 m.
    assert shortfall(bridge(5.013), 48.8) == pytest.approx(55.13)
    assert shortfall(bridge(5.013), 56.) is None
    assert shortfall(bridge(2.), 34.) == pytest.approx(35.)    # minimum_reroute_length governs
    assert shortfall(bridge(0.), 5.) is None                   # Mission Planner skips the check when stopped
    assert shortfall(bridge(5.013, **{'native_pull_over.reroute_safety_screen': False}), 10.) is None
    assert shortfall(NS(node=NS(p={}, ego=None)), 10.) is None  # unknown speed: no prediction


# Real node: the refusal no longer poisons the runtime context ---------------------
from test_native_node import boundary  # noqa: E402,F401  (mocked ROS boundary fixture)


def real_requesting_bridge(boundary, planner_ready=True):
    """Real node + bridge in REQUESTING_PULL_OVER (session 1) on the unchanged original route."""
    from tier4_planning_msgs.msg import RerouteAvailability
    from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
    from test_native_node import prepare_route_observer
    boundary.overrides['native_pull_over.enabled'] = True
    node = EmergencyYieldNode()
    original, base = prepare_route_observer(node, boundary)
    bridge, f = node.native, node.native.policy
    f.session = 1;f.generation = node.native_track_generation()
    f.request_previous_route_id = f.mission.identity
    bridge._bind_scope(1.)
    if planner_ready:
        ready = RerouteAvailability(availability=True);ready.stamp.sec = 1
        bridge.on_ready(ready)
    return node, bridge, f, base


def scoped_input(bridge, base, state, cause=''):
    from cuip_v2x_emergency_yield.routing_adapter import Outcome
    bridge.router.ledger = {'1:pull_over': Outcome('1:pull_over', 'pull_over', state, 0., AUTOWARE_MESSAGE,
                                                   cause=cause, dispatched=True)}
    bridge.router.outcome = bridge.router.ledger['1:pull_over']
    return bridge.make_input(1., base)


def test_real_bridge_treats_a_refused_request_as_a_routing_outcome_not_a_context_change(boundary):
    import time
    node, bridge, f, base = real_requesting_bridge(boundary)
    accepted = scoped_input(bridge, base, 'pending')
    rejected = scoped_input(bridge, base, 'rejected', 'explicit_rejection')
    assert 'pull_over_request_rejected' in bridge.scope_reasons
    assert rejected.context_valid and rejected.context_valid == accepted.context_valid  # refusal alone changes nothing
    assert rejected.rpc_cause == 'explicit_rejection' and rejected.rpc_message == AUTOWARE_MESSAGE
    assert not rejected.temporary_route_observed and rejected.inside_original_corridor and rejected.planner_ready
    # Any other scope reason still invalidates the context.
    bridge.scope['mission_id'] = 'other'
    assert not scoped_input(bridge, base, 'rejected', 'explicit_rejection').context_valid
    bridge.scope['mission_id'] = f.mission.identity
    # Every handover condition holds on the real bridge: delegated, no action.
    intent = f.step(time.monotonic(), replace(rejected, trigger=True))
    assert f.state == DELEGATED and intent.kind == 'none', f.reason
    assert 'pull-over routing rejected' in f.reason and 'stale SRM' not in f.reason
    status = bridge.status()
    assert status['delegated_to_in_lane'] and status['rejection_handover']['accepted']
    assert status['routing']['outcome']['message'] == AUTOWARE_MESSAGE
    assert not status['routing']['temporary_route_observed'] and not status['routing']['route_changed_since_request']
    assert not any(c.requests for c in boundary.clients.values())


def test_real_bridge_blocked_handover_records_the_routing_evidence_in_the_failure_snapshot(boundary):
    import time
    node, bridge, f, base = real_requesting_bridge(boundary, planner_ready=False)
    rejected = scoped_input(bridge, base, 'rejected', 'explicit_rejection')
    intent = f.step(time.monotonic(), replace(rejected, trigger=True))
    assert f.state == 'ERROR' and intent.kind == 'request_stop'
    assert 'pull-over routing rejected' in f.reason and 'planner_not_ready' in f.reason
    assert 'stale SRM' not in f.reason
    bridge.record_failure('REQUESTING_PULL_OVER', 1., base)
    snap = bridge.failures[-1]
    assert snap['routing']['request_key'] == '1:pull_over'
    assert snap['routing']['outcome']['cause'] == 'explicit_rejection'
    assert snap['routing']['outcome']['message'] == AUTOWARE_MESSAGE
    assert snap['routing']['original_route_id'] == f.mission.identity
    assert snap['routing']['service_ready']['pull_over'] is True
    assert snap['routing']['temporary_route_observed'] is False
    assert snap['failure_class'] == 'routing_rejected' and snap['handover']['blockers'] == ['planner_not_ready']
    assert not any(c.requests for c in boundary.clients.values())


# 13 ---------------------------------------------------- restart with an existing stop
def test_restarted_coordinator_keeps_an_adopted_stop_and_names_the_operator_procedure(boundary, monkeypatch):
    from std_srvs.srv import Trigger
    from tier4_control_msgs.msg import IsStopped
    from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
    import cuip_v2x_emergency_yield.emergency_yield_node as module
    clock = [1000.]
    monkeypatch.setattr(module.time, 'monotonic', lambda: clock[0])
    boundary.overrides.update({'execute_actions': True, 'srm_hold.max_hold_s': 30.})
    node = EmergencyYieldNode()
    node.on_stop(IsStopped(data=True, requested_sources=[node.adapter.source]))
    assert node.policy.active and node.context_changed
    actions = []
    for _ in range(120):                                    # 4 minutes without any SRM
        clock[0] += 2.
        o = node.apply_srm_hold(0., Observation(valid=False, reason='SRM timeout/unknown ambulance position',
                                                autonomous=True, route_ready=True, hold_observed=True,
                                                stop_accepted=True, ego_speed=0., resume_ready=True))
        assert not o.release_grant
        actions.append(node.policy.step(clock[0], o))
    assert 'release_stop' not in actions and node.policy.active
    action = node.operator_action_status()
    assert action['required'] and 'reset_stop --confirm-scene-clear' in action['procedure']
    assert any('previous coordinator process' in r for r in action['reasons'])
    assert not node.release_yield(Trigger.Request(), Trigger.Response()).success
    assert not any(c.requests for c in boundary.clients.values())


# 14 + 18 -------------------------- previously successful pull-over / return still complete
def test_successful_pull_over_and_automatic_return_still_complete_without_premature_release():
    f = native.waiting()
    f.arrived = True;f.auto_resume = True
    held = dict(ego_speed=0., inside_shoulder=True, at_refuge_goal=True, stop_observed=True, stop_accepted=True,
                route_identity='temporary', route_state='ARRIVED', autonomous=False)
    assert f.step(2., native.observation(sample_time=2., distance=120., **held)).kind == 'request_stop'
    assert f.step(2.5, native.observation(sample_time=2.5, distance=220., passed_evidence=True, **held)).kind == 'request_stop'
    intent = f.step(4.6, native.observation(sample_time=4.6, distance=220., passed_evidence=True, **held))
    assert intent.kind == 'clear' and f.state == 'RESTORING_MISSION'      # passage confirmed first


def test_existing_in_lane_fallback_after_an_accepted_request_still_restores_the_route():
    """The rejection handover does not replace the accepted-then-aborted path:
    a request that WAS accepted (temporary route installed) still restores the
    original mission in place (clear + set_return) before the in-lane hold ends."""
    f = requested()
    f.step(.6, obs(.6, rpc_key='1:pull_over', rpc_state='accepted', route_identity='temporary', route_version=2,
                   path_verified=False, goal_arc_m=60., approach_verified=True))
    f.abort_to_in_lane('timing lost', .7)
    assert f.state == 'FALLBACK_STOP' and f.route_attempted and f.mission is not None


def test_failure_class_names_a_failed_return_after_arrival_not_an_interrupted_maneuver():
    """Sim 2026-12-10 (S1c): after arriving in the refuge the return trajectory failed
    the swept-corridor check in ENGAGING; that is a return failure, not an interrupted
    lateral maneuver."""
    from types import SimpleNamespace
    from cuip_v2x_emergency_yield.native_bridge import NativeBridge
    obs = SimpleNamespace(fresh=True, srm_hold=False, context_valid=True, unexpected_route=False)
    def bridge(**policy):
        p = SimpleNamespace(session=1, route_attempted=True, operator_hold=True, arrived=True, **policy)
        return SimpleNamespace(policy=p, observation=obs, router=SimpleNamespace(ledger={}))
    cls = lambda b, s: NativeBridge.failure_class(b, from_state=s)
    assert cls(bridge(), 'ENGAGING') == 'return_not_verified'
    assert cls(bridge(), 'RECOVERING') == 'return_not_verified'
    assert cls(bridge(), 'RESTORING_MISSION') == 'post_arrival_failure'
    before = bridge(); before.policy.arrived = False
    assert cls(before, 'PULLING_OVER') == 'interrupted_lateral_maneuver'


def test_real_bridge_fallback_after_a_definitive_refusal_keeps_a_valid_context(boundary):
    """Sim 2026-12-10 S2: the classifier re-check moved REQUESTING_PULL_OVER to
    FALLBACK_STOP in the tick the refusal arrived; the refusal then kept the context
    invalid and the fallback could never resume. A definitive refusal with the route
    unchanged is not a context change in FALLBACK_STOP either."""
    node, bridge, f, base = real_requesting_bridge(boundary)
    f.request_route_version = bridge.route_version
    f.state = 'FALLBACK_STOP'
    refused = scoped_input(bridge, base, 'rejected', 'explicit_rejection')
    assert bridge.scope_reasons == ['pull_over_request_rejected'] and refused.context_valid
    # An unknown outcome still invalidates it.
    unknown = scoped_input(bridge, base, 'unknown', 'timeout')
    assert not unknown.context_valid
    # A route change since the request still invalidates it.
    f.request_route_version = bridge.route_version - 1
    assert not scoped_input(bridge, base, 'rejected', 'explicit_rejection').context_valid
    f.request_route_version = bridge.route_version
    # Any additional scope reason still invalidates it.
    bridge.scope['mission_id'] = 'other'
    assert not scoped_input(bridge, base, 'rejected', 'explicit_rejection').context_valid
    assert not any(c.requests for c in boundary.clients.values())


def test_operator_action_reports_a_fallback_stop_that_cannot_resume(boundary):
    node, bridge, f, base = real_requesting_bridge(boundary)
    f.state = 'FALLBACK_STOP'
    bridge.observation = replace(bridge.observation, context_valid=False)
    bridge.blocker = 'request_scope_unverified: pull_over_request_unknown'
    action = node.operator_action_status()
    assert action['required'] and 'FALLBACK_STOP cannot resume' in action['reasons'][0]
    assert 'pull_over_request_unknown' in action['reasons'][0] and 'clear_failure' in action['procedure']
