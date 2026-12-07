"""Pure per-yield pull-over selection, safety exclusions and lifecycle mode tests."""
from types import SimpleNamespace

import pytest

from cuip_v2x_emergency_yield.ev_pullover import (
    PulloverConfig, PULL_OVER, IN_LANE, select, eligible_shoulders,
    time_to_critical, abort_reason, heartbeat_phase, classifier_motion,
)
from cuip_v2x_emergency_yield.heartbeat import node_mode, PULLING_OVER, ON_SHOULDER, RETURNING
from cuip_v2x_emergency_yield.response_arbiter import Entry


def config(**kwargs):
    values = dict(enabled=True, trigger_time_s=31., max_shoulder_distance_m=100.,
                  critical_distance_m=50., scene_clearance_m=30., approach_speed_mps=3.,
                  maneuver_length_m=20., maneuver_speed_mps=3., goal_search_forward_m=0.)
    values.update(kwargs)
    return PulloverConfig(**values)


def behind(tau=20., gap=250., amb=10., ego=5., cls='BEHIND_APPROACHING', station=19):
    facts = SimpleNamespace(valid=True, reliable=True, s_rel=-gap, distance=gap, v_along=amb, ego_speed=ego)
    return Entry(station, cls, facts, tau=tau)


def shoulder(s=62., lanelet=2011728, required=6., polygon=None):
    return dict(lanelet_id=lanelet, route_distance_m=s, usable_start_route_distance_m=s,
                estimated_required_time_s=required,
                target=dict(x=s, y=-4., yaw=0.), polygon=polygon)


def test_classifier_facts_drive_native_motion_without_legacy_srm_tracker():
    e = behind(tau=20., gap=250., amb=10., ego=5.)
    motion = classifier_motion(e)
    assert motion['source'] == 'EmergencyVehicleObservation'
    assert motion['reliable'] and motion['converging'] and motion['approaching_from_behind']
    assert motion['longitudinal_m'] == -250. and motion['closing_speed_mps'] == 5.
    assert motion['conflict_time_s'] == 50.
    # The legacy SRM tracker can be absent; the fused classifier entry supplies
    # the distance, motion, and confirmation input used by the native bridge.
    d = select(config(), e, [shoulder(required=6.)])
    assert d.mode == PULL_OVER and d.ready


def test_unreliable_source_conflict_never_starts_pull_over():
    e = behind()
    e.unreliable = 'source conflict (BSM/SRM positions disagree)'
    d = select(config(), e, [shoulder()])
    assert d.mode == IN_LANE and not d.ready
    assert 'source conflict' in d.reason
    e.unreliable = None
    e.facts.reliable = False
    assert 'motion is not reliable' in select(config(), e, [shoulder()]).reason


def test_classifier_retrigger_suppression_blocks_pull_over():
    e = behind(tau=10.)
    e.suppressed = True
    d = select(config(), e, [shoulder()])
    assert d.mode == IN_LANE and not d.ready
    assert d.reason == 'yield re-trigger suppressed'


def test_behind_selects_nearest_eligible_shoulder_with_reason_and_timing():
    d = select(config(), behind(tau=20., gap=250.), [shoulder(62, required=6.), shoulder(80, lanelet=2)])
    assert d.mode == PULL_OVER and d.ready
    assert d.shoulder_id == 2011728 and d.shoulder_ahead_m == 62.
    assert d.text == 'PULL OVER: shoulder 2011728, 62 m ahead'
    assert d.required_s == 6. and d.available_s == 20.


def test_pull_over_waits_until_its_tau_threshold():
    d = select(config(), behind(tau=31.01), [shoulder(required=2.)])
    assert d.mode == PULL_OVER and not d.ready
    assert d.reason.startswith('planned; waiting for tau <= 31 s')


def test_no_pull_over_when_it_cannot_finish_before_critical_distance():
    d = select(config(), behind(tau=20., gap=80., amb=10., ego=5.), [shoulder(required=4.)])
    assert d.mode == IN_LANE and not d.ready
    assert 'cannot complete' in d.reason and d.text.startswith('IN-LANE:')


def test_only_behind_approaching_by_default_and_oncoming_is_opt_in():
    c = config()
    assert select(c, behind(cls='AHEAD_MOVING'), [shoulder()]).mode == IN_LANE
    oncoming = behind(tau=10., gap=130., amb=-10., cls='ONCOMING')
    assert select(c, oncoming, [shoulder(required=5.)]).mode == IN_LANE
    assert 'oncoming_enabled false' in select(c, oncoming, [shoulder()]).reason
    assert select(config(oncoming_enabled=True), oncoming, [shoulder(required=5.)]).ready


def test_disabled_and_missing_yield_vehicle_stay_in_lane():
    assert select(config(enabled=False), behind(), [shoulder()]).reason == 'pull-over disabled'
    assert select(config(), None, [shoulder()]).reason == 'no yield vehicle'


def test_shoulders_beyond_maximum_distance_are_not_selected():
    d = select(config(max_shoulder_distance_m=100.), behind(), [shoulder(100.1)])
    assert d.mode == IN_LANE and d.reason == 'no eligible shoulder within 100 m'


def test_on_scene_vehicle_excludes_target_by_clearance_and_polygon():
    c = shoulder(62., polygon=[(60., -6.), (80., -6.), (80., -2.), (60., -2.)])
    kept, excluded = eligible_shoulders(config(), [c], [(20, (64., -4.))])
    assert kept == [] and excluded == [(2011728, 20)]
    kept, excluded = eligible_shoulders(config(), [c], [(21, (70., -4.))], {2011728: c['polygon']})
    assert kept == [] and excluded == [(2011728, 21)]


def test_scene_cluster_tracks_are_all_considered_by_selector():
    c = shoulder(62.)
    d = select(config(), behind(), [c], scenes=[(77, (62., -4.))])
    assert d.mode == IN_LANE and 'on-scene vehicle 77' in d.reason
    assert d.excluded == ('2011728 (scene vehicle 77)',)


def test_timing_uses_conservative_closing_speed_and_handles_unknown():
    e = behind(gap=250., amb=10., ego=5.)
    assert time_to_critical(e, 50.) == pytest.approx(20.)
    assert time_to_critical(behind(gap=250., amb=4., ego=5.), 50.) == pytest.approx(50.)
    unknown = Entry(20, 'BEHIND_APPROACHING', SimpleNamespace(s_rel=float('nan'), distance=float('inf'),
                                                               v_along=10., ego_speed=5.))
    assert time_to_critical(unknown, 50.) is None


def test_abort_before_lateral_move_on_scene_class_change_or_lost_margin():
    c = config()
    e = behind(gap=100., amb=10., ego=5.)
    assert abort_reason(c, behind(gap=400., amb=10., ego=5.), 2011728, [], {}, 20., 5.) == ''
    assert 'ON_SCENE' in abort_reason(c, behind(cls='ON_SCENE'), 2011728, [], {}, 20., 5.)
    assert 'on-scene vehicle' in abort_reason(c, e, 2011728, [(99, (0., 0.))], {}, 20., 5.,
                                              shoulder(0., required=2.))
    assert 'can no longer complete' in abort_reason(c, behind(gap=70., amb=15., ego=5.), 2011728,
                                                     [], {}, 20., 5.)


def test_heartbeat_reports_protective_pull_over_phases():
    assert heartbeat_phase('REQUESTING_PULL_OVER') == 'pulling_over'
    assert heartbeat_phase('WAITING_FOR_AMBULANCE') == 'on_shoulder'
    assert heartbeat_phase('RETURNING') == 'returning'
    assert node_mode(inhibited=False, yield_active=True, native_state='PULLING_OVER') == PULLING_OVER
    assert node_mode(inhibited=False, yield_active=True, native_state='WAITING_FOR_AMBULANCE') == ON_SHOULDER
    assert node_mode(inhibited=False, yield_active=True, native_state='RETURNING') == RETURNING
    assert node_mode(inhibited=False, yield_active=True, native_state='FALLBACK_STOP') == 'yield_active'


def test_classifier_yield_identity_survives_handover_and_never_leaks_srm_generation():
    from cuip_v2x_emergency_yield.pullover_node import PulloverNodeMixin
    host = SimpleNamespace(ev_pullover=True, pullover_generation=9, last_generation=101)
    assert PulloverNodeMixin.native_track_generation(host) == 9
    host.last_generation = 202  # station/id re-merge or handover
    assert PulloverNodeMixin.native_track_generation(host) == 9
    host.ev_pullover = False
    assert PulloverNodeMixin.native_track_generation(host) == 202


def test_pull_over_passage_requires_classifier_clear_and_no_release_block():
    from cuip_v2x_emergency_yield.pullover_node import PulloverNodeMixin
    host = SimpleNamespace(ev_pullover=True, ev_decision=SimpleNamespace(clear=True),
                           ev_available=lambda: True, ev_release_block=lambda: False)
    assert PulloverNodeMixin.pullover_passage_ok(host)
    host.ev_decision.clear = False  # follow-after-pass / coasting still blocks
    assert not PulloverNodeMixin.pullover_passage_ok(host)
    host.release_grant = 'srm_timeout_max_hold'
    assert PulloverNodeMixin.pullover_passage_ok(host)
    host.release_grant = 'srm_timeout_grace'
    assert PulloverNodeMixin.pullover_passage_ok(host)
    host.release_grant = ''
    host.ev_decision.clear = True
    host.ev_release_block = lambda: True  # source conflict stays held
    host.release_grant = 'srm_timeout_max_hold'
    assert not PulloverNodeMixin.pullover_passage_ok(host)
    host.ev_pullover = False
    assert PulloverNodeMixin.pullover_passage_ok(host)


def test_mid_approach_infeasibility_falls_back_without_error_before_lateral_move():
    from cuip_v2x_emergency_yield.pullover_node import PulloverNodeMixin

    class Policy:
        state = 'EVALUATING'
        candidate = shoulder(62.)
        active = True
        def abort_to_in_lane(self, reason, now):
            self.reason = reason
            self.state = 'NORMAL'

    f = Policy()
    host = SimpleNamespace(
        ev_pullover=True, policy=SimpleNamespace(active=False), native=SimpleNamespace(policy=f,
            observation=SimpleNamespace(goal_arc_m=20.)), pullover_config=config(),
        pullover_mode=SimpleNamespace(mode=IN_LANE, station=19), native_trigger=None,
        pullover_aborts=[])
    # supply the methods used by the mixin without constructing a ROS node
    host.shoulder_result = {'ranked_candidates': [shoulder(62., required=4.)]}
    host.native_busy = lambda: host.native.policy.active
    host.ev_available = lambda: True
    host.pullover_entry = lambda: behind(tau=10., gap=80., amb=10., ego=5.)
    host.pullover_scenes = lambda now: []
    host.shoulder_polygons = lambda: {}
    host.get_logger = lambda: SimpleNamespace(warn=lambda msg: None)
    PulloverNodeMixin.pullover_select(host, 1., SimpleNamespace(ego_speed=5.))
    assert f.state == 'NORMAL' and 'complete' in f.reason
    assert host.native_trigger is False
    assert host.pullover_mode.mode == IN_LANE
    assert not host.pullover_mode.reason.startswith('ERROR')


def test_abort_after_route_request_enters_native_fallback_recovery_not_error():
    from cuip_v2x_emergency_yield.pullover_node import PulloverNodeMixin

    class Policy:
        state = 'REQUESTING_PULL_OVER'
        candidate = shoulder(62.)
        active = True
        def abort_to_in_lane(self, reason, now):
            self.reason = reason
            self.state = 'FALLBACK_STOP'

    f = Policy()
    host = SimpleNamespace(
        ev_pullover=True, policy=SimpleNamespace(active=False), native=SimpleNamespace(policy=f,
            observation=SimpleNamespace(goal_arc_m=20.)), pullover_config=config(),
        pullover_mode=SimpleNamespace(mode=PULL_OVER, station=19), native_trigger=None,
        pullover_aborts=[], shoulder_result={'ranked_candidates': [shoulder(62., required=4.)]},
        native_busy=lambda: f.active, ev_available=lambda: True,
        pullover_entry=lambda: behind(tau=10., gap=80., amb=10., ego=5.),
        pullover_scenes=lambda now: [], shoulder_polygons=lambda: {},
        get_logger=lambda: SimpleNamespace(warn=lambda msg: None))
    PulloverNodeMixin.pullover_select(host, 1., SimpleNamespace(ego_speed=5.))
    assert f.state == 'FALLBACK_STOP'
    assert host.native_trigger is True  # keep native recovery protective until the route is restored
    assert host.pullover_mode.mode == IN_LANE


def test_selected_pull_over_suppresses_in_lane_trigger_at_15_second_boundary():
    from cuip_v2x_emergency_yield.pullover_node import PulloverNodeMixin
    entry = behind(tau=10., gap=250., amb=10., ego=5.)
    observation = SimpleNamespace(ego_speed=5., trigger=True, suppressed=False, valid=True)
    native_policy = SimpleNamespace(state='NORMAL', active=False, candidate=None)
    host = SimpleNamespace(
        ev_pullover=True, policy=SimpleNamespace(active=False),
        native=SimpleNamespace(policy=native_policy, observation=SimpleNamespace(goal_arc_m=float('inf'))),
        pullover_config=config(), pullover_mode=None, native_trigger=None,
        shoulder_result={'ranked_candidates': [shoulder(62., required=4.)]},
        native_busy=lambda: False, ev_available=lambda: True, pullover_entry=lambda: entry,
        pullover_scenes=lambda now: [], shoulder_polygons=lambda: {})
    PulloverNodeMixin.pullover_select(host, 1., observation)
    assert host.native_trigger is True and observation.trigger is False


def test_bsm_classifier_can_start_when_legacy_srm_observation_is_invalid():
    from cuip_v2x_emergency_yield.pullover_node import PulloverNodeMixin
    entry = behind(tau=10., gap=250., amb=10., ego=5.)
    observation = SimpleNamespace(ego_speed=5., trigger=False, suppressed=False, valid=False)
    host = SimpleNamespace(
        ev_pullover=True, policy=SimpleNamespace(active=False),
        native=SimpleNamespace(policy=SimpleNamespace(state='NORMAL', active=False, candidate=None),
                               observation=SimpleNamespace(goal_arc_m=float('inf'))),
        pullover_config=config(), pullover_mode=None, native_trigger=None,
        shoulder_result={'ranked_candidates': [shoulder(62., required=4.)]},
        native_busy=lambda: False, ev_available=lambda: True, pullover_entry=lambda: entry,
        pullover_scenes=lambda now: [], shoulder_polygons=lambda: {})
    PulloverNodeMixin.pullover_select(host, 1., observation)
    assert host.native_trigger is True
    assert host.pullover_mode.mode == PULL_OVER and host.pullover_mode.ready


def test_nearest_shoulder_is_selected_even_when_screening_input_is_unsorted():
    d = select(config(), behind(), [shoulder(80., lanelet=2), shoulder(62.)])
    assert d.shoulder_id == 2011728


def test_actual_scene_cluster_expansion_excludes_every_reported_member():
    from cuip_v2x_emergency_yield.ev_pullover import scene_points
    scene = behind(cls='ON_SCENE', station=20)
    points = scene_points([scene], {20: (200., -4.), 21: (62., -4.)}, lambda sid: [20, 21])
    assert {sid for sid, xy in points} == {20, 21}
    assert select(config(), behind(), [shoulder()], points).mode == IN_LANE


def test_shoulder_timeout_keeps_the_native_heartbeat_phase_for_watchdog_recovery():
    assert node_mode(inhibited=False, yield_active=True, srm_hold=True,
                     native_state='WAITING_FOR_AMBULANCE') == ON_SHOULDER


@pytest.mark.parametrize('state', ['PULLING_OVER', 'RETURNING', 'ENGAGING'])
def test_interrupted_lateral_maneuver_never_automatically_clears_or_sets_a_route(state):
    import test_native_pull_over as native
    f = native.pulling()
    f.auto_resume = True
    f.state = state
    f.fail('invalid maneuver path', 1.)
    assert f.operator_hold and f.state == 'FALLBACK_STOP'
    for t in (2., 10., 60., 120.):
        o = native.observation(sample_time=t, ego_speed=0., stop_observed=True, stop_accepted=True,
                               yield_cleared=True, passed_evidence=True, distance=300.,
                               return_anchor_id=2, inside_return_road=True)
        assert f.step(t, o).kind == 'request_stop'
        assert f.fallback_restore is None


@pytest.mark.parametrize('grant', ['srm_timeout_grace', 'srm_timeout_max_hold'])
def test_shoulder_timeout_grants_do_not_bypass_a_source_conflict(grant):
    from cuip_v2x_emergency_yield.pullover_node import PulloverNodeMixin
    host = SimpleNamespace(ev_pullover=True, ev_decision=SimpleNamespace(clear=False),
                           release_grant=grant, ev_release_block=lambda: 'source conflict')
    assert not PulloverNodeMixin.pullover_passage_ok(host)
    host.ev_release_block=lambda: False
    assert PulloverNodeMixin.pullover_passage_ok(host)


@pytest.mark.parametrize('clear,blocked', [(False, False), (True, True), (True, False)])
def test_shoulder_wait_uses_classifier_clear_for_follow_coasting_and_handover(clear, blocked):
    import test_native_pull_over as native
    from cuip_v2x_emergency_yield.pullover_node import PulloverNodeMixin
    f = native.waiting()
    host = SimpleNamespace(ev_pullover=True, ev_decision=SimpleNamespace(clear=clear),
                           ev_available=lambda: True, ev_release_block=lambda: blocked)
    passed = PulloverNodeMixin.pullover_passage_ok(host)
    for t in (2., 4.1):
        intent = f.step(t, native.observation(sample_time=t, ego_speed=0., inside_shoulder=True,
            stop_observed=True, stop_accepted=True, distance=220., passed_evidence=passed,
            route_identity='temporary', route_version=2))
    assert intent.kind == ('return' if clear and not blocked else 'request_stop')
    assert f.state == ('REQUESTING_RETURN' if clear and not blocked else 'WAITING_FOR_AMBULANCE')


def test_failed_preflight_waits_for_in_lane_threshold_without_an_early_stop():
    import test_native_pull_over as native
    f = native.NativePullOver()
    assert f.step(0., native.observation(trigger=True, distance=300.)).kind == 'none'
    for t in (.5, .8):
        assert f.step(t, native.observation(trigger=True, distance=300., sample_time=t,
            candidate_verified=False, blocker='current plan unsafe')).kind == 'none'
    intent = f.step(1.1, native.observation(trigger=True, distance=300., sample_time=1.1,
        candidate_verified=False, blocker='current plan unsafe'))
    assert intent.kind == 'none' and f.state == 'NORMAL' and not f.route_attempted
    assert 'current plan unsafe' in f.reason


def test_temporary_refuge_route_and_clear_preserve_the_original_classifier_corridor():
    from cuip_v2x_emergency_yield.ev_node import EvNodeMixin
    original = object()
    calls = []
    ev = SimpleNamespace(corridor=original, set_corridor=lambda *args: calls.append(args))
    policy = SimpleNamespace(active=True, mission=object())
    host = SimpleNamespace(ev_enabled=True, ev_pullover=True, native=SimpleNamespace(policy=policy),
        ev=ev, lane_graph=object(), route=None, corridor_route_id='original')
    EvNodeMixin.rebuild_corridor(host)
    assert ev.corridor is original and not calls
    policy.active = False
    EvNodeMixin.rebuild_corridor(host)
    assert calls == [(None, 'awaiting mission route')]


def test_scene_exclusion_covers_the_whole_shoulder_and_its_clearance():
    c = shoulder(100.)
    polygon = [(0., -6.), (120., -6.), (120., -2.), (0., -2.)]
    # Target is 90 m away, but this scene overlaps the shoulder's upstream end.
    kept, excluded = eligible_shoulders(config(), [c], [(20, (10., 0.))], {2011728: polygon})
    assert not kept and excluded == [(2011728, 20)]


def test_approach_abort_includes_maneuver_and_safety_reserve():
    from cuip_v2x_emergency_yield.ev_pullover import remaining_time
    assert remaining_time(config(), 30., 3.) == pytest.approx(10.+3.+20./3.+5.)
    assert abort_reason(config(), behind(gap=200.), 2011728, [], {}, 30., 3.)


@pytest.mark.parametrize('grant_after', [2., 30.])
def test_source_timeout_on_arrived_shoulder_holds_then_restores_original_route(grant_after):
    import test_native_pull_over as native
    f = native.waiting()
    f.arrived = True
    f.auto_resume = True
    for t in (2., 2.+grant_after/2):
        o=native.observation(sample_time=t, fresh=False, srm_hold=True, distance=float('inf'),
            autonomous=False, ego_speed=0., inside_shoulder=True, at_refuge_goal=True,
            route_state='ARRIVED', route_identity='temporary', stop_observed=True, stop_accepted=True)
        assert f.step(t, o).kind == 'request_stop'
        assert f.state == 'WAITING_FOR_AMBULANCE'
    o=native.replace(o, sample_time=2.+grant_after, yield_cleared=True)
    assert f.step(2.+grant_after, o).kind == 'clear'
    assert f.state == 'RESTORING_MISSION'


def test_normal_traffic_is_not_a_scene_when_move_over_is_enabled():
    from cuip_v2x_emergency_yield.ev_pullover import scene_points
    traffic = behind(station=20)
    traffic.move_over = True  # this flag is the feature switch, not scene membership
    assert scene_points([traffic], {20: (62., -4.)}, lambda sid: [sid]) == []
    traffic.cls = 'ON_SCENE'
    assert scene_points([traffic], {20: (62., -4.)}, lambda sid: [sid]) == [(20, (62., -4.))]


def test_pull_over_uses_the_same_speed_settling_gate_as_the_in_lane_tau_trigger():
    e = behind(tau=20., gap=250.)
    e.settled = False
    d = select(config(), e, [shoulder(required=6.)])
    assert d.mode == IN_LANE and not d.ready and 'settling' in d.reason
    e.settled = True
    assert select(config(), e, [shoulder(required=6.)]).ready


def test_coasting_cannot_start_a_new_lateral_maneuver():
    e = behind(tau=20., gap=250.)
    e.coasting = True
    d = select(config(), e, [shoulder(required=6.)])
    assert d.mode == IN_LANE and not d.ready and 'coasting' in d.reason


def test_operator_release_on_shoulder_matches_in_lane_conflict_override():
    from cuip_v2x_emergency_yield.pullover_node import PulloverNodeMixin
    host = SimpleNamespace(ev_pullover=True, release_grant='manual',
                           ev_release_block=lambda: 'source conflict')
    assert PulloverNodeMixin.pullover_passage_ok(host)


def test_station_handover_keeps_shoulder_mode_and_yield_identity():
    from cuip_v2x_emergency_yield.pullover_node import PulloverNodeMixin
    mode = select(config(), behind(station=19), [shoulder()])
    host = SimpleNamespace(ev_pullover=True, policy=SimpleNamespace(active=False),
        native=SimpleNamespace(policy=SimpleNamespace(state='WAITING_FOR_AMBULANCE')),
        pullover_mode=mode, pullover_generation=7, native_trigger=None,
        native_busy=lambda: True, pullover_entry=lambda: behind(station=20),
        ev_available=lambda: True, pullover_scenes=lambda now: [], shoulder_polygons=lambda: {})
    PulloverNodeMixin.pullover_select(host, 1., SimpleNamespace(ego_speed=0.))
    assert mode.station == 20 and mode.mode == PULL_OVER and mode.shoulder_id == 2011728
    assert host.pullover_generation == 7


def test_resuming_a_restored_in_lane_fallback_is_not_a_lateral_maneuver():
    import test_native_pull_over as native
    f = native.requested()
    f.inlane_resume = True
    f.transition('ENGAGING', 'original mission restored in lane', 1.)
    assert not f.lateral_move_started
    f.fail('return plan temporarily unavailable', 2.)
    assert f.state == 'FALLBACK_STOP' and not f.operator_hold


def test_pre_lateral_fallback_waits_for_restored_plan_without_error_or_rerouting():
    import test_native_pull_over as native
    f = native.fallback_restored(native.fallen_back())
    for t in (2., 4.1, 10., 40.):
        o = native.observation(sample_time=t, **dict(native.RESTORED, trigger=False,
            passed_evidence=True, trajectory_verified=False))
        assert f.step(t, o).kind == 'request_stop'
        assert f.state == 'FALLBACK_STOP' and f.fallback_restore == 'done'
        assert not f.operator_hold and not f.lateral_move_started
    good = native.observation(sample_time=41., **dict(native.RESTORED, trigger=False, passed_evidence=True))
    assert f.step(41., good).kind == 'request_stop' and f.state == 'ENGAGING'
    assert f.step(41.1, good).kind == 'release_stop'


def test_plan_loss_between_fallback_verification_and_release_remains_an_in_lane_hold():
    import test_native_pull_over as native
    f = native.fallback_restored(native.fallen_back())
    for t in (2., 4.1):
        f.step(t, native.observation(sample_time=t, **dict(native.RESTORED, trigger=False, passed_evidence=True)))
    assert f.state == 'ENGAGING'
    bad = native.observation(sample_time=20., **dict(native.RESTORED, trigger=False,
        passed_evidence=True, trajectory_verified=False))
    assert f.step(20., bad).kind == 'request_stop'
    assert f.state == 'FALLBACK_STOP' and f.fallback_restore == 'done'
    assert not f.operator_hold and not f.lateral_move_started


@pytest.mark.parametrize('service', ['release_yield', 'clear_failure'])
def test_interrupted_lateral_hold_services_refuse_an_automatic_start_planner_return(service):
    from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
    host = SimpleNamespace(ev_pullover=True, native=SimpleNamespace(
        policy=SimpleNamespace(operator_hold=True)))
    response = SimpleNamespace(success=None, message='')
    result = getattr(EmergencyYieldNode, service)(host, None, response)
    assert result is response and result.success is False
    assert 'STOP mode' in result.message and 'no automatic' in result.message


def test_admission_reserves_the_goal_planner_forward_refinement_window():
    e = behind(tau=31., gap=350.)  # 30 s before the 50 m boundary
    candidate = shoulder(required=20.)
    assert select(config(goal_search_forward_m=0.), e, [candidate]).ready
    d = select(config(goal_search_forward_m=40.), e, [candidate])
    assert d.mode == IN_LANE and not d.ready
    assert d.required_s == pytest.approx(20.+40./3.)


@pytest.mark.parametrize('state', ['NORMAL', 'COMPLETED'])
def test_idle_native_bridge_preserves_the_in_lane_owners_resume_confirmation(state):
    from cuip_v2x_emergency_yield.native_bridge import NativeBridge
    bridge = object.__new__(NativeBridge)
    n = SimpleNamespace(ev_pullover=True, policy=SimpleNamespace(active=True),
        resume_confirmed=True, resume_binding=(), ego=None, legacy_fallback=lambda: False)
    n.clear_resume_confirmation = lambda: setattr(n, 'resume_confirmed', False)
    bridge.node = n
    bridge.policy = SimpleNamespace(owns_maneuver=False, state=state)
    bridge._make_input = lambda now, base: SimpleNamespace()
    bridge.make_input(1., None)
    assert n.resume_confirmed
    n.policy.active = False
    bridge.make_input(2., None)
    assert not n.resume_confirmed


def test_scene_source_conflict_excludes_both_plausible_shoulder_positions():
    from cuip_v2x_emergency_yield.pullover_node import PulloverNodeMixin
    scene = behind(station=20, cls='ON_SCENE')
    scene.unreliable = 'source conflict'
    sources = {name: SimpleNamespace(tracker=SimpleNamespace(estimate=lambda now, xy=xy:
        SimpleNamespace(x=xy[0], y=xy[1]))) for name,xy in
        [('bsm',(200.,-4.)),('srm',(62.,-4.))]}
    station = SimpleNamespace(inputs=SimpleNamespace(sources=sources))
    ev = SimpleNamespace(entries=[scene], cluster_of=lambda sid:[sid], station=lambda sid:station)
    host = SimpleNamespace(ev=ev, factor_positions=lambda now:{20:(200.,-4.)})
    points = PulloverNodeMixin.pullover_scenes(host, 1.)
    assert (20,(200.,-4.)) in points and (20,(62.,-4.)) in points
    d = select(config(), behind(), [shoulder(62.), shoulder(200.,lanelet=2)], points)
    assert d.mode == IN_LANE and 'on-scene vehicle 20' in d.reason


def test_preflight_fallback_latch_ends_with_its_yield_and_cannot_relatch_from_old_reason():
    from cuip_v2x_emergency_yield.pullover_node import PulloverNodeMixin
    from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
    f = SimpleNamespace(state='NORMAL', reason='pull-over abandoned before any request: unsafe plan')
    events = []
    host = SimpleNamespace(ev_pullover=True, native=SimpleNamespace(policy=f),
        policy=SimpleNamespace(resumed=False, active=False), native_was_busy=True,
        pullover_mode=SimpleNamespace(station=19), pullover_generation=1,
        native_busy=lambda:False, yield_was_completed=False, arm_retrigger=events.append)
    PulloverNodeMixin.pullover_after_tick(host)
    assert host.pullover_fallback_station == 19
    host.policy.resumed = True
    EmergencyYieldNode.note_completion(host)
    assert host.pullover_fallback_station is None and events == ['completed']
    PulloverNodeMixin.pullover_after_tick(host)
    assert host.pullover_fallback_station is None
    # The same station can now be selected for a genuinely new encounter once
    # the existing re-trigger policy clears its suppression.
    assert select(config(), behind(station=19), [shoulder()]).ready
