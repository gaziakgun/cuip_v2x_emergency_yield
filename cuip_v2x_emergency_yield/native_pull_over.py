"""Native pull-over lifecycle. Pure decisions; all effects are separate, gated adapters."""
from dataclasses import dataclass, field
import copy
import math

from .native_mission import Mission


STATES = ('NORMAL', 'EVALUATING', 'REQUESTING_PULL_OVER', 'PULLING_OVER',
          'WAITING_FOR_AMBULANCE', 'REQUESTING_RETURN', 'AWAITING_RESUME_CONFIRMATION',
          'RETURNING', 'COMPLETED',
          'FALLBACK_STOP', 'ERROR',
          # Automatic resume after an arrival in the refuge (auto_resume_after_pass).
          'RESTORING_MISSION', 'ENGAGING',
          # Operator recovery from ERROR / FALLBACK_STOP (clear_failure service).
          'RECOVERING',
          # Definitively rejected pull-over request, original mission unchanged:
          # the in-lane yield owns the encounter (see _pull_over_rejected).
          'IN_LANE_DELEGATED')


@dataclass(frozen=True)
class NativeConfig:
    confirmation_s: float = .5
    # After confirmation, how long to wait for one cycle in which every piece of
    # candidate/planner evidence is valid at once, before the in-lane fallback.
    decision_window_s: float = .5
    # During a maneuver, how long planner-readiness feedback may be missing
    # before the fallback; path and trajectory are still verified every cycle.
    planner_feedback_grace_s: float = .5
    passed_confirmation_s: float = 2.
    stopped_confirmation_s: float = 1.
    yield_radius_m: float = 150.
    # Lowered from 100 m (2026-11-15): with a far refuge the ambulance closes to
    # 100 m during the approach, and aborting there only stops the ego in-lane.
    # Selection is still gated by the per-candidate timing check.
    critical_distance_m: float = 50.
    planning_timeout_s: float = 5.
    maneuver_timeout_s: float = 60.
    stopped_speed_mps: float = .15
    goal_tolerance_m: float = .5
    goal_vertical_tolerance_m: float = .1
    heading_tolerance_rad: float = .3
    localization_jump_m: float = 2.
    prearrival_reserve_m: float = 3.
    stop_deceleration_mps2: float = 1.
    stop_response_time_s: float = 1.
    # Informational estimate of Goal Planner's request length (status only):
    #   1.2 x stop distance + backward_goal_search_length + approximate_pull_over_distance
    # (GoalPlannerModule::calcModuleRequestLength). It underestimates while the ego
    # accelerates (seen live), so no decision depends on it.
    goal_planner_request_offset_m: float = 40.
    goal_planner_deceleration_mps2: float = 1.
    goal_planner_jerk_mps3: float = 1.
    # A lane path leads to the refuge goal only if one of its points is this close.
    approach_goal_reach_m: float = 6.
    # Closer to the refuge goal than this along a lane path, the ego can no longer
    # shift into the refuge: without the Goal Planner refuge path, fall back.
    approach_minimum_goal_arc_m: float = 10.
    # Goal Planner may move the refuge goal (1.93 m and 19.4 m forward seen live).
    # A published goal further than goal_tolerance_m from the requested one is
    # accepted only as an owned native refinement inside the selected refuge,
    # within Goal Planner's own search window along the requested heading
    # (forward/backward_goal_search_length, mirrored here, read only), and only
    # if the ambulance timing still holds for the refined goal.
    modified_goal_max_forward_m: float = 40.
    modified_goal_max_backward_m: float = 20.
    # Goal Planner keeps adjusting the goal by a few metres (-77.6 <-> -79.4 seen
    # live). A goal at most this much further forward than the last goal whose
    # timing was proven (initially the screened request) needs no new proof:
    # half the 5 s screening safety margin at the 3 m/s pull-over speed.
    modified_goal_untimed_extra_m: float = 7.5
    # Before a request, the current route path/trajectory is validated only up to
    # the screened refuge distance plus this extra. Autoware's lane path to a far
    # mission goal can carry a short backtracking kink at that goal (2026-11-16:
    # a 2.70 rad yaw step 0.2-0.4 m before it), which the ego never reaches.
    current_plan_check_extra_m: float = 30.
    # Leaving the refuge (ENGAGING/RETURNING), the return path and trajectory are
    # validated from the ego up to this arc length, re-checked every cycle: the
    # shift back into the lane plus the stopping distance at the return speed.
    # The full ~300 m behavior path reached a 0.1 rad lanelet kink on edney_fhwa
    # (2026-12-03) whose 0.2 m validation margin blocked every departure.
    return_check_horizon_m: float = 100.
    # Horizon invariant (safety review 2026-12-03): return_check_horizon_m must
    # cover the shift back into the lane (Goal Planner approximate_pull_over_distance)
    # plus the stopping distance at this return speed (response time and
    # stop_deceleration_mps2 below); checked at startup when the planner limits load.
    return_speed_mps: float = 11.1
    # Approach trajectory cut at its first stop (truncate_at_stop): applied only if
    # that stop is at least ego speed x (control period + this latency) ahead.
    stop_cut_latency_s: float = .5
    # Arrival in the refuge (2026-11-16): Goal Planner's lateral shift ends just
    # before its goal, so a pre-arrival stop is often impossible and Autoware
    # reaches ARRIVED (and STOP mode) with the full footprint in the refuge. An
    # ego this close to the owned refuge goal, fully inside the refuge, has
    # arrived; Goal Planner's own th_arrived_distance is 1.0 m.
    arrival_reach_m: float = 1.5
    # Approach to the refuge until Goal Planner outputs the refuge path: bounded
    # by progress, not a fixed time. A 145 m approach slowing to ~1 m/s took more
    # than the 60 s maneuver timeout (2026-11-16). Stalled if the arc to the goal
    # has not shrunk by approach_min_progress_m within approach_stall_timeout_s;
    # a goal moved forward by Goal Planner restarts the progress baseline.
    approach_stall_timeout_s: float = 20.
    approach_min_progress_m: float = 1.
    approach_timeout_s: float = 180.
    # Parked in the refuge, passage is geometry-free (2026-11-16: the ambulance
    # left the mapped route corridor before route-relative passage could be
    # shown): straight-line distance beyond yield_radius_m and opening faster
    # than this, held for passed_confirmation_s.
    parked_passage_min_opening_mps: float = .5
    # After COMPLETED, the same SRM track (same acquisition) inside the radius
    # starts a new yield only while it closes faster than this (2026-11-17/18:
    # the passed ambulance stopped ~145 m ahead and re-triggered an in-lane stop).
    retrigger_min_closing_mps: float = .5
    # In-lane fallback restoration (clear + set_return at standstill). The
    # installed ADAPI accepts clear_route in AUTONOMOUS only after the vehicle
    # has been stopped (|v| < 1e-3 m/s) for its stop_check_duration (1.0 s);
    # the first sim attempt cleared on the first standstill sample and was
    # refused (2026-12-03). Wait this long at standstill under the own accepted
    # stop before clearing, and retry a refused clear (no route change happened)
    # up to fallback_restore_clear_attempts times, each after a fresh dwell.
    fallback_restore_standstill_s: float = 2.
    fallback_restore_clear_attempts: int = 3

    def __post_init__(self):
        if any(not math.isfinite(v) or v <= 0 for v in self.__dict__.values()):
            raise ValueError('native pull-over limits must be finite and positive')
        if self.fallback_restore_clear_attempts != int(self.fallback_restore_clear_attempts):
            raise ValueError('fallback_restore_clear_attempts must be a whole number')
        if self.critical_distance_m >= self.yield_radius_m:
            raise ValueError('critical distance must be below detection radius')

    def return_horizon_required(self, shift_length_m):
        """Shift back into the lane plus the stopping distance at return_speed_mps."""
        v = self.return_speed_mps
        return shift_length_m+v*self.stop_response_time_s+v*v/(2*self.stop_deceleration_mps2)


@dataclass
class NativeInput:
    fresh: bool = False
    autonomous: bool = False
    context_valid: bool = False
    planner_ready: bool = False
    reroute_ready: bool = False
    candidate: dict = field(default_factory=dict)
    candidate_verified: bool = False
    restoration_context_valid: bool = True
    blocker: str = ''
    route: dict = field(default_factory=dict)
    route_state: str = 'UNKNOWN'
    route_identity: str = ''
    route_version: int = 0
    distance: float = math.inf
    sample_time: float = -math.inf
    track_generation: int = 0
    passed_evidence: bool = False
    ego_speed: float = math.inf
    inside_shoulder: bool = False
    at_refuge_goal: bool = False
    autonomous_available: bool = False
    opening_rate_mps: float = math.nan
    # Original-route lanelet holding the ego (in-lane resume after a fallback).
    return_anchor_id: object = None
    inside_return_road: bool = False
    movement_confirmed: bool = False
    stop_observed: bool = False
    stop_accepted: bool = False
    release_accepted: bool = False
    stop_pending: bool = False
    stop_unknown: bool = False
    routing_pending: bool = False
    routing_unknown: bool = False
    resume_authorization: tuple = ()
    other_stop: bool = False
    existing_hold: bool = False
    prearrival_stop_ready: bool = False
    route_verified: bool = False
    path_verified: bool = False
    trajectory_verified: bool = False
    # Before Goal Planner activates: lane path and trajectory on the original road
    # pass every safety check and lead to the refuge goal, goal_arc_m ahead.
    approach_verified: bool = False
    goal_arc_m: float = math.inf
    continuation_ready: bool = False
    unexpected_route: bool = False
    rpc_state: str = 'idle'
    ego_fresh: bool = False
    rpc_key: str = ''
    # SRM-timeout hold (srm_hold.py): SRMs are missing while localization and
    # every other input stay valid, and the node's hold policy covers the gap.
    # A maneuver in progress continues under the hold instead of failing.
    srm_hold: bool = False
    # Release granted without fresh passage evidence: SRM-timeout policy (grace
    # after a confirmed pass, or maximum hold) or the operator (~/release_yield).
    # Replaces only the passage/radius evidence; ownership, standstill, route
    # and plan checks still apply.
    yield_cleared: bool = False
    # Emergency-vehicle classifier pull-over mode (ev_pullover.py): None keeps the
    # distance rule (yield radius) for starting a pull-over; True / False is the
    # classifier's per-yield mode decision (start / do not start). Passage, critical
    # distance and every other check are unchanged.
    trigger: object = None
    # Routing outcome detail of the last request (routing_adapter.Outcome): the
    # cause tells a definitive rejection (explicit_rejection / service_unavailable)
    # from an unknown outcome (timeout / transport_error).
    rpc_cause: str = ''
    rpc_message: str = ''
    # A temporary (refuge) route of this session was pinned or adopted.
    temporary_route_observed: bool = False
    # Full ego footprint inside the union of the original route's road lanelets.
    inside_original_corridor: bool = False
    # In-lane delegation after a rejected pull-over request (IN_LANE_DELEGATED):
    # the node's in-lane policy is active / has completed its yield since the
    # handover, and the delegated encounter still asks for a yield.
    inlane_active: bool = False
    inlane_completed: bool = False
    encounter_live: bool = False


# Handover from a rejected pull-over request to the in-lane yield.
DELEGATED = 'IN_LANE_DELEGATED'


@dataclass(frozen=True)
class Intent:
    kind: str = 'none'
    key: str = ''


class NativePullOver:
    def __init__(self, config=NativeConfig(), auto_resume=False):
        self.c = config
        self.auto_resume = bool(auto_resume)
        self.state = 'NORMAL'
        self.reason = 'awaiting confirmed emergency vehicle'
        self.mission = None
        self.candidate = None
        self.session = 0
        self.route_attempted = False
        self.trigger_sample = self.pass_sample = self.stop_since = None
        self.decision_since = None
        self.planner_lost_since = None
        self.plan_wait_since = self.approach_lost_since = None
        self.plan_lost_since = None
        self.plan_reason = ''
        self.approach_best_arc = self.approach_progress_at = None
        self.entered = self.started = self.last_wall = None
        self.generation = None
        self.request_route_version = 0
        self.owned_route_id = None
        self.route_requested_at = None
        self.last_intent = Intent()
        self.release_requested = False
        self.prearrival_stop_requested = False
        self.arrived = False
        self.inlane_resume = False
        self.lateral_move_started = False
        self.operator_hold = False
        self.return_anchor = self.clear_since = None
        self.restore_step = self.engage_step = None
        self.fallback_restore = None
        self.fallback_still_since = None
        self.fallback_clear_attempts = 0
        self.recover_step = self.recover_anchor = None
        self.recover_requested = False
        self.service_requested_at = None
        self.request_previous_route_id = None
        # Evidence of the last rejected-request handover decision (status only).
        self.handover = None
        self.delegation_idle_since = None

    @property
    def active(self):
        return self.state not in ('NORMAL', 'COMPLETED')

    @property
    def delegated(self):
        """The in-lane yield owns this encounter after a definitively rejected
        pull-over request that changed nothing (IN_LANE_DELEGATED)."""
        return self.state == DELEGATED

    @property
    def owns_maneuver(self):
        # A delegated encounter has no native maneuver: the request was refused
        # before any route change and the in-lane policy owns stop and release.
        return self.active and self.mission is not None and self.route_attempted and not self.delegated

    def transition(self, state, reason, now):
        assert state in STATES
        if state in ('PULLING_OVER', 'RETURNING', 'ENGAGING') and not self.inlane_resume:
            self.lateral_move_started = True
        self.state, self.reason, self.entered = state, reason, now
        self.plan_lost_since = None

    def fail(self, reason, now, error=False):
        if not error and self.state != 'FALLBACK_STOP':
            self.fallback_restore = None
            self.fallback_still_since = None
            self.fallback_clear_attempts = 0
        if getattr(self, 'lateral_move_started', False):
            self.operator_hold = True
            reason += '; maneuver interrupted: hold in place for operator, no automatic return'
        self.transition('ERROR' if error else 'FALLBACK_STOP', reason, now)
        return Intent('request_stop')

    def _route_request(self, kind, o, now):
        self.request_route_version = o.route_version
        self.request_previous_route_id = o.route_identity
        self.route_requested_at = now
        self.route_attempted = True
        self.plan_wait_since = self.approach_lost_since = None
        self.approach_best_arc = self.approach_progress_at = None
        return Intent(kind, f'{self.session}:{kind}')

    def _service_request(self, kind, o, now, key=None):
        self.service_requested_at = now
        self.request_route_version = o.route_version
        self.request_previous_route_id = o.route_identity
        return Intent(kind, key or f'{self.session}:{kind}')

    def _clear_key(self):
        """Fallback-restore clear key: the routing ledger never resubmits a
        key, so a retry after a refused clear needs a new one."""
        n = self.fallback_clear_attempts
        return f'{self.session}:clear' if n <= 1 else f'{self.session}:clear#{n}'

    def _fallback_restore(self, now, o):
        """In-lane fallback after a pull-over route request: put the original
        mission back while the ego stands still under the own accepted stop, so
        the fallback becomes a normal in-lane hold on the original route.

        Autoware refuses change_route while AUTONOMOUS and the Goal Planner of
        the pull-over route is active ("planner is not in lane following"), so
        the route is cleared and the remaining original mission set again, as
        after an arrival. Starts only after fallback_restore_standstill_s at
        standstill with the hold accepted and nothing pending (ADAPI clears an
        in-use route only after its own 1 s stop check). A refused clear changed
        nothing and is retried after a fresh dwell, up to
        fallback_restore_clear_attempts; an unknown clear outcome, a refused or
        unknown set_return, a timeout or lost standstill/hold is an ERROR
        (operator recovery), as before.
        Returns the intent, or None once the mission is restored."""
        hold = Intent('request_stop')
        step = self.fallback_restore
        if step == 'done':
            return None
        standstill = bool(math.isfinite(o.ego_speed) and abs(o.ego_speed) < self.c.stopped_speed_mps)
        held = bool(o.stop_observed and o.stop_accepted)
        if step is None:
            if not (standstill and held and o.context_valid and o.return_anchor_id is not None
                    and o.route_state == 'SET'
                    and not (o.other_stop or o.stop_unknown or o.stop_pending
                             or o.routing_pending or o.routing_unknown)):
                self.fallback_still_since = None
                return hold
            if self.fallback_still_since is None or now < self.fallback_still_since:
                self.fallback_still_since = now
            if now-self.fallback_still_since < self.c.fallback_restore_standstill_s:
                self.reason = 'in-lane fallback: confirming standstill before restoring the original mission'
                return hold
            self.inlane_resume = True
            self.return_anchor = o.return_anchor_id
            self.fallback_restore = 'clear'
            self.fallback_clear_attempts += 1
            self.reason = 'in-lane fallback: clearing the pull-over route at standstill under the own stop'
            return self._service_request('clear', o, now, self._clear_key())
        if not (standstill and held):
            return self.fail('standstill/hold lost while restoring the original mission after fallback', now, True)
        if o.other_stop or o.stop_unknown or o.routing_unknown or not o.context_valid:
            return self.fail('stop/routing outcome unknown or context invalid while restoring the original '
                             'mission after fallback', now, True)
        kind = 'clear' if step == 'clear' else 'set_return'
        key = self._clear_key() if step == 'clear' else f'{self.session}:set_return'
        if (step == 'clear' and o.rpc_key == key and o.rpc_state == 'rejected' and o.route_state == 'SET'
                and self.fallback_clear_attempts < self.c.fallback_restore_clear_attempts):
            # Refused before anything changed (ADAPI stop check): wait for a
            # fresh standstill dwell and ask again under a new request key.
            self.fallback_restore = None
            self.fallback_still_since = None
            self.reason = (f'in-lane fallback: route clear refused (attempt {self.fallback_clear_attempts} of '
                           f'{self.c.fallback_restore_clear_attempts}); retrying after a fresh standstill dwell')
            return hold
        if o.rpc_key == key and o.rpc_state in ('rejected', 'unknown'):
            return self.fail(f'fallback mission restoration {kind} {o.rpc_state}; operator recovery required',
                             now, True)
        waited = now-self.service_requested_at if self.service_requested_at is not None else 0.
        if (step == 'clear' and o.rpc_key == key and o.rpc_state == 'accepted'
                and o.route_state == 'UNSET'):
            self.fallback_restore = 'set'
            self.reason = 'in-lane fallback: pull-over route cleared; setting the remaining original mission'
            return self._service_request('set_return', o, now)
        if (step == 'set' and o.rpc_key == f'{self.session}:set_return' and o.rpc_state == 'accepted'
                and o.route_state == 'SET' and o.route_verified
                and o.route_identity != self.request_previous_route_id):
            self.owned_route_id = o.route_identity
            self.fallback_restore = 'done'
            self.reason = ('in-lane fallback: original mission restored; holding as an in-lane stop until '
                           'the ambulance is clear')
            return hold
        if waited > self.c.planning_timeout_s:
            return self.fail('fallback mission restoration not observed in time', now, True)
        return hold

    def _fallback_resume(self, now, o):
        """Automatic resume from an in-lane fallback stop after a route attempt:
        first restore the original mission in place (_fallback_restore); once
        the ambulance is confirmed outside the yield radius (distance only, like
        the legacy in-lane policy), release the own hold on that route."""
        hold = Intent('request_stop')
        restoring = self._fallback_restore(now, o)
        if restoring is not None:
            return restoring
        if not self.auto_resume:
            return hold
        measured = bool(o.fresh and o.track_generation == self.generation
                        and (o.trigger is None or o.passed_evidence)
                        and math.isfinite(o.distance) and o.distance > self.c.yield_radius_m)
        granted = bool(o.yield_cleared and (o.fresh or o.srm_hold))
        clear = bool((measured or granted) and o.context_valid
                     and o.route_state == 'SET' and o.stop_observed and o.stop_accepted
                     and math.isfinite(o.ego_speed) and abs(o.ego_speed) < self.c.stopped_speed_mps
                     and not (o.other_stop or o.stop_unknown or o.stop_pending
                              or o.routing_pending or o.routing_unknown)
                     )
        if not clear:
            self.clear_since = None
            return hold
        if not granted:
            if self.clear_since is None or o.sample_time < self.clear_since:
                self.clear_since = o.sample_time
            if o.sample_time-self.clear_since < self.c.passed_confirmation_s:
                return hold
        if (o.route_identity != self.owned_route_id or not o.route_verified):
            return self.fail('restored original mission lost before the in-lane release', now, True)
        if o.trigger is not None and not (o.path_verified and o.trajectory_verified):
            self.reason = 'in-lane fallback: original mission restored; holding until its plan is verified'
            return hold
        self.transition('ENGAGING', 'ambulance clear of the yield radius; original mission already restored, '
                        'releasing the own hold', now)
        self.engage_step = 'release'
        self.service_requested_at = now
        self.release_requested = True
        # Still AUTONOMOUS in-lane: the release is the departure; it waits for a
        # verified plan (ENGAGING release step).
        return hold if o.autonomous else Intent('release_stop')

    def begin_recovery(self, o, now):
        """Operator recovery from ERROR / FALLBACK_STOP (panel button).

        Accepted only while the ego is stopped and held, localization is fresh,
        no ambulance is inside the yield radius and no stop/routing call is
        pending or unknown. The original mission is the captured one, or the
        current route when no maneuver changed it. Effects happen in later
        ticks (_recover), each step gated again. Returns (accepted, message)."""
        def refuse(why):
            return False, 'recovery refused: '+why
        if self.state not in ('ERROR', 'FALLBACK_STOP'):
            return refuse('only ERROR or FALLBACK_STOP can be cleared (state '+self.state+')')
        if not o.ego_fresh:
            return refuse('localization not fresh')
        if o.fresh and math.isfinite(o.distance) and o.distance <= self.c.yield_radius_m:
            return refuse(f'ambulance inside the yield radius ({o.distance:.0f} m)')
        if not math.isfinite(o.ego_speed) or abs(o.ego_speed) >= self.c.stopped_speed_mps:
            return refuse('ego not at standstill')
        if o.autonomous and not o.stop_observed:
            return refuse('AUTONOMOUS without the own stop hold')
        if o.stop_pending or o.stop_unknown or o.routing_pending or o.routing_unknown or o.other_stop:
            return refuse('stop/routing call pending or unknown, or another stop source active')
        if o.route_state not in ('SET', 'ARRIVED', 'UNSET'):
            return refuse('route state '+o.route_state)
        mission = self.mission
        if mission is None:
            if o.route_state != 'SET' or not o.restoration_context_valid:
                return refuse('original mission unknown (current route ends in a refuge or is unset); '
                              'set the original route manually')
            try:mission = Mission.capture(o.route)
            except (ValueError, KeyError, TypeError) as exc:return refuse(str(exc))
        anchor = None
        if o.route_state == 'SET' and o.route_identity == mission.identity:
            step = 'release'
        else:
            anchor = o.return_anchor_id
            if anchor is None and self.candidate:
                anchor = self.candidate.get('road_lanelet_id')
            try:mission.remaining(anchor)
            except (ValueError, KeyError, TypeError):
                return refuse('ego position not on the original route; remaining mission unknown')
            step = 'clear' if o.route_state in ('SET', 'ARRIVED') else 'set'
        self.mission = mission
        self.session += 1
        self.recover_step, self.recover_anchor, self.recover_requested = step, anchor, False
        self.service_requested_at = now
        self.transition('RECOVERING', f'operator recovery: {step}', now)
        return True, f'recovery started (first step: {step})'

    def _recover(self, now, o):
        """Operator recovery: restore the original mission if needed, release only
        the own hold, engage AUTONOMOUS, then NORMAL. Any doubt fails to ERROR."""
        hold = Intent('request_stop')
        if o.fresh and math.isfinite(o.distance) and o.distance <= self.c.yield_radius_m:
            return self.fail('operator recovery aborted: ambulance inside the yield radius', now, True)
        if not o.ego_fresh:
            return self.fail('operator recovery aborted: localization stale', now, True)
        if o.other_stop or o.stop_unknown or o.routing_unknown:
            return self.fail('operator recovery aborted: stop/routing outcome unknown or another stop source', now, True)
        step = self.recover_step
        kind = dict(clear='clear', set='set_return', engage='engage').get(step)
        if kind and o.rpc_key == f'{self.session}:{kind}' and o.rpc_state in ('rejected', 'unknown'):
            return self.fail(f'operator recovery: {kind} {o.rpc_state}', now, True)
        waited = now-self.service_requested_at if self.service_requested_at is not None else 0.
        timed_out = waited > self.c.planning_timeout_s
        if step in ('clear', 'set'):
            if abs(o.ego_speed) >= self.c.stopped_speed_mps or (o.autonomous and not o.stop_observed):
                return self.fail('operator recovery: standstill/hold lost while restoring the mission', now, True)
            if not self.recover_requested:
                self.recover_requested = True
                self.reason = 'operator recovery: '+('clearing the current route' if step == 'clear'
                                                     else 'setting the remaining original mission')
                return self._service_request(kind, o, now)
            accepted = o.rpc_key == f'{self.session}:{kind}' and o.rpc_state == 'accepted'
            if step == 'clear' and accepted and o.route_state == 'UNSET':
                self.recover_step, self.recover_requested = 'set', True
                self.reason = 'operator recovery: setting the remaining original mission'
                return self._service_request('set_return', o, now)
            if (step == 'set' and accepted and o.route_state == 'SET'
                    and o.route_verified):
                self.recover_step, self.recover_requested = 'release', False
                self.service_requested_at = now
                self.reason = 'operator recovery: original mission restored'
                return hold
            if timed_out:
                return self.fail(f'operator recovery: {step} not observed in time', now, True)
            return hold
        if o.route_state != 'SET' or not o.route_verified:
            return self.fail('operator recovery: original mission lost', now, True)
        if step == 'release':
            if o.stop_observed or o.stop_pending:
                if o.autonomous and not o.trajectory_verified:
                    # Still AUTONOMOUS: the release is the departure.
                    if timed_out:
                        return self.fail('operator recovery: no valid trajectory before release', now, True)
                    self.reason = 'operator recovery: awaiting a valid trajectory before releasing'
                    return hold
                if timed_out:
                    return self.fail('operator recovery: own hold not released in time', now, True)
                self.reason = 'operator recovery: releasing own hold'
                return Intent('release_stop')
            if o.autonomous:
                return self._finish_recovery(now)
            self.recover_step, self.recover_requested = 'engage', False
            self.service_requested_at = now
            return Intent()
        # engage
        if o.autonomous:
            return self._finish_recovery(now)
        if not self.recover_requested:
            if o.trajectory_verified and o.autonomous_available:
                self.recover_requested = True
                self.reason = 'operator recovery: engaging AUTONOMOUS'
                return self._service_request('engage', o, now)
            if timed_out:
                return self.fail('operator recovery: trajectory or autonomous mode not available', now, True)
            self.reason = 'operator recovery: awaiting a valid trajectory and autonomous availability'
            return Intent()
        if timed_out:
            return self.fail('operator recovery: AUTONOMOUS not entered in time', now, True)
        return Intent()

    def _finish_recovery(self, now):
        self.lateral_move_started = False
        self.operator_hold = False
        self.mission = self.candidate = self.owned_route_id = None
        self.route_attempted = self.release_requested = False
        self.prearrival_stop_requested = self.arrived = self.inlane_resume = False
        self.return_anchor = self.clear_since = None
        self.restore_step = self.engage_step = None
        self.fallback_restore = None
        self.fallback_still_since = None
        self.fallback_clear_attempts = 0
        self.recover_step = self.recover_anchor = None
        self.recover_requested = False
        self.pass_sample = self.stop_since = self.route_requested_at = None
        self.trigger_sample = self.decision_since = None
        self.transition('NORMAL', 'operator recovery completed; original mission continues', now)
        return Intent()

    def _resume(self, now, o):
        """Automatic resume after an arrival: restore the original mission, release
        only the own hold (STOP mode: the ego cannot move), engage autonomous once
        Autoware's return plan is verified, and complete on observed departure.
        Any refusal, timeout or returning ambulance keeps or re-takes the hold."""
        hold = Intent('request_stop')
        if o.distance <= self.c.yield_radius_m and not o.yield_cleared:
            return self.fail('ambulance back inside the yield radius during automatic resume', now, True)
        if o.other_stop or o.stop_unknown or o.routing_unknown:
            return self.fail('stop or routing outcome unknown/conflicting during automatic resume', now, True)
        step = self.restore_step if self.state == 'RESTORING_MISSION' else self.engage_step
        kind = dict(clear='clear', set='set_return', engage='engage', **{'return': 'return'}).get(step)
        if kind and o.rpc_key == f'{self.session}:{kind}' and o.rpc_state in ('rejected', 'unknown'):
            return self.fail(f'automatic resume {kind} {o.rpc_state}; operator recovery required', now, True)
        waited = now-self.service_requested_at if self.service_requested_at is not None else 0.
        if self.state == 'RESTORING_MISSION':
            if (not (o.inside_shoulder or self.inlane_resume) or abs(o.ego_speed) >= self.c.stopped_speed_mps
                    or not o.stop_observed):
                return self.fail('standstill/hold lost while restoring the mission', now, True)
            if (step == 'clear' and o.rpc_key == f'{self.session}:clear' and o.rpc_state == 'accepted'
                    and o.route_state == 'UNSET'):
                self.restore_step = 'set'
                self.reason = 'refuge route cleared; setting the remaining original mission'
                return self._service_request('set_return', o, now)
            if (step in ('set', 'return') and o.rpc_key == f'{self.session}:{kind}' and o.rpc_state == 'accepted'
                    and o.route_state == 'SET' and o.route_verified
                    and o.route_identity != self.request_previous_route_id):
                self.owned_route_id = o.route_identity
                self.transition('ENGAGING', 'original mission restored; releasing own hold before engaging', now)
                self.engage_step = 'release'
                self.service_requested_at = now
                self.release_requested = True
                # In-lane and still AUTONOMOUS: the release is the departure; it
                # waits for a verified plan (ENGAGING release step).
                return hold if (self.inlane_resume and o.autonomous) else Intent('release_stop')
            if waited > self.c.planning_timeout_s:
                return self.fail('automatic resume: mission restoration not observed in time', now, True)
            return hold
        # ENGAGING
        if o.route_state != 'SET' or o.route_identity != self.owned_route_id or not o.route_verified:
            return self.fail('restored original mission lost before departure', now, True)
        if step == 'release':
            if not (o.inside_shoulder or self.inlane_resume) or abs(o.ego_speed) >= self.c.stopped_speed_mps:
                return self.fail('standstill lost before engaging', now, True)
            if self.inlane_resume and o.autonomous and (o.stop_observed or o.stop_pending):
                # Still AUTONOMOUS in-lane: releasing the hold is the departure, so
                # the original-mission plan must be verified first.
                if not (o.path_verified and o.trajectory_verified):
                    if waited > self.c.planning_timeout_s:
                        if o.trigger is not None:
                            # This ego never shifted. Retain the restored-route hold
                            # and retry only after a verified plan; no return maneuver
                            # or repeated routing is required.
                            self.transition('FALLBACK_STOP', 'in-lane fallback: restored route plan unavailable; holding', now)
                            self.fallback_restore = 'done'
                            self.clear_since = None
                            return hold
                        return self.fail('automatic resume: return plan not verified in time', now, True)
                    self.reason = 'original mission restored; awaiting a verified plan before releasing'
                    return hold
            if o.stop_observed or o.stop_pending:
                if waited > self.c.planning_timeout_s:
                    return self.fail('automatic resume: own hold not released in time', now, True)
                return Intent('release_stop')
            if self.inlane_resume and o.autonomous:
                self.engage_step = 'engage'
                self.reason = 'own hold released; continuing the original mission'
                return Intent()
            if not (o.path_verified and o.trajectory_verified and o.autonomous_available):
                if waited > self.c.planning_timeout_s:
                    return self.fail('automatic resume: return plan or autonomous mode not available', now, True)
                self.reason = 'own hold released; awaiting a verified return plan and autonomous availability'
                return Intent()
            self.engage_step = 'engage'
            self.reason = 'return plan verified; engaging autonomous'
            return self._service_request('engage', o, now)
        # engage requested
        if not o.autonomous:
            if waited > self.c.planning_timeout_s:
                return self.fail('automatic resume: autonomous mode not entered in time', now, True)
            return Intent()
        if not (o.path_verified and o.trajectory_verified):
            if self.plan_lost_since is None:self.plan_lost_since = now
            if now-self.plan_lost_since >= self.c.planner_feedback_grace_s:
                return self.fail('return plan became unverifiable while departing', now)
        else:
            self.plan_lost_since = None
        if o.movement_confirmed and o.inside_return_road:
            self.transition('COMPLETED', 'automatic resume: departed the refuge on the original mission'
                            if not self.inlane_resume else
                            'automatic resume: continued the original mission after the in-lane stop', now)
            return Intent()
        if now-self.entered > self.c.maneuver_timeout_s:
            return self.fail('automatic resume: departure not observed in time', now)
        self.reason = 'engaged; departing the refuge on the original mission'
        return Intent()

    def goal_planner_request_length(self, speed):
        """Upper estimate of Goal Planner's request length at this ego speed.

        Jerk-limited stop distance from ``speed`` with zero initial deceleration,
        v^2/(2a) + v*a/(2j), exceeds the exact value by a^3/(24 j^2): the estimate
        never claims Goal Planner is inactive when it is already planning.
        """
        if not math.isfinite(speed):
            return math.inf
        v, a, j = abs(speed), self.c.goal_planner_deceleration_mps2, self.c.goal_planner_jerk_mps3
        return 1.2*(v*v/(2*a)+v*a/(2*j))+self.c.goal_planner_request_offset_m

    def _approach(self, now, o):
        """Until Goal Planner outputs the refuge path, hold the lane path to the same checks.

        Goal Planner outputs a lane stop path ("too far goal") until the ego is
        within decide_path_distance of the pull-over start, and only the
        candidate path enters the refuge before that (goal_planner_module.cpp,
        decision_state.cpp). The approach therefore lasts until the refuge path
        is output, bounded by evidence, distance to the goal and time.
        """
        if not math.isfinite(o.goal_arc_m):
            return None
        if o.approach_verified:
            self.approach_lost_since = None
        elif self.approach_lost_since is None or o.sample_time < self.approach_lost_since:
            self.approach_lost_since = o.sample_time
        if (self.approach_lost_since is not None and
                not o.sample_time-self.approach_lost_since < self.c.planner_feedback_grace_s):
            return self.fail('approach lane path/trajectory lost before the Goal Planner refuge path', now)
        if o.goal_arc_m < self.c.approach_minimum_goal_arc_m:
            return self.fail('Goal Planner refuge path not output before the refuge goal', now)
        # Progress is timed on the SRM sample (ROS) clock: a simulator running at
        # half real time stalled a still approach after only ~10 s of sim time
        # on the wall clock (2026-11-17). The overall bound stays wall-clock.
        if (self.approach_best_arc is None or o.goal_arc_m > self.approach_best_arc or
                o.goal_arc_m <= self.approach_best_arc-self.c.approach_min_progress_m or
                o.sample_time < self.approach_progress_at):
            # First sample, a goal moved forward, real progress or a clock reset.
            self.approach_best_arc, self.approach_progress_at = o.goal_arc_m, o.sample_time
        if o.sample_time-self.approach_progress_at > self.c.approach_stall_timeout_s:
            return self.fail('refuge approach stalled: no progress towards the refuge goal', now)
        if now-self.entered > self.c.approach_timeout_s:
            return self.fail('refuge approach timeout', now)
        # The planning timeout runs again only once the lane path stops leading here.
        self.plan_wait_since = now
        self.reason = (f'approaching refuge on verified lane path; goal {o.goal_arc_m:.1f} m ahead, '
                       'awaiting the Goal Planner refuge path')
        return Intent()

    def resume_context(self, o):
        """One authorization belongs to one acquisition and observed return route."""
        return (self.session, self.generation, self.mission.identity if self.mission else None,
                self.owned_route_id, o.route_identity, o.route_version)

    def _passage_confirmed(self, o):
        """Confirmed passage, or a release granted without fresh passage evidence."""
        return bool(o.yield_cleared or (
            o.passed_evidence and math.isfinite(o.distance) and o.distance > self.c.yield_radius_m
            and self.pass_sample is not None and math.isfinite(o.sample_time)
            and o.sample_time-self.pass_sample >= self.c.passed_confirmation_s))

    def return_context_valid(self, o):
        return bool(self.owns_maneuver and (o.fresh or o.srm_hold) and o.autonomous and o.context_valid
            and o.track_generation == self.generation and o.route_state == 'SET'
            and self.owned_route_id and o.route_identity == self.owned_route_id
            and not o.unexpected_route and o.route_verified and o.path_verified
            and o.trajectory_verified and o.planner_ready and o.continuation_ready
            and self._passage_confirmed(o)
            and not o.other_stop and not o.stop_unknown
            and not o.routing_pending and not o.routing_unknown
            and o.rpc_state == 'accepted' and o.rpc_key == f'{self.session}:return')

    def can_confirm_resume(self, o):
        return bool(self.state == 'AWAITING_RESUME_CONFIRMATION' and self.return_context_valid(o)
            and o.stop_observed and o.stop_accepted and not o.stop_pending
            and math.isfinite(o.ego_speed) and abs(o.ego_speed) < self.c.stopped_speed_mps)

    def _reset_for_new_yield(self, now):
        self.lateral_move_started = False
        self.operator_hold = False
        self.mission = self.candidate = self.owned_route_id = None
        self.route_attempted = self.release_requested = False
        self.prearrival_stop_requested = False
        self.arrived = False
        self.inlane_resume = False
        self.return_anchor = self.clear_since = None
        self.pass_sample = self.stop_since = self.route_requested_at = None
        self.transition('NORMAL', 'new approach requires fresh confirmation', now)
        self.trigger_sample = None

    def _triggered(self, o):
        return bool(o.trigger) if o.trigger is not None else o.distance <= self.c.yield_radius_m

    def abort_to_in_lane(self, reason, now):
        """Classifier mode: abandon a pull-over that has not started its lateral
        move (EVALUATING / REQUESTING_PULL_OVER) for the in-lane stop. Not an
        ERROR: a requested route is restored in place (FALLBACK_STOP restore)."""
        if self.state == 'EVALUATING':
            self.trigger_sample = self.decision_since = None
            self.transition('NORMAL', 'pull-over abandoned before any request: '+reason, now)
            return Intent()
        if self.state == 'REQUESTING_PULL_OVER':
            return self.fail('pull-over abandoned before the lateral move: '+reason, now)
        raise ValueError('abort_to_in_lane only before the lateral move, not in '+self.state)

    # ------------------------------------------------ rejected request handover
    def rejection_handover_blockers(self, o):
        """Why a rejected pull-over request can NOT be handed to the in-lane yield.

        Empty only when the request of this session was definitively refused
        (answered success=false, or never dispatched), nothing of it can still
        arrive, the original mission is demonstrably the current route, no
        temporary route or lateral move exists, the ego is inside the original
        road corridor and the runtime context and stop ownership are clean.
        """
        key = f'{self.session}:pull_over'
        reasons = []
        if self.state != 'REQUESTING_PULL_OVER':
            reasons.append('not_requesting_pull_over')
        if o.trigger is None:
            # Only the classifier pull-over mode runs the in-lane policy beside
            # the native lifecycle; the legacy distance mode has no owner to hand to.
            reasons.append('in_lane_delegation_requires_classifier_pull_over_mode')
        if o.rpc_key != key or o.rpc_state != 'rejected':
            reasons.append('request_not_rejected')
        elif o.rpc_cause not in ('explicit_rejection', 'service_unavailable'):
            reasons.append('rejection_cause_not_definitive')
        if o.routing_pending or o.routing_unknown:
            reasons.append('routing_transaction_unsettled')
        if self.lateral_move_started:
            reasons.append('lateral_move_started')
        if o.temporary_route_observed or self.owned_route_id is not None:
            reasons.append('temporary_route_observed')
        if self.mission is None or o.route_identity != self.mission.identity:
            reasons.append('original_route_identity_not_verified')
        if o.route_version != self.request_route_version or o.route_identity != self.request_previous_route_id:
            reasons.append('route_changed_since_request')
        if o.route_state != 'SET':
            reasons.append('route_state_not_set')
        if o.unexpected_route:
            reasons.append('unexpected_route')
        if not o.autonomous:
            reasons.append('operation_mode_not_autonomous')
        if not o.context_valid:
            reasons.append('runtime_context_invalid')
        if not o.planner_ready:
            reasons.append('planner_not_ready')
        if not o.fresh or o.track_generation != self.generation:
            reasons.append('observation_not_fresh_or_encounter_changed')
        if not o.inside_original_corridor:
            reasons.append('ego_outside_original_corridor')
        if o.other_stop or o.stop_unknown or o.stop_pending:
            reasons.append('stop_ownership_not_clean')
        return reasons

    def _pull_over_rejected(self, now, o):
        """REQUESTING_PULL_OVER and this session's request was refused."""
        blockers = self.rejection_handover_blockers(o)
        detail = f'{o.rpc_cause or "unclassified"}: {o.rpc_message or "no message"}'
        self.handover = dict(decided_at=now, session=self.session, cause=o.rpc_cause or None,
                             message=o.rpc_message, blockers=list(blockers),
                             accepted=not blockers, original_route_id=self.mission.identity if self.mission else None,
                             route_version=o.route_version, request_route_version=self.request_route_version,
                             stop_transferred=bool(not blockers and o.stop_observed))
        if blockers:
            return self.fail(f'pull-over routing rejected ({detail}); in-lane handover blocked: '
                             + ', '.join(blockers) + '; protective hold, operator recovery required', now, True)
        self.delegation_idle_since = None
        self.transition(DELEGATED, f'pull-over routing rejected ({detail}); original mission unchanged and '
                        'verified; in-lane yield owns this encounter', now)
        return Intent()

    def _end_delegation(self, state, reason, now):
        self.mission = self.candidate = self.owned_route_id = None
        self.route_attempted = False
        self.trigger_sample = self.decision_since = self.delegation_idle_since = None
        self.pass_sample = self.stop_since = self.route_requested_at = None
        self.transition(state, reason, now)
        return Intent()

    def _delegated(self, now, o):
        """IN_LANE_DELEGATED: the node's in-lane policy owns stop and release.

        Issues no stop, route or release of its own. It watches that nothing of
        the refused request appears (a routing transaction or a route other than
        the original mission: ownership is then uncertain -> ERROR, protective
        hold), and ends with the in-lane yield (COMPLETED) or, when the in-lane
        policy never became active, once the encounter no longer asks for a
        yield (NORMAL: nothing is held, nothing is released)."""
        if o.routing_pending or o.routing_unknown:
            return self.fail('routing transaction pending/unknown while the in-lane yield owns the encounter '
                             'after a rejected pull-over request', now, True)
        if self.mission is None or o.route_identity != self.mission.identity:
            return self.fail('route changed while the in-lane yield owns the encounter after a rejected '
                             'pull-over request; route ownership uncertain', now, True)
        if o.inlane_completed:
            return self._end_delegation('COMPLETED', 'in-lane yield completed after the rejected pull-over '
                                        'request; original mission unchanged', now)
        if o.inlane_active or o.encounter_live:
            self.delegation_idle_since = None
            self.reason = ('in-lane yield active after the rejected pull-over request' if o.inlane_active else
                           'in-lane yield owns this encounter after the rejected pull-over request; '
                           'awaiting its trigger')
            return Intent()
        if self.delegation_idle_since is None or now < self.delegation_idle_since:
            self.delegation_idle_since = now
        if now-self.delegation_idle_since < self.c.passed_confirmation_s:
            return Intent()
        return self._end_delegation('NORMAL', 'delegated encounter no longer asks for a yield before the in-lane '
                                    'trigger; nothing held, nothing released', now)

    def step(self, now, o):
        result = self._step(now, o)
        self.last_intent = result
        return result

    def _step(self, now, o):
        if not math.isfinite(o.sample_time) or not math.isfinite(o.distance):
            o = copy.copy(o);o.fresh = False
        if self.last_wall is not None and now < self.last_wall:
            if self.active:return self.fail('monotonic clock discontinuity', now, True)
        self.last_wall = now
        if self.state == 'RECOVERING':
            return self._recover(now, o)
        if self.state == 'COMPLETED':
            if o.trigger is not None:
                # Classifier mode: a new yield is decided upstream (re-trigger
                # suppression, class and time trigger); start over only for one.
                if not o.trigger:
                    if self.arrived and self.release_requested and o.stop_observed and not o.stop_pending:
                        return Intent('release_stop')
                    return Intent()
                self._reset_for_new_yield(now)
                return Intent()
            # A repeated packet cannot restart the just-completed intervention.
            if o.fresh and o.distance <= self.c.yield_radius_m and not o.passed_evidence:
                # The ambulance of the completed encounter (same SRM acquisition)
                # that is stationary or moving away needs no new yield. Unknown
                # motion or a new acquisition yields again (conservative).
                closing = (not math.isfinite(o.opening_rate_mps) or
                           o.opening_rate_mps < -self.c.retrigger_min_closing_mps)
                if o.track_generation == self.generation and not closing:
                    self.reason = ('completed encounter: the same ambulance is inside the radius '
                                   'but not approaching; no new yield')
                    return Intent()
                self._reset_for_new_yield(now)
                return Intent()
            # After an arrival the own hold is released until it is gone; the
            # ego cannot move: ARRIVED route and STOP mode (checked by the node).
            if self.arrived and self.release_requested and o.stop_observed and not o.stop_pending:
                return Intent('release_stop')
            return Intent()
        if self.state in ('ERROR', 'FALLBACK_STOP') and getattr(self, 'operator_hold', False):
            return Intent('request_stop')
        if self.state == 'FALLBACK_STOP' and self.route_attempted and self.mission is not None:
            return self._fallback_resume(now, o)
        if self.state in ('ERROR', 'FALLBACK_STOP'):
            return Intent('request_stop')
        if self.state == 'NORMAL':
            if (o.fresh and o.autonomous and o.route_state == 'SET' and
                    math.isfinite(o.distance) and self._triggered(o)):
                if (o.existing_hold or o.stop_pending or o.stop_unknown or
                    o.routing_pending or o.routing_unknown or o.other_stop):
                    return self.fail('pre-existing stop or unsettled routing requires investigation', now, True)
                self.trigger_sample = o.sample_time
                self.generation = o.track_generation
                self.transition('EVALUATING', 'confirming distinct fresh SRM samples', now)
            return Intent()
        if self.state == 'EVALUATING':
            if (not o.fresh or not o.autonomous or
                    not self._triggered(o) or o.track_generation != self.generation):
                self.trigger_sample = self.decision_since = None
                self.transition('NORMAL', 'confirmation lost; no route requested', now)
                return Intent()
            if o.sample_time < self.trigger_sample:
                self.trigger_sample = o.sample_time
            if o.sample_time-self.trigger_sample < self.c.confirmation_s:
                return Intent()
            if not o.restoration_context_valid:
                return self.fail('existing refuge destination has no preserved original mission; operator recovery required', now, True)
            if o.distance <= self.c.critical_distance_m:
                return self.fail('ambulance critically close', now)
            if not o.context_valid or not o.candidate or not o.candidate_verified or not o.planner_ready or not o.reroute_ready:
                # Fresh-message evidence can drop out for a single cycle. Wait a
                # bounded time for one cycle where all of it holds; never request
                # on partial evidence. Critical distance above still ends at once.
                # Same clock as the confirmation interval: distinct SRM sample times.
                if self.decision_since is None or o.sample_time < self.decision_since:
                    self.decision_since = o.sample_time
                if o.sample_time-self.decision_since < self.c.decision_window_s:
                    self.reason = 'awaiting a cycle with complete evidence: '+(o.blocker or 'unverified candidate')
                    return Intent()
                self.decision_since = None
                if o.trigger is not None:
                    self.abort_to_in_lane(o.blocker or 'no verified safe candidate/planner/return contract', now)
                    return Intent()
                return self.fail(o.blocker or 'no verified safe candidate/planner/return contract', now)
            if (o.existing_hold or o.stop_pending or o.stop_unknown or
                    o.routing_pending or o.routing_unknown or o.other_stop):
                return self.fail('stop and routing actions must not overlap', now)
            try:self.mission = Mission.capture(o.route)
            except (ValueError, KeyError, TypeError) as exc:return self.fail(str(exc), now)
            self.candidate = copy.deepcopy(o.candidate)
            self.decision_since = None
            self.generation = o.track_generation
            self.session += 1
            self.started = now
            self.transition('REQUESTING_PULL_OVER', 'requesting native temporary destination', now)
            return self._route_request('pull_over', o, now)
        if self.state == DELEGATED:
            return self._delegated(now, o)
        if (self.state == 'REQUESTING_PULL_OVER' and o.rpc_key == f'{self.session}:pull_over'
                and o.rpc_state == 'rejected'):
            # Before the generic freshness/context check: a refused request is a
            # routing outcome, not a context change, and is reported as such.
            return self._pull_over_rejected(now, o)

        if ((not o.fresh and not o.srm_hold) or not o.context_valid or o.track_generation != self.generation):
            return self.fail('stale SRM/localization or changed projection/map/acquisition', now, True)
        # Arrival in the refuge: Autoware reaches ARRIVED on the owned refuge route
        # and switches to STOP mode. That is the intended end of the pull-over;
        # the node never clears the route or re-engages (operator authority).
        arriving = bool(self.state in ('PULLING_OVER', 'WAITING_FOR_AMBULANCE') and o.at_refuge_goal
                        and o.inside_shoulder and self.owned_route_id
                        and o.route_identity == self.owned_route_id)
        if self.arrived and self.state in ('PULLING_OVER', 'WAITING_FOR_AMBULANCE') and not arriving:
            return self.fail('arrived refuge position, ownership or containment lost; retain protective hold', now, True)
        if self.state in ('RESTORING_MISSION', 'ENGAGING'):
            return self._resume(now, o)
        if not o.autonomous and not self.arrived and not (arriving and o.route_state == 'ARRIVED'):
            return self.fail('autonomous mode lost; never force reengagement', now, True)
        if o.unexpected_route:
            return self.fail('external or unowned route change; original mission not overwritten', now, True)
        if o.route_state == 'ARRIVED' and not arriving:
            # Installed ADAPI calls change_stop_mode() on ARRIVED and rejects change
            # APIs there. Automatically clearing/engaging would bypass user authority.
            return self.fail('ARRIVED restoration requires operation-mode intervention; execution unsupported', now, True)
        if o.route_state not in ('SET', 'CHANGING', 'ARRIVED'):
            return self.fail('route state unavailable/unset; no blind set_route overwrite', now, True)
        if o.stop_unknown or o.routing_unknown:
            return self.fail('stop or routing outcome unknown; retain protective hold', now, True)
        if o.other_stop:
            return self.fail('another protective stop requester is active', now, True)
        if o.planner_ready:
            self.planner_lost_since = None
        elif self.planner_lost_since is None or o.sample_time < self.planner_lost_since:
            self.planner_lost_since = o.sample_time
        planner_ok = (o.planner_ready or arriving or
                      o.sample_time-self.planner_lost_since < self.c.planner_feedback_grace_s)
        if not planner_ok:
            return self.fail('native planner/readiness feedback lost', now)
        # While PULLING_OVER the ego is entering the refuge on a verified plan:
        # completing the stop there is safer than stopping across the lane edge
        # (2026-11-18: aborted 2.5 m before the refuge goal). Every other
        # PULLING_OVER check still runs each cycle.
        if o.distance <= self.c.critical_distance_m and self.state not in (
                'WAITING_FOR_AMBULANCE', 'REQUESTING_RETURN', 'PULLING_OVER'):
            return self.fail('ambulance critically close during maneuver', now)
        if (self.state in ('REQUESTING_RETURN', 'AWAITING_RESUME_CONFIRMATION') and not o.yield_cleared
                and (not o.passed_evidence or o.distance <= self.c.yield_radius_m)):
            return self.fail('pass evidence lost while return route is pending; retain protective hold', now, True)
        if self.state in ('REQUESTING_PULL_OVER', 'REQUESTING_RETURN'):
            kind = 'pull_over' if self.state == 'REQUESTING_PULL_OVER' else 'return'
            if o.rpc_key == f'{self.session}:{kind}':
                if o.rpc_state in ('unknown', 'rejected'):
                    return self.fail('routing '+o.rpc_state+'; no conflicting retry or stop release', now, True)
                if (o.rpc_state == 'accepted' and o.route_version > self.request_route_version and
                        o.route_identity != self.request_previous_route_id):
                    if not o.route_verified:
                        return self.fail('published route/modified goal failed verification', now, True)
                    self.owned_route_id = o.route_identity
                    if o.path_verified and o.trajectory_verified:
                        if kind == 'pull_over':
                            self.transition('PULLING_OVER', 'native route, behavior path and trajectory observed', now)
                        else:
                            self.transition('AWAITING_RESUME_CONFIRMATION',
                                'original return route, path and trajectory verified; retaining hold for operator confirmation', now)
                            return Intent('request_stop')
                    elif kind == 'pull_over':
                        approach = self._approach(now, o)
                        if approach is not None:
                            return approach
                        self.reason = 'awaiting the Goal Planner refuge path'
            waiting_since = self.entered if self.plan_wait_since is None else self.plan_wait_since
            if now-waiting_since > self.c.planning_timeout_s:
                return self.fail('route/path observation timeout; outcome never assumed successful', now, True)
            return Intent('request_stop') if kind == 'return' else Intent()
        # During the pull-over, Goal Planner can publish an unverifiable plan for a
        # single cycle (2026-11-16). As in the approach, tolerate a loss shorter
        # than planner_feedback_grace_s without advancing the maneuver; critical
        # distance, ownership and context checks above still run every cycle.
        if arriving:
            # At the goal the ego is at/past the plan end: there is no forward plan
            # to verify. Containment, standstill and hold are checked below.
            self.plan_lost_since = None
        elif o.path_verified and o.trajectory_verified:
            if self.plan_lost_since is not None:
                self.plan_lost_since = None
                self.reason = self.plan_reason
        elif self.state == 'PULLING_OVER' and planner_ok:
            if self.plan_lost_since is None:
                self.plan_lost_since, self.plan_reason = now, self.reason
            if now-self.plan_lost_since < self.c.planner_feedback_grace_s:
                self.reason = 'path/trajectory verification lost; within planner feedback grace'
                return Intent('request_stop') if self.prearrival_stop_requested else Intent()
        if not arriving and (not planner_ok or not o.path_verified or not o.trajectory_verified):
            return self.fail('planner/path/trajectory became unavailable or invalid', now)
        if self.state == 'AWAITING_RESUME_CONFIRMATION':
            if not o.route_verified or o.route_identity != self.owned_route_id:
                return self.fail('verified return route ownership lost; retain protective hold', now, True)
            if not o.stop_observed or not math.isfinite(o.ego_speed) or abs(o.ego_speed) >= self.c.stopped_speed_mps:
                return self.fail('return confirmation standstill/hold lost', now, True)
            if self.can_confirm_resume(o) and o.resume_authorization == self.resume_context(o):
                self.transition('RETURNING', 'operator confirmed safe native continuation; release only own stop', now)
                self.release_requested = True
                return Intent('release_stop')
            # Human waiting has no routing/planning or maneuver timeout. All
            # active context, path, trajectory and ownership checks still run.
            return Intent('request_stop')
        if self.state == 'PULLING_OVER':
            if o.prearrival_stop_ready:
                self.prearrival_stop_requested = True
            if self.prearrival_stop_requested and not o.inside_shoulder:
                return self.fail('pre-arrival stop left the verified shoulder', now, True)
            if o.inside_shoulder and abs(o.ego_speed) < self.c.stopped_speed_mps:
                if not self.prearrival_stop_requested and not arriving:
                    return self.fail('shoulder stop lacks verified pre-arrival reserve', now, True)
                if self.stop_since is None:self.stop_since = now
                if now-self.stop_since >= self.c.stopped_confirmation_s:
                    if o.stop_observed and o.stop_accepted:
                        self.arrived = arriving and not self.prearrival_stop_requested
                        self.transition('WAITING_FOR_AMBULANCE',
                            'arrived at the refuge goal; full footprint stopped in shoulder with own hold'
                            if self.arrived else 'full footprint stopped in verified shoulder with own hold', now)
                    return Intent('request_stop')
            else:self.stop_since = None
            if now-self.entered > self.c.maneuver_timeout_s:
                return self.fail('pull-over execution timeout', now)
            return Intent('request_stop') if self.prearrival_stop_requested or arriving else Intent()
        if self.state == 'WAITING_FOR_AMBULANCE':
            if not o.inside_shoulder or abs(o.ego_speed) >= self.c.stopped_speed_mps or not o.stop_observed:
                return self.fail('shoulder standstill/hold lost', now, True)
            if o.yield_cleared or (o.passed_evidence and o.distance > self.c.yield_radius_m):
                if not o.yield_cleared and (self.pass_sample is None or o.sample_time < self.pass_sample):
                    self.pass_sample = o.sample_time
                if o.yield_cleared or o.sample_time-self.pass_sample >= self.c.passed_confirmation_s:
                    if self.arrived and self.auto_resume:
                        # ARRIVED rejects change APIs: clear the refuge route, set the
                        # remaining original mission, then release and engage (below).
                        self.transition('RESTORING_MISSION', 'ambulance passed; clearing the arrived refuge route', now)
                        self.restore_step = 'clear'
                        return self._service_request('clear', o, now)
                    if self.arrived:
                        # The route is ARRIVED and Autoware is in STOP mode: change APIs
                        # are rejected and releasing this hold cannot move the ego.
                        # The operator restores the original mission and engages.
                        self.transition('COMPLETED', 'ambulance passed; own hold released in the refuge. '
                            'Operator: restore the original mission and engage autonomous', now)
                        self.release_requested = True
                        return Intent('release_stop')
                    if o.stop_pending or not o.stop_accepted or not o.reroute_ready:
                        return Intent('request_stop')
                    self.transition('REQUESTING_RETURN', 'fresh directional pass confirmed; restore original mission under hold', now)
                    return self._route_request('return', o, now)
            else:self.pass_sample = None
            return Intent('request_stop')
        if self.state == 'RETURNING':
            if not self.return_context_valid(o) or o.resume_authorization != self.resume_context(o):
                return self.fail('resume authorization or safe continuation lost during return', now, True)
            if o.release_accepted and not o.stop_observed and o.inside_return_road and o.movement_confirmed:
                self.transition('COMPLETED', 'own hold removed, physical departure and original route continuation observed', now)
                return Intent()
            if now-self.entered > self.c.maneuver_timeout_s:
                return self.fail('return execution timeout', now, True)
            return Intent('release_stop') if o.stop_observed and not o.stop_pending else Intent()
        return Intent()
