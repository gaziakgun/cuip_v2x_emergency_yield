"""Native pull-over lifecycle. Pure decisions; all effects are separate, gated adapters."""
from dataclasses import dataclass, field
import copy
import math

from .native_mission import Mission


STATES = ('NORMAL', 'EVALUATING', 'REQUESTING_PULL_OVER', 'PULLING_OVER',
          'WAITING_FOR_AMBULANCE', 'REQUESTING_RETURN', 'AWAITING_RESUME_CONFIRMATION',
          'RETURNING', 'COMPLETED',
          'FALLBACK_STOP', 'ERROR')


@dataclass(frozen=True)
class NativeConfig:
    confirmation_s: float = .5
    passed_confirmation_s: float = 2.
    stopped_confirmation_s: float = 1.
    yield_radius_m: float = 150.
    critical_distance_m: float = 100.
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

    def __post_init__(self):
        if any(not math.isfinite(v) or v <= 0 for v in self.__dict__.values()):
            raise ValueError('native pull-over limits must be finite and positive')
        if self.critical_distance_m >= self.yield_radius_m:
            raise ValueError('critical distance must be below detection radius')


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
    continuation_ready: bool = False
    unexpected_route: bool = False
    rpc_state: str = 'idle'
    rpc_key: str = ''


@dataclass(frozen=True)
class Intent:
    kind: str = 'none'
    key: str = ''


class NativePullOver:
    def __init__(self, config=NativeConfig()):
        self.c = config
        self.state = 'NORMAL'
        self.reason = 'awaiting confirmed emergency vehicle'
        self.mission = None
        self.candidate = None
        self.session = 0
        self.route_attempted = False
        self.trigger_sample = self.pass_sample = self.stop_since = None
        self.entered = self.started = self.last_wall = None
        self.generation = None
        self.request_route_version = 0
        self.owned_route_id = None
        self.route_requested_at = None
        self.last_intent = Intent()
        self.release_requested = False
        self.prearrival_stop_requested = False
        self.request_previous_route_id = None

    @property
    def active(self):
        return self.state not in ('NORMAL', 'COMPLETED')

    @property
    def owns_maneuver(self):
        return self.active and self.mission is not None and self.route_attempted

    def transition(self, state, reason, now):
        assert state in STATES
        self.state, self.reason, self.entered = state, reason, now

    def fail(self, reason, now, error=False):
        self.transition('ERROR' if error else 'FALLBACK_STOP', reason, now)
        return Intent('request_stop')

    def _route_request(self, kind, o, now):
        self.request_route_version = o.route_version
        self.request_previous_route_id = o.route_identity
        self.route_requested_at = now
        self.route_attempted = True
        return Intent(kind, f'{self.session}:{kind}')

    def resume_context(self, o):
        """One authorization belongs to one acquisition and observed return route."""
        return (self.session, self.generation, self.mission.identity if self.mission else None,
                self.owned_route_id, o.route_identity, o.route_version)

    def return_context_valid(self, o):
        return bool(self.owns_maneuver and o.fresh and o.autonomous and o.context_valid
            and o.track_generation == self.generation and o.route_state == 'SET'
            and self.owned_route_id and o.route_identity == self.owned_route_id
            and not o.unexpected_route and o.route_verified and o.path_verified
            and o.trajectory_verified and o.planner_ready and o.continuation_ready
            and o.passed_evidence and math.isfinite(o.distance) and o.distance > self.c.yield_radius_m
            and self.pass_sample is not None and math.isfinite(o.sample_time)
            and o.sample_time-self.pass_sample >= self.c.passed_confirmation_s
            and not o.other_stop and not o.stop_unknown
            and not o.routing_pending and not o.routing_unknown
            and o.rpc_state == 'accepted' and o.rpc_key == f'{self.session}:return')

    def can_confirm_resume(self, o):
        return bool(self.state == 'AWAITING_RESUME_CONFIRMATION' and self.return_context_valid(o)
            and o.stop_observed and o.stop_accepted and not o.stop_pending
            and math.isfinite(o.ego_speed) and abs(o.ego_speed) < self.c.stopped_speed_mps)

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
        if self.state == 'COMPLETED':
            # A repeated packet cannot restart the just-completed intervention.
            if o.fresh and o.distance <= self.c.yield_radius_m and not o.passed_evidence:
                self.mission = self.candidate = self.owned_route_id = None
                self.route_attempted = self.release_requested = False
                self.prearrival_stop_requested = False
                self.pass_sample = self.stop_since = self.route_requested_at = None
                self.transition('NORMAL', 'new approach requires fresh confirmation', now)
                self.trigger_sample = None
            return Intent()
        if self.state in ('ERROR', 'FALLBACK_STOP'):
            return Intent('request_stop')
        if self.state == 'NORMAL':
            if (o.fresh and o.autonomous and o.route_state == 'SET' and
                    math.isfinite(o.distance) and o.distance <= self.c.yield_radius_m):
                if (o.existing_hold or o.stop_pending or o.stop_unknown or
                    o.routing_pending or o.routing_unknown or o.other_stop):
                    return self.fail('pre-existing stop or unsettled routing requires investigation', now, True)
                self.trigger_sample = o.sample_time
                self.generation = o.track_generation
                self.transition('EVALUATING', 'confirming distinct fresh SRM samples', now)
            return Intent()
        if self.state == 'EVALUATING':
            if (not o.fresh or not o.autonomous or
                    o.distance > self.c.yield_radius_m or o.track_generation != self.generation):
                self.trigger_sample = None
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
                return self.fail(o.blocker or 'no verified safe candidate/planner/return contract', now)
            if (o.existing_hold or o.stop_pending or o.stop_unknown or
                    o.routing_pending or o.routing_unknown or o.other_stop):
                return self.fail('stop and routing actions must not overlap', now)
            try:self.mission = Mission.capture(o.route)
            except (ValueError, KeyError, TypeError) as exc:return self.fail(str(exc), now)
            self.candidate = copy.deepcopy(o.candidate)
            self.generation = o.track_generation
            self.session += 1
            self.started = now
            self.transition('REQUESTING_PULL_OVER', 'requesting native temporary destination', now)
            return self._route_request('pull_over', o, now)

        if (not o.fresh or not o.context_valid or o.track_generation != self.generation):
            return self.fail('stale SRM/localization or changed projection/map/acquisition', now, True)
        if not o.autonomous:
            return self.fail('autonomous mode lost; never force reengagement', now, True)
        if o.unexpected_route:
            return self.fail('external or unowned route change; original mission not overwritten', now, True)
        if o.route_state == 'ARRIVED':
            # Installed ADAPI calls change_stop_mode() on ARRIVED and rejects change
            # APIs there. Automatically clearing/engaging would bypass user authority.
            return self.fail('ARRIVED restoration requires operation-mode intervention; execution unsupported', now, True)
        if o.route_state not in ('SET', 'CHANGING'):
            return self.fail('route state unavailable/unset; no blind set_route overwrite', now, True)
        if o.stop_unknown or o.routing_unknown:
            return self.fail('stop or routing outcome unknown; retain protective hold', now, True)
        if o.other_stop:
            return self.fail('another protective stop requester is active', now, True)
        if not o.planner_ready:
            return self.fail('native planner/readiness feedback lost', now)
        if o.distance <= self.c.critical_distance_m and self.state not in ('WAITING_FOR_AMBULANCE', 'REQUESTING_RETURN'):
            return self.fail('ambulance critically close during maneuver', now)
        if self.state in ('REQUESTING_RETURN', 'AWAITING_RESUME_CONFIRMATION') and (not o.passed_evidence or o.distance <= self.c.yield_radius_m):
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
            if now-self.entered > self.c.planning_timeout_s:
                return self.fail('route/path observation timeout; outcome never assumed successful', now, True)
            return Intent('request_stop') if kind == 'return' else Intent()
        if not o.planner_ready or not o.path_verified or not o.trajectory_verified:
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
                if not self.prearrival_stop_requested:
                    return self.fail('shoulder stop lacks verified pre-arrival reserve', now, True)
                if self.stop_since is None:self.stop_since = now
                if now-self.stop_since >= self.c.stopped_confirmation_s:
                    if o.stop_observed and o.stop_accepted:
                        self.transition('WAITING_FOR_AMBULANCE', 'full footprint stopped in verified shoulder with own hold', now)
                    return Intent('request_stop')
            else:self.stop_since = None
            if now-self.entered > self.c.maneuver_timeout_s:
                return self.fail('pull-over execution timeout', now)
            return Intent('request_stop') if self.prearrival_stop_requested else Intent()
        if self.state == 'WAITING_FOR_AMBULANCE':
            if not o.inside_shoulder or abs(o.ego_speed) >= self.c.stopped_speed_mps or not o.stop_observed:
                return self.fail('shoulder standstill/hold lost', now, True)
            if o.passed_evidence and o.distance > self.c.yield_radius_m:
                if self.pass_sample is None or o.sample_time < self.pass_sample:self.pass_sample = o.sample_time
                if o.sample_time-self.pass_sample >= self.c.passed_confirmation_s:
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
