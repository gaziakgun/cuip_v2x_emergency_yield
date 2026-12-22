"""Distance-radius coordinator using Autoware's per-source moderate stop.

Entry: horizontal distance <= yield_trigger_distance_m, from any direction.
Release: distance > yield_release_distance_m. The band between the two holds
whatever state is current, so the boundary cannot oscillate.

A release can also be granted without a fresh distance: by the SRM-timeout hold
policy (srm_hold.py) or by the operator (~/release_yield). A grant replaces only
the radius-clearance evidence; the own stop must be accepted and the caller's
release checks (resume_ready) must hold, as for a distance release.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Config:
    yield_trigger_distance_m: float = 100.
    yield_release_distance_m: float = 150.
    yield_confirmation_s: float = .5
    passed_confirmation_s: float = 2.
    stopped_confirmation_s: float = 1.

    def __post_init__(self):
        if any(not math.isfinite(v) or v <= 0 for v in self.__dict__.values()):
            raise ValueError('decision parameters must be finite and positive')
        if self.yield_release_distance_m < self.yield_trigger_distance_m:
            raise ValueError('release radius must not be smaller than trigger radius')


@dataclass
class Observation:
    valid: bool = False
    reason: str = 'awaiting fresh inputs'
    sample_time: float = 0.
    distance: float = math.inf
    longitudinal: float = 0.
    closing_speed: float = 0.
    ambulance_speed: float = 0.
    tta: float = math.inf
    autonomous: bool = False
    # H2 integration mode (hil_safety.hil_integration_trigger): the encounter may START without AUTONOMOUS.
    # It never satisfies a release (release_checks_ready still needs ``autonomous``).
    hil_integration: bool = False
    route_ready: bool = False
    context_changed: bool = False
    hold_observed: bool = False
    stop_accepted: bool = False
    released: bool = False
    ego_speed: float = math.inf
    resume_ready: bool = False
    # Release granted without radius clearance: 'srm_timeout_grace',
    # 'srm_timeout_max_hold' or 'manual'. Empty: no grant.
    release_grant: str = ''
    # Re-trigger suppression (retrigger.py): this station's yield completed or
    # was released by the operator; do not start a new yield for it.
    suppressed: bool = False
    # Emergency-vehicle classifier (response_arbiter.py). None: the distance
    # radius rule above. trigger: a relevant vehicle asks for a yield now
    # (class + time trigger); clear: no vehicle asks for one and the focus
    # vehicle is beyond the release distance.
    trigger: object = None
    clear: object = None


class YieldDecision:
    def __init__(self, config=Config()):
        self.c = config
        self.state = 'IDLE'
        self.reason = 'awaiting relevant emergency vehicle'
        self.action = 'none'
        self.active = False
        self.passed = False
        self.resumed = False
        self.trigger_since = self.pass_since = self.stopped_since = None
        self.last_time = None
        self.context_changed = False

    def adopt_hold(self):
        if not self.active:
            self.active = True
            self.state = 'STOPPING'
            self.reason = 'recovered existing requester stop; require fresh radius clearance'

    def step(self, now, o):
        self.action = 'none'
        if self.last_time is not None and now < self.last_time:
            self.trigger_since = self.pass_since = self.stopped_since = None
            if self.active:
                self.context_changed = True
        self.last_time = now
        position_valid = o.valid and math.isfinite(o.distance) and o.distance >= 0
        inside = position_valid and (o.distance <= self.c.yield_trigger_distance_m if o.trigger is None
                                     else bool(o.trigger))
        outside = position_valid and (o.distance > self.c.yield_release_distance_m if o.clear is None
                                      else bool(o.clear))
        if not self.active:
            if o.suppressed:
                self.state = 'IDLE'
                self.trigger_since = None
                self.reason = (o.reason if 're-trigger suppressed' in o.reason else
                               're-trigger suppressed for this station until it is seen ahead '
                               'beyond the release radius or its SRMs stop')
                return self.action
            ready = position_valid and o.route_ready and (o.autonomous or o.hil_integration)
            self.state = 'MONITORING' if ready and inside else 'IDLE'
            if not position_valid:
                self.reason = o.reason if not o.valid else 'invalid ambulance distance'
            elif not o.route_ready:
                self.reason = 'mission route not ready'
            elif not (o.autonomous or o.hil_integration):
                self.reason = 'autonomous control not active'
            elif not inside:
                self.reason = ('ambulance outside yield radius' if o.trigger is None else
                               'no relevant emergency vehicle asks for a yield')
            else:
                self.reason = ('ambulance inside yield radius; confirming presence' if o.trigger is None else
                               'emergency vehicle asks for a yield; confirming')
            if not ready or not inside:
                self.trigger_since = None
                return self.action
            if self.trigger_since is None:
                self.trigger_since = now
            if now-self.trigger_since < self.c.yield_confirmation_s:
                return self.action
            self.active = True
            self.resumed = False
            self.passed = False
            self.context_changed = False
            self.state = 'STOPPING'
            self.action = 'request_stop'
            self.reason = ('ambulance inside yield radius; requesting controlled stop' if o.trigger is None else
                           'emergency vehicle requires a yield; requesting controlled stop')
            return self.action

        self.context_changed |= o.context_changed
        if self.state == 'RESUMING':
            still_clear = outside or bool(o.release_grant)
            if o.released and o.resume_ready and still_clear and not self.context_changed:
                self.active = False
                self.state = 'IDLE'
                self.resumed = True
                self.reason = 'own stop released; unchanged route and autonomous trajectory active'
            elif not still_clear or not o.resume_ready or self.context_changed:
                self.state = 'STOPPING'
                self.action = 'request_stop'
                self.passed = False
                self.pass_since = None
                self.reason = 'resume conditions lost; reasserting own stop'
            else:
                self.action = 'release_stop'
            return self.action

        # Retry only the same idempotent requester stop; adapter serializes requests.
        if not o.hold_observed or not o.stop_accepted:
            self.action = 'request_stop'
        if o.hold_observed and abs(o.ego_speed) < .15:
            if self.stopped_since is None:
                self.stopped_since = now
            if now-self.stopped_since >= self.c.stopped_confirmation_s:
                self.state = 'WAITING_FOR_AMBULANCE'
        else:
            self.stopped_since = None
            self.state = 'STOPPING'
        if o.release_grant:
            # Clearance granted without a fresh radius measurement (SRM-timeout
            # policy or operator). Manual release may also end a stop that is
            # still decelerating; a timeout release waits for the standstill.
            self.passed = True
            self.pass_since = None
            source = dict(srm_timeout_grace='SRM timeout after the ambulance passed',
                          srm_timeout_max_hold='SRM timeout, maximum hold elapsed',
                          manual='released by the operator').get(o.release_grant, o.release_grant)
            stage_ok = self.state == 'WAITING_FOR_AMBULANCE' or o.release_grant == 'manual'
            if self.context_changed:
                self.reason = source+'; route/projection/control context changed; automatic release inhibited'
            elif not o.resume_ready:
                self.reason = source+'; awaiting valid unchanged route, mode and trajectory'
            elif not stage_ok or not o.stop_accepted:
                self.reason = source+'; awaiting standstill under the own accepted stop'
            else:
                self.state = 'RESUMING'
                self.action = 'release_stop'
                self.reason = source+'; releasing own moderate stop'
            return self.action
        if not position_valid:
            self.passed = False
            self.pass_since = None
            self.reason = o.reason + '; holding yield until fresh radius clearance'
            return self.action
        if not outside:
            self.passed = False
            self.pass_since = None
            self.reason = ('ambulance inside yield radius; holding stop' if o.clear is None else
                           'emergency vehicle still requires the yield; holding stop')
            return self.action
        if not math.isfinite(o.sample_time):
            self.passed = False
            self.pass_since = None
            self.reason = 'invalid position timestamp; holding stop'
            return self.action
        if self.pass_since is None or o.sample_time < self.pass_since:
            self.pass_since = o.sample_time
        self.passed = o.sample_time-self.pass_since >= self.c.passed_confirmation_s
        if self.context_changed:
            self.reason = 'route/projection/control context changed; automatic release inhibited'
        elif not o.resume_ready:
            self.reason = 'outside radius; awaiting valid unchanged route, mode and trajectory'
        elif self.passed and self.state == 'WAITING_FOR_AMBULANCE' and o.stop_accepted:
            self.state = 'RESUMING'
            self.action = 'release_stop'
            self.reason = ('ambulance confirmed outside yield radius; releasing own moderate stop' if o.clear is None
                           else 'clearance confirmed (classifier); releasing own moderate stop')
        else:
            self.reason = 'ambulance outside yield radius; confirming clearance'
        return self.action
