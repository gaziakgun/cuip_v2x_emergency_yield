"""Optional decision-layer milestone; no unverified maneuver can be requested."""
from .yield_decision import YieldDecision
from .shoulder_search import PLANNING_BLOCKER


class ShoulderYieldDecision(YieldDecision):
    def __init__(self, config, enabled=False, minimum_distance=100., fallback=True):
        super().__init__(config)
        self.enabled, self.minimum_distance, self.fallback = enabled, minimum_distance, fallback
        self.search_reason = PLANNING_BLOCKER
        self.fallback_reason = ''

    def step(self, now, o):
        if self.enabled and self.state == 'SEARCHING_SHOULDER' and self.active:
            # Search is bounded to one update. No route/trajectory service has been
            # issued, so handing back to the existing stop writer cannot conflict.
            self.fallback_reason = self.search_reason
            self.state = 'STOPPING'
            return super().step(now, o)
        was_active = self.active
        action = super().step(now, o)
        if self.enabled and not was_active and self.active and action == 'request_stop':
            if not self.fallback:
                # Explicit monitoring-only preference: never acquire a new hold.
                self.active = False
                self.state = 'SEARCHING_SHOULDER'
                self.reason = 'planning unavailable; fallback disabled; no intervention'
                self.action = 'none'
                return self.action
            if o.distance > self.minimum_distance:
                self.state = 'SEARCHING_SHOULDER'
                self.action = 'none'
                self.reason = 'evaluating native right-shoulder candidates'
                return self.action
            self.fallback_reason = 'ambulance_within_minimum_distance'
        return action
