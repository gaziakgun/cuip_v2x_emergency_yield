"""SRM-timeout hold policy (ROS-free).

While a yield is active and SRMs stop arriving, the coordinator cannot measure
the ambulance any more. Holding forever leaves the ego stopped until somebody
intervenes; releasing at once can release in front of an ambulance that is
still approaching. This policy decides from the last known ambulance state:

* Case 1, last known "passed and moving away": the ambulance was ahead of the
  ego (along the ego heading) and the range was opening. Release after
  ``passed_release_grace_s``.
* Case 2, anything else (behind, approaching, stationary, unreliable track or
  never seen): hold for ``max_hold_s`` and then release, warning every
  ``warn_period_s``. ``max_hold_s <= 0`` holds indefinitely.

A fresh SRM cancels the hold and returns control to the normal distance policy.
The policy only grants a release; every normal release check of the caller
(own stop accepted, unchanged route, autonomous mode, valid trajectory) still
applies. Head-on encounters: an oncoming ambulance that has passed is behind
the ego, so it is case 2 (conservative).
"""
from dataclasses import dataclass
import math

PASSED = 'passed_moving_away'
NOT_PASSED = 'behind_or_approaching'
UNKNOWN = 'unknown'


@dataclass(frozen=True)
class SrmHoldConfig:
    passed_release_grace_s: float = 2.
    max_hold_s: float = 30.
    # Opening rate (m/s, positive = range growing) needed for "moving away".
    min_opening_mps: float = .5
    warn_period_s: float = 1.

    def __post_init__(self):
        if not math.isfinite(self.passed_release_grace_s) or self.passed_release_grace_s < 0:
            raise ValueError('srm_hold.passed_release_grace_s must be finite and >= 0')
        if not math.isfinite(self.max_hold_s):
            raise ValueError('srm_hold.max_hold_s must be finite (<= 0 holds indefinitely)')
        if not math.isfinite(self.min_opening_mps) or self.min_opening_mps < 0:
            raise ValueError('srm_hold.min_opening_mps must be finite and >= 0')
        if not math.isfinite(self.warn_period_s) or self.warn_period_s <= 0:
            raise ValueError('srm_hold.warn_period_s must be finite and positive')


def classify(track, ego_x, ego_y, ego_yaw, ego_speed, min_opening_mps):
    """Last-known ambulance state relative to the ego. Returns (label, detail).

    ``track`` needs x, y, vx, vy (map frame) and ``reliable``; ``ego_speed`` is
    the signed longitudinal speed along ``ego_yaw``."""
    if track is None or not getattr(track, 'reliable', False):
        return UNKNOWN, dict(reason='no reliable ambulance velocity estimate')
    values = (track.x, track.y, track.vx, track.vy, ego_x, ego_y, ego_yaw, ego_speed)
    if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values):
        return UNKNOWN, dict(reason='nonfinite ambulance or ego state')
    dx, dy = track.x-ego_x, track.y-ego_y
    rng = math.hypot(dx, dy)
    if rng <= 0:
        return UNKNOWN, dict(reason='zero separation')
    c, s = math.cos(ego_yaw), math.sin(ego_yaw)
    longitudinal = dx*c+dy*s
    opening = (dx*(track.vx-ego_speed*c)+dy*(track.vy-ego_speed*s))/rng
    detail = dict(range_m=round(rng, 2), longitudinal_m=round(longitudinal, 2),
                  opening_rate_mps=round(opening, 3))
    if longitudinal > 0 and opening > min_opening_mps:
        return PASSED, dict(detail, reason='ahead of the ego and moving away')
    if longitudinal <= 0:
        return NOT_PASSED, dict(detail, reason='behind (or beside) the ego')
    return NOT_PASSED, dict(detail, reason='ahead of the ego but not moving away')


@dataclass(frozen=True)
class HoldStatus:
    active: bool = False            # SRMs lost during an active yield
    case: str = ''                  # 'passed_grace' | 'max_hold' | 'indefinite'
    release: bool = False           # release granted (latched until the yield ends or a fresh SRM)
    remaining_s: float = None       # until release; None when indefinite / inactive
    elapsed_s: float = 0.
    reason: str = ''
    warn: bool = False              # caller should log a WARN now (throttled)
    event: str = ''                 # 'started' | 'released' | 'cancelled' | ''


class SrmHoldPolicy:
    def __init__(self, config=SrmHoldConfig()):
        self.c = config
        self.last_known = UNKNOWN
        self.last_detail = dict(reason='no SRM seen')
        self.since = None
        self.case = ''
        self.released = False
        self.last_warn = None
        self.status = HoldStatus()

    def observe(self, label, detail):
        """Record the classification of a fresh SRM track."""
        self.last_known, self.last_detail = label, dict(detail)

    def reset(self):
        self.since = None
        self.case = ''
        self.released = False
        self.last_warn = None

    def step(self, now, yield_active, srm_fresh):
        """``now`` is a monotonic time in seconds."""
        if srm_fresh or not yield_active:
            event = 'cancelled' if (srm_fresh and yield_active and self.since is not None) else ''
            self.reset()
            reason = ('new valid SRM during the hold; timeout cancelled, normal handling resumed'
                      if event else '')
            self.status = HoldStatus(reason=reason, event=event)
            return self.status
        event = ''
        if self.since is None:
            self.since = now
            self.last_warn = None
            if self.last_known == PASSED:
                self.case = 'passed_grace'
            else:
                self.case = 'max_hold' if self.c.max_hold_s > 0 else 'indefinite'
            event = 'started'
        elapsed = max(0., now-self.since)
        if self.case == 'passed_grace':
            limit = self.c.passed_release_grace_s
        elif self.case == 'max_hold':
            limit = self.c.max_hold_s
        else:
            limit = None
        if limit is not None and elapsed >= limit and not self.released:
            self.released = True
            event = 'released'
        remaining = None if limit is None else max(0., limit-elapsed)
        warn = False
        if self.case != 'passed_grace' and not self.released:
            if self.last_warn is None or now-self.last_warn >= self.c.warn_period_s:
                warn, self.last_warn = True, now
        known = self.last_detail.get('reason', '')
        if self.case == 'passed_grace':
            reason = (f'SRM timeout after the ambulance passed and moved away ({known}); '
                      + ('grace elapsed, releasing the yield' if self.released else
                         f'releasing after {self.c.passed_release_grace_s:g} s grace'))
        elif self.case == 'max_hold':
            reason = (f'SRM timeout, last known ambulance state {self.last_known} ({known}); '
                      + ('maximum hold elapsed, releasing the yield' if self.released else
                         f'holding the yield for at most {self.c.max_hold_s:g} s'))
        else:
            reason = (f'SRM timeout, last known ambulance state {self.last_known} ({known}); '
                      'holding indefinitely (srm_hold.max_hold_s <= 0)')
        self.status = HoldStatus(active=True, case=self.case, release=self.released, remaining_s=remaining,
                                 elapsed_s=elapsed, reason=reason, warn=warn, event=event)
        return self.status

    def as_dict(self):
        s = self.status
        return dict(active=s.active, case=s.case or None, release_granted=s.release,
                    remaining_s=None if s.remaining_s is None else round(s.remaining_s, 2),
                    elapsed_s=round(s.elapsed_s, 2), reason=s.reason,
                    last_known_ambulance=self.last_known, last_known_detail=self.last_detail,
                    passed_release_grace_s=self.c.passed_release_grace_s, max_hold_s=self.c.max_hold_s)
