"""SRM-timeout hold policy (ROS-free).

While a yield is active and SRMs stop arriving, the coordinator cannot measure
the ambulance any more. Loss of communication is never evidence that the
ambulance has passed. This policy decides from the last known ambulance state:

* Case 1, confirmed passage: the ambulance was ahead of the ego (along the ego
  heading) with the range opening, continuously for at least
  ``passage_confirmation_s`` and within the same encounter (``encounter`` key
  of the yield). Release after ``passed_release_grace_s``: passage was already
  established, so the SRM stream is not needed any longer.
* Case 2, anything else (behind, approaching, stationary, unconfirmed passage,
  passage of another encounter, unreliable track or never seen): the protective
  hold is kept. After ``max_hold_s`` the hold is ESCALATED: it still holds, and
  only the operator (~/release_yield) or a fresh observation (which cancels the
  hold and returns control to the normal policy) can end it. ``max_hold_s <= 0``
  escalates at once ("indefinite"). Until 2026-12-10 the maximum hold released
  the yield; an approaching ambulance that went silent could then meet a
  released ego, so that release was removed.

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
    # Time until the hold is escalated to operator-required (it never releases).
    max_hold_s: float = 30.
    # Opening rate (m/s, positive = range growing) needed for "moving away".
    min_opening_mps: float = .5
    warn_period_s: float = 1.
    # "Ahead and moving away" must have been observed continuously this long
    # (same encounter) before the SRM loss to count as confirmed passage.
    passage_confirmation_s: float = 1.

    def __post_init__(self):
        if not math.isfinite(self.passed_release_grace_s) or self.passed_release_grace_s < 0:
            raise ValueError('srm_hold.passed_release_grace_s must be finite and >= 0')
        if not math.isfinite(self.max_hold_s):
            raise ValueError('srm_hold.max_hold_s must be finite (<= 0 escalates at once)')
        if not math.isfinite(self.min_opening_mps) or self.min_opening_mps < 0:
            raise ValueError('srm_hold.min_opening_mps must be finite and >= 0')
        if not math.isfinite(self.warn_period_s) or self.warn_period_s <= 0:
            raise ValueError('srm_hold.warn_period_s must be finite and positive')
        if not math.isfinite(self.passage_confirmation_s) or self.passage_confirmation_s < 0:
            raise ValueError('srm_hold.passage_confirmation_s must be finite and >= 0')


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
    release: bool = False           # release granted (passed_grace only; latched until the yield ends or a fresh SRM)
    remaining_s: float = None       # until release / escalation; None when escalated or inactive
    elapsed_s: float = 0.
    reason: str = ''
    warn: bool = False              # caller should log a WARN now (throttled)
    event: str = ''                 # 'started' | 'released' | 'escalated' | 'cancelled' | ''
    operator_required: bool = False  # hold escalated: only the operator or a fresh observation ends it


class SrmHoldPolicy:
    def __init__(self, config=SrmHoldConfig()):
        self.c = config
        self.last_known = UNKNOWN
        self.last_detail = dict(reason='no SRM seen')
        self.last_encounter = None
        self.passed_since = None        # observation time of the first of the consecutive PASSED samples
        self.passed_last = None         # observation time of the latest of them
        self.since = None
        self.case = ''
        self.released = False
        self.escalated = False
        self.passage_basis = None
        self.last_warn = None
        self.status = HoldStatus()

    def observe(self, label, detail, now=None, encounter=None):
        """Record the classification of a fresh SRM track. ``now`` (any clock
        that only moves forward) times the passage confirmation; ``encounter``
        identifies the yield it belongs to. A call without ``now`` keeps the
        pre-2026-12-10 behaviour (one PASSED sample counts)."""
        if encounter != self.last_encounter:
            self.passed_since = self.passed_last = None
        if label == PASSED:
            if self.passed_since is None or (now is not None and self.passed_last is not None
                                             and now < self.passed_last):
                self.passed_since = now
            self.passed_last = now
        else:
            self.passed_since = self.passed_last = None
        self.last_known, self.last_detail, self.last_encounter = label, dict(detail), encounter

    def passage_confirmed(self, encounter=None):
        """Last-known state is a confirmed passage of this encounter."""
        if self.last_known != PASSED or encounter != self.last_encounter:
            return False
        if self.passed_since is None or self.passed_last is None:
            return self.passed_since is None and self.passed_last is None  # untimed (legacy) observation
        return self.passed_last-self.passed_since >= self.c.passage_confirmation_s

    def reset(self):
        self.since = None
        self.case = ''
        self.released = False
        self.escalated = False
        self.passage_basis = None
        self.last_warn = None

    def step(self, now, yield_active, srm_fresh, encounter=None):
        """``now`` is a monotonic time in seconds; ``encounter`` the active yield."""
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
            if self.passage_confirmed(encounter):
                self.case = 'passed_grace'
                self.passage_basis = 'confirmed_passage'
            else:
                self.case = 'max_hold' if self.c.max_hold_s > 0 else 'indefinite'
                self.passage_basis = ('passage_of_another_encounter' if self.last_known == PASSED
                                      and encounter != self.last_encounter else
                                      'passage_not_confirmed' if self.last_known == PASSED else
                                      'no_passage_evidence')
            event = 'started'
        elapsed = max(0., now-self.since)
        remaining = None
        if self.case == 'passed_grace':
            limit = self.c.passed_release_grace_s
            if elapsed >= limit and not self.released:
                self.released = True
                event = 'released'
            remaining = max(0., limit-elapsed)
        else:
            limit = self.c.max_hold_s if self.case == 'max_hold' else 0.
            if elapsed >= limit and not self.escalated:
                self.escalated = True
                event = event or 'escalated'
            if not self.escalated:
                remaining = max(0., limit-elapsed)
        warn = False
        if self.case != 'passed_grace':
            if self.last_warn is None or now-self.last_warn >= self.c.warn_period_s:
                warn, self.last_warn = True, now
        known = self.last_detail.get('reason', '')
        if self.case == 'passed_grace':
            reason = (f'SRM timeout after a confirmed passage, ambulance moving away ({known}); '
                      + ('grace elapsed, releasing the yield' if self.released else
                         f'releasing after {self.c.passed_release_grace_s:g} s grace'))
        elif not self.escalated:
            reason = (f'SRM timeout without confirmed passage, last known ambulance state {self.last_known} '
                      f'({known}); protective hold, operator release required after {self.c.max_hold_s:g} s')
        else:
            reason = (f'SRM timeout without confirmed passage, last known ambulance state {self.last_known} '
                      f'({known}); '+('maximum hold elapsed; ' if self.case == 'max_hold' else '')
                      + 'protective hold retained: operator release (~/release_yield) or a fresh '
                      'observation required; communication loss is not passage')
        self.status = HoldStatus(active=True, case=self.case, release=self.released, remaining_s=remaining,
                                 elapsed_s=elapsed, reason=reason, warn=warn, event=event,
                                 operator_required=self.escalated)
        return self.status

    def as_dict(self):
        s = self.status
        return dict(active=s.active, case=s.case or None, release_granted=s.release,
                    operator_required=s.operator_required,
                    remaining_s=None if s.remaining_s is None else round(s.remaining_s, 2),
                    elapsed_s=round(s.elapsed_s, 2), reason=s.reason,
                    passage_basis=self.passage_basis if s.active else None,
                    last_known_ambulance=self.last_known, last_known_detail=self.last_detail,
                    last_known_encounter=self.last_encounter,
                    passed_release_grace_s=self.c.passed_release_grace_s, max_hold_s=self.c.max_hold_s,
                    passage_confirmation_s=self.c.passage_confirmation_s)
