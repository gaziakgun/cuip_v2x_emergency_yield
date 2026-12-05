"""Re-trigger suppression after a completed yield or an operator release.

After a yield for a station completes (in-lane resume or native COMPLETED) or
the operator releases it (~/release_yield), the same station must not start a
new yield until either:

- it has been seen AHEAD of the ego (positive longitudinal offset along the ego
  heading) and beyond the release radius, i.e. it has passed and moved away; or
- no SRM from it has been received for ``srm_silence_s`` seconds.

A slow ambulance that the ego catches up with from behind, or one that lingers
inside the release radius, therefore cannot cause a second yield for the same
encounter. Another station id is never suppressed. Pure logic: the node feeds
monotonic receipt times and the ego-relative ambulance position.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class RetriggerConfig:
    srm_silence_s: float = 10.
    release_radius_m: float = 150.

    def __post_init__(self):
        for name in ('srm_silence_s', 'release_radius_m'):
            value = getattr(self, name)
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(f'retrigger {name} must be finite and positive')


class RetriggerSuppression:
    def __init__(self, config=RetriggerConfig()):
        self.c = config
        self.station_id = None
        self.cause = None
        self.armed_at = None
        self.cleared_reason = None

    @property
    def active(self):
        return self.station_id is not None

    def arm(self, station_id, cause, now):
        """Start suppressing ``station_id`` ('completed' or 'manual_release')."""
        self.station_id, self.cause, self.armed_at = station_id, cause, now
        self.cleared_reason = None

    def clear(self, reason):
        self.station_id = self.cause = self.armed_at = None
        self.cleared_reason = reason

    def step(self, now, station_id, last_srm, longitudinal=None, distance=None):
        """Update and return True when ``station_id`` is suppressed this tick.

        ``now``/``last_srm`` are monotonic seconds (``last_srm`` = last SRM
        receipt from that station; nan/None when none). ``longitudinal`` and
        ``distance`` are the ego-relative position when fresh, else None."""
        if self.station_id is None or station_id != self.station_id:
            return False
        if last_srm is None or not math.isfinite(last_srm) or now-last_srm >= self.c.srm_silence_s:
            self.clear(f'no SRM from station {station_id} for {self.c.srm_silence_s:g} s')
            return False
        if (longitudinal is not None and distance is not None and math.isfinite(longitudinal)
                and math.isfinite(distance) and longitudinal > 0 and distance > self.c.release_radius_m):
            self.clear(f'station {station_id} seen ahead of the ego beyond the release radius')
            return False
        return True

    def status(self, now):
        return dict(active=self.active, station_id=self.station_id, cause=self.cause,
                    age_s=None if self.armed_at is None else round(now-self.armed_at, 2),
                    srm_silence_s=self.c.srm_silence_s, release_radius_m=self.c.release_radius_m,
                    last_cleared_reason=self.cleared_reason)
