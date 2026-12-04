"""Source selection and fusion of one station's BSM and SRM observations (pure).

Per station and source: an ``ev_time.StationClock`` (each source has its own clock,
sequence counter and latency) and an ``EmergencyTracker`` fed only by that source.
``FusedTracker`` is the station's tracker as seen by the rest of the node: it
delegates to the *active* source's tracker.

Selection (``StationInputs.select``):

- the primary source (``input.primary``) is active while it is fresh (last accepted
  message at most ``fallback_after_s`` ago); when it returns after a drop the warm
  secondary stays active until the primary's new track is warm too (at least 4
  samples over 0.5 s, i.e. a velocity estimate is possible). During a joint
  acquisition the primary stays active (no flapping);
- otherwise the other source, if fresh;
- otherwise unchanged (the track then times out as before).

``fallback_after_s`` (0.5 s) is below the tracker timeout (``srm_timeout_s``, 1 s),
so a primary drop hands over to the warm secondary track before the primary track
times out: no gap in the station's track. A switch keeps the track generation (the
same vehicle; settle state and hints survive); a reset of the active source's track
(SRM gap, GNSS jump) starts a new generation, as before.

Matching is by station id (BSM TemporaryID = SRM requestor stationID). When both
sources are fresh their positions are compared at the same sample time (the other
source's last position, moved along its velocity); more than
``position_conflict_m`` apart sets ``position_conflict`` (status flag and event).
Kinematics stay with the active source.

SRM intent (inBound/outBound lanes, intersection) is attached to the station as
data only; no logic uses it yet (future: crossing / turn prediction).
"""
from dataclasses import dataclass, replace
import math

from .emergency_tracker import EmergencyTracker, _GENERATIONS
from .ev_input import DERIVED, MEASURED, MISSING, SOURCES
from .ev_time import StationClock

WARM_SAMPLES, WARM_SPAN_S = 4, .5


@dataclass(frozen=True)
class InputConfig:
    primary: str = 'bsm'
    bsm_enabled: bool = True
    srm_enabled: bool = True
    fallback_after_s: float = .5
    position_conflict_m: float = 10.

    def __post_init__(self):
        if self.primary not in SOURCES:
            raise ValueError(f'input.primary must be one of {SOURCES}')
        if not (self.bsm_enabled or self.srm_enabled):
            raise ValueError('at least one of input.bsm.enabled / input.srm.enabled is required')
        if not self.enabled(self.primary):
            raise ValueError(f'input.primary {self.primary} is disabled')
        for name in ('fallback_after_s', 'position_conflict_m'):
            value = getattr(self, name)
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(f'input.{name} must be finite and positive')

    def enabled(self, source):
        return self.bsm_enabled if source == 'bsm' else self.srm_enabled

    @property
    def secondary(self):
        return 'srm' if self.primary == 'bsm' else 'bsm'


class SourceTrack:
    def __init__(self, timeout, time_config, shared_monitor):
        self.tracker = EmergencyTracker(timeout=timeout)
        self.clock = StationClock(time_config, shared_monitor)
        self.last_receipt = -math.inf       # monotonic
        self.last_obs = None
        self.verdict = None
        self.latency = 0.

    def fresh(self, mono, limit):
        return mono-self.last_receipt <= limit

    def warm(self):
        s = self.tracker.samples
        return len(s) >= WARM_SAMPLES and s[-1][0]-s[0][0] >= WARM_SPAN_S-1e-6


class FusedTracker:
    """The station's tracker: delegates to the active source; stable generation
    across source switches."""

    def __init__(self, trackers, active):
        self.trackers = trackers
        self.active = active
        self.generation = next(_GENERATIONS)
        self._inner = (active, trackers[active].generation)
        self.switches = 0
        self._started = None        # first sample time of this (fused) generation
        self._count_floor = 0       # samples seen by the previously active source(s)

    def _cur(self):
        return self.trackers[self.active]

    def select(self, name):
        if name == self.active:
            return
        self._started = self.started
        self._count_floor = self.count
        self.active = name
        self._inner = (name, self.trackers[name].generation)
        self.switches += 1

    def _sync(self):
        cur = self._cur()
        if (self.active, cur.generation) != self._inner:
            self._new_generation()

    def _new_generation(self):
        self.generation = next(_GENERATIONS)
        self._inner = (self.active, self._cur().generation)
        self._started, self._count_floor = None, 0

    def estimate(self, now, max_extrapolation_s=0., latency_s=0.):
        self._sync()
        track = self._cur().estimate(now, max_extrapolation_s, latency_s)
        return None if track is None else replace(track, generation=self.generation)

    def reset(self, reason):
        for tracker in self.trackers.values():
            tracker.reset(reason)
        self._new_generation()

    def diagnostics(self):
        return dict(self._cur().diagnostics(), source=self.active, source_switches=self.switches)

    # Read-only views of the active tracker (node, settle check, safety diagnostics).
    @property
    def samples(self):
        return self._cur().samples

    @property
    def started(self):
        """Track age reference for the settle check: kept across a source switch (the
        same vehicle), from the active tracker otherwise."""
        self._sync()
        cur = self._cur().started
        if self._started is None:
            return cur
        return self._started if cur is None else min(self._started, cur)

    @property
    def count(self):
        self._sync()
        return max(self._count_floor, self._cur().count)

    @property
    def reason(self):
        return self._cur().reason

    @property
    def last_reset_reason(self):
        return self._cur().last_reset_reason

    @property
    def residual(self):
        return self._cur().residual

    @property
    def duplicate_timestamps(self):
        return self._cur().duplicate_timestamps


class StationInputs:
    """Both sources of one station."""

    def __init__(self, config, timeout, time_config, shared_monitor):
        self.c = config
        self.sources = {s: SourceTrack(timeout, time_config, shared_monitor) for s in SOURCES}
        self.tracker = FusedTracker({s: v.tracker for s, v in self.sources.items()}, config.primary)
        self.intent = None                  # latest SRM intent (data only)
        self.intent_time = None
        self.conflict = dict(active=False, distance_m=None, count=0, last_utc=None)

    @property
    def active(self):
        return self.tracker.active

    @property
    def active_source(self):
        return self.sources[self.tracker.active]

    def select(self, mono):
        c = self.c
        p, s = self.sources[c.primary], self.sources[c.secondary]
        lim = c.fallback_after_s
        # A cold primary keeps a warm secondary only while that secondary is active
        # (primary back after a drop); during a joint acquisition the primary stays.
        if p.fresh(mono, lim) and (p.warm() or self.active == c.primary
                                   or not (s.fresh(mono, lim) and s.warm())):
            self.tracker.select(c.primary)
        elif s.fresh(mono, lim):
            self.tracker.select(c.secondary)

    def check_conflict(self, source, t, x, y, mono, utc):
        """Compare a new sample of ``source`` with the other fresh source."""
        other = self.sources['srm' if source == 'bsm' else 'bsm']
        if not other.fresh(mono, self.c.fallback_after_s) or not other.tracker.samples:
            return None
        tb = other.tracker.samples[-1][0]
        if abs(t-tb) > self.c.fallback_after_s:
            return None
        est = other.tracker.estimate(tb)
        if est is None:
            return None
        dt = t-tb
        ox, oy = (est.x+est.vx*dt, est.y+est.vy*dt) if est.reliable else (est.x, est.y)
        d = math.hypot(x-ox, y-oy)
        was = self.conflict['active']
        self.conflict.update(active=d > self.c.position_conflict_m, distance_m=round(d, 2))
        if self.conflict['active']:
            self.conflict['count'] += 1
            self.conflict['last_utc'] = round(utc, 3)
        return 'onset' if self.conflict['active'] and not was else None

    # ------------------------------------------------------------- status
    def fields(self, mono, velocity_source=None):
        """Per-field provenance: which source supplied it and its quality."""
        act = self.active_source
        obs = act.last_obs
        out = {}
        if obs is not None:
            out['position'] = dict(source=self.active, quality=MEASURED)
            for name in ('heading', 'speed'):
                out[name] = dict(source=self.active, quality=obs.q(name))
            if velocity_source:
                out['speed']['estimator'] = velocity_source
                out['heading']['estimator'] = velocity_source
            timed = act.verdict is not None and act.verdict.mode != 'receipt'
            out['time'] = dict(source=self.active, quality=MEASURED if timed else DERIVED,
                               mode=act.verdict.mode if act.verdict else None)
            out['elevation'] = dict(source=self.active, quality=obs.q('elevation'))
        for name, attr in (('lightbar', 'lightbar_active'), ('siren', 'siren_active'),
                           ('response_type', 'response_type')):
            best = None
            for src in SOURCES:
                o = self.sources[src].last_obs
                if o is not None and o.q(name) == MEASURED and (
                        best is None or self.sources[src].last_receipt > self.sources[best].last_receipt):
                    best = src
            if best is None:
                out[name] = dict(source=None, quality=MISSING, value=None)
            else:
                st = self.sources[best]
                out[name] = dict(source=best, quality=MEASURED, value=getattr(st.last_obs, attr),
                                 age_s=round(mono-st.last_receipt, 2))
        out['intent'] = (dict(source='srm', quality=MEASURED, used=False) if self.intent is not None
                         else dict(source=None, quality=MISSING, used=False))
        return out

    @staticmethod
    def _clock_brief(st):
        if st.last_obs is None and not st.clock.rejected:
            return None
        full = st.clock.status()
        return {k: full[k] for k in ('mode', 'flags', 'age_s', 'offset_min_s', 'accepted', 'rejected',
                                     'last_reject', 'reject_counts')}

    def status(self, mono, velocity_source=None):
        def r(v):
            return round(v, 2) if isinstance(v, (int, float)) and math.isfinite(v) else None
        sources = {}
        for name, st in self.sources.items():
            sources[name] = dict(enabled=self.c.enabled(name), age_s=r(mono-st.last_receipt),
                                 fresh=st.fresh(mono, self.c.fallback_after_s), warm=st.warm(),
                                 quality=dict(st.last_obs.quality) if st.last_obs else None,
                                 flags=list(st.last_obs.flags) if st.last_obs else [],
                                 time=self._clock_brief(st))
        return dict(primary=self.c.primary, active=self.active, switches=self.tracker.switches,
                    fields=self.fields(mono, velocity_source), sources=sources,
                    position_conflict=dict(self.conflict), intent=self.intent)
