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

Identity (``ev_coordinator``): primarily the sender's stable id (BSM TemporaryID =
SRM requestor stationID; the OBU must keep a stable temporary id for emergency
vehicles, or provide a mapping). Fallback, always active: an unknown id (a BSM id
rotation, or an SRM whose stationID differs from the BSM id) joins an existing
track when it is within ``assoc_gate_m`` of that track's predicted position with a
consistent heading (``assoc_heading_tol_deg``) and speed (``assoc_speed_tol_mps``);
a rotation is confirmed once the old id has been silent ``assoc_confirm_s``, jointly
for all unknown ids, on the mean distance of all buffered samples from each track's
smoothed same-source prediction (``EmergencyTracker.predict``). The track keeps its identity and settle state (no reset, re-settle or re-trigger). Each
source records how it is linked (``link`` 'id' or 'position') and the ids seen.

Adaptive gate: a valid BSM ``coreData.accuracy`` (one standard deviation; the
semi-major axis, the worst direction) sets the gate to ``clamp(assoc_gate_k * sigma,
assoc_gate_min_m, assoc_gate_max_m)`` (the larger of the track's and the new
observation's accuracy); and the BSM tracker's GNSS noise
tolerance (jump check, velocity residual) to ``max(1 m, tracker_noise_k * sigma)``.
Without an accuracy (absent or "unavailable") the fixed defaults apply. The gate in use
is in the status per track.

Coasting: a source tracker (``coast_max_s``) does not reset on a position outlier; it
coasts on its prediction until a consistent sample resumes it or ``coast_max_s`` has
passed (then it resets and the sample starts the new track). Status ``coasting``.

Conflict: when both sources are fresh their smoothed positions (``predict``: window
mean moved along the velocity; the raw sample until a source has two samples) are
compared at the same time; more than the per-track threshold
``max(position_conflict_m, gate + conflict_margin_m)`` apart for ``conflict_persist_s``
is a source conflict:

- ids not guaranteed identical (a position-linked source): the coordinator splits it
  into its own track (also when the ids stop being identical while the conflict lasts).
  A split track without a BSM keeps triggering, marked "unconfirmed: SRM-only after
  split" (two vehicles cannot be told from one faulty source). Split tracks that are
  consistent again (gate, heading, speed) for ``remerge_persist_s`` merge back into the
  older one: its identity, classifier, settle and trigger state are kept;
- ids identical: the track stays on the active source but is UNRELIABLE: the
  trigger uses whichever position is more threatening, and an active yield is never
  released while it lasts ("source conflict" in the status and the planning factor).

An SRM whose J2735 ``requestor.position`` and wrapper ``lat``/``lon`` are more than
``srm_mismatch_m`` apart also marks the track unreliable.

Kinematics: measured BSM speed/heading take priority (J2735 unavailable codes are
missing). The derived values (from positions) are a consistency check: more than
``kin_speed_tol_mps`` / ``kin_heading_tol_deg`` apart for ``kin_persist_s`` flags
``kinematics_inconsistent``: the class then follows the position-derived motion and the
trigger also evaluates the measured kinematics (the more conservative, i.e. higher
closing speed, wins). No heading is derived below
``classify.min_speed_for_heading_mps``. An SRM without kinematics keeps the derived
values.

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
    conflict_persist_s: float = 1.      # conflict longer than this: split / unreliable
    srm_mismatch_m: float = 5.          # SRM J2735 position vs wrapper lat/lon
    assoc_gate_m: float = 5.            # unknown id joins a track within this of its prediction
    assoc_heading_tol_deg: float = 30.
    assoc_speed_tol_mps: float = 3.
    assoc_confirm_s: float = .3         # a live same-source id must fall silent this long
    kin_speed_tol_mps: float = 3.       # measured vs derived speed
    kin_heading_tol_deg: float = 30.    # measured vs derived heading
    kin_persist_s: float = 1.
    # Adaptive gate: a valid BSM coreData.accuracy (1 sigma, semi-major axis) scales
    # the gate: clamp(k * accuracy, min, max); without it assoc_gate_m. The conflict
    # threshold grows with it too (never below position_conflict_m).
    assoc_gate_k: float = 4.
    assoc_gate_min_m: float = 2.
    assoc_gate_max_m: float = 10.
    # Effective conflict threshold per track: max(position_conflict_m, gate +
    # conflict_margin_m): never blind as the gate grows, the gate always below it.
    conflict_margin_m: float = 3.
    # The BSM tracker's GNSS noise tolerance (jump check, velocity residual) is
    # max(tracker default 1 m, tracker_noise_k * sigma) with a valid BSM accuracy.
    tracker_noise_k: float = 2.
    # An outlier (position jump) does not reset a source track: it coasts on its
    # prediction this long ("coasting"); consistent samples resume it, else a reset.
    coast_max_s: float = .5
    # Split tracks consistent again (gate, heading, speed) this long: merged back.
    remerge_persist_s: float = 2.
    # Two tracks within this radius whose ids change within this window: WARN.
    rotation_sync_window_s: float = .2
    rotation_sync_radius_m: float = 30.

    def __post_init__(self):
        if self.primary not in SOURCES:
            raise ValueError(f'input.primary must be one of {SOURCES}')
        if not (self.bsm_enabled or self.srm_enabled):
            raise ValueError('at least one of input.bsm.enabled / input.srm.enabled is required')
        if not self.enabled(self.primary):
            raise ValueError(f'input.primary {self.primary} is disabled')
        for name in ('fallback_after_s', 'position_conflict_m', 'conflict_persist_s', 'srm_mismatch_m',
                     'assoc_gate_m', 'assoc_heading_tol_deg', 'assoc_speed_tol_mps', 'assoc_confirm_s',
                     'kin_speed_tol_mps', 'kin_heading_tol_deg', 'kin_persist_s', 'assoc_gate_k',
                     'assoc_gate_min_m', 'assoc_gate_max_m', 'conflict_margin_m',
                     'tracker_noise_k', 'coast_max_s', 'remerge_persist_s', 'rotation_sync_window_s', 'rotation_sync_radius_m'):
            value = getattr(self, name)
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(f'input.{name} must be finite and positive')
        if self.assoc_gate_min_m > self.assoc_gate_max_m:
            raise ValueError('input.assoc_gate_min_m must not exceed input.assoc_gate_max_m')

    def enabled(self, source):
        return self.bsm_enabled if source == 'bsm' else self.srm_enabled

    @property
    def secondary(self):
        return 'srm' if self.primary == 'bsm' else 'bsm'


class SourceTrack:
    def __init__(self, timeout, time_config, shared_monitor, coast_max_s=0.):
        self.tracker = EmergencyTracker(timeout=timeout, coast_max_s=coast_max_s)
        self.base_noise = self.tracker.noise
        self.clock = StationClock(time_config, shared_monitor)
        self.last_receipt = -math.inf       # monotonic
        self.last_obs = None
        self.verdict = None
        self.latency = 0.
        self.station_id = None              # current id of this source for the station
        self.link = None                    # 'id' (matched by id) | 'position' (associated)
        self.ids_seen = set()
        # SRM wrapper lat/lon track while the J2735 requestor position is the one used.
        self.alt_tracker = EmergencyTracker(timeout=timeout, coast_max_s=coast_max_s)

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

    def predict(self, now, max_ahead_s=1.):
        return self._cur().predict(now, max_ahead_s)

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


class PersistentFlag:
    """A condition that becomes active after ``persist_s`` and clears after it has been
    absent for ``persist_s`` (no flapping)."""

    def __init__(self, persist_s):
        self.persist_s = persist_s
        self.active = False
        self.since = None           # condition present since
        self.absent_since = None
        self.value = None
        self.count = 0
        self.last_utc = None

    def update(self, present, t, value=None):
        """Returns 'onset' | 'cleared' | None."""
        self.value = value
        if present:
            self.count += 1
            self.last_utc = round(t, 3)
            self.absent_since = None
            if self.since is None:
                self.since = t
            if not self.active and t-self.since >= self.persist_s:
                self.active = True
                return 'onset'
            return None
        self.since = None
        if self.active:
            if self.absent_since is None:
                self.absent_since = t
            if t-self.absent_since >= self.persist_s:
                self.active = False
                self.absent_since = None
                return 'cleared'
        return None

    def status(self):
        return dict(active=self.active, value=self.value, count=self.count, last_utc=self.last_utc,
                    pending_s=None if self.since is None or self.active else round(self.last_utc-self.since, 2)
                    if self.last_utc is not None else None)


class StationInputs:
    """Both sources of one station, their ids, the BSM/SRM conflict, the SRM
    position cross-check and the measured/derived kinematics check."""

    def __init__(self, config, timeout, time_config, shared_monitor):
        self.c = config
        self.timeout, self.time_config, self.shared_monitor = timeout, time_config, shared_monitor
        self.sources = {s: SourceTrack(timeout, time_config, shared_monitor, config.coast_max_s) for s in SOURCES}
        self.tracker = FusedTracker({s: v.tracker for s, v in self.sources.items()}, config.primary)
        self.intent = None                  # latest SRM intent (data only)
        self.intent_time = None
        # BSM vs SRM positions (decision 3) and J2735 vs wrapper SRM position (decision 6).
        self.conflict = PersistentFlag(config.conflict_persist_s)
        self.mismatch = PersistentFlag(config.conflict_persist_s)
        # Measured vs position-derived speed / heading (decision 4).
        self.kinematics = PersistentFlag(config.kin_persist_s)

    # -------------------------------------------------------------- ids
    def ids(self):
        return {s: v.station_id for s, v in self.sources.items() if v.station_id is not None}

    def ids_identical(self):
        """Both sources present, joined by the same id (not by position)."""
        b, s = self.sources['bsm'], self.sources['srm']
        return (b.station_id is not None and b.station_id == s.station_id
                and b.link == 'id' and s.link == 'id')

    def detach(self, source):
        """Drop ``source`` from this station (split): a fresh source in its place."""
        fresh = SourceTrack(self.timeout, self.time_config, self.shared_monitor, self.c.coast_max_s)
        self.sources[source] = fresh
        self.tracker.trackers[source] = fresh.tracker
        if self.tracker.active == source:
            self.tracker._inner = (source, fresh.tracker.generation)
        self.conflict = PersistentFlag(self.c.conflict_persist_s)

    def attach(self, source, slot):
        """Take over another station's ``source`` (re-merge after a split)."""
        self.sources[source] = slot
        self.tracker.trackers[source] = slot.tracker
        if self.tracker.active == source:
            self.tracker._inner = (source, slot.tracker.generation)
        self.conflict = PersistentFlag(self.c.conflict_persist_s)

    # ------------------------------------------------------- accuracy
    def accuracy(self):
        """The latest BSM coreData.accuracy of this station (dict) or None."""
        obs = self.sources['bsm'].last_obs
        return getattr(obs, 'accuracy', None) if obs is not None else None

    def gate(self, obs_accuracy=None):
        """(association gate m, basis): clamp(assoc_gate_k * sigma, min, max) with sigma
        the larger semi-major axis of this station's and the observation's BSM accuracy;
        assoc_gate_m when neither is available."""
        c = self.c
        sig = [a['semi_major_m'] for a in (self.accuracy(), obs_accuracy) if a]
        if not sig:
            return c.assoc_gate_m, 'default'
        return min(c.assoc_gate_max_m, max(c.assoc_gate_min_m, c.assoc_gate_k*max(sig))), 'bsm accuracy'

    def tracker_noise(self, source, obs_accuracy):
        """GNSS noise tolerance for ``source``'s tracker: max(1 m, tracker_noise_k * sigma)
        with sigma from the BSM accuracy: the message's own for a BSM; for the SRM (no
        accuracy field) the track's latest BSM accuracy (the same vehicle's GNSS)."""
        base = self.sources[source].base_noise
        acc = obs_accuracy if source == 'bsm' else self.accuracy()
        if not acc:
            return base
        return max(base, self.c.tracker_noise_k*acc['semi_major_m'])

    def conflict_threshold(self):
        """Effective BSM/SRM conflict distance of this track: max(position_conflict_m,
        current gate + conflict_margin_m). It grows only with the gate (at most
        assoc_gate_max_m + margin), so a real conflict is never hidden and the gate is
        always below it."""
        return max(self.c.position_conflict_m, self.gate()[0]+self.c.conflict_margin_m)

    # ------------------------------------------------------- reliability
    @property
    def unreliable(self):
        """None, or the reason the track is unreliable (sticky while it lasts)."""
        if self.conflict.active and self.ids_identical():
            return 'source conflict (BSM/SRM positions disagree)'
        if self.mismatch.active:
            return 'source conflict (SRM J2735 position vs lat/lon)'
        return None

    def coasting(self):
        """Sources whose track is coasting over a rejected outlier."""
        return [n for n, v in self.sources.items() if v.station_id is not None and v.tracker.coasting]

    def flags(self):
        return ((['source conflict'] if self.unreliable else [])
                + [f'coasting ({n})' for n in self.coasting()]
                + (['kinematics inconsistent'] if self.kinematics.active else []))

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
        """Compare a new sample of ``source`` with the other fresh source (same time).
        Returns 'onset' | 'cleared' | None."""
        other = self.sources['srm' if source == 'bsm' else 'bsm']
        if not other.fresh(mono, self.c.fallback_after_s) or not other.tracker.samples:
            return None
        tb = other.tracker.samples[-1][0]
        if abs(t-tb) > self.c.fallback_after_s:
            return None
        # Smoothed positions of both sources at t (window mean moved along the velocity):
        # single-sample GNSS noise must not interrupt a real conflict (sigma 2 m: raw
        # samples flicker around the threshold) nor fake one.
        lim = self.c.fallback_after_s
        mine = self.sources[source].tracker.predict(t, lim)
        theirs = other.tracker.predict(t, lim)
        if theirs is None:
            est = other.tracker.estimate(tb)
            if est is None:
                return None
            dt = t-tb
            theirs = (est.x+est.vx*dt, est.y+est.vy*dt) if est.reliable else (est.x, est.y)
        mx, my = (mine[0], mine[1]) if mine is not None else (x, y)
        d = math.hypot(mx-theirs[0], my-theirs[1])
        return self.conflict.update(d > self.conflict_threshold(), utc, round(d, 2))

    def check_mismatch(self, x, y, alt_xy, utc):
        """SRM J2735 requestor position (x, y) vs the wrapper lat/lon ``alt_xy``."""
        if alt_xy is None:
            return self.mismatch.update(False, utc, None) if self.mismatch.active else None
        d = math.hypot(x-alt_xy[0], y-alt_xy[1])
        return self.mismatch.update(d > self.c.srm_mismatch_m, utc, round(d, 2))

    def check_kinematics(self, track, now, min_speed):
        """Measured vs regression speed / heading. Returns 'onset' | 'cleared' | None."""
        if track is None or not track.reliable or (track.measured_speed is None and track.measured_yaw is None):
            return self.kinematics.update(False, now, None) if self.kinematics.active else None
        dv = abs(track.measured_speed-track.speed) if track.measured_speed is not None else 0.
        dh = 0.
        if track.measured_yaw is not None and track.speed >= min_speed:
            dh = abs(math.degrees(math.remainder(track.measured_yaw-math.atan2(track.vy, track.vx), 2*math.pi)))
        bad = dv > self.c.kin_speed_tol_mps or dh > self.c.kin_heading_tol_deg
        return self.kinematics.update(bad, now, dict(speed_diff_mps=round(dv, 2), heading_diff_deg=round(dh, 1)))

    # ------------------------------------------------------------- status
    def fields(self, mono, velocity_source=None):
        """Per-field provenance: which source supplied it and its quality."""
        act = self.active_source
        obs = act.last_obs
        out = {}
        if obs is not None:
            out['position'] = dict(source=self.active, quality=MEASURED,
                                   field=obs.position_field if obs.source == 'srm' else 'coreData')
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
            sources[name] = dict(enabled=self.c.enabled(name), station_id=st.station_id, link=st.link,
                                 ids_seen=sorted(st.ids_seen), age_s=r(mono-st.last_receipt),
                                 fresh=st.fresh(mono, self.c.fallback_after_s), warm=st.warm(),
                                 coasting=st.tracker.coasting, coasts=st.tracker.coasts,
                                 quality=dict(st.last_obs.quality) if st.last_obs else None,
                                 flags=list(st.last_obs.flags) if st.last_obs else [],
                                 time=self._clock_brief(st))
        gate, basis = self.gate()
        return dict(primary=self.c.primary, active=self.active, switches=self.tracker.switches,
                    assoc_gate_m=round(gate, 2), gate_basis=basis, bsm_accuracy=self.accuracy(),
                    bsm_tracker_noise_m=round(self.sources['bsm'].tracker.noise, 2),
                    position_conflict_m=round(self.conflict_threshold(), 2),
                    ids=self.ids(), ids_identical=self.ids_identical(), unreliable=self.unreliable,
                    fields=self.fields(mono, velocity_source), sources=sources,
                    position_conflict=self.conflict.status(), srm_position_mismatch=self.mismatch.status(),
                    kinematics_check=self.kinematics.status(), intent=self.intent)
