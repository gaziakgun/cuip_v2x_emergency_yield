"""Multi-vehicle emergency-vehicle coordination (no ROS imports; the node feeds it).

Input: ``EmergencyVehicleObservation`` only (ev_input.py; the BSM / SRM adapters
are the only code that reads raw messages). Per monitored station:
``input_fusion.StationInputs`` (per source an ``ev_time.StationClock`` for source
time, latency and skew, and an ``EmergencyTracker`` doing the velocity regression on
corrected sample times; the station tracker follows the selected source) and an
``EvClassifier``. Each tick ``step`` classifies every live track against the
``RouteCorridor``, evaluates its yield trigger and follow/hold limit, and
``response_arbiter.arbitrate`` returns the focus station and the response. With
``move_over.enabled`` the ``move_over.MoveOverPolicy`` plans the pass of a scene of
ON_SCENE vehicles ahead; its velocity limit joins the arbitrated one (minimum).

Without a corridor (no map/route yet, or the route left the map) the
coordinator reports ``available = False``; the node then keeps the distance
rule for every station (fail-safe: nothing is ignored).
"""
from collections import deque
from dataclasses import dataclass, replace
import math

from .ev_time import TimeConfig, LatencyMonitor
from .input_fusion import InputConfig, PersistentFlag, StationInputs
from .ev_classifier import (ClassifierConfig, EvClassifier, track_facts, crossing_facts, RESPONSE, _heading_from,
                            derived_only)
from .follow_policy import FollowBand, FollowConfig
from .move_over import EgoState, MoveOverConfig, MoveOverPolicy, member_from, scene_facts
from .response_arbiter import (Entry, TriggerConfig, arbitrate, crossing_stop, follow_for,
                               yield_trigger, rear_yield_candidate)

YIELD_STARTERS = ('BEHIND_APPROACHING', 'ONCOMING', 'WRONG_WAY', 'CROSSING')
ROTATION_WARN_HOLD_S = 10.      # the simultaneous-rotation warning stays in the status this long
UNCONFIRMED_SRM_ONLY = 'SRM-only after split'
POSITION_ALTS = {'srm position': 'SRM', 'bsm position': 'BSM', 'SRM lat/lon position': 'SRM lat/lon'}


def j2735_velocity(heading_deg, speed_mps):
    """Map-frame (ENU) velocity from J2735 heading (clockwise from north) and speed."""
    if heading_deg is None or speed_mps is None:
        return None
    yaw = math.radians(90.-heading_deg)
    return speed_mps*math.cos(yaw), speed_mps*math.sin(yaw)


@dataclass(frozen=True)
class SettleConfig:
    """A track may start a speed-dependent yield only once settled."""
    min_track_age_s: float = 1.
    min_track_samples: int = 5
    speed_std_max_mps: float = 1.5
    speed_spread_window_s: float = 1.

    def __post_init__(self):
        if type(self.min_track_samples) is not int or self.min_track_samples < 1:
            raise ValueError('min_track_samples must be a positive integer')
        for name in ('min_track_age_s', 'speed_std_max_mps', 'speed_spread_window_s'):
            value = getattr(self, name)
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
                raise ValueError(f'{name} must be finite and non-negative')


def settle_state(c, now, started, count, speeds):
    """(settled, detail) from the track age, sample count and the spread
    (population std) of the speed estimates over the last window."""
    age = None if started is None else now-started
    values = [v for t, v in speeds if now-t <= c.speed_spread_window_s]
    std = None
    if len(values) >= 3:
        mean = sum(values)/len(values)
        std = math.sqrt(sum((v-mean)**2 for v in values)/len(values))
    why = []
    if age is None or age < c.min_track_age_s:
        why.append('age')
    if count < c.min_track_samples:
        why.append('samples')
    if std is None or std > c.speed_std_max_mps:
        why.append('speed_spread')
    return not why, dict(settling=bool(why), waiting_for=why,
                         age_s=None if age is None else round(age, 2), samples=count,
                         speed_std_mps=None if std is None else round(std, 2))


@dataclass(frozen=True)
class CoordinatorConfig:
    max_tracks: int = 16
    srm_timeout_s: float = 1.
    max_extrapolation_s: float = 1.
    lost_forget_s: float = 10.
    crossing_period_s: float = .5
    # After a junction conflict the ambulance stays a conflict until it is this far
    # (lateral) from the route centreline: the predicted path no longer meets the
    # corridor once it is conflict_radius_m past the centreline, while its body is
    # still in the ego lane (sim 2026-12-03: limit dropped 16 m before the conflict).
    crossing_clear_m: float = 8.
    crossing_hold_max_s: float = 10.

    def __post_init__(self):
        if type(self.max_tracks) is not int or self.max_tracks < 1:
            raise ValueError('max_tracks must be a positive integer')
        for name in ('srm_timeout_s', 'max_extrapolation_s', 'lost_forget_s', 'crossing_period_s',
                     'crossing_clear_m', 'crossing_hold_max_s'):
            value = getattr(self, name)
            if not math.isfinite(value) or value < 0:
                raise ValueError(f'{name} must be finite and non-negative')


class Station:
    def __init__(self, sid, coordinator):
        c = coordinator
        self.id = sid
        self.inputs = StationInputs(c.input_config, c.c.srm_timeout_s, c.time_config, c.latency_all)
        self.tracker = self.inputs.tracker
        self.classifier = EvClassifier(c.cls_config, c.mo_config.enabled)
        self.follow_band = FollowBand(c.follow_config)
        self.last_receipt = -math.inf       # monotonic, any source
        self.last_obs = None                # latest accepted observation, any source
        self.s_hint = None
        self.first_classified = None
        self.late_detection = None          # dict when the first trigger evaluation already fired
        self.crossing = None
        self.crossing_time = -math.inf
        self.last_conflict = None           # (conflict_s, now) of the last found junction conflict
        self.entry = None
        self.generation = None
        self.last_class = None
        self.triggered = False              # time-trigger hysteresis
        self.speeds = deque()               # (now, speed estimate) for the settle check
        self.settle = dict(settling=True, waiting_for=['age', 'samples', 'speed_spread'])
        c._created_seq += 1
        self.created = c._created_seq           # creation order: the older identity survives a re-merge
        self.split_partners = set()         # keys of tracks split from / off this one
        self.source_values = {}             # per source: distance, tau, speed, heading (status)
        self.scene = None                   # move_over.scene_facts of a stopped track ahead (latest)
        self.scene_pos = None               # [sum x, sum y, n] while it stands (mean position)
        # Opened by an ambiguous id change: the predecessor's settle state and velocity
        # (dict(from, started, count, speed_mps, sigma_mps, basis)), None otherwise.
        self.inherited = None

    def present_sources(self, mono, limit):
        """Sources with an id that sent within ``limit`` s."""
        return {n for n, v in self.inputs.sources.items() if v.station_id is not None and v.fresh(mono, limit)}

    @property
    def unconfirmed(self):
        """'SRM-only after split' for a track that was split and has no BSM: it keeps
        triggering (two vehicles cannot be told from one faulty source), marked."""
        if self.split_partners and self.inputs.sources['bsm'].station_id is None and \
                self.inputs.sources['srm'].station_id is not None:
            return UNCONFIRMED_SRM_ONLY
        return None


class EvCoordinator:
    def __init__(self, config=CoordinatorConfig(), time_config=TimeConfig(), cls_config=ClassifierConfig(),
                 trigger_config=TriggerConfig(), follow_config=FollowConfig(), settle_config=SettleConfig(),
                 input_config=InputConfig(), move_over_config=MoveOverConfig()):
        self.c = config
        self.mo_config = move_over_config
        self.move_over = MoveOverPolicy(move_over_config)
        self.input_config = input_config
        self.settle_config = settle_config
        self.latency_all = LatencyMonitor(time_config.latency_window_s)   # survives forgotten stations
        self.time_config, self.cls_config = time_config, cls_config
        self.trigger_config, self.follow_config = trigger_config, follow_config
        self.rear_yield_enabled = False  # runtime simulator attestation, default off
        self.stations = {}
        self.corridor = None
        self.corridor_reason = 'awaiting map and route'
        self.ego_s = None
        self.ego_proj = None
        self.decision = None
        self.entries = []
        self.rejected = 0
        self.last_reject = ''
        self.rejected_by_source = {'bsm': 0, 'srm': 0}
        self.events = []        # class transitions for logging (drained by the node)
        # (source, message id) -> station key. A track keeps its key (= its first id)
        # when an id rotates; ids are associated by id first, then by position/motion.
        self.alias = {}
        self.pending = {}       # (source, id) -> dict(key, first_mono, buffer): association waiting
        self._key_seq = 0
        self._created_seq = 0
        self.renamed = {}       # merged-away key -> surviving key (re-merge after a split)
        self.remerge = {}       # (older key, younger key) -> PersistentFlag
        self.id_changes = []    # (mono the new id appeared, key, source, new id): rotation sync check
        self.rotation_warning = None    # dict(time, stations, text) of the last simultaneous rotation
        self.successors = {}    # key -> keys of tracks opened instead of joining it (ambiguity)
        self.warnings = []      # (time, text) for WARN logging (drained by the node)
        self.handovers = []     # yield handovers, newest last: dict(time, old, new, reason, tau_s)
        self.pruned = 0         # silent tracks removed because a successor took over
        self.cap_drops = 0      # tracks dropped at max_tracks
        self.clusters = []      # [sorted keys] of tracks within each other's gate (>= 2)
        self.ego_xy = None
        self.mo_events = []     # (time, text, 'info'|'warn') Move Over events, in order (drained by the node)
        self.lane_change_ready = False   # set by the node: preferred-lane service available

    # ------------------------------------------------------------- input
    def set_corridor(self, corridor, reason=''):
        self.corridor = corridor
        self.corridor_reason = reason or ('ok' if corridor else 'unavailable')
        self.ego_s = None
        for st in self.stations.values():
            st.s_hint = None

    def _reject(self, source, reason):
        self.rejected += 1
        self.rejected_by_source[source] = self.rejected_by_source.get(source, 0)+1
        self.last_reject = reason
        return False, reason

    # ------------------------------------------------------- association
    def _new_station(self, sid, protected=()):
        if len(self.stations) >= self.c.max_tracks:
            # Safety cap: WARN and drop the oldest silent track first (silent: nothing
            # received for coast_max_s), else the track that received least recently.
            evictable = [s for s in self.stations.values() if s.id not in protected]
            if not evictable:
                self.warnings.append((None, f'max_tracks {self.c.max_tracks} reached: no track may be '
                                            f'dropped, station {sid} not tracked'))
                return None
            newest = max(s.last_receipt for s in self.stations.values())
            silent = [s for s in evictable if newest-s.last_receipt > self.input_config.coast_max_s]
            oldest = min(silent or evictable, key=lambda s: (s.last_receipt, s.created))
            self.cap_drops += 1
            self.warnings.append((None, f'max_tracks {self.c.max_tracks} reached: dropped track {oldest.id} '
                                        + (f'(silent {newest-oldest.last_receipt:.1f} s)' if silent
                                           else '(no silent track; least recently received)')))
            self._forget(oldest.id)
        key = sid
        while key in self.stations or key in self.renamed:
            self._key_seq += 1
            key = 10**10+self._key_seq          # beyond any J2735 id
        st = self.stations[key] = Station(key, self)
        return st

    def _forget(self, key):
        self.stations.pop(key, None)
        for k in [k for k, v in self.alias.items() if v == key]:
            del self.alias[k]
        for st in self.stations.values():
            st.split_partners.discard(key)
        for pair in [p for p in self.remerge if key in p]:
            del self.remerge[pair]
        self.successors.pop(key, None)
        for v in self.successors.values():
            v.discard(key)

    def resolve(self, key):
        """The current key of a track that may have been merged into another."""
        seen = set()
        while key in self.renamed and key not in seen:
            seen.add(key)
            key = self.renamed[key]
        return key

    def _match(self, st, obs, x, y, ros_now):
        """Distance of (x, y) from ``st``'s predicted position when within the
        association gate (``StationInputs.gate``: from the BSM accuracy, else
        ``assoc_gate_m``) with a consistent heading / speed, else None. The prediction is
        the smoothed one (``predict``) of the same source when it has samples (an id
        rotation is that source's continuity: a BSM keeps its measured kinematics even
        after the fused track fell back to the SRM), else of the fused track."""
        c, min_speed = self.input_config, self.cls_config.min_speed_for_heading_mps
        pred = st.inputs.sources[obs.source].tracker.predict(ros_now, self.c.max_extrapolation_s)
        if pred is None:
            pred = st.tracker.predict(ros_now, self.c.max_extrapolation_s)
        if pred is None:
            est = st.tracker.estimate(ros_now, 1., 0.)      # a single sample: its position
            if est is None:
                return None
            pred = (est.x, est.y, None, None)
        px, py, vx, vy = pred
        d = math.hypot(px-x, py-y)
        if d > st.inputs.gate(getattr(obs, 'accuracy', None))[0]:
            return None
        if vx is None:
            return d
        spd = math.hypot(vx, vy)
        if obs.speed_mps is not None and abs(obs.speed_mps-spd) > c.assoc_speed_tol_mps:
            return None
        if obs.heading_deg is not None and spd >= min_speed:
            dh = math.degrees(abs(math.remainder(math.radians(90.-obs.heading_deg)-math.atan2(vy, vx), 2*math.pi)))
            if dh > c.assoc_heading_tol_deg:
                return None
        return d

    def _candidates(self, obs, x, y, ros_now):
        """Tracks whose predicted position is within ``assoc_gate_m`` of (x, y) with a
        consistent heading / speed, nearest first."""
        out = []
        for st in self.stations.values():
            if st.inputs.sources[obs.source].station_id == obs.station_id:
                continue
            d = self._match(st, obs, x, y, ros_now)
            if d is not None:
                out.append((d, st))
        return sorted(out, key=lambda a: a[0])

    def _bind(self, st, source, sid, link, ros_now, why='', mono=None):
        self.alias[(source, sid)] = st.id
        slot = st.inputs.sources[source]
        if slot.station_id == sid:
            return
        if slot.station_id is not None:
            if mono is not None:
                self.id_changes.append((mono, st.id, source, sid))
            slot.clock.new_sender()
            self.events.append((ros_now, st.id, f'{source} id {slot.station_id}', f'{source} id {sid}',
                                f'id change, {link} association{why}'))
        elif link == 'position':
            self.events.append((ros_now, st.id, f'{source} none', f'{source} id {sid}', f'position association{why}'))
        slot.station_id, slot.link = sid, link
        slot.ids_seen.add(sid)

    def _resolve_pending(self, mono, protected=()):
        """Decide the pending (unknown) ids once ``assoc_confirm_s`` has passed, jointly:
        each is scored against every track whose id of that source has been silent since
        the unknown id appeared, by the mean distance of ALL its buffered samples from the
        track's prediction (one noisy sample does not decide); pairs are assigned cheapest
        first, one id per track. An unassigned id is a new vehicle (or joins the track
        that has its id on the other source)."""
        confirm = self.input_config.assoc_confirm_s
        ready = [k for k, p in self.pending.items() if mono-p['first_mono'] >= confirm]
        if not ready:
            return
        pairs, ambiguous = [], {}
        for k in ready:
            p, (source, sid) = self.pending[k], k
            if self.alias.get(('srm' if source == 'bsm' else 'bsm', sid)) in self.stations:
                continue                 # the same id on the other source: identity, not ambiguous
            inside = []
            for st in self.stations.values():
                if st.inputs.sources[source].station_id == sid:
                    continue
                dists = [self._match(st, args[0], args[1], args[2], args[3]) for args in p['buffer']]
                ok = [d for d in dists if d is not None]
                if ok and 2*len(ok) >= len(dists):           # a majority of the samples match
                    inside.append(st)
                    if st.inputs.sources[source].last_receipt <= p['first_mono']:
                        pairs.append((sum(ok)/len(ok), k, st.id))      # its id of this source fell silent
            last = p['buffer'][-1]
            if len(inside) > 1:
                ambiguous[k] = (inside, f'{len(inside)} tracks inside the gate')
            elif inside and self._simultaneous(p['first_mono'], last[1], last[2], k):
                ambiguous[k] = (inside, 'another id change nearby at the same time')
        joined, used = {}, set()
        for cost, k, key in sorted(pairs, key=lambda a: a[0]):
            if k not in joined and k not in ambiguous and key not in used:
                joined[k] = (key, cost)
                used.add(key)
        for k in ready:
            p = self.pending.pop(k)
            source, sid = k
            ros_now = p['buffer'][0][3]
            same = self.alias.get(('srm' if source == 'bsm' else 'bsm', sid))
            if same in self.stations:
                st = self.stations[same]          # the same id on the other source: identity wins
                self._bind(st, source, sid, 'id', ros_now)
            elif k in ambiguous:
                inside, why = ambiguous[k]
                last = p['buffer'][-1]
                st = self._ambiguous_new(source, sid, inside, why, ros_now, p['first_mono'], protected,
                                         (last[1], last[2]))
                if st is None:
                    continue
            elif k in joined:
                key, cost = joined[k]
                st = self.stations[key]
                self._bind(st, source, sid, 'position', ros_now,
                           f' (old id silent {confirm:g} s, mean {cost:.1f} m over {len(p["buffer"])} samples)',
                           mono=p['first_mono'])
            else:
                # Not a rotation: the same id on the other source (resolved meanwhile)
                # identifies the vehicle; otherwise a new track.
                other = self.alias.get(('srm' if source == 'bsm' else 'bsm', sid))
                st = self.stations.get(other) if other is not None else None
                if st is None:
                    st = self._new_station(sid, protected)
                    if st is None:
                        continue
                self._bind(st, source, sid, 'id', ros_now)
            for args in p['buffer']:
                self._ingest_into(st, *args)

    def _simultaneous(self, mono, x, y, key):
        """Another id change (or another new id still pending) within
        ``rotation_sync_window_s`` of ``mono`` and ``rotation_sync_radius_m`` of (x, y)."""
        c = self.input_config
        for k, p in self.pending.items():
            if k[1] != key[1] and abs(p['first_mono']-mono) <= c.rotation_sync_window_s:
                b = p['buffer'][-1]
                if math.hypot(b[1]-x, b[2]-y) <= c.rotation_sync_radius_m:
                    return True
        for ch in self.id_changes:
            if abs(ch[0]-mono) <= c.rotation_sync_window_s and ch[3] != key[1]:
                st = self.stations.get(self.resolve(ch[1]))
                t = st.tracker.estimate(st.tracker.samples[-1][0]) if st is not None and st.tracker.samples else None
                if t is not None and math.hypot(t.x-x, t.y-y) <= c.rotation_sync_radius_m:
                    return True
        return False

    def _ambiguous_new(self, source, sid, inside, why, ros_now, mono, protected=(), xy=None):
        """Ambiguous association: a new track instead of joining (prefer a split over a
        wrong merge). The tracks it could belong to become its re-merge partners (merged
        back once the ambiguity has cleared) and predecessors for the yield handover.
        It inherits a predecessor's velocity (and its uncertainty) and settle state
        (``_inherit``)."""
        st = self._new_station(sid, protected)
        if st is None:
            return None
        self._bind(st, source, sid, 'id', ros_now)
        self._inherit(st, source, [o for o in inside if o.id != st.id], xy, ros_now)
        for other in inside:
            if other.id != st.id:
                st.split_partners.add(other.id)
                other.split_partners.add(st.id)
                self.successors.setdefault(other.id, set()).add(st.id)
        self.id_changes.append((mono, st.id, source, sid))
        self.events.append((ros_now, st.id, f'{source} id {sid}', 'ambiguous',
                            f'ambiguous association ({why}: {sorted(o.id for o in inside)}); new track '
                            f'{st.id}, no merge while ambiguous'))
        return st

    def _inherit(self, st, source, preds, xy, ros_now):
        """Initial state of a track opened by an ambiguous id change: the velocity of the
        nearest predecessor (with its uncertainty) as the prior of ``source``'s tracker,
        and that predecessor's settle state (age, sample count, speed history), so the
        new track does not wait to re-settle. When the candidate predecessors disagree
        (speed or heading beyond the association tolerances), the one with the higher
        closing speed towards the ego is used (conservative). The prior never delays a
        trigger: the track's own samples and the prior alone stay trigger alternatives."""
        c = self.input_config
        cands = []
        for o in preds:
            state = o.tracker._cur().velocity_state()
            if state is None:
                continue
            p = o.tracker.predict(ros_now, self.c.max_extrapolation_s)
            d = math.hypot(p[0]-xy[0], p[1]-xy[1]) if p is not None and xy is not None else math.inf
            cands.append((d, o, state))
        if not cands:
            return
        cands.sort(key=lambda a: a[0])
        d, pred, state = cands[0]

        def disagree(a, b):
            va, vb = math.hypot(a[1], a[2]), math.hypot(b[1], b[2])
            if abs(va-vb) > c.assoc_speed_tol_mps:
                return True
            if min(va, vb) >= self.cls_config.min_speed_for_heading_mps:
                dh = abs(math.degrees(math.remainder(math.atan2(a[2], a[1])-math.atan2(b[2], b[1]), 2*math.pi)))
                return dh > c.assoc_heading_tol_deg
            return False

        choice = 'nearest'
        if any(disagree(state, s2) for _, _, s2 in cands[1:]):
            def closing(item):
                _, o, sv = item
                p = o.tracker.predict(ros_now, self.c.max_extrapolation_s)
                if self.ego_xy is None or p is None:
                    return math.hypot(sv[1], sv[2])
                dx, dy = self.ego_xy[0]-p[0], self.ego_xy[1]-p[1]
                n = math.hypot(dx, dy) or 1.
                return (sv[1]*dx+sv[2]*dy)/n
            d, pred, state = max(cands, key=closing)
            choice = 'higher closing speed (predecessors disagree)'
        t, vx, vy, sig, basis = state
        st.inputs.sources[source].tracker.set_prior(t, vx, vy, sig, f'track {pred.id} ({basis})')
        st.speeds = deque(pred.speeds)
        st.inherited = {'from': pred.id, 'started': pred.tracker.started, 'count': pred.tracker.count,
                        'speed_mps': round(math.hypot(vx, vy), 2), 'sigma_mps': round(sig, 2),
                        'basis': basis, 'choice': choice}

    def ingest(self, obs, x, y, ros_now, mono_now, host_synced, protected=(), alt_xy=None):
        """Add one observation at map position (x, y) (``alt_xy``: the SRM wrapper
        position while the J2735 one is used). Returns (accepted, reason)."""
        sid, source = obs.station_id, obs.source
        if not self.input_config.enabled(source):
            return self._reject(source, f'station {sid}: input {source} disabled')
        self._resolve_pending(mono_now, protected)
        args = (obs, x, y, ros_now, mono_now, host_synced, alt_xy)
        key = self.alias.get((source, sid))
        if key is not None and key not in self.stations:
            del self.alias[(source, sid)]
            key = None
        if key is not None:
            return self._ingest_into(self.stations[key], *args)
        if (source, sid) in self.pending:
            self.pending[(source, sid)]['buffer'].append(args)
            return True, 'association pending'
        other = 'srm' if source == 'bsm' else 'bsm'
        key = self.alias.get((other, sid))
        if key in self.stations:                       # the same id on the other source
            st = self.stations[key]
            self._bind(st, source, sid, 'id', ros_now)
            return self._ingest_into(st, *args)
        if (other, sid) in self.pending:
            # The same id is pending on the other source: wait with it; it then resolves
            # by identity (same id), never as a separate or ambiguous vehicle.
            p = self.pending[(other, sid)]
            self.pending[(source, sid)] = dict(key=p['key'], first_mono=p['first_mono'], buffer=[args], d=p['d'])
            return True, 'association pending'
        cands = self._candidates(obs, x, y, ros_now)
        if len(cands) > 1 or (cands and self._simultaneous(mono_now, x, y, (source, sid))):
            why = (f'{len(cands)} tracks inside the gate' if len(cands) > 1
                   else 'another id change nearby at the same time')
            st = self._ambiguous_new(source, sid, [c[1] for c in cands], why, ros_now, mono_now, protected, (x, y))
            if st is None:
                return self._reject(source, f'station {sid}: max_tracks reached')
            return self._ingest_into(st, *args)
        if cands:
            d, st = cands[0]
            slot = st.inputs.sources[source]
            if slot.station_id is not None and slot.fresh(mono_now, self.input_config.assoc_confirm_s):
                # The track's own id of this source is still live: rotation or a second
                # vehicle close by. Wait until the old id falls silent.
                self.pending[(source, sid)] = dict(key=st.id, first_mono=mono_now, buffer=[args], d=d)
                return True, 'association pending'
            self._bind(st, source, sid, 'position', ros_now, f' ({d:.1f} m from the prediction)', mono=mono_now)
            return self._ingest_into(st, *args)
        st = self._new_station(sid, protected)
        if st is None:
            return self._reject(source, f'station {sid}: max_tracks reached')
        self._bind(st, source, sid, 'id', ros_now)
        return self._ingest_into(st, *args)

    def _split(self, st, ros_now, protected=()):
        """Persistent BSM/SRM conflict without identical ids: the position-associated
        source becomes its own track."""
        inputs = st.inputs
        source = next((s for s in ('srm', 'bsm') if inputs.sources[s].link == 'position'), 'srm')
        slot = inputs.sources[source]
        sid, d = slot.station_id, inputs.conflict.value
        moved = [k for k, v in self.alias.items() if v == st.id and k[0] == source]
        inputs.detach(source)
        new = self._new_station(sid, protected)
        if new is None:
            for k in moved:
                del self.alias[k]
            return None
        for k in moved:
            self.alias[k] = new.id
        # The moved source is the new track's own (by id), whichever sample set off the
        # split (with smoothed positions the onset may come on the other source's sample).
        slot = new.inputs.sources[source]
        slot.station_id, slot.link = sid, 'id'
        slot.ids_seen.add(sid)
        st.split_partners.add(new.id)
        new.split_partners.add(st.id)
        self.events.append((ros_now, st.id, 'inputs', 'split',
                            f'{source} id {sid} split into track {new.id}: BSM/SRM {d} m apart for '
                            f'> {self.input_config.conflict_persist_s:g} s, ids not identical'))
        return new

    def _ingest_into(self, st, obs, x, y, ros_now, mono_now, host_synced, alt_xy=None):
        sid = st.id
        src = st.inputs.sources[obs.source]
        verdict = src.clock.update(obs.arrival_time, obs.source_timestamp, obs.msg_count, host_synced)
        if not verdict.accepted:
            return self._reject(obs.source, f'station {sid} {obs.source}: {verdict.reason}')
        src.tracker.shift(verdict.rebase_s)
        src.alt_tracker.shift(verdict.rebase_s)
        src.tracker.noise = st.inputs.tracker_noise(obs.source, getattr(obs, 'accuracy', None))
        t = ros_now-verdict.correction_s
        event = st.inputs.check_conflict(obs.source, t, x, y, mono_now, obs.arrival_time)
        # A conflict that started with identical ids (unreliable) splits as soon as the
        # ids are no longer guaranteed identical (e.g. the BSM id rotated and rejoined by
        # position while the positions still disagree).
        late_split = event is None and st.inputs.conflict.active and not st.inputs.ids_identical()
        if event == 'onset' or late_split:
            d = st.inputs.conflict.value
            if st.inputs.ids_identical():
                self.events.append((ros_now, sid, 'inputs', 'unreliable',
                                    f'source conflict: BSM/SRM positions {d} m apart for > '
                                    f'{self.input_config.conflict_persist_s:g} s (same id); BSM kept, '
                                    'conservative triggering, no release until resolved'))
            else:
                new = self._split(st, ros_now)
                if new is not None and st.inputs.sources[obs.source].station_id is None:
                    self._bind(new, obs.source, obs.station_id, 'id', ros_now)
                    return self._ingest_into(new, obs, x, y, ros_now, mono_now, host_synced, alt_xy)
        elif event == 'cleared':
            self.events.append((ros_now, sid, 'unreliable', 'inputs', 'source conflict resolved'))
        if obs.source == 'srm':
            event = st.inputs.check_mismatch(x, y, alt_xy, obs.arrival_time)
            if event == 'onset':
                self.events.append((ros_now, sid, 'inputs', 'unreliable',
                                    f'source conflict: SRM requestor.position {st.inputs.mismatch.value} m from '
                                    'lat/lon; conservative triggering, no release until resolved'))
            elif event == 'cleared':
                self.events.append((ros_now, sid, 'unreliable', 'inputs', 'SRM position mismatch resolved'))
            if alt_xy is not None:
                src.alt_tracker.update(t, alt_xy[0], alt_xy[1])
        src.tracker.update(t, x, y, j2735_velocity(obs.heading_deg, obs.speed_mps),
                           measured=(obs.heading_deg, obs.speed_mps))
        src.latency = verdict.latency_s
        src.verdict = verdict
        src.last_receipt = mono_now
        src.last_obs = obs
        if obs.source == 'srm' and obs.intent is not None:
            st.inputs.intent, st.inputs.intent_time = obs.intent, obs.arrival_time
        before = st.inputs.active
        st.inputs.select(mono_now)
        if st.inputs.active != before and st.last_obs is not None:
            self.events.append((ros_now, sid, 'source '+before, 'source '+st.inputs.active,
                                'input source switch'))
        st.last_receipt = mono_now
        st.last_obs = obs
        return True, verdict.mode

    # -------------------------------------------------------------- step
    def step(self, now, mono, ego_xy, ego_speed, yield_active=False, yield_station=None, suppressed=None):
        """Classify all live tracks and arbitrate. ``suppressed``: station whose
        yield trigger is ignored (re-trigger suppression)."""
        self.ego_xy = ego_xy
        yield_station = self.resolve(yield_station) if yield_station is not None else None
        for sid in [sid for sid, st in self.stations.items()
                    if mono-st.last_receipt > self.c.lost_forget_s and sid != yield_station]:
            self._forget(sid)
        self._prune_superseded(mono, yield_station)
        self._resolve_pending(mono, (yield_station,))
        self._remerge_split_tracks(now, mono)
        yield_station = self.resolve(yield_station) if yield_station is not None else None
        suppressed = self.resolve(suppressed) if suppressed is not None else None
        self._check_rotation_sync(now, mono)
        entries = []
        corridor = self.corridor
        self.ego_proj = None
        if corridor is not None and ego_xy is not None:
            self.ego_proj = corridor.project(ego_xy[0], ego_xy[1], self.ego_s, prefer_route=True)
            self.ego_s = self.ego_proj.s if self.ego_proj else None
        for sid, st in sorted(self.stations.items()):
            before = st.inputs.active
            st.inputs.select(mono)
            if st.inputs.active != before:
                self.events.append((now, sid, 'source '+before, 'source '+st.inputs.active,
                                    'input source switch'))
            # A validated constant latency is extrapolated too (capped as a whole).
            track = st.tracker.estimate(now, self.c.max_extrapolation_s, st.inputs.active_source.latency)
            if track is None or ego_xy is None:
                st.entry = None
                continue
            if st.generation != track.generation:
                first = st.generation is None
                st.generation = track.generation
                st.s_hint = None
                if first and st.inherited is not None:
                    st.inherited['generation'] = track.generation      # keeps the inherited speeds
                else:
                    st.speeds.clear()
            if track.reliable:
                st.speeds.append((now, track.speed))
            while st.speeds and now-st.speeds[0][0] > self.settle_config.speed_spread_window_s:
                st.speeds.popleft()
            started, count = st.tracker.started, st.tracker.count
            inh = st.inherited
            if inh is not None and inh.get('generation') == track.generation:
                # Opened by an ambiguous id change: the predecessor's age and samples count
                # (no re-settling of the same vehicle's motion).
                if inh['started'] is not None:
                    started = inh['started'] if started is None else min(started, inh['started'])
                count += inh['count']
            settled, st.settle = settle_state(self.settle_config, now, started, count, st.speeds)
            if inh is not None and inh.get('generation') == track.generation:
                st.settle['inherited_from'] = inh['from']
            event = st.inputs.check_kinematics(track, now, self.cls_config.min_speed_for_heading_mps)
            if event:
                self.events.append((now, sid, 'kinematics', 'inconsistent' if event == 'onset' else 'consistent',
                                    f'measured vs position-derived {st.inputs.kinematics.value}'
                                    + ('; triggering on the higher closing speed' if event == 'onset' else '')))
            if corridor is None or self.ego_proj is None:
                continue
            # Measured and position-derived kinematics disagree: classify on the motion
            # the positions show (a wrong reported heading must not make an approaching
            # vehicle IRRELEVANT); the measured values stay a trigger alternative.
            reported = track
            if st.inputs.kinematics.active:
                track = derived_only(track)
            f = track_facts(corridor, track, ego_xy, ego_speed, self.cls_config,
                            ego_proj=self.ego_proj, track_hint=st.s_hint)
            if f.valid:
                st.s_hint = self.ego_proj.s+f.s_rel
            if self._needs_crossing(st, f) and f.valid:
                if mono-st.crossing_time >= self.c.crossing_period_s:
                    st.crossing = crossing_facts(corridor, track, f, self.cls_config, ego_speed,
                                                 self.trigger_config.crossing_entry_gap_m,
                                                 self.trigger_config.crossing_stop_margin_m)
                    st.crossing_time = mono
                f.crossing = st.crossing
            else:
                st.crossing = None
            f.crossing = self._sticky_crossing(st, f, now)
            if f.crossing and math.isfinite(f.ego_s):
                extra = {k+'_ahead_m': round(f.crossing[k+'_s']-f.ego_s, 1) for k in ('entry', 'margin')
                         if f.crossing.get(k+'_s') is not None}
                if extra:
                    f.crossing = dict(f.crossing, **extra)
            if self.mo_config.enabled and f.valid and f.reliable and f.s_rel > -60. and \
                    f.speed < self.cls_config.moving_speed_mps and abs(f.d_lat) <= self.cls_config.corridor_half_width_m+5.:
                bsm = st.inputs.sources['bsm']
                # Scene geometry from the mean position since the vehicle stopped: one noisy
                # sample would make the clearance (and the hold decision) flicker.
                if st.scene_pos is None or f.speed >= self.cls_config.onscene_speed_max_mps:
                    st.scene_pos = [0., 0., 0]
                st.scene_pos[0] += track.x
                st.scene_pos[1] += track.y
                st.scene_pos[2] += 1
                sx, sy = st.scene_pos[0]/st.scene_pos[2], st.scene_pos[1]/st.scene_pos[2]
                st.scene = scene_facts(corridor, sx, sy, st.s_hint, bsm.last_obs,
                                       bsm.station_id is not None and bsm.fresh(mono, self.c.srm_timeout_s))
                f.scene = st.scene
            else:
                st.scene = None
                st.scene_pos = None
            cls = st.classifier.step(now, f)
            if cls != st.last_class:
                self.events.append((now, sid, st.last_class, cls, st.classifier.state.reason))
                st.last_class = cls
            rear_request = bool(self.rear_yield_enabled and settled and not st.inputs.coasting()
                                and not st.inputs.unreliable
                                and rear_yield_candidate(cls, f, self.cls_config))
            trigger, tau, why = yield_trigger(cls, f, self.trigger_config, st.triggered, settled,
                                            rear_yield=rear_request)
            if cls == 'BEHIND_NOT_CLOSING' and sid in self.move_over.passed:
                # A scene vehicle the ego passed while it stood: no close-behind yield
                # (it is still standing; it gets the normal rules once it moves).
                trigger, why = False, 'passed scene vehicle (stationary)'
            # Conservative alternatives: the other position (source conflict, decision 3/6)
            # and the measured kinematics (kinematics inconsistent, decision 4). The
            # trigger fires on the most threatening one (smallest tau / distance).
            alts = self._alternatives(st, reported, now, ego_xy, ego_speed)
            used, used_key = st.inputs.active.upper(), (0 if trigger else 1, tau)
            dists = {used: f.s_rel}
            for label, fa in alts:
                ta, taua, whya = yield_trigger(cls, fa, self.trigger_config, st.triggered, settled,
                    rear_yield=rear_request and rear_yield_candidate(cls, fa, self.cls_config))
                if label in POSITION_ALTS:
                    dists[POSITION_ALTS[label]] = fa.s_rel
                    if (0 if ta else 1, taua) < used_key:
                        used, used_key = POSITION_ALTS[label], (0 if ta else 1, taua)
                if ta and (not trigger or taua < tau):
                    why = f'{whya} ({label})'
                trigger, tau = trigger or ta, min(tau, taua)
            st.source_values = self._source_values(st, cls, now, ego_xy, ego_speed, settled)
            st.triggered = bool(trigger)
            if cls == 'CROSSING' and self.trigger_config.crossing_enabled:
                trigger = False      # stop before the junction entry instead (velocity limit)
            if cls == 'BEHIND_NOT_CLOSING' and sid in self.move_over.passed:
                trigger = False
            e = Entry(sid, cls, f, trigger, tau, why, suppressed=(sid == suppressed),
                      move_over=self.mo_config.enabled, settled=settled,
                      sample_time=track.time, coasting=st.inputs.coasting(), rear_yield_request=rear_request)
            e.unreliable = st.inputs.unreliable
            e.unconfirmed = st.unconfirmed
            e.flags = st.inputs.flags() + ([f'unconfirmed: {e.unconfirmed}'] if e.unconfirmed else [])
            if cls in YIELD_STARTERS and st.first_classified is None:
                st.first_classified = now
                if trigger and cls != 'WRONG_WAY':
                    st.late_detection = dict(time=round(now, 2), cls=cls,
                                             tau_s=round(tau, 2) if math.isfinite(tau) else None,
                                             distance_m=round(f.distance, 1), reason=why)
            if e.response in ('FOLLOW', 'HOLD_BEHIND') and f.s_rel > 0:
                if st.follow_band.step(f.s_rel):
                    # Vehicle length (queue stop behind a stopped vehicle): BSM size field.
                    length = getattr(st.inputs.sources['bsm'].last_obs, 'vehicle_length_m', None)
                    e.follow = follow_for(e, self.follow_config, ego_speed, length)
                    for label, fa in alts:
                        if fa.valid and fa.s_rel > 0:
                            alt = follow_for(Entry(sid, cls, fa), self.follow_config, ego_speed, length)
                            if alt.limit < e.follow.limit:
                                e.follow = alt
                                used = POSITION_ALTS.get(label, used)
            else:
                st.follow_band.active = False
            if cls in ('CROSSING', 'ONCOMING', 'WRONG_WAY') and self.trigger_config.crossing_enabled and \
                    (cls == 'CROSSING' or (f.crossing or {}).get('overlap')):
                # An oncoming vehicle whose predicted path turns across the route
                # ahead: also stop before that junction entry.
                e.stop_limit = crossing_stop(f, self.trigger_config)
            if st.inputs.conflict.active or st.inputs.mismatch.active:
                # Source conflict: the factor detail shows every position and which one
                # drives the decision (the most threatening).
                if st.inputs.conflict.active:
                    for label in ('BSM', 'SRM'):
                        dists.setdefault(label, None)       # shown as n/a (no estimate this tick)
                e.sources = dict(used=used, distances={k: abs(v) if v is not None and math.isfinite(v) else None
                                                       for k, v in dists.items()})
            st.entry = e
            entries.append(e)
        self.entries = entries
        mo = self._move_over(now, entries, ego_xy, ego_speed) if self.mo_config.enabled else None
        self._update_clusters(now, mono)
        if yield_active and yield_station is not None:
            # The yield track went silent (nothing received for coast_max_s, or no
            # estimate) after an ambiguous id change: the yield follows the most
            # threatening track opened in its place (handover, not a merge; no re-trigger).
            yst = self.stations.get(yield_station)
            quiet = math.inf if yst is None else mono-yst.last_receipt
            silent = quiet > self.input_config.coast_max_s or not any(e.station == yield_station for e in entries)
            succ = [e for e in entries if e.station in self.successors.get(yield_station, ())]
            if silent and succ:
                best = min(succ, key=lambda e: (not e.trigger, e.tau, e.facts.distance))
                tau = self._handover_tau(best)
                reason = (f'track {yield_station} silent' + (f' {quiet:.1f} s' if math.isfinite(quiet) else '')
                          + ' after an ambiguous id change; most threatening successor')
                self.renamed[yield_station] = best.station
                self.handovers = (self.handovers + [dict(time=round(now, 2), old=yield_station, new=best.station,
                                                         reason=reason, tau_s=tau)])[-8:]
                self.events.append((now, best.station, f'yield station {yield_station}', 'yield handover',
                                    f'handover {yield_station} -> {best.station}: {reason}, tau '
                                    + (f'{tau:.1f} s' if tau is not None else 'n/a')))
                yield_station = best.station
        prev = self.decision.focus if self.decision is not None else None
        prev = self.resolve(prev) if prev is not None else None
        self.decision = arbitrate(entries, yield_active, yield_station, self.trigger_config, prev)
        if mo is not None:
            d = self.decision
            d.move_over = mo
            if mo.limit is not None and (d.velocity_limit is None or mo.limit < d.velocity_limit):
                d.velocity_limit, d.hard, d.limit_source, d.limit_station = mo.limit, mo.hard, 'move over', mo.station
        if self.rotation_warning and now-self.rotation_warning['time'] <= ROTATION_WARN_HOLD_S:
            self.decision.flags.append(self.rotation_warning['text'])
        return self.decision

    # --------------------------------------------------------- move over
    def _move_over(self, now, entries, ego_xy, ego_speed):
        """Run the Move Over policy over the stopped tracks ahead and the latched scene.
        Latched scene vehicles answer through the policy (their follow/hold limit is
        dropped while it is active)."""
        policy, c = self.move_over, self.mo_config
        corridor = self.corridor
        if corridor is None or self.ego_proj is None or ego_xy is None:
            return policy.step(now, [], None)
        latched = policy.latched()
        members, speeds = [], {}
        for e in entries:
            st = self.stations.get(e.station)
            f = e.facts
            speeds[e.station] = f.speed if f.reliable else 0.
            if st is None or not f.valid:
                continue
            if e.cls in ('ON_SCENE', 'AHEAD_STOPPED') and st.scene is not None:
                members.append(member_from(e.station, e.cls, f.speed, st.scene, c))
            elif e.station in latched:
                old = policy.members.get(e.station)
                sc = st.scene
                if sc is None and old is not None:
                    # Moving now: no scene geometry; keep the size, move the position.
                    m = replace(old, cls=e.cls, speed=f.speed, s=self.ego_proj.s+f.s_rel, d=f.d_lat)
                elif sc is not None:
                    m = member_from(e.station, e.cls, f.speed, sc, c)
                else:
                    continue
                members.append(m)
        rf = corridor.route_frame(ego_xy[0], ego_xy[1], self.ego_proj.s)
        lane = corridor.graph.lanes.get(rf['lane_id']) if rf else None
        lefts = [x for x in (lane.lefts if lane else []) if x in corridor.graph]
        ego = EgoState(s=rf['s'] if rf else self.ego_proj.s, speed=ego_speed,
                       lane_id=rf['lane_id'] if rf else None, d=rf['d'] if rf else None,
                       right_d=rf['right_d'] if rf else None, left_d=rf['left_d'] if rf else None,
                       speed_limit=rf['speed_limit'] if rf else None, left_lane=lefts[0] if lefts else None,
                       lane_change_ready=self.lane_change_ready)
        out = policy.step(now, members, ego, speeds)
        for level, text in out.events:
            self.mo_events.append((now, text, level))     # in order (warn and info)
        if policy.latched():
            for e in entries:
                if e.station in policy.latched():
                    e.follow = None
                    e.flags.append('move over scene')
        return out

    # ------------------------------------------------------ per source
    def _source_values(self, st, cls, now, ego_xy, ego_speed, settled):
        """Per source (status): distance, along-route offset, tau, speed, heading."""
        out = {}
        for name, src in st.inputs.sources.items():
            if src.station_id is None:
                continue
            t = src.tracker.estimate(now, self.c.max_extrapolation_s, src.latency)
            if t is None:
                out[name] = dict(available=False)
                continue
            fa = track_facts(self.corridor, t, ego_xy, ego_speed, self.cls_config, ego_proj=self.ego_proj)
            tau = yield_trigger(cls, fa, self.trigger_config, st.triggered, settled)[1] if fa.valid else math.inf
            spd = math.hypot(t.vx, t.vy) if t.reliable else None
            yaw = t.measured_yaw if t.measured_yaw is not None else (
                math.atan2(t.vy, t.vx) if spd is not None and spd >= self.cls_config.min_speed_for_heading_mps
                else None)
            out[name] = dict(
                available=True, distance_m=round(fa.distance, 1) if math.isfinite(fa.distance) else None,
                s_rel_m=round(fa.s_rel, 1) if fa.valid and math.isfinite(fa.s_rel) else None,
                tau_s=round(tau, 2) if math.isfinite(tau) else None,
                speed_mps=round(fa.speed, 2) if fa.valid and math.isfinite(fa.speed) else None,
                derived_speed_mps=round(spd, 2) if spd is not None else None,
                heading_deg=None if yaw is None else round((90.-math.degrees(yaw)) % 360., 1),
                velocity_source=fa.velocity_source)
        return out

    # ------------------------------------------------------- re-merge
    def _consistent(self, a, b, now, mono):
        """(consistent, detail) for two split tracks with disjoint present sources:
        predicted positions within the gate, heading and speed within the association
        tolerances."""
        c = self.input_config
        sa, sb = a.present_sources(mono, self.c.srm_timeout_s), b.present_sources(mono, self.c.srm_timeout_s)
        if not sa or not sb or sa & sb:
            return False, None
        pa = a.inputs.sources[sorted(sa)[0]].tracker.predict(now, self.c.max_extrapolation_s)
        pb = b.inputs.sources[sorted(sb)[0]].tracker.predict(now, self.c.max_extrapolation_s)
        if pa is None or pb is None:
            return False, None
        d = math.hypot(pa[0]-pb[0], pa[1]-pb[1])
        gate = max(a.inputs.gate()[0], b.inputs.gate()[0])
        detail = dict(distance_m=round(d, 2), gate_m=round(gate, 2))
        if d > gate or pa[2] is None or pb[2] is None:
            return False, detail
        va, vb = math.hypot(pa[2], pa[3]), math.hypot(pb[2], pb[3])
        detail['speed_diff_mps'] = round(abs(va-vb), 2)
        if abs(va-vb) > c.assoc_speed_tol_mps:
            return False, detail
        if min(va, vb) >= self.cls_config.min_speed_for_heading_mps:
            dh = abs(math.degrees(math.remainder(math.atan2(pa[3], pa[2])-math.atan2(pb[3], pb[2]), 2*math.pi)))
            detail['heading_diff_deg'] = round(dh, 1)
            if dh > c.assoc_heading_tol_deg:
                return False, detail
        return True, detail

    def _remerge_split_tracks(self, now, mono):
        """Split tracks consistent again for ``remerge_persist_s``: merged back into the
        older one (identity, classifier, settle and trigger state kept; no re-trigger)."""
        pairs = set()
        for st in self.stations.values():
            for other in st.split_partners:
                if other in self.stations:
                    a, b = sorted((st, self.stations[other]), key=lambda s: s.created)
                    pairs.add((a.id, b.id))
        for pair in [p for p in self.remerge if p not in pairs]:
            del self.remerge[pair]
        for older_id, younger_id in sorted(pairs):
            older, younger = self.stations.get(older_id), self.stations.get(younger_id)
            if older is None or younger is None:
                continue
            ok, detail = self._consistent(older, younger, now, mono)
            if ok:
                blocker = self._merge_blocker(older, younger, now, mono)
                if blocker:
                    ok, detail = False, dict(detail, ambiguous=blocker)
            flag = self.remerge.setdefault((older_id, younger_id), PersistentFlag(self.input_config.remerge_persist_s))
            if flag.update(ok, now, detail) == 'onset':
                self._merge(older, younger, now, mono, detail)

    def _merge_blocker(self, a, b, now, mono):
        """Why merging ``a`` and ``b`` would still be ambiguous (None: clear): a third
        live track inside the gate of either, or a recent simultaneous-rotation WARN."""
        w = self.rotation_warning
        if w and now-w['time'] <= self.input_config.remerge_persist_s and {a.id, b.id} & set(w['stations']):
            return 'simultaneous id rotation'
        for st in (a, b):
            p = st.tracker.predict(now, self.c.max_extrapolation_s)
            if p is None:
                continue
            gate = st.inputs.gate()[0]
            for o in self.stations.values():
                if o.id in (a.id, b.id) or not o.present_sources(mono, self.c.srm_timeout_s):
                    continue
                q = o.tracker.predict(now, self.c.max_extrapolation_s)
                if q is not None and math.hypot(p[0]-q[0], p[1]-q[1]) <= max(gate, o.inputs.gate()[0]):
                    return f'track {o.id} inside the gate'
        return None

    def _merge(self, older, younger, now, mono, detail):
        moved = []
        for name, slot in list(younger.inputs.sources.items()):
            if slot.station_id is not None:
                older.inputs.attach(name, slot)
                moved.append(f'{name} id {slot.station_id}')
        for k in [k for k, v in self.alias.items() if v == younger.id]:
            self.alias[k] = older.id
        older.triggered = older.triggered or younger.triggered
        older.last_receipt = max(older.last_receipt, younger.last_receipt)
        older.split_partners |= younger.split_partners
        older.split_partners -= {older.id, younger.id}
        for st in self.stations.values():
            if younger.id in st.split_partners:
                st.split_partners.discard(younger.id)
                if st is not older:
                    st.split_partners.add(older.id)
        for p in self.pending.values():
            if p['key'] == younger.id:
                p['key'] = older.id
        del self.stations[younger.id]
        self.remerge.pop((older.id, younger.id), None)
        self.renamed[younger.id] = older.id
        older.inputs.select(mono)
        self.events.append((now, older.id, 'split', 'merged',
                            f'track {younger.id} ({", ".join(moved)}) merged back: consistent for '
                            f'>= {self.input_config.remerge_persist_s:g} s ({detail}); identity and state kept'))

    # ------------------------------------------------ duplicates
    def _prune_superseded(self, mono, yield_station):
        """Remove a silent track (nothing received for coast_max_s) whose id has a live
        successor (opened by an ambiguous id change). The track an active yield is bound
        to stays until its handover (``step``) has moved the yield."""
        limit = self.input_config.coast_max_s
        for key in list(self.stations):
            st = self.stations.get(key)
            if st is None or key == yield_station or mono-st.last_receipt <= limit:
                continue
            if any(k in self.stations for k in self.successors.get(key, ())):
                self._forget(key)
                self.pruned += 1

    def _update_clusters(self, now, mono):
        """Groups (>= 2) of live tracks within each other's association gate (status):
        an ambiguous cluster may be one vehicle seen as several tracks."""
        live = []
        for st in self.stations.values():
            p = st.tracker.predict(now, self.c.max_extrapolation_s)
            if p is None:
                e = st.tracker.estimate(now, self.c.max_extrapolation_s)
                p = (e.x, e.y) if e is not None else None
            if p is not None:
                live.append((st, p, st.inputs.gate()[0]))
        parent = {st.id: st.id for st, _, _ in live}

        def root(k):
            while parent[k] != k:
                parent[k] = parent[parent[k]]
                k = parent[k]
            return k
        for i, (a, pa, ga) in enumerate(live):
            for b, pb, gb in live[i+1:]:
                if math.hypot(pa[0]-pb[0], pa[1]-pb[1]) <= max(ga, gb):
                    parent[root(a.id)] = root(b.id)
        groups = {}
        for k in parent:
            groups.setdefault(root(k), []).append(k)
        self.clusters = sorted(sorted(g) for g in groups.values() if len(g) > 1)

    @staticmethod
    def _handover_tau(e):
        """tau of the handover target: its trigger tau, else (still classifying) the
        trigger's definition from its facts: behind, the gap over its speed along the route;
        ahead and coming towards the ego, the gap over the closing speed. None otherwise."""
        if math.isfinite(e.tau):
            return round(e.tau, 2)
        f = e.facts
        if f.valid and f.reliable and math.isfinite(f.s_rel) and math.isfinite(f.v_along):
            if f.s_rel < 0 and f.v_along > .1:
                return round(-f.s_rel/f.v_along, 2)
            closing = -f.v_along+max(0., f.ego_speed)
            if f.s_rel > 0 and f.v_along < 0 and closing > .1:
                return round(f.s_rel/closing, 2)
        return None

    def cluster_of(self, key):
        """The keys of ``key``'s ambiguous cluster ({key} when it is alone)."""
        return next((set(g) for g in self.clusters if key in g), {key})

    def last_handover(self, key):
        """The latest handover that moved a yield to ``key`` (dict) or None."""
        return next((h for h in reversed(self.handovers) if h['new'] == key), None)

    # --------------------------------------------------- rotation sync
    def _check_rotation_sync(self, now, mono):
        """WARN when two tracks within ``rotation_sync_radius_m`` change ids within
        ``rotation_sync_window_s`` (fleet-synchronised rotation: a swap risk)."""
        c = self.input_config
        horizon = max(c.rotation_sync_window_s, c.assoc_confirm_s)*2+1.
        self.id_changes = [ch for ch in self.id_changes if mono-ch[0] <= horizon]
        if all(len(ch) > 4 for ch in self.id_changes):
            return
        changes = sorted(self.id_changes, key=lambda ch: ch[0])
        for i, a in enumerate(changes):
            for b in changes[i+1:]:
                if b[0]-a[0] > c.rotation_sync_window_s:
                    break
                if a[1] == b[1] or (len(a) > 4 and len(b) > 4):
                    continue
                ka, kb = self.resolve(a[1]), self.resolve(b[1])
                sa, sb = self.stations.get(ka), self.stations.get(kb)
                if sa is None or sb is None or ka == kb:
                    continue
                ta, tb = sa.tracker.estimate(now), sb.tracker.estimate(now)
                if ta is None or tb is None:
                    continue
                d = math.hypot(ta.x-tb.x, ta.y-tb.y)
                if d <= c.rotation_sync_radius_m:
                    text = (f'simultaneous ID rotation nearby: stations {ka} and {kb} '
                            f'({d:.0f} m apart) changed ids within {abs(b[0]-a[0]):.2f} s')
                    self.rotation_warning = dict(time=now, stations=[ka, kb], distance_m=round(d, 1), text=text)
                    self.warnings.append((now, text))
        self.id_changes = [ch if len(ch) > 4 else ch+('checked',) for ch in self.id_changes]

    def _alternatives(self, st, track, now, ego_xy, ego_speed):
        """[(label, Facts)] to evaluate besides the primary facts (conservative)."""
        out = []
        inputs = st.inputs
        alt_tracks = []
        if inputs.kinematics.active:
            # The primary facts use the position-derived motion; the reported one is the
            # alternative (the higher closing speed wins).
            alt_tracks.append(('measured kinematics', track))
        if track is not None and (track.measured_speed is None or track.measured_yaw is None):
            # Inherited prior (ambiguous id change): it never delays a trigger, so the
            # prior alone and the track's own samples alone stay alternatives.
            if track.prior_vx is not None and track.velocity_basis != 'prior':
                alt_tracks.append(('inherited prior', replace(
                    track, vx=track.prior_vx, vy=track.prior_vy, speed=math.hypot(track.prior_vx, track.prior_vy))))
            if track.own_vx is not None and track.velocity_basis == 'regression+prior':
                alt_tracks.append(('own samples', replace(
                    track, vx=track.own_vx, vy=track.own_vy, speed=math.hypot(track.own_vx, track.own_vy))))
        if inputs.unreliable:
            if inputs.conflict.active:
                other = 'srm' if inputs.active == 'bsm' else 'bsm'
                src = inputs.sources[other]
                alt_tracks.append((f'{other} position', src.tracker.estimate(now, self.c.max_extrapolation_s,
                                                                              src.latency)))
            if inputs.mismatch.active:
                src = inputs.sources['srm']
                alt_tracks.append(('SRM lat/lon position', src.alt_tracker.estimate(now, self.c.max_extrapolation_s,
                                                                                     src.latency)))
        for label, t in alt_tracks:
            if t is None:
                continue
            fa = track_facts(self.corridor, t, ego_xy, ego_speed, self.cls_config, ego_proj=self.ego_proj)
            if fa.valid:
                out.append((label, fa))
        return out

    def _needs_crossing(self, st, f):
        if not f.valid or not f.reliable or f.speed < self.cls_config.moving_speed_mps:
            return False
        off_corridor = abs(f.d_lat) > self.cls_config.corridor_half_width_m
        incompatible = f.heading_rel is not None and min(abs(f.heading_rel), abs(abs(f.heading_rel)-math.pi)) \
            > self.cls_config.heading_tolerance_rad
        turning = st.classifier.cls in ('ONCOMING', 'WRONG_WAY') and self.trigger_config.crossing_enabled
        return off_corridor or incompatible or turning or st.classifier.cls == 'CROSSING'

    def _sticky_crossing(self, st, f, now=None):
        """Once CROSSING, keep the conflict (overlap) until the ambulance has cleared
        the conflict: a stopped ego no longer overlaps in time, and releasing then
        would oscillate. When the predicted path no longer meets the corridor (the
        ambulance is past the centreline by conflict_radius_m) the last conflict is
        kept while the ambulance is within crossing_clear_m of the centreline, the ego
        has not reached the conflict and at most crossing_hold_max_s."""
        x = f.crossing
        if st.classifier.cls != 'CROSSING':
            st.last_conflict = None
            return x
        if x is not None and x.get('conflict_s') is not None:
            st.last_conflict = (x['conflict_s'], now, x.get('entry_s'), x.get('margin_s'), x.get('entry_kind'))
            if x.get('eta_ambulance_s', math.inf) <= self.cls_config.max_time_to_conflict_s and \
                    x.get('conflict_ahead_m', -1) > 0:
                return dict(x, overlap=True, sticky=True)
            return x
        if st.last_conflict is None or now is None or not f.valid or not math.isfinite(f.ego_s):
            return x
        conflict_s, since, entry_s, margin_s, kind = (tuple(st.last_conflict)+(None,)*3)[:5]
        ahead = conflict_s-f.ego_s
        if (abs(f.d_lat) < self.c.crossing_clear_m and ahead > 0
                and now-since <= self.c.crossing_hold_max_s):
            return dict(x or {}, conflict_s=conflict_s, conflict_ahead_m=round(ahead, 1), eta_ambulance_s=0.,
                        entry_s=entry_s, margin_s=margin_s, entry_kind=kind, overlap=True, sticky=True,
                        clearing=True)
        st.last_conflict = None
        return x

    # ------------------------------------------------------------ access
    @staticmethod
    def _inputs_status(st, mono, velocity_source):
        out = st.inputs.status(mono, velocity_source)
        for name, values in st.source_values.items():
            if name in out['sources']:
                out['sources'][name]['values'] = values
        return out

    def station(self, sid):
        return self.stations.get(sid)

    def status(self, mono, limit=8):
        tracks = []
        for sid, st in sorted(self.stations.items()):
            e = st.entry
            f = e.facts if e else None
            def r(v, n=2):
                return round(v, n) if isinstance(v, (int, float)) and math.isfinite(v) else None
            tracks.append(dict(
                station=sid, cls=st.classifier.cls, candidate=st.classifier.state.candidate or None,
                rear_yield_request=bool(e and e.rear_yield_request),
                class_reason=st.classifier.state.reason, response=st.classifier.response,
                trigger=e.trigger if e else False, trigger_reason=e.trigger_reason if e else '',
                tau_s=r(e.tau) if e else None, suppressed=e.suppressed if e else False,
                distance_m=r(f.distance, 1) if f else None, s_rel_m=r(f.s_rel, 1) if f else None,
                d_lat_m=r(f.d_lat) if f else None, v_along_mps=r(f.v_along) if f else None,
                speed_mps=r(f.speed) if f else None,
                heading_rel_rad=r(f.heading_rel) if f and f.heading_rel is not None else None,
                velocity_source=f.velocity_source if f else None, lane_id=f.lane_id if f else None,
                crossing=f.crossing if f else None,
                follow_limit_mps=r(e.follow.limit) if e and e.follow else None,
                follow_hard=e.follow.hard if e and e.follow else None,
                stop_limit=e.stop_limit if e else None,
                late_detection=st.late_detection, time=st.inputs.active_source.clock.status(), settle=st.settle,
                srm_age_s=r(mono-st.last_receipt) if math.isfinite(st.last_receipt) else None,
                inputs=self._inputs_status(st, mono, f.velocity_source if f else None),
                unreliable=st.inputs.unreliable, unconfirmed=st.unconfirmed, coasting=st.inputs.coasting(),
                inherited=({k: v for k, v in st.inherited.items() if k not in ('started', 'generation')}
                           if st.inherited else None),
                velocity_basis=st.tracker.estimate(st.tracker.samples[-1][0]).velocity_basis
                if st.tracker.samples else None,
                split_partners=sorted(st.split_partners), flags=e.flags if e else st.inputs.flags(),
                position_sources=e.sources if e is not None else None,
                on_scene=st.classifier.onscene,
                scene_geometry=({k: (r(v) if isinstance(v, float) else v) for k, v in st.scene.items()}
                                if st.scene else None),
                class_changes=st.classifier.transitions, history=st.classifier.state.history[-6:]))
        # Tracks within each other's gate are grouped under one "ambiguous cluster" entry.
        grouped, seen = [], set()
        by_key = {t['station']: t for t in tracks}
        for t in tracks:
            key = t['station']
            if key in seen:
                continue
            group = [k for k in sorted(self.cluster_of(key)) if k in by_key]
            seen.update(group)
            if len(group) > 1:
                grouped.append(dict(cluster=f'ambiguous cluster ({len(group)} tracks)', stations=group,
                                    tracks=[by_key[k] for k in group]))
            else:
                grouped.append(t)
        d = self.decision
        return dict(available=self.corridor is not None, corridor_reason=self.corridor_reason,
                    latency_monitor=self.latency_all.stats(),
                    ego_s_m=round(self.ego_s, 1) if self.ego_s is not None else None,
                    ego_lane_id=self.ego_proj.lane_id if self.ego_proj else None,
                    focus_station=d.focus if d else None, trigger=d.trigger if d else False,
                    clear=d.clear if d else False, decision_reason=d.reason if d else '',
                    velocity_limit_mps=d.velocity_limit if d else None,
                    velocity_limit_source=d.limit_source if d else None, hard_limit=d.hard if d else False,
                    flags=d.flags if d else [], rejected_srm=self.rejected, last_rejected=self.last_reject,
                    rejected_by_source=dict(self.rejected_by_source),
                    rotation_warning=self.rotation_warning, merged_tracks=dict(list(self.renamed.items())[-8:]),
                    pending_associations={f'{k[0]}:{k[1]}': dict(track=v['key'], distance_m=round(v['d'], 2))
                                          for k, v in self.pending.items()},
                    input=dict(primary=self.input_config.primary, bsm_enabled=self.input_config.bsm_enabled,
                               srm_enabled=self.input_config.srm_enabled,
                               fallback_after_s=self.input_config.fallback_after_s,
                               position_conflict_m=self.input_config.position_conflict_m),
                    track_count=len(self.stations), max_tracks=self.c.max_tracks,
                    pruned_tracks=self.pruned, dropped_at_max_tracks=self.cap_drops,
                    ambiguous_clusters=self.clusters,
                    yield_handover=self.handovers[-1] if self.handovers else None,
                    handovers=self.handovers[-5:],
                    move_over=self.move_over_status(),
                    tracks=grouped[:limit])

    def move_over_status(self):
        """Move Over status: enabled, state, text (factor wording), scene, passed."""
        if not self.mo_config.enabled:
            return dict(enabled=False)
        out = self.move_over.last
        return dict(enabled=True, state=self.move_over.state, text=out.text or out.unconfirmed or None,
                    limit_mps=out.limit, hard=out.hard, shift_m=out.shift_m, station=out.station,
                    scene=out.scene, passed=sorted(self.move_over.passed),
                    operator_pass=self.move_over.operator_pass)
