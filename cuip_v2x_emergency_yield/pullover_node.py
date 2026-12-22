"""ROS glue of the classifier's pull-over mode for EmergencyYieldNode (mixin).

``pullover.enabled`` (with ``ev_classifier.enabled`` and the native pull-over
machinery, ``native_pull_over.enabled``) lets each yield choose between the native
pull-over and the in-lane stop (ev_pullover.py, design doc section 15). The
native lifecycle (native_pull_over.py / native_bridge.py) is driven by the
classifier: the BSM/SRM observation layer, the yield station and its class and
tau, instead of the old single-station SRM distance radius.

- Start: ``NativeInput.trigger`` is the per-yield mode decision (PULL_OVER and
  ready); the in-lane trigger is withheld while it is true.
- Passage: the native passage evidence AND the classifier's clear (no vehicle
  asks for a yield, the yield vehicle is no longer a yield class and is beyond the
  release distance, its track is not unreliable).
- Identity: the native encounter is bound to the yield (station, followed through
  re-merges and handovers by ev_update), not to one tracker generation.
- Before the lateral move: ev_pullover.abort_reason, every cycle -> in-lane fallback.
- Execution is authorized only in the planning simulator (simulation_attested).
"""
import math
import time

from .ev_pullover import (PulloverConfig, ModeDecision, select, abort_reason, scene_points,
                          BEFORE_LATERAL_MOVE, IN_LANE, PULL_OVER)

PULLOVER_DEFAULTS = {'pullover.enabled': False, 'pullover.oncoming_enabled': False,
                     'pullover.scene_clearance_m': 30., 'simulator.rear_yield.enabled': False}
# Graph evidence of the planning simulator (and of a vehicle, which vetoes it).
SIMULATOR_NODES = ('simple_planning_simulator',)
VEHICLE_NODE_MARKERS = ('pacmod', 'vehicle_interface', 'socketcan', 'can_bridge', 'ros_bridge')
ATTEST_PERIOD_S = 1.


class PulloverNodeMixin:
    def setup_pullover(self):
        """After the native bridge exists. Raises on an invalid combination."""
        p = self.p
        self.ev_pullover = bool(getattr(self, 'ev_enabled', False) and p['pullover.enabled'])
        self.pullover_mode = ModeDecision(reason='pull-over disabled' if not self.ev_pullover else 'no yield vehicle')
        self.pullover_generation = 1
        self.pullover_aborts = []
        self.native_trigger = None
        self.native_was_busy = False
        self.sim_attest = dict(attested=False, checked=-math.inf, reason='not checked yet')
        if p.get('simulator.rear_yield.enabled', False) and not self.ev_pullover:
            raise ValueError('simulator.rear_yield.enabled requires classifier pull-over mode and native preflight')
        if not self.ev_pullover:
            return
        if self.native is None:
            raise ValueError('pullover.enabled needs the native pull-over machinery: set '
                             'native_pull_over.enabled true (shoulder screening, Goal Planner request, '
                             'route restoration)')
        limits = self.shoulder_limits or {}
        self.pullover_config = PulloverConfig(
            enabled=True, oncoming_enabled=bool(p['pullover.oncoming_enabled']),
            trigger_time_s=float(p['trigger_time_pullover_s']),
            max_shoulder_distance_m=float(self.search_config.max_shoulder_distance_m),
            critical_distance_m=float(p['native_pull_over.critical_distance_m']),
            scene_clearance_m=float(p['pullover.scene_clearance_m']),
            approach_speed_mps=float(self.search_config.approach_speed_mps),
            maneuver_length_m=float(limits.get('maneuver_length', 20.)),
            maneuver_speed_mps=float(limits.get('velocity', 3.)),
            goal_search_forward_m=float(limits.get('goal_search_forward', 40.)),
            safety_margin_s=float(self.search_config.safety_margin_s),
            deceleration_mps2=float(limits.get('deceleration', 1.)))
        if self.pullover_config.trigger_time_s < float(p['trigger_time_in_lane_s']):
            raise ValueError('trigger_time_pullover_s must not be below trigger_time_in_lane_s')

    # ------------------------------------------------------------- helpers
    def native_busy(self):
        """A native pull-over owns the yield. IN_LANE_DELEGATED does not: after a
        definitively refused request the in-lane policy owns stop and release."""
        return bool(self.native and self.native.policy.active
                    and not getattr(self.native.policy, 'delegated', False))

    def native_delegated(self):
        return bool(self.native and getattr(self.native.policy, 'delegated', False))

    def delegated_encounter_live(self):
        """The encounter handed to the in-lane yield still asks for a yield: its
        station (followed through re-merges) has a fresh arbiter entry whose
        response is YIELD. Coasting entries count; a lost track does not."""
        station = getattr(self, 'delegated_station', None)
        if station is None or not self.ev_available():
            return False
        station = self.ev.resolve(station)
        for e in self.ev.entries:
            if e.station == station:
                return bool(e.response == 'YIELD' and not e.suppressed)
        return False

    def yield_active_any(self):
        """A yield in progress: the in-lane policy or a native pull-over (classifier focus)."""
        return bool(self.policy.active or (getattr(self, 'ev_pullover', False) and self.native_busy()))

    def native_track_generation(self):
        """Encounter identity for the native lifecycle: the classifier yield (stable
        across re-merges / handovers of the yield station) or the SRM tracker generation."""
        return self.pullover_generation if getattr(self, 'ev_pullover', False) else self.last_generation

    def simulation_attested(self):
        """Native route actions are validated in the planning simulator only. With
        use_sim_time the clock attests it; on the host clock the graph must show the
        planning simulator and no vehicle interface (re-checked every second)."""
        if self.simulation_clock:
            return True
        now = time.monotonic()
        if now-self.sim_attest['checked'] >= ATTEST_PERIOD_S:
            try:
                names = [n for n, _ in self.get_node_names_and_namespaces()]
                sim = [n for n in names if n in SIMULATOR_NODES]
                vehicle = [n for n in names if any(m in n for m in VEHICLE_NODE_MARKERS)]
                ok = bool(sim and not vehicle)
                reason = ('planning simulator in the graph' if ok else
                          f'vehicle nodes present: {vehicle}' if vehicle else 'no planning simulator in the graph')
            except Exception as exc:  # noqa: BLE001 - graph query failure: not attested
                ok, reason = False, 'graph query failed: '+str(exc)
            self.sim_attest = dict(attested=ok, checked=now, reason=reason)
        return self.sim_attest['attested']

    def pullover_entry(self):
        """Arbiter entry of the yield vehicle (the yield station while a yield runs,
        else the focus), or None."""
        if not self.ev_available():
            return None
        sid = self.yield_station if self.yield_active_any() and self.yield_station is not None else self.focus_station
        for e in self.ev.entries:
            if e.station == sid:
                return e
        return None

    def pullover_scenes(self, now):
        positions = self.factor_positions(now)
        # A conflicted scene can have two plausible positions. Screen every
        # fresh source position, including ambiguous identity-cluster members,
        # so primary-source preference cannot hide an occupied shoulder.
        alternatives = {}
        for entry in self.ev.entries:
            if entry.cls != 'ON_SCENE' and entry.response != 'MOVE_OVER':
                continue
            for sid in set(self.ev.cluster_of(entry.station)) | {entry.station}:
                station = self.ev.station(sid)
                if station is None:
                    continue
                for source in station.inputs.sources.values():
                    track = source.tracker.estimate(now)
                    if track is not None:
                        alternatives.setdefault(sid, []).append((track.x, track.y))
        return scene_points(self.ev.entries, positions, self.ev.cluster_of, alternatives)

    def shoulder_polygons(self):
        search = getattr(self, 'shoulder_search', None)
        return {k: v['polygon'] for k, v in search.shoulders.items()} if search is not None else {}

    # ---------------------------------------------------------------- tick
    def timing_config_for_cycle(self):
        import os
        from dataclasses import replace

        enabled = (
            os.environ.get('EV_SIM_DYNAMIC_TIMING') == '1'
            and os.environ.get('ROS_LOCALHOST_ONLY') == '1'
            and self.context.get_domain_id() == 180
            and not self.simulation_clock
            and self.simulation_attested()
        )

        return replace(
            self.pullover_config,
            experimental_predicted_timing=bool(enabled)
        )

    def pullover_select(self, now, observation):
        """Before the decision policies. Sets ``self.pullover_mode`` and
        ``self.native_trigger``; withholds the in-lane trigger while the pull-over
        starts. Aborts a pull-over not yet in its lateral move when it can no
        longer complete (in-lane fallback)."""
        if not self.ev_pullover:
            self.native_trigger = None
            return
        busy = self.native_busy()
        entry = self.pullover_entry()
        scenes = self.pullover_scenes(now) if self.ev_available() else []
        polygons = self.shoulder_polygons()
        f = self.native.policy
        if self.policy.active:
            # In-lane yield in progress: keep the decision that started it.
            if self.pullover_mode.mode != IN_LANE:
                self.pullover_mode = ModeDecision(IN_LANE, 'in-lane yield in progress',
                                                  'IN-LANE: in-lane yield in progress', False, self.pullover_mode.station)
            self.native_trigger = False
            self.pullover_cycle_config = None   # no pull-over selection this cycle
            return
        if busy:
            if entry is not None:
                self.pullover_mode.station = entry.station
            # Keep the decision of this yield; before the lateral move re-check it.
            if f.state in BEFORE_LATERAL_MOVE:
                # One timing model per cycle, shared with the native preflight
                # (native_bridge.preflight_candidates reads pullover_cycle_config).
                cycle_config = PulloverNodeMixin.timing_config_for_cycle(self)
                self.pullover_cycle_config = cycle_config
                arc = getattr(self.native.observation, 'goal_arc_m', math.inf)
                ego_v = observation.ego_speed if math.isfinite(observation.ego_speed) else 0.
                why = abort_reason(cycle_config, entry, (f.candidate or {}).get('lanelet_id'),
                                   scenes, polygons, arc if math.isfinite(arc) else None, ego_v, f.candidate)
                if not why and f.state == 'EVALUATING':
                    fresh = select(cycle_config, entry, self.shoulder_result.get('ranked_candidates', []),
                                   scenes, polygons)
                    if fresh.mode != PULL_OVER:
                        why = fresh.reason
                if why:
                    self.pullover_aborts.append(dict(time=round(now, 2), state=f.state, reason=why))
                    del self.pullover_aborts[:-5]
                    self.get_logger().warn(f'pull-over abandoned in {f.state}: {why}; in-lane stop')
                    f.abort_to_in_lane(why, time.monotonic())
                    self.pullover_mode = ModeDecision(IN_LANE, 'fallback: '+why, 'IN-LANE: fallback, '+why, False,
                                                      self.pullover_mode.station)
            self.native_trigger = bool(f.state not in ('NORMAL', 'COMPLETED'))
            return
        cycle_config = PulloverNodeMixin.timing_config_for_cycle(self)
        self.pullover_cycle_config = cycle_config
        mode = select(cycle_config, entry, self.shoulder_result.get('ranked_candidates', []),
                      scenes, polygons, self.shoulder_result.get('reason', ''))
        latched = getattr(self, 'pullover_fallback_station', None)
        resolve = getattr(getattr(self, 'ev', None), 'resolve', None)
        if latched is not None and callable(resolve):
            latched = resolve(latched)
        if entry is not None and latched is not None and latched == entry.station:
            self.pullover_fallback_lost_since = None
            why = self.pullover_fallback_reason
            mode = ModeDecision(IN_LANE, why, 'IN-LANE: '+why, False, entry.station)
        elif entry is None and latched is not None:
            # A tick without the yield vehicle (coasting gap, focus change) must
            # not re-enable a pull-over for the same encounter: the latch ends
            # only after the station stays silent as long as the re-trigger rule.
            mono = time.monotonic()
            lost = getattr(self, 'pullover_fallback_lost_since', None)
            if lost is None:
                self.pullover_fallback_lost_since = mono
            elif mono-lost >= float(getattr(self, 'p', {}).get('retrigger.srm_silence_s', 10.)):
                self.pullover_fallback_station = None
                self.pullover_fallback_lost_since = None
        if PulloverNodeMixin.native_delegated(self):
            # After a refused request the in-lane policy owns this encounter: no
            # native start (it would be ignored) and, above all, the in-lane
            # trigger is never withheld for a pull-over that cannot run now.
            why = 'in-lane yield owns this encounter after the rejected pull-over request'
            mode = ModeDecision(IN_LANE, why, 'IN-LANE: '+why, False, entry.station if entry is not None
                                else getattr(self, 'delegated_station', None))
        self.pullover_mode = mode
        self.native_trigger = bool(mode.mode == PULL_OVER and mode.ready)
        if (entry is not None and getattr(entry, 'rear_yield_request', False)
                and not entry.suppressed and not entry.unreliable
                and mode.mode == IN_LANE
                and math.isfinite(entry.tau) and entry.tau <= self.pullover_config.trigger_time_s
                and -entry.facts.s_rel <= self.p['max_trigger_distance_m']):
            # The ordinary selector has screened the pull-over first. If its
            # feasibility/timing fails (or native preflight latched a fallback),
            # request the existing in-lane policy without changing convergence.
            observation.trigger = True
        if self.native_trigger:
            # The selected native mode owns this yield, including while native
            # confirmation is pending. Never issue the in-lane stop on the same tick;
            # if pull-over later becomes infeasible, the normal in-lane trigger runs.
            observation.trigger = False

    def pullover_after_tick(self, now=None, observation=None):
        """Edge bookkeeping after the native step: a native yield starting sets the
        classifier yield station; one ending starts a new encounter identity; a
        refused request handed to the in-lane yield transfers ownership."""
        if not self.ev_pullover:
            return
        busy = self.native_busy()
        f = self.native.policy
        delegated = bool(getattr(f, 'delegated', False))
        if (self.native_was_busy and not busy and f.state == 'NORMAL'
                and f.reason.startswith('pull-over abandoned')):
            self.pullover_fallback_station = self.pullover_mode.station
            self.pullover_fallback_reason = f.reason
            self.pullover_fallback_lost_since = None
            self.pullover_mode = ModeDecision(IN_LANE, f.reason, 'IN-LANE: '+f.reason,
                                              False, self.pullover_mode.station)
        if self.native_was_busy and not busy and delegated:
            self.inlane_handover(now, observation)
        if delegated and self.policy.active:
            self.delegated_inlane_started = True
        self.delegated_inlane_completed = bool(delegated and getattr(self, 'delegated_inlane_started', False)
                                               and self.policy.resumed and not self.policy.active)
        if busy and not self.native_was_busy:
            self.note_yield_start()
        if self.native_was_busy and not busy:
            self.pullover_generation += 1
        self.native_was_busy = busy

    def inlane_handover(self, now, observation):
        """Native REQUESTING_PULL_OVER -> IN_LANE_DELEGATED (definitively refused
        request, original mission unchanged and verified by the policy).

        The same tick: latch the in-lane mode for this encounter (no second
        pull-over attempt), make the in-lane policy the stop owner, and let it
        stop without a second confirmation if its trigger already holds (the
        native confirmation of distinct samples already ran). An own stop that
        is held at this moment is transferred, not released. No route request,
        clear or release is issued here."""
        f = self.native.policy
        station = self.pullover_mode.station
        self.delegated_station = station
        self.delegated_inlane_started = False
        self.delegated_inlane_completed = False
        self.pullover_fallback_station = station
        self.pullover_fallback_reason = 'fallback: '+f.reason
        self.pullover_fallback_lost_since = None
        self.pullover_mode = ModeDecision(IN_LANE, 'fallback: '+f.reason, 'IN-LANE: fallback, '+f.reason,
                                          False, station)
        self.native_trigger = False
        if self.adapter.seen_status and self.adapter.own_hold and not self.policy.active:
            self.policy.adopt_hold()
            self.policy.reason = ('own stop transferred from the native pull-over to the in-lane yield after the '
                                  'rejected request; holding until clearance')
            self.delegated_inlane_started = True
        elif now is not None and not self.policy.active:
            # The native path already confirmed this encounter; while the pull-over
            # owned it the in-lane trigger was withheld (observation.trigger False in
            # this tick). Seed the confirmation so the in-lane stop is requested on the
            # next tick, not after a fresh yield_confirmation_s (sim 2026-12-10 S2:
            # 252 ms without any protective command). The in-lane policy clears the
            # seed itself if the next observation does not ask for a yield.
            self.policy.trigger_since = now-self.policy.c.yield_confirmation_s
        self.get_logger().warn(f'pull-over request rejected; in-lane yield owns the encounter of station {station}: '
                               + f.reason)

    def pullover_passage_ok(self):
        """Classifier side of the native passage evidence (ANDed with it)."""
        if not self.ev_pullover:
            return True
        # Match the in-lane policy: source conflicts block automatic clearance
        # and timeout grants until resolved; explicit operator release replaces
        # that evidence (ownership, route and plan checks still apply).
        if getattr(self, 'release_grant', '') == 'manual':
            return True
        if self.ev_release_block():
            return False
        if getattr(self, 'release_grant', '') in (
                'srm_timeout_grace', 'srm_timeout_max_hold', 'manual'):
            return True
        d = getattr(self, 'ev_decision', None)
        if not self.ev_available() or d is None:
            return False
        return bool(d.clear)

    def pullover_status(self):
        st = dict(enabled=bool(getattr(self, 'ev_pullover', False)), **self.pullover_mode.as_dict())
        if self.native is not None:
            f = self.native.policy
            st.update(native_state=f.state, native_reason=f.reason,
                      lateral_move_started=bool(getattr(f, 'lateral_move_started', False)),
                      operator_hold=bool(getattr(f, 'operator_hold', False)),
                      goal_arc_m=(round(self.native.observation.goal_arc_m, 1)
                                  if math.isfinite(getattr(self.native.observation, 'goal_arc_m', math.inf)) else None),
                      aborts=list(getattr(self, 'pullover_aborts', [])),
                      simulation_attested=dict(self.sim_attest, checked=None) if self.ev_pullover else None)
        cycle = getattr(self, 'pullover_cycle_config', None)
        # Diagnostic only: the timing model of this cycle's selection and of the last preflight.
        st['timing'] = dict(
            selection_predicted_timing=(bool(cycle.experimental_predicted_timing) if cycle is not None else None),
            static_predicted_timing=bool(getattr(getattr(self, 'pullover_config', None),
                                                 'experimental_predicted_timing', False)),
            last_preflight=dict(getattr(self, 'pullover_preflight_timing', None) or {}) or None)
        return st
