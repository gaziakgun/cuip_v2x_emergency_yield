# Emergency-vehicle classifier (in-lane and pull-over yield)

Status: Phases 1 and 2 and the Phase 3 Move Over (section 14) of
`v2x_ev_classification_design.md`, simulation-validated only. Move Over is enabled only in
the sim profile (`move_over.enabled: false` in every vehicle profile).
Off by default (`ev_classifier.enabled: false`): the vehicle profiles are unchanged and
keep the single-station distance policy. The simulator profile enables per-yield shoulder pull-over with the native Goal Planner
request path; all vehicle profiles keep `pullover.enabled: false`. The in-lane stop remains
the selected fallback whenever a pull-over gate fails. Startup requires the planning
simulator attestation before any pull-over route action.

Simulation profile: `config/sim_ev_classifier.yaml`.

## What it does

SRMs arrive over the network, without a range limit. Instead of "any SRM within 100 m",
each emergency vehicle is tracked and classified against the ego route, and only the
vehicles that matter get a response.

| Class | Meaning | Response |
|---|---|---|
| BEHIND_APPROACHING (a) | behind on the route, same direction, closing (`v_a - v_e > 0.5 m/s`) | in-lane yield when `tau = gap / v_a <= trigger_time_in_lane_s` (`trigger_mode: time`), or inside `yield_trigger_distance_m` |
| BEHIND_NOT_CLOSING | behind, not closing | none; yields only inside `classify.behind_close_yield_m` (50 m) |
| AHEAD_MOVING (b) | ahead, same direction, moving | follow limit: never overtake, keep 152.4 m |
| AHEAD_STOPPED (b') | ahead, stationary (red light, traffic), not confirmed on scene | queue stop: the front bumper stops `follow.stop_behind_unconfirmed_m` (20 m) behind its rear edge (length from the BSM size field, else 7 m); when it moves off, the follow limit applies |
| ON_SCENE (c) | stopped ahead and confirmed on scene: still (< 0.5 m/s) for 10 s, or at once with a BSM `responseType: stationary`; lights or siren on (an SRM counts as active); 30 m or more from a stop line, crosswalk or junction area; at the right edge or on a shoulder; same direction | with `move_over.enabled`: Move Over (slow down, shift or change lanes away, pass at the pass speed, or hold 15 m behind when the clearance is too small); otherwise the AHEAD_STOPPED queue stop (20 m) |
| ONCOMING (d) | ahead, opposite direction, closing | with `oncoming.enabled`: yield when the meeting time `gap / (v_a + v_e) <= trigger_time_oncoming_s`, stop biased to the right edge; otherwise the distance rule |
| WRONG_WAY (d) | opposite direction in the ego's own lane | immediate yield (any `oncoming.enabled`, any `trigger_mode`) |
| CROSSING (e') | its predicted path crosses or merges into the route ahead, arrival windows within 10 s | with `crossing.enabled`: full stop with the front bumper `crossing.entry_gap_m` before the junction entry (else `crossing.stop_margin_m` before the conflict); if even 2.5 m/s^2 cannot stop there, proceed and flag; otherwise the distance rule |
| PASSED | opposite direction, behind the ego, moving away | none |
| IRRELEVANT (e) | off the route corridor and no junction conflict | none (status only) |
| UNKNOWN_AHEAD / UNKNOWN_BEHIND | no reliable velocity, in the corridor within 150 m | conservative: hold behind / distance-rule yield |

Several vehicles: each is classified on its own. The most protective response wins
(YIELD > HOLD_BEHIND > MOVE_OVER > FOLLOW > MONITOR > NONE); velocity limits combine by minimum
through the node's single velocity-limit sender. A yield keeps its station as focus and is
released only when no vehicle asks for a yield and the focus vehicle is no longer a yield
class and is beyond `yield_release_distance_m` (plus the existing passed confirmation and
release checks).

### Route corridor

The ego route (preferred lanelets, their same-segment alternatives, predecessors back to
`relevance.lookback_m`, successors to `relevance.lookahead_m`) is one station axis
(`route_geometry.RouteCorridor`, built from `/map/vector_map` and the mission route). A
route that starts or ends at the map edge is extended straight. Positions project to
station, lateral offset and tangent; the gap is measured along the route.

Without a corridor (no map, no route, ego off the route) the classifier reports
`available: false` and the node falls back to the distance rule over the nearest station.
Nothing is ignored then.

### Hysteresis

Speed bands 1.0 / 2.0 m/s; heading 0.6 rad plus 0.15; corridor 8 m plus 2 m; beside band
5 m; closing 0.5 m/s with 0.5 m/s hysteresis; wrong-way lane band 1.6 m plus 0.6 m. A class
change must persist 0.5 s toward a more protective response and 2.0 s toward a less
protective one (1.5 s for the UNKNOWN classes).

## Inputs: observation layer, BSM and SRM adapters

Design doc section 13. The classifier consumes only `ev_input.EmergencyVehicleObservation`.
The adapters are the only code that reads raw messages.

| adapter | topic | position | heading / speed | time | other |
|---|---|---|---|---|---|
| `bsm_adapter.py` (primary) | `bsm_topic` (`/v2x/bsm`) | coreData `lat`/`long` | coreData `heading`/`speed` | `secMark` + receipt UTC minute (rollover-safe) | vehicleAlerts `lightsUse`, `sirenUse`, `responseType` |
| `srm_adapter.py` | `srm_topic` (`/v2x/srm`) | wrapper `lat`/`lon` (required, unchanged) | optional `requestor.position` heading/speed | optional `timeStamp` + `second` | intent: intersection, inBound/outBound lanes, request id |

**Field quality, per observation field:**
- `measured`: carried in the message;
- `derived`: computed by the node, either heading and speed from the position regression, or
  time = arrival time;
- `missing`: not available.

An SRM without the optional fields behaves exactly as before; its heading, speed and time
are `derived`.

**Which BSMs count (`bsm_adapter.emergency_active`):** vehicleAlerts `responseType` =
emergency AND (`lightsUse` OR `sirenUse` in use). Missing vehicleAlerts, another response
type, or lights and siren both off: ignored (no track, no yield), counted in
`input_stats.bsm.ignored_reasons` as "ignored: not active: ...". The allowlist
`monitored_station_ids` is separate (tests `[19]`, empty in real use); when empty the rule
alone decides.

**Identity and association (`ev_coordinator.py`):**
- primary: the sender's stable id (BSM TemporaryID = SRM stationID);
- fallback, always active: an unknown id (BSM rotation, or an SRM whose stationID differs
  from the BSM id) joins an existing track if it is within `input.assoc_gate_m` (5 m) of the
  track's predicted position and its heading (`assoc_heading_tol_deg`, 30) and speed
  (`assoc_speed_tol_mps`, 3) are consistent. A rotation is confirmed once the old id has
  been silent `assoc_confirm_s` (0.3 s); if the old id keeps talking the new id becomes its
  own track. The joined track keeps its identity, generation and settle state: no reset,
  re-settle or re-trigger;
- the decision is taken jointly for all unknown ids once `assoc_confirm_s` has passed:
  each is scored against every track whose id of that source has gone silent, by the
  mean distance of all its buffered samples from that track's smoothed prediction (the
  window mean moved along the same source's velocity, the measured one for a BSM), and
  pairs are assigned cheapest first, one id per track. One noisy sample cannot swap two
  vehicles, and a track that fell back to the SRM is still matched on its BSM motion;
- two distinct vehicles close together do not merge (an id still talking is never taken
  over; heading/speed must match). Offline sweep (two vehicles at 15 m/s, rotations every
  8 s, white GNSS noise per axis, 5 seeds): no noise: correct down to 0.5 m lateral / 1 m
  longitudinal; sigma 0.5 m: >= 1.5 m lateral, >= 1 m longitudinal (simultaneous
  rotations; staggered: all tested down to 0.5 m / 1 m); sigma 1 m: >= 3 m lateral, >= 2 m
  longitudinal (simultaneous; staggered: all). Closer than that, simultaneous rotations
  of two vehicles can swap their ids: the stable-id feed requirement stays;
- **adaptive gate** (2026-12-05): with a valid BSM `coreData.accuracy` (1 sigma, semi-major
  axis = worst direction; semi-minor and orientation are parsed and shown but not used)
  the gate is `clamp(assoc_gate_k * sigma, assoc_gate_min_m, assoc_gate_max_m)` (4, 2 m,
  10 m), using the larger of the track's and the new observation's accuracy. The GNSS
  noise tolerance (jump check and velocity residual) of the track's BSM tracker, and of its
  SRM tracker (no accuracy field; the same vehicle's GNSS, the track's latest BSM
  accuracy is borrowed), is `max(1 m, tracker_noise_k * sigma)` (2). A track without a BSM
  (SRM only, or no valid accuracy yet) keeps the fixed default 1 m for its SRM tracker:
  at SRM noise above about 1 m such a track has no reliable derived velocity (UNKNOWN
  class, conservative) until a BSM with an accuracy joins it. After a GNSS-jump reset the association still predicts from the last state
  before the jump (one outlier must not lose a rotation). Accuracy missing or
  "unavailable": the fixed defaults (5 m gate, 1 m tracker noise). **Conflict threshold**
  per track (round 3): `max(position_conflict_m, gate + conflict_margin_m)` (10 m; 3 m):
  it grows only with the gate (at most 13 m), so the gate is always below it and a real
  conflict is never hidden. The conflict compares the smoothed positions of both sources
  (window mean moved along the velocity): at sigma 2 m raw samples flicker around the
  threshold and delayed a real 15 m conflict by up to 7 s (smoothed: 1.0-1.9 s, 10/10
  seeds; no false conflict from noise alone). Status per track: `inputs.assoc_gate_m`,
  `gate_basis` (`bsm accuracy` / `default`), `bsm_accuracy`, `bsm_tracker_noise_m`,
  `position_conflict_m`;
- **ambiguous association prefers a split** (round 3): ambiguous = an id change while
  another track is inside the gate, more than one candidate track inside the gate, or
  another id change (or new id) within `rotation_sync_window_s` and
  `rotation_sync_radius_m` (a simultaneous rotation). Then a new track is opened instead of
  joining (event "ambiguous"); an id that is the same as the other source's (identity)
  is never ambiguous. The candidates become the new track's re-merge partners; a merge is
  blocked while a third live track is inside the gate of either or a simultaneous-rotation
  WARN involving them is younger than `remerge_persist_s`, then the normal re-merge rule
  applies. If the active yield's track falls silent this way (nothing received for
  `coast_max_s`), the yield is handed to its most threatening successor (smallest tau;
  "yield handover", not a merge, no re-trigger). Every handover is logged at INFO ("EV
  station 1023: yield station 19 -> yield handover (handover 19 -> 1023: track 19 silent
  0.6 s after an ambiguous id change; most threatening successor, tau 14.2 s)"), kept in
  the status (`yield_handover`, `handovers`: old, new, reason, tau) and shown in the stop
  factor detail ("...; handover 19 -> 1023");
- **inherited prior** (round 4): a track opened by an ambiguous id change starts from its
  predecessor's velocity (measured BSM speed/heading with 0.5 m/s 1-sigma, else the
  regression with its slope uncertainty) as a prior of its own tracker, and from the
  predecessor's settle state (age, samples, speed history): no waiting for its own
  measured speed or re-settling. Predecessor: the nearest candidate in the gate; when the
  candidates disagree (speed > `assoc_speed_tol_mps` or heading > `assoc_heading_tol_deg`)
  the one with the higher closing speed towards the ego. The prior's uncertainty grows
  1 m/s per second of age and it expires after 3 s; with too few own samples it is the
  velocity, then it is fused by inverse variance with the track's own regression, and
  ignored when the two differ by more than 3 sigma. It never delays a trigger: the prior
  alone and the own samples alone stay trigger alternatives (the most threatening wins).
  Sim-free check (sigma 2 m, 3 m lateral, simultaneous rotations every 6 s, BSM only,
  phase swept, 5 seeds): trigger offsets vs stable ids -0.2...+0.6 s (round 3 without the
  prior: up to +0.9 s). With SRMs the first triggers stay 0.3-3.3 s EARLY: they come from
  the OLD tracks, which keep only their SRM after the BSM id rotated away and derive their
  speed from the sigma 2 m SRM positions (conservative; not affected by the prior);
- **duplicate tracks** (round 4; clean-up and display only, no change to the yield or
  trigger logic): a silent track (nothing received for `coast_max_s`) whose id has a live
  successor is removed (the track an active yield is bound to stays until its handover).
  Tracks within each other's gate are grouped in the status under "ambiguous cluster (N
  tracks)" with the per-track details nested (`ambiguous_clusters`, `track_count`,
  `pruned_tracks`). The planning factor has one entry per active yield, showing the
  deciding (yield) track; a velocity limit from another track of its cluster is noted in
  that entry ("; limit 3.0 m/s") instead of a second entry. Safety cap `max_tracks` (16):
  above it a WARN, and the oldest silent track is dropped first (else the least recently
  received). Two vehicles side by side with rotating BSM ids: 2 tracks between rotations
  (4 for at most `coast_max_s` after one); with stable SRM ids each vehicle's SRM track and
  its current BSM track cannot be paired while the other vehicle is in the gate: 4 tracks
  between rotations (6 just after one);
- **coasting** (round 3): a position outlier (jump beyond the one-step tolerance) does not
  reset a source track: it coasts on the prediction for up to `coast_max_s` (0.5 s) (status
  `coasting`, flag "coasting (src)"); a sample within the one-step tolerance of the
  prediction resumes it without a reset; otherwise it resets and that sample starts the new
  generation (no empty tick). The track stays tracked: no "not tracked", no SRM-timeout
  hold, no class or generation change while coasting. The legacy (classifier off) tracker
  is unchanged (reset at once);
- **simultaneous rotation warning:** two tracks within `rotation_sync_radius_m` (30 m) whose
  ids change within `rotation_sync_window_s` (0.2 s; the time the new ids first appeared)
  log a WARN and add "simultaneous ID rotation nearby: stations A and B ..." to the
  decision flags for 10 s (`rotation_warning` in the status).

**Separation sweep with the adaptive gate (2026-12-05, offline, `ev/sep_sweep2.py`) --
SUPERSEDED (assumed join-on-rotation); re-measure with the stage-B3b measured sigma
(VEHICLE_TEST_PLAN stage B3b).** Two
vehicles at 15 m/s, BSM ids rotating every 8 s, white noise sigma per axis on every
position, the reported accuracy = sigma (adaptive) or absent (fixed 5 m gate); 5 seeds per
cell; "single" = one rotating vehicle (every 4 s) kept as one track, 10 seeds. Smallest
separation with 5/5 seeds:

| sigma | gate | single | simultaneous rotation: lateral / longitudinal | staggered (4 s): lateral / longitudinal |
|---|---|---|---|---|
| 0.5 m | fixed 5 m | 10/10 | 1.5 m / 1 m | 0.5 m / 1 m (all tested) |
| 0.5 m | adaptive (2 m) | 10/10 | 1.5 m / 1 m | 0.5 m / 1 m |
| 1 m | fixed 5 m | 10/10 | 3 m / 2 m | 0.5 m / 1 m |
| 1 m | adaptive (4 m) | 10/10 | 3 m / 2 m | 0.5 m / 1 m |
| 2 m | fixed 5 m | **5/10** | none (<= 2/5 up to 10 m) | none (3-4/5) |
| 2 m | adaptive (8 m) | 10/10 | 6 m / 4 m | 0.5 m / 1 m |

The adaptive gate does not change the minimum separation at sigma <= 1 m (the joint
assignment decides between two vehicles, not the gate); it keeps a noisy track together:
at sigma 2 m the fixed tolerances lose a single rotating vehicle in half the seeds (the
tracker's 1 m noise tolerance resets it on noise "jumps" and the 5 m gate misses).
Simultaneous rotations need roughly 3 sigma lateral and 2 sigma longitudinal; staggered
rotations are not separation-limited. Measure sigma on the vehicle (VEHICLE_TEST_PLAN
stage B3b) before relying on rotation. (Sweep from round 2, before the ambiguity rule:
there, "fail" meant a possible id swap; with the ambiguity rule closer vehicles are split
into new tracks instead, so no swap, at the cost of re-settling.)

**Fusion (`input_fusion.py`):** each source has its own clock and tracker.
- Kinematics and time come from `input.primary` (default `bsm`) while it is fresh
  (`input.fallback_after_s`, 0.5 s) and warm. Otherwise they come from the other source.
- A switch keeps the track generation and its settle state.
- **Conflict:** BSM and SRM positions more than `input.position_conflict_m` (10 m) apart set
  `position_conflict`. Persisting `input.conflict_persist_s` (1 s):
  - ids not guaranteed identical (a source linked by position): split into two tracks.
    This also applies when a conflict that started with identical ids (unreliable)
    persists after an id change (e.g. the BSM id rotated and rejoined by position): the
    track splits and the unreliable state ends. A split track left with the SRM only
    keeps triggering (two real vehicles cannot be told from one faulty source) and is
    marked "unconfirmed: SRM-only after split" (status `unconfirmed`, `flags`, factor
    detail). Split tracks whose predictions agree again (within the gate, heading and
    speed tolerances) for `input.remerge_persist_s` (2 s) merge back into the older track:
    key, class, settle and trigger state are kept (no re-trigger, no reset); the node
    follows the surviving key for an active yield;
  - ids identical: the BSM stays active but the track is UNRELIABLE. The trigger is
    evaluated on both positions and the more threatening one (smaller τ / distance) wins;
    an active yield is never released (radius release and SRM-hold timeout grant are
    withheld) until the conflict resolves or the operator releases. "source conflict" is
    shown in the status (`unreliable`, `flags`) and in the planning factor detail. During
    a conflict the detail shows every position and the one driving the decision (the most
    threatening), e.g. "ambulance 19 behind, 120 m (used: SRM) / BSM 135 m, tau 8.0 s,
    source conflict" (status `position_sources`); without a conflict the short
    single-distance text. The status always carries per-source values
    (`inputs.sources.<bsm|srm>.values`: distance, s_rel, tau, speed, heading, velocity
    source) next to the per-source quality flags.
- **Measured kinematics:** a measured speed/heading has priority (J2735 8191 / 28800 =
  missing). The derived values (position regression) are a consistency check: a
  disagreement > `input.kin_speed_tol_mps` (3) or `input.kin_heading_tol_deg` (30) for
  `input.kin_persist_s` (1 s) flags `kinematics_inconsistent`. While flagged, the class
  follows the position-derived motion (a wrong reported heading must not make an
  approaching vehicle IRRELEVANT) and the trigger also evaluates the measured kinematics:
  the more conservative result (higher closing speed) wins. No heading is derived below `classify.min_speed_for_heading_mps` (1.0): the
  measured or last valid heading is used. An SRM without kinematics keeps the derived
  values.
- **SRM position:** classifier mode uses J2735 `requestor.position` when present, else the
  wrapper `lat`/`lon` (`fields.position.field` in the status). Both present and more than
  `input.srm_mismatch_m` (5 m) apart: unreliable, as for an identical-id conflict. The
  legacy mode (classifier off) uses the wrapper, unchanged.
- SRM intent is kept as data only; no logic uses it yet (future: crossing and turn
  prediction).

**Feed requirements:**
- **BSM, 10 Hz:**
  - coreData with `id` = the vehicle's SRM stationID;
  - `secMark`, `lat`, `long`, `elev`, `speed`, `heading`, `msgCnt`, and `accuracy` with a
    real 1-sigma value (or "unavailable"; it scales the association gate);
  - vehicleAlerts `lightsUse`, `sirenUse`, `responseType`.
- **Sender IDs:**
  - preferred: emergency vehicles on duty keep a **stable** temporary ID (or a mapping to
    the SRM stationID is provided);
  - if rotation is required by policy: each vehicle rotates **independently, with
    randomized timing**, never fleet-synchronized. Simultaneous rotations of two nearby
    vehicles are the ambiguous case (separation sweep above; the node now splits them
    into new tracks that must re-settle) and the node warns "simultaneous ID rotation
    nearby";
  - **hard deployment precondition for stage C3 when the BSM sigma measured in
    VEHICLE_TEST_PLAN stage B3b is above 1 m:** stable IDs OR independently randomized
    rotation timing (an explicit stage-C3 entry criterion);
  - the position association is a fallback only.
- **SRM, optional fields to request upstream:**
  - `timeStamp`/`second`/`sequenceNumber`;
  - `requestor.position.position`, `heading`, `speed`;
  - `outBoundLane`.
- **Sender clock:** UTC-synced (GNSS or NTP). Otherwise the source time is flagged as skewed
  and only relative spacing is used.

**Sim check (2026-12-04, design doc 13.7):** behind, ahead-moving and oncoming were run with
SRM only, BSM only and BSM+SRM. Each run matched the SRM-only references:
- τ at trigger within 0.12 s;
- trigger distance within 3 m;
- margin before 50 m within 0.15 s.

With BSM, the first class arrives about 0.6 s earlier, because heading and speed are
measured from the first message.

## Known limitations (accepted 2026-12-05)

Two vehicles side by side (3 m lateral) whose BSM ids rotate at the same time, position
noise sigma 2 m, ambulance behind at 15 m/s:

1. **Early triggers with SRMs present at sigma > 1 m.** The first trigger comes
   **0.3-3.3 s EARLY** compared with stable ids (offline, 5 seeds, rotation phase swept;
   BSM only: -0.2...+0.6 s). The early triggers come from the OLD tracks: after their BSM
   id rotates away they keep only their SRM, which has no speed field, so they derive the
   speed from the sigma 2 m SRM positions (16-18.3 m/s instead of 15). The inherited prior
   applies only to new tracks and does not change this. **Accepted as conservative** (an
   early yield, never a late one). Smoothing that speed would delay a trigger for a
   vehicle that is really accelerating, so it is not done. Stage 4 already requires stable
   ids or independently randomized rotation when the BSM sigma measured in
   VEHICLE_TEST_PLAN stage B3b is above 1 m.
2. **4 steady tracks with SRMs instead of 2.** Each vehicle keeps one SRM track (stable
   SRM id) and one track for its current BSM id. They are not paired while the other
   vehicle is inside the gate: the no-merge-while-ambiguous rule is kept on purpose,
   because a wrong pairing would mix the two vehicles. Sim (run e, BSM+SRM): **4 tracks
   steady**, 5-6 for about 0.5 s after a rotation, never above 6 (BSM only: 2 steady, at
   most 4). The status groups them as one "ambiguous cluster (N tracks)", the planning
   factor shows one entry per active yield, and the normal re-merge applies once the
   vehicles separate.

## SRM time, latency and clock skew

Optional J2735 fields are read when present (`timeStamp`, `second`, `sequenceNumber`,
`requestor.position.heading/speed`; see `srm_adapter.py`). Per station
(`ev_time.StationClock`):

- `srm_time_source: auto` (default): source time when present; arrival time otherwise,
  flagged `no_source_time`. `source`: messages without a source time are rejected.
  `receipt`: arrival time only.
- Duplicate or older source times and repeated or backward `sequenceNumber` values are
  dropped (replay or reorder).
- With a synced host clock (`host_clock_check: auto` reads chronyc, else timedatectl;
  offset at most `host_max_clock_offset_s`), messages older than `max_srm_age_s` are
  rejected.
- Offset `o = t_receipt - t_src` over `clock_window_s`: the station clock is validated when
  `-max_future_skew_s <= o_min <= max_clock_offset_s` and the jitter is at most
  `max_latency_jitter_s`. Validated: the sample time is the arrival time minus the measured
  latency. Not validated: only the jitter is removed (`o - o_min`), flagged. A skew is never
  subtracted to make data look fresher than its arrival.
- `o_min` is the minimum over `delay_window_s` (default 60 s); the jitter is measured over
  `clock_window_s`. When `o_min` changes (a faster message arrives, or the old minimum leaves the
  window), the stored track samples are shifted by the change, so the speed regression never
  mixes two time bases.
- Tracks are extrapolated to now by at most `max_extrapolation_s`, including the validated latency.
- Latency monitor (status `latency_monitor`, per station and over all stations): arrival delay
  p50/p95/p99/min/max over `latency_window_s` (300 s), the rejected-as-stale count and
  `suggested_max_srm_age_s` = p99 + 0.3 s (from 100 samples). Set `max_srm_age_s` (1.0 s) to that
  once the delay was measured on the real link.

## Trigger timing

- `trigger_time_in_lane_s` (default 15 s): tau threshold for the in-lane stop. Sweep 2026-12-03
  (sim, ego 5/11 m/s, ambulance 10/15/20 m/s): the smallest tested tau that stops the ego at least
  2 s before the ambulance is within the planner's `critical_distance_m` (50 m) in every combination;
  tau 10 s fails at ego 11 m/s (0.66-0.93 s margin). Idle wait at 15 s: 8-12 s.
- `trigger_time_oncoming_s` (default 15 s): meeting-time threshold `gap / (v_a + v_e)` for the
  oncoming stop. Sweep 2026-12-04 (sim, tau 8-20 s, ego 5/11 m/s, ambulance 10/15/20 m/s): 12 s is
  the smallest tau that stops the ego at least 2 s before the ambulance is within 50 m in every
  combination (worst margin 4.0 s, ego 11 / ambulance 20); 10 s fails at ego 11 m/s (1.3-1.6 s).
  15 s keeps a worst margin of about 9 s for SRM latency and faster ambulances; idle wait 11.7-19.4 s.
  The right shift starts `oncoming.shift_lead_s` (8 s) earlier, at 23 s.
- `trigger_time_pullover_s` (sim profile, currently 75 s): pull-over admission threshold.
  A pull-over starts only for an allowed yield class with an eligible, unoccupied shoulder
  inside `pull_over.max_shoulder_distance_m` and enough time to complete before the native
  critical distance. Otherwise the in-lane stop waits for `trigger_time_in_lane_s` (15 s).
  Admission reserves the planner's forward goal-refinement window as well as
  approach, braking, maneuver and safety time. The measured simulation sweep is
  recorded in design document section 15.
- `trigger_hysteresis_s` (2 s): an active time trigger holds until tau exceeds the threshold by this.
- Settling gate: a new track can start a tau or oncoming meeting-time trigger only when it is at least
  `min_track_age_s` (1 s) old, has `min_track_samples` (5) and the speed standard deviation over
  `speed_spread_window_s` (1 s) is at most `speed_std_max_mps` (1.5 m/s). Status `track.settle`
  shows `settling` and what it waits for. The distance backstop and WRONG_WAY are not gated; an
  active trigger is never withdrawn by the gate.
- `late_detection` (status, per track): the first classification already met the trigger.

## Oncoming ODD guard

The ODD has no divided roads. Every route lanelet is classified from lanelet2 geometry
(`RouteCorridor.divided_status`):
- **undivided:** the opposite lanelet's left bound is within `oncoming.max_undivided_gap_m`;
- **divided:** a larger gap, or a barrier line type;
- **no_opposite:** no opposite lanelet alongside.

When an ONCOMING or WRONG_WAY vehicle is tracked while the ego is on a divided or
no_opposite segment, the node logs `WARN outside ODD: divided road ...` (status
`ev_classifier.odd_warning`) and still applies the undivided yield.

## Parameters

See `config/sim_ev_classifier.yaml` for every parameter with its value; defaults in
`ev_node.ev_defaults()`. Main ones: `ev_classifier.enabled`, `monitored_station_ids`
(empty: all), `trigger_mode`, `trigger_time_in_lane_s`, `trigger_time_oncoming_s`, `trigger_time_pullover_s`,
`oncoming.enabled`, `oncoming.shift_lead_s`, `crossing.enabled`, `crossing.entry_gap_m`, `crossing.response_time_s`, `crossing.clear_m`,
`crossing.hold_max_s`, `follow.*`, `classify.*`, `relevance.*`, `settle` parameters, the time parameters above
(`delay_window_s`, `latency_window_s`, `max_srm_age_s`), the inputs `bsm_topic`, `input.bsm.enabled`,
`input.srm.enabled`, `input.primary`, `input.fallback_after_s`, `input.position_conflict_m`,
`input.conflict_persist_s`, `input.srm_mismatch_m`, `input.assoc_gate_m`, `input.assoc_heading_tol_deg`,
`input.assoc_speed_tol_mps`, `input.assoc_confirm_s`, `input.kin_speed_tol_mps`, `input.kin_heading_tol_deg`,
`input.kin_persist_s`, `classify.min_speed_for_heading_mps`. Vehicle:
`config/vehicle_shadow.yaml` (passive, the default of `vehicle.launch.py`) and
`config/vehicle_in_lane_stop.yaml` (`mode:=in_lane_stop authorize_active:=in_lane_stop`, longitudinal
only); `vehicle_native_pull_over.yaml` keeps the classifier off (SRM only, legacy radius, no BSM
subscription). The former `vehicle_ev_classifier.yaml` was merged into the in-lane profile with
lateral bias, multilane and lane change disabled (2026-12-10).

## Status

`/v2x/emergency_yield/status` field `ev_classifier`:
- `available`, `focus_station`, `trigger`, `clear`, `velocity_limit_mps` and its source,
  `odd_warning`, `host_clock`;
- per track: class, candidate, response, `tau_s`, `s_rel_m`, `d_lat_m`, `v_along_mps`,
  time mode and flags, `late_detection`, follow limit, crossing data, class history;
- per track `inputs`:
  - `active` source, `switches`;
  - `fields`: for each field its source, its quality and, for heading and speed, the
    estimator used;
  - per source: age, fresh/warm, quality, flags and a time summary;
  - `position_conflict`, `intent`;
- `input_stats`: per source accepted / rejected / ignored, reject counts by reason, last reject;
  `rejected_by_source`.

Class transitions are logged (`EV station N: OLD -> NEW (reason)`).

## Junction stop (CROSSING) clearance

The junction stop is a full stop (velocity limit 0 at a target station), not a crawl. Target:
the front bumper `crossing.entry_gap_m` (1 m) before the junction entry while the ego is still
before that point; otherwise the front bumper `crossing.stop_margin_m` before the conflict.
Junction entry (`RouteCorridor.junction_entry` / `stop_target`), first match within 50 m before
the conflict:
1. the last mapped stop line (ref_line of a traffic light, traffic sign or right-of-way element,
   or a road-marking stop line);
2. else the start of the last crosswalk (crosswalk lanelet);
3. else the boundary of the junction area: where the route centreline enters a conflicting
   lanelet (lanelet2 `conflicting`), a `turn_direction` left/right lanelet or an
   `intersection_area` polygon. `straight` is not used: edney_fhwa tags every road lanelet
   `straight`.
No match: the conflict margin point. A stop target is never inside a crosswalk or the junction
area: a target that falls inside one moves to `crossing.entry_gap_m` before it (repeated for
adjacent areas), and never past `conflict - entry_gap_m`. Status `crossing.target`:
`stop_line`, `crosswalk`, `junction_area` or `conflict_margin`. Junction inventory of the
maps and the approaches that need a stop line: `~/ev_classifier_work/junctions.md` (sim tools).

The limit is the largest speed that still stops at the
target after `crossing.response_time_s` (1.5 s): `v*t + v^2/(2a) <= d`, `a` =
`follow.comfort_decel_mps2`. Sim 2026-12-04: with the plain `sqrt(2 a d)` profile the planner lagged
the falling limit by 1-2 m/s and the ego passed the margin point at 4.5 m/s. The front offset is
`planning_factors.base_link_to_front_m`.
The stop is dropped as infeasible only when the ego cannot stop before the conflict point itself at
`follow.max_decel_mps2`; an ego that is late for the target keeps braking, and a
standing ego (< 0.3 m/s) always holds. Once CROSSING, the last conflict (and junction entry) is
kept after the ambulance's predicted path stops meeting the corridor, until the ambulance is
`crossing.clear_m` (8 m) laterally clear of the route centreline, the ego is past the conflict, or
`crossing.hold_max_s` (10 s) has passed. Sim 2026-12-03: without this the
limit was dropped while the ambulance was still in the ego lane, 16 m ahead of the ego.

## Following after an overtake

The follow limit is `v = sqrt(v_a^2 + 2 a (s - d_min))` (`d_min = follow.min_follow_distance_m`,
152.4 m). Below `d_min` that law gives 0, which in the sim held the ego at 0-1.8 m/s for tens of
seconds after the ambulance passed. It is floored at `v_a * s / d_min`: the ego stays below the
ambulance speed while the gap is short, so the gap keeps opening, and the limit rises smoothly
to `v_a` at `d_min` and above. The ambulance speed estimate is kept across class changes
(BEHIND -> AHEAD), so the limit does not restart from a fresh, unsettled track.

## Queue stop behind a stopped vehicle (`follow_policy.stop_limit_behind`)

A stopped emergency vehicle ahead that is not confirmed on scene (AHEAD_STOPPED, and
ON_SCENE while `move_over.enabled` is false) is treated like a queue at a red light: the
ego's front bumper stops `follow.stop_behind_unconfirmed_m` (20 m) behind the vehicle's
rear edge. The rear edge is `s_rel - L/2`, where `L` is the BSM `size.length` or else
`follow.stopped_default_length_m` (7 m). The front bumper offset comes from
`planning_factors.base_link_to_front_m`. The limit is the junction-stop profile
`v*t_r + v^2/2a <= gap` (`t_r = follow.response_time_s` 1.5 s, `a` = comfort deceleration),
0 below `follow.min_speed_mps`. It replaces the earlier hold at 152.4 m
(`min_follow_distance_m`), which stopped the ego far behind a red light. When the vehicle
moves (AHEAD_MOVING), the follow law below applies. UNKNOWN_AHEAD (no reliable velocity) is
still held at 152.4 m.

A published 0 m/s stays 0 until the limit reaches 1 m/s (`standstill_latch`, README
"Velocity limit ownership"): at standstill BSM noise toggled the limit between 0 and
0.5 m/s, and after one such step Autoware's velocity smoother lost the stop.

Sim (2026-12-05, edney_fhwa, BSM accuracy 0.3 m, ambulance restarts at 8 m/s):

| scenario | stop: ego front to vehicle rear | at standstill | restart |
|---|---|---|---|
| red light (lateral -0.9 m) | 20.5 m | 0 m/s held (latched) | ego moves 2.6 s after the ambulance, follows; the gap opens 28 -> 110 m |
| mid-lane (lateral 0 m) | 19.2 m | 0 m/s held (latched) | ego moves 2.3 s after the ambulance, follows |

Before the latch (first red-light run on 2026-12-05) the ego drove off 5 s before the
restart and passed the stopped ambulance at up to 8 m/s.

## Phase 2 responses (oncoming, wrong way)

ONCOMING (undivided road, `oncoming.enabled`) and WRONG_WAY stop in the lane and publish a
right shift on the behavior path planner `input/lateral_offset` (`oncoming.right_bias_*`,
capped by the lane width: 0.3 m on the 3 m edney lanes), reset to 0 after the yield, only
if this node published it. The shift is published `oncoming.shift_lead_s` (8 s) of meeting time
before the stop trigger (settled ONCOMING/WRONG_WAY track only), so the lateral move completes
while the ego is still slowing down; without the lead the ego stopped before the shift was done. With `multilane.enabled` the node asks for the rightmost lane
first (`set_preferred_lane` RIGHT). Both appear as SHIFT_RIGHT steering factors.

## Move Over (Phase 3, `move_over.py`; design doc section 14)

Sim only: `move_over.enabled: true` in `config/sim_ev_classifier.yaml`, **false in every
vehicle profile** (`vehicle_shadow.yaml`, `vehicle_in_lane_stop.yaml`,
`vehicle_native_pull_over.yaml`); the in-lane profile refuses to start with it enabled. Disabled, ON_SCENE holds behind like AHEAD_STOPPED.

### On-scene detection (classifier)

A stopped vehicle ahead is ON_SCENE only when **all** of these hold; until then it is
AHEAD_STOPPED and the queue stop applies (front bumper 20 m behind its rear edge, see
"Queue stop behind a stopped vehicle"; status "HOLD BEHIND: stopped ambulance (not
confirmed on scene)"):

| Rule | Parameter | Default |
|---|---|---|
| still: speed below the threshold for the minimum time; 0 s when a fresh BSM reports `responseType: stationary` | `classify.onscene_speed_max_mps`, `classify.onscene_min_stationary_s` | 0.5 m/s, 10 s |
| active: BSM lightbar OR siren in use (`responseType` emergency or stationary); an SRM counts as active | | |
| at least this far from any stop line, crosswalk or junction area on the route | `classify.onscene_min_junction_dist_m` (+ `onscene_junction_hysteresis_m`) | 30 m (+5) |
| at the right edge: centre within the band of the right lane bound, beyond it, or on a `road_shoulder` lanelet | `classify.onscene_edge_band_m` (+ `onscene_edge_hysteresis_m`) | 0.75 m (+0.5) |
| same direction, on or beside the route corridor | | |

AHEAD_STOPPED -> ON_SCENE is confirmed in `escalate_confirm_s` (0.5 s), so an SRM-only scene
becomes ON_SCENE about 10.5 s after it stops. While a vehicle stands, its scene geometry
is computed from its **mean position since it stopped** (the average restarts whenever it
moves at 0.5 m/s or more), so position noise does not make the clearance flicker.

### Approach, pass, hold, resume (policy)

On-scene vehicles within `scene_cluster_gap_m` (30 m) of each other form one **scene**;
the narrowest clearance of its vehicles decides.

- **Pass speed** = min(`pass_speed_mps` 4.5, lane speed limit - `speed_reduction_mps` 9),
  floored at `min_pass_speed_mps` 1.5. edney_fhwa (40 km/h): **2.1 m/s**.
- **Slow-down** starts `max(slowdown_min_m 250, (v^2 - v_pass^2)/(2 * 1.0) + margin 30 +
  reach_before 10)` before the scene's rear edge; the limit follows
  `sqrt(v_pass^2 + 2 * 1.0 * (gap - 10))`, latched from the start.
- **Pass options**, in order:
  1. lane change LEFT (`set_preferred_lane`) to a same-direction lane not adjacent to the
     scene, when one exists and the service is available; in-lane shift after
     `lane_change_timeout_s` (12 s). Unit-tested only: no edney route has such a lane.
  2. in-lane **shift away** (behavior path planner `input/lateral_offset`, side_shift),
     published with the slow-down: min(`max_shift_m` 0.5, lane half width - ego half width
     - `shift_margin_m`) = **0.35-0.40 m** on the 3 m edney lanes (local lane width, 0.05 m steps).
  3. predicted clearance < `min_clearance_m` (1.0 m; leave at +0.2): **stop
     `stop_behind_m` (15 m) behind** the scene, status "HOLD BEHIND: insufficient clearance",
     operator warning (decided only while every scene vehicle is below `hold_still_speed_mps`
     0.5 m/s). `~/release_yield` in this state lets the ego pass at the pass speed
     with the maximum shift (logged with the operator note). No automatic timeout.
- **Clearance** = scene vehicle near edge - shifted ego near edge - `sigma_k` * sigma, where
  sigma = BSM accuracy (semi-major), else `default_sigma_m` (1.0 m); size from the BSM size
  field, else `default_width_m` x `default_length_m` (2.4 x 7.0 m).
- **Resume**: once the ego's rear is `clearance_after_m` (20 m) past the scene's front edge:
  shift back to 0 (and lane change RIGHT after option 1), the limit ramps up at
  `resume_accel_mps2` (0.5) to the lane speed limit and is then removed.
- **Scene vehicle starts moving** (>= `restart_speed_mps` 1.0): during the approach the
  Move Over ends and the classifier's rules apply (AHEAD_MOVING: follow); **while the ego
  is alongside it stops at once** (limit 0, hard) until the vehicle's rear is
  `pull_out_clear_m` (5 m) ahead of the ego's front; after the pass the normal rules apply.
  A passed scene vehicle gets no close-behind (50 m) yield while it still stands.
- Opposite-lane encroachment is **not implemented** (`encroach_opposite` must stay false;
  startup refuses true).

Factor (one entry per scene): e.g. "MOVE OVER: on-scene ambulance, 180 m, clearance 1.1 m,
pass 2.1 m/s", "MOVE OVER: scene of 2 vehicles, clearance 1.4 m, pass 2.1 m/s", "HOLD
BEHIND: insufficient clearance (0.6 m < 1 m) ...", plus a SHIFT_LEFT steering factor
("...; shift 0.40 m left"). Status: `ev_classifier.move_over` (state, text, limit_mps,
shift_m, scene: gap, clearance, sizes, sigma) and per track `on_scene` (the failing rule)
and `scene_geometry`.

Sim (planning simulator, edney_fhwa, 13 runs; design doc 14.4): the curb, shoulder, SRM-only,
size-present and two-vehicle (passable) scenes slow from 249-250 m, shift 0.35-0.40 m, pass at
<= 2.02 m/s with 1.14-2.14 m true clearance and resume (limit removed after 10 s); red light and
mid-lane stay AHEAD_STOPPED (queue stop; 152.4 m in that run, 20 m since 2026-12-05); partly blocking, size absent (default 2.4 m) and a
borderline 2.5 m fire truck hold 15.5 m behind; the operator release passes at 2.0 m/s; a restart
during the approach hands over to the follow rule, a restart alongside stops the ego until the
vehicle has pulled out. Regressions unchanged.

Move Over limitations: (1) SRM-only (sigma 1.0 m) and default-size scenes in 3 m lanes hold
unless the vehicle stands about 2.2 m or more outside the lane or sends its size; (2) pass speed
2.1 m/s on edney (35 km/h lanes: the 1.5 m/s floor); (3) lane change unit-tested only; (4)
right-side scenes only; (5) no opposite-lane encroachment; (6) an unconfirmed stopped vehicle
is queued 20 m behind its rear edge (before 2026-12-05: 152.4 m); (7) the clearance hold has no timeout (operator release only).

**Feed requirement for any vehicle Move Over stage (hard requirement).** The BSMs of the
scene vehicle MUST carry `coreData.accuracy` (semi-major axis) and `coreData.size` (width
and length). Without them the policy uses sigma 1.0 m and a 2.4 m default width, and in
3 m lanes (edney) every partly-in-lane scene becomes a clearance hold instead of a pass.
This is a precondition for enabling `move_over.enabled` on the vehicle, not a tuning item.
The pass speed formula (2.1 m/s on edney, the 1.5 m/s floor plus the clearance term) is
tuned only in the sim and needs tuning on real roads (VEHICLE_TEST_PLAN).

Parameters: the `move_over.*` block of `config/sim_ev_classifier.yaml` (all declared node
parameters, including `hold_still_speed_mps`) and `classify.onscene_*`.

## Planning factors and RViz walls (`planning_factors.py`)

Every tick the node publishes `/planning/planning_factors/v2x_emergency_yield`
(`autoware_internal_planning_msgs/PlanningFactorArray`, module `v2x_emergency_yield`): one STOP
factor while its own moderate stop is requested or held, and one SLOW_DOWN (limit > 0) or STOP
(limit 0) factor for its own velocity limit; `factors: []` otherwise. Each factor has the stop pose
(first zero-velocity trajectory point ahead, else the braking-distance point at
`planning_factors.braking_decel_mps2`, else the ego pose at standstill), its arc-length distance,
the target velocity, a `detail` reason (for example `ambulance 19 behind, 120 m, tau 12.0 s`) and a
safety factor with the ambulance position. `/v2x/emergency_yield/virtual_wall` (`MarkerArray`)
draws the same as Autoware-style walls (red stop, yellow slow-down, text
`v2x_emergency_yield (<detail>) [APPROACHING|STOPPED]`, ambulance marker and line), with DELETEALL
first and a 1 s lifetime. APPROACHING/STOPPED uses the AD API rule (stopped >= 1 s within 1 m) and
is also in the status (`planning_factors`). Observation only (`execute_actions: false`): no stop
factor. On shutdown: an empty array, or, when the own moderate stop is still held (it survives the
process), a STOP factor `...; node exited; own moderate stop still held (operator release
required)` with walls that stay until the next start.

The stock AD API (`/api/planning/velocity_factors`) does not show these factors: its aggregator has a
compiled-in topic list. The aggregator patch (README) is on the Autoware fork branch
`feature/adapi-v2x-factor` (not pushed, deployed branch untouched); with it our factors appear
with behavior `UNKNOWN` and our detail string.
RViz: add a `tier4_planning_factor_rviz_plugin/PlanningFactorRvizPlugin` display on our topic,
or a MarkerArray display on the wall topic (README snippet).


Sim-only pull-over geometry budget: `sim_ev_classifier.yaml` explicitly sets
`pull_over.localization_uncertainty_m: 0.0` for the planning simulator with
`add_measurement_noise=false` (verified via its read-only parameter service).
Moving checks still use `maneuver_sweep_margin_m + localization_uncertainty_m`;
the general uncertainty default remains 0.1 m. With that nonzero budget, the
unchanged edney/Goal Planner paths tested here were rejected and held in lane.
These simulator results do not validate a real localization system or a noisy
simulator. Every vehicle profile keeps `pullover.enabled: false`.
