# Emergency vehicle yielding coordinator

## Vehicle deployment

This package is the vehicle runtime. It has no CARLA or simulator dependency:
nothing it installs imports or references a simulator, and
`test/test_no_simulation_dependency.py` enforces that. The CARLA runner, the
simulation tools and all recorded simulation evidence live in the separate
`cuip_v2x_emergency_yield_sim` package, which must not be installed on a vehicle.

```bash
colcon build --packages-select cuip_v2x_emergency_yield
ros2 launch cuip_v2x_emergency_yield emergency_yield.launch.py vehicle_model:=<vehicle_model>
```

Vehicle HIL stages (each REQUIRES VEHICLE TEAM REVIEW and an approval commit): H2 (`H2_TEST_CARD.md`),
H2b (`H2B_SESSION_COMMANDS.md`), H3 in-lane yield at 6 m/s (`H3_SESSION_COMMANDS.md`) and PULLOVER, the native
pull-over under the Arch C layers (`PULLOVER_SESSION_COMMANDS.md`; the one profile in which native pull-over
execution may run on a vehicle clock, see ARCH_C.md §8.4). Operator scripts: `tools/vehicle/` (installed).
Speed-limited map copies: `tools/make_speed_limited_map.py`. Lane split that links a drawn road shoulder by
bound id (Autoware's rule): `tools/make_split_map.py`.

[DEPLOYMENT.md](DEPLOYMENT.md) is the vehicle deployment guide: the vehicle modes
(`vehicle.launch.py`: passive shadow by default; active in-lane stop only with
`mode:=in_lane_stop authorize_active:=in_lane_stop`), how passive and longitudinal-only
operation are enforced, required Autoware interfaces, startup order, the status schema,
and why native pull-over execution is refused on a vehicle until three Autoware-side
capabilities are validated. [VEHICLE_TEST_PLAN.md](VEHICLE_TEST_PLAN.md) is the staged
physical-vehicle plan and [VEHICLE_COMPATIBILITY_CHECKLIST.md](VEHICLE_COMPATIBILITY_CHECKLIST.md)
the read-only checks to run on the vehicle computer first. The simulation profiles and
harness are for the simulator only; no vehicle mode can select them.

Defaults are for a real vehicle and are non-actuating:

- `use_sim_time:=false`, `execute_actions:=false`, native pull-over disabled and
  in dry-run. Nothing is commanded until these are changed deliberately.
- SRM latitude/longitude are treated as true WGS84 and projected with the same
  Transverse Mercator definition as Autoware's map projector. Only
  `TransverseMercator` / `WGS84` maps are accepted; anything else is rejected.
- Vehicle dimensions come from `<vehicle_model>_description` and the Goal Planner
  limits from the installed `autoware_launch`. Pass `vehicle_info_file:=` or
  `planner_parameters_file:=` to override. If either is missing, shoulder
  screening reports `vehicle/planner limits unavailable` and stays disabled.
- The node subscribes to `/v2x/srm` (`std_msgs/msg/String`, JSON) and tracks the
  configured `station_id`. See `srm_adapter.py` for the accepted schema.

The sections below were written during simulation development. They remain as
the design record; paths to `validation/`, `scripts/run_integration.sh` and
`scripts/inspect_shoulder_runtime` now refer to `cuip_v2x_emergency_yield_sim`.

The default-disabled native pull-over lifecycle, typed Autoware routing adapter,
dry-run guarantees and current ARRIVED/clearance blockers are documented in
[NATIVE_PULL_OVER.md](NATIVE_PULL_OVER.md). Native route actions remain disabled in
vehicle profiles. This branch adds per-yield classifier pull-over to the simulator
profile only; its live simulator sweep and scenario runs are recorded in design
document section 15 before freeze.

Right-shoulder identification, footprint screening and RViz diagnostics are
available. See [SHOULDER_PULL_OVER.md](SHOULDER_PULL_OVER.md) for native Autoware
capabilities and the historical screening validation. The default and all vehicle
profiles retain the existing controlled-stop behavior; `pullover.enabled` is false
in every vehicle profile.

The legacy distance policy consumes `/v2x/srm` (`std_msgs/msg/String`). The optional
emergency-vehicle classifier consumes `/v2x/bsm` as primary input and `/v2x/srm` as
fallback, through `EmergencyVehicleObservation`. In the sim profile, each yield
selects an in-lane stop or a native shoulder pull-over from that fused observation.

## Inspected deployment (2026-10-16)

ROS 2 Humble, installed Autoware in `/home/gazi/cuip_aai_ws`, CARLA 0.9.15 at
`127.0.0.1:2950`, live map `MLKEdney/Maps/MLKEdney`.

| Purpose | Actual interface |
| --- | --- |
| Ego pose, heading, body velocity | `/localization/kinematic_state`, `nav_msgs/msg/Odometry`, map/base_link |
| Optional map diagnostics (not used by the distance policy) | `/map/vector_map`, `autoware_map_msgs/msg/LaneletMapBin` |
| Georeference agreement | `/map/map_projector_info`, `autoware_map_msgs/msg/MapProjectorInfo` |
| Route, UUID, goal, segments | `/planning/mission_planning/route`, `autoware_planning_msgs/msg/LaneletRoute` |
| Route availability | `/api/routing/state`, `autoware_adapi_v1_msgs/msg/RouteState` |
| Operation mode | `/api/operation_mode/state`, `autoware_adapi_v1_msgs/msg/OperationModeState` |
| Current planned trajectory | `/planning/scenario_planning/trajectory`, `autoware_planning_msgs/msg/Trajectory` |
| Controlled stop and release | `/control/vehicle_cmd_gate/set_stop`, `tier4_control_msgs/srv/SetStop` |
| Stop ownership, other stop requesters | `/control/vehicle_cmd_gate/is_stopped`, `tier4_control_msgs/msg/IsStopped` |
| Stop/slow-down reason (published every tick; empty `factors` when idle) | `/planning/planning_factors/v2x_emergency_yield`, `autoware_internal_planning_msgs/msg/PlanningFactorArray` (module `v2x_emergency_yield`, detail = reason) |
| RViz walls for the same (DELETEALL + 1 s lifetime) | `/v2x/emergency_yield/virtual_wall`, `visualization_msgs/msg/MarkerArray` |
| AD API reason aggregate (read only) | `/api/planning/velocity_factors`, `/api/planning/steering_factors` (`autoware_adapi_v1_msgs`); the aggregator's topic list and module map are compiled in, so our module needs a fork patch to appear there |
| Existing wall for our 0 m/s limit (read only) | `/planning/scenario_planning/velocity_smoother/virtual_wall`, `MarkerArray`, labelled with the limit sender; the moderate stop has no wall or factor |

The installed `vehicle_cmd_gate/src/moderate_stop_interface.cpp` maintains a stop
map indexed by `request_source`; aggregate stop is the OR of all requesters.
This package uses only `cuip_v2x_emergency_yield`. The active moderate-stop
acceleration was **-1.5 m/s²**. This is the supported gate stop, not an independently
computed collision-free stopping trajectory. It leaves lateral tracking to Autoware.
No raw velocity, steering, brake, engage or CARLA vehicle command is published.
Requests are asynchronous, idempotent, serialized and retried at most once per second;
unknown outcomes are awaited without issuing conflicting requests. A retry never restarts an
outstanding response or ownership deadline, and retries after a latched acknowledgment fault
are bounded (HIL_VALIDATION.md §1.3, finding F5).

The live goal planner has `goal_planner.goal_search.parking_policy=left_side`.
`/planning/cooperate_commands/goal_planner` only approves existing RTC proposals;
it is not a verified right-shoulder request-and-return interface. Route APIs
`/api/routing/{set,change}_route{,_points}` and mode change services exist but are
not used to invent a maneuver. The system MRM pull-over endpoint likewise is
not treated as proof of a safe, reversible shoulder trajectory. A mapped shoulder
count is diagnostic only. Right-side footprint, obstacle, timing, planned-path
acceptance, execution and rejoin validation would all be required before adding
shoulder execution. With sufficient time, this deployment still takes fallback
scenario 3. Scenario 1's actual shoulder motion remains unavailable.

## Coordinates and tracking

CARLA's checked source `LibCarla/source/carla/geom/GeoLocation.cpp` uses anchored
spherical Mercator (`R=6378137`, scale `cos(lat_0)`) regardless of the OpenDRIVE
`+proj=tmerc` string. The current bridge's `carla_location_to_ros_point` maps
CARLA `(x,y,z)` to ROS `(x,-y,z)`. `projection.py` inverts that existing GNSS
transform into bridge map XY, taking the origin from **live OpenDRIVE**, checking
four live `Map.transform_to_geolocation` round trips (2 cm tolerance), and checking
the active Autoware projector origin, type, datum and scale. It rejects unsupported
references. There are no hardcoded map origins or shoulder offsets. CARLA is read
once at startup for map metadata only; no actors are read or manipulated. The
installed Python `carla` 0.9.15 module must be available to `/usr/bin/python3`.
If the server/map connection fails, tracking stays disabled; restart this package
after connectivity is restored. Stop ownership survives shutdown conservatively.

Using Autoware's TM formula directly on the simulated SRM would be inconsistent
with CARLA's GNSS. This converter is explicitly scoped to this inspected CARLA
bridge, not a generic real GNSS receiver. A different bridge/map calibration or
world reload requires restarting and verifying this package; do not hot-swap a
CARLA world under an active yield.

As of 2026-10-24, the policy uses only horizontal Euclidean distance between the
fresh projected SRM position and the ego map position. Lane membership, adjacency,
heading, behind/ahead position, ambulance motion and closing speed do not gate
entry or release. A stationary ambulance or one on a side road is included. The
native C++ observer and `road_geometry.py` remain available for independent map
diagnostics and the legacy integration runner's scenario preflight. The default
launch does not start the observer; `start_map_observer:=true` enables it.

The tracker retains receipt-time watchdogs and rejects implausible position jumps.
Velocity regression remains diagnostic; a fresh position does not need four
samples, a reliable speed estimate, or a minimum ambulance speed. Duplicate ROS
timestamps are ignored and actual time reversal/gaps reacquire the position.
SRM lacks source timestamps/sequence numbers: receipt ROS time is used for sample
confirmation and monotonic wall time for transport watchdogs. Sender delay/replay
cannot be established from this format.

### Stop reason in RViz and the AD API (planning factors)

The node explains its own stops and velocity limits as a planning factor (EV_CLASSIFIER.md,
"Planning factors and RViz walls"). Autoware's stock `autoware.rviz` does not subscribe to
our topics; add either display (a ready config is used in the sim verification):

```yaml
- Class: tier4_planning_factor_rviz_plugin/PlanningFactorRvizPlugin
  Name: PlanningFactor(V2xEmergencyYield)
  Topic: {Value: /planning/planning_factors/v2x_emergency_yield, Depth: 5,
          Durability Policy: Volatile, Reliability Policy: Reliable, History Policy: Keep Last}
- Class: rviz_default_plugins/MarkerArray
  Name: VirtualWall (V2xEmergencyYield)
  Topic: {Value: /v2x/emergency_yield/virtual_wall, Depth: 5,
          Durability Policy: Volatile, Reliability Policy: Reliable, History Policy: Keep Last}
```

`/api/planning/velocity_factors` does not include our factor: the AD API aggregator
(`autoware_default_adapi_universe/src/planning.cpp`) subscribes to a compiled-in topic list
and drops unknown modules and every `detail`. No Autoware change is made by this package.
An optional 18-line aggregator patch (our topic, existing `UNKNOWN` behavior, our reason in
`detail`) is kept outside this repository, on the Autoware fork branch `feature/adapi-v2x-factor`
(sim-verified, not pushed; the fork's deployed branch is unchanged). To use it, build
`autoware_default_adapi_universe` from that branch in an overlay and source it after Autoware.
No new PlanningBehavior value is proposed.

### Inputs: BSM primary, SRM adapter (EV classifier)

**Two input modes:**

| mode | profile | inputs | trigger |
|---|---|---|---|
| classifier off (legacy) | `vehicle_native_pull_over.yaml` | SRM only (wrapper `lat`/`lon`), no BSM subscription | distance radius (100 m trigger / 150 m release) |
| classifier on | `vehicle_shadow.yaml` (passive), `vehicle_in_lane_stop.yaml` (active, longitudinal only), `sim_ev_classifier.yaml` | BSM primary (`bsm_topic`, `/v2x/bsm`) + SRM fallback and intent (`srm_topic`) | classifier (time trigger, follow, oncoming, crossing; lateral bias, multilane and Move Over in the sim profile only) with the radius as backstop |

The former stage-4 file `vehicle_ev_classifier.yaml` was merged into `vehicle_in_lane_stop.yaml`
on 2026-12-10 with every lateral and routing behaviour disabled (see DEPLOYMENT.md).

Each message passes through its adapter (`bsm_adapter.py` / `srm_adapter.py`), which
produces an `EmergencyVehicleObservation`. Each field of an observation carries a quality
flag: `measured`, `derived` or `missing`. Observations are fused per vehicle
(`input_fusion.py`, `ev_coordinator.py`).

- **Which BSMs count:** only with vehicleAlerts `responseType` = emergency AND the lightbar
  OR the siren in use. Anything else is ignored (no track, no yield; status
  `input_stats.bsm.ignored_reasons`: "ignored: not active: ..."). The station allowlist
  `monitored_station_ids` is a separate filter (tests: `[19]`; empty in real use).
- **Identity:** the sender's stable id (BSM TemporaryID = SRM stationID). Fallback, always
  active: an unknown id within the association gate of a track's predicted position,
  with a consistent heading and speed, joins that track (BSM id rotation, or an SRM id that
  differs from the BSM id). The track keeps its identity and settle state: no reset,
  re-settle or re-trigger.
- **Adaptive gate:** with a valid BSM `coreData.accuracy` (1 sigma semi-major axis) the gate
  is `clamp(input.assoc_gate_k * sigma, input.assoc_gate_min_m, input.assoc_gate_max_m)`
  (4 x sigma in [2, 10] m), and the tracker noise tolerance of the track's BSM and SRM to
  `input.tracker_noise_k * sigma` (never below 1 m; the SRM borrows the track's BSM
  accuracy). Without an accuracy (absent or "unavailable", or no BSM on the track): the
  fixed 5 m gate and the fixed 1 m tracker tolerance. The conflict threshold per track is
  `max(input.position_conflict_m, gate + input.conflict_margin_m)` (10 m; 3 m), so the gate is
  always below it and a real conflict is never hidden. Status per track:
  `inputs.assoc_gate_m`, `gate_basis`, `bsm_accuracy`, `position_conflict_m`.
- **Ambiguous association prefers a split:** an id change while another track is inside
  the gate, more than one candidate track inside the gate, or another id change nearby at
  the same time (simultaneous rotation) opens a new track instead of joining one (event
  "ambiguous"). The tracks it could belong to become re-merge partners; no merge while a
  third live track is inside the gate or a simultaneous-rotation WARN is younger than
  `remerge_persist_s`. If an active yield's track falls silent this way (nothing for
  `input.coast_max_s`), the yield follows the most threatening new track ("yield
  handover", no re-trigger): logged at INFO with both track ids, the reason and tau,
  `yield_handover` in the status, "; handover 19 -> 1023" in the factor detail.
- **Inherited prior:** a track opened by an ambiguous id change starts from the nearest
  predecessor's velocity (and uncertainty) and settle state; if the candidates disagree,
  the one with the higher closing speed. Its own samples take over (inverse-variance
  fusion, prior expires after 3 s); the prior never delays a trigger (prior alone and own
  samples alone stay trigger alternatives).
- **Duplicate tracks** (display / clean-up only): a silent track (nothing for
  `input.coast_max_s`) whose id has a live successor is removed (never the yield's track
  before its handover); tracks within each other's gate are grouped in the status as
  "ambiguous cluster (N tracks)"; the planning factor has one entry per active yield (the
  deciding track; a limit from another track of its cluster is noted in it). Safety cap
  `max_tracks` (16): WARN and drop the oldest silent track first.
- **Coasting:** a position outlier (e.g. a 15 m jump) does not reset a source track: it
  coasts on its prediction for up to `input.coast_max_s` (0.5 s) (status `coasting`, flag
  "coasting (srm)"); consistent samples resume it, otherwise it resets and the sample
  starts the new track. The track stays tracked meanwhile (no "not tracked", no SRM-timeout
  hold).
- **Simultaneous rotation:** two tracks within `input.rotation_sync_radius_m` (30 m) whose
  ids change within `input.rotation_sync_window_s` (0.2 s) log a WARN and show
  "simultaneous ID rotation nearby" in the status flags (10 s) and `rotation_warning`.
- **Source selection:** kinematics and time come from `input.primary` (default `bsm`)
  while it is fresh. After `input.fallback_after_s` (0.5 s) without it, they come from the
  other source.
- **Source conflict** (smoothed BSM and SRM positions more than the per-track threshold
  apart for `input.conflict_persist_s`, 1 s): if the
  ids are not guaranteed identical, the sources are split into two tracks. If they are
  identical, the track is UNRELIABLE: the trigger uses the more threatening position, and an
  active yield is never released while it lasts (only when the conflict resolves or by
  the operator). Status and planning factor: "source conflict". During a conflict the
  factor detail shows both positions and the one driving the decision, e.g. "ambulance 19
  behind, 120 m (used: SRM) / BSM 135 m, tau 8.0 s, source conflict"; otherwise the short
  single-distance text. The status always has per-source values
  (`inputs.sources.<bsm|srm>.values`: distance, tau, speed, heading) next to the quality
  flags.
- **After a split:** a track left with the SRM only keeps triggering (a second vehicle cannot
  be told from a faulty source) and is marked "unconfirmed: SRM-only after split" in the
  status and the factor detail. When the split tracks agree again (gate, heading, speed)
  for `input.remerge_persist_s` (2 s) they merge back into the older track: its key,
  class, settle and trigger state are kept (no re-trigger, no reset).
- **Measured kinematics first:** the BSM speed/heading (8191 / 28800 = missing) are used;
  the values derived from positions are a consistency check (> 3 m/s or 30 deg for > 1 s:
  `kinematics_inconsistent`: the class then follows the position-derived motion, and the
  trigger also evaluates the measured kinematics; the higher closing speed wins). No
  heading is derived below 1 m/s.
- **SRM position:** classifier mode uses J2735 `requestor.position` when present, else the
  wrapper `lat`/`lon`; the two are cross-checked (> 5 m: unreliable). Legacy: the wrapper.
- **Intent:** SRM intent (inBound/outBound lanes) is kept as data only.
- **Status:** per track, which source supplied which field, the ids seen and how each source
  is linked (`id` / `position`), `unreliable`, `flags`; pending associations. Rejected and
  ignored messages are counted per source and reason in `ev_classifier.input_stats`.

**Feed requirements:**
- **BSM:** 10 Hz, coreData `id`, `secMark`, `lat`, `long`, `elev`, `speed`, `heading`,
  `accuracy` (a real 1-sigma value, or "unavailable"), plus partII vehicleAlerts
  `lightsUse`, `sirenUse`, `responseType`.
- **Sender IDs:**
  - preferred: an emergency vehicle on duty keeps a **stable** temporary ID (equal to its
    SRM stationID, or a mapping is provided);
  - if policy requires rotation: each vehicle rotates **independently, with randomized
    timing**, never fleet-synchronized. Two nearby vehicles that rotate at the same moment
    become ambiguous (split into new tracks, re-settling; see the separation sweep in
    `EV_CLASSIFIER.md`); the node warns ("simultaneous ID rotation nearby");
  - **hard precondition for stage C3 when the measured BSM sigma (VEHICLE_TEST_PLAN stage B3b)
    is above 1 m:** stable IDs OR independently randomized rotation timing.
  The position association is a fallback only.
- **SRM, optional fields to request:** `timeStamp`/`second`, `requestor.position.position`,
  `heading`, `speed`, `outBoundLane`.
- **Senders:** UTC time sync on every sender.

Details: `EV_CLASSIFIER.md` ("Inputs") and design doc section 13.

### SRM age limit and latency monitor (EV classifier)

`ev_classifier.max_srm_age_s` (default 1.0 s) rejects source-timed SRMs older than that
when the host clock is synced. The status field `ev_classifier.latency_monitor` reports the
arrival delay (receipt minus source time) over `latency_window_s` (default 300 s): p50,
p95, p99, min and max, the sample count, the rejected-as-stale count (window and total)
and `suggested_max_srm_age_s` (p99 + 0.3 s, once at least 100 samples exist). Per station,
the same block is in the track's time status. **Once the delay has been measured on the
real radio link, set `max_srm_age_s` to about the p99 latency + 0.3 s.** The 1.0 s default
is a sim value, not a measured one.

## State and route handling

`IDLE → MONITORING → STOPPING → WAITING_FOR_AMBULANCE → RESUMING → IDLE`.
`yield_trigger_distance_m` (default 100 m) is the entry radius: horizontal
distance <= radius enters MONITORING from any direction, and presence confirmed
for `yield_confirmation_s` (0.5 s) requests STOP. `yield_release_distance_m`
(default 150 m) is the exit radius: fresh distance > it continuously for
`passed_confirmation_s` (2 s) authorizes clearance. Boundary equality remains
inside for both. With `pull_over.enabled` or `native_pull_over.enabled`, both
radii are replaced by that mode's own detection radius (150 m). Reentry resets clearance confirmation and reasserts a
stop if release is in progress. No time-to-arrival shortcut or direction filter
is used. Station 19 updates one position track at 10 Hz.

The existing Autoware readiness guards remain: activation requires an active
nonempty map-frame route with route state SET and autonomous control enabled.
The ego may already be stationary. Status reasons explicitly identify missing
route readiness or inactive autonomous control.

Before the first stop, the full route is copied and its meaningful contents
(UUID, start/goal, segments, modification flag) are hashed without the timestamp.
The projection metadata is also fingerprinted. This fallback never changes the mission route,
so restoration means **continue the same current route from the current pose**,
without route replay or a route API call. External route/projection/control changes latch
an inhibit for that yield. No unrelated user route is overwritten.

Release requires fresh position samples continuously outside the radius for two seconds,
one second of observed physical ego standstill, the own-source stop acknowledgement,
a valid unchanged route, active autonomous control, fresh nearby moving trajectory,
no other stop requester and a functioning stop service. Mode is never forced back
to autonomous after a user changes it. A successful release and observed removal
of the own source are required before reporting normal driving resumed. Missing
localization holds the yield. Missing SRMs never count as a radius exit; they start
the SRM-timeout hold below, which releases only through the same release checks. Map geometry and observer heartbeats are not required. This
fallback may obstruct the ambulance's lane.

Status exposes `decision_policy=distance_only`, `yield_radius_m`,
`inside_yield_radius`, `radius_clearance_confirmed`, `autonomous`, `route_ready`
and `resume_ready`. The legacy `ambulance_has_passed` flag is an alias for radius
clearance, not proof of a directional pass. Direction/TTA status fields are null
and `road_match` is empty. `normal_driving_resumed` confirms release and Autoware
readiness; physical acceleration still depends on Autoware's planner.

Shutdown never clears a stop. A restarted coordinator adopts an existing own-source
hold and inhibits automatic release because the prior route context is unknown.
External context changes, restart recovery and unresolved service outcomes require
operator investigation; there is intentionally no automatic bypass of these guards.
Run a single coordinator. `execute_actions:=false` observes/decides without service
calls. Read status before enabling actions if the scene is not yet ready.

## SRM timeout during a yield (`srm_hold.*`)

When SRMs stop arriving (`srm_timeout_s`, 1 s) while a yield is active (in-lane
stop or native pull-over), the node can no longer measure the ambulance. It
decides from the **last known ambulance state** (`srm_hold.py`): position and
velocity from the SRM track, classified against the ego heading and odometry.

| Last known state | Behaviour |
|---|---|
| Passage **confirmed for the same encounter**: last known state ahead of the ego along its heading **and** range opening by more than `min_opening_mps`, observed continuously for `passage_confirmation_s` (1.0 s) before the loss | Release after `passed_release_grace_s` (2.0 s) through the normal `RESUMING → IDLE` path. |
| Anything else: behind, beside, approaching, stationary, head-on (already passed but behind), unreliable track, never seen, a single "passed" sample, or a passage recorded for another station/generation | Protective hold. WARN every `warn_period_s` (1 s) with the remaining time; when `max_hold_s` (30.0 s) elapses the hold **escalates** (ERROR log, `srm_hold.operator_required`, event `escalated`) and keeps the stop. It is never released by the timer: communication loss is not passage. `max_hold_s <= 0` escalates immediately and holds indefinitely. |

Changed 2026-12-10: before, case 2 released through `RESUMING` when `max_hold_s`
elapsed, and one "passed" sample was enough for case 1. Both could release a stop
whose ambulance was never seen to pass. Recovery from an escalated hold is a fresh
SRM showing the ambulance beyond the release distance (normal clearance), or the
operator (`~/release_yield`, or the `reset_stop` procedure for an adopted stop);
`operator_action` in the status names the procedure. It also does so for a native
pull-over in ERROR, for an interrupted lateral maneuver, and for a `FALLBACK_STOP`
that cannot resume because its context is not verified.

- The case is fixed when the hold starts.
- A new valid SRM during the hold cancels the timeout (INFO log) and normal
  distance handling resumes; a later gap starts a full new hold.
- A grant replaces only the clearance evidence. Own stop accepted, standstill (for a
  timeout grant), unchanged route, AUTONOMOUS, valid trajectory and no context
  change are all still required; otherwise the stop stays.
- Native pull-over: a maneuver in progress continues under the hold (it no longer
  goes to ERROR on a stale SRM while localization is fresh), completes into the
  refuge, and then returns on the original mission (automatic resume) or requests
  the return (operator confirmation), exactly as after a measured pass. An in-lane
  `FALLBACK_STOP` resumes with the grant when `auto_resume_after_pass` is true.
- Passage evidence is kept per encounter (classifier station, else SRM track
  generation) while SRMs flow; it is cleared when the ambulance is no longer ahead
  and opening, and a reacquired SRM of a different encounter never inherits it.
- Status `/v2x/emergency_yield/status`: `srm_hold` (`active`, `case`,
  `release_granted`, `remaining_s`, `elapsed_s`, `reason`, `last_known_ambulance`,
  `operator_required`, `passage_basis` = `confirmed_passage` /
  `passage_not_confirmed` / `passage_of_another_encounter` / `no_passage_evidence`,
  `last_known_encounter`, `passage_confirmation_s`), `release_grant`, `hold_reason`,
  `hold_remaining_s`, and `operator_action` (`required`, `reasons`, `procedure`).

| Parameter | Default | Meaning |
|---|---|---|
| `srm_hold.passed_release_grace_s` | 2.0 | Case 1 grace. |
| `srm_hold.max_hold_s` | 30.0 | Case 2: time until the hold escalates to the operator (it is not released); `<= 0` = escalate at once. |
| `srm_hold.passage_confirmation_s` | 1.0 | How long "ahead and opening" must be observed before the loss to count as a confirmed passage. |
| `srm_hold.min_opening_mps` | 0.5 | Opening rate needed for "moving away". |
| `srm_hold.warn_period_s` | 1.0 | WARN period during the hold. |

## Operator release (`~/release_yield`)

```bash
ros2 service call /emergency_yield/release_yield std_srvs/srv/Trigger
```

- Releases from any yield state (MONITORING to WAITING, native maneuver states)
  through the normal release path; a pull-over in progress completes into the
  refuge first. A manual release may also end a stop that is still decelerating.
- ERROR, and a native FALLBACK_STOP without automatic resume, are handed to the
  operator recovery sequence (`clear_failure`).
- The station is then ignored (re-trigger suppression, below). Called with no
  yield, it only suppresses that station.
- Refused when `execute_actions` is false or actions are inhibited.
- Refused for a stop adopted after a restart, or after a route/projection/control
  context change: the release checks cannot pass there. Check the scene, stop the
  coordinator, then `ros2 run cuip_v2x_emergency_yield reset_stop --confirm-scene-clear`.
  (A coordinator that keeps running re-requests its adopted stop.)
- Move Over (sim profile only, EV_CLASSIFIER.md "Move Over"): in a clearance hold
  ("HOLD BEHIND: insufficient clearance") the call lets the ego pass the scene at the pass
  speed with the maximum in-lane shift instead; logged as "move over: OPERATOR allowed the
  pass" with the call context and the scene geometry.
- Every call is logged at WARN with state, distance, SRM age, ROS and wall time.
  `std_srvs/Trigger` carries no caller identity (`caller=unknown`); record the
  operator in the test log.

## Re-trigger suppression

After a completed yield (in-lane resume, native `COMPLETED`) or an accepted
`~/release_yield`, the same `station_id` starts no new yield until either:

- it has been seen **ahead** of the ego (positive offset along the ego heading)
  and beyond `yield_release_distance_m`, or
- no SRM has arrived from it for `retrigger.srm_silence_s` (default 10 s).

A new SRM acquisition after a short gap does not end the suppression. Without
this rule, a slow ambulance that the ego catches up with after resuming caused
a second, unnecessary yield. The suppression only hides the ambulance while no
yield is in progress. The status topic reports `retrigger_suppression`.

## Velocity limit ownership

Autoware's `external_velocity_limit_selector` keeps a table of limits per sender.
A `clear_velocity_limit` on an **empty** table makes it publish its uninitialised
limit, `max_velocity 0.0`, and the velocity smoother stops the ego with no planning
factor (seen in the planning simulator, universe 95a63318c).

- The node sends a clear **only** for a limit it published itself in this process
  (`own_velocity_limit`, status `own_velocity_limit_active`). No clear at startup.
- Shutdown (SIGINT/SIGTERM) clears the own limit only if one is active. Both
  signals have explicit handlers, because a node started in the background can
  inherit SIGINT as ignored. The first signal makes the handler ignore further
  ones, so a second SIGINT (ros2 launch plus a signal to the process group)
  cannot interrupt the shutdown. The supervisor uses the same handler.
- After an acknowledged clear both latched publishers are recreated, so a
  restarted selector cannot replay an old limit/clear pair.
- Residual risk: a limit left by a crashed (SIGKILL) process, sender
  `cuip_v2x_emergency_yield`, stays in the selector until removed. Check
  `/planning/scenario_planning/max_velocity`; if that limit is the effective one,
  publish one clear with that sender (transient_local). The entry exists, so the
  selector falls back to the next limit or its default. Never send a clear for a
  sender that has no entry.

- Standstill latch (EV classifier): once the node has published 0 m/s, it keeps 0
  until the computed limit reaches 1 m/s (`follow_policy.standstill_latch`). Stop
  limits are 0 below 0.5 m/s, and at standstill BSM position noise toggled them
  between 0 and 0.5 m/s. In the sim, after such a 0.5 -> 0 step, Autoware's velocity
  smoother kept its 0 m/s point a stop distance ahead of the ego. It does not
  re-evaluate an unchanged 0, so the ego drove off at up to 8 m/s past a stopped
  ambulance with our 0 m/s limit still in the selector. Status: `ev_classifier.zero_limit_latched`.

## Yield node watchdog (`yield_supervisor`)

A separate, minimal node, `emergency_yield_supervisor` (`yield_supervisor.py`), has
no classifier, map or planning code. It only imports `heartbeat.py`. It stops the
ego if the yield node dies while it was protecting the ego.

- **Heartbeat.** The yield node publishes `/v2x/emergency_yield/heartbeat` once per
  tick (10 Hz, std_msgs/String JSON). The payload is `seq`, `mode`, `own_stop`,
  `watchdog_stop_adopted`, `tracks` (top 3: station, class, response, distance,
  s_rel, tau; in distance mode the station and its distance), `reason` and `pid`.
  Modes, most protective first:
  - `hold`: the SRM-timeout hold of a yield (SRMs stopped while the ego yields), or,
    with no yield running, an own velocity limit (follow, queue stop, clearance hold,
    junction stop);
  - `stopping`, `waiting`, `resuming`: the in-lane yield in the policy states
    STOPPING, WAITING_FOR_AMBULANCE and RESUMING;
  - `yield_active`: a native pull-over;
  - `scene`: a Move Over approach or pass;
  - `approaching`: a yield class within twice the trigger time or the release radius;
    in distance mode, a trigger confirmation running or an SRM inside the release
    radius or closing;
  - `monitoring` and `idle`;
  - `inhibited`: actions inhibited (operator reset in progress). With `execute_actions`
    false the node reports the mode of its dry-run decisions.

  `heartbeat.py` and the supervisor are identical on the in-lane branch.
- **Loss.** A heartbeat older than `watchdog.timeout_s` (0.5 s) counts as missing.
  So does a malformed heartbeat, and a new pid while the last mode was protective
  (a restart faster than the timeout). The supervisor's response depends on the
  last mode:
  - any mode except `idle`, `monitoring` and `inhibited`: it requests a moderate
    stop through the same interface as the node (`/control/vehicle_cmd_gate/set_stop`,
    source `cuip_v2x_emergency_yield_watchdog`). It raises the alarm (ERROR log, and
    `alarm: true` on `/v2x/emergency_yield/supervisor/status`, latched) and reports
    ERROR on `/diagnostics`.
  - `idle`, `monitoring` or `inhibited`: no stop, WARN only.
  - With `execute_actions: false`: alarm and diagnostics only, never a stop.
- **Release.** The stop has no timeout. It stays until one of these happens:
  - the yield node is back (fresh heartbeat) and holds its own stop (`own_stop`, and
    the gate lists `cuip_v2x_emergency_yield`) for `watchdog.adopt_hold_s` (1 s);
  - the operator resets it (`reset_stop`, below, or
    `ros2 service call /emergency_yield_supervisor/reset std_srvs/srv/Trigger`).

  A supervisor restart finds its own source in the gate and keeps holding. Exiting
  never releases the stop.
- **Adoption.** A (re)started yield node that finds the watchdog stop in the gate
  requests its own stop in its place. It marks the context as changed (ERROR log
  "watchdog stop found in the command gate"), so its automatic release and
  `~/release_yield` are refused. Recovery is the operator sequence below.
- **Launch.** The supervisor starts first, and the yield node starts when the
  supervisor's process has started. Both have `respawn: true` with
  `watchdog.respawn_delay_s` (12 s). The supervisor is independent of the yield
  node's restarts. `watchdog.enabled: false` launches the yield node alone, with no
  respawn. The supervisor is on in every profile, including the legacy distance
  (SRM) profiles.
- **Why 12 s.** A SIGKILLed process stays in the other participants' graph until
  its DDS lease expires (Cyclone DDS 10 s). A node with the same name started inside
  that window makes Autoware's `duplicated_node_checker` report ERROR, and Autoware
  answered with an MRM comfortable stop. In the sim with a 2 s delay, the ego braked
  from 11 m/s to standstill after a kill -9 while idle. A fresh process cannot see
  the dead participant, so it cannot wait for it. Fast DDS uses a 20 s lease, so
  set the delay to 22 s there. A clean exit (SIGINT/SIGTERM) leaves no stale entry,
  but the launch still waits the same delay before restarting.
- **Diagnostics.** The supervisor publishes a `diagnostic_msgs/DiagnosticArray` on
  `/diagnostics` (name `cuip_v2x_emergency_yield: yield node watchdog`). The level
  is OK when the node is alive, WARN when the heartbeat is missing or not yet seen
  but no stop is needed, and ERROR while a stop is held or a stop request failed.
  It is not wired into MRM: Autoware's diagnostic graph has no node for it, so the
  ERROR does not change the operation-mode availability. The sim kill tests
  confirmed that the MRM state stayed NORMAL. **Later MRM integration** (not done,
  no Autoware config changed): add a diag unit matching that name to the
  `autoware_diagnostic_graph_aggregator` graph that feeds
  `/system/operation_mode/availability` (autonomous mode). An ERROR then makes
  autonomous mode unavailable and the MRM handler starts its comfortable or
  emergency stop. Decide first whether the watchdog's moderate stop or the MRM
  should own the stop: both together give two stop sources to recover from.
- **Limitation: moderate stop only.** The watchdog uses the same moderate stop as
  the node. If the node dies close to a hazard, the ego may not stop before it (a
  kill at 11 m/s took 9.0 s and 55.9 m to standstill on the Move Over approach,
  8.3 s and 51.2 m in-lane). Future item: escalate to a harder stop based on the
  distance to the last known hazard.

### Pull-over watchdog and partial-shift recovery (operator)

The heartbeat uses `pulling_over`, `on_shoulder` (including the wait on the shoulder),
and `returning`. If the node dies in any of these modes, the supervisor alarms and
requests a stop. It holds in place and never starts a return. Its own stop remains
latched after respawn; ordinary stop adoption cannot release a pull-over watchdog
hold. Check the supervisor
alarm, last heartbeat mode and scene; keep the vehicle stopped and take it out of
autonomous mode. Restore the original route only at standstill, verify the route and
local plan, then use the documented watchdog recovery sequence below. Do not clear
the supervisor stop before that verification.

If the pull-over falls back after the lateral shift has started (native `FALLBACK_STOP`,
the former run d case), it holds at the current position for the operator. Do not use
Start Planner to return automatically. `~/release_yield` and `~/clear_failure`
refuse an automatic return from this partial-shift hold. At standstill, inspect the vehicle pose, original
route and shoulder/road clearance, restore the original route under STOP mode, verify
the plan, then recover the stop as an operator action.

### Recovery after a watchdog stop (operator)

1. Check the scene: where the emergency vehicle is, whether it has passed, and
   whether the lane is clear. The supervisor status and the node's ERROR log name
   the last mode and the deciding track.
2. Take the vehicle out of autonomous driving (AD API `change_to_stop`, or manual
   control). After `reset_stop` the yield node is inhibited, and a restart takes
   `respawn_delay_s` (about 13 s). Without this step the ego drives unprotected
   during that time. In the sim kill test without this step, the ego passed a
   partly blocking scene at 11 m/s with 0.11 m clearance.
3. `ros2 run cuip_v2x_emergency_yield reset_stop --confirm-scene-clear`. It
   inhibits the node (`prepare_reset`), resets the supervisor (drops the watchdog
   stop and the alarm) and removes the node's own stop. Without a running
   supervisor it removes a leftover watchdog source directly.
4. Restart the yield node: send SIGINT to its process and the launch respawns it
   after `respawn_delay_s`, or restart the launch.
5. Wait until the heartbeat shows the new pid and a mode other than `inhibited`,
   plus a few seconds for the tracks, then check `/planning/scenario_planning/max_velocity`.
   A limit with sender `cuip_v2x_emergency_yield` left by the killed process stays
   in the selector until the new process publishes or clears its own (see
   "Velocity limit ownership").
6. Re-engage autonomous mode.

`reset_stop` waits up to 3 s for the coordinator's and the supervisor's services
before deciding that they are not running. A one-shot graph query right after its
own start missed a running coordinator in the sim. It then released the stop without
inhibiting the node, which stopped again at once.

### Watchdog sim results, EV classifier build (2026-12-05, `~/ev_classifier_work/ev/kill_*.json`)

| kill -9 while | alarm / stop in gate | ego | respawn / adoption | recovery |
|---|---|---|---|---|
| idle, 11.2 m/s | none (WARN only) | kept 11.2 m/s, no MRM | 12.9 s / - | - |
| Move Over clearance hold, 158 m to scene, 11.1 m/s | 0.51 s / 0.58 s | standstill 9.0 s, 55.9 m (about 102 m short of the scene) | 12.9 s / 14.1 s | STOP mode, reset_stop, restart; re-engaged: held 23 m behind the scene as without a kill |
| behind approach, tau 22 s | 0.45 s / 0.51 s | standstill 2.8 s, 5.5 m | 12.8 s / 14.0 s | after the pass: same sequence, drove on |

Maximum tick 16 ms, maximum heartbeat interval 113 ms (timeout 0.5 s).

### Watchdog sim results, in-lane mode

2026-12-06, in-lane branch build (`fix/in-lane-velocity-and-srm-hold`), `vehicle_in_lane_stop.yaml`, planning simulator (harness
`~/ev_classifier_work/ev/kill_run.sh`, results `ev/kill_il_kill_*.json`). Ambulance
from 160 m behind at 15 m/s (waiting: 12 m/s, so the ego waits with it still behind).

| kill -9 while | alarm / stop in gate | ego | respawn / adoption | recovery |
|---|---|---|---|---|
| idle, 11.2 m/s | none (WARN only) | kept 11 m/s, no MRM | 12.7 s / - | - |
| approaching (SRM 150 m behind, closing), 11.1 m/s | 0.46 s / 0.46 s | standstill 8.3 s, 51.2 m | 13.6 s / 13.9 s (watchdog stop adopted) | after the pass: STOP mode, reset_stop, restart, re-engage; drove on |
| stopping (own stop requested, ambulance 97 m behind), 11.1 m/s | 0.56 s / 0.56 s | standstill 8.8 s, 52.2 m | 12.8 s / 13.9 s (own stop adopted) | same |
| waiting (stopped, ambulance 24 m behind) | 0.54 s / 0.54 s | stayed stopped | 12.8 s / 14.0 s (own stop adopted) | same |

While stopping or waiting, the killed node's own stop source stays in the command
gate, so the ego stops (or stays stopped) even without the watchdog; the watchdog
adds the alarm and its own source. While approaching, only the watchdog stops the
ego. The MRM state stayed NORMAL in every run; the only ERROR on `/diagnostics` was
the watchdog's own.

## Shoulder eligibility (pull-over refuges)

The map observer (`src/map_observer.cpp`) publishes raw lanelet2 facts; the policy
is in `shoulder_rules.py` and is applied for screening and for the native bridge.

| Rule | Accepted | Rejected (`shoulder_search.candidates[].rejection_reasons`) |
|---|---|---|
| Shared road ↔ shoulder boundary (road right bound = shoulder left bound) | `line_thin` / `line_thick` with subtype `solid` or `dashed`. A solid white edge line may be crossed to yield to an emergency vehicle. | `shoulder_boundary_physical_barrier:<type>` (road_border, curbstone, guard_rail, wall, fence), `shoulder_boundary_virtual:virtual`, `shoulder_boundary_rejected_type:<type>` (keepout, stop_line, markings), `shoulder_boundary_type_not_allowed:<type>`, `shoulder_boundary_subtype_not_allowed:<type>/<subtype>`, `shoulder_boundary_type_unknown` |
| `turn_direction` of the road and the shoulder lanelet | none, `straight` | `turn_direction_left`, `turn_direction_right`, `turn_direction_unknown:<value>`; a lanelet referencing an `intersection_area`: `intersection_area_lanelet` |
| Intersection proximity (per vehicle footprint) | footprint ≥ `intersection_clearance_m` from every intersection feature | `near_intersection` when no admissible pose is left. Features: `intersection_area` polygons, stop lines, and lanelet conflict areas (overlap of two road lanelets that are not predecessor/successor/neighbours, i.e. where paths cross or merge). |
| Side road / driveway | footprint overlaps no other road lanelet | `shoulder_crossed_by_road_lanelet` |

Unchanged: subtype `road_shoulder`, native adjacency on the forward-connected
route, minimum length (`insufficient_shoulder_length`), crosswalk overlap,
full-footprint containment with 0.30 m margin (0.10 m on the road side), the
ambulance between `minimum_ambulance_distance_m` (50 m) and the 150 m radius,
obstacles, preparation/braking distance. Candidate rows also report
`samples_near_intersection`, `nearest_intersection_feature`,
`samples_crossed_by_road` and `crossing_road_lanelet_id`. Goal Planner's refined
goal must also keep the intersection clearance, or the maneuver is not accepted.

Whole left/right lanelets are not intersection features: edney_fhwa tags long
approach lanes `left` along 200 m of straight road. Before 2026-12-03 the
observer required `lane_change=yes` on the boundary and rejected any lanelet with
a `turn_direction` tag (including `straight`); on edney_fhwa that left no shoulder.

| Parameter (`pull_over.`) | Default |
|---|---|
| `allowed_boundary_types` | `[line_thin, line_thick]` |
| `allowed_boundary_subtypes` | `[solid, dashed]` |
| `rejected_boundary_types` | `[road_border, curbstone, guard_rail, wall, fence, virtual, keepout, stop_line, zebra_marking, pedestrian_marking, bike_marking]` |
| `rejected_turn_directions` | `[left, right]` (`straight` cannot be listed) |
| `intersection_clearance_m` | 10.0 |

## Build and run

The package mixes native map access and Python policy using `ament_cmake_python`.
It uses CMake for the native observer and Python installation. Explicit `--base-paths src` is needed because this nested workspace already has a root `COLCON_IGNORE`.

```bash
source /opt/ros/humble/setup.bash
source /home/gazi/cuip_aai_ws/install/setup.bash
cd /home/gazi/cuip_aai_ws/src/v2x_emergency_ws
CCACHE_DISABLE=1 colcon build --base-paths src --packages-select cuip_v2x_emergency_yield
source install/setup.bash
ros2 launch cuip_v2x_emergency_yield emergency_yield.launch.py
```

No CARLA or Autoware restart is needed. For observation only:

```bash
ros2 launch cuip_v2x_emergency_yield emergency_yield.launch.py execute_actions:=false
ros2 topic echo /v2x/emergency_yield/status
```

All thresholds and topic overrides are in `config/emergency_yield.yaml`.
`use_sim_time:=false` is the default; pass `use_sim_time:=true` in simulation. The coordinator uses a steady-clock timer,
so a paused simulation cannot hide transport timeouts. Use the same ROS domain,
RMW implementation and clock as Autoware. Do not run legacy V2X action coordinators
simultaneously. Existing non-V2X stop requesters retain their own authority.

```bash
colcon test --base-paths src --packages-select cuip_v2x_emergency_yield --event-handlers console_direct+
colcon test-result --test-result-base build/cuip_v2x_emergency_yield --verbose
```

See `INTEGRATION_VALIDATION.md` for the live integration attempt, measured speeds, recorded evidence and remaining deployment blockers. `VALIDATION.md` preserves the earlier observation-only validation record.


## Reproducible live integration and recovery

The current live result, measured speeds, acceptance criteria and remaining limits
are in `INTEGRATION_VALIDATION.md`. The updated 1,771-lanelet map passed strict
live direction/containment checks. The ambulance profile now includes calibrated
Ford engine inertia, position-based lookahead steering and road-relative static
bounds screening; collision, acceleration and lane tracking guards remain active.

The CARLA configuration also needs the mapped SPAT bridge **and** the standard
traffic-light arbiter. The old `v2i_traffic_light_status_publisher` uses IDs that do
not match this map and must not publish concurrently on the final signal topic.
The mapped bridge publishes `/perception/traffic_light_recognition/external/traffic_signals`;
the arbiter feeds `/perception/traffic_light_recognition/traffic_signals`.
For a fresh setup with neither mapped bridge nor arbiter running, use:

```bash
bash /home/gazi/cuip_aai_ws/src/v2x_emergency_ws/run_spat_lanelet_center_pass_sim.sh
```

This CARLA-specific wrapper now includes the existing arbiter launch. Inspect
`ros2 node list` first; reuse an existing chain. If only the mapped bridge/index
are already running and the arbiter is missing, source the overlays and start only:

```bash
ros2 launch cuip_v2x_scenarios spat_arbiter.launch.py
```

The final topic should have one intended publisher with the active map's light
IDs and fresh simulation stamps. This wiring preserves real live SPAT colors;
it does not force traffic signals green.

With CARLA already running, one command sources the required overlays and runs
preflight without vehicle commands:

```bash
bash /home/gazi/cuip_aai_ws/src/v2x_emergency_ws/src/cuip_v2x_emergency_yield/scripts/run_integration.sh \
  --preflight-only --output /tmp/yield_preflight
```

After preflight passes, run a live attempt:

```bash
bash /home/gazi/cuip_aai_ws/src/v2x_emergency_ws/src/cuip_v2x_emergency_yield/scripts/run_integration.sh \
  --output /tmp/yield_live_run
```

The runner first checks existing nodes and validates strict adjacent-lane map
containment and direction before route, speed or AUTO changes. Read-only preflight
never releases an existing STOP. Ambulance cleanup requires fresh valid state and
physical CARLA standstill before removal. The runner starts Autoware with the configured startup
script only if its bridge is absent, establishes a missing route from the live
road geometry when the forward path is unambiguous, requests AUTO and verifies
actual motion, snapshots the existing velocity limit, applies 20 km/h through
`max_velocity_default`, and launches only missing ambulance/yield/SRM components.
It rejects an existing ambulance actor rather than adopting or removing it. It
checks the spawned lane against the active native map before starting motion.
A completed/ARRIVED mission requires a new mission route; the runner does not
replay a completed route or move the ego back to its initial pose. If forward goal
selection encounters a fork, set a suitable long mission route using RViz's goal
tool or `/api/routing/set_route_points` before rerunning.

`events.jsonl` records continuous yield status, SRM coordinates, ROS localization,
CARLA actor positions/speeds, stop ownership, service responses and timestamps.
`result.json` has explicit scope and PASS/FAIL/NOT TESTED checks. Per-component
logs and `speed_restore.json` are retained. The runner observes physical stopping,
passing and resumed motion separately from service acceptance. A yield stop
requires the ego to be moving at the first STOP request. Resume requires both
physical autonomous movement and over one metre of displacement before evaluation. It removes only
the ambulance it spawned, stops only subprocesses it launched, restores the test
speed setting, and returns the ego to STOP on a failed test or when the initial
mode was STOP. It never commands the ego through CARLA.

For an interrupted run, first stop/remove the ambulance conflict through its own
services, or otherwise establish that the scene is clear. Then use explicit
own-source recovery (this command works even if CARLA is unavailable):

```bash
source /opt/ros/humble/setup.bash
source /home/gazi/cuip_aai_ws/install/setup.bash
source /home/gazi/cuip_aai_ws/src/v2x_emergency_ws/install/setup.bash
ros2 service type /control/vehicle_cmd_gate/set_stop
ros2 interface show tier4_control_msgs/srv/SetStop
ros2 run cuip_v2x_emergency_yield reset_stop --confirm-scene-clear
```

The real service type is `tier4_control_msgs/srv/SetStop`. Sourcing only
`/opt/ros/humble/setup.bash` does not expose this workspace-built interface and
reproduces the previously reported invalid-service-type error. The wrapper sources
the correct overlay chain.

The reset helper calls `/v2x/emergency_yield/prepare_reset` when the coordinator is
running. This latches action inhibition before waiting for any outstanding stop
RPC. It then releases only `cuip_v2x_emergency_yield`, checks the response, and
requires observed removal from `/control/vehicle_cmd_gate/is_stopped`. Unrelated
stop sources remain untouched. The coordinator stays inhibited after reset;
restart that coordinator deliberately before a new encounter. A legacy coordinator
without `prepare_reset` must first be stopped in its own terminal; the helper
refuses to race it. Recovery does not force AUTO or bypass route readiness.

Inspect normal operation with:

```bash
ros2 topic echo /v2x/emergency_yield/status
ros2 topic echo /control/vehicle_cmd_gate/is_stopped
ros2 topic echo /api/operation_mode/state
ros2 topic echo /api/routing/state
ros2 topic echo /planning/scenario_planning/current_max_velocity
```

If the runner was force-killed before automatic speed restoration, use its saved
`speed_restore.json`. Restore `previous_default` exactly when present and when no
subsequent user speed change has occurred. If `previous_default` is null, the test
created the API limit; clear only that entry through the verified selector input:

```bash
ros2 topic pub --once --qos-durability transient_local \
  /planning/scenario_planning/clear_velocity_limit \
  autoware_internal_planning_msgs/msg/VelocityLimitClearCommand \
  '{command: true, sender: api}'
```

Confirm the effective output afterward. Do not clear an API limit that another
user replaced during the test. The completed live attempt restored 11.1 m/s.
The standalone run wrapper uses a fixed known overlay chain and never sources
unrelated user shell startup files.
