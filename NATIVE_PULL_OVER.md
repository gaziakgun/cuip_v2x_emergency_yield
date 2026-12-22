# Native Autoware integration — disabled, dry-run first

**Vehicle status (2026-12-10).** Native execution is refused on a vehicle clock (`deployment.py`).
`vehicle.launch.py mode:=native_pull_over` cannot change that; `shadow_of:=native_pull_over` runs the
native profile passive and dry-run. Open blockers: the three unsatisfied capabilities in
[DEPLOYMENT.md](DEPLOYMENT.md), and return verification failing on shoulders 2006940 and 2007380 in
the cf15811 baseline as well (Goal Planner's +0.5 m goal refinement does not fit narrow refuges;
the geometry-aware feasibility change was rejected and rolled back). Evidence:
`validation/return_failure_investigation_20261210/FINDINGS.md` (workspace, not in this repository).

**Classifier integration (2026-12-07, simulator only).** The sim profile now selects
native pull-over or in-lane stopping per yield from `EmergencyVehicleObservation`
(BSM primary / SRM fallback). See [Trigger timing](EV_CLASSIFIER.md#trigger-timing)
and design section 15 for the current mode gates and validation. The historical
SRM-distance admission and clock restrictions below describe the standalone native
mode; the classifier's host-clock sim profile verifies the planning-simulator graph
before route actions. All vehicle profiles keep `pullover.enabled: false`.

Current hybrid safety additions: abort-point-bounded approach tail trimming,
cycle-plus-latency stop cutting, a validated return-horizon invariant, and live
sweep margin plus localization uncertainty. The exact-pose planning simulator
(no measurement noise) explicitly budgets 0.0 m localization uncertainty; the
general default remains 0.1 m. Scene exclusions consider all fresh BSM/SRM source
positions and identity-cluster members. Before lateral movement, lost feasibility
restores the original route at standstill and holds in lane. After a partial shift,
or a pull-over watchdog loss, recovery is operator-controlled: no automatic Start
Planner return. See [operator recovery](README.md#pull-over-watchdog-and-partial-shift-recovery-operator).


**Update 2026-11-15 (supersedes statements below that request scope is
unimplemented).** `NativeBridge.request_scope_verified()` is now computed from
runtime evidence each cycle, with no configuration override:

- *Before a request* it requires an encounter under evaluation, the same SRM
  track generation, fresh inputs, autonomous mode, route state SET with a valid
  original route identity, clean stop ownership, no unsettled routing
  transaction, a preflight-ready refuge candidate, a valid runtime context,
  planner and reroute availability and a single coordinator. Since 2026-11-16 an
  established approach side is **not** required: a confirmed SRM inside the
  detection radius is enough (distance-only admission). The approach side is
  still recorded when one is known.
- *After a request* it requires the recorded binding (session, request key, track
  generation, original mission, selected refuge, map, projection and vehicle
  limits) to still match, the request to be pending or accepted, autonomous mode
  and unchanged stop ownership.
- Each failing item is published in `native_pull_over.request_scope.reasons`.

Autoware's Goal Planner is still not told which refuge was selected. A refinement
outside the selected refuge is rejected afterwards by the route, goal, path and
trajectory checks, which lead to a protective stop. Passage is recognised for
same-direction and head-on encounters and is bound to the approach side recorded
with the request. Planner paths up to 2.5 m spacing are resampled for validation
only. Refuge plans must end at the route's refuge goal; return plans must rejoin
the remaining original route in its direction. Native execution on a vehicle
clock is refused at startup while the capabilities in `deployment.py` are
unverified; see [DEPLOYMENT.md](DEPLOYMENT.md).

**Phase 2A:** Shoulder screening now returns a deterministic candidate pool along
all remaining preferred route sections within the configured horizon. Crossing
permission, complete route connectivity, actual footprint and the unchanged
0.30 m margin are required for selection. Before a route attempt, the bridge
checks every screened candidate against native elevation and target
containment, then runs the current-plan sweep in selection order (route
distance, road id, shoulder id) and stops at the first pass; it can choose a
farther eligible shoulder when nearer ones fail. Candidates behind a passing one
report `current_plan_assessment: not_assessed_nearer_candidate_selected` (not a
rejection). One full-corridor sweep per candidate per 10 Hz cycle overran the
cycle on edney_fhwa (8 candidates), delaying SRM callbacks past `srm_timeout_s`. These checks do not establish
hypothetical planner feasibility. `planner_feasibility` describes
correlated feedback for the current owned route only. Selection is locked once a
route change is attempted; no alternative routing trial or unknown-outcome retry
is introduced. Task 5G removes external validation artifacts and shoulder
allowlists. Discovery and runtime preflight do not grant execution authority.
Phase 1.1's explicit operator resume confirmation remains required. See
[Phase 2A results and scope](validation/phase2a_20261110/REPORT.md).

The optional native coordinator preserves the current per-source controlled-stop
fallback and the Autoware map projection. It imports no CARLA
module and uses no CARLA RPC, RViz rough-goal topic, steering, brake, engage or
operation-mode service. Default operation is unchanged.

New route effects require all of: native mode enabled, dry-run disabled,
`execute_actions=true`, route actions explicitly enabled, one coordinator, a
request-scoped shoulder/route/UUID authorization, permitted native shared boundary, safe candidate
and current native plan, fresh planner/vehicle inputs, and no conflicting stop RPC.
The request-scoped planner authorization interface is not implemented; the bridge
therefore keeps native route effects disabled regardless of configuration flags.

## Verified installed API contracts

The installed `autoware_adapi_specs/routing.hpp`, `autoware_default_adapi/routing.cpp`
and generated ROS message/service classes were inspected without contacting live
services. The routing adapter's mocked tests construct the actual installed types:

| Endpoint | Type | Use |
| --- | --- | --- |
| `/api/routing/change_route_points` | `autoware_adapi_v1_msgs/srv/SetRoutePoints` | Temporary shoulder destination, while state is SET. |
| `/api/routing/change_route` | `autoware_adapi_v1_msgs/srv/SetRoute` | Exact original goal and remaining original route primitives, while SET. |
| `/api/routing/set_route` | `autoware_adapi_v1_msgs/srv/SetRoute` | Schema supported by the adapter; coordinator does not blindly use it on an unset route. |

ADAPI RouteSegment has a preferred RoutePrimitive and alternatives. Conversion
preserves all original route alternatives; it does not confuse these fields with
planning LaneletSegment's preferred_primitive/primitives schema.

**Installed restoration blocker:** ADAPI `on_state(ARRIVED)` calls
`change_stop_mode()`. Both change-route APIs reject ARRIVED; set-route requires
UNSET. A successful manual shoulder destination therefore does not demonstrate
safe autonomous return. This coordinator never clears a route or forces AUTO to
work around that lifecycle. ARRIVED, loss of autonomous mode, an unowned route,
unknown routing outcome or projection/localization change holds a protective stop
and requires investigation. A validated return procedure while route state remains
SET is required before enabling execution. No Autoware change is included.

## Lifecycle and evidence

```
NORMAL -> EVALUATING -> REQUESTING_PULL_OVER -> PULLING_OVER
       -> WAITING_FOR_AMBULANCE -> REQUESTING_RETURN -> RETURNING -> COMPLETED
```

Any unsafe condition can enter FALLBACK_STOP or ERROR. These are actual lifecycle
states in `native_pull_over.py`, not aliases for service success.

- Confirmation uses distinct fresh tracker sample times. Repeated samples cannot
  accumulate confirmation or directional clearance. Missing SRMs never prove pass.
- While PULLING_OVER, a path/trajectory verification loss shorter than
  `planner_feedback_grace_s` (0.5 s) is tolerated without advancing the maneuver
  (Goal Planner published an unverifiable plan for a single cycle on 2026-11-16);
  a longer loss still falls back. Critical distance, ownership and context checks
  run every cycle. `native_pull_over.plan_checks` in the status reports which
  path/trajectory sub-check decided each cycle (diagnostics only).
- `native_pull_over.resume_progress` in the status (2026-11-18, diagnostics
  only) reports `arrived`, `auto_resume`, `inlane_resume`, the current
  `restore_step` (RESTORING_MISSION) or `engage_step` (ENGAGING) and
  `return_anchor_id`. The RViz requirements panel displays it.
- `native_pull_over.last_failure` (2026-11-18, diagnostics only) is the
  evidence of the tick that entered ERROR or FALLBACK_STOP: the previous state,
  the reason, the input freshness reason, the node's context-change causes
  (`context_change_reasons`: map/projection/route/mode change, ROS clock jump),
  stale inputs, request-scope reasons, plan checks and the observed input
  flags. `failure_history` keeps the last five. The record does not change
  any decision.
- Operator recovery (2026-11-18): `/v2x/emergency_yield/clear_failure`
  (`std_srvs/Trigger`, called by the RViz panel button) starts the RECOVERING
  state from ERROR or FALLBACK_STOP. It is refused unless execution is live (not
  dry-run, single coordinator), localization is fresh, the ego is at standstill,
  an AUTONOMOUS ego is held by the own stop, no ambulance is inside the yield
  radius, no stop/routing call is pending or unknown, no other stop source is
  active and the original mission is known (captured for the encounter, or the
  current route when no maneuver changed it). Steps: clear the current route
  and set the remaining original mission from the ego's original-route
  lanelet (or the road beside the refuge) when the route was changed; release
  only the own hold (while AUTONOMOUS only once the node's trajectory check
  passes); engage AUTONOMOUS when not autonomous; then NORMAL. Each step
  re-checks the ambulance distance, localization and stop/routing outcomes and
  times out after `planning_timeout_s`; any failure goes to ERROR. Accepting
  the request also clears the node's sticky context-change flag of the failed
  encounter.
- Arrival (2026-11-16): Goal Planner's lateral shift ends just before its goal,
  so a pre-arrival stop is often impossible and Autoware reaches ARRIVED and STOP
  mode with the ego in the refuge. An ego with its full footprint in the refuge
  within `arrival_reach_m` (1.5 m) of the owned refuge goal has arrived: no forward
  plan is required there, the own hold is taken and WAITING_FOR_AMBULANCE accepts
  ARRIVED and STOP mode. After confirmed passage the node releases only its own
  hold (the ego cannot move: ARRIVED and not AUTONOMOUS, re-checked every tick)
  and completes. The operator restores the original mission and engages; the node
  never clears the route or re-engages.
  While parked after arrival (route ARRIVED), relative motion for passage is
  measured along the original route saved at the request, with the ego taken at
  its station on the adjoining road lanelet (the parked ego lies outside every
  road lanelet). Passage still needs the ambulance on that route corridor beyond
  the clearance radius; one that leaves the original route before that cannot
  prove passage and operator recovery is required.
- The approach until Goal Planner outputs the refuge path is bounded by
  progress (2026-11-16): it falls back if the arc to the refuge goal has not
  shrunk by `approach_min_progress_m` (1 m) within `approach_stall_timeout_s`
  (20 s), with an overall `approach_timeout_s` (180 s). A goal moved forward by
  Goal Planner restarts the progress baseline. The pull-over itself keeps the
  60 s `maneuver_timeout_s`.
  Progress is timed on the SRM sample (ROS) clock since 2026-11-18; the
  overall bound stays wall-clock.
- Approach speed (2026-11-16): at 5.4 m/s Goal Planner walked the goal forward
  and finally chose a lateral candidate half in the lane. While an issued
  pull-over request is pending/accepted and the policy is REQUESTING_PULL_OVER or
  PULLING_OVER, the node publishes Goal Planner's `pull_over_velocity` on
  `/planning/scenario_planning/max_velocity_candidates` (sender
  `cuip_v2x_emergency_yield`; Autoware's external velocity limit selector takes
  the minimum, as the MRM comfortable stop does) and clears it in every other
  state. Never in dry-run or with actions inhibited. A stale limit of this sender
  is cleared at start; exit does not clear it (like the hold).
  `approach_velocity_limit_enabled` disables it. This is an internal Autoware
  interface, not ADAPI.
- While parked in the refuge (WAITING_FOR_AMBULANCE and the automatic resume
  states), passage is geometry-free (2026-11-16: the ambulance left the mapped
  route corridor before route-relative passage could be shown): the fresh SRM
  track is beyond `yield_radius_m` in a straight line and the range opens faster
  than `parked_passage_min_opening_mps` (0.5 m/s), for `passed_confirmation_s`.
  A stationary ambulance never passes. `passage.method: parked_range_rate`.
- Automatic resume (`auto_resume_after_pass`; true in `emergency_yield.yaml`,
  false in `vehicle_native_pull_over.yaml`): after an arrival and confirmed
  passage, RESTORING_MISSION clears the ARRIVED refuge route
  (`/api/routing/clear_route`) and sets the remaining original mission
  (`/api/routing/set_route`, verified like a return route); ENGAGING releases
  only the own hold (STOP mode: the ego cannot move), waits for a verified return
  path/trajectory and `is_autonomous_mode_available`, calls
  `/api/operation_mode/change_to_autonomous`, and completes when departure on the
  original route is observed. A rejected/unknown call, a timeout, an ambulance
  back inside the radius, a lost standstill or a changed route is an ERROR that
  re-takes the hold for the operator. This removes the operator from re-engagement.
- Occupancy (2026-11-17): the SRM ambulance's own predicted path along the ego
  lane rejected the approach. Exactly one predicted object within
  `pull_over.ambulance_object_match_m` (10 m) of the fresh SRM track is excluded
  from the occupancy regions (`exclude_ambulance_from_occupancy`); none if two
  or more match or the track is unreliable. Safety against the ambulance itself
  is the SRM critical distance. The status publishes `occupancy_objects`
  (position, speed, region, distance to the SRM ambulance, excluded flag) and an
  occupancy rejection names its `intersecting_regions`.
  Since 2026-11-18 each object is a band of overlapping disks (bounding radius
  plus margin, at most half a radius apart, inflated 4 %) along its current
  position and every predicted path, instead of one disk enclosing all of them;
  `occupancy_objects[].region` reports disk count, extent and `index_range`.
- Critical distance (2026-11-18): an ambulance inside `critical_distance_m`
  (50 m) still aborts the evaluation and the approach (REQUESTING_PULL_OVER), but
  no longer an ongoing PULLING_OVER: the ego is entering the refuge on a verified
  plan and completing the stop there is safer than stopping across the lane edge
  (it aborted 2.5 m before the refuge goal). Every other PULLING_OVER check
  (path/trajectory, ownership, context, timeout) still applies each cycle.
- No re-trigger (2026-11-18): after COMPLETED, the ambulance of the completed
  encounter (same SRM acquisition, `track_generation`) inside the radius starts a
  new yield only while the range closes faster than `retrigger_min_closing_mps`
  (0.5 m/s). The passed ambulance had stopped ~145 m ahead and re-triggered an
  in-lane stop. Unknown motion or a new acquisition yields again.
- Automatic resume after an in-lane fallback (2026-11-18, `auto_resume_after_pass`):
  * Before any route request (legacy in-lane policy): the own hold is released
    without operator confirmation once the ambulance is confirmed outside the
    release radius and every release check holds (unchanged route, AUTONOMOUS,
    trajectory).
  * After a route attempt (FALLBACK_STOP on the temporary refuge route,
    2026-12-03): Autoware refuses `change_route` while AUTONOMOUS and the Goal
    Planner of that route is active ("Cannot reroute as the planner is not in
    lane following"), so the former change_route resume always ended in ERROR.
    Now, once the ego has stood still under the own accepted stop with nothing
    pending for `fallback_restore_standstill_s` (2.0 s), the fallback puts the
    original mission back in place, the same way the arrival path does:
    `clear_route`, then `set_route` with the remaining original mission from the
    ego's original-route lanelet (`return_anchor_id`), verified like a return
    route. This runs whether or not the ambulance is still close and
    independently of `auto_resume_after_pass`; the fallback is then a normal
    in-lane hold on the original route.
    The dwell exists because ADAPI's `clear_route` refuses an in-use route in
    AUTONOMOUS ("The route cannot be cleared while it is in use") until every
    twist sample of the last `stop_check_duration` (1.0 s) is below 1e-3 m/s.
    The first sim run cleared on the first standstill sample and was refused
    (2026-12-03). A refused clear with the route still SET changed nothing; it
    is retried after a fresh dwell under a new request key, at most
    `fallback_restore_clear_attempts` (3) times in total. Lost standstill or
    hold, an unknown clear outcome, a refused or unknown `set_route`, an
    unverified route or a timeout is an ERROR (operator recovery). Mode changes
    during these steps are expected, not a context change.
  * With `auto_resume_after_pass`, once the ambulance is outside the yield radius
    for `passed_confirmation_s` (distance only, like the legacy policy), ENGAGING
    waits for a verified plan on the restored route before releasing (still
    AUTONOMOUS, the release is the departure) or engages if not AUTONOMOUS, and
    completes on observed movement. No reroute is needed. An ambulance back
    inside the radius or a lost restored route is an ERROR that re-takes the hold.
    Without it, the hold stays until operator recovery.
- Return needs passage evidence: the ambulance moving away beyond the clearance
  radius. If an approach side was known at the request, the passage must be on
  the matching side; if the request was made without one (distance-only
  admission), moving away on either side counts. A stationary or untracked
  ambulance never proves passage; operator recovery is required.
- Candidate selection uses the existing forward route/map search, not fixed lanelet
  IDs. Since 2026-12-03 the shared native boundary must be a painted line of an
  allowed type (`pull_over.allowed_boundary_types`, default line_thin/line_thick,
  solid or dashed); physical barriers, virtual and unknown types are rejected. The
  earlier explicit `lane_change=yes` requirement is gone (README, "Shoulder
  eligibility"). Observer metadata adds actual shoulder centerline elevation, raw
  boundary/turn facts and the existing parking/refuge distinction. Maps are not edited.
- Before a route request, the complete published LaneletRoute (UUID, start, goal,
  segments, every alternative and goal-modification permission) is serialized into
  an immutable mission snapshot. Return trims passed prefix sections at the unique
  original road section adjoining the selected shoulder; the remaining original
  corridor and destination are preserved exactly.
- A prior refuge destination cannot be adopted as a newly discovered original
  mission after a restart. Snapshots are held in memory; there is no automatic
  restoration after process loss. Existing hold ownership stays conservative.
- The current ego footprint and current native behavior/trajectory must be safe
  before requesting a new route. The current plan is validated from the ego up to the
  screened refuge distance plus `current_plan_check_extra_m` (30 m): Autoware's
  lane path to a far mission goal can end with a short backtracking kink at that
  goal (2.70 rad yaw step seen live on 2026-11-16) that the ego never reaches.
  Leaving the refuge, the return path and trajectory are validated up to
  `return_check_horizon_m` (100 m) ahead of the ego, every cycle, and must still
  end on a route lane along its heading: the full ~300 m behavior path reached a
  0.1 rad lanelet kink on edney_fhwa whose 0.2 m validation margin blocked every
  departure (2026-12-03). While the ego drives the validated entry/exit
  (PULLING_OVER, ENGAGING, RETURNING), its live footprint is checked with the
  same `maneuver_sweep_margin_m` (0.2 m) the plan was swept with; other states
  keep 0.3 m. With 0.3 m the node rejected, without grace, the plan it had just
  accepted when the ego passed 0.25 m from an unmapped wedge at a shoulder end.
  After the request, a different published route,
  a safe modified goal, fresh behavior path and fresh trajectory must be observed.
  Service success or an old route republished with a new timestamp is insufficient.
- Behavior/trajectory footprints and swept hulls must remain in the original route
  corridor plus selected shoulder and clear supplied predicted occupancy. Sparse,
  reverse or nonfinite paths are rejected. Shoulder goals require native Z, a full
  inflated footprint, position/heading tolerance and stopped terminal velocities.
  These checks supplement, and never replace, Autoware's planners and validators.
- WAITING requires full-body shoulder containment, confirmed physical standstill
  and an acknowledged, observed own-source hold. Original stop-service semantics
  and vehicle control limits are unchanged.
- Return requires fresh same-direction mapped evidence that the ambulance is ahead
  and outside the 150 m radius for the configured confirmation interval. A route
  change is requested under the existing hold; fresh exact mission restoration and
  safe native continuation must be observed before releasing only this source.
- COMPLETED additionally requires the own release acknowledgement, observed hold
  removal, a full footprint on the original travel road, speed and actual departure
  displacement. Another source's stop is never cleared.
- A lost RerouteAvailability heartbeat means planner readiness is unknown. A fresh
  `availability=false` during execution is distinct from planner loss: it prevents
  a new routing operation, not observation of an already executing native plan.
- One asynchronous route transaction is allowed at a time. Repeated intent keys
  never resend. Timed-out or exception outcomes remain unknown; even a late success
  cannot authorize continuation or a conflicting retry. Stop release cannot race
  an unresolved route. A fallback before any route operation delegates to the
  existing unchanged-route stop/pass/release policy; a changed or uncertain route
  never does so. Reset preparation refuses an unfinished native mission/unknown RPC.

The original SRM format has no sender timestamps or sequence IDs. Receipt-time
watchdogs and distinct tracker times are retained; this does not create source
replay authentication.

## New configuration

All fields are under `native_pull_over` in `config/emergency_yield.yaml`:

- `enabled: false`, `dry_run: true`, `route_actions_enabled: false`.
- `behavior_path_topic`: native `.../behavior_planning/path_with_lane_id`.
- `planner_ready_topic`: native Behavior Path Planner `.../output/is_reroute_available`.
- `maximum_path_gap_m: 1.0` (larger gaps cannot be enabled).
- Confirmation 0.5 s, directional pass confirmation 2 s, standstill confirmation 1 s.
- Detection radius 150 m, critical distance 50 m (decision and maneuver), planning
  timeout 5 s from Goal Planner handoff (see the approach phase below),
  execution timeout 60 s, stopped threshold 0.15 m/s.
- Modified-goal tolerances: 0.5 m horizontal, 0.1 m vertical, 0.3 rad heading.
  The vertical check accepts either the shoulder centerline height or the
  route road lanelet's height at the goal's xy: Mission Planner gives the goal
  the road lanelet's z (edney_fhwa's shoulders sit up to 0.15 m below the road).
  Horizontal position and heading are never relaxed. The road height needs the
  observer's road `center3d`; without it only the shoulder height is accepted.
- Localization jump guard 2 m above displacement supported by observed motion.

### Rejected pull-over request → in-lane yield (`IN_LANE_DELEGATED`, 2026-12-10)

Observed 2026-12-09 in the planning simulator: `change_route_points` for the
refuge route was refused by Mission Planner (`ERROR_REROUTE_FAILED`, "New route
is not safe. Reroute failed."; mission_planner log: lane length 48.8 m < safety
length 50.1 m at 5.0 m/s). Autoware's `check_reroute_safety` requires
`max(v·reroute_time_threshold (10 s), minimum_reroute_length (30 m))` of common
lane ahead and is skipped below 0.01 m/s; a refusal happens before any route
change. Before this fix the bridge counted the refusal as a request-scope change,
so the generic "stale SRM/localization" check fired first and the node entered
ERROR. ERROR holds the stop indefinitely, and a coordinator restart adopts the
stop as a context change, so nothing released it automatically.

Now:

- The routing outcome carries `cause` (`explicit_rejection`, `service_unavailable`,
  `timeout`, `transport_error`, `request_build_error`), `code`, `message`,
  `dispatched`. Only `explicit_rejection` and `service_unavailable` are definitive.
- A definitive rejection of the session's own pull-over request (classifier
  pull-over mode only) is handed to the in-lane yield as `IN_LANE_DELEGATED` only
  when all of these hold: no pending/unknown routing transaction; route identity
  and version unchanged since the request; no temporary route observed; no lateral
  move started; route SET, expected route, AUTONOMOUS, valid context, planner
  ready; fresh observation of the same encounter; ego footprint inside the
  original route corridor; stop ownership clean. Any failed condition is an ERROR
  that keeps the protective hold, names the blockers (`rejection_handover`) and
  needs the operator. Unknown/timeout outcomes always go to ERROR.
- Delegation issues no route call and releases nothing. An existing own hold is
  transferred to the in-lane policy (adopted, no gap), or the in-lane trigger is
  seeded so it stops at once. The in-lane policy then owns stop and release
  (including resume confirmation). `IN_LANE_DELEGATED` ends as COMPLETED when the
  in-lane yield completes, NORMAL when the encounter ends with nothing held, and
  ERROR on any routing activity or route change meanwhile.
- Preflight screen (`native_pull_over.reroute_safety_screen`, default true):
  candidates whose distance is within `max(v·reroute_time_threshold_s,
  minimum_reroute_length_m) + reroute_safety_margin_m` (10 s, 30 m, 5 m) are
  rejected with `reroute_safety_length_not_met`, so the refused request is not sent
  in the first place. The two Autoware values are mirrored by hand from
  `mission_planner.param.yaml`; keep them in step.
- `last_failure` / `failures[]` add `routing` (request key, outcome with cause and
  message, pending/unknown keys, service readiness, original/current route ids and
  versions, temporary-route state), `handover` and `failure_class`.
- Native preflight now uses the same per-cycle timing configuration as selection
  (`timing_config_for_cycle()`, simulator dynamic timing only).

#### Fixes from closed-loop simulator validation (2026-12-10)

The planning-simulator runs of this change (`validation/rejection_recovery_20261210_0826`)
found five more defects and led to one new diagnostic. Each has a unit test in
`test/test_rejection_recovery.py`, except the corridor cache: only its result
(`inside_original_corridor`) is covered, through the real-bridge refusal test.

- **In-lane trigger seeding at handover.** While the pull-over owned the encounter,
  the in-lane trigger was withheld. After delegation the in-lane policy restarted its
  `yield_confirmation_s`, so for 252 ms nothing protective was commanded (run S2e).
  If no own hold exists to transfer, `inlane_handover()` now back-dates
  `trigger_since` by `yield_confirmation_s`, because the native path already
  confirmed the encounter. The in-lane stop is then requested on the next tick. If
  that tick no longer asks for a yield, the in-lane policy drops the seed itself.
- **FALLBACK_STOP after a definitive refusal.** In run S2f, the classifier re-check
  aborted the pull-over (→ `FALLBACK_STOP`) in the same tick that the refusal
  arrived. The refusal was then counted as a context change, so the fallback could
  never resume. In `FALLBACK_STOP`, a scope reason of exactly
  `pull_over_request_rejected` now counts as a routing outcome, not a context
  change, but only when all of the following hold:
  - the session's request was definitively rejected;
  - nothing is pending or unknown;
  - the route version is unchanged since the request;
  - no temporary route was observed.

  An unknown outcome, or any other scope reason, still invalidates the context.
- **`operator_action` for a stuck FALLBACK_STOP.** When `FALLBACK_STOP` cannot
  resume by itself because the context is not verified, the status now reports
  `operator_action.required` with the blocker and the `clear_failure`/`reset_stop`
  procedure. Before, the vehicle stood still and the status reported nothing to do.
- **Original-corridor union cache.** Computing `inside_original_corridor` re-unioned
  the road polygons every tick. The union is now cached per (map geometry, road
  lanelet set). The result is unchanged; the A/B tick timing was p95 0.169 s before
  and 0.163 s after.
- **`failure_class` after arrival.** A failure after the ego reached the refuge is no
  longer reported as a routing or maneuver failure:
  - `return_not_verified` from ENGAGING/RECOVERING (for example, the return
    trajectory failing the swept-corridor check);
  - `post_arrival_failure` from WAITING_FOR_AMBULANCE, RESTORING_MISSION or
    AWAITING_RESUME_CONFIRMATION.
- **`pullover.timing` status diagnostic.** The status reports
  `selection_predicted_timing` (this cycle's model), `static_predicted_timing` (the
  configured default) and `last_preflight` (`predicted_timing`, `from_cycle`). This
  shows that selection and preflight used the same timing model. It is diagnostic
  only.

### Approach phase until Goal Planner outputs the refuge path

A refuge is selected at least the 100 m preparation length ahead, so after the
temporary route is accepted the ego first follows a lane path. Goal Planner
activates within its request length, may refine the goal, and publishes the
refuge path only as a candidate (`/planning/path_candidate/goal_planner`) while
its decision is NOT_DECIDED; its output stays a lane stop path ("too far goal")
until the ego is within `decide_path_distance` of the pull-over start
(`decision_state.cpp`, `goal_planner_module.cpp`). During that whole phase:

- The lane path must stay on the original road (never the refuge lanelet), pass
  the same footprint, obstacle and gap checks as the refuge path, reach within
  `approach_goal_reach_m` (6 m) of the route goal, and the trajectory must pass
  its checks too. Missing evidence for longer than `planner_feedback_grace_s`
  ends in the fallback stop.
- Behavior Path Planner's lane path to an off-lane refuge goal can overshoot the
  goal's projection and double back with a flipped heading (edney_fhwa: 3
  points, +2.3 m). If the first reversed point and all later points lie within
  `approach_goal_reach_m` of the goal, the approach check validates the path up
  to that point (`plan_checks.approach_goal_tail_trimmed_points`); a reversal
  elsewhere still fails. The tail lies beyond the 10 m bound below, so it is
  never driven under the approach. The refuge path is validated in full.
- While Goal Planner decides the refuge path (DECIDING, ~1 s) it inserts a stop
  ahead of the ego. During the approach the trajectory is validated up to and
  including its first stopped point (`plan_checks.approach_trajectory_points_beyond_stop`);
  each later trajectory is validated again as the stop moves. The refuge
  trajectory is validated in full, including its stop at the goal.
- `path_from_ego` skips a next sample that lies at most 1 cm behind the ego
  (it coincides with the ego pose that replaces it). Goal Planner's refuge
  trajectory has 0.03 m segments; with the ego on a vertex the next sample read
  0.5 mm behind and the whole trajectory was rejected. A sample further behind
  is still rejected.
- Within `approach_minimum_goal_arc_m` (10 m) of the goal along a lane path,
  without the refuge path, the ego can no longer shift in: fallback stop.
- The whole approach is bounded by `maneuver_timeout_s`. If the lane path stops
  leading to the goal, the 5 s planning timeout runs again.
- All other checks (critical distance, autonomy, route ownership, context) run
  every cycle as before.
- `goal_planner_request_offset_m`, `goal_planner_deceleration_mps2` and
  `goal_planner_jerk_mps3` give an informational request-length estimate in the
  status only; it underestimates while the ego accelerates, so no decision uses it.
- When Goal Planner activates it may move the refuge goal and Mission Planner
  republishes the temporary route with the same UUID (1.93 m and 19.4 m forward
  seen live). A goal more than `goal_tolerance_m` from the requested one is
  accepted only with an observed modified-goal event for that UUID, stamped
  after the request, equal to the route goal up to floating-point rounding, with
  the full footprint inside the selected refuge, within Goal Planner's search
  window along the requested heading (`modified_goal_max_forward_m` 40 m,
  `modified_goal_max_backward_m` 20 m), and only if the ambulance timing holds
  for the refined goal (screening model; distance = last arc measured along the
  plan plus the shift from that cycle's goal along the requested heading). A goal
  at most `modified_goal_untimed_extra_m` (7.5 m, half the 5 s margin at 3 m/s)
  further forward than the last timing-proven goal (initially the screened
  request) needs no new proof; such small shifts do not move that base, so they
  cannot accumulate. Goal Planner keeps adjusting the goal by a few metres
  (-77.6 <-> -79.4) and walks it forward as the ego approaches (19.4 -> 29.3 m
  seen live). If the relative motion is unreliable (e.g. deliberately while the
  ambulance crosses an intersection) timing cannot be evaluated; that is not
  evidence of danger, so a refinement inside Goal Planner's window is accepted
  without moving the proven base. Since 2026-11-16 the timing comparison for a
  refined goal is diagnostic only (`goal_refinement.timing.reason`): it never
  rejects the refinement. Ownership, containment, the refuge window, critical
  distance and all other checks still run every cycle.

Launch overrides `native_pull_over_enabled` and `native_pull_over_dry_run` respect
YAML when omitted. Native mode starts the read-only map observer automatically.
`execute_actions=false` suppresses all native effects regardless of other options.
Native dry-run also suppresses stop/fallback/release effects even if legacy
`execute_actions=true`. It records intent and actual observations; it never fakes
an RPC success, trajectory or stopped vehicle to advance its own state machine.
No launch or activation was performed during this development task.

No record file or pre-populated shoulder ID list is used. Candidates come from
active Lanelet2 shoulders and live runtime screening. Native status distinguishes
`candidate_preflight_ready` from `candidate_verified` and `execution_authorized`.
The latter remain false while `request_scope_verified()` has no implemented
request-scoped authorization provider. There is no configuration override for
this gate. Context fingerprints are diagnostic under `runtime_context`.

Status retains existing fields and adds `native_pull_over`: state/reason,
runtime/authorization blocker, dynamic planning availability, candidate/reroute readiness,
route intent/outcome, original/owned route identity and observed route/path/
trajectory/shoulder/pass evidence. New state names replace the top-level state
only when the native extension is explicitly enabled.

## Nearby shoulders only (2026-12-03)

### Parameters (`pull_over.*`)

- `max_shoulder_distance_m` (default 4000 = off): a candidate is rejected as
  `too_far` when the start of its usable segment (shoulder start plus rear
  overhang and boundary margin, projected on the route) is further ahead of the
  ego along the route. A shoulder the ego is already beside counts as 0 m.
- `target_distance_policy`:
  * `prepare_length` (default, legacy): the target is at least
    `pull_over_prepare_length` (100 m) ahead, and the farthest admissible
    target is requested.
  * `goal_planner_request`: the target only needs room to slow from the
    current speed to the approach speed at the comfortable deceleration, plus
    Goal Planner's own request length (1.2 × stop distance at the approach
    speed + `approximate_pull_over_distance`), and the nearest admissible
    target is requested. `pull_over_prepare_length` only starts Goal Planner's
    candidate precomputation; it is not a minimum target distance.
- `approach_speed_mps` (default 3.0 = Goal Planner `pull_over_velocity`):
  the external velocity limit while the request is pending or being executed.
  0 keeps the current speed; the screening then requires the comfortable
  deceleration distance from that speed.
- No admissible candidate at trigger time: after the 0.5 s decision window the
  node goes directly to the in-lane stop. No route is requested, so the
  fallback-restore path is not involved.

### Where the 33 s went (legacy policy, run 1, 2026-12-03 00:02 bag)

| Phase | Time |
|---|---|
| SRM confirmation (EVALUATING → REQUESTING) | 0.5 s |
| Approach to the target 126 m ahead until Goal Planner's refuge path is verified | 32.4 s (100 m, 27.4 s of it at 3.0 m/s) |
| Goal Planner decision → PULLING_OVER | 0.1 s |
| Lateral maneuver until stopped in the shoulder | 11.2 s (25.8 m) |
| Total trigger → stopped | 44.3 s |

The 33 s is the prepare-length approach at 3 m/s: the target has to be at least
100 m ahead, and the approach limit holds the ego at 3 m/s for the whole of it.
With `goal_planner_request` (run e, ego at 11.1 m/s, target 94.6 m ahead):
approach 11.7 s (70.6 m, mostly decelerating), maneuver 10.5 s, total 22.8 s.

### Sweep on edney_fhwa (planning simulator, lanelet ambulance)

Setup:
- The goal is sent when the ego has driven 270 m from the start pose. With an
  initial gap of 140 m, inside the 150 m radius, the trigger is immediate.
- The ambulance drives the original route's lane centerline
  (`ambulance_path_source: lanelet`).
- Ego 5 m/s is set by a sim-only velocity-limit sender.
- Nearest usable shoulder at trigger: 2007400, with its usable start 61–68 m
  ahead (it varies with ego speed). The shoulder beside the ego (2007690) is
  too short for the timing.
- Gap = ambulance distance behind the ego along the lane when the ego has been
  stopped for 1 s; negative means it had already passed.

| ego m/s | max_shoulder_distance_m | approach | ambulance m/s | outcome | route requested | trigger→stopped s | gap when stopped m |
|---|---|---|---|---|---|---|---|
| 11 | 30 | 3.0 | 6 | in-lane stop (direct) | no | 10.1 | 139.0 |
| 11 | 30 | 3.0 | 10 | in-lane stop (direct) | no | 10.1 | 94.2 |
| 11 | 30 | 3.0 | 15 | in-lane stop (direct) | no | 10.0 | 38.6 |
| 11 | 30 | current | 6 | in-lane stop (direct) | no | 10.0 | 138.5 |
| 11 | 30 | current | 10 | in-lane stop (direct) | no | 10.0 | 94.6 |
| 11 | 30 | current | 15 | in-lane stop (direct) | no | 10.1 | 38.0 |
| 11 | 60 | 3.0 | 6 | pull over | yes | 18.6 | 117.3 |
| 11 | 60 | 3.0 | 10 | pull over | yes | 18.7 | 39.8 |
| 11 | 60 | 3.0 | 15 | pull over, ambulance passed first | yes | 18.5 | -57.4 |
| 11 | 60 | current | 6 | pull over | yes | 19.6 | 121.6 |
| 11 | 60 | current | 10 | pull over | yes | 19.7 | 36.2 |
| 11 | 60 | current | 15 | pull over, ambulance passed first | yes | 19.8 | -66.5 |
| 11 | 100 | 3.0 | 6 | pull over | yes | 19.0 | 116.7 |
| 11 | 100 | 3.0 | 10 | pull over | yes | 18.4 | 40.3 |
| 11 | 100 | 3.0 | 15 | pull over, ambulance passed first | yes | 18.7 | -62.4 |
| 11 | 100 | current | 6 | pull over | yes | 19.9 | 121.4 |
| 11 | 100 | current | 10 | pull over | yes | 19.2 | 40.0 |
| 11 | 100 | current | 15 | pull over, ambulance passed first | yes | 19.5 | -67.1 |
| 5 | 30 | 3.0 | 6 | in-lane stop (direct) | no | 5.2 | 119.9 |
| 5 | 30 | 3.0 | 10 | in-lane stop (direct) | no | 5.3 | 94.8 |
| 5 | 30 | 3.0 | 15 | in-lane stop (direct) | no | 5.2 | 63.1 |
| 5 | 30 | current | 6 | in-lane stop (direct) | no | 5.2 | 120.2 |
| 5 | 30 | current | 10 | in-lane stop (direct) | no | 5.3 | 94.8 |
| 5 | 30 | current | 15 | in-lane stop (direct) | no | 5.2 | 63.2 |
| 5 | 60 | 3.0 | 6 | in-lane stop (direct) | no | 5.3 | 119.9 |
| 5 | 60 | 3.0 | 10 | in-lane stop (direct) | no | 5.3 | 94.1 |
| 5 | 60 | 3.0 | 15 | in-lane stop (direct) | no | 5.2 | 64.3 |
| 5 | 60 | current | 6 | in-lane stop (direct) | no | 5.3 | 120.0 |
| 5 | 60 | current | 10 | in-lane stop (direct) | no | 5.2 | 95.3 |
| 5 | 60 | current | 15 | in-lane stop (direct) | no | 5.2 | 64.3 |
| 5 | 100 | 3.0 | 6 | pull over | yes | 28.8 | 46.6 |
| 5 | 100 | 3.0 | 10 | in-lane stop (fallback after request) | yes | 16.3 | 16.8 |
| 5 | 100 | 3.0 | 15 | in-lane stop (fallback after request), ambulance passed first | yes | 10.6 | -3.8 |
| 5 | 100 | current | 6 | pull over | yes | 26.4 | 60.9 |
| 5 | 100 | current | 10 | in-lane stop (fallback after request) | yes | 17.2 | 16.2 |
| 5 | 100 | current | 15 | in-lane stop (fallback after request), ambulance passed first | yes | 11.2 | -2.9 |

Findings:
- 30 m: no shoulder qualifies at this point; the node goes straight to the
  in-lane stop without a route request (10 s from 11 m/s, 5 s from 5 m/s).
- 60 m sits on the edge here: 2007400 qualifies only once the ego is within
  60 m during the confirmation, which happened at 11 m/s and not at 5 m/s.
- At 5 m/s with 100 m, the slow approach lets a 10 or 15 m/s ambulance reach
  the 50 m critical distance before the maneuver, so the node falls back to the
  in-lane stop (gap 16–17 m). The fallback-restore dwell handled it.
- Approach speed: at 11 m/s, "current" was about 1 s slower, because the
  comfortable-deceleration room pushes the target further out. At 5 m/s,
  "current" was 2.4 s faster, with a 14 m larger gap at 6 m/s.

### Is the 3.0 m/s approach limit still needed?

- Not for Goal Planner. Within its request length it decelerates the ego to
  `pull_over_velocity` (3 m/s) by itself at `maximum_deceleration`, and the
  screening already includes that distance.
- With `approach_speed_mps: 0` (current speed), the safety argument is:
  * the target is accepted only if the ego can slow from its current speed at
    the comfortable deceleration (1 m/s²) before Goal Planner's request
    length, so Goal Planner never has to brake harder than its own limit;
  * every abort (critical distance, lost plan, timing) is still an in-lane
    moderate stop;
  * the cost is a longer abort stop from a higher speed: about 60 m and 10 s
    from 11 m/s, against about 4.5 m from 3 m/s. The ambulance may therefore be
    closer when the ego comes to rest.
- 3.0 m/s keeps aborts short. It cost nothing at 11 m/s in this sweep.

### Recommendation (edney_fhwa)

- Defaults: `target_distance_policy: goal_planner_request`,
  `max_shoulder_distance_m: 100`, `approach_speed_mps: 3.0`.
  `approach_speed_mps: 0` is reasonable for slow urban driving (≤ 5 m/s).
- Supported ambulance speed with the 150 m radius:
  * Support criterion used here: the ego is stopped in the shoulder while the
    ambulance is still at least 2 s of its own travel behind.
  * Ego at 11 m/s: up to 10 m/s (gap 36–40 m at the stop). A linear estimate
    puts the limit at about 11 m/s.
  * Ego at 5 m/s: up to 6 m/s (gap 47–61 m); at 10 m/s it falls back to the
    in-lane stop. A linear estimate puts the limit at about 7 m/s.
  * 15 m/s is not supported. At 11 m/s the ambulance passed 57–67 m before the
    ego stopped.
- Trigger radius needed for 15 m/s, with the same stop times and distances
  (G − 15·t_stop + d_ego ≥ 2 s × 15 m/s):
  * ego at 11 m/s (t_stop 18.6 s, 89 m driven): about 220 m;
  * ego at 5 m/s (t_stop 26.4–28.8 s, about 79 m driven): about 350–385 m.

  The release radius must be at least the trigger radius. Without a larger
  radius, an in-lane stop is the only response that stops in time at 15 m/s
  (gap 38 m from 11 m/s, 63 m from 5 m/s), but on a single-lane road it gives
  the ambulance no lateral room.
- Lateral clearance with the lanelet ambulance, pulled over in 2007400: 3.20 m
  centre-to-centre, about 0.99 m edge-to-edge (ego half-width 1.01 m;
  generator marker 2.4 m wide).

## Validation and limits

Tests use mocked clients/futures or private-domain fixture services. No live
routing, stop, resume or vehicle-motion command is sent. The node dry-run tests
mock the entire ROS boundary and forbid importing CARLA in both projection modes.
Existing controlled-stop DDS tests retain their private loopback domain and fake
stop server; they do not contact the running simulation.

Production build and tests are isolated under `/tmp/cuip_native_pull_over.2aSDNs`:
`AMENT_CMAKE_SYMLINK_INSTALL=OFF`, `BUILD_TESTING=ON`.
The ordinary workspace install, live CARLA, live Autoware and maps are untouched.
Reproduction from the package workspace (use a fresh temporary build root):

```bash
source /opt/ros/humble/setup.bash
source /home/gazi/cuip_aai_ws/install/setup.bash
native_check_root="$(mktemp -d /tmp/cuip_native_check.XXXXXX)"
CCACHE_DISABLE=1 colcon --log-base "$native_check_root/log" build \
  --base-paths src/cuip_v2x_emergency_yield --packages-select cuip_v2x_emergency_yield \
  --build-base "$native_check_root/build" --install-base "$native_check_root/install" \
  --cmake-args -DAMENT_CMAKE_SYMLINK_INSTALL=OFF -DBUILD_TESTING=ON
source "$native_check_root/install/setup.bash"
ROS_LOG_DIR="$native_check_root/ros_logs" colcon --log-base "$native_check_root/log" test \
  --base-paths src/cuip_v2x_emergency_yield --packages-select cuip_v2x_emergency_yield \
  --build-base "$native_check_root/build" --install-base "$native_check_root/install"
colcon test-result --test-result-base "$native_check_root/build/cuip_v2x_emergency_yield" --verbose
```

Implemented: native lifecycle, immutable mission/suffix preservation, typed routing
adapter, route ownership/freshness checks, footprint/path/occupancy guards, pass
confirmation, serialized fallback/hold/release, default-off dry-run and tests.

Not demonstrated in live CARLA: the 2.8 m refuge's Pacifica dynamic clearance,
Goal/Start Planner execution, physical pull-over/standstill/pass/pull-out, and an
autonomous return procedure compatible with this deployment's ARRIVED behavior.
Execution remains disabled; successful mocked states and manual destination
acceptance are not claims of an end-to-end maneuver.

## Completed validation and file inventory

Final isolated production build passed. **176 pytest cases passed across 8 CTest
suites; zero failures, errors or skips.** This includes 118 existing cases and
58 new native lifecycle/adapter/node cases. Installed Python module hashes in the
isolated prefix match the final source. Results and the checked source/install
comparison are saved in `/tmp/cuip_native_pull_over.2aSDNs/validation_summary.json`;
JUnit files are under its `build/cuip_v2x_emergency_yield/test_results/` directory.

| Test suite | Passed cases |
| --- | ---: |
| Original policy/geometry | 63 |
| Both map-info projection modes | 4 |
| Existing shoulder screening | 27 |
| Native lifecycle, mission and geometry | 36 |
| Mocked native routing adapter | 7 |
| Mocked real node / dry-run / ownership | 15 |
| Existing runner lifecycle | 21 |
| Existing private-domain DDS stop fixture | 3 |

Durable route/mode/stop state events are checked for known state and one live
publisher, rather than incorrectly requiring periodic republication. Continuous
localization, SRM, behavior path, trajectory, map-observer and planner readiness
retain their watchdogs. The readiness subscription uses the installed native
publisher's volatile QoS. In native mode, fallback uses the native detection and
confirmation thresholds and the original stop policy directly; the earlier
optional shoulder wrapper cannot veto a critical native fallback. Legacy mode
retains its original configuration and behavior.

Added source modules:

- `cuip_v2x_emergency_yield/native_pull_over.py`: ten-state pure coordinator.
- `cuip_v2x_emergency_yield/native_mission.py`: immutable mission and route identity checks.
- `cuip_v2x_emergency_yield/native_safety.py`: footprint and path/occupancy checks.
- `cuip_v2x_emergency_yield/routing_adapter.py`: actual ADAPI types, serialized effects and dry-run ledger.
- `cuip_v2x_emergency_yield/native_bridge.py`: ROS observations, route ownership and effect boundary.

Updated integration files:

- `cuip_v2x_emergency_yield/emergency_yield_node.py`: optional native orchestration,
  default legacy fallback, reset inhibition and additive status.
- `src/map_observer.cpp`: read-only raw boundary type/subtype, turn_direction, intersection areas, stop lines and native centerline Z metadata (policy in `shoulder_rules.py`).
- `launch/emergency_yield.launch.py`, `config/emergency_yield.yaml`: default-off native overrides.
- `CMakeLists.txt`, `package.xml`: production build/test registration and dependencies.
- `README.md`, `SHOULDER_PULL_OVER.md`, `NATIVE_PULL_OVER.md`: scope and current limitations.

Added tests: `test/test_native_pull_over.py`, `test/test_routing_adapter.py`,
`test/test_native_node.py`. Existing stop adapter, projection modules, tracker,
SRM parser and core stop decision source are retained.

No map, Autoware source/parameters, vehicle-control setting, live process or normal
workspace install was modified by this development. No live route, stop, resume,
engage or vehicle-motion command was issued. Execution remains disabled.
