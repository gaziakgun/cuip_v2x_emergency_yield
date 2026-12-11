# Vehicle deployment

This package is the vehicle runtime of CUIP Emergency Yield. Revised 2026-12-10 (vehicle
deployment hardening, branch `feature/vehicle-deployment-hardening`).

**Readiness at a glance**

| | Passive (shadow) | Active in-lane stop | Native pull-over |
|---|---|---|---|
| Implementation | ready: enforced passive by construction | ready: longitudinal only, enforced | refused on a vehicle clock |
| Offline tests | pass | pass | pass (refusal) |
| Simulator (vehicle profiles) | see "Validation coverage" | see "Validation coverage" | not applicable |
| Physical vehicle | **not run**; needs the read-only checklist and the real SRM/BSM evidence | **not authorized**; needs stage B and the active readiness items | **blocked** |

Since 2026-12-11 the stop-acknowledgment deadlines, the supervisor release guard and the
supervisor-liveness release condition also apply to the active production profiles. The YAML files
are unchanged. See `HIL_VALIDATION.md` section 0.

Passive deployment readiness and active readiness are separate decisions. A passing shadow stage
authorizes nothing active.

## Modes

`launch/vehicle.launch.py` is the only vehicle entry point. It has three modes. **Shadow is the
default.** An active mode needs the mode AND an `authorize_active` equal to it. Any missing,
unknown or contradictory argument refuses the launch ("Nothing was started"); it never falls back
to an active mode. There is no `params_file`, `execute_actions` or `use_sim_time` argument, and the
simulation profiles cannot be selected. The former `profile:=` argument is refused.

| Mode | Command | Profile file | Commands the vehicle |
|---|---|---|---|
| Shadow (default) | `ros2 launch cuip_v2x_emergency_yield vehicle.launch.py vehicle_model:=<model>` | `config/vehicle_shadow.yaml` | **nothing** |
| Shadow of native pull-over | `... vehicle.launch.py shadow_of:=native_pull_over vehicle_model:=<model>` | `config/vehicle_native_pull_over.yaml`, forced passive and dry-run | **nothing** |
| In-lane stop | `... vehicle.launch.py mode:=in_lane_stop authorize_active:=in_lane_stop vehicle_model:=<model>` | `config/vehicle_in_lane_stop.yaml` | moderate stop (own source) and velocity limit only |
| Native pull-over | `... vehicle.launch.py mode:=native_pull_over authorize_active:=native_pull_over ...` | `config/vehicle_native_pull_over.yaml` | the node **refuses to start** on a vehicle clock |

The development launch `emergency_yield.launch.py` (default `execute_actions:=false`) refuses to
activate a file that names a vehicle `deployment_profile` unless `authorize_active` equals it.
Typing a vehicle file path into the development launch therefore cannot command the vehicle.

**HIL stop-only profile (2026-12-11).** `config/hil_stop_only.yaml` and `launch/hil_stop_only.launch.py`
validate the stop mechanism against a real command gate in an **isolated** hardware-in-the-loop setup.
It is not a `vehicle.launch.py` mode. Its rules:
- it grants the moderate stop only;
- the node, the supervisor and the launch refuse it in domain 5, without `ROS_LOCALHOST_ONLY=1`, with
  a vehicle DDS configuration, or with operational input topics.

See `HIL_VALIDATION.md`.

### Vehicle configuration differences

| Item | `vehicle_shadow.yaml` | `vehicle_in_lane_stop.yaml` | `vehicle_native_pull_over.yaml` |
|---|---|---|---|
| `deployment_profile` | `shadow` | `in_lane_stop` | `native_pull_over` |
| `execute_actions` | **false** (true refuses to start) | true | true (refused on a vehicle clock) |
| Interfaces this process may command | none | stop, velocity limit | all, but execution is refused |
| Classifier (BSM primary, SRM fallback) | on | on | off (SRM distance policy) |
| Trigger | tau 15 s; radius 100 m without classifier | same | native radius 150 m, critical 50 m |
| Release | > 150 m and operator `confirm_resume` | same | per native lifecycle |
| SRM hold | grace 2 s after confirmed passage; 30 s then operator escalation, stop kept | same | same |
| Lateral offset, lane change, preferred lane, Move Over, multilane | off (enforced) | off (enforced) | off |
| Native / legacy / classifier pull-over | off | off (enforced) | native on; classifier pull-over off (enforced) |
| Watchdog | on: alarm and diagnostics only | on: own moderate stop | on |
| Planning factors | `/v2x/emergency_yield/shadow/planning_factors`, marked `SHADOW, NOT EXECUTED` | `/planning/planning_factors/v2x_emergency_yield` | same |

`vehicle_shadow.yaml` equals `vehicle_in_lane_stop.yaml` except `execute_actions` and
`deployment_profile` (a unit test checks this). The in-lane profile's values equal the former
stage-4 profile `vehicle_ev_classifier.yaml` (cf15811) except the lateral switches. That file is
retired: its classifier configuration now lives in the in-lane profile with lateral motion disabled.
It can be recovered from cf15811 for a separately authorized lateral stage.

## How passive and longitudinal-only are enforced

1. **One action authority per process** (`action_authority.py`), fixed at start from
   `deployment_profile` and `execute_actions`. Granted interfaces: shadow none; in-lane stop
   `stop` + `velocity_limit`; development/native all, only with `execute_actions` true.
2. **No endpoint without a grant.** The stop client, velocity-limit and clear publishers, lateral
   offset publisher, preferred-lane client, routing clients and engage client are created only for
   granted interfaces. Otherwise an inert stand-in takes the place. It reads service presence from
   the graph (diagnostics only), and every attempted call or publication is refused, logged and
   counted in `action_authority.violation_count`; DDS is never touched. The watchdog supervisor
   uses the same authority, so in shadow it has no stop client.
3. **Call-site checks** go through the same authority (`may(interface)`), including the multilane
   `lane_change_gate`, which before the hardening called `set_preferred_lane` without checking
   `execute_actions`.
4. **Profile invariants at start** (`deployment.py`, `deployment_profile_refusal`): the in-lane
   profile refuses to start with native, legacy or classifier pull-over, Move Over (and its lane
   change), multilane, oncoming right bias or any simulator-only flag enabled; shadow refuses
   `execute_actions` true and native execution switches; no vehicle profile accepts classifier
   pull-over (whose route actions are authorized by simulator attestation) or `simulator.*` flags.
5. **No runtime parameter changes.** Both nodes reject every `ros2 param set` after start. The
   authority never reads parameters again.
6. **Status distinguishes decision and execution:** `execution_mode`, `deployment_profile`,
   `recommended_action` (the policy's decision), `executed_action` (the stop command actually
   dispatched this cycle, else `none`), `action_inhibited_reason`, `action_authority`.
7. **Hypothetical evaluation is SHADOW-replica only** (`hypothetical_shadow.py`, 2026-12-11). See
   "SHADOW-only hypothetical decision evaluation" below. It is off by default, set by no vehicle
   profile, and refused at start in any other configuration.

The native pull-over capability gate (`deployment.py`, `startup_refusal`) is unchanged, and no
launch combination bypasses it. Simulator dynamic timing and the simulator rear-yield policy remain
gated by simulator attestation and environment, and are additionally refused by every vehicle profile.

## Why native pull-over execution is refused on a vehicle

`deployment.py` lists the capabilities native execution needs. Three are not satisfied:

1. **`goal_planner_refuge_entry`**: the Goal Planner has not produced a path that ends inside the
   selected refuge and passes the 0.30 m full-footprint check; it moves the goal about +0.5 m
   toward the road, which narrow refuges cannot contain.
2. **`start_planner_forward_return`**: the Start Planner produced a reverse path when leaving the
   refuge; the path validator rejects any reverse sample.
3. **`route_restoration_before_arrived`**: Autoware rejects a route change once the route state is
   ARRIVED; the pre-arrival stop that keeps it SET has not been demonstrated with the real gate.

In addition, return verification fails on shoulders 2006940 and 2007380 (`NATIVE_PULL_OVER.md`).
While any capability is unsatisfied, a node configured for native execution with a vehicle clock
raises at startup. No parameter overrides this.

## Install

```bash
# On the vehicle computer, with the vehicle's Autoware workspace built.
source /opt/ros/humble/setup.bash
source <autoware_ws>/install/setup.bash
mkdir -p ~/emergency_yield_ws/src && cd ~/emergency_yield_ws/src
git clone <repository> cuip_v2x_emergency_yield    # check out the reviewed commit
cd ~/emergency_yield_ws
colcon build --packages-select cuip_v2x_emergency_yield
source install/setup.bash
sha256sum install/cuip_v2x_emergency_yield/share/cuip_v2x_emergency_yield/config/vehicle_*.yaml
```
**Do not run `colcon test` on the vehicle computer.** Many unit tests start real coordinator
nodes in the current ROS domain, some with actions enabled, so they would join the vehicle's
graph. The tests run on a development machine for the reviewed commit. The exact,
step-separated vehicle commands (install, read-only inspection, shadow start) are in
`tools/vehicle_inspection/PHYSICAL_VEHICLE_STEPS.md`.

## Before the first session: read-only compatibility checks

`VEHICLE_COMPATIBILITY_CHECKLIST.md` lists read-only commands for the vehicle computer: Autoware
commit and preset, ROS/RMW/DDS, overlays, vehicle and sensor model, the real SRM/BSM producers and
payload samples, rates, clock synchronization, localization, planning, route and mode interfaces
(including the TRANSIENT_LOCAL QoS the node needs), stop and velocity-limit interfaces, diagnostics
and the DDS lease against the watchdog respawn delay. **The real SRM/BSM schema has not been
recorded yet; until it has, stage B can run only with synthetic inputs.** The standalone tool
`tools/vehicle_inspection/ey_vehicle_inspect.py` collects all of this read-only in one bounded run
and lists the missing evidence (`tools/vehicle_inspection/README.md`).

## Start order

1. Autoware (localization, planning, control, ADAPI) with a route set, started by the vehicle operator.
2. The V2X receiver publishing `/v2x/srm` and `/v2x/bsm`.
3. Emergency Yield in the chosen mode (table above).

## Operator actions and recovery

```bash
# Resume after the ambulance has cleared 150 m and the vehicle is held stopped (active mode):
ros2 service call /v2x/emergency_yield/confirm_resume std_srvs/srv/Trigger '{}'
# Release an active yield (no re-trigger by the same station until it leaves or is silent 10 s):
ros2 service call /emergency_yield/release_yield std_srvs/srv/Trigger '{}'
# A stop that survived the node, or a watchdog stop: Autoware change_to_stop first, then with the scene clear:
ros2 run cuip_v2x_emergency_yield reset_stop --confirm-scene-clear
# Active faults (stop acknowledgment, supervisor, takeover with own stop held):
ros2 topic echo --once --qos-durability transient_local /v2x/emergency_yield/faults
```
A stop-acknowledgment fault blocks every automatic release for the rest of the coordinator
process. Recovery is R2 in `HIL_VALIDATION.md` section 6.5: abort, restart the coordinator, then
`reset_stop`. Do not re-engage while `own_stop_held_without_autonomy` is shown.
`confirm_resume` refuses unless clearance, stop ownership, route, trajectory and mode checks all
pass; a confirmation is valid for that encounter only. An SRM loss is never treated as passage:
after `srm_hold.max_hold_s` the hold escalates to the operator and the stop is kept. In shadow mode
these services change status only and can command nothing. Full order of recovery steps:
`VEHICLE_TEST_PLAN.md`, section 0.

## Safety requirements

- Closed course, safety driver, independent emergency stop, and a written authorization per active
  stage (`VEHICLE_TEST_PLAN.md`).
- Never run two coordinators: a second `/v2x/emergency_yield/status` publisher inhibits both, and
  a duplicate node name can trigger Autoware's MRM.
- The watchdog's moderate stop can be too late near a hazard; the safety driver remains the
  protection near hazards.
- `watchdog.respawn_delay_s` (12 s) must exceed the DDS participant lease (Fast DDS: 22 s).
- `monitored_station_ids: [19]` is the test station; real use needs a separate reviewed change.
- `max_srm_age_s` 1.0 is a simulator value; set it to about p99 latency + 0.3 s after measurement.

## Active readiness

Sign-off list for any stage that commands the vehicle (`VEHICLE_TEST_PLAN.md` C1 and later).
**None of these is signed off.** Details and the HIL plan: `HIL_VALIDATION.md`.

| # | Item | State (2026-12-11) |
|---|---|---|
| AR1 | Stop acknowledgment: response and ownership deadlines, latched faults, no release on uncertainty (coordinator and supervisor) | implemented; offline and real-gate (dev revision) tests pass |
| AR2 | Explicit fault indications (`/v2x/emergency_yield/faults`) and recovery procedures R1–R4 | implemented and documented; operators not yet trained |
| AR3 | Supervisor failure: coordinator `supervisor_lost` blocks release (all named profiles with the stop grant, including `in_lane_stop`); restart state file (HIL profile only) | implemented; production YAML unchanged, runtime differences D1–D10 in `HIL_VALIDATION.md` section 0 |
| AR4 | Sanctioned test input: isolated HIL topics and reserved station; no synthetic data on operational topics | H1a done; H1b planned; H2 bridge **not designed in code** |
| AR5 | H0 read-only XM1 inspection (gate revision, parameters, publishers, QoS) | commands prepared; **not run** |
| AR6 | DBW information and independent motion inhibition | **open** (vehicle team) |
| AR7 | H1b bench and H2 motion-inhibited HIL passed (`HIL_VALIDATION.md` 10.2) | **open** |
| AR8 | Velocity-limit stale ownership: recovery tool or stop-only authority | **open** (decision needed) |
| AR9 | Stop-location restriction: closed-course route without junctions or crosswalks in the stop zone | defined (`HIL_VALIDATION.md` 8.2); route not surveyed |
| AR10 | Manual takeover and re-engage procedure; authorized callers of `Trigger` / `set_stop` | defined; not trained |
| AR11 | Real V2X parameters (stations, `max_srm_age_s`) | **open** (blocks real-radio stages) |
| AR12 | Pending XM1 shadow scenarios (BSM-only, SRM-only, speeds) | **pending** |

## Validation coverage

| Evidence | Result |
|---|---|
| Unit tests (`colcon test` / pytest) | 1997 passed (baseline cf15811: 1941; +56 hardening and profile tests) |
| ROS integration (`test_ros_integration.py`) | 4 passed |
| Simulator, shadow profile (3 runs, 15 cases) | zero control endpoints, zero velocity/clear/lateral messages, no gate stop source, no route or mode change, 0 violations |
| Simulator, in-lane profile (2 runs, 8 cases) | only `set_stop` and velocity limit used; 0 lateral messages; route unchanged; stop, hold, confirmed resume, SRM-loss hold, watchdog, restart adoption and `reset_stop` as designed |
| Simulator report | workspace `validation/vehicle_profile_validation_20261210/REPORT.md` (not in this repository) |
| HIL readiness branch (2026-12-11): unit tests | 2113 passed |
| Real `vehicle_cmd_gate` (dev universe 95a63318c), isolated domain (`test_real_gate_integration.py`): **stop client and supervisor process only, not the complete coordinator** | 10 passed, 3 runs; latencies in `HIL_VALIDATION.md` section 11 |
| Physical vehicle | none |

## Known behavioral limitations (open, not fixed in this checkpoint)

Both come from the cf15811 algorithm and were seen in the simulator with the vehicle
profiles (workspace `validation/vehicle_profile_validation_20261210/REPORT.md`, findings 1-2).
The hardening does not change them.

1. **Shadow mode cannot complete an encounter lifecycle.** The release checks need the ego held
   by this node's own stop (`hold_confirmed`) and an operator `confirm_resume`, which is refused
   in shadow. A passive process never establishes a real owned stop, so after its first
   encounter the hypothetical state stays STOPPING and later encounters in the same process
   produce no fresh trigger. Consequence for stage B: restart the launch between scenarios
   (`VEHICLE_TEST_PLAN.md`, "Between scenarios"); judge only the first encounter of each
   process. Shadow evidence for release and resume behavior does not exist; it comes only from
   active stages.
2. **Wrong-way passage followed by immediate SRM loss can need operator recovery.** If the SRM
   (and BSM) of a wrong-way vehicle ends soon after it passes, the last known relative state is
   "behind or beside", not a confirmed passage. The SRM hold therefore keeps the protective stop
   (active) or the recommendation (shadow), escalates to the operator after
   `srm_hold.max_hold_s` (30 s), and keeps the stop. Recovery is the operator's `release_yield`
   (or the full recovery order in `VEHICLE_TEST_PLAN.md`, section 0). This is conservative,
   because SRM loss is never treated as passage. It still means a stopped vehicle that waits for
   the operator. Stage C2's wrong-way scenario must plan for it.

## Migration from the previous vehicle launch (cf15811 and earlier)

| Before | Now |
|---|---|
| `vehicle.launch.py profile:=in_lane_stop` (active, SRM-only, distance radius) | `vehicle.launch.py mode:=in_lane_stop authorize_active:=in_lane_stop` (now includes the classifier) |
| `vehicle.launch.py profile:=ev_classifier` (`config/vehicle_ev_classifier.yaml`, active, lateral allowed) | same command as above. The file is removed: its values now live in `config/vehicle_in_lane_stop.yaml` with `deployment_profile: in_lane_stop` and every lateral, lane-change, Move Over and multilane switch off |
| `vehicle.launch.py profile:=native_pull_over` | `mode:=native_pull_over authorize_active:=native_pull_over` (still refused on a vehicle clock) |
| (none) | default `vehicle.launch.py` = shadow, passive |
| `profile:=<anything>` | refused: "profile:= is no longer accepted ... Nothing was started" |

- Scripts, aliases or notes that name `vehicle_ev_classifier.yaml` or `profile:=` must change to
  the commands above. A params file passed directly to `emergency_yield.launch.py` that sets
  `deployment_profile` with `execute_actions:=true` needs `authorize_active` equal to the profile.
- The old in-lane profile was SRM-only with the distance radius. The new in-lane profile runs
  the classifier, with BSM primary and SRM fallback, and the classifier time trigger. Without a
  usable classifier the 100 / 150 m radius still applies. Review the trigger difference before
  treating earlier in-lane evidence as covering the new profile.
- A lateral stage (right bias, Move Over, lane change) needs its own reviewed profile and a new
  `deployment_profile` entry in `action_authority.py`. The old file can be recovered with
  `git show cf15811:config/vehicle_ev_classifier.yaml` as a starting point only. It is not a
  vehicle profile under the hardened launch, and `check_profile` rejects it because it has no
  `deployment_profile`.
- Status consumers: new keys `execution_mode`, `deployment_profile`, `recommended_action`,
  `executed_action`, `action_inhibited_reason` and `action_authority` (see "Status schema").
  Passive planning factors move to `/v2x/emergency_yield/shadow/planning_factors`.
- Parameters can no longer be changed at runtime (`ros2 param set` is refused). Restart with a
  reviewed profile instead.

## Rollback

- Software: check out the previous reviewed commit (`cf15811` is the validated algorithm
  baseline; the hardening is on `feature/vehicle-deployment-hardening`), rebuild, and verify the
  config hashes. Before the hardening, `vehicle.launch.py` used `profile:=` and had no shadow mode.
  Do not run the cf15811 vehicle profiles on the vehicle without this document's controls.
- Runtime: stop the launch (SIGINT). The node clears only a velocity limit it set itself and
  never releases a stop because it exits. Remove a remaining own or watchdog stop with
  `reset_stop --confirm-scene-clear` after `change_to_stop`, with the scene clear.

## SHADOW-only hypothetical decision evaluation

Purpose: in the physical-vehicle SHADOW test the vehicle is parked in MANUAL, so the coordinator
stays `IDLE` (`autonomous control not active`) and its recommendation logic beyond that gate is
not exercised. With `shadow_evaluation.hypothetical_autonomy: true` the node also runs a second,
isolated instance of its own decision logic and reports it separately under
`status.hypothetical_evaluation`:

* **Same logic, no new algorithm.** A pristine deep copy of the node's own in-lane policy object,
  the same classifier entries and pure `arbitrate`, and a second `SrmHoldPolicy` with the node's
  configuration.
* **Read-only towards the real coordinator.** The evaluation runs after the real decision and
  after every real status field is built. It reaches the node only through `ReadOnlyNode` (any
  assignment raises), copies the real observation, estimates the real tracker on a private copy,
  and calls only side-effect-free methods and read-only graph queries. Tests compare a deep
  snapshot of the real policy, SRM hold, re-trigger suppression, tracker, adapter, action
  authority, state sessions, classifier stations and timers before and after repeated
  hypothetical steps, in MANUAL and AUTONOMOUS, and compare every publication of the node with
  the evaluation off and on (identical apart from the added block and measured wall-clock ages).
* **Assumptions, labelled `ASSUMED:` in `assumed` in every status:** autonomous control active
  (decision input only); a hypothetical own stop accepted and held by the command gate; the
  measured standstill of the parked vehicle counted as standstill under that stop; resume
  readiness (autonomous trajectory, operator confirmation). Nothing else is substituted.
* **A hypothetical `release_stop` is never physical release safety.** `release_verified` is
  always `false` and `release_meaning` says so.
* **The observed operation mode is never changed.** `actual_operation_mode` and
  `actual_autonomous_ready` report it; `hypothetical_decision_eligible` and `eligibility_reason`
  report the separate hypothetical eligibility. Eligibility requires fresh localization, a valid
  route (state SET), a current operation-mode context (received from the single context
  publisher of the current session, not invalidated, not in transition) and a fresh
  emergency-vehicle observation; every unmet item is listed.
* **Never executed.** The module holds no publisher, client, service or adapter reference; its
  `executed_action` is always `none`; the real `executed_action` and the action authority are
  unaffected.
* **Start refusal** (`hypothetical_shadow.startup_refusal`) unless this is the dedicated test
  profile in the isolated replica: `deployment_profile: shadow`, `execute_actions: false`,
  `srm_topic`/`bsm_topic` not the operational `/v2x/srm`/`/v2x/bsm`, `ROS_LOCALHOST_ONLY=1`, no
  `CYCLONEDDS_URI`, `shadow_evaluation.replica_domain` in 128–232 and equal to `ROS_DOMAIN_ID`
  (192 on XM1), and `shadow_evaluation.context_source_node` set. The operational vehicle domain,
  every active profile and the production shadow profile are therefore refused.
* **Runtime isolation gate** (1 Hz, read-only graph queries): every vehicle-context input of the
  node must have exactly one publisher, the named context source (the replica mirror); no
  vehicle-control service may exist in the domain; exactly one coordinator status publisher; the
  authority must grant nothing and record no violation. Otherwise: `available: false`, the
  hypothetical state is reset and nothing is recommended.
* **Limitations:** one emergency vehicle at a time (a hypothetical focus that differs from the
  coordinator's focus is not evaluated); re-trigger suppression and operator release are not
  modelled; the evaluation says nothing about actuation timing or physical readiness.

Used only by the fake_srm_ws vehicle-shadow integration (`vehicle_shadow_hypothetical_test_input.yaml`).

## Status schema

`/v2x/emergency_yield/status` is a JSON object. Execution fields (2026-12-10):

| Key | Meaning |
| --- | --- |
| `execution_mode` | `shadow` (no interface granted) or `active` |
| `deployment_profile` | `shadow`, `in_lane_stop`, `native_pull_over`, `hil_stop_only` (isolated HIL only), or null (development) |
| `recommended_action` | The decision of this cycle (`request_stop`, `release_stop`, `none`, native intents) |
| `executed_action` | The stop command actually dispatched this cycle, else `none` |
| `action_inhibited_reason` | Why a recommendation is not executed (shadow, inhibited, duplicate coordinator, dry-run), else null |
| `action_authority` | Granted interfaces and refused attempts (`violation_count` must stay 0) |
| `hypothetical_evaluation` | Present only with `shadow_evaluation.hypothetical_autonomy` (SHADOW replica only): `available`, `unavailable_reason`, `actual_operation_mode`, `actual_autonomous_ready`, `hypothetical_decision_eligible`, `eligibility_reason`, `assumed`, `state`, `reason`, `recommended_action`, `executed_action` (always `none`), `release_verified` (always `false`), `release_meaning`, focus/classifier fields and `transitions` |

Stop acknowledgment and supervision fields (2026-12-11, `HIL_VALIDATION.md` sections 1 and 2):

| Key | Meaning |
| --- | --- |
| `stop_acknowledgment` | `response_state` / `response_latency_s` (the `set_stop` reply), `ownership_state` / `ownership_latency_s` (`is_stopped` after the request), `standstill` (localization), `faults`, `outcome_unknown`, `uncertain_request`, `late_responses` (never trusted), `automatic_release_blocked`, `unanswered_requests` |
| `supervisor` | Watchdog supervisor as seen by the coordinator: `alive`, `age_s`, `alarm`, `node_state` |
| `faults` | Active fault names (also on `/v2x/emergency_yield/faults`) |

`relative_motion` always contains exactly these keys (a value that was not evaluated is `null`/`false`):

| Key | Meaning |
| --- | --- |
| `reliable` | Motion is tracked and referenced to the ego route |
| `reason` | Diagnostic reason; empty for a valid converging approach |
| `distance_m` | Horizontal distance to the ambulance |
| `longitudinal_m` | Route-relative position: negative behind, positive ahead |
| `closing_speed_mps` | Signed: ambulance speed along the route minus the ego's |
| `heading_error_rad` | Angle between the ambulance heading and the route tangent |
| `heading_relation` | `same_direction`, `opposite_direction`, `incompatible` or `unknown` |
| `converging` | True for behind/same-direction/closing or ahead/opposite-direction/closing |
| `approaching_from_behind`, `approaching_from_ahead` | Which converging case |
| `receding_ahead`, `receding_behind` | Moving away on the far side (used for passage) |
| `conflict_time_s` | Conservative time until the ambulance reaches the ego; only when converging |

`native_pull_over.request_scope`, `native_pull_over.passage` and `native_execution` are as in
`NATIVE_PULL_OVER.md`.

## Interfaces

| Interface | Type | Use | Shadow | In-lane |
|---|---|---|---|---|
| `/v2x/srm`, `/v2x/bsm` | `std_msgs/msg/String` (JSON) | ambulance observations | read | read |
| `/map/map_projector_info`, `/map/vector_map` | autoware_map_msgs | projection (TransverseMercator), lanes | read | read |
| `/localization/kinematic_state` | `nav_msgs/msg/Odometry` | ego | read | read |
| `/planning/mission_planning/route`, `/planning/scenario_planning/trajectory` | autoware_planning_msgs | route identity, release check | read | read |
| `/api/operation_mode/state`, `/api/routing/state` | autoware_adapi_v1_msgs | mode, route SET | read | read |
| `/control/vehicle_cmd_gate/is_stopped` | `tier4_control_msgs/msg/IsStopped` | stop ownership | read | read |
| `/control/vehicle_cmd_gate/set_stop` | `tier4_control_msgs/srv/SetStop` | own stop source | **no client** | call |
| `/planning/scenario_planning/max_velocity_candidates`, `clear_velocity_limit` | autoware_internal_planning_msgs | own velocity limit | **no publisher** | publish |
| behavior path planner `input/lateral_offset` | `tier4_planning_msgs/msg/LateralOffset` | lateral | **none** | **none** |
| `.../manual_lane_change_handler/set_preferred_lane` | tier4_external_api_msgs | lane change | **none** | **none** |
| `/api/routing/*`, `/api/operation_mode/change_to_autonomous` | autoware_adapi_v1_msgs | native only | **none** | **none** |
| `/planning/planning_factors/v2x_emergency_yield`, `/v2x/emergency_yield/virtual_wall` | operator-facing | factors, walls | **none** (shadow topics) | publish |
