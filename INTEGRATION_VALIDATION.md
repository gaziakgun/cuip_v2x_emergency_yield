# Full CARLA–Autoware emergency-yield retest — 2026-10-17

Historical run of the former road-relative policy. The current policy, changed
on 2026-10-24, uses one distance radius for entry and release; see `README.md`.
The observations below are retained as recorded and do not validate the new policy.

**Overall: FAIL. The complete physical stop–pass–resume demonstration did not succeed.**

The updated map passed live validation. A real route, AUTO driving, ambulance spawn/motion, live GNSS/SRM tracking, road-relative closing calculation, and accepted own-source STOP request were exercised. The ambulance then exceeded its acceleration envelope during an automatic gear change and stopped behind the ego. It did not pass; automatic release and physical autonomous resumption were not demonstrated.

The ego had already stopped under normal planning before the emergency-yield request. Its observed stationary state with an owned STOP is therefore **not evidence of ambulance-induced braking**. The raw runner's `ego_physical_stop: PASS` means observed standstill only; the separate physical acceptance audit explicitly rejects that as proof of a yield stop.

All times below are America/New_York, EDT (UTC−04:00). Recordings retain UTC, ROS stamps, CARLA frame/time and physical positions.

## Execution and live evidence

Full attempt: approximately **09:46:13–09:48:18**; final cleanup audit: **09:48:53**.

```bash
bash /home/gazi/cuip_aai_ws/src/v2x_emergency_ws/src/cuip_v2x_emergency_yield/scripts/run_integration.sh \
  --output /tmp/cuip_yield_full_retest_20261017_01
```

The wrapper sourced ROS Humble, the main Autoware installation, the ambulance workspace, and the nested emergency-yield installation. No CARLA or Autoware restart was performed. No vehicle physics, controller threshold, SRM schema, or map was changed during this retest. No package code changed, so no new build or unit-test run was needed; the previous tests remain historical evidence.

The runner started only missing test components: temporary map observer PID 24656, ambulance launch PID 24822, one emergency-yield launch, and one fake-SRM launch. Exact commands/PIDs are in [events.jsonl](validation/full_retest_20261017/run01/events.jsonl). Graph inspection found no duplicate nodes. Existing CARLA, Autoware and other user processes were preserved.

A separate read-only CARLA recorder discovered vehicles by role and sampled physical speed, acceleration, throttle, brake, gear, road/station and pose. It did not command either vehicle:

```bash
python3 /home/gazi/cuip_carla_ambulance_ws/verification/full_retest_20261017/vehicle_telemetry.py \
  --output /tmp/cuip_yield_full_retest_20261017_01.telemetry.jsonl --seconds 150
```

| Observation | Actual result |
| --- | --- |
| CARLA | 0.9.15, `MLKEdney/Maps/MLKEdney`, port 2950, advancing frames |
| Map | Live native map contained 1,509 traversable road lanelets; strict adjacent-lane and spawned-ambulance polygon/direction checks PASS |
| Route | Supported `/api/routing/set_route_points` response success; nonempty map-frame route, preferred lanelets `-3000000530 → -9201000002 → -3000000566` |
| Trajectory | 153 points at readiness |
| AUTO | `/api/operation_mode/change_to_autonomous` accepted; live autonomous mode, control enabled, actual ego movement |
| Ego limit | Requested **5.55556 m/s (20 km/h)**; selector output **5.5555553 m/s** |
| Ego measured peak | **5.51833 m/s (19.87 km/h)** |
| Ambulance spawn | Owner service confirmed 100 m behind; first paired physical sample **100.45895 m** apart, connected adjacent-left same-direction CARLA lane |
| Ambulance configuration | Effective target **12.5 m/s**, maximum guard **12.6 m/s**, `adjacent_left_same_direction` |
| Ambulance measured peak | **7.65525 m/s (27.56 km/h)**; requested 45 km/h not attained |
| Live SRM | **929 messages**, station **19**, **9.99987 Hz**, **347 distinct coordinate pairs** |
| Distance | Initial **100.45895 m**, temporarily increased to **134.26902 m**, then decreased to **76.53420 m** |
| First valid approach | **09:47:05.633**; distance **113.456 m**, longitudinal **−113.413 m**, closing speed **4.714 m/s** |
| STOP trigger | **09:47:06.535**; distance **110.929 m**, longitudinal **−110.885 m**, closing speed **4.794 m/s**, TTA **23.131 s**; distance trigger satisfied |
| STOP acceptance | Response success, own-source observed, state **STOPPING → WAITING_FOR_AMBULANCE** |
| Ambulance failure | **09:47:16**: measured positive forward acceleration **8.042 m/s²**, configured fault threshold **2.500 m/s²**; fault latched and physical braking observed |
| Passage | Did not happen; final paired physical position **76.456 m behind** |
| Timeout | **09:48:16.643**: waiting for physical passage/confirmation timed out |
| Cleanup | Scene cleared through ambulance stop/remove, then own-source release accepted and observed; speed restored to **11.10000038 m/s** |

Early in the approach, both vehicles matched individual lane polygons but the upstream ambulance corridor was reported unrelated/ambiguous. Once the ambulance reached road 2722, valid signed approach calculation became available and the policy triggered. This transient upstream graph-relevance limitation remains visible in the recording; no road-match check was bypassed.

## Actual failure and limits of the stop observation

The physical telemetry captured the following sequence at road **2722**, lane **−1**:

| UTC | CARLA time | Gear | Throttle | Forward acceleration | Speed |
| --- | --- | --- | --- | --- | --- |
| 13:47:15.914 | 301.711874 s | 0, during automatic shift | 0.25 | 3.557 m/s² | 6.797 m/s |
| 13:47:16.015 | 301.761874 s | 2 | 0.25 | **8.042 m/s²** | 7.199 m/s |
| 13:47:16.116 | 301.811874 s | 2 | 0 | 5.897 m/s² | 7.494 m/s |
| 13:47:16.217 | 301.861874 s | 2 | 0 | 3.009 m/s² | 7.645 m/s |

Brake was 1.0 in the last two rows. The guard correctly latched a fault and stopped the ambulance. This links the spike to an automatic shift; further powertrain/controller investigation is required to establish and fix its underlying cause. The threshold was not raised and the fault was not disabled. Static-bound behavior and subsequent route connections were not reached/validated after this fault.

Separately, the ego was physically below 0.15 m/s by **09:46:57.045**, about **9.5 seconds before** the first emergency-yield request. Its last pre-request physical speed was **0.00009225 m/s**. There were no yield stop sources during its preceding deceleration. A live command probe before the yield request showed zero requested longitudinal velocity. The exact normal-planner stop cause was not established in this run; it must not be guessed to be a particular traffic signal or obstacle.

See the [physical acceptance audit](validation/full_retest_20261017/run01/physical_acceptance_audit.json). It preserves the raw result and distinguishes accepted STOP, observed standstill, and actual deceleration caused by emergency yielding. STOPPING/WAITING here are real live policy transitions, but **the ego did not demonstrably brake because of the ambulance request**.

## Acceptance criteria

| # | Required stage | Result | Evidence / limit |
| --- | --- | --- | --- |
| 1 | CARLA MLKEdney loaded and advancing | PASS | Live map/version/frame checks |
| 2 | Autoware connected to Pacifica | PASS | Unique role-discovered actor; live localization and physical motion |
| 3 | Active mission route | PASS | Supported API acceptance; three nonempty map-frame segments |
| 4 | AUTO control enabled | PASS | Accepted operation-mode call and live state |
| 5 | Ego drives normally | PASS | Physical peak 19.87 km/h before normal-planner stop |
| 6 | Ambulance about 100 m behind | PASS | Spawn owner response and independent physical position |
| 7 | Adjacent-left same-direction lane | PASS | CARLA topology, heading and active-map membership |
| 8 | Ambulance moves faster and approaches | PASS | Physical speed and decreasing separation; target 45 km/h separately FAIL |
| 9 | Continuous live ambulance GNSS/SRM | PASS | Station 19, 929 messages near 10 Hz, changing coordinates |
| 10 | Valid tracking and STOP decision | PASS | Signed behind position, closing speed, accepted owned STOP |
| 11 | Ego physically brakes/stops for ambulance | NOT TESTED | Ego already stopped before request; standstill is not causal braking evidence |
| 12 | Ambulance physically passes | FAIL | Acceleration fault; stopped 76.46 m behind; passage timeout |
| 13 | Passage confirmed | NOT TESTED | No physical pass |
| 14 | Own STOP automatically released after pass | NOT TESTED | No pass; explicit cleanup release separately PASS |
| 15 | Ego resumes autonomous motion on original route | NOT TESTED | No pass/release sequence; cleanup intentionally retained STOP mode |

Additional results: no duplicates **PASS**; active-map agreement at tested locations **PASS**; configured 45 km/h operation **FAIL** (not attained); motion envelope **FAIL**; physical standstill before removal **PASS**; explicit own-source release **PASS**; original speed restoration **PASS**; final test cleanup **PASS**. No shoulder maneuver was performed or implemented.

## Recovery and final state

After the passage timeout, the runner:

1. Requested Autoware STOP mode and observed standstill.
2. Stopped its ambulance, required a valid physical standstill, and removed only its actor.
3. Stopped only its launched components.
4. Released only `cuip_v2x_emergency_yield` through the actual `tier4_control_msgs/srv/SetStop`, checked response success, and observed an empty source list.
5. Restored the original effective velocity limit **11.10000038 m/s**.

The [final live audit](validation/full_retest_20261017/final_audit/final_state.json) found no test ambulance, no ambulance/yield/SRM/map-observer nodes, no duplicate node names, no held test STOP requests, one existing Autoware bridge, and the ego stationary in STOP. CARLA and Autoware remain running. The mission route was preserved; AUTO was not forced after the failed test.

For an interrupted future run, establish scene clearance before explicit recovery:

```bash
source /opt/ros/humble/setup.bash
source /home/gazi/cuip_aai_ws/install/setup.bash
source /home/gazi/cuip_carla_ambulance_ws/install/setup.bash
source /home/gazi/cuip_aai_ws/src/v2x_emergency_ws/install/setup.bash
ros2 run cuip_v2x_emergency_yield reset_stop --confirm-scene-clear
ros2 topic echo /control/vehicle_cmd_gate/is_stopped --once
ros2 topic echo /api/operation_mode/state --once
ros2 topic echo /planning/scenario_planning/current_max_velocity --once
```

Use the runner's `speed_restore.json` for exact restoration if a future process is force-killed; do not overwrite a later user speed change. No manual recovery or further restoration is required for this completed failed run.

**Remaining work before a successful demonstration:** correct the ambulance powertrain/control acceleration overshoot while preserving the guard; resolve any subsequent static-bound or route failures; stage the encounter so the ego is moving when the emergency STOP arrives; repeat the complete physical pass/release/resume sequence. Readiness for a successful repeatable demonstration remains **NO**.

Earlier reports are preserved under `validation/continuation_20261017`, `validation/map_recheck_20261017`, and [the pre-retest report](validation/full_retest_20261017/previous_report.md). The present run's [raw result](validation/full_retest_20261017/run01/result.json), continuous observations, component logs, physical telemetry, and acceptance audit are retained without rewriting the raw observations.
