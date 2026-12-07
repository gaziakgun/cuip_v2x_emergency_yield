# Optional right-shoulder screening milestone

This document records the earlier screening milestone. The newer, separately
gated native lifecycle and its safety/validation limitations are described in
[NATIVE_PULL_OVER.md](NATIVE_PULL_OVER.md); default behavior remains unchanged.

The authorized center-pass map extension is now available at
`maps/mlk_center_pass_refuge_test_v1/README.md`. It uses the existing center-pass
CARLA parking bay as an explicitly tagged simulation refuge. The original CARLA
and Autoware launch scripts remain the entry points; only the Autoware map_path
argument selects the separate candidate. Native map/connection and isolated
Mission Planner route tests are in `validation/center_pass_refuge_20261030`.
This does not enable physical pull-over/pull-out or change default actuation.

This implementation identifies and visualizes potential shoulder targets and
falls back to the existing per-source controlled stop. **It does not yet execute
pull-over or pull-out.** `pull_over.enabled` defaults to `false`. Autoware source,
planner parameters, control limits, maps, and existing coordinate transformations
are unchanged. No new routing, steering, braking, engage, or CARLA actor writer
has been added.

## Inspected capabilities and current blocker

On 2026-10-30, the running Behavior Path Planner reported:

- `goal_planner.goal_search.parking_policy = right_side`;
- pull-over speed 3 m/s, maximum deceleration 1 m/s², preparation length 100 m,
  approximate maneuver length 20 m;
- Goal Planner and Start Planner RTC disabled in the current deployment;
- ADAPI `set_route`, `change_route`, `set_route_points`, `change_route_points`,
  Goal/Start Planner RTC services, and per-source `set_stop` present.

These services have been observed, not called to generate a maneuver. Native
Goal Planner supports a terminal goal on an adjacent shoulder. Start Planner
supports leaving an off-center stopped start, subject to its own checks. Neither
module's presence establishes a verified temporary emergency goal and return to
the original mission. RTC approves a module proposal; it is not a shoulder target
request service. Route acceptance alone cannot prove a safe trajectory or return.
The old README's historical `left_side` observation is not the current setting.

The live binary map contained **zero `road_shoulder` lanelets and zero native
right-shoulder adjacencies**. The map loader reported:

```
/home/gazi/cuip_aai_ws/src/v2x_emergency_ws/maps/mlk_mdrb_center_pass_sim_v1/lanelet2_map.osm
```

The running CARLA world was `MLKEdney/Maps/MLKEdney`, not TDOT v3. Evidence is in
`validation/shoulder_pull_over_20261030/live/inspection.json`, with the decoded
native map, received topic snapshots and observer log beside it. This map cannot
supply a real shoulder target. Creating shoulder lanelets or changing Autoware
planning settings requires the user's explicit authorization under the task's
modification restrictions. No such change was made.

## Geometry, timing and state behavior

The observer decodes `/map/vector_map` using installed native Lanelet2 bindings.
Right-side adjacency uses the same identity/orientation check as
`RouteHandler::getRightShoulderLanelet`: the road's right bound must be the
shoulder's left bound. Similar coordinates are never enough to fabricate a
connection. Shoulder geometry, crosswalk polygons and intersection/turn tags are
exported as additional fields; existing observer fields remain available.

Search starts at the ego's unique native lane match and follows the mission's
preferred lanelet sequence, requiring each next lanelet to appear in the native
routing graph's `following` list. Accumulated centerline arc length bounds the
search to 4,000 m; targets behind the ego, beyond the mission goal, on disconnected
branches or outside the horizon are rejected. Non-preferred current lanes,
repeated route IDs, ambiguous matches and required lane changes currently cause a
conservative rejection. The tool does not infer lateral reachability.

Screening includes:

- native shoulder centerline/polygon, orientation, sufficient mapped length,
  containment of the entire asymmetric vehicle envelope and boundary margin;
- exclusion of left/right turn lanelets, lanelets in an intersection_area, footprints within
  `intersection_clearance_m` of a junction (stop line, intersection area or lanelet conflict area),
  footprints crossed by another road lanelet, and crosswalk-overlapping shoulders (2026-12-03; see README);
- fresh predicted objects, conservatively bounded over their entire supplied
  predicted sweep; unknown/stale/malformed predictions reject rather than clear;
- a valid ambulance distance beyond `minimum_ambulance_distance_m`; ambulance
  speed, heading and closing are **not** required (distance-only admission since
  2026-11-16); the original SRM validation/projection is unchanged;
- current planner preparation distance and braking distance to the target.
  Target travel time, maneuver time and the extra margin are still compared with
  the ambulance catch-up time, but only as a diagnostic
  (`pre_arrival_timing.evidence.ambulance_timing`: sufficient / insufficient /
  not_evaluable); it never rejects a candidate.

Goal Planner moves the requested goal forward as the ego approaches, up to its
`goal_search.forward_goal_search_length` (read from the planner file; 35.4 m seen
live into the tapered shoulder end on 2026-11-16). The request is therefore the
farthest admissible pose from which that whole forward window still ends at an
admissible pose (`target_selection_rule: goal_planner_forward_window`). Only when
the window is unknown or longer than the admissible span is the target chosen as
follows.

The requested target is chosen along all admissible (fitting, prepared) shoulder
stations by `pull_over.target_position_fraction` (default 0.5 = middle; 0 = the
nearest, i.e. the shoulder entry). A target at the entry was moved 15.4 m forward
and 0.47 m toward the road by Goal Planner on 2026-11-16, which then failed the
0.30 m containment margin by 4.8 cm.

The moving refuge entry/exit path and trajectory are swept against the road and
refuge corridor with `pull_over.maneuver_sweep_margin_m` (0.20 m, never above
`boundary_margin_m`): Goal Planner's turn-in brought the front corner 0.25 m
from the refuge's outer edge on 2026-11-17. Parked and goal footprints and the
pre-request current-plan check keep 0.30 m.

Shoulder containment keeps `boundary_margin_m` (0.30 m) at the front, rear and
outer side, but only `pull_over.road_side_margin_m` (default 0.10 m, capped at
`boundary_margin_m`) on the side facing the road lane. Corridor checks over the
road and shoulder union keep the symmetric margin. On 2026-11-16 Goal Planner
placed the ego about 1.2 m from the outer boundary in both runs, leaving 0.251 m
and 0.12 m to the road side; 0.10 m was chosen so both are accepted.

Vehicle dimensions and planner limits are read from the configured files. The
Pacifica envelope uses the larger of reported dimensions and axle/overhang
geometry (width 2.02 m, length 5.179 m). Files must match the actual deployed
vehicle/planner; missing limits disable screening. Live inspection confirmed the
current deployed parameters agree. The conflict-time budget is the earlier
estimate from ambulance distance/ambulance speed and road-relative distance/
closing speed; it is reported only. A >50 m separation alone is never a
feasibility certificate.

Timing and occupancy results are conservative **screening estimates**, not an
approved access path, motion prediction guarantee, free-space certificate or
trajectory. Sparse observations and future unobserved objects remain limitations.
A green marker/`accepted` candidate only means it passed these preliminary checks.
`planning_available` remains false and `planning_result` is `not_requested` even
when a candidate passes screening.

With the feature enabled and a confirmed detection >50 m away:

```
IDLE -> MONITORING -> SEARCHING_SHOULDER -> STOPPING
     -> WAITING_FOR_AMBULANCE -> RESUMING -> IDLE
```

The search state is bounded to one controller update before fallback. The existing
stop writer runs before optional diagnostic evaluation. At <=50 m, the existing
stop sequence takes priority immediately after confirmation. Loss of SRM or
localization never authorizes release. Route/projection/control changes, existing
stop ownership and restart recovery keep their existing release guards. No
PULLING_OVER/WAITING_ON_SHOULDER/PULLING_OUT state is reported without actual
planning/execution evidence. The original route remains unmodified and is copied
at yield activation as before.

`pull_over.fallback_to_in_lane_stop: false` suppresses acquisition of a new stop
when no shoulder execution is available. It never discards an already owned stop.
`execute_actions:=false` computes status and markers without any stop/maneuver
calls, including while the decision state machine advances.

## Configuration and commands

`config/emergency_yield.yaml` contains nested `pull_over` parameters:

| Parameter | Default / purpose |
| --- | --- |
| `enabled` | false; optional decision layer |
| `detection_distance_m` | 150; entry/release radius when enabled |
| `search_distance_m` | 4000; maximum forward route arc length |
| `minimum_ambulance_distance_m` | 50; prioritize existing stop inside/equal |
| `ambulance_confirmation_sec` | 0.5 |
| `fallback_to_in_lane_stop` | true |
| `publish_candidates` | true |
| `map_timeout_s` | 3; observer heartbeat watchdog |
| `objects_topic` | `/perception/object_recognition/objects` |
| `safety_margin_s` | 5; screening allowance, not validated maneuver margin |
| `boundary_margin_m` | 0.3; preliminary footprint inflation |
| `sample_interval_m` | 2; target sampling along native shoulder centerline |
| `heading_tolerance_rad` | 0.6 |
| `vehicle_info_file` | installed Pacifica vehicle-info YAML, read-only |
| `planner_parameters_file` | installed Autoware Goal Planner YAML, read-only |

Detection radius and shoulder-search arc length are independent. With only a
150 m detection radius, the inspected planner's 100 m preparation requirement
will often leave insufficient time; the system rejects those candidates. A
larger search horizon does not increase detection range or authorize driving 4 km.
Legacy `yield_trigger_distance_m` and `yield_confirmation_s` retain their exact
previous role when the optional feature is disabled.

Build and source:

```bash
cd /home/gazi/cuip_aai_ws/src/v2x_emergency_ws
source /opt/ros/humble/setup.bash
source /home/gazi/cuip_aai_ws/install/setup.bash
CCACHE_DISABLE=1 colcon build --base-paths src --packages-select cuip_v2x_emergency_yield --cmake-args -DAMENT_CMAKE_SYMLINK_INSTALL=OFF
source setup_phase2.bash
```

Run only one coordinator. If an existing instance is active, close its launch
normally before starting a replacement; closing does not clear an existing stop.
Default behavior:

```bash
ros2 launch cuip_v2x_emergency_yield emergency_yield.launch.py
```

Optional screening, with all actions disabled (observer starts automatically):

```bash
ros2 launch cuip_v2x_emergency_yield emergency_yield.launch.py \
  pull_over_enabled:=true execute_actions:=false
```

Optional screening plus existing controlled-stop fallback (no shoulder motion):

```bash
ros2 launch cuip_v2x_emergency_yield emergency_yield.launch.py \
  pull_over_enabled:=true execute_actions:=true
```

`pull_over_enabled` overrides YAML; omitting it respects the YAML `enabled` value.
Custom settings can be supplied through `params_file:=/absolute/path/config.yaml`.
No Autoware/CARLA restart is needed for screening; the existing coordinator must
be restarted to load the changed package. In RViz use fixed frame `map`, add
MarkerArray `/v2x/emergency_yield/shoulder_candidates`. Red outlines are rejected,
green outlines passed screening, and text identifies the selected target.
Markers expire and are cleared when inputs become unavailable.

Read-only inspection can coexist with a running controller; it owns a temporary
map observer publishing to private diagnostic topics, calls only GetParameters,
and reads CARLA map metadata without changing the world:

```bash
python3 src/cuip_v2x_emergency_yield/scripts/inspect_shoulder_runtime \
  --output /tmp/shoulder_inspection --seconds 10
ros2 topic echo /v2x/emergency_yield/status
```

Status retains legacy fields and adds `pull_over_enabled`, `shoulder_search`
(candidate rows and rejection reasons), `shoulder_candidate_count`,
`selected_shoulder_candidate`, `relative_motion`, `selected_yield_behavior`,
`planning_available`, `planning_result`, `planning_blocker`, `fallback_reason`.
`shoulder_available` stays false because no executable maneuver is available.

## Validation and reproducible scenario matrix

```bash
source setup_phase2.bash
export ROS_LOG_DIR=/tmp/cuip_shoulder_tests
colcon test --base-paths src --packages-select cuip_v2x_emergency_yield --event-handlers console_direct+
colcon test-result --test-result-base build/cuip_v2x_emergency_yield --verbose
```

Tests isolate DDS to a private loopback domain; no real vehicle or live CARLA is
controlled. `test_shoulder_search.py` covers native snapshot geometry and policy.
`test_ros_integration.py` exercises real DDS and a fixture stop service, both with
optional screening disabled/enabled, and separately proves monitoring-only sends
no stop or route command while publishing a selected target and RViz markers.

| Requested case | Reproducible coverage / result scope |
| --- | --- |
| 1. Approaching from behind, shoulder ahead | Native-geometry fixture + reliable motion + selected target; ROS marker test. No physical maneuver. |
| 2. Shoulder too far / insufficient time | Timing rejection, winding-route >4 km fixture, beyond-goal rejection. |
| 3. No route shoulder | Native-adjacency/disconnected fixture; current live map has zero shoulders. |
| 4. Ambulance <=50 m | Direct controlled-stop policy test. |
| 5. Occupied shoulder | Static/swept-region rejection and stale/missing-object rejection. |
| 6. V2X loss while yielding | Real DDS fallback tests retain own stop; monitoring-only retains no-release decision. |
| 7. Shoulder stop, pass and rejoin | **Blocked / not demonstrated.** Requires mapped shoulder and verified native goal/trajectory/rejoin integration. |
| 8. Monitoring-only | Real DDS, selected target/markers, zero service calls and no route publisher. |

Future disposable CARLA validation must establish map-consistent shoulder entry
and exit, unchanged original mission goal, accepted planner trajectories, actual
footprint containment/standstill and clearance, plus safe pull-out before enabling
a maneuver writer. This patch does not weaken reroute or planner safety checks.
Record that future run, separately from these fixture tests:

```bash
ros2 bag record -o /tmp/shoulder_trial \
  /clock /v2x/srm /v2x/emergency_yield/status \
  /v2x/emergency_yield/shoulder_candidates /map/vector_map \
  /localization/kinematic_state /perception/object_recognition/objects \
  /planning/mission_planning/route /planning/scenario_planning/trajectory \
  /api/routing/state /api/operation_mode/state \
  /control/vehicle_cmd_gate/is_stopped /control/command/control_cmd
```

## Change inventory and validation result

Modified package files:

| File | Change |
| --- | --- |
| `src/map_observer.cpp` | Native shoulder polygons/bounds, shared-boundary adjacency, crosswalks and intersection metadata. |
| `cuip_v2x_emergency_yield/emergency_yield_node.py` | Optional map/object subscriptions, screening, markers and additive status fields; existing stop writer retained. |
| `launch/emergency_yield.launch.py` | Optional enable override; automatically starts observer when enabled. |
| `config/emergency_yield.yaml` | Default-disabled parameters and read-only vehicle/planner input paths. |
| `package.xml`, `CMakeLists.txt` | Dependencies, new tests, inspection tool and document installation. |
| `test/test_ros_integration.py` | Enabled/disabled fallback and monitoring-only DDS/service tests. |
| `README.md` | Feature/status link and correction to historical parking-side observation. |

Added package files:

- `cuip_v2x_emergency_yield/shoulder_search.py`: geometry, footprint, occupancy and timing screening.
- `cuip_v2x_emergency_yield/shoulder_policy.py`: bounded optional search and existing-stop fallback.
- `scripts/inspect_shoulder_runtime`: non-actuating live capability/map inspection.
- `test/test_shoulder_search.py`: geometry/policy regression scenarios.
- `SHOULDER_PULL_OVER.md`: this implementation and validation report.

Build succeeded. All **114 pytest cases** passed across **4 CTest suites**:
63 original core cases, 27 shoulder-screening cases, 21 runner lifecycle cases,
and 3 real DDS integration cases. DDS tests ran on a private loopback domain with
a fixture stop service; CARLA map access was substituted there. Live CARLA and
Autoware inspection was read-only and the existing controller was not restarted.
Detailed results: `validation/shoulder_pull_over_20261030/report.json` and
`build/cuip_v2x_emergency_yield/test_results/cuip_v2x_emergency_yield/`.
