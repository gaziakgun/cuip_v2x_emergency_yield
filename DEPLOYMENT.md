# Vehicle deployment

This package is the vehicle runtime of CUIP Emergency Yield. It has no simulator
dependency. The simulation harness lives in `cuip_v2x_emergency_yield_sim` and
must not be installed on a vehicle.

## What is deployable today

| Function | State |
| --- | --- |
| SRM reception, validation and tracking (`/v2x/srm`, station ID) | Implemented, offline-tested, observed live in simulation |
| Direction-independent trigger (100 m generic, 150 m in pull-over modes) | Implemented, offline-tested |
| Controlled in-lane stop through the vehicle command gate | Implemented, offline-tested, run in simulation; **not yet validated on the vehicle** |
| Release only after clearance beyond 150 m, release checks and operator confirmation | Implemented, offline-tested |
| Shoulder/refuge screening for behind and head-on approaches | Implemented, offline-tested |
| Request-scope verification of a native pull-over request | Implemented, offline-tested with fake service clients |
| Passage recognition for same-direction and head-on encounters | Implemented, offline-tested |
| Validation of sparse planner paths (up to 2.5 m spacing) | Implemented, offline-tested |
| Native refuge pull-over **execution** and return | **Not available on a vehicle** - see below |

The only profile that starts on a vehicle and acts is `in_lane_stop`.

## Why native pull-over execution is refused on a vehicle

`cuip_v2x_emergency_yield/deployment.py` lists the capabilities native execution
needs. Three are not satisfied, and all three depend on Autoware behaviour that
this package cannot change or prove offline:

1. **`goal_planner_refuge_entry`** - the Goal Planner has not yet produced a path
   that ends inside the selected refuge and passes the 0.30 m full-footprint
   check. In the last simulation trial its refined goal left the refuge. The
   selected target is also placed at the first pose that fits the refuge; when
   that is the refuge entrance the planner has no room for the lateral shift
   and will move the goal further than the 0.5 m tolerance this package accepts.
2. **`start_planner_forward_return`** - the Start Planner produced a reverse path
   when leaving the refuge. The path validator rejects any reverse sample and
   that rule is kept.
3. **`route_restoration_before_arrived`** - Autoware's routing API rejects a
   route change once the route state is ARRIVED. The pre-arrival stop that
   keeps the state at SET has not been demonstrated with the real stop gate.

While any of these is unsatisfied, a node configured for native execution with a
vehicle clock (`use_sim_time=false`) raises at startup and prints the list.
There is no parameter that overrides this. With `use_sim_time=true` execution is
allowed so the three items can be validated in simulation. Each entry is changed
to satisfied only by a reviewed source change after that validation.

## Required Autoware components

The node only reads topics and calls three services. Nothing in Autoware is modified.

| Interface | Type | Use |
| --- | --- | --- |
| `/v2x/srm` | `std_msgs/msg/String` (JSON) | Ambulance signal request messages, from the V2X receiver |
| `/map/map_projector_info` | `autoware_map_msgs/msg/MapProjectorInfo` | Must be `TransverseMercator` / `WGS84` |
| `/localization/kinematic_state` | `nav_msgs/msg/Odometry` | Ego pose and speed |
| `/planning/mission_planning/route` | `autoware_planning_msgs/msg/LaneletRoute` | Route identity |
| `/planning/scenario_planning/trajectory` | `autoware_planning_msgs/msg/Trajectory` | Release check |
| `/api/operation_mode/state` | `autoware_adapi_v1_msgs/msg/OperationModeState` | Autonomous mode check |
| `/api/routing/state` | `autoware_adapi_v1_msgs/msg/RouteState` | Route must be SET |
| `/control/vehicle_cmd_gate/is_stopped` | `tier4_control_msgs/msg/IsStopped` | Stop ownership |
| `/control/vehicle_cmd_gate/set_stop` | `tier4_control_msgs/srv/SetStop` | Request / release this package's own stop source |
| `/v2x/emergency_yield/confirm_resume` | `std_srvs/srv/Trigger` (provided) | Operator resume confirmation, once per encounter |
| `/v2x/emergency_yield/prepare_reset` | `std_srvs/srv/Trigger` (provided) | Operator recovery |
| `/v2x/emergency_yield/status` | `std_msgs/msg/String` (JSON, provided) | Status; see "Status schema" |

Native pull-over additionally uses (only when that mode is enabled):

| Interface | Type |
| --- | --- |
| `/api/routing/change_route_points` | `autoware_adapi_v1_msgs/srv/SetRoutePoints` |
| `/api/routing/change_route` | `autoware_adapi_v1_msgs/srv/SetRoute` |
| `.../behavior_planning/path_with_lane_id` | `autoware_internal_planning_msgs/msg/PathWithLaneId` |
| `.../behavior_path_planner/output/is_reroute_available` | `tier4_planning_msgs/msg/RerouteAvailability` |
| `/planning/scenario_planning/modified_goal` | `autoware_planning_msgs/msg/PoseWithUuidStamped` |
| `/perception/object_recognition/objects` | `autoware_perception_msgs/msg/PredictedObjects` |
| `/map/vector_map` (through the package's `map_observer`) | Lanelet2 map with `road_shoulder` lanelets |

## Install

```bash
# On the vehicle computer, with the vehicle's Autoware workspace built.
source /opt/ros/humble/setup.bash
source <autoware_ws>/install/setup.bash
mkdir -p ~/emergency_yield_ws/src && cd ~/emergency_yield_ws/src
git clone <repository> cuip_v2x_emergency_yield
cd ~/emergency_yield_ws
colcon build --packages-select cuip_v2x_emergency_yield
colcon test --packages-select cuip_v2x_emergency_yield && colcon test-result --verbose
source install/setup.bash
```

Do not copy or build `cuip_v2x_emergency_yield_sim` on the vehicle.

## Start

Startup order:

1. Autoware (localization, planning, control, ADAPI) with a route set.
2. The V2X receiver publishing `/v2x/srm`.
3. Emergency Yield:

```bash
ros2 launch cuip_v2x_emergency_yield vehicle.launch.py profile:=in_lane_stop vehicle_model:=<vehicle_model>
```

`profile:=in_lane_stop` loads `config/vehicle_in_lane_stop.yaml`
(`execute_actions: true`, native and legacy pull-over disabled).
`profile:=native_pull_over` loads `config/vehicle_native_pull_over.yaml` and is
refused at startup as described above.

To observe without commanding anything, use the development launch file, whose
defaults are non-actuating:

```bash
ros2 launch cuip_v2x_emergency_yield emergency_yield.launch.py vehicle_model:=<vehicle_model>
```

Operator actions during an encounter:

```bash
# After the ambulance has cleared 150 m and the vehicle is held stopped:
ros2 service call /v2x/emergency_yield/confirm_resume std_srvs/srv/Trigger '{}'
```

The service refuses unless clearance, stop ownership, route, trajectory and mode
checks all pass. A granted confirmation is valid for that encounter only.

## Status schema

`/v2x/emergency_yield/status` is a JSON object. `relative_motion` always contains
exactly these keys (a value that was not evaluated is `null`/`false`):

| Key | Meaning |
| --- | --- |
| `reliable` | Motion is tracked and referenced to the ego route |
| `reason` | Diagnostic reason; empty for a valid converging approach |
| `distance_m` | Horizontal distance to the ambulance |
| `longitudinal_m` | Route-relative position: negative behind, positive ahead |
| `closing_speed_mps` | Signed: ambulance speed along the route minus the ego's. Positive for a same-direction ambulance gaining from behind, negative for a head-on approach |
| `heading_error_rad` | Angle between the ambulance heading and the route tangent |
| `heading_relation` | `same_direction`, `opposite_direction`, `incompatible` or `unknown` |
| `converging` | True for behind/same-direction/closing or ahead/opposite-direction/closing |
| `approaching_from_behind`, `approaching_from_ahead` | Which converging case |
| `receding_ahead`, `receding_behind` | Moving away on the far side (used for passage) |
| `conflict_time_s` | Conservative time until the ambulance reaches the ego; only when converging |

`native_pull_over.request_scope` reports `verified`, `phase` (`pre_request` or
`owned`), the `reasons` it is not verified, and the `binding` of the active
request. `native_pull_over.passage` reports `passed`, `direction` and `reason`.
`native_execution` reports whether execution was requested and which
capabilities are unverified.

## Still requires physical-vehicle validation

Offline tests and simulation do not establish safety on the vehicle. Before
relying on the in-lane stop profile, validate on the vehicle, at low speed on a
closed course:

- the SRM format, rate and station ID of the real V2X receiver;
- that the vehicle map uses a `TransverseMercator` / `WGS84` projector;
- the stop gate's deceleration and that only this package's stop source is used;
- release after operator confirmation, and that another stop source is never cleared;
- behaviour when the SRM stream, localization or the route is lost during a hold.
