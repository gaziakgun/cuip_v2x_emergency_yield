# Physical-vehicle compatibility checklist (read-only)

For the CUIP Pacifica computer, before stage B of `VEHICLE_TEST_PLAN.md` and after every software
change. **Every command here only reads.** None launches, sets, calls a service, publishes or
changes a parameter. Run them with the vehicle's normal stack already started by its own
operator; do not start this package for the inspection.

**Preferred:** `tools/vehicle_inspection/ey_vehicle_inspect.py` collects every section below in
one bounded, read-only run and writes a timestamped report with the missing evidence
(`tools/vehicle_inspection/README.md`, steps in `tools/vehicle_inspection/PHYSICAL_VEHICLE_STEPS.md`).
One difference from the manual commands: every `ros2` CLI command starts an rclpy node, which
publishes one `/parameter_events` message and may start the `ros2` daemon. The tool does
neither.

Rules:
- Run in the vehicle's own environment: the shell the vehicle operator uses, with the vehicle's
  setup files sourced. Do not change `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION` or the DDS
  configuration to run them.
- `ros2 topic echo` subscribes only. Use `--once` or `timeout`, and never `ros2 topic pub`,
  `ros2 service call`, `ros2 param set` or `ros2 action send_goal`.
- Save the output of each section to a dated file. A missing answer stays **missing**; do not
  guess. In particular, no message-schema adapter is written until the real SRM/BSM payloads are
  recorded and reviewed.

Record:
```
OUT=~/ey_vehicle_inspection_$(date +%Y%m%d_%H%M); mkdir -p $OUT
```
Append `| tee -a $OUT/<section>.txt` to each command.

## 1. Software identity and environment
```
lsb_release -a; uname -a
printenv | grep -E '^(ROS_|RMW_|CYCLONEDDS_|FASTRTPS_|FASTDDS_|AMENT_PREFIX_PATH|COLCON_PREFIX_PATH)' | sort
echo $ROS_DISTRO $ROS_DOMAIN_ID $RMW_IMPLEMENTATION $ROS_LOCALHOST_ONLY
ros2 doctor --report 2>/dev/null | sed -n '1,80p'
cat "${CYCLONEDDS_URI#file://}" 2>/dev/null; cat "$FASTRTPS_DEFAULT_PROFILES_FILE" 2>/dev/null
```
Workspace overlays and the Autoware commit (replace `<autoware_ws>` with the vehicle's path):
```
echo "$AMENT_PREFIX_PATH" | tr ':' '\n'
git -C <autoware_ws>/src/launcher/autoware_launch log -1 --format='%H %cd %s'
vcs log -l1 <autoware_ws>/src 2>/dev/null | head -100      # or: for d in <autoware_ws>/src/*/*; do git -C $d log -1 --oneline; done
ros2 pkg prefix autoware_launch autoware_vehicle_cmd_gate autoware_behavior_path_planner \
  autoware_external_velocity_limit_selector autoware_mission_planner cuip_v2x_emergency_yield 2>&1
```
Vehicle and sensor model actually launched:
```
ps -eo args | grep -E 'autoware.launch|vehicle_model|sensor_model' | grep -v grep | tr ' ' '\n' | grep -E 'vehicle_model|sensor_model|map_path'
ros2 pkg prefix <vehicle_model>_description && cat $(ros2 pkg prefix <vehicle_model>_description)/share/<vehicle_model>_description/config/vehicle_info.param.yaml
```
Behavior modules enabled (side shift, goal and start planner):
```
grep -nE 'launch_(side_shift|goal_planner|start_planner|static_obstacle_avoidance)_module' -A1 \
  $(ros2 pkg prefix autoware_launch)/share/autoware_launch/config/planning/preset/default_preset.yaml
```

## 2. Graph
```
ros2 node list | sort
ros2 node list | grep -iE 'v2x|srm|bsm|obu|rsu|j2735|emergency|yield'      # the real V2X chain
ros2 topic list -t | sort
ros2 service list -t | sort
ros2 node list | sort | uniq -d                                               # duplicate names (MRM risk)
```

## 3. Real SRM and BSM producers (missing evidence until recorded)
```
ros2 topic info -v /v2x/srm; ros2 topic info -v /v2x/bsm
ros2 topic list -t | grep -iE 'srm|bsm|v2x|j2735'
timeout 30 ros2 topic hz /v2x/srm; timeout 30 ros2 topic hz /v2x/bsm
timeout 10 ros2 topic echo --once --full-length /v2x/srm > $OUT/srm_sample.txt
timeout 10 ros2 topic echo --once --full-length /v2x/bsm > $OUT/bsm_sample.txt
timeout 60 ros2 topic delay /v2x/srm 2>&1 | tail -5    # only if the type has a header
```
To check: the message type (the node expects `std_msgs/msg/String` with strict JSON); publisher
node names and QoS (the node subscribes BEST_EFFORT, depth 20); the station ID field
(`requestor.id` = `["stationID", n]`); `requests` list; the J2735 `timeStamp`/`second`; the BSM
`coreData` (position, accuracy, speed, heading, size) and `vehicleAlerts` (`responseType`, lightbar,
siren); the rate; the temporary-ID behaviour. Feed the recorded samples to the package's parsers
**offline** on a development machine (`srm_adapter.parse_srm`, `bsm_adapter`) before any shadow
session. If there is no producer, or another type or schema, record that: it is a blocker for
stage B with real inputs.

## 4. Clock synchronization
```
timedatectl; chronyc tracking; chronyc sources -v
ros2 topic echo --once /clock 2>&1 | head -3        # must not exist on the vehicle (use_sim_time false)
```
Within 0.05 s (`host_max_clock_offset_s`) on the AV computer; record the OBU/RSU time source.

## 5. Localization, map and projection
```
ros2 topic info -v /localization/kinematic_state; timeout 10 ros2 topic hz /localization/kinematic_state
timeout 5 ros2 topic echo --once /localization/kinematic_state --field header
timeout 5 ros2 topic echo --once /map/map_projector_info
ros2 topic info -v /map/vector_map; ros2 topic info -v /map/map_projector_info
```
The projector must be `TransverseMercator` (WGS84 vertical datum); record the map origin and the
map version or hash.

## 6. Planning, route and operation mode
```
ros2 topic info -v /planning/mission_planning/route
ros2 topic info -v /planning/scenario_planning/trajectory
timeout 5 ros2 topic echo --once /api/routing/state; ros2 topic info -v /api/routing/state
timeout 5 ros2 topic echo --once /api/operation_mode/state; ros2 topic info -v /api/operation_mode/state
ros2 topic info -v /planning/scenario_planning/lane_driving/behavior_planning/path_with_lane_id
ros2 topic info -v /planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/output/is_reroute_available
ros2 topic info -v /planning/scenario_planning/modified_goal
ros2 service type /api/routing/change_route_points; ros2 service type /api/routing/change_route
ros2 service type /api/routing/clear_route; ros2 service type /api/operation_mode/change_to_autonomous
```
The node subscribes route, routing state, operation mode and `is_stopped` as TRANSIENT_LOCAL /
RELIABLE: each publisher must be TRANSIENT_LOCAL (shown by `-v`), or the node never receives them
and stays unavailable (fail-closed, but useless).

## 7. Stop and velocity-limit interfaces
```
ros2 service type /control/vehicle_cmd_gate/set_stop          # tier4_control_msgs/srv/SetStop
ros2 interface show tier4_control_msgs/srv/SetStop             # must have request_source
ros2 topic info -v /control/vehicle_cmd_gate/is_stopped
timeout 5 ros2 topic echo --once /control/vehicle_cmd_gate/is_stopped   # requested_sources: must be empty
ros2 topic info -v /planning/scenario_planning/max_velocity_candidates
ros2 topic info -v /planning/scenario_planning/clear_velocity_limit
timeout 5 ros2 topic echo --once /planning/scenario_planning/max_velocity
ros2 topic info -v /planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/input/lateral_offset
ros2 service list | grep -E 'set_preferred_lane|manual_lane_change'
```
Record all other stop requesters (sources) and velocity-limit senders in normal operation.

## 8. Diagnostics, watchdog and MRM
```
ros2 topic info -v /diagnostics; timeout 5 ros2 topic echo --once /diagnostics --field status 2>&1 | head -40
ros2 node list | grep -iE 'duplicated_node|diagnostic_graph|mrm|system_monitor'
ros2 param get /duplicated_node_checker update_rate 2>/dev/null   # read-only query
```
Also the DDS participant lease (Cyclone default 10 s, Fast DDS 20 s): `watchdog.respawn_delay_s`
(12 s) must exceed it, otherwise a respawn reaches the duplicated-node checker and triggers an MRM.
With Fast DDS, a reviewed change to 22 s is required.

## 9. Package installation (when installed; still read-only)
```
ros2 pkg prefix cuip_v2x_emergency_yield
ls $(ros2 pkg prefix cuip_v2x_emergency_yield)/share/cuip_v2x_emergency_yield/config/
sha256sum $(ros2 pkg prefix cuip_v2x_emergency_yield)/share/cuip_v2x_emergency_yield/config/vehicle_*.yaml
```
Compare with the reviewed commit and its config hashes.

## Result sheet

| item | value | evidence file | status (verified / missing / mismatch) |
|---|---|---|---|
| Autoware commit / preset (side shift on?) | | | |
| ROS distro, domain, RMW, DDS config | | | |
| vehicle model, sensor model, vehicle_info | | | |
| SRM producer, type, QoS, rate, schema sample | | | |
| BSM producer, type, QoS, rate, schema sample | | | |
| station IDs observed | | | |
| clock offset (AV, OBU) | | | |
| localization topic rate, frame | | | |
| projector type and origin, map hash | | | |
| route / routing state / mode QoS (transient local) | | | |
| set_stop type, is_stopped QoS, other stop sources | | | |
| velocity-limit selector, other senders | | | |
| lateral_offset subscribers | | | |
| DDS lease, duplicated-node checker | | | |
