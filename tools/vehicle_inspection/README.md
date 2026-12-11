# Vehicle compatibility inspection tool (read-only)

A standalone tool for stage B preparation (`VEHICLE_TEST_PLAN.md`). It automates
`VEHICLE_COMPATIBILITY_CHECKLIST.md`. It is **not** part of the ROS package: it is not installed,
not imported by the coordinator, and needs neither this package built nor installed. It needs only
Python 3 and ROS 2 Humble rclpy from the vehicle's environment.

| File | Purpose |
|---|---|
| `ey_vehicle_inspect.py` | The inspection script (reviewed 2026-12-11) |
| `reference_interfaces.json` | Field definitions of every message/service type the coordinator uses, from the development Autoware build. The same data is embedded in the script; this copy is for review |
| `SHA256SUMS` | Checksums of the two files above |
| `VALIDATION.md` | Local validation results |

Check the files before use: `sha256sum -c SHA256SUMS`.

## What it collects

- Software: the OS, `ROS_DISTRO`, `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`, `ROS_LOCALHOST_ONLY`, the overlay order
  (`AMENT_PREFIX_PATH`), and package prefixes. With `--autoware-ws` it also records the HEAD, branch,
  remote and dirty-file count of every Git repository under `<ws>/src` (depth ≤ 4), and the
  `autoware_launch` commit compared with the development reference `78b135dd`. It reads the
  behavior-module preset (side shift, goal/start planner) and the hashes of an installed
  `cuip_v2x_emergency_yield` config.
- DDS: the Cyclone/Fast DDS configuration files and lease durations, compared with
  `watchdog.respawn_delay_s`.
- Processes (from `/proc`): `vehicle_model`, `sensor_model` and `map_path` from the launch
  arguments; the `vehicle_info.param.yaml` contents and hash; V2X-like processes; any emergency
  yield process that is already running.
- Clock: `timedatectl show`, `chronyc -n tracking` / `sources`, and the offset against the 0.05 s limit.
- ROS graph: the nodes (and duplicates), topics, services and the servers of each service.
- Interface checks:
  - Every topic the coordinator subscribes: publisher identity, type, QoS compatibility
    with the coordinator's request, and the definition against the reference.
  - Every topic it would publish: the subscribers and their QoS.
  - Every service it may call: presence and type only, never called.
  - Must-be-absent publishers: `/clock`, and the coordinator's own status and heartbeat topics.
- Samples (bounded window): rate, gaps, header age, future-stamped and non-monotonic stamps. For
  SRM/BSM (and other V2X-like String topics) up to 50 payloads, the JSON schema paths, station IDs,
  `responseType` values and the J2735 `secMark`/`second` offset against the host clock. Small
  latched state is kept as YAML: projector, mode, routing state, `is_stopped`, route summary,
  velocity limits, diagnostics names and levels.
- Report: `report.md` (summary, **missing evidence**, **needs attention**), `report.json` (all
  data), `samples/*.jsonl`, in a new folder `~/ey_vehicle_inspection_<UTC>/`. It never
  overwrites an earlier report.

## Read-only guarantees (enforced in code)

- At most one ROS participant: a hidden observer node `/_ey_readonly_inspect_<pid>`.
  - `create_publisher` returns an inert object, so rclpy's own `/parameter_events` publisher
    is never created. (A plain rclpy node, and every `ros2 topic echo`, publishes one
    parameter event at start.)
  - rosout and the parameter services are disabled; `create_client` and `create_service` raise.
  - The report shows the observer's own endpoints, which must be empty.
- Subscriptions only, for a bounded window (`--window-s`, 5–300 s), with a hard stop
  (`--max-runtime-s`, default 600 s).
  - RELIABLE only for latched topics; BEST_EFFORT elsewhere. `/map/vector_map` is never
    subscribed.
  - Ctrl-C or the time limit writes a partial report marked INCOMPLETE.
- No `ros2` CLI (so no daemon is left running), no sudo, no shell, no service call, no
  parameter access, no route or mode change, no DDS/network/time configuration change, no
  installation.
  - Git runs with `--no-optional-locks`, so it never writes an index.
  - Remote URLs are redacted of credentials.
- `--host-only` joins no DDS domain at all.

Joining the graph is visible: DDS discovery announces one participant. That is unavoidable for
any observation.

## Usage

```bash
# In the vehicle operator's shell, vehicle setup sourced, nothing else changed.
python3 ey_vehicle_inspect.py --host-only --autoware-ws <autoware_ws>        # no ROS participant
python3 ey_vehicle_inspect.py --autoware-ws <autoware_ws> --window-s 30      # graph + QoS + rates
python3 ey_vehicle_inspect.py --autoware-ws <autoware_ws> --window-s 120     # with real SRM/BSM on
```
Options: `--out-dir`, `--discovery-s` (1–60, default 5), `--max-samples` (default 50),
`--max-runtime-s`. Exit code 0 when the report is written (also with missing evidence).

Afterwards, on the development machine: parse `samples/v2x_srm.jsonl` and `samples/v2x_bsm.jsonl` with
`srm_adapter` / `bsm_adapter` offline, fill the checklist result sheet, and review every
"missing evidence" item. Missing stays missing: no adapter or parameter change is made from a guess.
