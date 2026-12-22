# Local validation of ey_vehicle_inspect.py (2026-12-11, development machine only)

Script sha256 `5a2d4da590ec002e2cdfdd846df88aa26ae58b8c8da96b65c21c807e82aa3d13` (unchanged since
this validation). It has not been run on the physical vehicle.

## Setup

- Isolated graph: `ROS_DOMAIN_ID=77`, `ROS_LOCALHOST_ONLY=1`, `CYCLONEDDS_URI` unset. The
  simulator domains (0, 180, 191) were not touched.
- Environment: ROS 2 Humble, Cyclone DDS, the development Autoware build sourced.
- A fixture process provided a small fake graph:
  - String publishers on `/v2x/srm` (RELIABLE) and `/v2x/bsm` (BEST_EFFORT) with J2735-like JSON
    at 10 Hz;
  - `/localization/kinematic_state` at 10 Hz;
  - `/api/operation_mode/state` published VOLATILE (a deliberate QoS mismatch);
  - a latched `/control/vehicle_cmd_gate/is_stopped`;
  - a RELIABLE/TRANSIENT_LOCAL subscriber on `max_velocity_candidates`;
  - a `set_stop` server that counts calls.

  The fixture also listened on `/parameter_events` and `/rosout`, and queried the observer
  node's endpoints from outside. **The fixture is not in this repository**, because it publishes
  vehicle-interface topics and must never run near a vehicle.

## Results

| Check | Result |
|---|---|
| Observer endpoints seen from outside the process | 0 publishers, 0 services, 0 clients (only subscriptions) |
| `set_stop` calls received by the fixture | 0 |
| `/parameter_events` or `/rosout` messages from the observer | 0 |
| Observer self-check in the report | empty |
| Deliberate QoS mismatch (`/api/operation_mode/state` VOLATILE vs TRANSIENT_LOCAL) | reported under "needs attention" |
| Latched message (`is_stopped`) | received once, header age reported |
| SRM/BSM | 10.0 Hz each, 50 payloads kept, schema paths, station IDs (`19`, `0A0B0C0D`), `responseType` and J2735 offset extracted |
| Type definitions | all matched the embedded reference |
| Absent topics and services (route, map, trajectory, routing services) | listed as missing evidence (native-only items as attention) |
| Git (`--autoware-ws` on the development Autoware) | 39 repositories; `autoware_launch` found at the reference commit; no `.git/index` modified |
| `--host-only` | report written, no ROS participant |
| SIGINT during sampling | partial report written, marked `INCOMPLETE: interrupted` |
| Repository discovery | first run missed `autoware_launch` nested inside a Git checkout of `src`; fixed before the checksum above |
| Observer QoS | changed before the checksum above: RELIABLE only for latched topics |

Not validated: a real Autoware graph on the vehicle network, Fast DDS, real SRM/BSM payloads,
`chronyc` output on the vehicle.
