# Native Autoware integration — disabled, dry-run first

**Phase 2A:** Shoulder screening now returns a deterministic candidate pool along
all remaining preferred route sections within the configured horizon. Crossing
permission, complete route connectivity, actual footprint and the unchanged
0.30 m margin are required for selection. Before a route attempt, the bridge
checks every screened candidate against native elevation and the current plan;
it can choose a farther eligible shoulder. These checks do not establish
hypothetical planner feasibility. `planner_feasibility` describes
correlated feedback for the current owned route only. Selection is locked once a
route change is attempted; no alternative routing trial or unknown-outcome retry
is introduced. Task 5G removes external validation artifacts and shoulder
allowlists. Discovery and runtime preflight do not grant execution authority.
Phase 1.1's explicit operator resume confirmation remains required. See
[Phase 2A results and scope](validation/phase2a_20261110/REPORT.md).

The optional native coordinator preserves the current per-source controlled-stop
fallback and both `carla_gnss` / `autoware_map` projection modes. It imports no CARLA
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
- Candidate selection uses the existing forward route/map search, not fixed lanelet
  IDs. A shared native boundary with explicit `lane_change=yes` is required for
  native execution. Observer metadata adds actual shoulder centerline elevation,
  crossing permission and the existing parking/refuge distinction. Maps are not edited.
- Before a route request, the complete published LaneletRoute (UUID, start, goal,
  segments, every alternative and goal-modification permission) is serialized into
  an immutable mission snapshot. Return trims passed prefix sections at the unique
  original road section adjoining the selected shoulder; the remaining original
  corridor and destination are preserved exactly.
- A prior refuge destination cannot be adopted as a newly discovered original
  mission after a restart. Snapshots are held in memory; there is no automatic
  restoration after process loss. Existing hold ownership stays conservative.
- The current ego footprint and current native behavior/trajectory must be safe
  before requesting a new route. After the request, a different published route,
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
- Detection radius 150 m, critical distance 100 m, planning timeout 5 s,
  execution timeout 60 s, stopped threshold 0.15 m/s.
- Modified-goal tolerances: 0.5 m horizontal, 0.1 m vertical, 0.3 rad heading.
- Localization jump guard 2 m above displacement supported by observed motion.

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

## Validation and limits

Tests use mocked clients/futures or private-domain fixture services. No live
routing, stop, resume or vehicle-motion command is sent. The node dry-run tests
mock the entire ROS boundary and forbid importing CARLA in both projection modes.
Existing controlled-stop DDS tests retain their private loopback domain and fake
stop server; they do not contact the running simulation.

Production build and tests are isolated under `/tmp/cuip_native_pull_over.2aSDNs`:
`CUIP_INSTALL_SIM_TOOLS=OFF`, `AMENT_CMAKE_SYMLINK_INSTALL=OFF`, `BUILD_TESTING=ON`.
The ordinary workspace install, live CARLA, live Autoware and maps are untouched.
Reproduction from the package workspace (use a fresh temporary build root):

```bash
source /opt/ros/humble/setup.bash
source /home/gazi/cuip_aai_ws/install/setup.bash
native_check_root="$(mktemp -d /tmp/cuip_native_check.XXXXXX)"
CCACHE_DISABLE=1 colcon --log-base "$native_check_root/log" build \
  --base-paths src/cuip_v2x_emergency_yield --packages-select cuip_v2x_emergency_yield \
  --build-base "$native_check_root/build" --install-base "$native_check_root/install" \
  --cmake-args -DCUIP_INSTALL_SIM_TOOLS=OFF -DAMENT_CMAKE_SYMLINK_INSTALL=OFF -DBUILD_TESTING=ON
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
- `src/map_observer.cpp`: read-only crossing permission and native centerline Z metadata.
- `launch/emergency_yield.launch.py`, `config/emergency_yield.yaml`: default-off native overrides.
- `CMakeLists.txt`, `package.xml`: production build/test registration and dependencies.
- `README.md`, `SHOULDER_PULL_OVER.md`, `NATIVE_PULL_OVER.md`: scope and current limitations.

Added tests: `test/test_native_pull_over.py`, `test/test_routing_adapter.py`,
`test/test_native_node.py`. Existing stop adapter, projection modules, tracker,
SRM parser and core stop decision source are retained.

No map, Autoware source/parameters, vehicle-control setting, live process or normal
workspace install was modified by this development. No live route, stop, resume,
engage or vehicle-motion command was issued. Execution remains disabled.
