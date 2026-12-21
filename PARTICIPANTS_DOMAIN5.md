# Architecture C: DDS participants proposed for domain 5 (for the vehicle team)

**REQUIRES VEHICLE TEAM REVIEW — not deployable until approved.** Nothing here has run in domain 5 or on XM1.
The Raptor report rates, sizes and the topology were measured on XM1 by the vehicle team (2026-12-21, read-only;
§4). All other figures were measured on the development bench, in isolated localhost domain 146, with
`vehicle_hil_stop_only` (yield `feature/arch-c-native`), by
`validation/arch_c_20261218/participants_probe.py` (rclpy graph API, raw-byte subscriptions, 10 s windows).
Figures revised 2026-12-19 after the status split (11e72a6): `validation/arch_c_20261218/participants_split/`
(the profile as reviewed: detailed status off) and `participants_split_detail/` (bench-only detailed status on).
The pre-split figures are in `participants_after_fix/`.

- **Target: 3 participants.** Each process is one ROS 2 node and one DDS participant.
- **Nothing else joins domain 5.** The observer GUI is not a participant; it reads the station's local,
  read-only Unix socket. It shows the station's DBW block (the three Raptor `enabled` flags and faults) first. The A components (relay, bridges, monitor) are bench and shadow tools only.

| # | Process (node name) | Role | Lifetime |
|---|---|---|---|
| 1 | `emergency_yield` | Coordinator: in-lane stop decision; `set_stop` writer, source `cuip_v2x_emergency_yield` | Started by the operator for the test session (`vehicle_hil_stop_only.launch.py`); respawned by launch after a crash; stopped at session end |
| 2 | `emergency_yield_supervisor` | Watchdog: own `set_stop` source `cuip_v2x_emergency_yield_watchdog`; Y1 and Y2 | Same launch and lifetime as #1 (separate process by design) |
| 3 | `cuip_emergency_yield_hil_test_station` | Operator tool (arm, disarm, confirm, acknowledge, reset) **and** synthetic injector, merged | Started by the operator for the session. The injector **publisher** exists only between `inject start` and `inject stop` (or its duration, ≤ 600 s); verified on the bench: absent idle, present during the test, absent after |

## 1. Coordinator `emergency_yield`

### Publishes

| Topic | Type | QoS | Rate (bench) | Payload | Bandwidth |
|---|---|---|---|---|---|
| `/v2x/emergency_yield/status` (**compact**) | std_msgs/String (JSON) | RELIABLE, TRANSIENT_LOCAL, depth 1 | 10 Hz (every tick) | 656–821 B (bound 1 KB) | **6.5–8.2 KB/s** (was 130–176 KB/s with the full status) |
| `/v2x/emergency_yield/status_detail` (full status) | std_msgs/String (JSON) | RELIABLE, TRANSIENT_LOCAL, depth 1 | **off in this profile**; bench only: 1 Hz or on change | 12.9–17.6 KB | 0 (bench only: 12.9–17.6 KB/s) |
| `/v2x/emergency_yield/heartbeat` | std_msgs/String | RELIABLE, VOLATILE, 10 | 10 Hz | 260–406 B | 2.6–4.0 KB/s |
| `/v2x/emergency_yield/faults` | std_msgs/String | RELIABLE, TRANSIENT_LOCAL, 1 | 1 Hz + on change | 96 B | 0.1 KB/s |
| `/planning/planning_factors/v2x_emergency_yield` | autoware_internal_planning_msgs/PlanningFactorArray | RELIABLE, VOLATILE, 1 | 10 Hz | 24–332 B | 0.2–3.3 KB/s |
| `/v2x/emergency_yield/virtual_wall` | visualization_msgs/MarkerArray | RELIABLE, VOLATILE, 1 | 10 Hz | 248–1372 B | 2.5–13.7 KB/s |
| `/v2x/emergency_yield/shoulder_candidates` | visualization_msgs/MarkerArray | RELIABLE, TRANSIENT_LOCAL, 1 | 0 (pull-over off) | — | — |
| `/rosout`, `/parameter_events` | standard | standard | on events | — | negligible |

**Review points:**

- **The planning-factors topic is Autoware-facing.** It is existing `hil_stop_only` behaviour while the stop
  authority is active, and it is visible to Autoware's planning-factor consumers (API, RViz).
- **Status split (2026-12-19).** The status is now compact: the essentials at 10 Hz, at most 1 KB. The full
  status (all tracks, source quality flags, clusters, latency statistics) is a separate topic, off in this
  profile. The profile refuses to start with `status.compact` false, and with `status.detail_enabled` true
  outside an isolated bench. It is publishing only: no decision changed, and the single-publisher check on
  `/status` is unchanged.
- **Largest remaining items (not changed):**
  - the supervisor's `/diagnostics` (≤ 27 KB/s in an encounter) and its status on change (≤ 22 KB/s);
  - the coordinator's `virtual_wall` (≤ 13.7 KB/s).

### Subscribes

| Topic | Type | QoS |
|---|---|---|
| `/localization/kinematic_state` | nav_msgs/Odometry | BEST_EFFORT, VOLATILE, 1 |
| `/planning/scenario_planning/trajectory` | autoware_planning_msgs/Trajectory | BEST_EFFORT, VOLATILE, 1 |
| `/planning/mission_planning/route` | autoware_planning_msgs/LaneletRoute | RELIABLE, TRANSIENT_LOCAL, 1 |
| `/api/routing/state` | autoware_adapi_v1_msgs/RouteState | RELIABLE, TRANSIENT_LOCAL, 1 |
| `/api/operation_mode/state` | autoware_adapi_v1_msgs/OperationModeState | RELIABLE, TRANSIENT_LOCAL, 1 |
| `/map/map_projector_info` | autoware_map_msgs/MapProjectorInfo | RELIABLE, TRANSIENT_LOCAL, 1 |
| `/map/vector_map` | autoware_map_msgs/LaneletMapBin | RELIABLE, TRANSIENT_LOCAL, 1 (**one transfer of the whole map at start**: the size of the vehicle's map) |
| `/control/vehicle_cmd_gate/is_stopped` | tier4_control_msgs/IsStopped | RELIABLE, TRANSIENT_LOCAL, 1 |
| `/v2x/emergency_yield/supervisor/status` | std_msgs/String | RELIABLE, TRANSIENT_LOCAL, 1 |
| `/v2x/emergency_yield/supervisor/heartbeat` | std_msgs/String | RELIABLE, VOLATILE, 10 |
| `/v2x_hil/observations/bsm`, `/v2x_hil/observations/srm` | std_msgs/String | BEST_EFFORT, VOLATILE, 20 |
| `/raptor_dbw_interface/brake_report`, `/accelerator_pedal_report`, `/steering_report` (namespace `dbw_interlock.namespace`) | raptor_dbw_msgs/BrakeReport, AcceleratorPedalReport, SteeringReport | BEST_EFFORT, VOLATILE, 1 (**added 2026-12-19, the DBW interlock: subscribe only**) |

**DBW interlock (2026-12-19).** The coordinator reads only `enabled` and the fault flags of the three reports,
to refuse arming and block new stops while the DBW is not verified disabled (H2_TEST_CARD.md P4/A11). It
publishes nothing to any Raptor topic. It adds a second reader (after the station's) to each of three existing
Raptor topics; the participant count is unchanged. Received bandwidth: see "Raptor reports, measured on XM1"
below (about 25 KB/s for our 2 readers together).

**The operational OBU SRM/BSM topics are not subscribed.** Start is refused unless both inputs are under
`/v2x_hil/` and the only station is `0xF0000001`. The probe found no operational `/v2x` topic.

### Services and clients

- **Servers:**
  - `/v2x/emergency_yield/{arm, disarm, acknowledge_alarms, confirm_resume, prepare_reset, clear_failure}`;
  - `/emergency_yield/release_yield`;
  - standard parameter services (parameter updates are rejected at runtime).
- **Clients:** **`/control/vehicle_cmd_gate/set_stop` only.** No velocity-limit, route or operation-mode client
  exists (`action_authority`, locked at start). Request rate: a stop or release only on a decision, with retries
  limited to 1 request/s by the retry policy (F5).

## 2. Supervisor `emergency_yield_supervisor`

| Direction | Topic | Type | QoS | Rate | Bandwidth |
|---|---|---|---|---|---|
| pub | `/v2x/emergency_yield/supervisor/heartbeat` (Y2) | std_msgs/String | RELIABLE, VOLATILE, 10 | 10 Hz (10.0 Hz measured after the fix) | ≈ 1 KB/s (100 B) |
| pub | `/v2x/emergency_yield/supervisor/status` | std_msgs/String | RELIABLE, TRANSIENT_LOCAL, 1 | 1 Hz idle, on change (up to 14 Hz in an encounter) | 1.4–22 KB/s |
| pub | `/diagnostics` | diagnostic_msgs/DiagnosticArray | RELIABLE, VOLATILE, 10 | 13–25 Hz | 5–26 KB/s |
| sub | `/v2x/emergency_yield/heartbeat` | std_msgs/String | RELIABLE, VOLATILE, 10 | — | — |
| sub | `/control/vehicle_cmd_gate/is_stopped` | tier4_control_msgs/IsStopped | RELIABLE, TRANSIENT_LOCAL, 1 | — | — |
| sub | `/localization/kinematic_state` (H2 lock) | nav_msgs/Odometry | BEST_EFFORT, VOLATILE, 1 | — | — |

- **Services:** `/emergency_yield_supervisor/reset`, plus parameter services.
- **Clients:** **`/control/vehicle_cmd_gate/set_stop` only.**
- **Review point:** `/diagnostics` is a shared Autoware topic.
- **Heartbeat rate note:** the first bench measurement gave 7.9 Hz (timer-phase slip, mean period 0.127 s). This
  was fixed in 6aa340c (half-tick tolerance); the re-probe measured 10.07 Hz idle and 9.97 Hz in an encounter
  (`validation/arch_c_20261218/participants_after_fix/`).

## 3. Station `cuip_emergency_yield_hil_test_station`

| Direction | Topic | Type | QoS | Rate | Bandwidth | When |
|---|---|---|---|---|---|---|
| pub | `/v2x_hil/observations/bsm` | std_msgs/String (J2735-shaped JSON, station `0xF0000001`, emergency, siren + lights) | BEST_EFFORT, VOLATILE, 1 | 10 Hz | ≈ 4.1 KB/s (416 B) | **only during a test** |
| sub | `/control/vehicle_cmd_gate/is_stopped` | tier4_control_msgs/IsStopped | RELIABLE, TRANSIENT_LOCAL, 1 | — | — | always |
| sub | `/v2x/emergency_yield/status` (compact) | std_msgs/String | RELIABLE, TRANSIENT_LOCAL, 1 | — | receives 6.5–8.2 KB/s | always |
| sub | `/v2x/emergency_yield/status_detail` | std_msgs/String | RELIABLE, TRANSIENT_LOCAL, 1 | — | 0 (no publisher in this profile) | always |
| sub | `/v2x/emergency_yield/supervisor/status` | std_msgs/String | RELIABLE, TRANSIENT_LOCAL, 1 | — | — | always |
| sub | `/raptor_dbw_interface/brake_report` | raptor_dbw_msgs/BrakeReport (`enabled`, `fault_brake_system`) | BEST_EFFORT, VOLATILE, 1 | 100 Hz (measured on XM1, 2026-12-21) | receives 4.01 KB/s (40 B) | always, when `raptor_dbw_msgs` is installed |
| sub | `/raptor_dbw_interface/accelerator_pedal_report` | raptor_dbw_msgs/AcceleratorPedalReport (`enabled`, `fault_accel_pedal_system`, `fault_ch1`, `fault_ch2`) | BEST_EFFORT, VOLATILE, 1 | same | same | same |
| sub | `/raptor_dbw_interface/steering_report` | raptor_dbw_msgs/SteeringReport (`enabled`, `fault_steering_system`) | BEST_EFFORT, VOLATILE, 1 | same | same | same |

- **Service clients (temporary):** created only for an operator command, then destroyed:
  - `std_srvs/Trigger` to the coordinator's and supervisor's services;
  - `set_stop` **only** during `reset --confirm-scene-clear` (R1: own sources only).
  - At idle the station has **no** clients (verified).
- **Injector guard:** it refuses to start if another publisher exists on `/v2x_hil/observations/bsm`.
- **DBW monitor (added 2026-12-19, XM1_DBW_FINDINGS.md §4 item 5; H2_TEST_CARD.md P4, P13, A11):**
  - **Subscribe only.** The station publishes nothing to any Raptor or vehicle topic and creates no client
    for them (tested: `test_station_dbw_monitor_subscribes_only_and_reads_the_reports`).
  - It reads each report's `enabled` flag and fault flags. The station status (`dbw` block) and the observer
    GUI show them, with the verdict `DBW DISABLED` only when all three reports are fresh (≤ 0.5 s), not enabled
    and fault-free; otherwise `DBW UNKNOWN: do not arm` or `DBW ENABLED OR FAULT: ABORT (A11)`. It keeps a
    per-session record of any enabled/fault report.
  - It does not use `/vehicle/status/control_mode` (D13). It is display only: it gates no command.
  - Namespace `--dbw-namespace` (default `/raptor_dbw_interface`; confirmed by the vehicle team 2026-12-21).
  - Best effort, depth 1: compatible with Raptor's reliable publishers. A best-effort reader sends no
    acknowledgments, so Raptor's writers do no resends for it. It adds one reader to each of three existing
    Raptor topics; the participant count is unchanged (still 3).
  - Received bandwidth: measured on XM1 (below), about 12 KB/s for the station's three readers.
  - Without `raptor_dbw_msgs` (the bench) there is no subscription and the station shows UNKNOWN with
    `raptor_dbw_msgs not installed`. The package does not declare a dependency on it (optional import).
- **Bench-only setting:** the bench H2 override is refused outside an isolated bench domain.

## 4. Totals (bench, one encounter)

Per participant, published payload in KB/s, as idle-armed / encounter. Before is the full status at 10 Hz;
after is 11e72a6.

| Participant | Before | After (profile: detail off) | After, bench detail on |
|---|---|---|---|
| Coordinator `emergency_yield` | 135.4 / 196.8 | **11.9 / 29.3** | 25.3 / 47.4 |
| Supervisor `emergency_yield_supervisor` | 7.6 / 49.1 | 7.7 / 50.0 (unchanged) | 7.7 / 50.4 |
| Station (injector only during a test) | 0 / 4.1 | 0 / 4.1 | 0 / 4.2 |
| **Total** | **143.1 / 250.1** | **19.7 / 83.5** | 33.1 / 102.0 |

| | Steady state, armed, no encounter | During an encounter |
|---|---|---|
| Published by the three participants (profile as reviewed) | **≈ 20 KB/s** (coordinator 11.9, supervisor 7.7) — was ≈ 143 KB/s | **≈ 84 KB/s** (coordinator 29.3, supervisor 50.0, station 4.1) — was ≈ 250 KB/s |
| Same, bench-only detailed status on | ≈ 33 KB/s | ≈ 102 KB/s |
| Topics added to domain 5 | 8 `/v2x/emergency_yield/*` published (the detail topic has a subscriber, the station, but no publisher in this profile), 1 `/v2x_hil/*` (only during a test), 1 planning-factors topic | same |
| Writers on `set_stop` | 2 (coordinator, supervisor), plus the station's temporary R1 client | same |

The figures are payload bytes. DDS overhead and the local versus network transport depend on the vehicle's
CycloneDDS configuration, which this project does not change. On XM1, all three participants run on the same
host as Autoware.

### Raptor reports, measured on XM1 (vehicle team, 2026-12-21; docs/XM1_DBW_FINDINGS.md §7)

| Topic | Rate | Period | Size / bandwidth (one reader) |
|---|---|---|---|
| `/raptor_dbw_interface/brake_report` | 100 Hz | 0.008–0.012 s | 40 B, 4.01 KB/s |
| `/raptor_dbw_interface/accelerator_pedal_report` | 100 Hz | 0.008–0.012 s | not given separately |
| `/raptor_dbw_interface/steering_report` | 100 Hz | 0.008–0.012 s | not given separately |

- **Received load for our 2 readers (coordinator and station) on the three reports: about 25 KB/s.**
- `dbw_report_max_age_s` 0.5 s is about 40× the measured 0.010 s period.
- **Topology:** the Raptor interface and the CAN nodes run on the separate control computer. XM1 and the
  control computer are connected by a **direct Ethernet link on `enp3s0f3`, with no other devices**. Domain-5
  traffic leaves XM1 only on that link (XM1's `CYCLONEDDS_URI` names `enp3s0f3`). Accepted by the vehicle team
  2026-12-21. The Raptor reports reach our readers over this link; our own participants' traffic stays on XM1
  except where a reader on the control computer subscribes to it.

### Session recorder (vehicle team; H2_TEST_CARD.md §6a)

| Participant | Owner | Lifetime | Counted in "exactly 3" |
|---|---|---|---|
| **Session recorder: vehicle team's own read-only recorder (ros2 bag), session-only, not part of the yield package** | Vehicle team | Started before the first `arm`, stopped after the last R1 | **No.** "Exactly 3" is the rule for the yield package's participants (coordinator, supervisor, station) |

- For the pass-criterion-6 evidence (H2_TEST_CARD.md §6a). It subscribes only (three Raptor reports,
  `dbw_enabled`, `fault_actions_report`, the gate's `is_stopped` and `control_cmd`, and our status, heartbeat
  and fault topics); it publishes nothing.
- **Disk and CPU on XM1 (estimate, not measured; small for a short H2 session):** about 500–700 messages/s,
  mostly the three Raptor reports at 100 Hz each; payload about 30–40 KB/s (Raptor reports about 12 KB/s, our
  topics about 15 KB/s, `control_cmd` and the rest a few KB/s), up to about 100 KB/s on disk with the storage
  overhead. That is **under about 0.4 GB per hour**; a one-hour H2 session needs well under 1 GB of free disk.
  CPU: one recorder process, a few percent of one core. The vehicle team checks the free disk before the
  session.
