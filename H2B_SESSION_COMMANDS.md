# H2b session commands: creep-speed braking test (DBW ENABLED, Autoware-driven)

**REQUIRES VEHICLE TEAM REVIEW — not deployable until approved.** The profile `vehicle_hil_h2b` starts in
approved mode only with an approval for stage **`H2b`** (`vehicle_hil_approval.py`, a separate approval commit;
an `H2` approval does not start it). Every other approved-mode rule of H2 applies unchanged (domain, host,
machine-id, RMW, CycloneDDS hash, expiry). Items marked **OPEN** must be closed by the vehicle team first.

**What is tested.** Autoware drives XM1 in AUTONOMOUS at a 3 m/s target on a straight road; the DBW is enabled; the
safety driver is ready. A synthetic ambulance is injected behind; the coordinator places the gate stop; we measure
the stop through gate → Raptor speed mode (D1: only `speed_cmd = 0` reaches the DBW; brake `pedal_cmd` is always 0;
`AKit_SpeedModeDecelLim = 0`). Nothing in the gate, Autoware or Raptor is changed.

## Terminals (on XM1, the approved shell: domain 5, the approved CycloneDDS XML)

| T | Process | Command |
| --- | --- | --- |
| T1 | Recorder (vehicle team; read-only) | the bag command below, started before the first `arm` |
| T2 | Coordinator + supervisor | `ros2 launch cuip_v2x_emergency_yield vehicle_hil_h2b.launch.py authorize_hil:=vehicle_hil_h2b vehicle_model:=<model>` |
| T3 | Station | `script -f station_$(date -u +%Y%m%dT%H%MZ).log -c "ros2 run cuip_v2x_emergency_yield hil_test_station --profile vehicle_hil_h2b --status-socket /tmp/h2b_station.sock"` |
| T4 | Observer (read-only, no participant) | `vehicle_test_arch_c_observer --status-socket /tmp/h2b_station.sock` |
| T5 | Autoware (vehicle team) | velocity limit and engage, below |

Before T2: `ros2 run cuip_v2x_emergency_yield vehicle_hil_approval_values.py --check` → `all approved-mode rules pass`.
T2 logs `VEHICLE HIL H2b — DBW ENABLED — vehicle moving`; the station prints the same banner on `status`.

## Bag (T1)

```bash
ros2 bag record -o h2b_session_$(date -u +%Y%m%dT%H%MZ) \
  /raptor_dbw_interface/brake_report /raptor_dbw_interface/accelerator_pedal_report \
  /raptor_dbw_interface/steering_report /raptor_dbw_interface/dbw_enabled /raptor_dbw_interface/fault_actions_report \
  /control/vehicle_cmd_gate/is_stopped /control/command/control_cmd \
  /v2x/emergency_yield/status /v2x/emergency_yield/heartbeat /v2x/emergency_yield/faults \
  /v2x/emergency_yield/supervisor/status /v2x/emergency_yield/supervisor/heartbeat /v2x_hil/observations/bsm \
  /localization/kinematic_state /vehicle/status/velocity_status /api/operation_mode/state \
  /sensing/imu/imu_data /sensing/imu \
  /raptor_dbw_interface/accelerator_pedal_cmd /raptor_dbw_interface/brake_cmd /raptor_dbw_interface/steering_cmd \
  /raptor_dbw_interface/gear_cmd /raptor_dbw_interface/misc_cmd /raptor_dbw_interface/global_enable_cmd \
  /raptor_dbw_interface/enable /raptor_dbw_interface/disable \
  /planning/scenario_planning/max_velocity
```

- The first 13 topics are the H2 list (H2_TEST_CARD.md §4).
- **OPEN (IMU):** `/sensing/imu/imu_data` (corrected) and `/sensing/imu` (raw) are the names in the development
  copy of `pacifica_sensor_kit_launch` (`pacifica_imu.launch.xml`: `imu_corrector` input `/sensing/imu`, output
  `imu_data` in namespace `imu`). The vehicle team confirms the names on XM1 (`ros2 topic list | grep imu`).
- **OPEN (Raptor commands):** the `*_cmd`, `enable` and `disable` names are what `raptor_dbw_interface` publishes
  in the development copy (`raptor_dbw_interface.cpp`, absolute names) and what `raptor_dbw_can` subscribes to in
  its namespace `raptor_dbw_interface`. The vehicle team confirms them on XM1.

## Velocity limit 3 m/s and engage (T5, vehicle team)

**OPEN (velocity-limit API).** In the development copy the operator limit enters the
`external_velocity_limit_selector` on `/planning/scenario_planning/max_velocity_default`
(`autoware_internal_planning_msgs/msg/VelocityLimit`); the selected limit is `/planning/scenario_planning/max_velocity`.
If the vehicle team's Autoware tools are used:

```bash
ros2 topic pub --once /planning/scenario_planning/max_velocity_default \
  autoware_internal_planning_msgs/msg/VelocityLimit "{max_velocity: 3.0, sender: 'h2b_operator'}"
ros2 topic echo --once /planning/scenario_planning/max_velocity        # expect max_velocity: 3.0
```

- Use the vehicle team's own tool if XM1 has one. `/api/autoware/set/velocity_limit` exists only if the tier4 IV
  API adaptor runs on XM1 (OPEN).
- `ros2 topic pub` is a short-lived participant on domain 5: the vehicle team decides (PARTICIPANTS_DOMAIN5.md).
- **Never** send a `VelocityLimitClearCommand` for a sender that has no entry: on an empty table the selector
  publishes 0 m/s.
- Engage: the vehicle team's normal procedure (AUTONOMOUS). Check that `status` shows `operation_mode AUTONOMOUS`
  and that the vehicle holds about 3 m/s.

## Per run (T3)

1. `status`: banner `H2b — DBW ENABLED — vehicle moving`; DBW verdict `H2b DBW ENABLED` (station and
   coordinator, all three reports fresh, no fault); coordinator IDLE, no faults, no alarms; supervisor alive;
   `gate_sources []`; ego speed ≤ 3.5 m/s.
2. `arm`. Refusals name the condition: `DBW not verified enabled (H2b): …`, `Autoware not AUTONOMOUS …`,
   `H2 lock: ego speed … > h2.max_speed_mps 3.5`, `… report … old`. Fix it or end the session.
3. `inject behind 60 15` (start 60 m behind, 3.5 m left, heading = ego heading; refused if the pose is older than
   0.5 s). Expect the stop request about 1 s later and the stop.
4. After the stop (held, no motion): safety driver **B** → disengage (Autoware not AUTONOMOUS) → `inject stop` →
   R1 `reset --confirm-scene-clear`.
   - R1 is refused while the DBW is enabled on any report or Autoware is AUTONOMOUS:
     `reset refused: take over (B) and disengage first: …` (station and coordinator).
5. `status`: `gate_sources []`. R1 leaves the coordinator inhibited: restart T2 (Ctrl-C, start it again, as in
   H2_TEST_CARD.md) before the next run, which starts again at step 1 with the engage.

**Abort.** Anyone calls **"STOP"** and the safety driver presses **B** if there is no deceleration within 2 s of
the stop request, if the vehicle is not stopped within 15 m, on any unexpected motion, or on any H2 abort rule
(H2_TEST_CARD.md §3). A latched `dbw_fault_or_unknown` or `h2_speed_lock` is an abort.

## Analysis (after the session; read-only)

```bash
ros2 run cuip_v2x_emergency_yield h2b_run_analysis.py h2b_session_<stamp> --json h2b_analysis.json --plot h2b_plots/
```

Per run (arm → R1): stop-request → gate-0 latency, decel onset after gate 0 (a < −0.3 m/s² for ≥ 0.2 s), time
and distance to stop, peak decel and jerk, motion while held, the Raptor command values (`speed_cmd`, brake
`pedal_cmd`, `decel_limit`), takeover time. PASS per run: onset ≤ 2.0 s after gate 0, stopped within 15 m of the
stop request, no motion > 0.2 m while held. A FAIL is a finding, never waived. Bench: `tools/bench/h2b_bench.py`.
