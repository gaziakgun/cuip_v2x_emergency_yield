# H2b session commands: creep-speed braking test (DBW ENABLED, Autoware-driven)

**REQUIRES VEHICLE TEAM REVIEW — not deployable until approved.** The profile `vehicle_hil_h2b` starts in
approved mode only with an approval for stage **`H2b`** (`vehicle_hil_approval.py`, a separate approval commit;
an `H2` approval does not start it). Every other approved-mode rule of H2 applies unchanged (domain, host,
machine-id, RMW, CycloneDDS hash, expiry). Topic names and the velocity-limit command were confirmed against XM1 on 2026-12-22.

**What is tested.** Autoware drives XM1 in AUTONOMOUS at a 3 m/s target on a straight road; the DBW is enabled; the
safety driver is ready. A synthetic ambulance is injected behind; the coordinator places the gate stop; we measure
the stop through gate → Raptor speed mode (D1: only `speed_cmd = 0` reaches the DBW; brake `pedal_cmd` is always 0;
`AKit_SpeedModeDecelLim = 0`). Nothing in the gate, Autoware or Raptor is changed.

## Terminals (on XM1, the approved shell: domain 5, the approved CycloneDDS XML)

| T | Process | Command |
| --- | --- | --- |
| T1 | Recorder (vehicle team; read-only) | the bag command below, started before the first `arm` |
| T2 | Coordinator + supervisor | `ros2 launch cuip_v2x_emergency_yield vehicle_hil_h2b.launch.py authorize_hil:=vehicle_hil_h2b vehicle_model:=pacifica_vehicle` |
| T3 | Station | `script -f station_$(date -u +%Y%m%dT%H%MZ).log -c "ros2 run cuip_v2x_emergency_yield hil_test_station --profile vehicle_hil_h2b --status-socket /tmp/h2b_station.sock"` |
| T4 | Observer (read-only, no participant) | `vehicle_test_arch_c_observer --status-socket /tmp/h2b_station.sock` |
| T5 | Autoware (vehicle team) | velocity limit and engage, below |

Before T2: `ros2 run cuip_v2x_emergency_yield vehicle_hil_approval_values.py --check --profile vehicle_hil_h2b` →
`all approved-mode rules pass` (the approval must be for stage `H2b`).

- `vehicle_model:=pacifica_vehicle` is the model name confirmed on XM1.
- Shapely is installed system-wide on XM1 (`python3-shapely` 1.8.0, apt, 2026-12-22); no `PYTHONPATH` export is
  needed.
- Set the route goal far enough ahead for all runs: each run takes about 30–50 m of the straight.
T2 logs `VEHICLE HIL H2b — DBW ENABLED — vehicle moving`; the station prints the same banner on `status`.

## Bag (T1)

Topic names confirmed on XM1 (2026-12-22).

```bash
ros2 bag record -o h2b_session_$(date -u +%Y%m%dT%H%MZ) \
  /raptor_dbw_interface/brake_report /raptor_dbw_interface/accelerator_pedal_report \
  /raptor_dbw_interface/steering_report /raptor_dbw_interface/dbw_enabled /raptor_dbw_interface/fault_actions_report \
  /control/vehicle_cmd_gate/is_stopped /control/command/control_cmd \
  /v2x/emergency_yield/status /v2x/emergency_yield/heartbeat /v2x/emergency_yield/faults \
  /v2x/emergency_yield/supervisor/status /v2x/emergency_yield/supervisor/heartbeat /v2x_hil/observations/bsm \
  /localization/kinematic_state /vehicle/status/velocity_status /api/operation_mode/state \
  /raptor_dbw_interface/wheel_speed_report \
  /sensing/imu/imu_data /raptor_dbw_interface/imu/data_raw /sensing/novatel/oem7/imu/data \
  /raptor_dbw_interface/accelerator_pedal_cmd /raptor_dbw_interface/brake_cmd /raptor_dbw_interface/steering_cmd \
  /raptor_dbw_interface/gear_cmd /raptor_dbw_interface/misc_cmd /raptor_dbw_interface/global_enable_cmd \
  /raptor_dbw_interface/enable /raptor_dbw_interface/disable /raptor_dbw_interface/can_tx \
  /raptor_dbw_interface/can_rx \
  /planning/scenario_planning/max_velocity_default /planning/scenario_planning/max_velocity \
  /planning/scenario_planning/current_max_velocity
```

- The first 13 topics are the H2 list (H2_TEST_CARD.md §4).
- **Speed:** three sources. `wheel_speed_report` (rad/s per wheel; the analysis multiplies the mean by 0.365 m)
  is the primary for onset, stop and hold. `/localization/kinematic_state` is the independent check.
  `velocity_status` is computed by `raptor_dbw_interface` from the same wheel speeds.
- **IMU:** `/sensing/imu/imu_data` is the primary for acceleration. The Raptor and NovAtel IMUs are recorded for
  comparison; each one uses its own sensor frame.
- **Raptor:** all the command topics present on XM1 are recorded. In the development copy of `raptor_dbw_can`
  (namespace `raptor_dbw_interface`), `can_tx` is the frames the Kvaser bridge reads off the bus.
  `can_rx` is the frames `raptor_dbw_can` sends to the bus (`can_msgs/msg/Frame`). The speed-mode command uses
  two of them (New Eagle DBW 3.4 DBC):
  - **0x2F02 (extended) `AKit_AccelPdlRequest`:** `AKit_AccelReqType` (2 = speed mode), `AKit_SpeedReq`
    (0.005 m/s), `AKit_SpeedModeAccelLim`, `AKit_SpeedModePosJerkLim`, `AKit_SpeedModeRoadSlope`.
  - **0x2F04 (extended) `AKit_BrakeRequest`:** `AKit_BrakeCtrlReqType` (2 = speed mode),
    `AKit_SpeedModeDecelLim` and `AKit_SpeedModeNegJerkLim` (0.1 m/s² and 0.1 m/s³).
  - The DBC library truncates toward zero when it packs, so a frame value can be one step nearer zero than the
    ROS command.
  - The decel and jerk limits are in the frame only in speed mode.

## Velocity limit 3 m/s and engage (T5, vehicle team)

XM1 has **no** `/api/autoware/set/velocity_limit` service. The operator limit goes to the
`external_velocity_limit_selector` (Autoware 0.48, fork 95a63318c) on `/planning/scenario_planning/max_velocity_default`:

- **type** `autoware_internal_planning_msgs/msg/VelocityLimit`;
- **subscription QoS** reliable, transient_local, depth 1.
- The selector stores this input under the key `api`, so the `sender` field is ignored. It publishes the lowest
  limit in its table on `/planning/scenario_planning/max_velocity` (**volatile**, depth 1, only when an input
  changes).
- The velocity smoother publishes the limit it applies on `/planning/scenario_planning/current_max_velocity`
  (**transient_local**, depth 1).
- `max_velocity_candidates` and `clear_velocity_limit` are the internal inputs. Do not use them.

**1. Before:** note the limit in force, so it can be restored.
```bash
ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable \
  /planning/scenario_planning/current_max_velocity autoware_internal_planning_msgs/msg/VelocityLimit
# write down max_velocity (PREV)
```

**2. Set 3.0 m/s.** In a second terminal, start the echo FIRST: the selector's output is volatile, so an echo
started after the publish receives nothing.
```bash
ros2 topic echo --once /planning/scenario_planning/max_velocity autoware_internal_planning_msgs/msg/VelocityLimit
```
Then publish once:
```bash
ros2 topic pub --once --qos-durability transient_local --qos-reliability reliable --qos-depth 1 --keep-alive 1.0 \
  /planning/scenario_planning/max_velocity_default autoware_internal_planning_msgs/msg/VelocityLimit \
  "{max_velocity: 3.0, sender: 'h2b_operator'}"
```

**3. Verify.**
- The waiting echo prints `max_velocity: 3.0`, `sender: api`.
- Then, with planning running, check the smoother:
```bash
ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable \
  /planning/scenario_planning/current_max_velocity autoware_internal_planning_msgs/msg/VelocityLimit
# expect max_velocity: 3.0
```

**4. Restore after the session.** Run the same publish with PREV in place of 3.0:
```bash
ros2 topic pub --once --qos-durability transient_local --qos-reliability reliable --qos-depth 1 --keep-alive 1.0 \
  /planning/scenario_planning/max_velocity_default autoware_internal_planning_msgs/msg/VelocityLimit \
  "{max_velocity: PREV, sender: 'h2b_operator'}"
```
Verify as in step 3, expecting PREV.

**Rules for the velocity limit:**
- **Never** clear the limit with `clear_velocity_limit`. On an empty table the selector publishes 0 m/s.
- If PREV was a lower internal candidate, the restored `api` entry is more restrictive than before, which is
  safe. If there was no `api` entry before, PREV equals the configured maximum and has the same effect.
- The publish is a short-lived participant on domain 5: the vehicle team decides (PARTICIPANTS_DOMAIN5.md).
- The `ros2 topic pub` process exits, so its sample is not kept. If the selector restarts, the 3.0 limit is
  gone. Check `current_max_velocity` before each run.
- The command was checked on the development machine against the 0.48 selector on an isolated domain. Not run
  on XM1.

**RViz instead.** The Autoware State Panel (`tier4_state_rviz_plugin`) has a "Set Velocity Limit" slider. It
publishes to the same topic with the same QoS and the same `api` entry, but:
- the slider is **integer km/h** (0–100). 3.0 m/s = 10.8 km/h cannot be set: 10 km/h = 2.78 m/s,
  11 km/h = 3.06 m/s;
- a click on the slider track publishes at once, and 0 km/h means 0 m/s;
- its transient_local sample stays alive while RViz runs, and a restarted selector receives it again;
- the last publisher wins.

Use one method per session; `ros2 topic pub` gives exactly 3.0.

**Engage:** the vehicle team's normal procedure (AUTONOMOUS). Check that `status` shows
`operation_mode AUTONOMOUS` and that the vehicle holds about 3 m/s.

## Per run (T3)

1. `status`: banner `H2b — DBW ENABLED — vehicle moving`; DBW verdict `H2b DBW ENABLED` (station and
   coordinator, all three reports fresh, no fault); coordinator IDLE, no faults, no alarms; supervisor alive;
   `gate_sources []`; ego speed ≤ 3.5 m/s.
2. `arm`. Refusals name the condition: `DBW not verified enabled (H2b): …`, `Autoware not AUTONOMOUS …`,
   `H2 lock: ego speed … > h2.max_speed_mps 3.5`, `… report … old`. Fix it or end the session.
3. `inject behind 60 15` (start 60 m behind, 3.5 m left, heading = ego heading; refused if the pose is older than
   0.5 s). Expect the stop request within 1.5 s (about 1.1–1.3 s: classifier minimum track age 1.0 s + its
   10 Hz tick) and then the stop.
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
`pedal_cmd`, `decel_limit` and every other numeric field present in the two command messages), takeover time;
the decoded `can_rx` speed-mode frames (speed request, decel limit,
negative-jerk limit and the request types, beside the gate target at the stop request, target drop, gate 0, onset
and stop, plus every frame ID seen); the same stop measures from each speed source (wheel speed primary, localization, velocity_status), the peak per
IMU, the velocity limit in force, and inject → stop request (≤ 1.5 s; reported, not part of the verdict). PASS per run: onset ≤ 2.0 s after gate 0, stopped within 15 m of the
stop request, no motion > 0.2 m while held. A FAIL is a finding, never waived. Bench: `tools/bench/h2b_bench.py`.
