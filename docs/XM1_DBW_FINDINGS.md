# XM1 read-only inspection: answers to Q1–Q4 and Raptor DBW findings

> IDs renamed 2026-12-19 to avoid a clash with HIL_VALIDATION.md D4/D5 (D4 → D12, D5 → D13).
>
> **In the repository since 2026-12-21** (yield `feature/arch-c-native`, `docs/XM1_DBW_FINDINGS.md`), so the
> signed commit covers it. §1–§6 are the 2026-12-19 document unchanged, except the New Eagle status in §5 and
> §6; the original is kept as evidence at `validation/arch_c_20261218/XM1_DBW_FINDINGS.md` (sha256
> `c5d73ce5be2c293e867a403bb06a5274ba22589a8900da2324e0d3febd381dc2`). §7 is new (2026-12-21 measurements).

- **Date:** 2026-12-19
- **Who:** Gazi, acting as the vehicle team, on XM1 as `cav`.
- **Method:** source reading and `ros2 topic echo --once` / `ros2 topic info` only. Nothing was started for the
  test, nothing was modified, and the DBW was never enabled.
- **Vehicle state during the runtime checks:** the normal Autoware + Raptor bring-up. Vehicle parked, DBW not
  enabled (the E button was not pressed), no engage, no route, **not localized**.
- **Source files read:**
  - `src/vehicle/external/raptor_dbw_interface/src/raptor_dbw_interface.cpp`
  - `src/external/drivers/raptor-dbw-ros2/raptor_dbw_can/src/raptor_dbw_can.cpp`
  - `src/launcher/autoware_launch/autoware_launch/config/control/operation_mode_transition_manager/operation_mode_transition_manager.param.yaml`

## 1. Answers to GATE_MANUAL_MODE.md §5

| Q | Answer | Evidence |
|---|---|---|
| **Q1** | `raptor_dbw_interface` **always** consumes `/control/command/control_cmd`, whatever Autoware's operation mode. It republishes to the DBW topics every 20 ms with `enable = true`. **`raptor_dbw_can` writes real requests to CAN only `if (enabled())`.** While the DBW is not enabled, every request signal is 0: no speed request, no enable request, no by-wire request. Only the rolling counter is non-zero. **So "no physical effect" holds if and only if the DBW is not enabled.** It does not depend on Autoware being in MANUAL/STOP. | `raptor_dbw_can.cpp`: `recvAcceleratorPedalCmd`, the brake equivalent, and `recvGlobalEnableCmd` (all signals zeroed, then filled only under `enabled()`). Runtime: brake, accelerator and steering reports all show `enabled: false`, with no faults. |
| **Q2** | On XM1, not engaged and DBW not enabled: <br>• `/vehicle/status/control_mode` mode **4 (MANUAL)** <br>• `/api/operation_mode/state` mode **1 (STOP)**, `is_autoware_control_enabled: false`, `is_autonomous_mode_available: false` (not localized) <br>• `/control/current_gate_mode` **0 (AUTO)**, i.e. the gate's command-source selection, not vehicle autonomy <br>• `/autoware/engage`: publishers `operation_mode_transition_manager` and `vehicle_cmd_gate`, **no message within 3 s** (event-driven; engage not possible without localization) <br>• **`/vehicle/engage`: 0 publishers** (subscriber: `raptor_dbw_interface` only) <br>• `is_stopped`: no sources | `ros2 topic echo --once` and `ros2 topic info -v` |
| **Q3** | Partly answered, from the code. The gate's deceleration (−1.5, or ~−1.0 during the transition filter) **never reaches the DBW** (see D1). The DBW receives only a target speed (0 when stopped) and stops with its own closed-loop speed controller profile. Whether it holds at standstill through a MANUAL→AUTONOMOUS transition must be **measured in H2b**. | `ackermannCmdCallback` |
| **Q4** | **The transition manager does not block it.** `enable_engage_on_driving: false` (engage only at zero speed), `check_engage_condition: false`, `allow_autonomous_in_stopped: true`. It does not look at `set_stop` sources. Combined with bench G4 (the stop holds from the first gate cycle), engaging with our stop held is technically safe, and A9 (never R1 while engaged) covers the converse. **Procedural decision (vehicle team): no engage during H2.** | `operation_mode_transition_manager.param.yaml` (autoware_launch) |

## 2. Raptor DBW findings (status of the open items)

| ID | Finding | Status |
|---|---|---|
| **D1** | Velocity mode (`CLOSED_LOOP_VEHICLE`): `accel_cmd_.speed_cmd = abs(longitudinal.velocity)`, plus `accel_limit = max_accel (2.0)` and the jerk limit. **`longitudinal.acceleration` is never read.** `brake_cmd_.pedal_cmd = 0.0` in both branches. `brake_cmd_.decel_limit` and `decel_negative_jerk_limit` are **never set** (message default, presumably 0), so CAN gets `AKit_SpeedModeDecelLim = 0` and `AKit_SpeedModeNegJerkLim = 0`. **The `max_decel` parameter (5.0) is declared but never used.** The vehicle stops normally, so the ECU presumably treats 0 as "default/unlimited". This is unverified. | **Confirmed in the code.** Open question for New Eagle: what does `SpeedModeDecelLim = 0` mean? The real deceleration must be measured in H2b. All of our −1.5 m/s² stopping-distance assumptions are unvalidated on the vehicle. |
| **D3** | `publishAutowareControlCmdTimerCallback` (20 ms) republishes the **last stored** command and **increments the rolling counter every cycle**. There is no command-age check on the ROS side. `raptor_dbw_can` forwards every received command, and its `faultWatchdog` watches DBW-reported faults, not command freshness. The ECU's rolling-counter check cannot detect a stale command, because the counter keeps advancing. If Autoware or the gate dies while the DBW is enabled, the last speed request persists. | **Confirmed on the ROS side.** Whether the ECU has its own timeout is unknown (New Eagle docs or measurement). |
| **D12 (new)** | **`/vehicle/engage` has no publisher.** `enable_cmd_.global_enable` defaults to `true` and is only changed by `/vehicle/engage`, so it stays `true`. Autoware engage/disengage **never reaches the DBW**. The DBW is enabled or disabled only by the steering-wheel buttons (E: `/raptor_dbw_interface/enable`; B: `disable`) and by driver override. Autoware publishes engage on `/autoware/engage`, so this looks like a topic remap mismatch. Consequence: there is no software path from Autoware to release the DBW. With D3, a dead Autoware or gate while enabled leaves only the safety driver. | **Confirmed.** A grep of `src/launcher` and `src/vehicle` (xml/py/yaml) for `vehicle/engage` finds only the `initial_engage_state` argument of `planning_simulator.launch.xml`. The real-vehicle launch has no remap or publisher for `/vehicle/engage`. No change now (Raptor out of scope). |
| **D13 (new)** | `global_enable_active_` initialises to `true`. The control-mode report is AUTONOMOUS whenever `global_enable_active_ && !driver_override`, so right after the node starts `/vehicle/status/control_mode` can report AUTONOMOUS before the DBW is actually enabled, until the first B press or override. It was **not observed** in this session (it reported MANUAL), but it is possible by construction. `/vehicle/status/control_mode` is therefore **not a reliable "DBW disabled" indicator.** | **Found in the code.** No change now. |

## 3. N3 (map projector), resolved

`/map/map_projector_info` on XM1: `TransverseMercator`, `WGS84`, origin `35.0422327201, -85.2983169612`, altitude 0,
scale factor 1.0. This is accepted by the yield node and identical to the edney map origin. **N3 ✅**

## 4. Required changes to H2 (test card / profile docs)

1. **Precondition, replacing "vehicle in MANUAL":** *the DBW is not enabled for the whole session.* Verify it
   before arming and monitor it throughout, with
   `/raptor_dbw_interface/{brake,accelerator_pedal,steering}_report` → `enabled: false` on all three. Do NOT
   rely on `/vehicle/status/control_mode` (D13).
2. **New abort rule:** any of the three reports showing `enabled: true`, or any DBW fault, means abort. Do not
   run R1 until the DBW is disabled again (B button).
3. **Procedure:** nobody presses the E button during H2. The safety driver keeps a hand near B.
4. **Statement for the card:** "No physical effect" is now a code-verified fact, conditional on the DBW being
   disabled (Q1). It is no longer an assumption.
5. The participant list and the observer GUI should display the three DBW `enabled` flags.

## 5. Impact on H2b / H3

- **H2b Part 1 and Part 2** must measure the **actual** deceleration profile (D1). The −1.5 m/s² figure is not
  what the vehicle does. Re-derive the in-lane trigger margins from the measured profile.
- **D3 + D12 together:** while the DBW is enabled, no software component can make the DBW release or time out
  a stale command. F8 (gate down) and any Autoware crash during motion leave only the safety driver. This is
  a hard blocker for H3 beyond creep speed.
- **Questions for New Eagle:** (a) the meaning of `SpeedModeDecelLim = 0` and `SpeedModeNegJerkLim = 0`;
  (b) whether the ECU has a command timeout independent of the rolling counter.
  **Not needed for H2** (the DBW stays disabled). **(a) is needed before H2b; (b) before H3** (status
  2026-12-21).

## 6. Still open

- New Eagle answers (D1, D3): not needed for H2; (a) before H2b, (b) before H3.
- Q3: the physical measurement in H2b (deferred to H2b; not needed for H2).

## 7. 2026-12-21 measurements (XM1, read-only)

- **Who / method:** the vehicle team on XM1, read-only (`ros2 topic hz`, `ros2 topic bw`, `git diff` /
  `git status` of the local checkouts). Nothing was modified; the DBW was not enabled.

### 7.1 Raptor report rates and size

| Topic | Rate | Period | Size / bandwidth |
|---|---|---|---|
| `/raptor_dbw_interface/brake_report` | 100 Hz | 0.008–0.012 s | 40 B, 4.01 KB/s |
| `/raptor_dbw_interface/accelerator_pedal_report` | 100 Hz | 0.008–0.012 s | — |
| `/raptor_dbw_interface/steering_report` | 100 Hz | 0.008–0.012 s | — |

Received load for our 2 readers (coordinator and station) on the three reports: about **25 KB/s** in total.
The interlock's `dbw_report_max_age_s` (0.5 s) is about 40× the measured 0.010 s period.

### 7.2 Topology

XM1 and the control computer (Raptor interface and CAN nodes) are connected by a **direct Ethernet link on
`enp3s0f3`**, with no other devices on it. Domain-5 traffic leaves XM1 only on that link (XM1's
`CYCLONEDDS_URI` names `enp3s0f3`).

### 7.3 N1, N2, N4 (local changes on XM1)

- **N1, CLOSED.** `pid.param.yaml`: only a comment on `max_acc_cmd_diff` (value unchanged, 50.0) and an
  end-of-file newline on `min_pitch_rad` (value unchanged). No source change to the PID controller in
  `autoware_universe`.
- **N2, CLOSED.** The `autoware_launch` local changes are:
  - `pid.param.yaml` (as N1);
  - `autoware.rviz` (display only);
  - `behavior_velocity_planner_common.param.yaml`: **`max_jerk` −1.0 → −0.5** (functional: softer stops by the
    planner modules).
  Nothing touches `vehicle_cmd_gate`, the operation-mode transition manager or the Raptor launch. Not relevant
  to H2 (our stop goes through `set_stop`); recorded for the H3 margins (for example the stop at a stop line).
- **N4, CLOSED.** `raptor_dbw_interface` `vehicle_interface_params.yaml` differs only by the end-of-file newline
  (`publish_tf: true` unchanged, the line byte-identical). `raptor-dbw-ros2` differs only in `__pycache__`
  `.pyc` files; the C++ sources equal HEAD.
- **The only other local change on XM1:** `autoware_universe` perception `object_position_filter.param.yaml`
  (perception only; not relevant).
