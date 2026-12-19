# The real `vehicle_cmd_gate` outside AUTONOMOUS: bench measurement (for the vehicle team)

**BENCH ONLY. NO PHYSICAL VEHICLE. REQUIRES VEHICLE TEAM REVIEW.**

These are bench facts about the gate *software*. They say nothing about what the Raptor DBW does with the gate's
output when Autoware does not control the vehicle. That is the vehicle team's question (Q1–Q4 in §5).
**Update 2026-12-19:** the vehicle team answered Q1, Q2 and Q4, and Q3 in part, read-only on XM1
(`validation/arch_c_20261218/XM1_DBW_FINDINGS.md`); see §5.

- **Decision:** 2026-12-19, item 1b. The measurement was made before asking the vehicle team.
- **Harness:** `validation/arch_c_20261218/gate_manual_mode.py`.
- **Evidence:** `validation/arch_c_20261218/gate_manual_mode/` (run 2, complete) and `gate_manual_mode_run1/`
  (run 1: same control-command results, but the gate's other outputs were not captured because of a topic-name
  error in the harness).

## 1. Set-up

- **Gate:** the real installed `autoware_vehicle_cmd_gate` (cuip_aai_ws), with the production parameter file.
  The only bench change is `check_external_emergency_heartbeat: false`.
  - Production input remaps.
  - `moderate_stop_service_acceleration` −1.5 m/s², `stop_hold_acceleration` −1.5 m/s²,
    `enable_cmd_limit_filter: true`.
  - Isolated localhost domain 146.
- **Plant:** the bench plant publishes `/system/operation_mode/state` and `/api/operation_mode/state`, the engage
  flag and the follower command, and integrates the gate's `/control/command/control_cmd`.
  - "Not AUTONOMOUS" means mode **STOP** or **LOCAL**, with `is_autoware_control_enabled: false`. The plant has no
    separate MANUAL value. ADAPI reports manual driving as control disabled, which is what both modes reproduce.
  - The plant integrates the gate output in every mode (it has no manual-driver model). Any plant motion outside
    AUTONOMOUS is therefore a bench artefact. **The measurement is the gate output.**
- **Part A, gate only:** the coordinator launch is stopped. The harness calls `set_stop` directly with our
  source name `cuip_v2x_emergency_yield`; the R1 tool calls it the same way.
- **Part B, end to end:** `vehicle_hil_stop_only` at f8c0cf6 in H2 integration mode, with the plant in STOP.
  The sequence is station `arm`, then `inject`, then the coordinator places the stop. AUTONOMOUS is then engaged
  while the stop is held, and the station runs R1 at the end.

## 2. Findings

| # | Question | Result (bench) |
|---|---|---|
| G1 | Is `set_stop` accepted while not AUTONOMOUS? | **Yes**, in STOP and LOCAL: `status.success true`, 0.01–0.02 s. End to end (B): `response_state success`, ownership `confirmed` 0.01–0.02 s after the response |
| G2 | Does our source appear in `is_stopped`? | **Yes**, `requested_sources == ['cuip_v2x_emergency_yield']` within 0.02 s. It leaves `is_stopped` at once on release (A) or R1 (B) |
| G3a | Gate output while stopped, **vehicle stationary** (the H2 case: in park) | `velocity 0.0`, `acceleration −1.5` on every output. Measured for 2 s in STOP and LOCAL (A) and end to end (B) |
| G3b | Gate output while stopped, **vehicle moving** (bench plant creeping at ~0.6 m/s with control disabled) | **Not a step to zero.** The velocity command ramps down from the actual speed (0.45 → 0.12 m/s in 3 s) and the acceleration from −0.10 to −0.77 m/s². With control disabled, the gate's limit filter takes the *actual vehicle state* as its previous value (source: `filterControlCommand`). The −1.5 m/s² stop is therefore rate-limited from the actual speed and acceleration |
| G3c | Gate output after release / R1 | The gate passes the follower's command again from the next output. In A the follower asked for 1 m/s: `velocity 0.29 → 0.62`, `acceleration +0.8`. In B the follower asked for 0: `0.0 / 0.0` |
| G3d | Gate mode and other outputs | Unchanged by our stop in every case: `gate_mode AUTO` (no gate-mode publisher on the bench), `engage true` (the bench plant always engages), `vehicle_cmd_emergency false`, `is_filter_activated false`. `operation_mode` mirrors the input (STOP=1, LOCAL=3, AUTONOMOUS=2) |
| **G4** | **AUTONOMOUS engaged while our stop is held** (vehicle stationary, the follower asking for 2 m/s) | **The stop holds from the first cycle.** Every gate output from 0.5 s before to 3 s after the mode change is `velocity 0.0 / acceleration −1.5`, with no non-zero velocity command. Plant speed stays 0.0. This is the same in A (from STOP, from LOCAL) and end to end (B). Our source stays in `is_stopped`; in B the coordinator keeps holding (`WAITING_FOR_AMBULANCE`, holding stop), and its `own_stop_held_without_autonomy` fault clears when AUTONOMOUS is reported |
| G5 | Coordinator reporting in integration mode (B) | Stop placed 1.55–1.62 s after injection. Status reports `HIL integration mode: AUTONOMOUS not required; no physical effect expected while not engaged`. Release blockers: `not AUTONOMOUS`, `no forward plan`, `faults`. Fault: `own_stop_held_without_autonomy` (an existing condition fault, expected in H2; not a stop-path fault, so Y1 ignores it). Supervisor alive, no alarm. R1 succeeds and removes our source |

## 3. Source reading (`vehicle_cmd_gate.cpp`, cuip_aai_ws), used to bound the bench result

- The moderate stop (`set_stop`) is applied in `publishControlCommands` to whichever command set is published:
  AUTO, or EXTERNAL (remote) commands. It does not depend on the operation mode. This is consistent with
  G1–G4.
- `if (!is_engaged_)` the gate outputs a longitudinal stop anyway, whether or not our stop is set. The bench
  plant always publishes `engage true`. On the vehicle, the engage state in manual driving is a vehicle-team
  fact (Q2).
- **Not exercised on the bench: the MANUAL→AUTO transition filter.** While `is_in_transition` is true, the gate
  uses the `on_transition` limits: longitudinal acceleration ≤ 1.0 / 0.9 m/s² and jerk ≤ 0.5 / 0.4 m/s³. The
  bench plant never sets `is_in_transition`.
  - **Expectation from the source (unverified):** at standstill with our stop held, the velocity command stays
    0, but the commanded deceleration would be limited to about −1.0 m/s² during the transition instead of −1.5.
  - G4 was therefore measured without the transition filter. Whether the DBW holds the vehicle on
    `velocity 0` with a reduced deceleration command is a D1 question.
- The emergency path (`publishEmergencyStopControlCommands`) is separate. It does not interact with our source.

## 4. What this means for H2 and later stages

- **H2 (software integration, vehicle in park, MANUAL).** Under these conditions the gate accepts our stop,
  lists our source and outputs `0 / −1.5`. R1 removes the stop cleanly. Whether that output reaches any actuator
  while Autoware does not control the vehicle is for the vehicle team; the expected answer is "no physical
  effect".
- **G4 matters for safety later.** Engaging AUTONOMOUS while our stop is held does not let the vehicle move: the
  stop holds from the first gate cycle.
- **The converse needs a test-card rule.** If AUTONOMOUS is engaged while our stop is held, R1 releases the
  vehicle to the plan at once (G3c). The H2 card therefore forbids engaging. If it ever happens: do not run R1;
  the vehicle team disengages first.
- **G3b (moving, control disabled):** the gate's stop command is rate-limited from the actual state. The
  fault subset in this mode confirmed it: the bench plant obeys the gate, and in F10 it stayed at 4.03 m/s with
  our stop listed, the command following the plant (validation `INTEG_MODE_SUBSET.md`). A stop placed while
  Autoware is not in control is not a braking command that converges to zero. This is not
  an H2 case (the vehicle is in park). It is recorded for H2b/H3, where the stop is commanded with control
  enabled.

## 5. Questions for the vehicle team (answered 2026-12-19, except Q3)

Answers: `validation/arch_c_20261218/XM1_DBW_FINDINGS.md` §1 (vehicle team, read-only on XM1: source reading and
`ros2 topic echo --once` / `ros2 topic info`; DBW never enabled).

1. **Q1:** with Autoware not in control (MANUAL), does the Raptor interface or the DBW consume
   `/control/command/control_cmd` at all? Is a `0 / −1.5` command ignored?
   - **ANSWERED.** `raptor_dbw_interface` **always** consumes `control_cmd`, whatever Autoware's operation mode,
     and republishes to the DBW topics every 20 ms. `raptor_dbw_can` writes real requests to CAN **only while
     the DBW is enabled**. While it is not enabled, every request signal is 0 (no speed, enable or by-wire
     request); only the rolling counter is non-zero.
   - So **"no physical effect" holds if and only if the DBW is not enabled.** It does not depend on Autoware
     being in MANUAL/STOP. H2 therefore requires "DBW not enabled" (H2_TEST_CARD.md P4, A11).
2. **Q2:** in MANUAL on the vehicle, what are `/autoware/engage`, the gate mode and `is_autoware_control_enabled`?
   - **ANSWERED** (XM1 not engaged, DBW not enabled, not localized):
     - `/vehicle/status/control_mode` 4 (MANUAL);
     - `/api/operation_mode/state` 1 (STOP), `is_autoware_control_enabled: false`,
       `is_autonomous_mode_available: false`;
     - `/control/current_gate_mode` 0 (AUTO): the gate's source selection, not vehicle autonomy;
     - `/autoware/engage`: no message within 3 s (event-driven);
     - `/vehicle/engage`: **0 publishers** (finding D12).
   - This matches the bench set-up of §1 (STOP, control disabled), so G1–G5 apply to that vehicle state.
3. **Q3:** on a MANUAL→AUTONOMOUS transition with our stop held, does the DBW hold the vehicle with the gate's
   transition-filtered command (velocity 0, deceleration limited to about 1.0 m/s²)? This is part of D1.
   - **PARTLY ANSWERED, from the code.** The gate's deceleration (−1.5, or ~−1.0 in the transition filter)
     **never reaches the DBW** (D1): it receives only a target speed (0 when stopped) and stops with its own
     closed-loop profile. Whether it holds at standstill through the transition is **measured in H2b**
     (ARCH_C.md §8.1).
4. **Q4:** is engaging AUTONOMOUS while a `set_stop` source is listed allowed by the vehicle's own procedures,
   or blocked by the operation-mode transition manager?
   - **ANSWERED.** The transition manager does not block it (`enable_engage_on_driving: false`,
     `check_engage_condition: false`, `allow_autonomous_in_stopped: true`; it does not look at `set_stop`
     sources). With G4 (the stop holds from the first gate cycle) this is technically safe, and A9 covers the
     converse. **Procedural decision (vehicle team): no engage during H2.**

New findings from the same inspection (no Raptor change; ARCH_C.md §5):

- **D12:** `/vehicle/engage` has no publisher, so Autoware's engage/disengage never reaches the DBW; only the
  E/B buttons and driver override enable or disable it.
- **D13:** `/vehicle/status/control_mode` can report AUTONOMOUS before the DBW is enabled, so it is not a
  reliable "DBW disabled" indicator.
