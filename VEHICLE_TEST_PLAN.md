# Emergency yield: staged physical-vehicle test plan

Package `cuip_v2x_emergency_yield`, revision 2026-12-10 (deployment hardening). It replaces the
2026-12-04 draft kept outside the repository. **Nothing in this plan has been run on the
vehicle.** Each stage needs its exit criteria met and a written authorization before the next
stage starts. Stage B (shadow) commands nothing. Every later stage commands the vehicle and
needs the closed course, the safety driver, an independent emergency stop and the sign-offs in
`DEPLOYMENT.md`, "Active readiness".

| stage | mode (`vehicle.launch.py`) | commands | ego motion | ambulance input |
|---|---|---|---|---|
| A | simulator only (`validation/` copies) | per mode | planning simulator | vehicle_test backend, reserved station |
| B | `mode:=shadow` (default) | **nothing** | driven by the safety driver or Autoware | synthetic SRM/BSM, later the real radio |
| B3b | `mode:=shadow` | nothing | none / driven | real OBU (BSM accuracy measurement) |
| C1 | `mode:=in_lane_stop authorize_active:=in_lane_stop` | stop gate + velocity limit | **stationary** (AUTONOMOUS at 0 m/s) | synthetic |
| C2 | same | same | 3 m/s, then 5 m/s | synthetic |
| C3 | same | same | 5 m/s, then 8 m/s | synthetic, then the real radio path |
| D | native pull-over: **not available** (`deployment.py` refuses on a vehicle clock) | — | — | — |
| later | lateral features (oncoming right bias, Move Over, multilane, crossing): **not in any vehicle profile**; each needs its own reviewed profile, plan and authorization | — | — | — |

## 0. Common setup

**Site:** closed course only; no public traffic. A spotter and a safety driver with hands on the
wheel and foot over the brake. Radio contact between test lead, safety driver and the operator.
The independent emergency stop is tested before every session.

**Vehicle software:** inventoried with `VEHICLE_COMPATIBILITY_CHECKLIST.md` (read-only) before the
first session and after every software change. Record the package commit, the Autoware commit and
the SHA-256 of the profile file. The map has a TransverseMercator projector (the node refuses MGRS).

**Launch:** see `DEPLOYMENT.md`, "Launch". Shadow:
```
ros2 launch cuip_v2x_emergency_yield vehicle.launch.py vehicle_model:=<model>
```
Active (stages C only):
```
ros2 launch cuip_v2x_emergency_yield vehicle.launch.py mode:=in_lane_stop authorize_active:=in_lane_stop vehicle_model:=<model>
```
Both profiles use the classifier: BSM primary on `/v2x/bsm`, SRM fallback/intent on `/v2x/srm`.
A BSM counts only with vehicleAlerts `responseType` = emergency AND the lightbar or the siren in
use. Without a usable classifier (no map, inputs stale), the distance radius of 100 / 150 m applies.

**Synthetic ambulance on the vehicle network:** the fake generator publishes on `/v2x/srm` and
`/v2x/bsm` with station 19 (`monitored_station_ids: [19]` in the profiles; test station only, to be
replaced by the real stations or an empty list in real use, which is a separate reviewed change).
Running a generator on the vehicle network is itself an authorization item of each stage: confirm
that no other producer uses station 19 and that the generator cannot reach a public network.
`pass_distance_m` must exceed the release radius 150 m plus 20 m (use >= 220 m).

**Record every run** (rosbag2): `/v2x/srm`, `/v2x/bsm`, `/v2x/emergency_yield/status`,
`/v2x/emergency_yield/supervisor/status`, `/v2x/emergency_yield/heartbeat`,
`/v2x/emergency_yield/shadow/planning_factors` (stage B), `/localization/kinematic_state`,
`/api/operation_mode/state`, `/api/routing/state`, `/planning/mission_planning/route`,
`/control/vehicle_cmd_gate/is_stopped`, `/planning/scenario_planning/max_velocity`,
`/planning/scenario_planning/max_velocity_candidates`, `/planning/scenario_planning/clear_velocity_limit`,
`/planning/planning_factors/v2x_emergency_yield`, `/v2x/emergency_yield/virtual_wall`,
`/planning/scenario_planning/trajectory`, `/control/command/control_cmd`,
`/vehicle/status/velocity_status`, the behavior path planner `input/lateral_offset` (must stay
silent), `/diagnostics`.

**Monitor live:** `/v2x/emergency_yield/status` fields `execution_mode`, `recommended_action`,
`executed_action`, `action_inhibited_reason`, `action_authority.violation_count` (must stay 0),
`state`, `reason`, `srm_hold`, `ev_classifier` (class, `tau_s`, `latency_monitor`); the supervisor
status; who limits `max_velocity`; the gate's `requested_sources`.

**General abort (any stage; safety driver takes over immediately):**
- deceleration above 3.0 m/s² not commanded by the test, or any jerk the driver judges unsafe;
- any lateral motion caused by the system, or the ego leaving its lane;
- a stop inside a junction or crosswalk;
- a velocity limit of 0 m/s (or a stop) with no SRM/BSM on the network;
- localization lost; `/api/operation_mode/state` not as expected;
- node state `ERROR`, status not published for more than 1 s, or a supervisor alarm;
- `action_authority.violation_count` above 0, or any control output in stage B;
- the ego not slowing down after the trigger (stage C2 and later);
- any real traffic or person entering the test area.

**Operator recovery (in this order; stop at the first that works):**
1. Safety driver: brake / take over (DBW disengage). Always available; always first if in doubt.
2. Release the yield: `ros2 service call /emergency_yield/release_yield std_srvs/srv/Trigger`.
3. A stop that survived the node: Autoware `change_to_stop`; with the scene clear,
   `ros2 run cuip_v2x_emergency_yield reset_stop --confirm-scene-clear` (removes only this
   package's own stop source and the watchdog's; check `sources_after` is empty); restart the node.
4. Re-engage AUTONOMOUS only after `max_velocity` shows no limit from `cuip_v2x_emergency_yield`
   and the trajectory is valid.
5. Cancel the synthetic ambulance before any re-engage, so no new SRM re-triggers.

## Stage A: simulator validation of the vehicle profiles

Done in the isolated planning simulator with validation copies that differ only in the transport
(synthetic topics and the reserved station). See `DEPLOYMENT.md`, "Validation coverage", and the
validation report. Exit: shadow runs show zero control endpoints and zero control messages; in-lane
runs show stop and velocity limit only, no lateral or routing output, and the stop/resume rules.

## Stage B: shadow (passive), closed course

**Purpose:** prove that the node receives the vehicle's localization, route, map and the real or
synthetic SRM/BSM, classifies correctly and would decide correctly, while commanding nothing.

**Entry:** checklist complete; `ros2 node info /emergency_yield` shows no client of `set_stop`,
`set_preferred_lane`, `/api/routing/*` or `change_to_autonomous`, and no publisher of
`max_velocity_candidates`, `clear_velocity_limit`, `lateral_offset` or `/planning/planning_factors/*`.
The same for `/emergency_yield_supervisor` (no `set_stop` client).

**Scenarios** (ego driven at 3-5 m/s by the safety driver or by Autoware with this node passive):
1. `behind`, gap 375 m, 15 m/s, pass 220 m: `recommended_action` request_stop at the trigger,
   `executed_action` none, then `ambulance_has_passed` and clearance beyond 150 m after the pass.
   The passive decision does not resume: release needs the ego held by this node's own stop and
   an operator `confirm_resume`, so the hypothetical state stays STOPPING (cf15811 behaviour, seen
   in the simulator).
2. `ahead`, gap 300 m, 5 m/s: no yield; follow recommendation only.
3. Wrong-way and stationary-ahead vehicles: classification and recommendation recorded.
4. SRM loss mid-approach: SRM-hold reasoning in status (no actuation).
5. Stale / future-stamped SRMs and a wrong station id: rejected or ignored.
6. `kill -9` of the yield node during scenario 1: supervisor `alarm: true` within 1 s, `stop_wanted`
   false, no `set_stop`; the respawned node reports a new pid after about 13 s.

**Stage B3b (BSM accuracy and identity, shadow):** record the emergency-vehicle OBU at a surveyed
point for at least 5 minutes (and while driving with an RTK reference if available). Compute the
per-axis sigma, the 95/99 % radial error, the honesty of `coreData.accuracy`, the BSM rate and gaps,
and the temporary-ID behaviour. If sigma is above 1 m, stage C3 needs stable temporary IDs or
independently randomized rotation (confirmed in writing by the fleet operator). Then measure the
radio latency (p50/p95/p99) and propose `max_srm_age_s` ≈ p99 + 0.3 s as a separate reviewed change.

**Between scenarios:** restart the launch (SIGINT, then start it again in shadow mode) so that every
scenario starts from IDLE.

**Exit:** each scenario gives the expected recommendation twice in a row; zero control endpoints
and zero control messages; no exceptions; clock offset within `host_max_clock_offset_s` (0.05 s).

## Stage C1: active in-lane stop, stationary ego

**Purpose:** prove the actuation path (moderate stop, velocity limit, release, clears) on a vehicle
that is not moving.

**Entry:** stage B passed; written authorization; route set; AUTONOMOUS engaged at a standstill.

**Scenarios:**
1. `behind` approach and pass: our stop source appears in the gate; after the pass and the
   operator's `confirm_resume`, it is released and the gate is empty.
2. Operator release during the hold (`release_yield`), then no re-trigger by the same station.
3. SRM loss while held: the hold continues; at `max_hold_s` (30 s) it escalates to the operator
   and the stop is kept.
4. Node kill while holding: the watchdog stop appears; the respawned node adopts the hold;
   recover with step 3 of the operator recovery.
5. Start and stop the node with no SRM: `max_velocity` never shows 0 m/s from our sender.

**Abort:** general list; any vehicle motion.

## Stage C2: active in-lane stop, low speed

**Entry:** stage C1 passed; course route of at least 400 m; Autoware speed cap 3 m/s, then 5 m/s.

**Scenarios** (each at 3 m/s, then 5 m/s): `behind` at 15 and 10 m/s; SRM dropout during the stop;
operator release mid-stop; ambulance stopping behind the ego; a wrong-way vehicle (in-lane stop,
**no** lateral offset: `lateral_offset` must stay silent). Known limitation (DEPLOYMENT.md,
"Known behavioral limitations" 2): if the wrong-way vehicle's SRM ends right after the pass, the
hold is kept and escalates to the operator after 30 s. Plan the operator `release_yield` for it;
it is not an abort.

**Monitor:** deceleration (about 1.0 m/s² in the simulator), stop position in the lane, time from
trigger to stop, the DBW delay. **Abort:** general list; stop distance more than 20 m longer than
the simulator value at the same speed; any lateral deviation.

**Exit:** 3 clean repetitions per scenario at 5 m/s; deceleration and DBW delay recorded.

## Stage C3: active in-lane stop, classifier time trigger and follow

`trigger_mode: time`, `trigger_time_in_lane_s: 15`. `behind` at 10/15/20 m/s (ego 5, then 8 m/s):
the stop starts at tau ≈ 15 s and the ego is stopped at least 2 s before the ambulance is within
50 m. `ahead` slower ambulance: the follow limit rises smoothly and never holds the ego below the
ambulance speed once the gap exceeds 152.4 m. Then repeat with the real RSU/OBU radio path and read
`latency_monitor`. Abort: tau trigger later than 13 s; ego still moving when the ambulance is within
50 m; limit below 1 m/s while the gap opens.

## Parameter sheet

The reviewed values are those of `config/vehicle_in_lane_stop.yaml` (identical to
`config/vehicle_shadow.yaml` except `execute_actions` and `deployment_profile`; a unit test checks
this). They equal the former stage-4 profile except the lateral switches, which are off and
enforced: `oncoming.right_bias_enabled`, `multilane.enabled`, `move_over.enabled`,
`move_over.lane_change_enabled`. Values to set from vehicle measurements, each as a separate
reviewed change: `max_srm_age_s` (B3b latency), the association gate (`input.assoc_gate_*`,
`tracker_noise_k`, `conflict_margin_m`; B3b accuracy), the station list.

## Later stages (not authorized; need their own profile, plan and review)

- Oncoming right bias (lateral offset; on 3 m lanes the in-lane geometry gives about 0.3 m with the
  0.8 m parameter cap), crossing stop, multilane "move right", Move Over.
- Native pull-over: blocked by `deployment.py` (three unverified Autoware capabilities) and by the
  return-verification failures on shoulders 2006940 and 2007380 (`NATIVE_PULL_OVER.md`).
