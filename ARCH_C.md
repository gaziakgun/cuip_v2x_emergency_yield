# Architecture C: native stop-only research layout (EXPERIMENTAL)

**REQUIRES VEHICLE TEAM REVIEW — not deployable until approved.**
The approval lives in its own data-only file, `vehicle_hil_approval.py`: `VEHICLE_HIL_APPROVED = False` and six
values, all `None` (`APPROVED_DOMAIN_ID`, `APPROVED_STAGE`, `APPROVED_UNTIL`, `APPROVED_HOSTNAME`,
`APPROVED_MACHINE_ID_SHA256`, `APPROVED_CYCLONEDDS_SHA256`). Not approved, the profile refuses anything except an
isolated localhost bench domain in [128, 232], the same isolation as `hil_stop_only`. A missing or malformed
file is not approved; approved with any value unset refuses every start. Only the separate, reviewed approval
commit changes that file (A2_DEPLOYMENT_PLAN.md §1a).

**Approved-mode start rules** (`deployment.vehicle_hil_approved_refusal`; decided by the vehicle team
2026-12-19 from XM1 facts: domain 5 spans XM1 and the separate control computer that runs the Raptor and CAN
nodes). Every rule is checked by the launch, the coordinator, the supervisor and the station; each failure has
its own message (H2_TEST_CARD.md §4a):

| Rule | Passes when |
|---|---|
| Stage | `APPROVED_STAGE == 'H2'` for this profile. A future H2b or H3 profile must require its own stage value |
| Expiry | today (UTC) ≤ `APPROVED_UNTIL` |
| Clock | today is not before 2026-12-19 (this code's review date) and not more than 365 days after `APPROVED_UNTIL`; otherwise "clock not trustworthy" |
| Host | `hostname` == `APPROVED_HOSTNAME` and sha256 of `/etc/machine-id` (all whitespace removed) == `APPROVED_MACHINE_ID_SHA256` |
| Localhost | `ROS_LOCALHOST_ONLY` is not `1` (unset or 0) |
| RMW | `RMW_IMPLEMENTATION` is exactly `rmw_cyclonedds_cpp` (unset means Fast DDS, which ignores `CYCLONEDDS_URI`) |
| CycloneDDS | `CYCLONEDDS_URI` is inline XML (not empty, not a path or URI) and the sha256 of its normalized text equals `APPROVED_CYCLONEDDS_SHA256`; a mismatch names the differing NetworkInterface, FragmentSize or socket buffers |
| Domain | `ROS_DOMAIN_ID` and the domain actually joined equal `APPROVED_DOMAIN_ID` |
| (warning only) | `FASTRTPS_DEFAULT_PROFILES_FILE` set |

Normalization of `CYCLONEDDS_URI`: every whitespace run becomes one space, leading and trailing whitespace is
removed, then every `> <` becomes `><`. `tools/vehicle_hil_approval_values.py` prints the hostname, both hashes and
a suggested approval file on the host where it runs; it starts nothing.

- Branch: `feature/arch-c-native`, from 7bccd21. Local only.
- Decision: ADOPT C for research testing, conditional on Y1/Y2/Y6 being implemented and bench-validated.
  No active vehicle test with C happens before that.

## 1. Layout

C runs the coordinator natively in the vehicle's DDS domain. There is no relay, no bridge and no monitor in
the command path. The A components (S2 relay, S1 bridges, stop-path monitor) remain bench and shadow tools
only; the relay stays for passive shadow testing.

| # | Process (one DDS participant each) | Role | Lifetime |
|---|---|---|---|
| 1 | `emergency_yield` (coordinator) | Decides the in-lane stop; the only `set_stop` writer with source `cuip_v2x_emergency_yield` | Test session; respawned by launch |
| 2 | `emergency_yield_supervisor` | Watchdog, with its own source `cuip_v2x_emergency_yield_watchdog`; Y1 and Y2 | Test session; respawned by launch |
| 3 | `hil_test_station` | Operator tool **and** synthetic injector, in one process | Test session; the injector publisher exists only during a test |

The GUI is an observer only. It reads the station's read-only status socket and is not a DDS participant.
See PARTICIPANTS_DOMAIN5.md.

## 2. Profile `vehicle_hil_stop_only`

This is a new file (`config/vehicle_hil_stop_only.yaml`, `launch/vehicle_hil_stop_only.launch.py`). No
existing profile was changed; `test_existing_profiles_are_unchanged` checks this.

- **Authority:** `set_stop` with its own source only, locked at process start (`action_authority`). There is
  no velocity limit, no route and no operation-mode client or publisher.
- **Inputs:** `/v2x_hil/*` and station `0xF0000001` only. The operational OBU SRM/BSM topics are never
  subscribed; start is refused otherwise.
- **Arming:** no stop request unless the operator armed the node (`/v2x/emergency_yield/arm`).
  - The window is `arming.window_s`, at most 900 s; the profile uses 300 s.
  - Arming is refused while any of these hold: a fault, a latched alarm, stale context, the H2 lock, the
    supervisor unusable (alive, no alarm, fresh Y2 heartbeat), or an unknown stop outcome.
  - A stop dispatched while armed starts an *armed encounter*. Its protective retries continue after the
    window closes.
  - A release always needs an open window.
  - The supervisor's watchdog stop also requires the node to have reported itself armed. An unarmed loss is
    a WARN or an operator alarm, not a stop.
- **H2 lock** (principle, decided 2026-12-19): a safety lock blocks *starting* new behaviour; it never blocks
  an action that makes the vehicle safer. It applies when the ego speed is above `h2.max_speed_mps`
  (≤ 0.5 m/s; default 0.5) or unknown (no fresh localization for `h2.speed_timeout_s`).
  - Blocked: a new, test-initiated coordinator stop, and every release (coordinator or supervisor).
  - Never blocked, also with the speed unknown: the supervisor's protective stops (watchdog stop, Y1
    stop on a coordinator fault, reassertion of its own stop) and the coordinator's reassertion of a stop
    it already placed for the armed encounter.
  - In every case the latched alarm `h2_speed_lock` is raised (also while merely armed), and the test
    card's abort rule applies: unexpected motion or lost speed means abort, and the safety driver takes
    control. When a protective stop goes out despite the condition, the supervisor reports it as
    `h2_protective_override` and logs `H2 ALARM`.
  - `h2.bench_override` exists only so that bench campaigns with a moving simulated vehicle can run. It is
    refused outside an isolated bench domain.
  - An H3 (moving) variant will be a separate file. It does not exist yet.
- **HIL integration mode** (decided 2026-12-19, f8c0cf6): `hil_trigger_without_autonomous`.
  - Default false. True only in this profile; every other profile, including the development `''` profile,
    refuses to start with it.
  - Effect: an **armed** encounter whose deciding station is the reserved `0xF0000001` may *start* the stop
    while Autoware is not in AUTONOMOUS.
  - Not affected: release (`release_checks_ready` still needs AUTONOMOUS), arming, the H2 lock and the
    authority.
  - Status and log: "HIL integration mode: AUTONOMOUS not required; no physical effect only while the DBW is
    not enabled" (wording changed 2026-12-19 after XM1 Q1: `raptor_dbw_interface` always forwards the gate
    command; only `raptor_dbw_can` withholds it from CAN while the DBW is not enabled).
  - Fixed after start (parameter lock).
  - It makes H2 a software-integration test with the DBW not enabled (formerly worded "in MANUAL"; see
    XM1_DBW_FINDINGS.md and H2_TEST_CARD.md P4). GATE_MANUAL_MODE.md records the bench
    behaviour of the real gate in that mode.
- **DBW interlock** (decided 2026-12-19, after XM1_DBW_FINDINGS.md; `hil_safety.DbwInterlock`, `dbw_interlock.*`,
  `dbw_report_max_age_s` 0.5 s). Default off; only this profile enables it, and its invariants refuse to start
  without it or with a max age outside (0, 1] s.
  - **Input:** the coordinator subscribes (best effort, nothing published) to
    `/raptor_dbw_interface/{brake,accelerator_pedal,steering}_report`. "Verified disabled" means all three
    present, `enabled: false`, no fault flag, each at most 0.5 s old. `control_mode` is not used (D13).
  - **Principle (as the H2 lock):** a lock blocks *starting* new behaviour and never blocks a safety action.
    - `arm` is refused unless the DBW is verified disabled; the reason is in the reply and in the status
      `last_refusal`.
    - While armed, a DBW that becomes enabled, faulted or unknown blocks a new stop and every release, and
      latches the operator alarm `dbw_not_disabled` (shown by the supervisor and the observer as A11).
    - Protective stops are never blocked: the coordinator re-sending its own existing stop, and every
      supervisor stop. The supervisor does not read the interlock at all.
    - No automatic disarm, no automatic stop removal. `acknowledge_alarms` clears the alarm only once the DBW is
      verified disabled again.
    - Operator release (R1) is blocked too (accepted 2026-12-19): the coordinator refuses `prepare_reset`, and
      the station refuses `reset` on its own DBW view, which also covers a coordinator that is down. If the
      state stays unknown (Raptor down), the stop stays; recovery R3 in H2_TEST_CARD.md §5. Never clear a stop
      with a direct-to-gate tool while the DBW is unknown or enabled.
  - Without `raptor_dbw_msgs` the interlock never verifies, so every `arm` is refused (fail closed).
  - Bench evidence: `h2_bench` H2-9 to H2-12 with fake Raptor reports (`validation/arch_c_20261218/fake_raptor.py`).
- **Status split** (`status_split.py`; publishing only, no decision reads it; decided 2026-12-19):
  - `/v2x/emergency_yield/status` carries the **compact** status at 10 Hz, bounded to 1 KB (~0.85 KB
    nominal). It holds state, reason, the deciding track and τ, stop ownership, arming, alarms, faults, the
    H2 speed, stale context and the reported release blockers.
  - It is a strict subset of the full status with the same key names, so the station, the observer and the
    bench harness read it unchanged. The topic keeps exactly one publisher (the single-instance checks rely
    on it).
  - The full, **detailed** status (all tracks, source quality flags, ambiguous clusters, latency statistics)
    goes to `/v2x/emergency_yield/status_detail` at 1 Hz or on change.
  - `status.detail_enabled` is **false** in this profile. Only an isolated bench may enable it
    (`bench_status_detail:=true`).
  - `status.compact` must be true here (refused otherwise). Every other profile keeps the full status at 10 Hz
    (default `status.compact: false`).

## 3. The three fixes

| Fix | Fault addressed | Rule | Where |
|---|---|---|---|
| **Y2** | F10 (release while the supervisor's stop path is missing; native window 3 s) | The coordinator releases only while the supervisor's heartbeat (`/v2x/emergency_yield/supervisor/heartbeat`, 0.1 s) is ≤ `watchdog.supervisor_heartbeat_window_s` (0.2 s) old, reports no alarm, and reports `stop_path_ready` (STOP authority, gate service ready, trusted gate state seen, no acknowledgment fault). Replayed or out-of-order heartbeats from the same process are ignored. | `stop_supervision.SupervisorMonitor`, `yield_supervisor.publish_supervisor_heartbeat` |
| **Y1** | F8 / F11 (coordinator stop-path faults that only the coordinator saw) | The heartbeat carries `stop_faults` (every current acknowledgment fault plus `stop_service_unavailable`). The supervisor latches its own stop on any of them while the node is armed, in any mode. Unarmed, it raises the operator alarm `stop_fault_unarmed`. Each fault is handled once per (pid, fault) and cleared by the operator reset. | `yield_supervisor.Watchdog._arch_c` |
| **Y6** | F9 (context loss leaves no stop and no alarm) | A latched alarm `context_lost_{localization,trajectory,route}` fires when an input that was fresh becomes stale. It blocks release and arming, appears in faults and the heartbeat, and the supervisor reports it. It does **not** command a stop: a stop decided without context is not a safe default for the coordinator. The operator aborts per the H2 test card, then acknowledges once the input is fresh again. | `hil_safety.ContextAlarm`, `arch_c_node` |

All new behaviour is parameter-gated and off by default. It is enabled only by `vehicle_hil_stop_only.yaml`.

## 4. Pull-over

Pull-over was **out of scope** for C's first physical stages, which are in-lane only. Since 2026-12-29 the
profile `vehicle_hil_pullover` exists (§8.4). It has its own grant in `action_authority.py` (STOP, ROUTE,
ENGAGE), its own arming and speed rules (3.5 m/s) and its own validation (planning simulator only). Nothing in C's arming, Y1/Y2/Y6 or the
station is specific to the in-lane stop, except the H2 lock, which is stage-specific by design.

## 5. Open items (unchanged by C)

| Item | Status |
|---|---|
| **D1** | Unresolved **physical actuation** concern. **Confirmed in the code on XM1** (XM1_DBW_FINDINGS.md, 2026-12-19): in velocity mode `raptor_dbw_interface` sends only `speed_cmd` (plus `accel_limit` 2.0 and the jerk limit); `longitudinal.acceleration` is never read; `decel_limit` and `decel_negative_jerk_limit` are never set, so CAN gets `SpeedModeDecelLim = 0` and `SpeedModeNegJerkLim = 0`; `max_decel` (5.0) is unused. **The gate's −1.5 m/s² never reaches the DBW**: the vehicle stops with the DBW's own speed-controller profile. Every −1.5 m/s² stopping-distance assumption is unvalidated. Needs New Eagle question (a) and the H2b measurement. |
| **D3** | Unresolved. **Confirmed on the ROS side:** `raptor_dbw_interface` republishes the **last stored** command every 20 ms and increments the rolling counter every cycle; no command-age check exists on the ROS side, and `raptor_dbw_can`'s fault watchdog watches DBW faults, not command freshness. If Autoware or the gate dies while the DBW is enabled, the last speed request persists. Whether the ECU has its own timeout is unknown: New Eagle question (b). |
| **D12** (new 2026-12-19) | Unresolved. **`/vehicle/engage` has no publisher on XM1**, so `global_enable` stays `true` and Autoware's engage/disengage **never reaches the DBW** (Autoware publishes `/autoware/engage`; looks like a remap mismatch). The DBW is enabled/disabled only by the E/B buttons and by driver override. There is no software path from Autoware to release the DBW. **No Raptor change** (out of scope). |
| **D13** (new 2026-12-19) | Unresolved. `global_enable_active_` starts `true`, so `/vehicle/status/control_mode` can report AUTONOMOUS right after the node starts, before the DBW is enabled (not observed, possible by construction). **`control_mode` is not a reliable "DBW disabled" indicator**; H2 uses the three Raptor reports' `enabled` flags instead (H2_TEST_CARD.md P4/A11). No Raptor change. |
| **D3 + D12 together** | **Hard blocker for H3 beyond creep speed.** While the DBW is enabled, no software component can make the DBW release, and nothing times out a stale command. F8 (gate down) or any Autoware crash during motion leaves only the safety driver. |
| New Eagle questions | **(a)** What do `SpeedModeDecelLim = 0` and `SpeedModeNegJerkLim = 0` mean to the ECU (default, unlimited, or something else)? **(b)** Does the ECU have a command timeout independent of the rolling counter? Both open; to be asked by the vehicle team. **Not needed for H2; (a) before H2b, (b) before H3** (2026-12-21). |
| **F6** | Open (gate restart identity / R1 recovery; see the H0 review). |
| **F7** | Open. |
| **F11** | For any **moving** test, see section 6. Not implemented. |
| Publisher identity | Gate trust (7bccd21) checks the single trusted `is_stopped` publisher. Publisher identity validation is **not** fully resolved. |
| **K1** rclpy traceback on shutdown (known issue, not a fault) | On ctrl-c (SIGINT) of the launch, the coordinator or supervisor sometimes prints `RuntimeError: Unable to convert call argument to Python object` from `rclpy/executors.py _take_subscription → take_message`, and exits with code 1. A shutdown race inside rclpy; it never happened before the SIGINT and caused no failed check (the H2-9 failure in `h2_bench_dbw_stop/` was the separate logger-severity crash, fixed in 35af4ab). Intermittent: 12 occurrences in 9 of the 34 bench run directories in `validation/arch_c_20261218/` (`logs/c_launch.log`, to 2026-12-21): `c_campaign/`, `c_campaign2/` (2), `c_integ/` (2), `c_split/`, `h2_bench_dbw_stop/` (the supervisor), `h2_bench_dbw_r1_stop/` (2), `h2_bench_policy_auto/`, `h2_bench_policy_stop/`, `h2_bench_h214_auto/`. 25 run directories show none. Card: H2_TEST_CARD.md §4a K1. No fix attempted (outside our code; a shutdown-time handler change would need its own review). |

Source for D1, D3, D12 and D13: `docs/XM1_DBW_FINDINGS.md` in this repository since 2026-12-21 (vehicle team,
read-only on XM1, 2026-12-19; §7 adds the 2026-12-21 measurements and the N1/N2/N4 results). The original
stays at `validation/arch_c_20261218/XM1_DBW_FINDINGS.md`.

## 6. F11: release-validity options for moving tests (none implemented)

F11 is a release that a frozen or overloaded gate applies after the coordinator gave up on it. Y1 makes the
supervisor re-stop once the coordinator reports the late release (`release_response_timeout`). With the bench
gate frozen across the deadline, though, the release and the re-stop are applied back to back when the gate
resumes, so a short motion remains possible. A real fix needs a validity check where the release is
*applied*. Every option touches Autoware or the DBW, so none is implemented here.

| Option | Where | Idea | Cost and risk |
|---|---|---|---|
| R-a | `vehicle_cmd_gate` | `set_stop(false)` carries an expiry (request stamp + deadline). The gate ignores a release older than the deadline. | Autoware change (new field or parameter); reviewed fork |
| R-b | `vehicle_cmd_gate` | A release applies only if the requester's heartbeat is fresh at apply time. | Autoware change; heartbeat coupling inside the gate |
| R-c | DBW / Raptor | The DBW requires a fresh "go" token after a stop hold; a stale gate output is not enough. | DBW change; touches D1/D3 |
| R-d | Coordinator + gate status | The coordinator watches `is_stopped` after a timed-out release and re-asserts its own stop the moment the release appears. | Coordinator only, but still reactive: the gate applies the release first. Only reduces the motion. |
| R-e | Operations | No moving test without a safety driver ready to brake. Speed-limited (H3) test card. | Procedural |

## 7. Validation (bench only; full matrix in `validation/arch_c_20261218/MATRIX.md`)

- **DBW interlock (2026-12-19d), bench with fake Raptor reports** (`validation/arch_c_20261218/fake_raptor.py`):
  - `h2_bench`, all checks, real profile, fixed build: **14/14 with the plant in AUTONOMOUS** and **14/14 in
    STOP** (integration mode). Evidence: `h2_bench_dbw_fixed_auto/`, `h2_bench_dbw_fixed_stop/`. The existing
    H2-1 to H2-8 are unchanged with the interlock on.
  - H2-9: `arm` refused for all 8 conditions (each report enabled, a fault on each, a stale report, a missing
    report), with the reason in the reply, the status and the station; accepted again after "B"; no refusal
    latched an alarm.
  - H2-10: DBW enabled while armed → alarm 0.06–0.08 s, no new stop, still armed, A11 banner in the observer.
  - H2-11: stop held, DBW enabled → the stop is not removed; after a gate restart the coordinator re-sends its
    own stop in 0.07–0.09 s.
  - H2-12: stop held, DBW faulted, coordinator SIGSTOP → the supervisor's stop in 0.51–0.53 s.
  - **H2-13 (2026-12-19e), "DBW state permanently unknown"**, in `h2_bench_dbw_r1_auto/` and
    `h2_bench_dbw_r1_stop/`, which are **15/15 each** with every check re-run after the R1 change. All reports
    stop → UNKNOWN and the alarm after 0.50 s. Release refused three ways: the station's R1, the coordinator's
    `prepare_reset`, and `confirm`. `ack` refused too, and our stop kept. Reports resume disabled → the station
    shows DBW DISABLED → `ack` → R1 succeeds and our sources are gone.
  - **H2-14 (2026-12-21), card S5 as executed on the vehicle**, in `h2_bench_h214_auto/` and
    `h2_bench_h214_stop/`, **1/1 each**: our coordinator killed (SIGKILL) while its stop is held → the
    supervisor's stop 0.52 s / 0.49 s later ("yield node heartbeat missing for 0.52 s"), our coordinator's stop
    kept; R1 with the coordinator dead times out at `prepare_reset` and removes nothing; R2 (restart our launch,
    then R1) removes both sources.
  - **Bench finding, fixed:** the first runs (`h2_bench_dbw_auto/`, `h2_bench_dbw_stop/`, 13/14) **crashed the
    coordinator** when one process refused and then accepted `arm`. rclpy raises "Logger severity cannot be
    changed between calls" when one call site logs at two severities; `on_arm` and `acknowledge_alarms` did
    that since 989be2c. Fixed with one call site per severity, plus a regression test with the real rclpy
    logger. The interlock only made the refuse-then-accept sequence common.

- **Unit tests:** `test/test_arch_c.py` (92 after 2026-12-19). Full suite: 2332 passed, 1 skipped (11e72a6;
  2319 passed, 1 skipped on 3258337).
- **Fault campaign:** 10 offsets per fault, same harness functions and motion metric as the native review; 0
  harness errors in 267 runs. Results:
  - **F8 (gate restart while held):** our stop is reasserted to the restarted gate in 10/10 runs at every downtime.
    - Y1 raises the supervisor alarm 0.06–0.09 s after the fault, from `stop_service_unavailable`.
    - Motion during the downtime is not prevented, because nothing can reach a gate that is down (D3). It grows
      with downtime and speed: ≤ 0.29 m at 0.33 s, ≤ 5 m at 1 s, ≤ 19 m at 3 s, ≤ 33 m at 5 s. This is the same as
      native-unfixed.
  - **F9 (context loss):** "not stopped without alarm" is 0 for localization, trajectory and route (native: 7, 0, 9).
    - The Y6 alarm latches about 1.0 s after a localization or trajectory loss (the input timeout) and within
      0.1 s after a route loss.
    - Losing localization or route before the stop decision still means no stop (7/10, 9/10): detected, not
      prevented.
  - **F10 (supervisor lost before the confirm):** released with the supervisor missing 0/10 (native-unfixed 3/10;
    native window sweep 10/10). No release at any Δ ≥ 0.05 s.
  - **F11:** F11a 0/10. F11b 3/10, ≤ 0.081 m / 0.22 m/s (the double-fault residual, as native).
- **H2-locked checks** (real 0.5 m/s lock; test card rehearsal):
  - Before 2026-12-19: 9/9 (with bench-only releases at a 0.3 m/s plan; `h2_bench_v1.py`).
  - Revised to the card's option (a), with no release in H2 and every stop cleared by R1/R2: **10/10** on
    3258337 (`h2_bench_v2/`, H2-7 rerun in `h2_bench_v2_h27/`) and **10/10** on 11e72a6 (`h2_bench_split/`).
  - The 10 checks are the 9 card checks plus H2-8: a protective stop is never blocked. In H2-8 the speed was
    unknown and the coordinator frozen; the supervisor's stop was in the gate 0.50 s later, with
    `h2_protective_override`.
- **Bench finding (P11, 2026-12-18):** a stationary vehicle with a 0 m/s plan cannot release. The existing
  release rule needs AUTONOMOUS and a forward trajectory. Decided 2026-12-19: option (a), no automatic release
  in H2; the release path moves to H3.
- **Bench finding H2-0 (2026-12-19), blocker B-A of the H2 test card:** the coordinator's *trigger* also needs
  AUTONOMOUS (`yield_decision.py`). With the plant in STOP mode, armed, and an ambulance injected, no stop was
  placed: state `IDLE`, reason `autonomous control not active`. Option (a) therefore could not place a stop on
  the vehicle. **Resolved 2026-12-19** by the HIL integration mode (f8c0cf6, §2). With it, H2-0 places the stop
  (see the integration-mode results below).
- **HIL integration mode (f8c0cf6), plant not in AUTONOMOUS (mode STOP):**
  - Unit tests: test_arch_c.py 110; full suite 2350 passed, 1 skipped.
  - Gate measurement: GATE_MANUAL_MODE.md (G1–G5). `set_stop` is accepted and our source listed; the stop
    holds from the first cycle when AUTONOMOUS is engaged while it is held.
  - H2-locked checks **10/10** (`h2_bench_integ/`; H2-3 rerun with a corrected check in
    `h2_bench_integ_h23/`). H2-0 now places the stop.
  - Fault subset (`INTEG_MODE_SUBSET.md`):
    - F8 reasserted 20/20;
    - F9:route not stopped without an alarm, 0;
    - F10 not applicable (no release path without AUTONOMOUS);
    - motion figures are a bench artefact of the gate filter with control disabled (G3b).
- **Status split (11e72a6):** coordinator payload 11.9 / 29.3 KB/s (idle-armed / encounter), was 135.4 / 196.8.
  The compact message is 656–821 B. Domain-5 total 19.7 / 83.5 KB/s (PARTICIPANTS_DOMAIN5.md).

## 8. Stages

Each physical stage needs its own reviewed card, the vehicle team's approval and the previous stage's pass.
Nothing here authorizes a vehicle test.

| Stage | What | Physical effect | Status |
|---|---|---|---|
| H0 | Read-only XM1 review | none | Done; baseline frozen 2026-12-14 (F6, D1/D3 open). 2026-12-19 follow-up (XM1_DBW_FINDINGS.md): GATE_MANUAL_MODE.md Q1, Q2, Q4 answered, Q3 partly (H2b); N3 resolved; D1 and D3 confirmed in the code; D12 and D13 found |
| H1 / H1b | Bench validation on the development machine (real gate, simulated plant); C campaign and MATRIX.md | none | Done on the bench |
| **H2** | **Software integration** on the real gate in domain 5. The vehicle is in park with **the DBW not enabled** (three Raptor report `enabled` flags; arming refused and new stops blocked otherwise by the coordinator's DBW interlock; shown by the station and observer) and Autoware not engaged; HIL integration mode (`hil_trigger_without_autonomous`); every stop cleared by R1/R2 | **none, code-verified while the DBW is disabled (Q1)** | Card H2_TEST_CARD.md (draft, rev 2026-12-21); not approved |
| **H2b** | **Physical brake effect** of a stop: closed area, very low speed, safety driver, coordinated with the vehicle team. Part 1: a normal Autoware stop (D1 reference). Part 2: our stop | yes: creep speed only | Outline below. Documentation only; nothing implemented |
| H3 | First controlled physical encounter (ambulance from behind) at low speed on a closed course, including the operator-confirmed automatic release path | yes | Not started. **Hard blocker beyond creep speed: D3 + D12** (§8.2). Also needs a separate moving profile (not made), F11 (§6) and trigger margins re-derived from the H2b deceleration measurement (D1) |

### 8.1 H2b: physical brake effect (outline for the vehicle team; documentation only)

**Purpose.** Before any encounter-level test (H3), measure what a stop through `vehicle_cmd_gate` physically
does on this vehicle:

- first for Autoware's own stop (the D1 reference);
- then for our `set_stop` source, with Autoware engaged at creep speed.

H2 showed only that the software integrates. H2b is the first stage where our stop is expected to brake.

**Entry criteria (all):**

1. H2 passed on the vehicle (H2_TEST_CARD.md §6, all criteria, signed). No open H2 finding.
2. **D1/D3/D12/D13 disposition** in writing from the vehicle team. The code facts are known (XM1_DBW_FINDINGS.md,
   2026-12-19); the disposition is what is still needed:
   - **D1:** the gate's deceleration (−1.5 m/s², or ~−1.0 during the transition filter) **does not reach the
     DBW**. The DBW receives only a target speed and stops with its own closed-loop profile, with
     `SpeedModeDecelLim = 0` and `SpeedModeNegJerkLim = 0`. New Eagle question (a) answered, or the vehicle
     team accepts measuring the profile in Part 1 first.
   - **D3:** the last command is republished with an advancing rolling counter; no staleness check on the ROS
     side. New Eagle question (b) answered, or the vehicle team accepts that at creep speed the safety driver is
     the only fallback (MATRIX.md F8).
   - **D12:** Autoware's engage/disengage does not reach the DBW; only E/B and driver override do. The H2b card
     must say who presses E and when, and that **B (DBW disabled, all three reports `enabled: false`) comes
     before any R1**, because disengaging Autoware alone does not disable the DBW.
   - **D13:** the DBW state is read from the three Raptor reports, never from `/vehicle/status/control_mode`.
   - GATE_MANUAL_MODE.md Q1, Q2 and Q4 are answered; Q3 (standstill hold through a MANUAL→AUTONOMOUS
     transition) is measured here.
3. Vehicle-team approval of an H2b card and of the **H2b profile file**, a separate reviewed file that does not
   exist yet. It would be identical to `vehicle_hil_stop_only` except:
   - the H2 lock limit is replaced by the H2b creep-speed cap that the vehicle team sets;
   - `hil_trigger_without_autonomous: false`, because Autoware is engaged, so the trigger needs real AUTONOMOUS;
   - still no automatic release;
   - it requires its own approval stage (`APPROVED_STAGE == 'H2b'`), so that an H2 approval can never start it.
4. A closed area with a straight, flat segment and no traffic. A safety driver in the seat with hands and foot
   ready. The vehicle team's e-stop is tested at the start of the session. Abort means briefed.
5. Logging agreed and tested:
   - gate input and output (`/control/command/control_cmd`) and `is_stopped`;
   - our `set_stop` request and response times;
   - odometry and IMU (speed, longitudinal acceleration);
   - the DBW command/status log, including override flags;
   - brake command or pressure, if the vehicle exposes it.

**Part 1: D1 reference (no project software in the command path).** Autoware stops the vehicle normally from
creep speed: a stop point or goal defined by the vehicle team, at speeds v₀ ≤ the cap. Repeated n times
(number set by the vehicle team).

**Part 2: our stop.** The H2b profile, Autoware engaged (AUTONOMOUS) at creep speed v₀ ≤ the cap, then a
synthetic encounter from the station, armed. The coordinator places its stop through the gate.

- Before any R1, the safety driver presses **B** (DBW disabled, confirmed on all three reports) and Autoware is
  disengaged. R1 while engaged releases the vehicle to the plan (GATE_MANUAL_MODE.md G3c), and disengaging
  Autoware alone does not disable the DBW (D12).
- Optional sub-case, only if the vehicle team agrees: the supervisor's protective stop, with the coordinator
  frozen at standstill.

**What it must measure (both parts, per run):**

- **The actual deceleration profile (D1).** −1.5 m/s² is not what the vehicle does: the DBW's own speed
  controller decides the profile, with the decel and negative-jerk limits sent as 0. Record the full
  deceleration and jerk time series, not only peaks. **The in-lane trigger margins (the τ thresholds and
  stopping-distance budget) must be re-derived from this measured profile before H3**; until then every
  −1.5 m/s² figure in the design is unvalidated on the vehicle.
- **Speeds and distances:** v₀, peak and mean deceleration, peak jerk, stopping distance and time.
- **Latency chain** (Part 2): trigger → `set_stop` request → response → listed in `is_stopped` → first gate output
  with velocity 0 → deceleration onset at the vehicle → standstill.
- **DBW behaviour:** mode transitions, override or fault flags, and any brake-pedal-override interaction.
- **Standstill:** the vehicle holds with the stop listed (no creep) for a defined time.
- **Comparison:** Part 2 against Part 1. Is the gate's moderate stop comparable, and within the deceleration
  and jerk envelope the vehicle team accepts?
- **Release:** after disengage and R1, no motion. The gate output returns to the follower command (expected
  0 while disengaged).

**Abort rules (any one: the safety driver brakes and takes control; the vehicle team's e-stop if needed):**

- the speed exceeds the cap;
- no stop is placed within the agreed time after the trigger (Part 2), or no deceleration onset within the
  agreed time after the gate's stop output;
- deceleration or jerk outside the agreed envelope, in either direction (too weak or too harsh);
- any DBW fault or override, or any unexpected mode transition (DBW state from the three Raptor reports, not
  from `control_mode`, D13);
- motion after standstill while our stop is listed;
- any coordinator or supervisor alarm or fault not caused by the run: speed lock, Y6, supervisor, stop path;
- loss of localization;
- an unexpected source in `is_stopped`, or `is_stopped` unknown;
- the safety driver's or the vehicle team's call.

**Exit:** a written H2b report (measurements against the envelope, every abort explained, and the re-derived
trigger margins), plus the vehicle team's decision whether H3 may be planned, and at what speed cap.

### 8.2 H3: hard blocker D3 + D12

While the DBW is enabled:

- nothing in software can make the DBW release: Autoware's disengage never reaches it (D12);
- nothing times out a stale command: the last request is republished with an advancing rolling counter (D3),
  unless the ECU has its own timeout (New Eagle question (b)).

So a gate failure (MATRIX.md F8) or an Autoware crash during motion leaves **only the safety driver**. **H3 beyond
creep speed is blocked** until the vehicle team resolves D3 and D12: for example an ECU command timeout confirmed
by New Eagle, or a reviewed Raptor/launch change that gives software a release path. This project makes no Raptor
change. The findings limit this blocker to H3 beyond creep speed: in creep-speed H2b the safety driver is the
planned fallback, which the vehicle team accepts or not in the H2b disposition (§8.1, entry 2).

### 8.3 H3: further items

- **Planner jerk on XM1 (N2, 2026-12-21):** XM1's local `behavior_velocity_planner_common.param.yaml` sets
  **`max_jerk` −0.5** (upstream −1.0): the planner modules stop more softly than the upstream defaults. Our H2
  stop goes through `set_stop` and is unaffected. For H3, **the trigger and stop margins must use the actual
  planner jerk on XM1 (−0.5), not the upstream value**, for example where our stop and a planner stop interact
  (the stop at a stop line). Source: docs/XM1_DBW_FINDINGS.md §7.3.
- New Eagle question (b), the ECU command timeout, is needed before H3 (§5, §8.2).

### 8.4 H3 and PULLOVER profiles (2026-12-29; REQUIRES VEHICLE TEAM REVIEW)

**Profiles.**
- `vehicle_hil_h3` (stage `H3`): the H2b profile with the speed lock at 7.0 m/s for an in-lane yield at 6 m/s.
- `vehicle_hil_pullover` (stage `PULLOVER`): the native pull-over (PR #7 lifecycle) under the H2b layers, with
  the speed lock at 3.5 m/s.
- Both require the DBW enabled and AUTONOMOUS to arm, release automatically, and disarm after the automatic
  release (`arming.disarm_after_release`).
- Y6 latches only while armed (`context_alarm.only_while_armed`), so the end of the route no longer latches
  `context_lost_route`.
- An approval may list several stages (`APPROVED_STAGE = ('H3', 'PULLOVER')`). Each profile still accepts only
  its own stage.

**V3 (all profiles).** The release, arming and the PULLOVER route gate need the supervisor's status fresh, with
no latch reason and an empty `operator_alarms`. They also need the Y2 heartbeat fresh and without operator
alarms (`SupervisorMonitor.release_block`). The station's `release_blockers` names the reason (`supervisor: …`).

**PULLOVER route gate.** Every ROUTE / ENGAGE request of the native lifecycle needs all of:
- the arming window open;
- no H2 lock block and no DBW interlock block;
- the V3 supervisor rule;
- no latched alarm.

A refused request leaves our stop in place.

**Departure rule** (`pull_over.departure_length_m` 10 m + `departure_refinement_m` 1.5 m; ≥ 10 m enforced; vehicle
team decision of 2026-12-30, after 12 m + 5 m on 2026-12-29 and 32 m + 5 m before). The
refuge target must leave that length:
- on the shoulder after the target, for Start Planner's forward return;
- along the route before the mission goal (run P7: no pull-out path with the goal 33 m ahead).

A refined goal (Goal Planner) is accepted only with the length left. Otherwise the encounter is an in-lane
stop.

**Turn-in clearance** (`native_pull_over.pull_in_path_clearance_gate: false`, PULLOVER only; vehicle team decision of
2026-12-30). The 0.30 m corridor clearance of the pull-in is gated on the smoothed trajectory only. The planned
behavior path's clearance is measured and published (`plan_checks.path_clearance_m`) but does not gate. The path's
other checks (labels, lanelets, occupancy, end at the goal) still gate. Every other profile must keep the gate
(deployment check).

**Return clearance** (`native_pull_over.return_path_clearance_gate: false`, PULLOVER only; vehicle team decision of
2026-12-30, second). The forward return uses the same rule: the smoothed trajectory's 0.30 m clearance gates, the
planned return path's clearance is published but does not gate. A reverse path or trajectory (negative velocity) is
always refused, gate or not; the car then stays held on the shoulder. The return path's other checks (lanes, rejoin of
the remaining route, occupancy) still gate. Every other profile must keep the gate (deployment check).
The return trajectory's required clearance is 0.29 m in PULLOVER (`native_pull_over.return_trajectory_clearance_m`,
decision of 2026-12-30, seventh): on map v3 with the L = 8 m taper the replanned forward return passes the taper end
at 0.295–0.296 m while departing (correct measurement). The turn-in, the planned paths, the live footprint and every
other profile keep 0.30 m (deployment check).

**Return path, mission-goal tail** (`native_pull_over.return_goal_tail_reach_m: 2.0`, PULLOVER only; vehicle team
decision of 2026-12-30, sixth). Autoware's planned return path can end with a few out-of-order points at the mission
goal (a yaw flip of π over the last 4–5 points, all within 1.74 m of that goal; map v3 with the L = 8 m taper). The
approach's rule now also applies to the return path: the tail from the first reversed point on is dropped only if it
and every later point lie within 2.0 m of the mission goal. The path before it keeps every check (no reverse, yaw step,
gap, occupancy, lanes, rejoin of the remaining route), and the smoothed trajectory keeps the 0.30 m clearance. The
dropped points are published (`plan_checks.return_goal_tail_dropped`, with each point's distance to the mission
goal). A reversal anywhere else, or a tail reaching further than 2.0 m from the goal, is refused as before. The
deployment check requires a value > 0 and ≤ 2.0 m in PULLOVER and 0 in every other profile.

**Shoulder sampling** (`pull_over.sample_interval_m` 0.5 m; > 0.5 m refused in PULLOVER; same decision). With 2.0 m
the target was 1.3 m short of the farthest admissible one, and Autoware stops 0.4–0.6 m short of the goal; on map v3
the car stopped at s 38.7, where Start Planner reverses first.

**Not changed by these profiles:**
- **§8.2 still stands.** D3 and D12 are open. H3 at 6 m/s relies on the safety driver for a gate failure or an
  Autoware crash during motion. Running it is a vehicle-team decision.
- D1 is open: only `speed_cmd = 0` reaches the DBW.
- Publisher identity validation is not fully resolved (F6).

**Simulation results (planning simulator, `validation/h3_pullover_20261229/REPORT.md`).** On the drawn
parking-lot map with the vehicle settings, the PULLOVER profile falls back to the in-lane stop:
- Goal Planner's turn-in leaves about 0.25 m to the outer shoulder edge, less than the 0.30 m required.
- The lane continues only 33 m past the refuge, too short for the return.

With sim-only changes (localization budget 0; a successor lane added to the map so the goal is 100 m+ ahead):
- the pull-in, the hold on the shoulder and the passage worked (P7–P10);
- ambulance vanishes → stays on the shoulder, no release (P9);
- coordinator SIGKILL while PULLING_OVER → supervisor watchdog stop 0.48 s after the kill, no release (P10);
- **the return to the lane FAILED in every run (P7, P8).** The route was restored, but Start Planner found no
  forward pull-out from this shoulder (a probe without the coordinator found only backward paths near the
  shoulder start). The coordinator kept its stop and went to ERROR; the operator drives the vehicle back.
  This needs Start Planner / map work outside this package (Autoware is not changed here).

