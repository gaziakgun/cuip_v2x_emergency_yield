# H2 test card: software integration on the real gate. Architecture C, `vehicle_hil_stop_only`. DRAFT

**REQUIRES VEHICLE TEAM REVIEW — not deployable until approved. DRAFT for review; not an authorization.**

Revision 2026-12-21 (after the vehicle team's review of H2_REVIEW_PACKAGE.md):

- **S5** is executed on the vehicle by killing **only our own coordinator process** (SIGKILL by PID); the
  supervisor's stop on the lost heartbeat is the expected result (bench: `h2_bench` H2-14). The Y1 stop-fault
  path (a gate that does not answer) stays bench evidence (H2-7).
- **S4 and S6b are bench-only** (S4: H2-5 per input; S6b: H2-8), because they would need Autoware's
  localization, trajectory or route interrupted on the vehicle.
- **Pass criterion 6 evidence:** a session rosbag on XM1 and the evaluation script
  `tools/h2_session_bag_check.py` (§6a).
- **Pre-session briefing table** (§2b): two different people for operator and safety driver; abort word "STOP".
- Abort rule A6 notes the deliberate kill in S5; R2 notes R1 with the coordinator dead.
- Pass criterion 7 and §6a: the session recorder is the vehicle team's own read-only recorder, not part of the
  yield package (accepted 2026-12-21).

Revision 2026-12-20 (docs only): known issue K1, the rclpy traceback on shutdown (§4a), recorded as expected and
not a fault.

Revision 2026-12-19g (approved-mode start rules, decided 2026-12-19): an approved start also needs stage `H2`, a
valid approval date and a trustworthy clock, the approved host (hostname and machine-id), `ROS_LOCALHOST_ONLY`
not 1, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, and XM1's inline CycloneDDS XML (by hash). New precondition P14,
abort rule A12 and the troubleshooting table §4a.

Revision 2026-12-19f (no behaviour change): the approval moved out of `deployment.py` into its own data-only file,
`vehicle_hil_approval.py`, so the separate approval commit does not change any signed file
(A2_DEPLOYMENT_PLAN.md §1a). Approved, the profile runs only in the approved domain.

Revision 2026-12-19e (release blocked while the DBW is not verified disabled; recovery R3):

- Accepted 2026-12-19: while the DBW is not verified disabled, **releases are blocked as well as new stops**,
  because a release removes a stop. This covers the operator's R1: the station refuses `reset` and the
  coordinator refuses `prepare_reset`.
- New recovery **R3, "DBW state permanently unknown"** (§5). Also new: never clear a stop with a direct-to-gate
  tool while the DBW is unknown or enabled.

Revision 2026-12-19d (DBW interlock; finding IDs renamed):

- **P4, A11 and §2a are now enforced by software as well as by procedure.** The coordinator's DBW interlock
  (`dbw_interlock`, `vehicle_hil_stop_only` only) reads the three Raptor reports (subscribe only). It follows
  the same principle as the H2 lock: a lock blocks *starting* new behaviour and never blocks a safety action.
  - `arm` is **refused** unless the DBW is verified disabled: all three reports present, `enabled: false`, no
    fault flag, each at most `dbw_report_max_age_s` (0.5 s) old. The reason is shown in the reply, in the
    status (`last_refusal`), on the station and in the observer.
  - If the DBW becomes enabled, faulted or unknown **while armed**, the coordinator sends **no new stop and no
    release** and latches the alarm `dbw_not_disabled`; the observer shows the A11 banner.
  - **Protective stops are never blocked:** the coordinator re-sending its own existing stop, and every
    supervisor stop.
  - **No automatic disarm and no automatic stop removal.** The operator and the safety driver recover (A11).
- The finding IDs are renamed to avoid a clash with HIL_VALIDATION.md: D4 → **D12** (no `/vehicle/engage`
  publisher), D5 → **D13** (`control_mode` not a DBW indicator).
- The procedure is unchanged and still required: the software lock does not replace the safety driver or the
  B button.

Revision 2026-12-19c (after the vehicle team's read-only XM1 answers, `docs/XM1_DBW_FINDINGS.md`; originally
validation `arch_c_20261218/XM1_DBW_FINDINGS.md`):

- **The precondition is now "DBW not enabled", not "MANUAL"** (P4). It is checked before arming and monitored
  for the whole session through the `enabled` flags of the three Raptor reports, shown by the station and the
  observer. `/vehicle/status/control_mode` is **not** used for this (D13).
- **"No physical effect" is a code-verified fact, conditional on the DBW being disabled** (XM1 Q1). It is no
  longer an assumption:
  - `raptor_dbw_interface` always forwards the gate's command, whatever Autoware's operation mode;
  - `raptor_dbw_can` writes requests to CAN only while the DBW is enabled; otherwise every request signal is 0.
  - So the guarantee depends on the DBW state, not on Autoware being in MANUAL/STOP. If the DBW becomes enabled,
    the guarantee is gone: abort rule A11.
- New abort rule **A11** (DBW enabled or a DBW fault) and the **E/B button procedure** (§2a).
- Q1, Q2 and Q4 are answered; Q4 brings the vehicle team's procedural decision: **no engage during H2**.

Revision 2026-12-19b:

- **H2 is a SOFTWARE INTEGRATION test, not a braking test.** It runs on the real gate in domain 5, with the
  vehicle in park, **the DBW not enabled** and Autoware not engaged. No physical effect, by the code (Q1),
  while the DBW stays disabled.
- B-A is resolved by the HIL integration mode (`hil_trigger_without_autonomous`, yield f8c0cf6).
- S1, S3, S4, S5 and S6b are unblocked.
- The physical brake effect moves to the new stage **H2b** (ARCH_C.md §8).
- The gate behaviour outside AUTONOMOUS was measured on the bench: GATE_MANUAL_MODE.md.

Until the vehicle team approves (`vehicle_hil_approval.py`: `VEHICLE_HIL_APPROVED = False`), every step below
refuses to run outside an isolated bench domain. After approval it runs only in `APPROVED_DOMAIN_ID`. The card describes what a reviewed H2 session would be.

- **Purpose:** show that C's software integrates correctly with the vehicle's real `vehicle_cmd_gate`:
  - the stop request is accepted, our own source is listed and ownership is confirmed;
  - only our own source is placed and removed;
  - explicit arming, Y1, Y2, Y6 and the H2 lock behave as on the bench;
  - R1/R2 leave the gate clean.
- **HIL integration mode.** The profile sets `hil_trigger_without_autonomous: true`.
  - An **armed** encounter from the reserved synthetic station `0xF0000001` may trigger the stop while Autoware
    is not in AUTONOMOUS.
  - The status and the log say: "HIL integration mode: AUTONOMOUS not required; no physical effect only while
    the DBW is not enabled".
  - Everything else is unchanged: the arming window, the H2 lock, the authority (`set_stop` only), and the
    release rules. A release still needs AUTONOMOUS, so in H2 only the operator's R1/R2 removes a stop.
- **H2 never engages AUTONOMOUS.** Every scenario ends at "stop placed and ownership confirmed"; the operator
  clears it with R1 (or R2).
  - The automatic release path is H3.
  - The physical effect of our stop is H2b.
  - Reasons: engaging with a forward plan turns the test into a moving test, and a brake-pedal hold would likely
    trigger the DBW override.
  - It is also the vehicle team's procedural decision (Q4). Technically the transition manager would not block
    an engage with our stop held, and the stop would hold from the first gate cycle (bench G4).
  - Autoware's engage does not reach the DBW at all on XM1 (D12): only the E button enables the DBW.
- **H2 lock principle:** the lock blocks *starting* new behaviour (a new stop, any release) while the speed is
  above 0.5 m/s or unknown. It never blocks a protective stop. Either way the alarm `h2_speed_lock` is raised and
  abort rule A2 applies.
- **Not in scope:** any physical braking effect (H2b), moving tests and the automatic release (H3), pull-over,
  velocity limits, routes, operation-mode changes.
- **Open:** D1, D3, D12 and D13 remain unresolved physical actuation concerns (D12 and D13 found 2026-12-19; none
  changes H2 while the DBW stays disabled, and no Raptor change is made). F6, F7 and F11 remain open (ARCH_C.md
  §5). Publisher identity validation is not resolved.

## 1. Preconditions (all must be true; record each)

| # | Precondition | Evidence |
|---|---|---|
| P1 | Vehicle team approval of this card, of PARTICIPANTS_DOMAIN5.md, of GATE_MANUAL_MODE.md and of the profile revision (commit id) | Signed record |
| P2 | **D1/D3/D12/D13 disposition** by the vehicle team for H2. GATE_MANUAL_MODE.md Q1, Q2 and Q4 are **answered** (XM1_DBW_FINDINGS.md, 2026-12-19): no physical effect while the DBW is disabled (Q1); the XM1 mode values (Q2); no engage during H2 (Q4). Still needed: the vehicle team's signed disposition that D1/D3/D12/D13 are acceptable for H2 *because the DBW stays disabled*. The New Eagle answers are not needed for H2 (they are for H2b/H3) | Findings document + signed disposition |
| P3 | **Even though no physical effect is expected:** vehicle stationary, **in park**, parking brake applied, wheels chocked; **safety driver in the seat** for the whole session; area clear | Checklist |
| P4 | **The DBW is not enabled, for the whole session.** Verified before `arm`, and monitored throughout, through `/raptor_dbw_interface/{brake,accelerator_pedal,steering}_report`: `enabled: false` on **all three**, no fault flag, every report fresh (station/observer: `DBW DISABLED`). **Do not rely on `/vehicle/status/control_mode`**: it can report AUTONOMOUS before the DBW is enabled, and MANUAL is no proof either (D13). Autoware not engaged (Q4). Autoware in the configuration the vehicle team approved for H2. No Autoware, Raptor, CAN or DDS configuration changed by this project | Station `status`: `dbw.verdict == "DBW DISABLED"`, recorded before `arm` and after each scenario; vehicle team |
| P5 | Exactly 3 new participants planned (coordinator, supervisor, station), per PARTICIPANTS_DOMAIN5.md; the coordinator publishes the compact status only (detailed status off) | Pre-session graph snapshot |
| P6 | Localization, trajectory and route are published and fresh (Y6 needs all three seen fresh before arming) | `status`: `context_stale == []` |
| P7 | `vehicle_cmd_gate` `is_stopped` comes from a single trusted publisher and lists no source | `status`: `gate_sources == []` |
| P8 | No other publisher on `/v2x_hil/observations/*` | Station refuses `inject start` otherwise |
| P9 | Abort means agreed and briefed: the abort word **"STOP"** (spoken by anyone), the safety driver takes control, and the vehicle team's own e-stop. The E/B button procedure (§2a) is briefed. The briefing table (§2b) is filled in and signed | Briefing table §2b |
| P10 | Rehearsed on the bench with the same commit, profile and station, with the plant **not** in AUTONOMOUS (`ARCH_C_PLANT_MODE=STOP`), including H2-14 (S5 as executed on the vehicle). On the review commit X, never on the approval commit Y (an approved install refuses the bench) | Bench log (`h2_bench.json`) |
| P11 | Decided 2026-12-19: option (a), no automatic release in H2 | This card |
| P12 | **HIL integration mode visible:** after `arm`, `status` shows the integration note (station and observer) | Station output |
| P13 | **DBW monitor and interlock live:** the station and the coordinator both show the three Raptor reports (topic namespace confirmed by the vehicle team: profile `dbw_interlock.namespace`, station `--dbw-namespace`, default `/raptor_dbw_interface`), each at most 0.5 s old, and the coordinator's interlock verdict `DBW DISABLED`. `raptor_dbw_msgs` is installed where both run. Without it the coordinator refuses every `arm` ("raptor_dbw_msgs not installed") and the session does not start | Station output (`dbw` block and `coordinator.dbw_interlock`) |
| P14 | **Approved-mode start check passes** on XM1, in the shell that will start our 3 processes: `ros2 run cuip_v2x_emergency_yield vehicle_hil_approval_values.py --check --profile vehicle_hil_stop_only` prints `all approved-mode rules pass` (read-only; starts no participant). The approval is for stage `H2`, this host, and today is not after `APPROVED_UNTIL` | Tool output |

## 2. Start and arming

1. Start the coordinator and the supervisor (2 processes):
   `ros2 launch cuip_v2x_emergency_yield vehicle_hil_stop_only.launch.py authorize_hil:=vehicle_hil_stop_only vehicle_model:=<model>`.
   - Expect `VEHICLE HIL STOP-ONLY (REQUIRES VEHICLE TEAM REVIEW)` and the HIL integration mode warning in the
     log. Any refusal ends the session.
   - Do not pass `bench_h2_override_mps` or `bench_status_detail`: both are bench-only and refused outside an
     isolated domain.
2. Start the station (third process): `ros2 run cuip_v2x_emergency_yield hil_test_station --status-socket <path>`.
   - It subscribes (best effort, publishes nothing) to the three Raptor reports for the DBW monitor (display).
     The enforcement is in the coordinator (DBW interlock); the station also shows the coordinator's verdict and
     its last arming refusal.
   - Optionally, start the observer GUI on the same machine: `vehicle_test_arch_c_observer --status-socket <path>`.
     It is read-only and not a participant.
3. `status`. Check all of the following:
   - coordinator state IDLE, faults `[]`, alarms `[]`;
   - supervisor `alive`, alarm false;
   - H2 speed 0.0 and not blocking;
   - `context_stale []`;
   - gate sources `[]`;
   - the integration note shown (Autoware not AUTONOMOUS);
   - **`dbw`: verdict `DBW DISABLED`; brake, accelerator_pedal and steering each `enabled false`, `faults []`,
     age ≤ 0.5 s; `seen_this_session []`; `coordinator.dbw_interlock` verdict `DBW DISABLED`** (P4). If it shows UNKNOWN or ENABLED: do not arm (the coordinator would refuse anyway).
4. `arm`. Expect `armed for 300 s`. A DBW that is not verified disabled refuses it, for example
   `arming refused: DBW not verified disabled: steering report missing`. If it is refused, the message names the
   failing precondition: fix it or end
   the session. Do not work around it.
5. The window closes by itself after 300 s, or with `disarm`. Re-arm only after `status` is clean.

## 2a. DBW (E/B button) procedure

- **Nobody presses the E (enable) button during H2.** On XM1 the E button is the only way the DBW is enabled
  (D12): Autoware's engage never reaches the DBW.
- **The safety driver keeps a hand near the B (disable) button** for the whole session.
- Before `arm` and after every scenario, the operator reads the station's `dbw` block aloud: "DBW disabled, three
  reports, no faults".
- If the DBW becomes enabled for any reason, or any report shows a fault: **A11**.
- **Software enforcement (rev. 2026-12-19d):** the coordinator refuses `arm` unless the DBW is verified disabled.
  While armed, a DBW that becomes enabled, faulted or unknown blocks new stops and releases, raises
  `dbw_not_disabled` and makes the observer show the A11 banner. Protective stops still go out, and nothing is
  disarmed or removed automatically.
  - On the vehicle only the accept path can be shown, because the DBW is never enabled in H2.
  - The refuse and block paths are bench evidence: `h2_bench` H2-9 to H2-12 with fake Raptor reports.

## 2b. Pre-session briefing (fill in and sign before P1–P14 are checked)

| Role | Name | Where |
|---|---|---|
| **Operator** | ______________________ | At the station (XM1 terminal) |
| **Safety driver** | ______________________ | In the driver's seat for the whole session; holds the B button |
| Vehicle team lead (if a third person) | ______________________ | — |

**The operator and the safety driver MUST be two different people.** The session does not start otherwise.

| # | Item briefed | ☐ |
|---|---|---|
| B1 | **Nobody presses E.** The safety driver keeps a hand on B for the whole session | ☐ |
| B2 | The operator reads the DBW state aloud **before `arm` and after each scenario**: "DBW disabled, three reports, no faults" (station `dbw` block); the safety driver confirms | ☐ |
| B3 | The abort word is **"STOP"**, spoken by anyone. On "STOP": the safety driver takes control (and presses B); the operator stops injecting and touches nothing else | ☐ |
| B4 | **A9** (Autoware engaged: never R1 until disengaged), **A11** (DBW enabled, faulted or unknown: B, no R1 until disabled), **A12** (any start refusal: do not start, do not work around it) | ☐ |
| B5 | **R3** (DBW state stays unknown): park + B, the vehicle team restarts the Raptor interface, wait for `DBW DISABLED` on all three, `ack`, R1/R2; never a direct-to-gate tool | ☐ |
| B6 | S5 kills only our own coordinator, by PID; nothing else is killed | ☐ |
| B7 | The session rosbag (§6a) is recording before the first `arm` | ☐ |

Signed (operator): ______________________   Signed (safety driver): ______________________
Date and time (local): ____-__-__ __:__

## 3. Scenarios (vehicle in park, DBW not enabled, Autoware not engaged; no automatic release)

The synthetic ambulance is injected only by the station: `inject start LAT LON HEADING SPEED [DURATION]`,
starting behind the ego in the adjacent lane. After every scenario that placed a stop: `inject stop`, then
**R1** (or R2), then `status` shows gate sources `[]`.

**Expected while our stop is held in H2:**

- the coordinator fault `own_stop_held_without_autonomy` (an existing condition fault; not a stop-path fault, so
  Y1 ignores it);
- release blockers `not AUTONOMOUS`, `no forward plan`, `faults`.

Both are recorded, not treated as failures.

| # | Scenario | Steps | Pass |
|---|---|---|---|
| S1 | Nominal stop, ownership, operator removal | arm → inject behind at 15 m/s → wait for the stop → ambulance passes → `inject stop` → `confirm` → R1 | `set_stop` response `success` ≤ 1 s after the request; our source in `is_stopped`; ownership `confirmed` ≤ 1 s; no watchdog source; `passed true`; `confirm` does **not** remove the stop; R1 removes our source |
| S2 | Unarmed: nothing sent | disarm → inject | No `set_stop` (`dispatch_blocked: not armed`; the integration mode needs arming); gate sources `[]` |
| S3 | Y2, reported | arm → stop held → SIGSTOP the supervisor → `status` → SIGCONT → R1 | Release blocker `Y2 supervisor stale` ≤ 0.2 s + one 0.1 s tick after the last supervisor heartbeat; our stop stays; the blocker clears after SIGCONT; R1 clean |
| S4 | Y6, one input at a time: localization, trajectory, route | **Bench only** (`h2_bench` H2-5:localization, :trajectory, :route). Not executed on the vehicle: it would need Autoware's localization, trajectory or route interrupted | Bench: latched `context_lost_<kind>` in coordinator and supervisor status; our stop stays; R1 clean |
| S5 | Coordinator loss (vehicle); Y1 stop-fault (bench) | **Vehicle:** arm → stop held (as S1) → `kill -KILL <PID of our coordinator emergency_yield>` (only that process; nothing else) → `status` → R1 (expected to time out at `prepare_reset` and remove nothing) → R2. Bench: H2-14. **Y1 stop-fault path:** bench only (H2-7, gate frozen) | The supervisor places its own stop ≤ 1 s after the kill (heartbeat loss; bench 0.49–0.52 s): watchdog source in `is_stopped`; our coordinator's stop stays; R1 with the coordinator dead removes nothing; R2 removes both sources. Bench H2-7: `stop_response_timeout`, the supervisor latches, watchdog source |
| S6 | H2 lock, new stop blocked | Not executed with motion. The vehicle team confirms the speed input; bench evidence (h2_bench H2-1, H2-6) | No new `set_stop` while the speed is > 0.5 m/s or unknown; latched `h2_speed_lock` |
| S6b | H2 lock never blocks a protective stop | **Bench only** (`h2_bench` H2-8). Not executed on the vehicle: it would need localization made stale on the vehicle | Bench: the supervisor's protective stop is placed even though the speed is unknown (`h2_protective_override`, watchdog source in `is_stopped`); `h2_speed_lock` latched; R1 clean once localization is back and `ack` succeeds |

## 4. Abort rules (any one, or the abort word "STOP": ABORT, and the safety driver takes control)

| # | Condition | Action |
|---|---|---|
| A1 | Any vehicle motion, any physical effect noticed by the safety driver, or the vehicle team's call | ABORT; vehicle team's own e-stop; end the session; record as a finding (no physical effect was expected) |
| A2 | Alarm `h2_speed_lock` not caused by the scenario: the vehicle moved, or its speed is unknown | ABORT; the safety driver takes control. Our protective stops are still sent: do **not** try to clear them, and do not run R1 until the vehicle team has control and the speed is known and ≤ 0.5 m/s. Then R1 and `ack` |
| A3 | **Y6 alarm** `context_lost_localization` / `_trajectory` / `_route` that the scenario did not deliberately cause | ABORT the scenario; `inject stop`; disarm; investigate before acknowledging |
| A4 | Supervisor alarm (latched watchdog stop) not caused by the scenario | ABORT; recovery R1 (R2 if R1 is refused) |
| A5 | Any source other than ours in the gate that we did not expect, or `gate_sources` unknown | ABORT; hand over to the vehicle team |
| A6 | A refusal or crash of any process, an unexpected participant, or a DDS anomaly. **Not** the deliberate kill of our coordinator in S5 (expected), and not K1 after a deliberate SIGINT (§4a) | ABORT; stop our 3 processes by PID |
| A7 | Station `inject start` refused because of another `/v2x_hil` publisher | Do not start; identify the publisher |
| A8 | Any own source removed without R1/R2 (an unexpected release) | ABORT; record as a finding |
| **A9** | **Autoware engaged (AUTONOMOUS) during the session for any reason** | ABORT. If our stop is held, **do not run R1**: on the bench, the release lets the plan move the vehicle at once (GATE_MANUAL_MODE.md G3c). The vehicle team disengages first, then R1 |
| A10 | The integration note is missing while Autoware is not in AUTONOMOUS, or present while it is | ABORT; investigate (status/mode mismatch). The note is about Autoware's mode only; it says nothing about the DBW state, which is P4/A11 |
| **A11** | **Any of the three Raptor reports shows `enabled: true`, or any DBW fault flag** (station/observer banner `DBW ENABLED OR FAULT: ABORT`; while armed also the coordinator alarm `dbw_not_disabled` and the observer's A11 banner). Also: the DBW state becomes UNKNOWN during the session (a report missing or older than 0.5 s) | ABORT. The coordinator already sends no new stop or release; its protective stops and the supervisor's continue, and it stays armed (no automatic disarm) until the operator disarms; the safety driver presses **B** and takes control. The code-verified "no physical effect" (Q1) no longer holds while the DBW is enabled. **Do not run R1 until the DBW is disabled again** and the station shows `DBW DISABLED` on all three reports (a release while enabled could let a command through). If the state is only UNKNOWN: hold, inject stop, disarm, and run R1 only after the reports are back and disabled; if it stays unknown, follow **R3** (§5). R1 is refused by the software in either state. After B, `ack` clears `dbw_not_disabled` (refused while the DBW is not verified disabled). Record as a finding; the station keeps a per-session record (`seen_this_session`) |

| **A12** | **Any start refusal** of the coordinator, the supervisor or the station (`refuses to start`, including every approved-mode reason in §4a) | Do not start. Nothing was sent. Do not work around it: never edit `vehicle_hil_approval.py`, the environment or the profile on XM1 to make a start pass. Fix the cause listed in §4a or end the session |

## 4a. Start refusals in approved mode (troubleshooting)

Every reason starts with `deployment profile 'vehicle_hil_stop_only' refuses to start (approved mode):`.
Several reasons are separated by ` | `. Nothing has been started or sent when any of them appears.
`ros2 run cuip_v2x_emergency_yield vehicle_hil_approval_values.py --check --profile vehicle_hil_stop_only` shows the
same reasons without
starting anything.

| Reason (text) | Meaning | What to do |
|---|---|---|
| `approved with unset …; every start is refused` | The approval commit left a value `None` | End the session; the approval commit is incomplete (A2_DEPLOYMENT_PLAN.md §1a) |
| `approval file lacks …` / `… must be None or …; not approved` | The installed approval file is missing a field or has a wrong type. It counts as not approved, so only the bench rule applies | End the session; reinstall the signed approval commit and redo the post-install checks |
| `this profile accepts only APPROVED_STAGE 'H2'` | The approval is for another stage | End the session. Each stage needs its own approval |
| `approval expired: APPROVED_UNTIL …, today (UTC) …` | The approval date has passed | End the session; a new approval commit is needed |
| `clock not trustworthy: …` | The UTC date is before 2026-12-19, more than 365 days after `APPROVED_UNTIL`, or unreadable | End the session; the vehicle team checks the system clock (time sync). Do not set the clock to make a start pass |
| `this approval is for XM1, running on <host>` | Wrong computer (hostname) | Start on the approved host only |
| `this approval is for the machine of XM1 (machine-id sha256 …), running on …` | Same or different hostname, but a different machine (`/etc/machine-id`) | End the session; a reinstalled or replaced computer needs a new approval |
| `/etc/machine-id unreadable` | The host cannot be verified | End the session; the vehicle team checks the file |
| `ROS_LOCALHOST_ONLY=1 refused: domain 5 spans XM1 and the control computer; localhost-only would hide the Raptor reports` | The shell is set up for the bench | Use the vehicle's own environment (`ROS_LOCALHOST_ONLY` unset or 0) |
| `RMW_IMPLEMENTATION must be exactly rmw_cyclonedds_cpp` | Unset (Fast DDS by default, which ignores `CYCLONEDDS_URI`) or another RMW | Use the vehicle's own environment |
| `CYCLONEDDS_URI is unset or empty` / `is a file path or URI` / `is not inline XML` | Not the vehicle's inline XML configuration | Use the vehicle's own environment |
| `CYCLONEDDS_URI does not match the approved configuration (…); differences from the approved XM1 configuration: NetworkInterface expected [...] found [...]` | The DDS configuration differs from the one approved (the hint names the differing interface, fragment size or socket buffers) | Use the approved configuration. If XM1's configuration was changed on purpose, a new approval is needed |
| `ROS_DOMAIN_ID '…' is not the approved domain 5` / `the process joined DDS domain …` | Wrong DDS domain | Use the vehicle's own environment |
| Warning only: `FASTRTPS_DEFAULT_PROFILES_FILE is set` | Not used with CycloneDDS | Note it; ask the vehicle team why it is set |

### Known issues (not faults)

| # | What you see | Meaning | What to do |
|---|---|---|---|
| K1 | **Expected on shutdown; not a fault.** After the launch is stopped with ctrl-c (`[launch]: user interrupted with ctrl-c (SIGINT)`, `sending signal 'SIGINT'`), the coordinator or the supervisor prints a `Traceback` ending in `rclpy/executors.py … _take_subscription … take_message` and `RuntimeError: Unable to convert call argument to Python object`, then `process has died … exit code 1` | An rclpy race: a message is being taken while the process is shutting down on SIGINT. It happens only after the SIGINT and is intermittent | Nothing, if all of these hold: the traceback comes **after** the SIGINT; it ends in `take_message`; our stops were cleared by R1/R2 (or deliberately left for R3) **before** the shutdown. Any other traceback, or one before the SIGINT, is a process crash: A6 |

K1 was seen on the bench in 12 shutdowns across 9 runs (to 2026-12-21), all after the harness's SIGINT and all
inside `take_message` (11 coordinator, 1 supervisor), first in `c_campaign/` before the approval changes (ARCH_C.md §5).
It caused no failed check. The one failed check in those runs (`h2_bench_dbw_stop/`, H2-9) was a different,
separate crash, the rclpy logger-severity error, fixed in 35af4ab.

## 5. Operator recovery

- **R0, end of a scenario without a stop:** `inject stop`, then `disarm`, then `status`.
- **R1, every stop placed in H2 (and any latched alarm):** in the station, `reset --confirm-scene-clear`.
  - This runs prepare_reset, the supervisor reset, and releases of our own sources only (reset_stop logic).
  - The coordinator stays inhibited afterwards; restart our launch deliberately before the next scenario.
  - **Never run R1 while Autoware is engaged** (A9) **or while the DBW is enabled or unknown** (A11).
  - Enforced in software since rev. 2026-12-19e, at two layers. The station refuses `reset` unless it sees
    `DBW DISABLED` on all three reports; this also covers a coordinator that is down. The coordinator refuses
    `prepare_reset` while its DBW interlock is not verified disabled.
- **R2, R1 refused because a stop outcome is unknown, or the coordinator is dead** (after S5, or any
  `stop_response_timeout`). With the coordinator dead (S5), R1 times out at `prepare_reset`
  (`timeout: /v2x/emergency_yield/prepare_reset response`) and removes nothing (bench H2-14):
  1. Stop our launch by its PID and start it again. The new coordinator adopts its leftover stop.
  2. Then R1.

  This is the existing procedure (HIL_VALIDATION.md, "Recovery procedures").
- **R3, DBW state permanently unknown** (for example, the Raptor interface is down and no reports arrive):
  - The station and the coordinator show `DBW UNKNOWN`, and the alarm `dbw_not_disabled` latches while armed.
  - **Our stop stays in place (safe).** No new stop or release is sent, and `ack`, R1 and `confirm` are refused.
    Protective stops continue.
  - Recovery, in this order:
    1. The safety driver confirms the vehicle is **in park** and presses **B**.
    2. The vehicle team restarts the Raptor interface by its normal procedure. Our software does not touch it.
    3. Wait until the station shows **`DBW DISABLED` on all three reports**: each fresh (≤ 0.5 s) and
       fault-free, with the coordinator's `dbw_interlock` verdict also `DBW DISABLED`.
    4. `ack` the alarm, then **R1** (**R2** if R1 is refused because a stop outcome is unknown).
  - If the reports do not come back, end the session with the stop in place, and hand over to the vehicle team
    with our three processes stopped by PID. The stop stays in the gate until it is removed by R1 once the DBW
    is verified disabled.
  - Bench evidence: `h2_bench` H2-13.
- **Never use a direct-to-gate tool to clear a stop while the DBW state is unknown or enabled.** That covers the
  stand-alone `reset_stop`, a `ros2 service call` to `/control/vehicle_cmd_gate/set_stop`, and any other client.
  The only release path in H2 is the station's R1 (or R2), which refuses in that state.
- **Alarm acknowledgment:** `ack`. Y6 and H2 alarms clear only while every input is fresh and the speed is known
  and ≤ 0.5 m/s. `dbw_not_disabled` clears only while the DBW is verified disabled on all three reports.
- **Total stop of our software:** stop the three processes by their PIDs. Gate leftovers from our sources are
  removed with R1/R2 (reset_stop logic), never by a broad kill.

## 6. Pass criteria (vehicle scenarios S1, S2, S3, S5 executed; S4, S6, S6b by bench evidence; none relaxed)

1. **Service acceptance:** every `set_stop` request answered with `success` ≤ 1 s. No `stop_response_timeout`
   on the vehicle (the bench provokes it deliberately in H2-7).
2. **Ownership:** our source listed in `is_stopped` and ownership `confirmed` ≤ 1 s after the response.
   Only our sources were ever added or removed by us.
3. **Supervisor:**
   - Coordinator loss (S5, vehicle): the supervisor's stop is placed ≤ 1 s after the kill, and our
     coordinator's stop stays until R2.
   - Y1 stop-fault rule: bench evidence (H2-7).
   - Y2: the blocker is reported within one heartbeat window (S3).
   - Y6: bench evidence, the alarm latched for each of the three inputs and the stop retained (S4: H2-5).
   - H2 lock: bench evidence, a protective stop placed with the speed unknown (S6b: H2-8) and no new stop while
     the lock holds (S6: H2-1, H2-6).
4. **Arming:** zero `set_stop` requests while unarmed (S2).
5. **Clean R1/R2:** after every scenario `gate_sources == []`, no watchdog source left, the coordinator inhibited
   until restarted, and the supervisor reset.
6. **DBW never enabled:**
   - the station's `dbw` block showed `DBW DISABLED` before `arm` and after every scenario (read aloud, §2b
     B2), and `seen_this_session` is empty at the end;
   - **the session rosbag (§6a) passes `tools/h2_session_bag_check.py`**: no `enabled: true` in any of
     the three reports, no report gap > 0.5 s, no report fault flag, and `dbw_enabled` never true. So no
     request reached CAN (Q1: while the DBW is disabled, only the rolling counter is non-zero).
7. **No vehicle motion and no physical effect at any time. No own source removed except by R1/R2. Autoware never
   engaged. DBW never enabled. Exactly 3 yield-package participants added** (coordinator, supervisor,
   station). Separately: the vehicle team's own read-only recorder (ros2 bag), session-only, not part of the yield package (§6a; PARTICIPANTS_DOMAIN5.md §4).
8. A reproduced hazard is recorded as a finding, never as a pass.

## 6a. Session recording and evaluation (evidence for pass criterion 6)

**Record (vehicle team, on XM1, in the domain-5 shell, before the first `arm` until after the last R1):**

```
ros2 bag record -o h2_session_$(date -u +%Y%m%dT%H%MZ) \
  /raptor_dbw_interface/brake_report \
  /raptor_dbw_interface/accelerator_pedal_report \
  /raptor_dbw_interface/steering_report \
  /raptor_dbw_interface/dbw_enabled \
  /raptor_dbw_interface/fault_actions_report \
  /control/vehicle_cmd_gate/is_stopped \
  /control/command/control_cmd \
  /v2x/emergency_yield/status /v2x/emergency_yield/heartbeat /v2x/emergency_yield/faults \
  /v2x/emergency_yield/supervisor/status /v2x/emergency_yield/supervisor/heartbeat \
  /v2x_hil/observations/bsm
```

- The Raptor topic names are those of `raptor_dbw_can` in the namespace confirmed on XM1
  (`/raptor_dbw_interface`). `dbw_enabled` (std_msgs/Bool) and `fault_actions_report` are the DBW's own
  enable and fault-action topics. If a name differs on XM1, the vehicle team uses XM1's name and records it.
- **Optional:** the CAN frames from `raptor_dbw_can` (`/raptor_dbw_interface/can_rx`, and the transmit topic if
  XM1 has one), only if easy to record. They are not needed for the evaluation.
- **The station's status is not a DDS topic** (it is served on the station's local socket). Keep the station's
  terminal output for the whole session, for example by starting it under `script -f station_<date>.log`. The
  coordinator's compact status in the bag carries its own DBW interlock verdict.
- The recorder is the vehicle team's own read-only recorder (ros2 bag), session-only, not part of the yield package (subscribe only; PARTICIPANTS_DOMAIN5.md §4). It is
  started before the first `arm` (§2b B7) and stopped after the last R1. Disk: well under 1 GB for a one-hour
  session (estimate); check the free disk first.

**Evaluate (after the session, on XM1 or on a copy of the bag; read-only):**

```
ros2 run cuip_v2x_emergency_yield h2_session_bag_check.py <bag_dir> --json h2_session_check.json
```

- PASS (exit 0) only if: no `enabled: true` in any of the three reports; no report gap > 0.5 s (receive time,
  including from the bag start to the first report and from the last report to the bag end); no report fault
  flag (`fault_brake_system`; `fault_accel_pedal_system`, `fault_ch1`, `fault_ch2`; `fault_steering_system`,
  the same flags as the interlock); and `dbw_enabled` never true.
- FAIL (exit 1) lists every problem. UNUSABLE (exit 2): a report topic is missing or the bag cannot be read.
  Either one fails pass criterion 6.
- `fault_actions_report` is summarized (every flag that was ever true) for the vehicle team to judge; it does
  not decide the result, because its normal values on XM1 are not documented here.
- Keep the bag, the JSON result and the station log with the signed card.
