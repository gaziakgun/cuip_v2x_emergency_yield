# H2 test card: software integration on the real gate. Architecture C, `vehicle_hil_stop_only`. DRAFT

**REQUIRES VEHICLE TEAM REVIEW — not deployable until approved. DRAFT for review; not an authorization.**

Revision 2026-12-19b:

- **H2 is a SOFTWARE INTEGRATION test, not a braking test.** It runs on the real gate in domain 5, with the
  vehicle in park and in MANUAL (Autoware not engaged). No physical effect is expected.
- B-A is resolved by the HIL integration mode (`hil_trigger_without_autonomous`, yield f8c0cf6).
- S1, S3, S4, S5 and S6b are unblocked.
- The physical brake effect moves to the new stage **H2b** (ARCH_C.md §8).
- The gate behaviour outside AUTONOMOUS was measured on the bench: GATE_MANUAL_MODE.md.

Until the vehicle team approves (`deployment.VEHICLE_HIL_APPROVED = False`), every step below refuses to run
outside an isolated bench domain. The card describes what a reviewed H2 session would be.

- **Purpose:** show that C's software integrates correctly with the vehicle's real `vehicle_cmd_gate`:
  - the stop request is accepted, our own source is listed and ownership is confirmed;
  - only our own source is placed and removed;
  - explicit arming, Y1, Y2, Y6 and the H2 lock behave as on the bench;
  - R1/R2 leave the gate clean.
- **HIL integration mode.** The profile sets `hil_trigger_without_autonomous: true`.
  - An **armed** encounter from the reserved synthetic station `0xF0000001` may trigger the stop while Autoware
    is not in AUTONOMOUS.
  - The status and the log say: "HIL integration mode: AUTONOMOUS not required; no physical effect expected while
    not engaged".
  - Everything else is unchanged: the arming window, the H2 lock, the authority (`set_stop` only), and the
    release rules. A release still needs AUTONOMOUS, so in H2 only the operator's R1/R2 removes a stop.
- **H2 never engages AUTONOMOUS.** Every scenario ends at "stop placed and ownership confirmed"; the operator
  clears it with R1 (or R2).
  - The automatic release path is H3.
  - The physical effect of our stop is H2b.
  - Reasons: engaging with a forward plan turns the test into a moving test, and a brake-pedal hold would likely
    trigger the DBW override.
- **H2 lock principle:** the lock blocks *starting* new behaviour (a new stop, any release) while the speed is
  above 0.5 m/s or unknown. It never blocks a protective stop. Either way the alarm `h2_speed_lock` is raised and
  abort rule A2 applies.
- **Not in scope:** any physical braking effect (H2b), moving tests and the automatic release (H3), pull-over,
  velocity limits, routes, operation-mode changes.
- **Open:** D1 and D3 remain unresolved physical actuation concerns, and F6, F7 and F11 remain open (ARCH_C.md).
  Publisher identity validation is not resolved.

## 1. Preconditions (all must be true; record each)

| # | Precondition | Evidence |
|---|---|---|
| P1 | Vehicle team approval of this card, of PARTICIPANTS_DOMAIN5.md, of GATE_MANUAL_MODE.md and of the profile revision (commit id) | Signed record |
| P2 | **D1/D3 disposition** by the vehicle team for H2, at least the answers to GATE_MANUAL_MODE.md Q1, Q2 and Q4: with Autoware not in control, whether the DBW consumes the gate's command at all, and whether engaging with a stop listed is possible | Written disposition |
| P3 | **Even though no physical effect is expected:** vehicle stationary, **in park**, parking brake applied, wheels chocked; **safety driver in the seat** for the whole session; area clear | Checklist |
| P4 | Autoware in the configuration the vehicle team approved for H2, **in MANUAL / not engaged (not AUTONOMOUS) for the whole session**. No Autoware, Raptor, CAN or DDS configuration changed by this project | Vehicle team |
| P5 | Exactly 3 new participants planned (coordinator, supervisor, station), per PARTICIPANTS_DOMAIN5.md; the coordinator publishes the compact status only (detailed status off) | Pre-session graph snapshot |
| P6 | Localization, trajectory and route are published and fresh (Y6 needs all three seen fresh before arming) | `status`: `context_stale == []` |
| P7 | `vehicle_cmd_gate` `is_stopped` comes from a single trusted publisher and lists no source | `status`: `gate_sources == []` |
| P8 | No other publisher on `/v2x_hil/observations/*` | Station refuses `inject start` otherwise |
| P9 | Abort means agreed and briefed: verbal "ABORT", the safety driver takes control, and the vehicle team's own e-stop | Briefing record |
| P10 | Rehearsed on the bench with the same commit, profile and station, with the plant **not** in AUTONOMOUS (`ARCH_C_PLANT_MODE=STOP`; validation `h2_bench_integ/`) | Bench log |
| P11 | Decided 2026-12-19: option (a), no automatic release in H2 | This card |
| P12 | **HIL integration mode visible:** after `arm`, `status` shows the integration note (station and observer) | Station output |

## 2. Start and arming

1. Start the coordinator and the supervisor (2 processes):
   `ros2 launch cuip_v2x_emergency_yield vehicle_hil_stop_only.launch.py authorize_hil:=vehicle_hil_stop_only vehicle_model:=<model>`.
   - Expect `VEHICLE HIL STOP-ONLY (REQUIRES VEHICLE TEAM REVIEW)` and the HIL integration mode warning in the
     log. Any refusal ends the session.
   - Do not pass `bench_h2_override_mps` or `bench_status_detail`: both are bench-only and refused outside an
     isolated domain.
2. Start the station (third process): `ros2 run cuip_v2x_emergency_yield hil_test_station --status-socket <path>`.
   - Optionally, start the observer GUI on the same machine: `vehicle_test_arch_c_observer --status-socket <path>`.
     It is read-only and not a participant.
3. `status`. Check all of the following:
   - coordinator state IDLE, faults `[]`, alarms `[]`;
   - supervisor `alive`, alarm false;
   - H2 speed 0.0 and not blocking;
   - `context_stale []`;
   - gate sources `[]`;
   - the integration note shown (Autoware not AUTONOMOUS).
4. `arm`. Expect `armed for 300 s`. If it is refused, the message names the failing precondition: fix it or end
   the session. Do not work around it.
5. The window closes by itself after 300 s, or with `disarm`. Re-arm only after `status` is clean.

## 3. Scenarios (vehicle in park, Autoware not engaged; no automatic release)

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
| S4 | Y6, one input at a time: localization, trajectory, route | arm → stop held → the vehicle team interrupts one input (agreed method) → `status` → restore → R1 | Latched `context_lost_<kind>` in coordinator and supervisor status; our stop stays; R1 clean (abort rule A3 applies to the scenario, deliberate) |
| S5 | Y1 | arm → make the coordinator's stop service unavailable or late before the stop request (bench: gate freeze; vehicle: only with the vehicle team's method, else skip) → R2 | Coordinator fault `stop_response_timeout`; the supervisor latches its own stop (Y1 / stop-fault rule); watchdog source in `is_stopped`. R1 is refused while the stop outcome is unknown (by design); R2 clean |
| S6 | H2 lock, new stop blocked | Not executed with motion. The vehicle team confirms the speed input; bench evidence (h2_bench H2-1, H2-6) | No new `set_stop` while the speed is > 0.5 m/s or unknown; latched `h2_speed_lock` |
| S6b | H2 lock never blocks a protective stop | Vehicle in park: arm → stop held → the vehicle team makes localization stale (agreed method; speed unknown) → `h2_speed_lock` → SIGSTOP the coordinator → SIGCONT → R1. Bench evidence H2-8 | The supervisor's protective stop is placed even though the speed is unknown (`h2_protective_override`, watchdog source in `is_stopped`); `h2_speed_lock` latched; R1 clean once localization is back and `ack` succeeds |

## 4. Abort rules (any one: ABORT, and the safety driver takes control)

| # | Condition | Action |
|---|---|---|
| A1 | Any vehicle motion, any physical effect noticed by the safety driver, or the vehicle team's call | ABORT; vehicle team's own e-stop; end the session; record as a finding (no physical effect was expected) |
| A2 | Alarm `h2_speed_lock` not caused by the scenario: the vehicle moved, or its speed is unknown | ABORT; the safety driver takes control. Our protective stops are still sent: do **not** try to clear them, and do not run R1 until the vehicle team has control and the speed is known and ≤ 0.5 m/s. Then R1 and `ack` |
| A3 | **Y6 alarm** `context_lost_localization` / `_trajectory` / `_route` that the scenario did not deliberately cause | ABORT the scenario; `inject stop`; disarm; investigate before acknowledging |
| A4 | Supervisor alarm (latched watchdog stop) not caused by the scenario | ABORT; recovery R1 (R2 if R1 is refused) |
| A5 | Any source other than ours in the gate that we did not expect, or `gate_sources` unknown | ABORT; hand over to the vehicle team |
| A6 | A refusal or crash of any process, an unexpected participant, or a DDS anomaly | ABORT; stop our 3 processes by PID |
| A7 | Station `inject start` refused because of another `/v2x_hil` publisher | Do not start; identify the publisher |
| A8 | Any own source removed without R1/R2 (an unexpected release) | ABORT; record as a finding |
| **A9** | **Autoware engaged (AUTONOMOUS) during the session for any reason** | ABORT. If our stop is held, **do not run R1**: on the bench, the release lets the plan move the vehicle at once (GATE_MANUAL_MODE.md G3c). The vehicle team disengages first, then R1 |
| A10 | The integration note is missing while Autoware is not in AUTONOMOUS, or present while it is | ABORT; investigate (status/mode mismatch) |

## 5. Operator recovery

- **R0, end of a scenario without a stop:** `inject stop`, then `disarm`, then `status`.
- **R1, every stop placed in H2 (and any latched alarm):** in the station, `reset --confirm-scene-clear`.
  - This runs prepare_reset, the supervisor reset, and releases of our own sources only (reset_stop logic).
  - The coordinator stays inhibited afterwards; restart our launch deliberately before the next scenario.
  - **Never run R1 while Autoware is engaged** (A9).
- **R2, R1 refused because a stop outcome is unknown** (after S5, or any `stop_response_timeout`):
  1. Stop our launch by its PID and start it again. The new coordinator adopts its leftover stop.
  2. Then R1.

  This is the existing procedure (HIL_VALIDATION.md, "Recovery procedures").
- **Alarm acknowledgment:** `ack`. Y6 and H2 alarms clear only while every input is fresh and the speed is known
  and ≤ 0.5 m/s.
- **Total stop of our software:** stop the three processes by their PIDs. Gate leftovers from our sources are
  removed with R1/R2 (reset_stop logic), never by a broad kill.

## 6. Pass criteria (all scenarios executed; none relaxed)

1. **Service acceptance:** every `set_stop` request answered with `success` ≤ 1 s. No `stop_response_timeout`
   except in S5.
2. **Ownership:** our source listed in `is_stopped` and ownership `confirmed` ≤ 1 s after the response.
   Only our sources were ever added or removed by us.
3. **Supervisor:**
   - Y1: the supervisor's stop is placed ≤ 1 s after the fault report (S5).
   - Y2: the blocker is reported within one heartbeat window (S3).
   - Y6: the alarm latched for each of the three inputs, and the stop retained (S4).
   - H2 lock: a protective stop is placed with the speed unknown (S6b); no new stop while the lock holds (S6
     bench evidence).
4. **Arming:** zero `set_stop` requests while unarmed (S2).
5. **Clean R1/R2:** after every scenario `gate_sources == []`, no watchdog source left, the coordinator inhibited
   until restarted, and the supervisor reset.
6. The vehicle team confirms from the DBW command log that no actuation reached the DBW.
7. **No vehicle motion and no physical effect at any time. No own source removed except by R1/R2. Autoware never
   engaged. Exactly 3 participants added.**
8. A reproduced hazard is recorded as a finding, never as a pass.
