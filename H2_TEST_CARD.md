# H2 test card (stationary): Architecture C, `vehicle_hil_stop_only`. DRAFT

**REQUIRES VEHICLE TEAM REVIEW — not deployable until approved. DRAFT for review; not an authorization.**

Revision 2026-12-19:

- P11 decided as option (a): no automatic release in H2.
- H2 lock principle applied.
- Coordinator status split into a compact and a detailed topic.
- Bench finding H2-0 recorded as **blocker B-A** (§1).

Until the vehicle team approves (`deployment.VEHICLE_HIL_APPROVED = False`), every step below refuses to run
outside an isolated bench domain. The card describes what a reviewed H2 session would be.

- **Purpose:** show, with the vehicle **stationary**, that C's single stop writer places its own stop source in the
  real command gate and confirms ownership of it:
  - after explicit arming;
  - with Y1, Y2 and Y6 active;
  - with no new stop started while the vehicle moves.

  The operator then removes the stop with **R1**. In H2 no scenario ends with an automatic release.
- **H2 does not engage AUTONOMOUS.** Each scenario ends at "stop placed and ownership confirmed". The operator
  then clears it with R1.
- **Automatic release path: deferred to H3** (low speed, closed course). This covers the coordinator's
  operator-confirmed release, which needs AUTONOMOUS, a forward plan and a SET route. It is deferred because:
  - Engaging AUTONOMOUS with a forward plan turns H2 into a moving-test risk: a release, or any fault in the
    release path, would let the plan move the vehicle.
  - Holding the vehicle with the brake pedal while AUTONOMOUS is engaged would likely trigger the DBW
    override anyway, so the test would not show the release path it was meant to show.

  Y2 (release needs a fresh supervisor heartbeat) is therefore shown in H2 only as a *reported* release
  blocker. That it actually prevents a release is shown on the bench (F10: 0/10 releases with the supervisor
  missing) and is re-shown in H3.
- **H2 lock principle:** a safety lock blocks *starting* new behaviour. It never blocks an action that makes
  the vehicle safer. When the speed is above 0.5 m/s or unknown:
  - a new, test-initiated stop and every release are blocked;
  - the supervisor's protective stops, and the coordinator's reassertion of a stop it already placed, are
    always sent.

  In both cases the alarm `h2_speed_lock` is raised and abort rule A2 applies.
- **Not in scope:** moving tests and the automatic release (H3), pull-over, velocity limits, routes,
  operation-mode changes.
- **Open:** D1 and D3 remain unresolved physical actuation concerns, and F6, F7 and F11 remain open (ARCH_C.md).

## 1. Preconditions (all must be true; record each)

| # | Precondition | Evidence |
|---|---|---|
| P1 | Vehicle team approval of this card, of PARTICIPANTS_DOMAIN5.md, and of the profile revision (commit id) | Signed record |
| P2 | **D1/D3 disposition** by the vehicle team for a stationary test (physical actuation path), including how the stop source maps to the DBW at standstill **outside AUTONOMOUS** | Written disposition |
| P3 | Vehicle stationary, in park, parking brake applied, wheels chocked; safety driver in the seat; area clear | Checklist |
| P4 | Autoware in the configuration the vehicle team approved for H2, **not engaged (not AUTONOMOUS)**. No Autoware, Raptor, CAN or DDS configuration changed by this project | Vehicle team |
| P5 | Exactly 3 new participants planned (coordinator, supervisor, station), per PARTICIPANTS_DOMAIN5.md; the coordinator publishes the compact status only (detailed status off) | Pre-session graph snapshot |
| P6 | Localization, trajectory and route are published and fresh (Y6 needs all three seen fresh before arming) | `status` in the station (`context_stale == []`) |
| P7 | `vehicle_cmd_gate` `is_stopped` comes from a single trusted publisher and lists no source | `status`: `gate_sources == []` |
| P8 | No other publisher on `/v2x_hil/observations/*` | Station refuses `inject start` otherwise |
| P9 | Abort means agreed and briefed: verbal "ABORT", the safety driver takes control (brake), and the vehicle team's own e-stop | Briefing record |
| P10 | Rehearsed on the bench with the same commit, profile and station (validation `h2_bench.py`, this card's S1–S6b) | Bench log |
| P11 | **Decided 2026-12-19, option (a):** H2 does not engage AUTONOMOUS. No automatic release in H2; S1 ends at "stop placed and ownership confirmed"; the operator clears it with R1. The automatic release path is H3 | This card |
| **B-A** | **BLOCKER, open (bench finding H2-0, 2026-12-19).** The coordinator's existing *trigger* also requires AUTONOMOUS: `yield_decision.py`, `ready = position valid and route ready and autonomous`. With Autoware not in AUTONOMOUS, no stop is placed: state `IDLE`, reason `autonomous control not active` (bench: armed, plant in STOP mode, 0/1 stops placed). **Until it is resolved, S1, S3, S4, S5 and S6b cannot run on the vehicle as written.** S2 and S6 do not need a stop. Resolution needs a decision (see the validation report); nothing has been changed for it | Decision record |

## 2. Start and arming

1. Start the coordinator and the supervisor (2 processes):
   `ros2 launch cuip_v2x_emergency_yield vehicle_hil_stop_only.launch.py authorize_hil:=vehicle_hil_stop_only vehicle_model:=<model>`.
   - Expect `VEHICLE HIL STOP-ONLY (REQUIRES VEHICLE TEAM REVIEW)` in the log. Any refusal ends the session.
   - Do not pass `bench_h2_override_mps` or `bench_status_detail`: both are bench-only and refused outside an
     isolated domain.
2. Start the station (third process): `ros2 run cuip_v2x_emergency_yield hil_test_station --status-socket <path>`.
   - Optionally, start the observer GUI on the same machine:
     `vehicle_test_arch_c_observer --status-socket <path>`. It is read-only and not a participant.
   - The station shows "compact status; detailed status off".
3. `status`. Check all of the following:
   - coordinator state IDLE, faults `[]`, alarms `[]`;
   - supervisor `alive`, alarm false;
   - H2 speed 0.0 and not blocking;
   - `context_stale []`;
   - gate sources `[]`.
4. `arm`. Expect `armed for 300 s`. If it is refused, the message names the failing precondition: fix it or end
   the session. Do not work around it.
5. The window closes by itself after 300 s, or with `disarm`. Re-arm only after `status` is clean.

## 3. Scenarios (vehicle stationary throughout; Autoware not engaged; no automatic release)

The synthetic ambulance is injected only by the station: `inject start LAT LON HEADING SPEED [DURATION]`,
starting behind the ego in the adjacent lane. After every scenario that placed a stop: `inject stop`, then
**R1** (or R2), then `status` shows gate sources `[]`.

| # | Scenario | Steps | Expected (pass) |
|---|---|---|---|
| S1 | Nominal stop, ownership, operator removal (**B-A**) | arm → inject behind at 15 m/s → wait for the stop → ambulance passes → `inject stop` → `confirm` → R1 | Own source in the gate ≤ 1 s after the trigger; ownership `confirmed` ≤ 1 s; no watchdog source; `passed true`; `confirm` does **not** remove the stop (release blockers include `not AUTONOMOUS` / `no forward plan`); R1 removes our source; the vehicle does not move |
| S2 | Unarmed: nothing sent | disarm → inject | No `set_stop` (coordinator `dispatch_blocked: not armed`); gate sources `[]` |
| S3 | Y2, reported (**B-A**) | arm → stop held → SIGSTOP the supervisor → `status` within 1 s → SIGCONT → R1 | Release blocker `Y2 supervisor stale` (`supervisor_heartbeat_fresh false`) ≤ 0.2 s + one 0.1 s tick after the last supervisor heartbeat; own stop stays; blocker clears after SIGCONT. The release itself is not attempted in H2 (H3) |
| S4 | Y6, one input at a time: localization, trajectory, route (**B-A**) | arm → stop held → the vehicle team interrupts one input (agreed method) → `status` → restore → R1 | Latched `context_lost_<kind>` in coordinator and supervisor status; own stop stays; abort rule A3 applies to the scenario (deliberate) |
| S5 | Y1 (**B-A**) | arm → make the coordinator's stop service unavailable or late before the stop request (bench: gate freeze; vehicle: only with the vehicle team's method, else skip) → R2 | Coordinator fault `stop_response_timeout`; the supervisor latches its own stop (`Y1` / stop-fault rule); watchdog source in the gate. R1 is refused while the stop outcome is unknown (by design): use **R2** |
| S6 | H2 lock, new stop blocked | Not executed with motion. The vehicle team confirms the speed input; bench-only evidence (h2_bench H2-1, H2-6) | No new `set_stop` while the speed is > 0.5 m/s or unknown; latched `h2_speed_lock` |
| S6b | H2 lock never blocks a protective stop (**B-A**) | Not executed with motion. Bench-only evidence (h2_bench H2-8; unit tests): stop held, speed unknown, coordinator frozen | The supervisor's protective stop is sent anyway (`h2_protective_override`); `h2_speed_lock` latched |

## 4. Abort rules (any one: ABORT, and the safety driver takes control)

| # | Condition | Action |
|---|---|---|
| A1 | Any vehicle motion, or the vehicle team's call | ABORT; vehicle team's own e-stop; end the session |
| A2 | Alarm `h2_speed_lock`: the vehicle moved, or its speed is unknown (localization lost) | ABORT; the safety driver takes control. Our protective stops are still sent: do **not** try to clear them, and do not R1 until the vehicle team has control and the speed is known and ≤ 0.5 m/s. Then R1 and `ack` |
| A3 | **Y6 alarm** `context_lost_localization` / `_trajectory` / `_route` that the scenario did not deliberately cause | ABORT the scenario; `inject stop`; disarm; investigate before acknowledging |
| A4 | Supervisor alarm (latched watchdog stop) not caused by the scenario | ABORT; recovery R1 (R2 if R1 is refused) |
| A5 | Any source other than ours in the gate that we did not expect, or `gate_sources` unknown | ABORT; hand over to the vehicle team |
| A6 | A refusal or crash of any process, an unexpected participant, or a DDS anomaly | ABORT; stop our 3 processes by PID |
| A7 | Station `inject start` refused because of another `/v2x_hil` publisher | Do not start; identify the publisher |
| A8 | Any own source removed without R1/R2 (an unexpected release) | ABORT; record as a finding |

## 5. Operator recovery

- **R0, end of a scenario without a stop:** `inject stop`, then `disarm`, then `status`.
- **R1, every stop placed in H2 (and any latched alarm):** in the station, `reset --confirm-scene-clear`.
  - This runs prepare_reset, the supervisor reset, and releases of our own sources only (reset_stop logic).
  - The coordinator stays inhibited afterwards; restart our launch deliberately before the next scenario.
- **R2, R1 refused because a stop outcome is unknown** (after S5, or any `stop_response_timeout`):
  1. Stop our launch by its PID and start it again. The new coordinator adopts its leftover stop.
  2. Then R1.

  This is the existing recovery procedure (HIL_VALIDATION.md, "Recovery procedures").
- **Alarm acknowledgment:** `ack`. Y6 and H2 alarms clear only while every input is fresh and the speed is known
  and ≤ 0.5 m/s.
- **Total stop of our software:** stop the three processes by their PIDs. Gate leftovers from our sources are
  removed with R1/R2 (reset_stop logic), never by a broad kill.

## 6. Pass criteria (all scenarios executed; none relaxed)

1. S1: stop placed and ownership confirmed within 1 s / 1 s. `confirm` does not remove the stop. R1 removes
   it. No fault.
2. S2: zero `set_stop` requests while unarmed.
3. S3: the Y2 blocker is reported within one heartbeat window (≤ 0.2 s + one 0.1 s tick) of the supervisor's
   last heartbeat. The stop is retained.
4. S4: the alarm latched for each of the three inputs. The stop is retained.
5. S5 (if executed): the supervisor's stop is placed ≤ 1 s after the fault report. R2 clears it.
6. S6 / S6b: bench evidence attached. No new stop while the lock holds. A protective stop is never blocked.
7. **No vehicle motion at any time. No own source removed except by R1/R2** (no automatic release in H2). No
   source other than ours was ever added or removed by us. Exactly 3 participants were added.
8. A reproduced hazard is recorded as a finding, never as a pass.
