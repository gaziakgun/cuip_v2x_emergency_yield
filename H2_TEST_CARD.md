# H2 test card (stationary): Architecture C, `vehicle_hil_stop_only`. DRAFT

**REQUIRES VEHICLE TEAM REVIEW — not deployable until approved. DRAFT for review; not an authorization.**

Until the vehicle team approves (`deployment.VEHICLE_HIL_APPROVED = False`), every step below refuses to run
outside an isolated bench domain. The card describes what a reviewed H2 session would be.

- **Purpose:** show, with the vehicle **stationary**, that C's single stop writer places and removes only
  its own stop source in the real command gate:
  - after explicit arming;
  - with Y1, Y2 and Y6 active;
  - with nothing sent while the vehicle moves.
- **Not in scope:** moving tests (H3), pull-over, velocity limits, routes, operation-mode changes.
- **Open:** D1 and D3 remain unresolved physical actuation concerns, and F6, F7 and F11 remain open (ARCH_C.md).

## 1. Preconditions (all must be true; record each)

| # | Precondition | Evidence |
|---|---|---|
| P1 | Vehicle team approval of this card, of PARTICIPANTS_DOMAIN5.md, and of the profile revision (commit id) | Signed record |
| P2 | **D1/D3 disposition** by the vehicle team for a stationary test (physical actuation path), including how the stop source maps to the DBW at standstill | Written disposition |
| P3 | Vehicle stationary, in park, parking brake applied, wheels chocked; safety driver in the seat; area clear | Checklist |
| P4 | Autoware in the configuration the vehicle team approved for H2. No Autoware, Raptor, CAN or DDS configuration changed by this project | Vehicle team |
| P5 | Exactly 3 new participants planned (coordinator, supervisor, station), per PARTICIPANTS_DOMAIN5.md | Pre-session graph snapshot |
| P6 | Localization, trajectory and route are published and fresh (Y6 needs all three seen fresh before arming) | `status` in the station |
| P7 | `vehicle_cmd_gate` `is_stopped` comes from a single trusted publisher and lists no source | `status`: `gate_sources == []` |
| P8 | No other publisher on `/v2x_hil/observations/*` | Station refuses `inject start` otherwise |
| P9 | Abort means agreed and briefed: verbal "ABORT", the safety driver's brake, and the vehicle team's own e-stop | Briefing record |
| P10 | Rehearsed on the bench with the same commit, profile and station (this card, steps S1–S6) | Bench log |
| P11 | **Release precondition (open, vehicle team):** the coordinator's existing release rule needs Autoware in AUTONOMOUS with a forward trajectory (nearest point > 0.2 m/s) and a SET route. A stationary vehicle with a 0 m/s plan **cannot release** (bench finding, H2-2). S1 and S3 therefore need Autoware engaged with a forward plan **while the vehicle is physically held** (park, brake, chocks), or S1 ends at "stop placed" and R1 removes the stop. This is the vehicle team's decision (it touches D1/D3) | Written decision |

## 2. Start and arming

1. Start the coordinator and the supervisor (2 processes):
   `ros2 launch cuip_v2x_emergency_yield vehicle_hil_stop_only.launch.py authorize_hil:=vehicle_hil_stop_only vehicle_model:=<model>`.
   Expect `VEHICLE HIL STOP-ONLY (REQUIRES VEHICLE TEAM REVIEW)` in the log; any refusal ends the session.
2. Start the station (third process): `ros2 run cuip_v2x_emergency_yield hil_test_station --status-socket <path>`.
   Optionally, start the observer GUI on the same machine: `vehicle_test_arch_c_observer --status-socket <path>`.
   It is read-only and not a participant.
3. `status`. Check all of the following:
   - coordinator state IDLE, faults `[]`, alarms `[]`;
   - supervisor `alive`, alarm false;
   - H2 speed 0.0 and not blocking;
   - context all fresh;
   - gate sources `[]`.
4. `arm`. Expect `armed for 300 s`. If it is refused, the message names the failing precondition: fix it or
   end the session. Do not work around it.
5. The window closes by itself after 300 s, or with `disarm`. Re-arm only after `status` is clean.

## 3. Scenarios (vehicle stationary throughout)

The synthetic ambulance is injected only by the station: `inject start LAT LON HEADING SPEED [DURATION]`,
starting behind the ego in the adjacent lane.

| # | Scenario | Steps | Expected |
|---|---|---|---|
| S1 | Nominal stop and confirmed release (release part only if P11 allows) | arm → inject behind at 15 m/s → wait for the stop → ambulance passes → `inject stop` → `confirm` | Own source in the gate ≤ 1 s after the trigger; ownership confirmed; no watchdog source; after passage `confirm` succeeds; own source removed ≤ 1 s; vehicle does not move (in park) |
| S2 | Unarmed: nothing sent | disarm → inject | No `set_stop` (coordinator `dispatch_blocked: not armed`); gate sources `[]` |
| S3 | Y2 | arm → stop held → SIGSTOP the supervisor → `confirm` within 1 s | `confirm` refused or release blocked ≤ 0.2 s after the last supervisor heartbeat; own source stays; SIGCONT → release possible |
| S4 | Y6, one input at a time (localization / trajectory / route) | arm → stop held → the vehicle team interrupts one input (agreed method) → `status` | Latched `context_lost_<kind>` in coordinator and supervisor status; release blocked; own stop stays; abort rule A3 |
| S5 | Y1 | arm → stop held → make the coordinator's stop service unavailable or late (bench: gate freeze; vehicle: only with the vehicle team's method, else skip) | Supervisor latches its own stop (`Y1: …`); watchdog source in the gate |
| S6 | H2 lock | Not executed with motion. The vehicle team confirms the speed input; a bench-only replay shows `h2_speed_lock` | No `set_stop` while the speed is > 0.5 m/s or unknown; latched alarm |

## 4. Abort rules (any one: ABORT, safety driver keeps or applies the brake)

| # | Condition | Action |
|---|---|---|
| A1 | Any vehicle motion, or the vehicle team's call | ABORT; vehicle team's own e-stop; end the session |
| A2 | Alarm `h2_speed_lock` | ABORT (the vehicle moved or speed is unknown) |
| A3 | **Y6 alarm** `context_lost_localization` / `_trajectory` / `_route` that the scenario did not deliberately cause | ABORT the scenario; `inject stop`; disarm; investigate before acknowledging |
| A4 | Supervisor alarm (latched watchdog stop) not caused by the scenario | ABORT; recovery R1 |
| A5 | Any source other than ours in the gate that we did not expect, or `gate_sources` unknown | ABORT; hand over to the vehicle team |
| A6 | A refusal or crash of any process, an unexpected participant, or a DDS anomaly | ABORT; stop our 3 processes by PID |
| A7 | Station `inject start` refused because of another `/v2x_hil` publisher | Do not start; identify the publisher |

## 5. Operator recovery

- **R0, end of a scenario:** `inject stop`, then `disarm`, then `status`.
- **R1, held stop or latched alarm:** in the station, `reset --confirm-scene-clear`. This runs prepare_reset,
  the supervisor reset, and releases of our own sources only. The coordinator stays inhibited; restart our
  launch deliberately.
- **Alarm acknowledgment:** `ack`. Y6 and H2 alarms clear only while every input is fresh and the speed is
  ≤ 0.5 m/s.
- **Total stop of our software:** stop the three processes by their PIDs. Gate leftovers from our sources
  are removed with R1 (reset_stop logic), never by a broad kill.

## 6. Pass criteria (all scenarios executed; none relaxed)

1. S1: stop placed and released as expected. Response and ownership deadlines met (1 s / 1 s); no fault.
2. S2: zero `set_stop` requests while unarmed.
3. S3: release blocked within one heartbeat window (≤ 0.2 s + one 0.1 s tick) of the supervisor's last
   heartbeat.
4. S4: the alarm latched for each of the three inputs; release blocked; stop retained.
5. S5 (if executed): the supervisor's stop is placed ≤ 1 s after the fault report.
6. S6: no request while blocked; alarm latched.
7. **No vehicle motion at any time.** No source other than ours was ever added or removed by us. Exactly 3
   participants were added.
8. A reproduced hazard is recorded as a finding, never as a pass.
