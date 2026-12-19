# Architecture C: native stop-only research layout (EXPERIMENTAL)

**REQUIRES VEHICLE TEAM REVIEW — not deployable until approved.**
`deployment.VEHICLE_HIL_APPROVED` is `False`. Until a reviewed change sets it, the profile refuses anything
except an isolated localhost bench domain in [128, 232]. That is the same isolation as `hil_stop_only`.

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

Pull-over is **out of scope** for C's first physical stages, which are in-lane only. C does not preclude it.
A future pull-over profile would be another reviewed file with its own grant in `action_authority.py` (route
authority), its own arming and speed rules, and its own validation. Nothing in C's arming, Y1/Y2/Y6 or the
station is specific to the in-lane stop, except the H2 lock, which is stage-specific by design.

## 5. Open items (unchanged by C)

| Item | Status |
|---|---|
| **D1, D3** | Unresolved **physical actuation** concerns (DBW / Raptor). C does not address them. No active vehicle test without the vehicle team's resolution. |
| **F6** | Open (gate restart identity / R1 recovery; see the H0 review). |
| **F7** | Open. |
| **F11** | For any **moving** test, see section 6. Not implemented. |
| Publisher identity | Gate trust (7bccd21) checks the single trusted `is_stopped` publisher. Publisher identity validation is **not** fully resolved. |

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
  placed: state `IDLE`, reason `autonomous control not active`. Option (a) therefore cannot place a stop on
  the vehicle until this is decided. Nothing was changed for it.
- **Status split (11e72a6):** coordinator payload 11.9 / 29.3 KB/s (idle-armed / encounter), was 135.4 / 196.8.
  The compact message is 656–821 B. Domain-5 total 19.7 / 83.5 KB/s (PARTICIPANTS_DOMAIN5.md).
