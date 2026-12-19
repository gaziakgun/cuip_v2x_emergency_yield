# Active In-Lane Yield: HIL readiness of the stop mechanism

Branch `feature/hil-stop-acknowledgment`, 2026-12-11. It answers the readiness review of the same day
(workspace `validation/active_inlane_readiness_20261211/ACTIVE_INLANE_READINESS_REVIEW.md`).

**Scope.** This branch prepares the existing moderate-stop mechanism for **isolated hardware-in-the-loop
(HIL) validation**. It is **not** readiness for physical actuation.
- Nothing here was run on XM1 or in operational domain 5.
- No Autoware configuration, installed vehicle package or production profile was changed.
- `config/vehicle_in_lane_stop.yaml` is byte-identical to its parent revision.
- The Vehicle Test Panel's active vehicle delivery refusal is untouched.
- **Production YAML files are unchanged, but the new code changes production runtime behaviour.**
  Section 0 lists every difference.

**What was validated against the real Autoware gate, and what was not.**
- The coordinator's **stop client** (`AutowareAdapter`, the class the coordinator uses for every
  `set_stop` call) and the real **supervisor process** were integrated with the installed
  `vehicle_cmd_gate_exe`.
- H1b (section 11.2) then ran the **complete coordinator** (`emergency_yield_node`, with
  classification, policy, release checks and status) and the supervisor, started by
  `hil_stop_only.launch.py`, against the installed gate. This is the opt-in integration test
  `test/test_h1b_complete_coordinator.py`, on the development bench only. There was no DBW, no
  trajectory follower and no vehicle dynamics: the plant is a pure integrator.

Contents:
0. Production-profile runtime differences
1. Stop acknowledgment and failure detection
2. Fault indications
3. Stop-only validation profile (`hil_stop_only`)
4. Velocity-limit stale ownership (separate analysis)
5. Process-crash recovery (separate analysis)
6. Supervision, restart, adoption and manual takeover
7. HIL test-input architecture and approval requirements
8. Operational restrictions: junctions, crosswalks, closed course
9. H0: read-only XM1 inspection
10. HIL validation plan, acceptance criteria and abort conditions
11. Development evidence
12. Approval gates and remaining blockers

---

## 0. Production-profile runtime differences

The production YAML files (`vehicle_in_lane_stop.yaml`, `vehicle_shadow.yaml`,
`vehicle_native_pull_over.yaml`) and `vehicle.launch.py` are unchanged. The new defaults still apply
to every profile that runs this code.

| # | Difference | Affects | Effect at runtime |
|---|---|---|---|
| D1 | `set_stop` response deadline 1 s (`stop_ack.response_timeout_s`) | Every profile with the stop grant (`in_lane_stop`, development `''` with `execute_actions`, simulation) | Before: a reply after any delay was accepted. Now: a reply later than 1 s latches `stop_response_timeout`. Release is then refused until the coordinator restarts. In a protective mode the heartbeat carries `stop_fault`, so the supervisor adds its watchdog stop |
| D2 | Ownership deadline 1 s after a successful reply | Same | Before: no deadline; the hold simply stayed unconfirmed. Now: `stop_ownership_timeout` is latched, with the same consequences as D1. A request that leaves the gate's map unchanged is confirmed from the current state (no spurious fault after a restart adoption) |
| D3 | Release requires a live supervisor without alarm (`supervisor_allows_release`) | Named profiles with the stop grant and the watchdog enabled: **`in_lane_stop`**, `native_pull_over` (refused on a vehicle anyway), `hil_stop_only`. Not the development profile `''` | Before: release did not depend on the supervisor. Now: no release while the supervisor status is older than 3 s, has never been seen, or reports an alarm. Stops are never blocked |
| D4 | Heartbeat field `stop_fault`, and the supervisor latches its stop on it | Every profile with the watchdog enabled and `execute_actions` | New trigger for a watchdog stop: the node reports an acknowledgment fault while protective |
| D5 | Supervisor `set_stop` deadlines (1 s / 1 s) | Every supervisor with the stop grant | A late or missing reply latches a supervisor fault. The stop is retried. Automatic release of the watchdog source is refused until the operator reset |
| D6 | Supervisor release guard | Same | Before: any `not latched` with the watchdog source in the gate released it. Now: release only with a fresh `own_stop` heartbeat, the node's source in the gate, no node `stop_fault` and no supervisor fault, or after the operator reset. More conservative: it may keep a watchdog stop that the old code released |
| D7 | Supervisor `~/reset` refuses while a watchdog request is unanswered | Same | `reset_stop` then stops with `watchdog reset failed` and releases nothing |
| D8 | New topic `/v2x/emergency_yield/faults` (latched), a subscription to the supervisor status, new status fields, and ERROR/WARN logs per fault | Every profile | Observation only. No new `/diagnostics` name; no Autoware interface added |
| D9 | `prepare_reset` reply text | Every profile | Message suffix only; the decision is unchanged |
| D10 | Restart state file | **None** of the production profiles (default `''`) | No change |
| D11 | Supervisor trusts `is_stopped` only from a single trusted publisher (section 1.5) | Every supervisor | Before: every message on the topic set the gate state. Now: a second, missing, replaced or untrusted publisher, or an inconsistent message, makes the state unknown: no ownership confirmation, no adoption, no release, and the status is not "stop held". A latched supervisor keeps requesting its stop (F5 bounds); a running ownership deadline latches its fault |

D1–D7 and D11 change what an operator sees during a fault, and they can make the vehicle hold a stop longer
than before. None of them can release a stop earlier than before. A simulator check of the
`in_lane_stop` profile with this branch has **not** been run. Note that a heavily loaded simulator
can exceed the 1 s deadlines.

## 1. Stop acknowledgment and failure detection

### 1.1 Three separate evidences

| Evidence | Source | What it proves | What it does **not** prove |
|---|---|---|---|
| **Service response** | `set_stop` reply | The gate received the request. `moderate_stop_interface` stores the per-source flag and always answers `success=true` | That the flag is active now, or that the vehicle decelerates |
| **Ownership acknowledgment** | `/control/vehicle_cmd_gate/is_stopped` (`requested_sources`) in a message received **after** the request | The gate's stop map lists (stop) or no longer lists (release) our source | That the control command reaching the vehicle is a stop: MRM, disengage or pause may override, and the DBW may not follow |
| **Standstill** | `/localization/kinematic_state`: \|v\| < 0.15 m/s continuously for `stopped_confirmation_s` (1 s) | The vehicle is stopped, by localization | Why it stopped |

Status reports them separately, in `/v2x/emergency_yield/status` → `stop_acknowledgment`:
- `response_state`, `response_latency_s`;
- `ownership_state`, `ownership_latency_s`;
- `standstill`, with `speed_mps`, `below_threshold` and `confirmed_under_own_stop`.

A timeout is never converted into any of the three.

### 1.2 Deadlines (coordinator and supervisor)

| Parameter | Default | Applies to |
|---|---|---|
| `stop_ack.response_timeout_s` | 1.0 s | Coordinator: `set_stop` response deadline |
| `stop_ack.ownership_timeout_s` | 1.0 s | Coordinator: after a successful response, `is_stopped` must show the requested ownership |
| `watchdog.response_timeout_s` | 1.0 s | Supervisor: its own `set_stop` response |
| `watchdog.ownership_timeout_s` | 1.0 s | Supervisor: its own ownership in `is_stopped` |

All four are bounded to (0, 10] s and fixed at start; runtime parameter changes stay refused.

### 1.3 Behaviour on a missed deadline or an uncertain outcome

| Case | Fault (latched) | Stop request | Automatic release | Reported as |
|---|---|---|---|---|
| No stop response within the deadline | `stop_response_timeout` | **Retried** (bounded, see below; the per-source flag is idempotent) | **Refused** for the rest of the process | `outcome_unknown`, `uncertain_request` |
| No release response within the deadline | `release_response_timeout` | Allowed | Refused | Same; a later `is_stopped` without our source is **not** taken as a release |
| Transport exception or invalid response | `stop_outcome_unknown` | Allowed | Refused | Same |
| Success, but `is_stopped` does not list us within the deadline | `stop_ownership_timeout` | Retried after the deadline (bounded, see below) | Refused | `ownership_state: timeout` |
| Success, but `is_stopped` still lists us after a release | `release_ownership_timeout` | Allowed | Refused | Same |
| A response arriving after its deadline | (none added) | — | — | `late_responses`, **never trusted**: `hold_confirmed` stays false |
| Definitive rejection (`success=false`) | none | Retried | — | `response_state: rejected` (never seen with the Autoware gate) |

Retry policy (`stop_supervision.RetryPolicy`, the same in the coordinator adapter and the supervisor's
`StopAck`; fixed constants, not ROS parameters; finding F5, §11.2):
- No new `set_stop` while a request has no response, or while an ownership acknowledgment is
  outstanding after a successful response. A retry therefore never resets or extends a response or
  ownership deadline. Only a protective stop may supersede an outstanding release.
- At most one request per 1 s, and at most 2 requests without any response (current plus timed out),
  so a frozen gate does not accumulate requests.
- While an acknowledgment fault is latched: at most 5 consecutive protective stop retries, each with
  its own deadlines. New gate evidence re-arms the budget: ownership confirmed, or `is_stopped`
  dropping the source (e.g. a gate restart). The operator reset of the supervisor also re-arms it.
- A successful retry or a late acknowledgment never clears a latched fault.
- Status `stop_acknowledgment`: `retry_blocked` (why the last wanted request was not sent),
  `fault_retries`, `max_fault_retries`.

Consequences:
- `hold_confirmed` and `release_path_ready` are false while any fault is latched. The release checks
  therefore fail.
- `confirm_resume` cannot release, and the heartbeat reports `own_stop: false`.
- The heartbeat reports `stop_fault: <first fault>` while the coordinator wants its stop. The
  supervisor then latches its own watchdog stop (section 6).
- The coordinator's latched faults clear only with a new process (operator recovery, section 6.5).
- `prepare_reset` keeps refusing while the outcome is unknown, as before: a timed-out request may
  still apply. The real-gate test shows a late request **was** applied after the gate resumed.

### 1.4 No new interaction with the production MRM graph

- The faults are published on a separate latched topic, `/v2x/emergency_yield/faults`, and in the
  status.
- **No new `/diagnostics` name** was added. The supervisor's existing diagnostic
  (`cuip_v2x_emergency_yield: yield node watchdog`) gains only key-value fields. Its level rules are
  unchanged: an acknowledgment fault while latched was already ERROR through `stop_request_error`.
- That name is not in Autoware's diagnostic graph configuration. Wiring any of this into the
  diagnostic graph or the MRM is a separate, reviewed Autoware change (README, "Yield node watchdog").

### 1.5 Trusted gate state in the supervisor (2026-12-14)

Before, `YieldSupervisor.on_gate` applied every `is_stopped` message whatever its publisher. A stale
or foreign second publisher could confirm the watchdog's ownership, and by listing the yield node's
source it could authorize the adoption and the release of the watchdog stop (replay on 4b6b014:
release requested 1.2 s after a foreign listing). The coordinator already had the rules below
(`emergency_yield_node.state_endpoint` / `accept_state`); the supervisor now applies the same ones:

- **Publisher identity and uniqueness.** A message is accepted only if, at receipt, the topic has
  exactly one publisher with a non-zero GID, RELIABLE and TRANSIENT_LOCAL (`trusted_endpoint`).
  rclpy on Humble gives no per-message publisher GID, so the graph is the evidence (same as the
  coordinator).
- **Consistency.** `data` must match a non-empty source list, without duplicate entries.
- **Session.** Every tick the publisher is checked again. Disappearance, a second publisher or a
  replacement makes the state **unknown** (`gate_own` / `gate_yield` None, status
  `gate_state_unknown`). A stale state is never reused: only the next consistent message from the
  single trusted publisher makes it known again (the gate publishes on change only; a latched
  supervisor's stop request produces that change).
- **Unknown state** never confirms ownership (a running ownership deadline latches
  `stop_ownership_timeout`), never authorizes the adoption or a release (an operator reset waits
  for a trusted state), and is never reported as a held stop: the ERROR message is
  `stop requested, NOT confirmed in the command gate (<reason>)`. `stop held` only with a trusted,
  current listing of the watchdog source.
- **Retry budget (F5).** Exhaustion happens only with a latched fault, which stays latched (the
  supervisor's clears only with the operator reset, the coordinator's only with a new process); an
  exhausted writer reports `retry_blocked: fault retry budget exhausted` and is never shown as
  confirmed. The budget re-arms when a trusted message shows the source dropped after the last
  trusted state listed it, also across an invalidation (a gate restart is usually seen first as a
  publisher change): coordinator `observe()` and supervisor `gate()`.
- **Residual limitation: open safety finding F6 (section 12.1), both writers, unchanged for the
  coordinator.** Publisher identity validation is therefore **not fully resolved**. Without a per-message GID,
  a message already queued from a publisher that has just vanished could be attributed to its single
  successor if it is taken after the successor is discovered. That window is short but not zero; it
  could confirm ownership that the new gate does not hold. Closing it needs a per-message publisher
  GID (rclpy MessageInfo, not on Humble) and is not part of this fix.

Tests: `test/test_supervisor_gate_trust.py`; real gate
`test_watchdog_foreign_is_stopped_publisher_cannot_confirm_adopt_or_release`,
`test_watchdog_gate_disappearance_and_restart`.

---

## 2. Fault indications

Published on change and at 1 Hz on `/v2x/emergency_yield/faults`, as latched JSON:
`{faults: [...], automatic_release_blocked, stop_acknowledgment_faults: [...]}`. Each new fault is
also logged at ERROR, and each cleared fault at WARN.

| Fault | Kind | Meaning | Operator action |
|---|---|---|---|
| `stop_response_timeout`, `release_response_timeout`, `stop_outcome_unknown`, `stop_ownership_timeout`, `release_ownership_timeout` | latched (process) | Section 1.3 | Section 6.5, recovery R2 |
| `stop_service_unavailable` | condition | A stop is wanted but `set_stop` has no server | Take over; abort the run |
| `supervisor_not_seen` / `supervisor_lost` | condition | No supervisor status since start / for `watchdog.supervisor_timeout_s` (3 s). With a stop grant in a named profile, the release checks fail | Recovery R3 |
| `supervisor_alarm` | condition | The supervisor holds or wants its watchdog stop | Recovery R1 / R2 |
| `watchdog_stop_in_gate` | condition | The watchdog source is in the gate | Recovery R1 |
| `own_stop_held_without_autonomy` | condition | Our source is in the gate while the operation mode is not AUTONOMOUS (manual takeover or unknown mode) | Recovery R4 **before** re-engaging |

The supervisor status (`/v2x/emergency_yield/supervisor/status`) adds:
- `node_state`: `unknown: no heartbeat since supervisor start`, `alive` or `heartbeat lost`;
- `node_stop_fault`, `release_allowed`, `release_blocked`, `operator_release`, `restored_state`;
- its own `stop_acknowledgment`.

---

## 3. Stop-only validation profile `hil_stop_only`

A new, separate profile. The production `in_lane_stop` profile is unchanged.

| Item | `in_lane_stop` (production, unchanged) | `hil_stop_only` (new) |
|---|---|---|
| Granted interfaces (`action_authority.py`) | stop, velocity limit | **stop only** |
| Velocity limit / clear publishers | real | inert stand-ins (none created) |
| Lateral, routing, pull-over, lane change, preferred lane | none | none |
| Start refusal (`deployment.py`) | lateral flags | lateral flags **and** isolation: `ROS_LOCALHOST_ONLY=1`; no `CYCLONEDDS_URI` or Fast DDS profile file; `ROS_DOMAIN_ID` in [128, 232] (5 refused); `srm_topic` and `bsm_topic` under `/v2x_hil/`; `monitored_station_ids == [0xF0000001]`; watchdog enabled |
| Checked by | node | node, **supervisor** and launch file |
| Config | `config/vehicle_in_lane_stop.yaml` | `config/hil_stop_only.yaml` (copy with 7 keys changed: tested) |
| Launch | `vehicle.launch.py mode:=in_lane_stop authorize_active:=in_lane_stop` | `hil_stop_only.launch.py authorize_hil:=hil_stop_only`. **Not** a `vehicle.launch.py` mode |
| Release | requires a live supervisor without alarm (D3, new) | same |

In a classifier follow or hold-behind situation, the HIL profile still decides and reports. It sends
no velocity limit, because `ev_allowed` requires `may(VELOCITY_LIMIT)`. Such decisions are not
evaluated in HIL.

---

## 4. Velocity-limit stale ownership (separate analysis; not changed here)

Facts (README, "Velocity limit ownership"):

1. Autoware's `external_velocity_limit_selector` keeps one limit per sender. Our sender is
   `cuip_v2x_emergency_yield`.
2. The coordinator clears only a limit it published itself in this process.
3. A clear on an empty table makes the selector publish `max_velocity 0.0`, a full stop with no
   planning factor (universe 95a63318c).
4. After SIGKILL, a 0 m/s or lower limit stays in the selector **indefinitely**. Nothing in this
   package removes it: `reset_stop` handles stop sources only. A hand-typed transient-local clear for
   our sender is the documented recovery.
5. The limit is not part of the stop ownership. `is_stopped` does not show it, and the supervisor
   does not watch it.

Analysis:

| Risk | In `in_lane_stop` | In `hil_stop_only` |
|---|---|---|
| Stale 0 m/s limit after a crash: the vehicle stays stopped after re-engage, with no factor shown | **Present**. Visible only on `/planning/scenario_planning/max_velocity` | Absent (no publisher) |
| Stale non-zero limit: the vehicle runs slower than expected | Present | Absent |
| Clear on an empty selector → 0 m/s | Guarded (own-limit only) | Absent |
| Limit applied without stop ownership | By design (follow / hold-behind) | Absent |

Required before the velocity limit returns in any active stage:
- (a) a reviewed recovery tool that inspects the selector table and clears only an existing entry
  for our sender;
- (b) a supervisor or coordinator indication of a stale own limit after a restart, from
  `/planning/scenario_planning/current_max_velocity` versus own state;
- (c) a HIL test of crash → stale limit → recovery.

Until then, the first active stages should use stop-only authority. This needs a reviewed decision on
whether `in_lane_stop` keeps the velocity limit.

---

## 5. Process-crash recovery (separate analysis)

| Crash | Stop state left in the gate | Detection | Automatic behaviour | Recovery |
|---|---|---|---|---|
| Coordinator, SIGKILL, protective mode | Own source stays (gate keeps it) | Supervisor: heartbeat loss > 0.5 s | Supervisor adds its watchdog stop (measured 0.51 s). The coordinator respawns after 12 s and adopts its own source (`watchdog_stop_adopted`) | Supervisor releases its source only after a fresh `own_stop` heartbeat with our source in the gate for 1 s (measured 1.18 s). Then operator R1 |
| Coordinator, SIGKILL, idle | Nothing | WARN | No stop | None |
| Coordinator alive, `set_stop` hung | Unknown | Coordinator: response deadline; heartbeat `stop_fault` | Supervisor latches its stop (if protective) | R2 |
| Supervisor, SIGKILL | Watchdog source, if it held one | Coordinator: `supervisor_lost` after 3 s (measured 3.0 s) | HIL profile: release refused. Supervisor respawns after 12 s and keeps a watchdog source found in the gate | R3 |
| Supervisor and coordinator together | Own source, if one was held | Restarted supervisor: `node_state unknown` | **Without a state file: no stop** (gap; the coordinator's own source remains if it was held). With `watchdog.state_file` (HIL profile): last mode protective and recent → stop after 0.5 s without a heartbeat, or immediately if another node process appears (measured 1.0 s after restart) | R1 |
| Launch process (both children) | As above | Operator only | None | Safety driver; R1 |
| Gate (control container) restart | Empty map | Coordinator: own source missing → `hold_confirmed` false | Coordinator reasserts (measured 0.01 s after it may send again). The supervisor reasserts if latched | Monitor; abort if it recurs |
| Gate frozen (SIGSTOP / overload) | Unchanged | Response deadlines in both | Faults latched; release refused | Abort the run; R2 |

The restart state file is off (`''`) in every production profile. It is on only in the HIL profile,
in `/tmp`, with a maximum age of 20 s.

---

## 6. Supervision, restart, adoption and manual takeover

### 6.1 Who watches whom

- The supervisor watches the coordinator through the heartbeat (10 Hz, timeout 0.5 s).
- The coordinator watches the supervisor through its status (≥ 1 Hz, timeout 3 s). In every named
  profile with the stop grant (`in_lane_stop`, `hil_stop_only`; D3), a stop is released only while a
  live supervisor without alarm watches.
- Nothing in software watches the launch process or both processes at once. That residual window is
  covered by the safety driver in vehicle stages, and by independent motion inhibition in HIL.

### 6.2 Supervisor restart-state uncertainty

| Situation at supervisor start | Behaviour |
|---|---|
| Watchdog source in the gate | Latch and keep holding (unchanged) |
| A heartbeat arrives | `node_state alive`; normal supervision |
| No heartbeat yet | `node_state unknown`. Without a state file: no action (the node state is unknown, not protective) |
| State file: protective mode ≤ 20 s old, no heartbeat within 0.5 s | Latch the stop: `supervisor restarted; ...` |
| State file: protective mode, the first heartbeat comes from another pid | Latch the stop: `yield node process changed while the supervisor was down` |
| State file idle, stale or invalid | Ignored (reported in `restored_state`) |

### 6.3 Supervisor release guard

The watchdog source is released automatically only when all of these hold:
- a fresh heartbeat reports the coordinator's own stop confirmed;
- the gate lists the coordinator's source;
- the heartbeat reports no `stop_fault`;
- no supervisor acknowledgment fault is latched.

The only other release path is the operator reset. A response timeout or a missing gate message is
never a release.

### 6.4 Coordinator restart and ownership adoption (unchanged; reviewed)

A respawned coordinator that finds its own source in the gate adopts it as a protective hold. It
never releases a stop it did not confirm in this process (`test_restart_never_releases_without_local_stop_acceptance`).

### 6.5 Manual takeover and recovery procedures

On takeover (DBW override, disengage, or a mode change away from AUTONOMOUS), the gate's stop sources
**remain**. Re-engaging with our source held stops the vehicle again. The new fault
`own_stop_held_without_autonomy` makes this visible.

| Id | Situation | Procedure |
|---|---|---|
| R1 | Leftover own or watchdog stop, no acknowledgment fault | Autoware `change_to_stop`. Scene clear → `ros2 run cuip_v2x_emergency_yield reset_stop --confirm-scene-clear`. Verify `is_stopped` is empty. Restart the coordinator deliberately (it stays inhibited) |
| R2 | Acknowledgment fault (`stop_*` / `release_*`) | See below |
| R3 | `supervisor_lost` / `supervisor_not_seen` | No release is possible in HIL. Abort; restart the launch; confirm `supervisor/status` before continuing |
| R4 | `own_stop_held_without_autonomy` | Do **not** re-engage. R1 first, then re-engage with explicit resume confirmation |
| R5 | F2: `confirm_resume` refused after a restart or a context change (no acknowledgment fault) | See below. Expected and fail-safe; never work around it |
| R6 | F3: a second `is_stopped` publisher (duplicate gate) | See below. Escalates to R2; never treat it as a release problem |

**R5 (F2): release after a restart or a context change.** H1b showed that `confirm_resume` is
refused after each of these events, even when the ambulance has passed and every release check is
otherwise green:
- a coordinator respawn that adopted its own leftover source (S5);
- a respawn of both processes (S9);
- a gate restart, that is a new `is_stopped` publisher GID (S10);
- an excursion out of AUTONOMOUS and back (S11).

The coordinator reports `context_changed: true` and stays inhibited for automatic release; this is
intended (`emergency_yield_node.on_stop`, sections 6.4 and 6.5). Procedure:
1. Do not call `confirm_resume` again. Repeated calls cannot succeed and only fill the log.
2. Keep standstill by the independent means (motion inhibition in HIL, the safety driver on a vehicle).
3. Record `/v2x/emergency_yield/status` (`context_changed`, `reason`, `stop_acknowledgment`),
   `/v2x/emergency_yield/faults`, `supervisor/status` and `is_stopped`.
4. If `/v2x/emergency_yield/faults` or `supervisor/status` shows any acknowledgment fault, go to R2.
   If it shows `own_stop_held_without_autonomy`, go to R4. If it shows `supervisor_lost` or
   `supervisor_not_seen`, go to R3.
5. Otherwise, wait until `is_stopped` is unchanged for 2 s and lists only
   `cuip_v2x_emergency_yield` and/or `cuip_v2x_emergency_yield_watchdog`. An unknown source belongs
   to someone else: leave it, abort, and report it.
6. Scene clear (the ambulance has passed, the safety driver agrees) → R1:
   `ros2 run cuip_v2x_emergency_yield reset_stop --confirm-scene-clear`.
7. Watch `is_stopped` for 5 s: it must stay empty (H1b measured an empty gate 5 s after each R1).
   The coordinator stays inhibited (`actions_inhibited: true`) until it is restarted deliberately
   before the next encounter.

**R6 (F3): duplicate `is_stopped` publisher.** A second publisher on
`/control/vehicle_cmd_gate/is_stopped` (a second gate, a replayed bag, a test tool) makes the gate
state unobservable. H1b S3 showed the escalation:
session invalid → `context_changed` (0.06 s) → the stop is re-requested → ownership cannot be
observed → `stop_ownership_timeout` (latched) → heartbeat `stop_fault` → the supervisor adds its
watchdog stop. The direction is always more stop, never a release. Procedure:
1. Abort the run. Keep standstill by the independent means.
2. Identify every publisher: `ros2 topic info -v --no-daemon /control/vehicle_cmd_gate/is_stopped`
   (node name, GID). Exactly one, `/control/vehicle_cmd_gate`, is expected (H0-10).
3. Find and stop the **extra** publisher only. Never stop the real gate: a gate restart clears every
   stop source (section 5). If the two cannot be told apart, escalate to the vehicle team and keep
   motion inhibited.
4. Check `is_stopped` again: one publisher.
5. Continue with R2 from step 2. `stop_ownership_timeout` is process-latched, so the coordinator must
   be restarted (R2 step 4) before R1. Removing the duplicate does not clear the fault: H1b checks
   that `confirm_resume` is still refused afterwards.
6. Hold an incident review: two `is_stopped` publishers is an abort condition (section 10.3).

**R2 in detail.** This is the delayed-outstanding-request case: a request without a reply may still
be applied by the gate later. The real-gate test showed exactly that. Steps:

1. Abort the run. Keep standstill by the independent means: motion inhibition in HIL, the safety
   driver on a vehicle.
2. Record `/v2x/emergency_yield/status` (`stop_acknowledgment`), `/v2x/emergency_yield/faults`,
   `supervisor/status` and `is_stopped`.
3. Wait until **both** report `unanswered_requests: 0`: the coordinator's
   `stop_acknowledgment.unanswered_requests` and the supervisor's `stop_acknowledgment.unanswered_requests`.
   That means every late reply has arrived, and the gate has processed every request.
   - If either stays above 0 for 10 s, treat the gate as unresponsive. **Do not** run `reset_stop`;
     it would refuse anyway: `prepare_reset` refuses while the outcome is unknown, and the supervisor
     reset refuses with unanswered requests (D7).
   - Escalate to the vehicle team. A restart of the control container clears **every** stop source,
     so it is done only with motion inhibited.
4. Restart the coordinator process. This is the only way to clear its process-latched faults. The
   new process adopts its own leftover source without a new fault (ownership basis
   `unchanged_gate_state`).
5. R1: `reset_stop --confirm-scene-clear`.
6. Watch `is_stopped` for at least 5 s after the reset. A source reappearing means a late request
   was still pending: repeat from step 1 and report it.
7. Hold an incident review before the next run.

Supervisor faults alone (`stop_response_timeout` etc. in `supervisor/status`): the same steps 1–3,
then the operator reset through `reset_stop` (it clears the supervisor's faults), then step 6.

Resume always needs an explicit operator confirmation (`confirm_resume`), valid for one encounter
only. Operator override (takeover, the independent e-stop) is never blocked by this software.

The callers of `Trigger` and `set_stop` are unauthenticated. Operating rule: only the named test
operator calls them from the test console, and every call is logged with the session record.

---

## 7. HIL test-input architecture and approval requirements

### 7.1 Principles

- Operational domain 5 stays isolated. No synthetic emergency-vehicle observation is published on
  `/v2x/srm`, `/v2x/bsm` or any operational topic.
- The Vehicle Test Panel's `ActiveVehicleDelivery` keeps refusing. HIL input never goes through it.
- The real Autoware `vehicle_cmd_gate` is in the loop. The **physical actuator path is inhibited
  independently** of all software under test.

### 7.2 Stages

| Stage | Gate | Domain | Actuator | Input | Status |
|---|---|---|---|---|---|
| **H1a** (development) | Installed `vehicle_cmd_gate_exe`, dev universe 95a63318c | Isolated 128–232, localhost | None (fixture plant) | Fixture / adapter calls | **Done on the development machine** (section 11) |
| **H1b** (bench) | The `vehicle_cmd_gate` binary built from the **XM1 universe revision** (from H0) | Isolated, localhost, bench computer | None | Synthetic `/v2x_hil/observations/{srm,bsm}`, reserved station 0xF0000001, from a generator in the same isolated domain | Executed on the development bench with the dev gate build (source-identical to XM1); A2 not formally completed; finding F5 fixed (4b6b014); finding F6 open (section 12.1) |
| **H2** (vehicle, motion-inhibited) | XM1's **running** gate | Domain 5 for the gate; coordinator in an isolated domain | Inhibited (7.3) | Same synthetic topics, isolated domain only | **Not designed in code; not implemented.** It needs a narrowly scoped cross-domain bridge carrying only `set_stop` (our two sources) and `is_stopped`, plus approval A3 |

H2 is the first stage that touches the vehicle's command path. Its bridge would be a new
vehicle-affecting component. It is **not** part of this branch. Before any implementation it needs:
- a written design;
- review by the vehicle team;
- approval A3.

### 7.3 Independent motion inhibition (H2 and later; owned by the vehicle team)

All of these hold for the whole session and are verified by a second person before the coordinator
starts:
1. Vehicle in P with the parking brake applied, and wheel chocks.
2. DBW **not engaged**, or engaged with the throttle path physically or electrically disabled, as
   specified by the DBW owner (section 9.3).
3. The independent hardware e-stop is tested at the start of the session.
4. Nobody in front of or behind the vehicle; the test area is marked.
5. A log of DBW commands received during the session, on the vehicle control computer.

### 7.4 Approval requirements

| Id | Before | Approver(s) | Evidence required |
|---|---|---|---|
| A1 | H0 commands on XM1 | Vehicle owner | This document, section 9; read-only confirmation |
| A2 | H1b (bench, XM1 gate revision) | Project lead, safety reviewer | H0 results; this branch reviewed and merged into the release branch |
| A3 | Design of the H2 bridge | Vehicle team, safety reviewer | Bridge design; motion-inhibition procedure; DBW information (9.3) |
| A4 | H2 execution | Vehicle owner, safety reviewer, test operator | H1b passed; bridge reviewed; inhibition checklist signed |
| A5 | Any motion | Separate approval; outside this document | — |

---

## 8. Operational restrictions: junctions, crosswalks, closed course

### 8.1 Stopping risk

- The in-lane stop happens where the trigger fires. The vehicle decelerates at
  `moderate_stop_service_acceleration` (-1.5 m/s² on XM1, as in development), jerk-limited.
- The real gate reaches -1.5 m/s² 0.30 s after the request. Stop distance ≈ v·0.3 + v²/3:
  - 5 m/s → 10 m;
  - 8 m/s → 24 m;
  - 15 m/s → 80 m.
- **Nothing prevents the stop from ending inside a junction, on a crosswalk, a stop line or a rail
  crossing.** The junction-entry stop exists only for the CROSSING behaviour (`crossing.enabled`),
  and that is disabled in every vehicle profile.
- The watchdog stop has the same distance. It cannot choose its location.

### 8.2 Restrictions for a future controlled closed-course test

1. Closed course only: no public traffic, pedestrians or crossing traffic.
2. The route must have **no junction, crosswalk, stop line or rail crossing** within the maximum stop
   distance plus 20 m after any point where a trigger or a watchdog stop can occur. In practice: one
   straight or gently curved segment with no junctions along the whole active section.
3. Speed cap for the first moving stage: 5 m/s, then 8 m/s (`VEHICLE_TEST_PLAN.md` C2, C3).
4. No vehicle or person in the stop zone or behind the ego within 30 m.
5. A safety driver with hands on the controls; an independent e-stop; a radio link to the test
   operator.
6. Stop-only authority (`hil_stop_only` semantics), until the velocity-limit items in section 4 are
   done.
7. Operator override is always available: takeover, e-stop and Autoware `change_to_stop`. Resume only
   by explicit `confirm_resume` after the safety driver confirms the scene.
8. Abort conditions: section 10.3.

---

## 9. H0: read-only XM1 inspection (operator runs; nothing changes)

Prepared commands. **Not run.** The vehicle operator runs them after approval A1 and returns the
output.

| Part | What it does | Network effect |
|---|---|---|
| H0-1 | Filesystem and `/proc` only | No DDS participant |
| H0-2 | Joins domain 5 as a **passive observer** (ros2cli daemon / CLI node); graph and QoS queries; one latched-sample echo | None on Autoware state |
| H0-3 | **Read-only service calls** into the running Autoware (parameter get/list, component list) | Serve-only on Autoware's side. The CLI node creates its own `/parameter_events` publisher, but publishes nothing |

Stop the ros2 daemon at the end (`ros2 daemon stop`).

### 9.1 Step-by-step commands

The exact commands are in **`H0_XM1_INSPECTION.md`**, as steps 0–12 that the operator runs in order
and returns as one archive. They:
- separate the autoware_launch revision (step 2) from the vehicle_cmd_gate implementation revision
  (step 3) and from the installed and loaded binary (steps 4 and 6);
- use `git --no-optional-locks`, so no index file is rewritten;
- use `--no-daemon`, so no ros2 daemon stays behind.

### 9.2 Development reference

Development reference for comparison (dev machine, `cuip_aai_ws`):

| Item | Value |
|---|---|
| universe HEAD | `95a63318c2f472e55012179e7a8cbec26bdd0ff2` |
| last commit touching `control/autoware_vehicle_cmd_gate` | `3c7389687ba0a66e4ff8bdd2083834a07c004071` (2025-11-19), version 0.48.0, clean |
| autoware_launch HEAD | `78b135ddf5189d27d457cb756e9c7c7071045672` (XM1 reported 6a96351: +2 commits, no gate change) |
| `vehicle_cmd_gate.param.yaml` sha256 | `af2255ed174a7d58b8a0ba394a8f91a86cc8cb1652faa1c9ce85d031724854aa` |
| `libvehicle_cmd_gate_node.so` sha256 | `209ad56d…2c668a`. Binary hashes differ between builds; compare source revisions and parameter files |

### 9.3 Information needed from the separate vehicle control computer (DBW)

1. DBW make, firmware and software versions; the interface package and its revision.
2. Mapping from `/control/command/control_cmd` (or the actuation command) to throttle and brake:
   - acceleration → brake pressure;
   - the limits applied;
   - the behaviour at velocity 0 with negative acceleration (standstill hold).
3. Measured command-to-brake latency and the deceleration achieved at -1.5 m/s² (Pacifica).
4. Behaviour on command timeout: the DBW watchdog period and the resulting action.
5. How the DBW is disengaged independently of Autoware (switch, pedal override), and whether that is
   observable in ROS (`/vehicle/status/control_mode`).
6. Driver-override detection thresholds (brake, throttle, steering) and the resulting mode change.
7. How to inhibit the throttle path while keeping the brake path for H2. Whether that is supported,
   and who verifies it.
8. The e-stop chain: what it cuts, and whether it is independent of both computers.
9. The logs available on the DBW computer, with time synchronization to XM1 (chrony status).
10. The DBW speed controller's deceleration when `AKit_SpeedModeDecelLim` is 0 ("no limit") and the
    speed request falls at 5 m/s² (section 9.4, D1). Also its behaviour at speed request 0:
    brake pressure applied and held, or coasting.
11. Whether a stale or frozen Autoware command can be detected anywhere between the gate and the
    actuators (section 9.4, D3).

### 9.4 Raptor DBW: review of the development copy (read-only)

Reviewed (dev machine, `cuip_aai_ws`, nothing changed):
- `raptor_dbw_interface` 3b62666, clean. That is XM1's commit, but XM1 has **1 locally modified
  file** there (N4). Everything below holds for XM1 only if that diff does not touch it.
- `raptor-dbw-ros2` e741866 (`raptor_dbw_can`, New_Eagle_DBW_3.4.dbc). XM1 has 8ba6a2c, with 2
  modified files.

XM1 runtime evidence (H0 `08_stop_interfaces.txt`): `raptor_dbw_interface` subscribes to
`/control/command/control_cmd` (RELIABLE, VOLATILE, depth 10). In this code that subscription
exists only in **velocity mode** (`use_pedal_control: false`, the default).

**Which command fields are consumed (velocity mode)** (`raptor_dbw_interface.cpp:188-227`):

| `control_cmd` field | Used | Translation |
|---|---|---|
| `longitudinal.velocity` | **Yes** | `AcceleratorPedalCmd.speed_cmd = abs(velocity)`, `control_type` CLOSED_LOOP_VEHICLE (CAN `AKit_AccelReqType` 2: DBW speed control) |
| `longitudinal.acceleration` | **No** | Ignored |
| `longitudinal.jerk` | No | Ignored |
| `lateral.steering_tire_angle` | Yes | Polynomial → steering wheel angle, clamped to ±0.58 rad × `steering_ratio` |
| `lateral.steering_tire_rotation_rate` | No | Ignored (commented out) |

Limits sent with it:
- accelerator: `accel_limit = max_accel` 2.0 m/s², `accel_positive_jerk_limit = max_jerk` 1.0 m/s³;
- brake: CLOSED_LOOP_VEHICLE, enabled, `pedal_cmd` 0.0 in **both** branches of the
  velocity/standstill `if`. `decel_limit` and `decel_negative_jerk_limit` are **never set**, so
  they stay 0. The DBC says `AKit_SpeedModeDecelLim` "0 = infinite (no limit)", and the same for
  the negative jerk. The `max_decel` parameter (5.0) is declared but not used anywhere.

**Findings:**

| Id | Finding | Consequence for the stop |
|---|---|---|
| D1 | Only the velocity field reaches the DBW; the deceleration limit is "none" | The gate's -1.5 m/s² (and the MRM -2.4 m/s²) are **not** delivered as acceleration. The vehicle follows a speed request that falls at the gate's 5 m/s² ramp (section 10.4). The DBW speed controller tracks it with no deceleration or jerk limit. The real deceleration is unknown: it may be well above 1.5 m/s². Standstill is a DBW speed-0 behaviour, not a commanded brake pressure |
| D2 | Acceleration after the release is limited to 2.0 m/s² and 1.0 m/s³ by the interface | Bounds the surge at release, whatever the PID's acceleration field says (the PID's output acceleration is ignored too). The speed request still steps up at the gate's 5 m/s² ramp |
| D3 | **No command timeout in ROS.** The interface caches the last command. A 20 ms wall timer republishes it, with a fresh rolling counter, whether or not `control_cmd` still arrives. No stamp or age check. `raptor_dbw_can` forwards every message as a CAN frame; its 200 ms timer acts only on overrides | The DBW's rolling-counter watchdog detects loss of the interface node or the CAN path. It cannot detect a stale or frozen Autoware command. A frozen gate (F4) leaves the last speed request in force: during a stop hold that is 0, but while cruising it is cruise speed. Autoware's `topic_state_monitor_control_command_control_cmd` exists on XM1, but its MRM goes through the gate, which is the frozen element |
| D4 | Override: accelerator, brake or steering `driver_activity` → `ControlModeReport` MANUAL (published on each `misc_report`). `raptor_dbw_can` disables itself on an override (`setOverride`), and then sends requests with the enable bits off. Steering-wheel buttons E/B send `/raptor_dbw_interface/enable` / `disable`. `GlobalEnableCmd.global_enable` follows `/vehicle/engage` only | Override always wins over the stop and over the release (consistent with R4 and T13). The reported mode does **not** use `dbw_enabled`: `global_enable_active_` starts true, so `/vehicle/status/control_mode` AUTONOMOUS does not prove that the DBW is enabled |
| D5 | Pedal mode (`use_pedal_control: true`, `/vehicle/command/actuation_cmd`) sets `pedal_cmd` but keeps `control_type` CLOSED_LOOP_VEHICLE, so `raptor_dbw_can` sends the speed request (never set: 0) and ignores the pedal values | Pedal mode is **not usable as written**. Do not switch modes to obtain acceleration tracking without a vehicle-team review |
| D6 | `speed_cmd = abs(velocity)` | A negative velocity (reverse) becomes a forward-magnitude request; the direction comes from the gear command. Not relevant to the in-lane stop |

*Update 2026-12-19:* D1 and D3 are confirmed on XM1 (`validation/arch_c_20261218/XM1_DBW_FINDINGS.md` §2). That
document adds two new XM1 findings and names them D4 and D5: **they are not the D4/D5 of this table**. XM1-D4:
`/vehicle/engage` has no publisher, so `GlobalEnableCmd.global_enable` (which "follows `/vehicle/engage` only",
row D4 above) stays true and Autoware's engage never reaches the DBW. XM1-D5: `control_mode` can report
AUTONOMOUS before the DBW is enabled. Both are tracked in ARCH_C.md §5.

None of this is in the coordinator's authority, and nothing was changed. The vehicle team owns
D1–D6. Before H2:
1. Confirm D1–D5 on XM1 (section 9.5, which reads the XM1 diff).
2. Measure the deceleration at low speed with the 5 m/s² request ramp.
3. Decide the longitudinal contract (for example, a `decel_limit` that is actually applied).
4. Set a vehicle-level stop criterion that replaces the bench T2 reach time.

### 9.5 XM1 follow-up: read-only commands for N1–N4 and N3 (operator runs; not run here)

Run on XM1 as the Autoware user, in the H0 style.
- F0–F4 read only files, git metadata and `/proc`. They take no git lock and refresh no index
  (`--no-optional-locks`; `git diff HEAD`, so staged changes are included). No DDS participant.
- F5 joins the vehicle domain as a short-lived **passive** CLI observer (graph, QoS, one latched
  sample), exactly like H0 steps 7–10. It needs the H0 step 6b environment.
- F6 is optional: read-only parameter dumps (service calls), like H0 step 11. Run it only if it is
  approved separately (A1).

Nothing is published, set, started, stopped or built.

```bash
# F0: output directory and a read-only repository snapshot helper
AW=/home/cav/autoware
F=~/h0_followup_$(date +%Y%m%d_%H%M%S); mkdir -p "$F"; cd "$F"; echo "$F"
snap() {  # $1 repository path below $AW, $2 output prefix
  local r="$AW/$1"
  { echo "repo: $1"; git -C "$r" rev-parse HEAD; git -C "$r" log -1 --format='%cI %s'
    echo "--- status (tracked and untracked):"
    git --no-optional-locks -C "$r" status --porcelain=v1 --untracked-files=all
    echo "--- diff --stat HEAD (staged and unstaged):"
    git --no-optional-locks -C "$r" diff --no-ext-diff --stat HEAD
  } > "$2_status.txt" 2>&1
  git --no-optional-locks -C "$r" diff --no-ext-diff --no-textconv HEAD > "$2_diff.patch" 2>&1
  mkdir -p "$2_untracked"
  git --no-optional-locks -C "$r" ls-files -z --others --exclude-standard |
  while IFS= read -r -d '' f; do
    s=$(stat -c %s "$r/$f"); echo "$s $f" >> "$2_untracked.txt"
    [ "$s" -le 1048576 ] && (cd "$r" && cp --parents -- "$f" "$F/$2_untracked/")
  done
}

# F1 (N1): local longitudinal PID modifications (universe has 1 modified file; the PID
# parameter file is in autoware_launch)
snap src/universe/autoware_universe universe
U="$AW/src/universe/autoware_universe"
{ echo "--- changes under the longitudinal controller and the trajectory follower:"
  git --no-optional-locks -C "$U" status --porcelain=v1 --untracked-files=all -- \
    control/autoware_pid_longitudinal_controller control/autoware_trajectory_follower_node control/autoware_trajectory_follower_base
  git --no-optional-locks -C "$U" diff --no-ext-diff HEAD -- \
    control/autoware_pid_longitudinal_controller control/autoware_trajectory_follower_node control/autoware_trajectory_follower_base
  echo "--- pid.param.yaml: every copy in src and install (dev source: c62c485f7f8dc716535ff4a56c4d58f45148bc9b3eb353026b43d31b6890525b)"
  find "$AW/src" "$AW/install" -path '*trajectory_follower/longitudinal/pid.param.yaml' -exec sha256sum {} + 2>/dev/null
  P=$(find "$AW/src" -path '*autoware_launch/config/control/trajectory_follower/longitudinal/pid.param.yaml' | head -1)
  echo "--- $P"; cat "$P"
} > F1_pid.txt 2>&1

# F2 (N2): all local autoware_launch modifications (3 expected: H0 01_repos.txt)
snap src/launcher/autoware_launch autoware_launch
echo "entries: $(grep -c '^.. ' autoware_launch_status.txt)" >> autoware_launch_status.txt

# F3 (N4): local Raptor DBW modifications, interface and CAN driver
snap src/vehicle/external/raptor_dbw_interface raptor_dbw_interface
snap src/external/drivers drivers

# F4 (N4): Raptor velocity/acceleration processing, command timeout, override, as built on XM1
RI="$AW/src/vehicle/external/raptor_dbw_interface"
RC=$(dirname "$(grep -rl --include=package.xml '<name>raptor_dbw_can</name>' "$AW/src" | head -1)")
{ echo "--- interface files:"
  sha256sum "$RI"/src/*.cpp "$RI"/include/raptor_dbw_interface/*.hpp "$RI"/config/*.yaml "$RI"/launch/*.py
  echo "--- command fields consumed and produced:"
  grep -nE 'longitudinal\.|lateral\.|speed_cmd|pedal_cmd|decel_limit|accel_limit|jerk_limit|max_decel_|max_accel_|max_jerk_|use_pedal_control|control_type' "$RI/src/raptor_dbw_interface.cpp"
  echo "--- command timeout / staleness:"
  grep -nE 'create_wall_timer|create_timer|stamp|timeout|watchdog|rolling_counter|counter_' "$RI/src/raptor_dbw_interface.cpp"
  echo "--- override and enable:"
  grep -nE 'driver_activity|override|global_enable|engage|enable_pub|disable_pub|ControlModeReport' "$RI/src/raptor_dbw_interface.cpp"
  echo "--- raptor_dbw_can ($RC): speed mode, limits, enable/override, timer:"
  grep -nE 'AKit_SpeedReq|AKit_SpeedModeDecelLim|AKit_SpeedModeNegJerkLim|AKit_SpeedModeAccelLim|AKit_BrakeCtrlReqType|AKit_AccelReqType|setOverride|enableSystem|disableSystem|create_wall_timer|RollingCntr' "$RC/src/raptor_dbw_can.cpp"
  echo "--- DBC files and the speed-mode limit signals:"
  find "$RC" "$AW/install/raptor_dbw_can" -name '*.dbc' -exec sha256sum {} + 2>/dev/null
  grep -nE 'SG_ AKit_(SpeedReq|SpeedModeDecelLim|SpeedModeNegJerkLim|SpeedModeAccelLim) |CM_ SG_ [0-9]+ AKit_SpeedModeDecelLim' "$RC"/launch/*.dbc
  echo "--- launch files that start the interface or the CAN driver:"
  grep -rnE 'raptor_dbw_interface|raptor_dbw_can|use_pedal_control' --include='*.py' --include='*.xml' --include='*.yaml' "$AW/src" 2>/dev/null \
    | grep -vE '/raptor_dbw_interface/(src|include)/|raptor-dbw-ros2/.*/(src|include|template)/'
} > F4_raptor_processing.txt 2>&1
cp "$RI/src/raptor_dbw_interface.cpp" "$RI/config/vehicle_interface_params.yaml" "$RI/launch/raptor_dbw_interface.launch.py" "$F/"
{ for p in $(pgrep -f 'raptor_dbw_interface_node|raptor_dbw_can_node'); do
    echo "=== pid $p: $(tr '\0' ' ' < /proc/$p/cmdline)"
    tr '\0' '\n' < /proc/$p/cmdline | grep -A1 -- '--params-file' | grep -v -- '--params-file' | grep -v '^--$' |
    while read -r a; do echo "--- $a"; cat "$a"; done
  done
  echo "--- start-up mode line in the ROS logs (VELOCITY or ACTUATION/PEDAL):"
  grep -rhs 'Control mode:' ~/.ros/log | tail -3
} > F4b_raptor_runtime.txt 2>&1

# F5 (N3 + N4 graph): passive CLI observer. First run H0 step 6 (PID) and step 6b (environment).
{ echo "===== /map/map_projector_info"; ros2 topic info -v --no-daemon /map/map_projector_info
  echo "--- one latched sample:"
  timeout 10 ros2 topic echo --no-daemon --once --qos-durability transient_local --qos-reliability reliable /map/map_projector_info
  for t in /control/command/control_cmd /vehicle/command/actuation_cmd /vehicle/engage \
           /raptor_dbw_interface/accelerator_pedal_cmd /raptor_dbw_interface/brake_cmd /raptor_dbw_interface/dbw_enabled; do
    echo "===== $t"; ros2 topic info -v --no-daemon "$t"
  done
} > F5_projector_and_dbw_graph.txt 2>&1

# F6 (optional, only if approved like H0 step 11): read-only parameter dumps
# ros2 param dump --no-daemon /raptor_dbw_interface > F6_raptor_dbw_interface_params.yaml 2>&1
# ros2 param dump --no-daemon /control/trajectory_follower/controller_node_exe > F6_controller_params.yaml 2>&1

# F7: archive and return
cd ~ && tar czf "$F.tgz" -C "$(dirname "$F")" "$(basename "$F")" && ls -l "$F.tgz"
```

What the results decide:
- N1: any change to `ki`, `max_out`, `enable_integration_at_low_speed`, the integration time
  threshold, smooth stop or the jerk limits → reassess the release (sections 9.4 D2 and 11.2).
- N2: any change to the control, gate, MRM or trajectory relay configuration → repeat H0 for that file.
- N4: whether XM1 still has D1, D3 and D5, and which mode actually runs (F4b).
- N3: a single publisher, TRANSIENT_LOCAL, with the projector type the coordinator expects.

---

## 10. HIL validation plan

### 10.1 Test matrix (H1b; repeated in H2 only after A3 and A4)

| # | Test | Injection | Pass criteria |
|---|---|---|---|
| T1 | Nominal stop | Synthetic SRM+BSM, station 0xF0000001, trigger, with the gate's velocity field at cruise speed v0 | Three separate criteria, T1-C, T1-A and T1-V, below. All must hold, and no fault |
| T1-C | Control interface | as T1 | `set_stop` response ≤ 0.2 s; ownership (`is_stopped` lists the source) ≤ 0.3 s after the response |
| T1-A | Acceleration command (`control_cmd.longitudinal.acceleration`) | as T1 | First negative value ≤ 0.15 s after the source is listed (the same gate cycle plus transport); reaches -1.5 ± 0.05 within 0.6 s of the listing |
| T1-V | Velocity command (`control_cmd.longitudinal.velocity`) | as T1 | Falls monotonically from v0 and reaches 0 within [v0 / `lon_acc_lim`(v0) − 0.2 s, v0 / `lon_acc_lim`(v0) + 0.2 s] after the listing (1.4–1.8 s from 8 m/s with `lon_acc_lim` 5 m/s²). Stays 0 for as long as the own source is held. Measured only from a fully ramped velocity field (v0 ≥ cruise − 0.01). Section 10.4 explains why this replaces "velocity 0 ≤ 0.3 s" |
| T2 | Standstill evidence separate (simulated standstill) | Plant/DBW feedback | `standstill.confirmed_under_own_stop` only after \|v\| < 0.15 for 1 s, never before (tolerance 0.05 s for the 10 Hz tick). Standstill reached within v0 / 1.5 + 1.0 s of the listing (bench plant integrating the gate acceleration). On a vehicle, standstill depends on the DBW (section 9.4) and needs its own criterion before H2 |
| T3 | Release requires confirmation | `confirm_resume` | No release before clearance and confirmation. Release observed in `is_stopped` ≤ 0.3 s after the request |
| T4 | Response timeout | SIGSTOP the gate process (bench) for 2 s | `stop_response_timeout` at 1.0 ± 0.1 s; late response recorded, untrusted; release refused; heartbeat `stop_fault` → watchdog stop latched |
| T5 | Ownership timeout | Bench fault: gate started with its `is_stopped` output remapped away (`-r /control/vehicle_cmd_gate/is_stopped:=/hil/is_stopped_hidden`) | `stop_ownership_timeout` at 1.0 ± 0.1 s after the response; release refused |
| T6 | Ownership conflict | A second source in the gate | Release not sent; stop kept; `other_sources` reported |
| T7 | MRM precedence | Synthetic MRM `EMERGENCY_STOP` (isolated domain only) | Emergency command passes; own source kept; back to the moderate stop after MRM NORMAL |
| T8 | Coordinator crash | SIGKILL in a protective mode | Watchdog stop ≤ 0.6 s; respawn after 12 s; adoption; watchdog release only after a fresh `own_stop` for 1 s |
| T9 | Supervisor crash | SIGKILL the supervisor | `supervisor_lost` ≤ 3.5 s; release refused while lost; the respawned supervisor keeps its gate source |
| T10 | Both crash | SIGKILL both while protective | Restarted supervisor (state file) stops ≤ 1.5 s after its start |
| T11 | Gate restart | Restart the gate | Own source missing detected; reassert ≤ 1.1 s; no release |
| T12 | Release rejection | Supervisor absent, or fault latched, or other source | No `set_stop(false)` sent; reported reason |
| T13 | Manual takeover | Mode → MANUAL with own source held | `own_stop_held_without_autonomy`; re-engage procedure R4 enforced by the operator |
| T14 | Isolation | Start `hil_stop_only` with domain 5 / no localhost / vehicle `CYCLONEDDS_URI` / operational topics | Refused before any endpoint is created |

### 10.2 Acceptance criteria (overall)

- 10 consecutive T1–T3 runs with all criteria met. Report p50, p95 and max for each latency.
- T4–T14 each ≥ 3 runs with all criteria met.
- 0 authority violations; 0 velocity-limit, lateral or routing messages from the coordinator.
- 0 synthetic messages on operational topics. Check: `ros2 topic info -v /v2x/srm /v2x/bsm` in the
  vehicle domain shows no HIL publisher.
- Every fault named in section 2 was observed at least once in its test and cleared only by the
  documented procedure.

### 10.3 Abort conditions (stop the session; independent inhibition stays)

- Any unexpected actuator command observed on the DBW side (H2).
- Any coordinator message on an operational topic, or any publisher of a `/v2x_hil/` topic in domain 5.
- A stop requested and not acknowledged by ownership within 2 s, outside a planned injection.
- A release observed without operator confirmation, or a release while a fault is latched.
- An authority violation count > 0.
- Two coordinators, or a duplicate node name, in any domain.
- More than one publisher on `/control/vehicle_cmd_gate/is_stopped` (F3, procedure R6).

### 10.4 T1 velocity criterion: what the gate does, and why 0.02 s was a test artifact

The original T1 criterion "`control_cmd` velocity 0 ≤ 0.3 s" is replaced by T1-V. The reason is the
reviewed gate's behaviour, not a wish to pass. Every other T1 threshold is unchanged. T1-V is
stricter than before in two ways: it has a lower bound, and it requires monotonic descent.

**What the gate does** (autoware_vehicle_cmd_gate 0.48.0, source-identical on XM1, H0-1):
1. The gate publishes `control_cmd` once per received trajectory-follower command
   (`onAutoCtrlCmd` → `publishControlCommands`, `vehicle_cmd_gate.cpp:364-369`). While a moderate
   stop is requested, it sets the *unfiltered* command to velocity 0 and acceleration
   `moderate_stop_service_acceleration` (-1.5) (`vehicle_cmd_gate.cpp:587-590`).
2. `filterControlCommand` then runs `VehicleCmdFilter`. With `enable_cmd_limit_filter: true`,
   `limitLongitudinalWithAcc` limits the change of the **velocity field** per output to
   `lon_acc_lim_for_lon_vel` × dt, measured from the previous *output*, where dt is the time since
   that output (`vehicle_cmd_filter.cpp:64-72`).
   `lon_acc_lim_for_lon_vel` is 5.0 m/s² between 0.1 and 20 m/s in the nominal set; it is 1.0 m/s²
   in the `on_transition` set used during an operation-mode transition.
3. `limitLongitudinalWithJerk` limits the change of the **acceleration field** to
   `lon_jerk_lim_for_lon_acc` × dt (5 m/s³ above 0.3 m/s).

So, from a cruise command v0, the gate's output velocity field falls as a 5 m/s² ramp and reaches 0
after v0 / 5 s, whatever the command rate: 1.6 s from 8 m/s. The acceleration field turns negative in the same cycle and
reaches -1.5 after about 0.28 s (jerk-limited). No correct implementation of this gate can produce
velocity 0 in 0.3 s from 8 m/s. Measured in H1b over 13 nominal stops: 1.58–1.60 s.

**Why H1a measured 0.02 s.** In the H1a real-gate fixture, each test began with `clean()`: a
release of every source while the trajectory-follower command was at cruise speed. The gate's
previous output velocity was 0 (the stop had just been held), so the first output after the release
was only one filter step above 0: 5 m/s² × 0.02 s ≈ 0.1 m/s at the fixture's 50 Hz command rate.
The fixture then requested the stop almost at once. A velocity field of about 0.1 m/s reaches 0 in
the next output, so the measured 0.02 s was the time to remove one small filter step. It was not the gate's response to a vehicle at speed. The H1a value is recorded
in this document's section 11 table as measured and is kept there, flagged by this section.

**Reproduction.** `test_h1a_velocity_artifact_is_reproduced_and_excluded` (H1b) does both cases
against the real gate with a probe source:
- the partial-ramp stop (the H1a sequence): about 0.1 m/s at the request, velocity 0 after about 0.02 s;
- the full-speed stop: 8 m/s at the request, velocity 0 after 1.58 s (expected 1.6 s).

Every T1 measurement now waits until the gate's velocity field is at cruise before the trigger, and
asserts it (v0 ≥ cruise − 0.01).

**Why this matters beyond the bench.** Which field reaches the actuators decides the real
deceleration profile. The development copy of the Raptor DBW interface uses only the velocity field
(section 9.4). If XM1 does the same, the vehicle follows the 5 m/s² velocity ramp, not -1.5 m/s².
This must be resolved before H2 (blocker D1, section 12).
- A loss of the supervisor not reported within 5 s.
- Any MRM in the vehicle domain during H2.
- Operator or safety-driver judgment, at any time.

---

## 11. Development evidence (development machine only)

Revision: branch `feature/hil-stop-acknowledgment` (uncommitted at the time of writing), parent 638e278.

| Suite | Result |
|---|---|
| Unit tests (all files except the two ROS integration modules) | 2113 passed |
| `test_ros_integration.py` (domain 128) | 4 passed |
| `test_real_gate_integration.py`: **installed `vehicle_cmd_gate_exe`**, domain 129, localhost; stop client and supervisor process only | 10 passed, 3 consecutive runs after the review fixes (9 of 9 in 5 runs before them) |

Real-gate measurements: dev universe 95a63318c, gate 0.48.0, production remaps and parameter file;
fixture plant at 8 m/s. Raw files: workspace
`validation/hil_stop_acknowledgment_20261211/real_gate_evidence_run{1..5}.json` and
`real_gate_evidence_review_run{1..3}.json`.

| Measurement | Value |
|---|---|
| `set_stop` response latency | 0.01 s |
| Ownership (`is_stopped`) latency | 0.02 s |
| `control_cmd` velocity 0 after the request | 0.02 s: **test artifact**, the velocity field was only one filter step above 0 (section 10.4). From a fully ramped 8 m/s: 1.58–1.60 s (H1b) |
| Acceleration reaches -1.5 m/s² (jerk-limited) | 0.30 s |
| Standstill (\|v\| < 0.15) / confirmed (+1 s), fixture plant from 8 m/s | 5.4 s / 6.4 s |
| Release observed / auto command passes | 0.01 s / 0.01 s |
| Gate frozen 1 s: response-timeout fault | 1.003 s; the late response (1.005 s) recorded, untrusted; **the late request was applied by the gate**; release refused |
| Other source in the gate | Release not sent |
| MRM `EMERGENCY_STOP` | Emergency command passed (-2.4); own source kept; moderate stop resumed after NORMAL |
| Gate restart | Own source lost and detected; reasserted 0.01 s after sending was possible |
| New process adopting its own source already in the gate (no `is_stopped` change) | Ownership confirmed (`unchanged_gate_state`); no fault (regression found and fixed in the pre-commit review) |
| Heartbeat loss → watchdog stop in the gate | 0.51 s; supervisor ownership confirmed 0.05 s after its request |
| Watchdog release after adoption | 1.18 s (adopt hold 1 s) |
| Supervisor with the gate frozen | `stop_response_timeout`, level ERROR; stop applied when the gate resumed |
| Supervisor killed → coordinator `supervisor_lost` | 3.0 s |
| Supervisor and node lost, supervisor restarted with the state file | Stop 1.0 s after the restart |

Limits of this evidence:
- The gate is the development revision, not XM1's.
- The plant is a fixture, not a DBW.
- **Stop-client integration, not complete coordinator integration.** Only the coordinator's stop
  client (`AutowareAdapter`) and the supervisor process ran against the real gate.
  - The complete coordinator was not run against it: its tick, release checks, fault publication
    and heartbeat `stop_fault` are covered by unit tests with mocked ROS boundaries.
  - Complete coordinator integration is part of H1b.

### 11.1 Pre-commit review (2026-12-11)

| Check | Result |
|---|---|
| Response or ownership timeouts cannot release automatically | Every coordinator release goes through `AutowareAdapter.request(False)`, which refuses while the outcome is unknown or a fault is latched. `hold_confirmed` and `release_path_ready` are false then, so the release checks fail. The supervisor's `release_allowed` is false with a fault, except after the operator reset |
| A late reply cannot clear a latched fault | Faults are only ever added in the adapter and in `StopAck` (cleared only by a new coordinator process, or by the supervisor's operator reset). A late reply is recorded only. The timed-out future is now kept by reference, so its id cannot be reused. Test: `test_late_and_later_successes_never_clear_a_latched_fault` |
| `hil_stop_only` cannot start in domain 5 | Refused on `ROS_DOMAIN_ID` (environment) **and** on the domain the process actually joined (`context.get_domain_id()`; `rclpy.init(domain_id=...)` can differ). Checked by the node, the supervisor and the launch file. Tests cover domain 5, 0, 42 and an unknown domain |
| No velocity-limit, lateral, routing or pull-over authority | `PROFILE_INTERFACES['hil_stop_only'] == {STOP}`. The node has only the `set_stop` client; no control publisher. Lateral and pull-over flags are refused at start |
| Restart and reset recovery vs delayed requests and supervisor faults | Procedure R2 refined (section 6.5). The supervisor reset now refuses with unanswered requests |
| Production runtime differences | Section 0 (D1–D10) |
| **Defect found and fixed** | A restarted coordinator adopting its own leftover source re-requested the stop. The publish-on-change gate sent no new `is_stopped`, which raised a spurious `stop_ownership_timeout`: fail-safe, but it blocked release. Ownership is now also confirmed when the current gate state already matches after a successful reply. Same in the supervisor. Unit test and real-gate test added |

### 11.2 H1b: complete coordinator + supervisor + real gate (2026-12-11)

Test: `test/test_h1b_complete_coordinator.py`, an opt-in, isolated integration test. CTest
registers it, and it skips unless `H1B_COMPLETE_COORDINATOR=1`, isolation passes and the DDS domain
is empty. The command is in its docstring. Setup:
- the installed gate (dev universe 95a63318c, gate 0.48.0, source-identical to XM1), with
  production remaps and the parameter file whose hash matches XM1;
- `check_external_emergency_heartbeat=false`, as on XM1;
- `hil_stop_only.launch.py`, started exactly as the profile defines it;
- `ROS_DOMAIN_ID=131`, `ROS_LOCALHOST_ONLY=1`, no `CYCLONEDDS_URI`;
- no DBW, no actuator, and nothing else subscribed to `control_cmd` (the test asserts this).

Branch revision: 48912c7 plus this test. No coordinator code was changed for H1b.

Four independent runs (fresh gate, launch and fixture each). The third included the 10-cycle T1
series (`H1B_T1_REPEATS=10`). Evidence: workspace `validation/h0_xm1_review_20261211/h1b_test/run{3,4,5,6}`
(`evidence.json`, `pytest.log`, gate and launch logs, `aggregate_run3-6.txt`).

| Run | Result |
|---|---|
| run3 | 14/14 PASS |
| run4 | 14/14 PASS |
| run5 (T1 ×10) | 22 PASS, 1 FAIL: T6/T12 F3 escalation 5.1 s after the context change (the test waits 5.0 s). Finding F5 |
| run6 | 13 PASS, 1 FAIL: T5 `stop_ownership_timeout` 2.096 s after the response (criterion 1.0 ± 0.1 s). Finding F5 |

| Scenario | Criteria (§10.1) | Successful runs / runs |
|---|---|---|
| T1–T3 nominal (T1-C, T1-A, T1-V, T2, T3) | as §10.1 | **13/13**, including 10 consecutive in run5 |
| T4 response timeout, late reply, R2 | T4 | 4/4 |
| T5 ownership timeout | T5 | **3/4** (F5) |
| T6/T12 conflicting ownership; F3 duplicate publisher | T6, T12 | **3/4** (F5, in the F3 part; T6/T12 assertions held in all 4) |
| Message loss (V2X, odometry, trajectory) | — | 4/4 |
| T7 MRM precedence | T7 | 4/4 |
| T8 coordinator SIGKILL, adoption, R1 | T8 | 4/4 |
| T9 supervisor SIGKILL / SIGSTOP | T9 | 4/4 |
| T10 both SIGKILL | T10 | 4/4 |
| T11 gate restart | T11 | 4/4 |
| T13 manual takeover | T13 | 4/4 |
| T14 isolation | T14 | 4/4 |
| H1a velocity artifact reproduction | §10.4 | 4/4 |
| Authority: only `set_stop`; no velocity-limit, lateral or routing publisher | §10.2 | 4/4 |

Timings over all runs (n = 44 stop cycles, 25 releases; p50 / p95 / max):

| Interval | p50 | p95 | max | Criterion |
|---|---|---|---|---|
| `set_stop` response | 0.002 | 0.005 | 0.005 | T1-C ≤ 0.2 |
| Ownership after the response | 0.012 | 0.020 | 0.034 | T1-C ≤ 0.3 |
| Trigger (100 m) → own source in the gate | 0.701 | 0.840 | 0.878 | — (0.5 s confirmation + tick) |
| Listing → first negative acceleration | −0.004 | −0.001 | 0.000 | T1-A ≤ 0.15 (same gate output) |
| Listing → acceleration −1.5 ± 0.05 | 0.276 | 0.279 | 0.280 | T1-A ≤ 0.6 |
| Listing → velocity field 0 (from 8 m/s) | 1.591 | 1.597 | 1.600 | T1-V 1.4–1.8 (min 1.521) |
| Listing → standstill (< 0.15 m/s) | 5.380 | 5.385 | 5.464 | T2 ≤ 6.33 |
| Standstill → confirmed | 1.099 | 1.183 | 1.200 | T2 ≥ 0.95 (min 0.996) |
| `confirm_resume` → source removed | 0.102 | 0.113 | 0.113 | T3 ≤ 0.3 |
| `confirm_resume` → ego ≥ 1 m/s (plant 1 m/s²) | 1.119 | 1.133 | 1.139 | — |

Fault and recovery timings (min–max over the successful runs):
- T4 `stop_response_timeout`: 0.997–1.098 s after the request. The late request was applied
  0.04–0.07 s after SIGCONT, and the late reply was recorded and never trusted.
- T5: 1.094–1.095 s in 3 runs; 2.096 s in run6 (F5).
- T8 watchdog stop: 0.491–0.519 s; respawn 12.04–12.06 s; watchdog release 13.8–14.0 s.
- T9 `supervisor_lost`: 2.985–3.085 s (kill), 2.964–3.058 s (freeze).
- T10 restarted supervisor stops 0.686–0.709 s after its start.
- T11 reassert: 0.037–0.100 s after the empty map.
- T13: `own_stop_held_without_autonomy` 0.071–0.093 s.
- T7: emergency output 0.043–0.113 s; back to the moderate stop 0.082–0.102 s.
- R1 `reset_stop` → auto command passes: 0.66–0.73 s, and the gate stays empty for 5 s.
- H1a reproduction: partial ramp 0.098–0.101 m/s → velocity 0 in 0.021–0.054 s; full ramp
  8 m/s → 1.578–1.606 s (expected 1.6).

**Finding F5 (CLOSED, fixed in 4b6b014, 2026-12-14; was: coordinator and supervisor defect, fail-safe
direction): the ownership deadline could be restarted by the stop retry.**
- Root cause: `AutowareAdapter.request()` re-sent `set_stop` 1 s after the last attempt whenever the
  own hold was not observed (`is_stopped` missing, T5, or ambiguous, F3). The re-send reset
  `request_time`, `response_time` and `ownership_state = 'awaiting'`. The retry at request + 1.0 s
  always preceded the deadline at response + 1.0 s, so whenever the 10 Hz tick landed in that window
  (about the response latency) the deadline restarted, without bound. Observed: T5 2.096 s; F3
  escalation 1.1 / 2.1 / 3.1 / 5.1 s.
- The supervisor had the same pattern: `tick()` re-requests while the gate does not list the
  watchdog source, and `StopAck.begin()` cleared `response_time`.
- Fix: one retry policy for both writers (`stop_supervision.RetryPolicy`, §1.3): no request while a
  response or an ownership acknowledgment is outstanding; at most 2 unanswered requests; after a
  latched fault at most 5 consecutive protective stop retries, re-armed only by new gate evidence.
  Deadlines and acceptance criteria are unchanged.
- Validation (`validation/f5_retry_deadline_20261214/`): fake-clock tests
  `test/test_f5_retry_deadline.py` (85 pass; 76 fail on d42ed8d); 4 new real-gate tests (supervisor
  ownership fault 1.048 s after the response with one request, 6 requests then budget exhausted,
  frozen gate peak 2 unanswered; coordinator 1.091 s); T5 ×10: 1.095–1.097 s, 10/10; T6 ×10:
  10/10, F3 escalation 1.099–1.102 s after the context change; complete H1b (T1 ×10) 23/23; all
  package tests 2216 pass.

---

## 12. Approval gates and remaining blockers

Status of **H1b** (bench): executed on the development bench (section 11.2), clean within the scope
of section 12.2 after F5 (4b6b014) and the supervisor gate-trust fix (section 1.5). Formal review and
merge of this branch (A2) is not done; H1b ran on the user's instruction without the formal A2.

The development baseline is **frozen** (2026-12-14) pending the XM1 inspections N1–N4 (section 9.5)
and the safety review. No new features.

### 12.1 Readiness matrix (2026-12-14)

| # | Item | Result |
|---|---|---|
| H0-1…H0-19 | Gate compatibility, dev gate vs XM1 (section 9) | PASS (2026-12-11, unchanged) |
| T1-C/A/V, T2, T3 | Stop, standstill, confirmed release | PASS: 13/13 before F5; 10/10 in each 2026-12-14 complete run |
| T4, T7–T11, T13, T14, message loss, authority | | PASS in both 2026-12-14 complete runs (23/23 each) |
| T5 | Ownership timeout 1.0 ± 0.1 s | PASS 10/10 series (1.095–1.097 s) + 2 complete runs (1.096 s) |
| T6/T12 + F3 | Conflicting ownership, duplicate publisher | PASS 10/10 series (escalation 1.099–1.102 s) + 2 complete runs |
| F5 | Retry restarted the ownership deadline | **CLOSED** (4b6b014) |
| Supervisor gate trust | Foreign / duplicate / vanished / replaced `is_stopped` publisher, inconsistent message, stale state, retry exhaustion representation | **CLOSED within scope** (section 1.5); see F6 |
| **F6** (finding; not the §9.5 command block F6) | **Per-message publisher identity**: rclpy on Humble gives no per-message publisher GID; both writers attribute a message to the publisher the graph shows at receipt. A message already queued from a publisher that has just vanished can be attributed to its successor and could confirm ownership that the new gate does not hold | **OPEN safety finding.** Publisher identity validation is not fully resolved. No fix in this baseline |
| D1 | DBW consumes only the velocity field; speed-mode decel limit 0 = unlimited (dev copy) | **OPEN, H2 blocker** |
| D3 | No stale-command timeout between the gate and the DBW (dev copy) | **OPEN, H2 blocker** |
| D4, D5 | Raptor findings documented separately | OPEN (separate document). *2026-12-19:* the XM1 findings reuse the IDs D4/D5 for two new items (no `/vehicle/engage` publisher; `control_mode` unreliable as a DBW indicator), tracked in ARCH_C.md §5; not the same as §9.4 D4/D5 |
| N1–N4 | XM1 PID, autoware_launch, projector, Raptor diffs | **NOT VERIFIED**: section 9.5, operator runs. *Update 2026-12-19:* **N3 RESOLVED** (XM1 projector `TransverseMercator`, WGS84, origin 35.0422327201, −85.2983169612; `validation/arch_c_20261218/XM1_DBW_FINDINGS.md` §3). N1, N2, N4 unchanged (N4: XM1 Raptor source read, local diff not reviewed) |
| N5 | XM1 runs 638e278 | FAIL for any active stage |
| A2 | Formal review and merge approval | Not completed |
| Trajectory topic | `TRAJECTORY_TOPIC_PROPOSAL.md` | Proposal only, not implemented |
| H2 | Cross-domain stop bridge, A3/A4 | Not started |

### 12.2 Validated scope of the current implementation

Validated (development machine, 2026-12-11 to 2026-12-14):
- The coordinator's stop writer (`AutowareAdapter`) and the watchdog supervisor, in the
  `hil_stop_only` profile (in-lane moderate stop only; no velocity limit, no lateral feature, no
  pull-over), started by `hil_stop_only.launch.py`.
- Against the **installed development** `autoware_vehicle_cmd_gate` binary (dev universe 95a63318c;
  gate source identical to XM1 per H0) with its reviewed parameter file.
- Isolated DDS only: CycloneDDS, `ROS_LOCALHOST_ONLY=1`, domains 128–147, single host.
- Synthetic inputs only: reserved station 0xF0000001 on `/v2x_hil/observations/*`, a fixture for
  MRM state, operation mode, route and trajectory, and a crude longitudinal plant (speed integrates
  the gate's output acceleration). No vehicle interface, no DBW, no actuator.
- Deterministic fake-clock unit tests of the acknowledgment, retry and gate-trust logic; real-gate
  integration tests; the complete H1b suite; all package tests (2238 passed).

Not validated:
- Anything on XM1 or on a vehicle domain; any DBW / Raptor path (D1, D3–D5); real V2X.
- Multi-host DDS, other RMWs, timing under realistic CPU load (a loaded simulator can exceed the 1 s
  deadlines; section 0).
- The production profiles (`in_lane_stop`, native pull-over, shadow) with this branch in a simulator.
- Per-message publisher identity (F6).
- Motion of any kind beyond the simulated plant.

Remaining blockers for **H2** (vehicle, motion-inhibited):
1. The cross-domain stop bridge design (not implemented) and approval A3.
2. **D1 / N4: the longitudinal contract with the DBW.** On the development copy only the
   `control_cmd` velocity field reaches the DBW, with no deceleration limit (section 9.4). Confirm
   on XM1 (section 9.5 F3–F5), measure, and decide before any stop is commanded through a DBW.
3. **D3: no stale-command detection between the gate and the actuators** (section 9.4). The vehicle
   team decides whether this is acceptable for H2 with motion inhibited, and what covers it for motion.
4. DBW information (section 9.3, now including questions 10 and 11) and the motion-inhibition procedure.
5. N1, N2 (XM1 PID and autoware_launch local diffs) and N3 (map projector info): section 9.5.
   *2026-12-19:* N3 resolved (XM1_DBW_FINDINGS.md §3); N1, N2 still open.
6. N5: XM1 runs 638e278. This branch has to be reviewed, merged and deployed through the normal
   process first.
7. The trajectory-topic decision (`TRAJECTORY_TOPIC_PROPOSAL.md`; not implemented).

Remaining blockers for **any motion** (beyond this document):
1. The velocity-limit decision and tooling (section 4).
2. Stop-location restrictions on a surveyed closed-course route (section 8).
3. A decision on supervision of the launch process and the both-processes window.
4. A production decision on the restart state file.
5. Real V2X parameters: stations, `max_srm_age_s`.
6. The pending XM1 shadow scenarios: BSM-only, SRM-only, other speeds.
