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
- The **complete coordinator** (`emergency_yield_node`, with classification, policy, release checks
  and status) has **not** been run against a real gate. It is tested with mocked ROS boundaries
  only. Complete coordinator integration with the gate is a test item of H1b (section 10).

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

D1–D7 change what an operator sees during a fault, and they can make the vehicle hold a stop longer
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
| No stop response within the deadline | `stop_response_timeout` | **Retried** (1 s spacing; the per-source flag is idempotent) | **Refused** for the rest of the process | `outcome_unknown`, `uncertain_request` |
| No release response within the deadline | `release_response_timeout` | Allowed | Refused | Same; a later `is_stopped` without our source is **not** taken as a release |
| Transport exception or invalid response | `stop_outcome_unknown` | Allowed | Refused | Same |
| Success, but `is_stopped` does not list us within the deadline | `stop_ownership_timeout` | Retried | Refused | `ownership_state: timeout` |
| Success, but `is_stopped` still lists us after a release | `release_ownership_timeout` | Allowed | Refused | Same |
| A response arriving after its deadline | (none added) | — | — | `late_responses`, **never trusted**: `hold_confirmed` stays false |
| Definitive rejection (`success=false`) | none | Retried | — | `response_state: rejected` (never seen with the Autoware gate) |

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
| **H1b** (bench) | The `vehicle_cmd_gate` binary built from the **XM1 universe revision** (from H0) | Isolated, localhost, bench computer | None | Synthetic `/v2x_hil/observations/{srm,bsm}`, reserved station 0xF0000001, from a generator in the same isolated domain | Planned; needs H0 and approval A2 |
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

---

## 10. HIL validation plan

### 10.1 Test matrix (H1b; repeated in H2 only after A3 and A4)

| # | Test | Injection | Pass criteria |
|---|---|---|---|
| T1 | Nominal stop | Synthetic SRM+BSM, station 0xF0000001, trigger | Response ≤ 0.2 s; ownership ≤ 0.3 s; `control_cmd` velocity 0 ≤ 0.3 s; acceleration reaches -1.5 ± 0.05 within 0.6 s; no fault |
| T2 | Standstill evidence separate | Plant/DBW feedback | `standstill.confirmed_under_own_stop` only after \|v\| < 0.15 for 1 s; never before |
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
| `control_cmd` velocity 0 after the request | 0.02 s |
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

---

## 12. Approval gates and remaining blockers

Remaining blockers for **H1b** (bench):
1. H0 results (section 9), to fix the XM1 gate source revision.
2. Review and merge of this branch.

Remaining blockers for **H2** (vehicle, motion-inhibited):
1. The cross-domain stop bridge design (not implemented) and approval A3.
2. DBW information (section 9.3) and the motion-inhibition procedure.
3. The domain-5 publisher and QoS facts from H0.

Remaining blockers for **any motion** (beyond this document):
1. The velocity-limit decision and tooling (section 4).
2. Stop-location restrictions on a surveyed closed-course route (section 8).
3. A decision on supervision of the launch process and the both-processes window.
4. A production decision on the restart state file.
5. Real V2X parameters: stations, `max_srm_age_s`.
6. The pending XM1 shadow scenarios: BSM-only, SRM-only, other speeds.
