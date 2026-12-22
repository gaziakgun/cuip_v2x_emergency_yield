# Review guide: EV classifier (PR #1, `feature/ev-classifier`, tag `ev-classifier-freeze-2`)

This guide is for a human reviewer of PR #1. PR #1 is based on PR #2 (in-lane fixes,
`fix/in-lane-velocity-and-srm-hold`, see `REVIEW_GUIDE_IN_LANE.md` on that branch), which is
merged first. The diff against PR #2 is about 12,000 lines in 40 files; about half of it
is tests.

Status: **simulation only.** Nothing in this PR has run on the vehicle. Move Over is enabled
only in `config/sim_ev_classifier.yaml`. Every vehicle profile has `move_over.enabled: false`.

## 1. Architecture

The node (`emergency_yield_node.py`, with `ev_node.py` as a mixin) runs a 10 Hz tick. Each
emergency vehicle (station id) has its own input fusion, tracker and classifier. A single
arbiter turns the per-station responses into one decision. That decision becomes Autoware
outputs: a per-source moderate stop, a velocity limit, a lateral offset and planning factors.
A separate supervisor process watches the node's heartbeat.

```mermaid
flowchart LR
  BSM[/v2x/bsm/] --> BA[bsm_adapter]
  SRM[/v2x/srm/] --> SA[srm_adapter]
  BA --> OBS[ev_input: Observation]
  SA --> OBS
  OBS --> T[ev_time: source time, latency]
  T --> F[input_fusion: association, conflicts, coasting]
  F --> TR[emergency_tracker]
  TR --> G[route_geometry: route frame, corridor, junctions]
  G --> C[ev_classifier: class + hysteresis]
  C --> CO[ev_coordinator: per station, follow / queue stop, Move Over scene]
  CO --> MO[move_over: approach, pass, hold, resume]
  CO --> AR[response_arbiter: trigger, priority, minimum limit]
  MO --> AR
  AR --> N[emergency_yield_node + ev_node]
  N -->|set_stop source cuip_v2x_emergency_yield| GATE[(vehicle_cmd_gate)]
  N -->|max_velocity_candidates, standstill latch| SEL[(velocity limit selector)]
  N -->|lateral_offset| BPP[(behavior path planner)]
  N -->|planning_factors, status| UI[(RViz / AD API)]
  N -->|heartbeat 10 Hz| SUP[yield_supervisor]
  SUP -->|set_stop source ..._watchdog| GATE
  SUP -->|/diagnostics, supervisor/status| UI
```

The distance (SRM) policy from PR #2 is still the fallback when `ev_classifier.enabled` is
false (the legacy vehicle profiles). The in-lane stop, native pull-over and the SRM-timeout
hold from PR #2 are reused unchanged: the classifier only decides *when* and *for whom* they run.

## 2. Files ranked by safety risk

Highest first. "Look for" lists what a reviewer should check in each file.

| # | File | Look for |
|---|---|---|
| 1 | `cuip_v2x_emergency_yield/emergency_yield_node.py` | The tick order (inputs, decision, outputs, heartbeat last). Every path that releases the own stop or clears the own limit. `on_stop`: adopting a watchdog stop marks the context as changed, so it cannot be released automatically. Shutdown never releases a held stop. `actions_inhibited` honoured everywhere. |
| 2 | `cuip_v2x_emergency_yield/ev_node.py` | `ev_velocity_limit`: 0.25 m/s floor and the **standstill latch**. Lateral offset ownership (Move Over shift vs oncoming right bias). Parameter declaration and validation. Move Over refused on vehicle profiles. |
| 3 | `cuip_v2x_emergency_yield/response_arbiter.py` | The arbiter always takes the **minimum** limit. Yield triggers cannot be suppressed by a lower-priority class. `follow_for`: stopped vehicles are queued, moving ones followed, unknown ones held at 152.4 m. Crossing stop feasibility. |
| 4 | `cuip_v2x_emergency_yield/move_over.py` | Pass only with clearance >= `min_clearance_m` (from the BSM size and accuracy, else conservative defaults). Clearance hold with no timeout. Restart while alongside stops the ego. `stop_limit` profile. No opposite-lane encroachment. |
| 5 | `cuip_v2x_emergency_yield/follow_policy.py` | Follow law and its proportional floor (never above the ambulance speed while the gap is short). `stop_limit_behind` (20 m from the rear edge, front-bumper offset). `standstill_latch`. |
| 6 | `cuip_v2x_emergency_yield/yield_supervisor.py`, `heartbeat.py` (both identical on PR #2) | Latch for every mode except idle / monitoring / inhibited (the in-lane phases stopping / waiting / resuming and the SRM-timeout hold report their own modes). No timeout. Release only after adoption or an operator reset. Restart keeps the stop. `execute_actions` false gives an alarm only. No classifier imports. Diagnostics levels. |
| 7 | `cuip_v2x_emergency_yield/ev_coordinator.py` | Per-station state, focus/yield-station handover, pruning and `max_tracks` (never drop the yield track). Unreliable tracks stay conservative. Settling gate: it may delay speed-based triggers only. |
| 8 | `cuip_v2x_emergency_yield/ev_classifier.py` | Class table (EV_CLASSIFIER.md) and hysteresis. ON_SCENE needs **all** rules. WRONG_WAY is immediate. |
| 9 | `cuip_v2x_emergency_yield/input_fusion.py`, `emergency_tracker.py` | Association gates from the BSM accuracy. No merge while ambiguous. Position conflicts make the track unreliable (never released by timeout). Coasting limits. |
| 10 | `cuip_v2x_emergency_yield/route_geometry.py` | Route frame (s, d) on the route lane, look-back, junction entry (never inside a crosswalk or junction area). The map edge is extended. |
| 11 | `cuip_v2x_emergency_yield/reset_stop.py` | Operator tool. It must inhibit a running coordinator before removing the stop (waits for the service; a one-shot graph query missed it in the sim), and it resets the watchdog. |
| 12 | `launch/emergency_yield.launch.py`, `launch/vehicle.launch.py`, `config/*.yaml` | Supervisor first, respawn delay 12 s (longer than the DDS lease). `move_over.enabled` false in every vehicle profile. Every profile key is a declared parameter. |
| 13 | `bsm_adapter.py`, `srm_adapter.py`, `ev_input.py`, `ev_time.py` | Malformed or partial messages are rejected with a reason. Time validation: replay, too old, future skew. Unavailable J2735 values count as missing, not 0. |
| 14 | `planning_factors.py` | Display only (factors, walls). It must not throw in the tick: exceptions are caught. |

## 3. Safety invariants and their tests

Unit tests are in `test/`. "Sim" names a harness run (section 5).

| Invariant | Tests |
|---|---|
| Move Over runs only in the sim profile | `test_move_over.py::test_move_over_enabled_only_in_the_sim_profile` |
| The ego never overtakes an ambulance ahead; the follow limit opens the gap smoothly | `test_ev_classifier.py::test_follow_law`, `::test_follow_limit_after_overtake_opens_gap_smoothly`, `::test_overtaking_ambulance_keeps_speed_estimate_and_follow_limit` |
| A stopped vehicle not on scene: queue stop 20 m behind its rear edge; moving: follow; unknown: 152.4 m | `test_ev_classifier.py::test_queue_stop_behind_a_stopped_vehicle`, `::test_follow_for_queues_stopped_follows_moving_holds_unknown`, `test_move_over.py::test_e2e_red_light_queue_stop_then_restart_follows_with_the_gap_opening`; sim `mo_redlight`, `mo_midlane` |
| A published 0 m/s stays 0 until the limit reaches 1 m/s (standstill latch) | `test_ev_classifier.py::test_standstill_latch_keeps_a_published_zero_until_one_mps`, `::test_ev_velocity_limit_applies_the_standstill_latch`; sim `mo_redlight` |
| The arbiter takes the minimum limit; yield before follow | `test_ev_classifier.py::test_arbiter_priority_minimum_limit_and_release`, `::test_yield_decision_overrides` |
| ON_SCENE only when every rule holds; otherwise held behind, never passed | `test_move_over.py::test_never_on_scene_when_a_condition_fails`, `::test_unconfirmed_vehicle_is_held_behind_by_the_existing_rule_not_passed`, `::test_e2e_red_light_and_mid_lane_never_on_scene`, `test_ev_classifier.py::test_stopped_ahead_without_scene_geometry_never_on_scene` |
| Insufficient clearance: hold 15 m behind until the operator releases; noise does not flip the decision | `test_move_over.py::test_insufficient_clearance_holds_15_m_behind_until_the_operator_releases`, `::test_e2e_partly_blocking_holds_15_m_behind`, `::test_e2e_noisy_position_does_not_make_the_clearance_decision_flicker`, `::test_operator_release_outside_a_clearance_hold_is_refused` |
| A scene vehicle restarting while the ego is alongside stops the ego | `test_move_over.py::test_vehicle_restarting_while_alongside_stops_the_ego_and_lets_it_pull_out`, `::test_e2e_restart_alongside_stops_the_ego` |
| A wrong measured speed or heading cannot hide an approaching vehicle | `test_ev_association.py::test_wrong_measured_heading_does_not_hide_an_approaching_vehicle`, `::test_inconsistent_measured_speed_triggers_on_the_higher_closing_speed` |
| A conflicting / unreliable track stays conservative and is never released by timeout | `test_ev_association.py::test_persistent_conflict_with_identical_ids_is_unreliable_conservative_and_never_released`, `::test_node_withholds_the_timeout_release_while_the_yield_track_is_unreliable` |
| Velocity priors and settling never delay a trigger beyond the stable-id case | `test_ev_duplicates.py::test_the_prior_never_delays_a_trigger`, `::test_side_by_side_sigma_2_bsm_triggers_within_1_s_of_stable_ids`, `test_ev_classifier.py::test_settling_blocks_only_speed_dependent_triggers` |
| The yield track is never evicted or pruned before its handover | `test_ev_classifier.py::test_coordinator_max_tracks_evicts_oldest_not_protected`, `test_ev_duplicates.py::test_yield_track_is_not_pruned_before_its_handover` |
| WRONG_WAY yields immediately, in every trigger mode | `test_ev_classifier.py::test_wrong_way_is_immediate_in_distance_mode_too` |
| A junction stop is never placed inside a crosswalk or junction area | `test_ev_classifier.py::test_stop_target_never_inside_crosswalk_or_junction_area`, `::test_crossing_stop_holds_a_standing_ego_inside_the_margin` |
| Watchdog: the node dying while idle / monitoring / inhibited never stops the ego | `test_watchdog.py::test_never_stops_when_the_node_dies_while_idle_monitoring_or_inhibited`, `::test_never_seen_node_is_a_warning_without_stop`; sim `kill_idle` |
| Watchdog: in every protective mode, a stop and alarm 0.5 s after the last heartbeat | `test_watchdog.py::test_stops_and_alarms_after_the_timeout_in_every_protective_mode`, `::test_a_restart_faster_than_the_timeout_still_latches`, `::test_malformed_heartbeats_count_as_missing`; sim `kill_scene`, `kill_behind` |
| Watchdog: the stop has no timeout; released only after adoption or an operator reset; survives a supervisor restart | `test_watchdog.py::test_the_stop_has_no_timeout_and_stays_without_the_node`, `::test_release_only_after_the_node_is_back_holds_its_own_stop_and_the_gate_shows_it`, `::test_adoption_timer_restarts_when_the_heartbeat_drops_again`, `::test_operator_reset_releases_and_does_not_relatch_in_the_same_loss`, `::test_supervisor_restart_keeps_a_held_watchdog_stop` |
| Every in-lane yield phase and the SRM-timeout hold are protective heartbeat modes | `test_watchdog.py::test_node_mode_priority`, `::test_node_heartbeat_reports_the_in_lane_yield_phases_and_the_srm_hold`, `::test_node_heartbeat_approaching_then_stopping_legacy`; sim in-lane `il_kill_approach`, `il_kill_stopping`, `il_kill_waiting` (PR #2 build) |
| Watchdog: `execute_actions` false gives an alarm only | `test_watchdog.py::test_without_execute_actions_alarm_only` |
| An adopted watchdog stop is never released automatically | `test_watchdog.py::test_node_adopts_a_watchdog_stop_and_requests_its_own`, `::test_adopted_watchdog_stop_needs_the_operator_reset` |
| A second SIGINT/SIGTERM (launch plus a process-group signal) cannot interrupt the shutdown of the node or the supervisor | `test_watchdog.py::test_supervisor_exits_cleanly_on_a_repeated_sigint` (real process, second signal 3-10 ms later), `::test_supervisor_terminate_ignores_further_signals`, `test_srm_hold.py::test_main_handles_sigint_and_sigterm_and_clears_only_an_own_limit`; sim in-lane run 6 |
| `reset_stop` inhibits a running coordinator before releasing | `test_watchdog.py::test_reset_stop_presence_waits_for_the_service_not_a_graph_snapshot`, `::test_reset_stop_inhibits_a_running_coordinator_from_a_fresh_process` |
| Supervisor starts first, respawns, and imports no classifier code; on in every profile | `test_watchdog.py::test_launch_starts_the_supervisor_first_and_respawns_the_yield_node`, `::test_supervisor_module_is_minimal`, `::test_watchdog_is_on_in_every_profile` |
| Shutdown keeps a held stop (and clears only an own limit) | `test_planning_factors.py::test_node_shutdown_clears_or_keeps_held_stop`; PR #2 tests (`test_srm_hold.py`) |
| Every profile key is a declared parameter (no silently ignored setting) | `test_move_over.py::test_profile_keys_are_declared_parameters` |
| No simulation (CARLA) dependency in the package | `test_no_simulation_dependency.py` |
| Only an active emergency vehicle counts (lights/siren or SRM) | `test_ev_association.py::test_bsm_counts_only_as_an_active_emergency_vehicle` |

## 4. Known limitations

1. **Sim only.** Planning simulator on `edney_fhwa`. The fake ambulance is not a physical
   obstacle in the sim, so "passed the vehicle" in a failed run means a collision on a real road.
2. **Recovery after a watchdog stop needs an operator** (README "Recovery after a watchdog
   stop"). The vehicle must be out of autonomous mode between `reset_stop` and the node's
   return (about 13 s). In the sim, skipping this step let the ego pass a partly blocking scene
   at 11 m/s with 0.11 m clearance.
3. **Respawn delay 12 s depends on the DDS lease** (Cyclone 10 s; Fast DDS needs 22 s).
   During it no V2X yield runs. After a crash in a protective mode the supervisor holds the
   stop; after a crash while idle nothing runs (WARN only).
4. **The watchdog uses a moderate stop.** If the node dies close to a hazard, the ego may not
   stop before it (sim: 9.0 s / 55.9 m from 11 m/s on the Move Over approach; 8.3 s / 51.2 m
   in-lane). Future item: escalate to a harder stop based on the distance to the last known
   hazard.
5. **Watchdog not wired into MRM** (by request). Its ERROR is visible on `/diagnostics` and does
   not change operation-mode availability. Integration path: README.
6. **A velocity limit left by a killed process** stays in Autoware's selector until the new
   process publishes or clears its own (README "Velocity limit ownership").
7. **Standstill latch**: a vehicle ahead creeping below about 1 m/s keeps the ego at 0 until
   the gap opens by about 2 m. The underlying Autoware velocity smoother behaviour (a 0 m/s point
   kept a stop distance ahead after a 0.5 -> 0 step) is not fixed upstream (no Autoware change).
8. **EV_CLASSIFIER.md "Known limitations"**: early triggers with SRMs at sigma > 1 m
   (conservative), 4 steady tracks for 2 vehicles with SRMs.
9. **Move Over**: right-side scenes only, no opposite-lane encroachment, lane change
   unit-tested only, the clearance hold has no timeout, and the pass speed (2.1 m/s on edney) is
   untuned for real roads. A vehicle Move Over stage **requires** BSM `coreData.accuracy` and
   `coreData.size`.
10. **Divided roads / multi-lane**: an oncoming yield on a divided road is outside the ODD
   (WARN only); multilane is disabled.

## 5. How to run

Build and unit tests (ROS 2 Humble, Autoware workspace `~/cuip_aai_ws` sourced for the
`tier4_*` / `autoware_*` messages):

```bash
source /opt/ros/humble/setup.bash && source ~/cuip_aai_ws/install/setup.bash
cd ~/v2x_emergency_ws
colcon build --base-paths src --symlink-install --packages-select cuip_v2x_emergency_yield
source install/setup.bash
cd src/cuip_v2x_emergency_yield
ROS_DOMAIN_ID=128 ROS_LOCALHOST_ONLY=1 python3 -m pytest -q -p no:cacheprovider test
# every test file is registered with colcon:
diff <(ls test/test_*.py | sort) <(grep -o "test/test_[a-z0-9_]*\.py" CMakeLists.txt | sort)
cd ~/v2x_emergency_ws && colcon test --base-paths src --packages-select cuip_v2x_emergency_yield \
  && colcon test-result --verbose --test-result-base build/cuip_v2x_emergency_yield
```

An isolated `ROS_DOMAIN_ID` matters: the ROS integration tests start real nodes.

Sim scenarios (planning simulator, fake SRM/BSM generator `~/fake_srm_ws`, private repo
`gaziakgun/fake_srm_ws`; harness `~/ev_classifier_work`, not in this repo):

```bash
cd ~/ev_classifier_work
GEN_ARGS="ambulance_path_source:=lanelet" bash start_all.sh     # Autoware + generator
bash ev/g_mo.sh            # Move Over scenes, red light, mid-lane; analyzer ev/mo_check.py
bash ev/g_reg.sh           # in-lane regressions 1, 3, 4a, 4b, 6
bash ev/kill_run.sh kill_idle idle time                       # watchdog kill -9 tests
bash ev/kill_run.sh kill_behind behind passed initial_gap_m=375 ambulance_speed_mps=15 \
  pass_distance_m=220 max_duration_s=90 watch=25 output_format=both
bash stop_all.sh; ros2 daemon stop
```

In-lane kill runs (PR #2 build overlaid with `YIELD_OVERLAY=<install>`): `PROFILE=vehicle_in_lane_stop.yaml
GOAL_DELAY=22 bash ev/kill_run.sh NAME il_approaching|il_stopping|il_waiting passed confirm=1 watch=40`.
The results of the freeze runs are in README "Watchdog sim results" (both builds) and EV_CLASSIFIER.md
("Queue stop", "Move Over"). The design record is `~/v2x_ev_classification_design.md`
(sections 13-15).

## 6. Suggested review order

1. `EV_CLASSIFIER.md` "What it does" (class table) and README "Yield node watchdog": the
   intended behaviour.
2. `follow_policy.py` and `response_arbiter.py` (small, pure): the limits and the arbitration
   rules everything else feeds.
3. `ev_node.py` `ev_velocity_limit` and the output path in `emergency_yield_node.py`
   (`update_velocity_limit`, `publish_velocity_limit`, `on_stop`, shutdown): where decisions
   reach Autoware.
4. `heartbeat.py`, `yield_supervisor.py`, `launch/emergency_yield.launch.py`, `reset_stop.py`,
   with `test/test_watchdog.py` beside them.
5. `move_over.py` with `test/test_move_over.py` (the e2e tests read like the sim scenarios).
6. `ev_classifier.py`, then `ev_coordinator.py`.
7. The input layer: `bsm_adapter.py`, `srm_adapter.py`, `ev_input.py`, `ev_time.py`,
   `input_fusion.py`, `emergency_tracker.py`, `route_geometry.py`.
8. Configs: diff `config/vehicle_*.yaml` against `config/sim_ev_classifier.yaml`; check every
   vehicle profile keeps `move_over.enabled: false` and the watchdog on.
9. `planning_factors.py` (display only) last.
