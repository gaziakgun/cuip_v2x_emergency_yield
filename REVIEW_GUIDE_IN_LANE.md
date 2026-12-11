# Review guide: in-lane fixes (PR #2, `fix/in-lane-velocity-and-srm-hold`)

This guide is for a human reviewer of PR #2. It is merged **before** PR #1 (EV classifier),
which builds on it. Base: `vehicle-deployment-profile`. About 2,800 lines in 23 files, mostly
tests. Validated in the planning simulator only. It is the branch for vehicle stages 1-3
(VEHICLE_TEST_PLAN). The vehicle stages were renumbered on 2026-12-10 (A, B, B3b, C1–C3; see
`VEHICLE_TEST_PLAN.md`).

## What changes

The legacy distance (SRM) policy and the in-lane moderate stop are unchanged. Around them:

```mermaid
flowchart LR
  SRM[/v2x/srm/] --> P[yield_decision: distance policy]
  P --> N[emergency_yield_node]
  H[srm_hold: SRM timeout during a yield] --> P
  R[retrigger: per-station suppression] --> P
  OP[~/release_yield, reset_stop] --> N
  N -->|set_stop, own source| GATE[(vehicle_cmd_gate)]
  N -->|own limit only; clear only own| SEL[(velocity limit selector)]
  N -->|heartbeat 10 Hz| SUP[yield_supervisor]
  SUP -->|set_stop, watchdog source| GATE
  SUP --> DIAG[/diagnostics/]
  OP --> SUP
```

1. **Velocity limit ownership.** The node clears only a limit it published itself.
   An Autoware selector bug turns a clear on an empty table into `max_velocity 0` (README
   "Velocity limit ownership").
2. **SRM-timeout hold** (`srm_hold.py`). When SRMs stop during a yield: release after a 2 s grace
   if the ambulance was last seen passed and moving away, otherwise hold up to 30 s with a WARN
   each second. A new SRM restarts the hold.
3. **Operator release** `~/release_yield`. Refused for adopted or context-changed stops and when
   actions are disabled.
4. **Explicit SIGINT/SIGTERM handling.** A background-started node may inherit SIGINT as
   ignored. Exit clears only an own limit and never releases a held stop. Further signals
   are ignored once shutdown starts (launch and a process-group signal can both arrive).
5. **Re-trigger suppression** (`retrigger.py`) per station after a completed yield or a release.
6. **`reset_stop`** waits up to 3 s for the coordinator's service instead of a one-shot graph
   query. Added at the freeze: the query missed a running coordinator in the sim, and the stop
   was released without inhibiting it. It also resets the watchdog.
7. **Watchdog** (`yield_supervisor.py`, `heartbeat.py`; README "Yield node watchdog"). The node
   publishes a heartbeat every tick with its mode (idle / monitoring / approaching / stopping /
   waiting / resuming / hold; also yield_active for a native pull-over, inhibited after a
   reset). When it is missing for more than 0.5 s and the last mode was not idle / monitoring /
   inhibited, the supervisor requests its own moderate stop, raises the alarm and reports ERROR on
   `/diagnostics`. Its stop stays until the restarted node has adopted it (1 s) or the operator
   runs `reset_stop`. The launch starts the supervisor first and respawns both after 12 s
   (longer than the DDS lease). ON in every profile; not wired into MRM. The two modules are
   identical to the EV classifier branch.

## Files by safety risk

| # | File | Look for |
|---|---|---|
| 1 | `emergency_yield_node.py` | Every release path checks hold, grant and suppression; `own_velocity_limit` bookkeeping; the shutdown path. |
| 2 | `srm_hold.py` | The case is fixed at the start of the hold; a grant never bypasses the release checks; only a confirmed passage of the same encounter is granted (`passed_grace`); `max_hold_s` escalates to the operator and never releases; `max_hold_s <= 0` escalates at once. |
| 3 | `reset_stop.py` | Inhibit (`prepare_reset`) before removing the stop; refuse with duplicate coordinators. |
| 4 | `yield_decision.py`, `native_pull_over.py`, `native_bridge.py` | The grant and the hold flow into the observation; the refuge/fallback resume rules. |
| 5 | `retrigger.py` | Suppression never hides an ambulance during an active yield. |
| 6 | `yield_supervisor.py`, `heartbeat.py` | Latch only for protective modes; no timeout; release only after adoption or an operator reset; a supervisor restart keeps the stop; `execute_actions` false gives an alarm only; no map or planning imports. |
| 7 | `emergency_yield_node.py` (watchdog part) | The heartbeat is the last step of a completed tick; adopting a watchdog stop marks the context as changed (operator recovery only). |
| 8 | `launch/emergency_yield.launch.py` | Supervisor first; respawn delay 12 s (> DDS lease). |
| 9 | `config/*.yaml` | The `srm_hold.*`, `retrigger.*` and `watchdog.*` values match README. |

## Safety invariants and tests

| Invariant | Tests |
|---|---|
| No clear for a limit the node did not publish; no message at startup | `test_native_node.py::test_velocity_limit_clear_only_for_an_own_published_limit`, `test_srm_hold.py::test_node_starts_without_any_velocity_limit_message` |
| Exit clears only an own limit and never releases a stop; a second signal cannot interrupt the shutdown | `test_srm_hold.py::test_main_handles_sigint_and_sigterm_and_clears_only_an_own_limit` |
| An SRM timeout alone never releases a yield (grant needed; release checks still apply) | `test_srm_hold.py::test_without_a_grant_an_srm_timeout_keeps_holding`, `::test_grant_never_bypasses_the_release_checks`, `::test_losing_the_grant_while_resuming_reasserts_the_stop` |
| Unknown or never-seen ambulance: max hold, not the short grace | `test_srm_hold.py::test_unknown_last_state_also_uses_max_hold`, `::test_never_seen_ambulance_uses_max_hold` |
| Communication loss is never passage: max hold escalates to the operator and keeps the stop (2026-12-10) | `test_srm_hold.py::test_case2_holds_for_max_hold_warning_each_second_then_escalates_without_release`, `::test_srm_max_hold_escalates_to_the_operator_and_never_grants_a_release`; `test_rejection_recovery.py` SRM-loss cases A–E |
| Passage evidence must be confirmed and belong to the same encounter | `test_rejection_recovery.py` (passage confirmation, foreign-encounter and reset tests) |
| A definitively rejected pull-over request hands over to in-lane yield only when every handover condition holds; otherwise ERROR with the protective hold | `test_rejection_recovery.py` (handover and parametrized blocker tests, real-bridge tests) |
| Operator release refused for adopted / context-changed stops and with actions disabled | `test_srm_hold.py::test_release_yield_refuses_an_adopted_or_context_changed_stop`, `::test_release_yield_is_refused_when_actions_are_disabled` |
| Suppression never hides an ambulance during a yield | `test_retrigger.py::test_suppression_does_not_hide_the_ambulance_during_a_yield` |
| `reset_stop` inhibits a running coordinator | `test_srm_hold.py::test_reset_stop_waits_for_the_coordinator_service_not_a_graph_snapshot`, `test_watchdog.py::test_reset_stop_inhibits_a_running_coordinator_from_a_fresh_process` |
| Every in-lane yield phase and the SRM-timeout hold are protective heartbeat modes | `test_watchdog.py::test_node_mode_priority`, `::test_node_heartbeat_reports_the_in_lane_yield_phases_and_the_srm_hold`, `::test_node_heartbeat_approaching_then_stopping_legacy` |
| Watchdog: the node dying while idle / monitoring / inhibited never stops the ego | `test_watchdog.py::test_never_stops_when_the_node_dies_while_idle_monitoring_or_inhibited`, `::test_never_seen_node_is_a_warning_without_stop`; sim `il_kill_idle` |
| Watchdog: in every protective mode, stop and alarm 0.5 s after the last heartbeat | `test_watchdog.py::test_stops_and_alarms_after_the_timeout_in_every_protective_mode`, `::test_a_restart_faster_than_the_timeout_still_latches`, `::test_malformed_heartbeats_count_as_missing`; sim `il_kill_approach`, `il_kill_stopping`, `il_kill_waiting` |
| Watchdog: no timeout; released only after adoption or an operator reset; survives a supervisor restart | `test_watchdog.py::test_the_stop_has_no_timeout_and_stays_without_the_node`, `::test_release_only_after_the_node_is_back_holds_its_own_stop_and_the_gate_shows_it`, `::test_operator_reset_releases_and_does_not_relatch_in_the_same_loss`, `::test_supervisor_restart_keeps_a_held_watchdog_stop` |
| An adopted watchdog stop is never released automatically | `test_watchdog.py::test_node_adopts_a_watchdog_stop_and_requests_its_own`, `::test_adopted_watchdog_stop_needs_the_operator_reset` |
| Supervisor first, both respawned after 12 s, ON in every profile | `test_watchdog.py::test_launch_starts_the_supervisor_first_and_respawns_the_yield_node`, `::test_watchdog_is_on_in_every_profile` |
| A second SIGINT cannot interrupt the supervisor's shutdown | `test_watchdog.py::test_supervisor_exits_cleanly_on_a_repeated_sigint`, `::test_supervisor_terminate_ignores_further_signals` |

### Vehicle deployment hardening (2026-12-10, `feature/vehicle-deployment-hardening`)

The in-lane fixes run on the vehicle only through `vehicle.launch.py`. The hardening adds a single
fail-closed action authority (`action_authority.py`), fixed at start, that every control endpoint and
call site uses. Reviewers should check these invariants:

| Invariant | Tests |
|---|---|
| The vehicle launch defaults to passive shadow; missing, unknown or contradictory arguments start nothing | `test_vehicle_deployment_hardening.py::test_default_vehicle_launch_selects_passive_shadow`, `::test_invalid_or_contradictory_launch_arguments_never_activate`, `::test_only_exact_authorization_activates_and_files_must_match_their_mode` |
| The development launch cannot activate a vehicle profile without `authorize_active` | `::test_development_launch_cannot_activate_a_vehicle_profile_without_authorization` |
| Passive: no stop client, velocity or clear publisher, lateral publisher, preferred-lane, routing or engage client, even with every maneuver flag on | `::test_passive_with_every_maneuver_flag_enabled_creates_no_control_endpoint`, `::test_every_control_endpoint_is_created_through_the_authority` |
| Passive: a forced command past every call-site gate reaches no DDS endpoint and is counted | `::test_passive_stand_ins_refuse_forced_commands_past_every_call_site_gate` |
| `lane_change_gate` is gated (it was not in cf15811) and does not delay the passive trigger | `::test_lane_change_gate_is_gated_and_does_not_delay_the_passive_trigger`, `::test_active_lane_change_gate_still_requests_when_granted` |
| Passive: startup, shutdown, operator and recovery services command nothing; the supervisor has no stop client | `::test_passive_startup_and_shutdown_are_non_actuating`, `::test_passive_recovery_and_operator_services_cannot_command`, `::test_supervisor_uses_the_same_authority_and_refuses_parameter_updates`, `::test_watchdog_passive_alarm_only_with_a_leftover_watchdog_stop` |
| No runtime parameter change can activate a process | `::test_runtime_parameter_updates_are_refused_and_cannot_activate` |
| Passive decisions are reported, not executed; no operator-facing STOP factor | `::test_passive_encounter_requests_nothing_and_reports_the_hypothetical_decision`, `test_planning_factors.py` |
| In-lane: only stop and velocity limit granted; refuses to start with any lateral or routing feature | `::test_in_lane_profile_grants_only_stop_and_velocity_limit`, `::test_in_lane_profile_refuses_to_start_with_any_lateral_or_route_feature`, `::test_in_lane_wrong_way_yield_has_no_lateral_output` |
| In-lane: stop, hold and confirmed resume unchanged | `::test_in_lane_resume_still_requires_clearance_and_operator_confirmation`, `::test_in_lane_executed_action_reports_a_dispatched_stop`, the suites above |
| Simulator-only features and dynamic timing cannot start in a vehicle profile; native capability gate holds on every launch path | `::test_simulator_only_features_cannot_start_in_a_vehicle_profile`, `::test_dynamic_timing_stays_off_in_vehicle_profiles`, `::test_native_capability_requirements_hold_for_every_launch_path` |

## Known limitations

- A limit left by a SIGKILLed process stays in the selector until the operator clears it
  (README).
- The watchdog uses a moderate stop. If the node dies close to a hazard, the ego may not stop
  before it (sim: 8.3 s / 51.2 m from 11 m/s in-lane; 9.0 s / 55.9 m on the classifier branch).
  Future item: escalate to a harder stop based on the distance to the last known hazard.
- The watchdog is not wired into MRM, and recovery after a watchdog stop is an operator
  sequence (README).
- After `reset_stop` the node stays inhibited until it is restarted.

## How to run

```bash
source /opt/ros/humble/setup.bash && source ~/cuip_aai_ws/install/setup.bash
cd ~/v2x_emergency_ws && colcon build --base-paths src --symlink-install --packages-select cuip_v2x_emergency_yield
source install/setup.bash && cd src/cuip_v2x_emergency_yield
ROS_DOMAIN_ID=128 ROS_LOCALHOST_ONLY=1 python3 -m pytest -q -p no:cacheprovider test
```

Sim regressions (harness `~/ev_classifier_work`, not in this repo): `bash ev/g_reg.sh` runs
in-lane runs 1 (resume after confirm), 3 (passed-grace release), 4a (max-hold 30 s), 4b
(operator release) and 6 (SIGINT clean exit). Watchdog kill -9 runs: `PROFILE=vehicle_in_lane_stop.yaml
GOAL_DELAY=22 bash ev/kill_run.sh NAME WHEN passed confirm=1 watch=40` with WHEN `idle`, `il_approaching`,
`il_stopping` or `il_waiting` (the last with `ambulance_speed_mps=12.`).

## Review order

README sections "SRM timeout during a yield", "Operator release", "Re-trigger suppression" and
"Velocity limit ownership"; then `srm_hold.py` with `test_srm_hold.py`, `retrigger.py` with
`test_retrigger.py`, the node changes, `reset_stop.py`; then README "Yield node watchdog",
`heartbeat.py`, `yield_supervisor.py` with `test_watchdog.py`, and the launch file last.
