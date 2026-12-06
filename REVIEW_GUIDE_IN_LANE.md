# Review guide: in-lane fixes (PR #2, `fix/in-lane-velocity-and-srm-hold`)

This guide is for a human reviewer of PR #2. It is merged **before** PR #1 (EV classifier),
which builds on it. Base: `vehicle-deployment-profile`. About 1,400 lines in 16 files, mostly
tests. Validated in the planning simulator only. It is the branch for vehicle stages 1-3
(VEHICLE_TEST_PLAN).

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
   was released without inhibiting it.

## Files by safety risk

| # | File | Look for |
|---|---|---|
| 1 | `emergency_yield_node.py` | Every release path checks hold, grant and suppression; `own_velocity_limit` bookkeeping; the shutdown path. |
| 2 | `srm_hold.py` | The case is fixed at the start of the hold; a grant never bypasses the release checks; `max_hold_s <= 0` holds indefinitely. |
| 3 | `reset_stop.py` | Inhibit (`prepare_reset`) before removing the stop; refuse with duplicate coordinators. |
| 4 | `yield_decision.py`, `native_pull_over.py`, `native_bridge.py` | The grant and the hold flow into the observation; the refuge/fallback resume rules. |
| 5 | `retrigger.py` | Suppression never hides an ambulance during an active yield. |
| 6 | `config/*.yaml` | The `srm_hold.*` and `retrigger.*` values match README. |

## Safety invariants and tests

| Invariant | Tests |
|---|---|
| No clear for a limit the node did not publish; no message at startup | `test_native_node.py::test_velocity_limit_clear_only_for_an_own_published_limit`, `test_srm_hold.py::test_node_starts_without_any_velocity_limit_message` |
| Exit clears only an own limit and never releases a stop; a second signal cannot interrupt the shutdown | `test_srm_hold.py::test_main_handles_sigint_and_sigterm_and_clears_only_an_own_limit` |
| An SRM timeout alone never releases a yield (grant needed; release checks still apply) | `test_srm_hold.py::test_without_a_grant_an_srm_timeout_keeps_holding`, `::test_grant_never_bypasses_the_release_checks`, `::test_losing_the_grant_while_resuming_reasserts_the_stop` |
| Unknown or never-seen ambulance: max hold, not the short grace | `test_srm_hold.py::test_unknown_last_state_also_uses_max_hold`, `::test_never_seen_ambulance_uses_max_hold` |
| Operator release refused for adopted / context-changed stops and with actions disabled | `test_srm_hold.py::test_release_yield_refuses_an_adopted_or_context_changed_stop`, `::test_release_yield_is_refused_when_actions_are_disabled` |
| Suppression never hides an ambulance during a yield | `test_retrigger.py::test_suppression_does_not_hide_the_ambulance_during_a_yield` |
| `reset_stop` inhibits a running coordinator | `test_srm_hold.py::test_reset_stop_waits_for_the_coordinator_service_not_a_graph_snapshot` |

## Known limitations

- A limit left by a SIGKILLed process stays in the selector until the operator clears it
  (README).
- No watchdog on this branch: a crashed node leaves its held stop in the gate (safe), but a
  crash during the approach leaves nothing (the watchdog is in PR #1).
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
(operator release) and 6 (SIGINT clean exit).

## Review order

README sections "SRM timeout during a yield", "Operator release", "Re-trigger suppression" and
"Velocity limit ownership"; then `srm_hold.py` with `test_srm_hold.py`, `retrigger.py` with
`test_retrigger.py`, the node changes, and `reset_stop.py` last.
