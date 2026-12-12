# Proposal: subscribe the coordinator to `/planning/trajectory` (NOT implemented)

Status: proposal only, 2026-12-11. No profile, default or test was changed. Source: H0 review §6
(item H0-16, "PASS with a follow-up").

## Current state

| | Topic | Publisher on XM1 (H0 `09_topics_qos.txt`) |
|---|---|---|
| Trajectory follower (controller) input | `/planning/trajectory` | the planning output |
| Coordinator `trajectory_topic`, in every profile | `/planning/scenario_planning/trajectory` | `topic_tools relay trajectory_relay` (RELIABLE, VOLATILE, depth 10) |

- The relay is started by `autoware_launch/launch/autoware.launch.xml:119-125` and is commented
  "temporary addition for migration purposes".
- The coordinator subscribes BEST_EFFORT, depth 1 (`sensor` QoS), which matches either publisher.

The coordinator uses the trajectory in two places:
1. `trajectory_ready()`, a **release** check. It needs a fresh message (`input_timeout_s`), at
   least 2 points, finite values, unit quaternions, and a usable forward segment near the ego.
2. The planning-factor computation (display / shadow only; no authority).

Neither use can cause a stop or a release on its own: a missing or stale trajectory only blocks
the release (H1b S4: release checks fail within 1.0 s, `confirm_resume` refused).

## Proposed change

Set `trajectory_topic: /planning/trajectory` in the profiles used on the vehicle:
- `vehicle_in_lane_stop.yaml`
- `vehicle_shadow.yaml`
- `vehicle_native_pull_over.yaml`
- `hil_stop_only.yaml`

Change the node default (`emergency_yield_node.py:82`) in the same commit. Leave the simulation
profiles (`emergency_yield.yaml`, `sim_ev_classifier.yaml`) to a separate decision, after the
same check on the CARLA launch.

Add a consistency test. It parses the installed `tier4_control_launch/launch/control.launch.xml`
and asserts that the controller's reference trajectory remap equals the coordinator's
`trajectory_topic` in each vehicle profile. It skips if the package is not installed.

## Implications

| Aspect | Effect |
|---|---|
| Safety direction | Unchanged. The trajectory only gates release. A wrong or missing topic blocks release; it can never cause one |
| Fidelity | Better. The release check sees exactly the message the controller tracks, with one process hop fewer (no relay latency or drop) |
| Robustness to Autoware upgrades | Better. The relay is upstream's "temporary" migration aid. If it is removed, the current profiles would silently lose the trajectory and block every release |
| If an Autoware version lacks `/planning/trajectory` | Release blocked (fail-safe), visible as `release_checks_ready: false`. The consistency test catches it before a session |
| QoS | No change needed: BEST_EFFORT depth 1 matches a RELIABLE publisher |
| Shadow / hypothetical evaluation | The topic set in `hypothetical_shadow.py` follows the parameter; it needs no code change. Shadow evidence recorded before and after the change is not directly comparable on trajectory-age fields |
| H1b fixture | The fixture publishes on the relay topic. It must publish on the new topic (or on both) in the same commit |
| Deployment | XM1 runs 638e278 (N5). The change would ship only with the next reviewed revision, together with PR #6 or after it |

## Verification before it is adopted

1. On XM1 (passive, as in H0 step 9): `ros2 topic info -v --no-daemon /planning/trajectory`.
   Exactly one publisher, and the controller among its subscribers.
2. Bench: the H1b suite with the fixture on `/planning/trajectory` only. S4 (trajectory loss)
   must still block the release.
3. Replay of the XM1 shadow bags: `trajectory_ready` true at the same times as with the relay topic.

## Decision needed

Approval to implement the change above as a separate commit, with its own review. Until then the
profiles keep the relay topic, which is functionally equivalent while the relay runs (H0 §6).
