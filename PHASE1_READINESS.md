# Emergency Yield Phase 1 readiness — 2026-11-10

> **Historical (2026-12-10).** This record describes the 2026-11 state. The current vehicle
> deployment guide is [DEPLOYMENT.md](DEPLOYMENT.md): `vehicle.launch.py` now defaults to the passive
> shadow mode, active operation needs `mode:=… authorize_active:=…`, the in-lane profile is
> longitudinal only, and the `profile:=` argument is refused. Commands below that use the old
> launch syntax no longer apply.

**Phase 1.1 update:** Explicit per-encounter resume confirmation now also gates native return and native-enabled in-lane fallback. Native return retains its own hold in `AWAITING_RESUME_CONFIRMATION` after return-route/path/trajectory verification, with no human-wait planning timeout. Authorization is bound to the maneuver session, SRM acquisition, original mission, and observed owned return route/version. See [Phase 1.1 implementation and regression results](validation/phase1_1_20261110/REPORT.md). Native execution remains disabled by default.

This patch is a controlled-stop deployment candidate for supervised validation. It does not establish physical-vehicle safety or complete native pull-over validation. No live control services were called, operational parameters changed, or CARLA/Autoware/vehicle components launched during this work.

**Behavior and changes**

The existing `/v2x/srm` String/JSON parser, fake generator schema, station selection, distance-only 150 m trigger, and confirmation periods are unchanged. `YieldDecision`, the tracker, projection implementation, maps, planners, and native action enablement are unchanged. The production coordinator imports without CARLA; CARLA imports/RPC remain confined to the simulation runner.

`AutowareAdapter` now serializes calls with a lock, clears previous command evidence before submitting a new request, and distinguishes definitive rejection from an untrusted outcome. Pending calls remain serialized even after the diagnostic timeout. Late successful responses resolve the original call; malformed/exceptional results latch an unknown outcome and inhibit further writes and `prepare_reset` authorization. The adapter releases only its configured source, requires an accepted and observed own hold, and refuses release with other sources present. Release completion requires successful service acknowledgment plus a newer ownership observation showing own-source removal. A response alone cannot establish release.

An existing own stop after coordinator restart is adopted as an active encounter with unknown route context. It is held for deliberate operator recovery; neither clearance nor the new confirmation endpoint can bypass that inhibition. A previously acknowledged release does not hide a newly observed own stop.

**Publication and release-readiness contract**

Inspection used the source installed alongside this workspace, rather than assuming every state topic is a heartbeat:

- `cuip_aai_ws/src/universe/autoware_universe/control/autoware_vehicle_cmd_gate/src/moderate_stop_interface.cpp`: `publish()` compares the requester map, and `on_stop_request()` changes only the named source. Repeating an identical request need not publish an event. Initially empty requester maps may not publish a status at all.
- `.../control/autoware_vehicle_cmd_gate/src/vehicle_cmd_gate.cpp`, `publishControlCommands()`: moderate stop overrides final control velocity/acceleration. It does not rewrite the planning trajectory.
- `.../system/autoware_default_adapi_universe/src/operation_mode.cpp`, `update_state()`: stamp is cleared for comparison; publication occurs on state change.
- `cuip_aai_ws/src/core/autoware_core/api/autoware_default_adapi/src/routing.cpp`: API routing state is forwarded on upstream state events; ARRIVED can request STOP mode.
- The corresponding component/ADAPI specifications declare reliable, transient-local state topics. See also the [Autoware component interface contract](https://docs.autoware.org/pr-874/design/autoware-architecture-v1/interfaces/components/).

Consequently no receipt-age timeout was added for mode, routing state, map metadata, route, or stop ownership. The node requires an acquired sample and one compatible publisher per topic, records endpoint GIDs, and invalidates cached state on disappearance, ambiguity, incompatible QoS, or endpoint replacement. Changes during an active encounter latch context inhibition, even if replacement publishers replay apparently suitable state. Initial acquisition of a stop event does not itself constitute context loss. Publisher discovery is continuity evidence, not proof of functional health.

**A deliberate behavior change: Phase 1 resume requires operator confirmation for each encounter.** The established event interfaces offer no read-only query or functional heartbeat that proves cached mode/routing/ownership remains correct when a publisher hangs while still discovered. Until a deployed health contract is available and validated, silently granting unattended release would guess about this uncertainty.

The package-local `std_srvs/srv/Trigger` endpoint `/v2x/emergency_yield/confirm_resume` accepts confirmation only while stopped and waiting, after fresh outside-radius clearance has been confirmed, with all physical/service/context gates satisfied. The operator must independently verify current autonomous mode, route, stop ownership, and scene clearance. It records permission for the current encounter; the ordinary decision loop still decides and submits release. The endpoint cannot bypass a context-change/restart inhibit, unknown RPC, another stop source, disabled execution, or invalid trajectory. No confirmation call was made against a live AV.

Confirmation is revoked on readiness loss, SRM loss/reacquisition, radius reentry, a new encounter, or a clock discontinuity. `resume_confirmation_required`, `resume_confirmed`, `release_checks_ready`, and `stop_outcome_unknown` are published in the existing diagnostic status. The Phase 1.1 gate also applies to native return and native-enabled in-lane fallback. Confirmation does not enable native execution, bypass its validation contract, or recover an attempted failed/unknown route change.

Fresh localization and trajectory are still required. The nearest trajectory point must have forward velocity above the existing 0.2 m/s threshold, be within the existing 3 m proximity bound, and have a later positive-speed point at a distinct position. Poses/velocities must be finite, orientations normalized, and at least two points present. A positive historical point, a malformed path, or all-zero velocities cannot establish readiness. This is a readiness screen, not geometric collision validation or proof of planner/controller health.

**Zero-velocity trajectory finding**

The deployed moderate-stop implementation does not directly force the planner trajectory to zero. A zero trajectory while held can still arise from planning/environment constraints; these interfaces do not establish its cause. Such a trajectory remains a release blocker, including after operator confirmation. If the deployed stack proves a circular dependency in CARLA or shadow testing, resolve it through a documented planning-readiness/health contract and new regressions. This patch does not issue a trial release, synthesize a positive trajectory, or remove trajectory/mode guards.

**Time and localization**

Message stamps, tracking samples, and decision confirmation intervals use the node ROS clock, which follows `/clock` with `use_sim_time=true` and system time otherwise. Receipt freshness, RPC retry timing, and the control timer use monotonic/steady clocks. Paused ROS time cannot hide a wall-time input timeout. Detected backward or greater-than-2-second forward ROS discontinuities reset tracking and all confirmation timers, revoke permission, and latch release inhibition if active. No clock or localization configuration is changed.

`autoware_map` was compared against the deployed C++ `TransverseMercatorProjector`: WGS84 ellipsoid, central meridian at origin longitude, scaled northing minus origin northing. The added test uses three origins, twelve coordinates, and serialized/deserialized float32 `MapProjectorInfo.scale_factor`; agreement is within 2 mm, including the C++ binding's double-versus-wire-scale difference. Only TransverseMercator/WGS84 is supported by this existing implementation. Other projector types/datums remain rejected; no map conversion is performed.

**Validation and exact commands**

From `/home/gazi/v2x_emergency_ws`:

```bash
source /opt/ros/humble/setup.bash
source /home/gazi/cuip_aai_ws/install/setup.bash
export PYTHONPATH="$PWD/src/cuip_v2x_emergency_yield:$PYTHONPATH"
```

Baseline, before production edits:

```bash
python3 -m pytest -q \
  src/cuip_v2x_emergency_yield/test/test_core.py \
  src/cuip_v2x_emergency_yield/test/test_map_info_projection.py \
  -k 'not projection_matches_actual_carla_library_offline'
```

Result: **66 passed, 1 deselected**. The initial targeted regressions reproduced unsafe release attempts after unknown outcomes, restart, and other-source observations, and reuse of an old command acknowledgment. Tests for new confirmation properties initially failed before implementation as expected.

Final offline suite (includes the offline CARLA library comparison; no CARLA server):

```bash
python3 -m pytest -q src/cuip_v2x_emergency_yield/test \
  --ignore=src/cuip_v2x_emergency_yield/test/test_ros_integration.py -ra \
  --junitxml=src/cuip_v2x_emergency_yield/validation/phase1_20261110/offline.xml
```

Offline result: **251 passed**. See `validation/phase1_20261110/offline.xml`.

Final ROS suite, in a separate process:

```bash
export ROS_DOMAIN_ID=128
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=/tmp/emergency_yield_phase1_ros_logs
unset CYCLONEDDS_URI
python3 -m pytest -q src/cuip_v2x_emergency_yield/test/test_ros_integration.py -ra \
  --junitxml=src/cuip_v2x_emergency_yield/validation/phase1_20261110/ros.xml
```

ROS result: **6 passed**. See `validation/phase1_20261110/ros.xml`. Four boundary scenarios cover both projection modes with optional screening on/off, one covers observation-only screening, and one covers actual simulated ROS time.

Before testing, a read-only three-second discovery probe found only itself and its parameter services on domain 128. No autonomous-control or stop service was present. The harness independently verifies the explicit domain, localhost restriction, absence of a CycloneDDS override, and an empty graph before creating synthetic interfaces. AUTO messages and empty/owned requester sets belong solely to fixtures. No real control service is used. The sandbox required network access elevation for DDS interface discovery; ROS logs were redirected into `/tmp` because the user's ROS log directory is read-only here.

Tests cover malformed/missing SRM, active-stop timeout, fresh clearance, source protection, rejected/unknown/delayed RPC, serialized concurrent requests, release acknowledgment ordering, failed-release recovery, localization/trajectory/service loss, autonomous-mode changes, routing loss, changed route/projection, publisher replacement/loss/ambiguity, coordinator restart, simulated clock pause/jump, and production imports without CARLA. JUnit records are test evidence, not native maneuver validation records.

**Acceptance work still required**

- CARLA with the deployed Autoware stack: physical deceleration/standstill, encounter clearance, confirmed release followed by actual motion, zero-trajectory behavior, planner/controller interaction, publisher/process restarts, communication faults, and mission behavior at SET/ARRIVED. The DDS tests demonstrate interface behavior; they do not demonstrate physical motion.
- Real AV shadow mode: keep the defaults `use_sim_time=false`, `execute_actions=false`, native disabled/dry-run. Verify the actual projector type/datum/scale, GNSS/map alignment, localization frames and timestamps, DDS QoS/GID behavior, all requester sources, upstream mode/routing health, and the human confirmation workflow. Use launch-time/node overrides; no new configuration copy or defaults change is necessary. The existing launch file does not expose `projection_mode` as a launch argument; a direct node ROS parameter override or operator-selected params file is needed.
- Physical closed course: independent safety supervision, controlled-stop distance/deceleration, standstill holding, restart/fault recovery, protected stop-source coexistence, confirmation followed by safe motion, and emergency override acceptance. No such test was run here.
- Unattended automatic release remains blocked on an authoritative deployed functional-health contract. DDS discovery/GIDs cannot detect all hangs, upstream cache replay, or process continuity failures. Humble's ordinary Python subscription callbacks do not attribute each sample to a publisher GID; graph matching is conservative continuity checking, not authenticated sample provenance. Confirmation is an operator assertion, not a machine liveness certificate.
- An already dispatched release RPC cannot be recalled atomically if prerequisites fail while it is pending. The coordinator serializes it and reasserts its own stop after resolution, but transient vehicle motion cannot be excluded by software tests. A coordinator/command-gate restart also cannot preserve remote in-flight service ordering. Unknown outcomes require supervised recovery and proof that prior requests can no longer apply; restarting alone is insufficient evidence.
- Fake SRMs have no source timestamp. Existing receipt-time validation is preserved; network delay/replay is outside the available schema's guarantees.

Native pull-over remains disabled/unvalidated. Follow-on tasks are general refuge selection against current geometry and vehicle limits; verified entry/exit swept-body and dynamic-obstacle clearance; reconciliation of simulated 3.5 m × 75 m versus runtime 2.8 m × 55 m refuge geometry; forward exit and lane rejoin validation; ARRIVED mission-return handling; and scenario-specific validation records before action enablement. No validation gate was bypassed.

**Files and rollback**

Production edits: `cuip_v2x_emergency_yield/autoware_adapter.py`, `cuip_v2x_emergency_yield/emergency_yield_node.py`. Test/build edits: `CMakeLists.txt`, `test/test_native_node.py`, `test/test_map_info_projection.py`, `test/test_ros_integration.py`. New files: `test/test_phase1_readiness.py`, this report, and evidence under `validation/phase1_20261110/`.

Git metadata is unavailable: the workspace `.git` directory is empty/read-only and `git status` exits 128. No Git changes, commits, or resets were attempted. `validation/phase1_20261110/initial.json` records initial file hashes, `before.tar.gz` preserves original source/tests/build file, and `changes.patch` contains the package-relative patch. Existing unrelated workspace work was preserved.

To preview rollback, run `python3 src/cuip_v2x_emergency_yield/validation/phase1_20261110/rollback.py`. To apply it, append `--apply`. The script first verifies every changed/added file against the final hash manifest and refuses if there are subsequent edits. It restores only this patch's modified files and removes only its new code/report files; evidence remains. It does not extract the whole snapshot, change live services, or touch other project work. Any later build/install deployment needs its own rebuild/redeployment when rolling back; no installed package was changed here.
