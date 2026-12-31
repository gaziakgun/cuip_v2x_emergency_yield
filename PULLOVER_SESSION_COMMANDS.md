# PULLOVER session commands: native pull-over in the parking lot (DBW ENABLED; pull-in validated, return best-effort)

**REQUIRES VEHICLE TEAM REVIEW — not deployable until approved.** Profile `vehicle_hil_pullover` starts in approved
mode only with an approval that lists stage **`PULLOVER`**. Every other approved-mode rule applies unchanged.

**What is tested.** Autoware drives XM1 in AUTONOMOUS at about 3 m/s along the drawn lane on map v3 (lanelets
2013350 → 2013380 → 2013381, 83 m; 10 km/h map limit). A synthetic ambulance is injected far behind. The coordinator
requests a temporary route to a target on the drawn road shoulder 2013364. Goal Planner pulls in and the vehicle
stops fully on the shoulder under our gate stop. After the ambulance has passed, the coordinator restores the
original route, releases its stop and re-engages for the forward return to the lane.

**Status for the vehicle day (vehicle team decision 2026-12-30, eighth): pull-in VALIDATED, return BEST-EFFORT.**
In the planning simulator the approach, turn-in, stop on the shoulder, wait and passage pass. The forward return
starts, but Autoware's replanned departure trajectory passes the shoulder's taper end (s ≈ 53.6) at 0.28–0.30 m
and the coordinator then stops (FALLBACK_STOP, or ERROR when the live footprint's 0.30 m corridor check trips
first; held either way, no release, no reverse). **If the return falls
back, the safety driver takes over and drives back manually** (section 3). The return is never reversed: a reverse
plan is always refused.

**Safety layers** (the same as H2b, plus the route gate):
- DBW interlock: arming needs the DBW enabled and Autoware AUTONOMOUS.
- Supervisor watchdog: on coordinator loss it stops the vehicle and never releases.
- Speed lock 3.5 m/s.
- Arming window (300 s).
- Protective stops are never blocked.
- V3 rule: no release, and no route or engage request, while the supervisor has a latch or an operator alarm,
  or its status is stale.

## Commandable interfaces (action_authority `vehicle_hil_pullover`)

| Grant | Interface | Used for |
| --- | --- | --- |
| STOP | `/control/vehicle_cmd_gate/set_stop` (our source `cuip_v2x_emergency_yield`) | in-lane stop, the hold on the shoulder, the fallback stop, release |
| ROUTE | `/api/routing/set_route_points`, `/api/routing/change_route_points`, `/api/routing/clear_route` | temporary route to the shoulder target; restoring the original route (return) |
| ENGAGE | `/api/operation_mode/change_to_autonomous` | re-engaging after a route change, for the return |

Nothing else is commanded: no velocity limit (`approach_velocity_limit_enabled: false`), no steering, no Raptor.

Every ROUTE and ENGAGE request also passes the Arch C route gate. It needs the arming window open, the speed
lock and DBW interlock clear, the supervisor allowing a release, and no latched alarm. A refused request leaves
our stop in place.

## Fallbacks (all end in a held stop)

| Situation | Result |
| --- | --- |
| Pull-over not possible: too late, no target, timing, reroute-safety length, Goal Planner path fails the corridor check | **in-lane stop** (native FALLBACK_STOP), automatic release after passage |
| Ambulance vanishes before passing | stays stopped (shoulder or lane), no release; operator recovery |
| Coordinator lost (crash, SIGKILL) | supervisor watchdog stop; no release |
| **Return falls back after the passage**: departure trajectory < 0.29 m at the taper end (FALLBACK_STOP "return plan became unverifiable while departing"), or the live footprint's 0.30 m corridor check at the taper end (ERROR; the status reason then reads "stale SRM/localization or changed projection/map/acquisition", the detail shows `full_footprint` REJECT) | **FALLBACK_STOP or ERROR**: our stop held where the car is (on the shoulder or partly in the lane), no release, no automatic retry → safety driver **B**, disengage, drive back manually, then section 3 |
| Return path or route restore fails verification before departing (e.g. only a reverse pull-out) | the stop stays on the shoulder (ERROR); the safety driver drives back manually, then section 3 |

## 0. Map (once, on XM1)

Copy the development machine's `~/v2x_emergency_ws/pullover_map_v3` to `~/maps/pullover_map_v3` (without the point
cloud: symlink `pointcloud_map.pcd` to the existing pullover map's), then check:

```bash
sha256sum ~/maps/pullover_map_v3/lanelet2_map.osm
# ce69350228541e0ebd34249af13a6b520ca2496ea4aee567cbda8e0618a2d918
```

Autoware then runs on `~/maps/pullover_map_v3`. The 10 km/h (2.78 m/s) limit is already in the map (build step 2):
do not run `make_speed_limited_map.py` on it again, and do not rely on the velocity limit (ignored in H2b).
The build steps are in the folder's `MAP_SPLIT.txt`, `SPEED_LIMIT_MAP.txt`, `MAP_WIDEN.txt` and `MAP_TAPER.txt`.

**Map facts** (map v3, L = 8 m taper, 2026-12-30):
- Lane 2013350 (s 0–16.85) → 2013380 (s 16.85–54.0, widened 0.5 m to the left, 3.5 m) → 2013381 (s 54.0–83.0).
- Shoulder 2013364: road_shoulder, s 16.84–54.0, 3.30–3.32 m wide; its outer edge closes diagonally onto the lane
  over the last 8 m (s 46–54). Shared boundary 2013367 (line_thin dashed) with lane 2013380.
- The shoulder is **not** in the routing graph, so the coordinator finds it geometrically through the shared
  boundary.

**Window on this map** (vehicle settings): the target must leave 10 m + 1.5 m of shoulder after it, and Autoware
refuses a reroute closer than max(v·10 s, 30 m) + 5 m = 35 m at 3 m/s. The target is therefore about s 40, and **the
pull-over must be decided while the ego is in the first few metres of the lane: inject right after the engage.**
A later injection falls back to the in-lane stop, which is the designed behaviour.

**Expected result with the vehicle settings** (planning simulator, 2026-12-30, runs P5_h1–h3):
- Approach and turn-in pass (smoothed trajectory ≥ 0.38 m from the corridor edge); the car stops at s ≈ 39.6 fully
  on the shoulder with our hold.
- After the passage the forward return is verified and engaged. While departing, the replanned trajectory has come
  0.28–0.29 m from the taper end (required 0.29 m in PULLOVER) and the live footprint closer than its 0.30 m margin
  there; the coordinator then stops at about s 52–57, partly or fully back in the lane: FALLBACK_STOP (P5_h2) or
  ERROR (P5_h1, P5_h3). **Expect the return to fall back on XM1** and plan the manual drive-back.
- The planned return path's doubled-back tail at the mission goal (within 2.0 m of it) is dropped and logged
  (`plan_checks.return_goal_tail_dropped`); everything before it is checked.

## 1. Session start (T1)

```bash
ros2 run cuip_v2x_emergency_yield start_session.sh vehicle_hil_pullover
```

It starts the bag **first** and refuses if the bag is not recording. The bag also records the route, the
routing state, the modified goal, the shoulder candidates and the trajectory.
- **Check:** `ros2 run cuip_v2x_emergency_yield vehicle_hil_approval_values.py --check --profile vehicle_hil_pullover`
- **T2:** `ros2 launch cuip_v2x_emergency_yield vehicle_hil_pullover.launch.py authorize_hil:=vehicle_hil_pullover vehicle_model:=pacifica_vehicle`
  → `VEHICLE HIL PULLOVER — DBW ENABLED — vehicle moving`.
- **T3:** `ros2 run cuip_v2x_emergency_yield hil_test_station --profile vehicle_hil_pullover --status-socket /tmp/vehicle_hil_pullover_station.sock --command-fifo /tmp/vehicle_hil_pullover_cmd --log /tmp/vehicle_hil_pullover_station.log`
- **T4:** `vehicle_test_arch_c_observer --status-socket /tmp/vehicle_hil_pullover_station.sock`

## 2. Per run

1. Set the route: start near the beginning of lane 2013350 and put the goal on the same lane about 77 m ahead.
   The mission planner refuses a goal at s = 80 m ("Goal's footprint exceeds lane").
2. Run `s status`: coordinator IDLE, native NORMAL, supervisor alive with no alarm, `gate_sources []`.
3. Engage, then immediately run `v_auto.sh`. It waits for AUTONOMOUS and speed ≤ 1.5 m/s, then runs `arm` and
   `inject behind 240 4`.
   - The classifier needs about 2 s. The pull-over needs about 37–40 s and ends where the ambulance is within
     50 m, so (gap − 50) / ambulance speed must be at least 40 s, with tau = gap / speed ≤ 75 s.
   - 240 m at 4 m/s gives 47 s and 60 s.
   - The legacy example `inject behind 60 15` gives an in-lane stop by design.
4. Expected sequence (observer):
   - EVALUATING → REQUESTING_PULL_OVER: the temporary route is set and the goal is about 36 m ahead.
   - PULLING_OVER: Goal Planner path verified.
   - WAITING_FOR_AMBULANCE: stopped fully on the shoulder, with our hold.
   - After the passage: RESTORING_MISSION → ENGAGING ("return plan verified; engaging autonomous").
   - Then EITHER the car returns to the lane and continues to the goal (COMPLETED, auto-disarm), OR (expected on
     this map) **FALLBACK_STOP** "return plan became unverifiable while departing … hold in place for operator",
     or **ERROR** "stale SRM/localization or changed projection/map/acquisition …" (here: the live footprint's
     corridor check at the taper end, `full_footprint` REJECT): our stop holds the car; nothing is released. **B → disengage → drive back to the lane manually**, then
     section 3.
   - Or, if the pull-over is not possible: FALLBACK_STOP (in-lane), then automatic release after passage.
5. End of the run: **B** → disengage → `end_run.sh` → restart T2 → `cleanup.sh`, which should report `CLEAN`.

**Abort** (anyone calls STOP; the safety driver presses B): any lateral motion that leaves the drawn lane or
shoulder; no deceleration within 2 s of a stop request; speed above 3.5 m/s; any H2 abort rule; a latched
alarm.

## 3. Recovery order (any latch, alarm, ERROR, FALLBACK_STOP after a return, or stuck state)

**B (DBW off) → disengage → drive back to the lane manually if the car is on the shoulder or across the edge → new
goal → `s ack` → `end_run.sh` (R1, `s reset --confirm-scene-clear`) → restart the T2 launch.**
- After a return FALLBACK_STOP the coordinator never releases or retries on its own; the safety driver takes over.
- R1 is refused while the DBW is enabled or Autoware is AUTONOMOUS.
- `ack` does not clear supervisor latches.
- After an ERROR, a vanish or a return fallback with the native mission not completed, R1 may be refused with
  "uncompleted native mission prevents release". Then: restart the T2 launch (the new coordinator adopts the stop
  as a protective hold), then new goal → `s ack` → R1 again → restart T2 once more. Check `cleanup.sh` reports
  `CLEAN`.

## 4. After the session

`kill -INT -$(cat /tmp/vehicle_hil_pullover_bag.pid)`. The stop-measurement tool (`h2b_run_analysis.py`)
applies to the in-lane fallback runs. For pull-over runs, report the native state timeline from
`/v2x/emergency_yield/status`.
