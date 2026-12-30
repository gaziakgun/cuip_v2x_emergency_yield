# PULLOVER session commands: native pull-over in the parking lot (DBW ENABLED, automatic return)

**REQUIRES VEHICLE TEAM REVIEW — not deployable until approved.** Profile `vehicle_hil_pullover` starts in approved
mode only with an approval that lists stage **`PULLOVER`**. Every other approved-mode rule applies unchanged.

**What is tested.** Autoware drives XM1 in AUTONOMOUS at about 3 m/s along the drawn lane (lanelet 2013350,
83 m). A synthetic ambulance is injected far behind. The coordinator requests a temporary route to a target on
the drawn road shoulder (2013349). Goal Planner pulls in and the vehicle stops on the shoulder under our gate
stop. After the ambulance has passed, the coordinator restores the original route, releases its stop and
re-engages: the return to the lane. Then it disarms itself.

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
| Return path or route restore fails verification (seen in every sim run: Start Planner finds no forward pull-out) | the stop stays (ERROR); the operator drives back to the lane |

## 0. Map (once, on XM1)

```bash
ros2 run cuip_v2x_emergency_yield make_speed_limited_map.py ~/v2x_emergency_ws/pullover_map ~/maps/pullover_10kmh --kmh 10
```

Autoware then runs on `~/maps/pullover_10kmh`. Every lanelet is limited to 10 km/h = 2.78 m/s. Do not rely on
the velocity limit: the vehicle ignored it in H2b.

**Map facts** (2026-12-29):
- Lane 2013350: road, 83.0 m long, 3.0 m wide.
- Shoulder 2013349: road_shoulder, 83.0 m long; 3.2 m wide for most of its length, 5.2 m at the start.
- The shared boundary 2013348 is line_thin dashed.
- The shoulder is **not** in the lanelet2 routing graph (not passable for the vehicle rules), so the coordinator
  finds it geometrically through the shared boundary.

**Window on this map.** The return rule keeps 32 m + 5 m of shoulder after the target, so the target is at
s ≤ 46 m. Autoware refuses a reroute closer than max(v·10 s, 30 m) + 5 m, which is 35 m at 3 m/s. **The
pull-over must therefore be decided while the ego is still in the first ~8–10 m of the lane.** Inject right
after the engage. A later injection falls back to the in-lane stop, which is the designed behaviour.

**Expected result on this map with the vehicle settings** (planning simulator 2026-12-29):
- Goal Planner's turn-in into the 3.2 m shoulder brings the front corner to about 0.25 m from the outer
  (solid) edge.
- The coordinator requires 0.30 m (sweep 0.2 m + localization 0.1 m), so it refuses the refuge path and **falls
  back to the in-lane stop**.
- Widening the drawn shoulder did not help: Goal Planner placed the goal and its turn-in further out (run P6).
- With the simulator's exact localization (budget 0.0, sim only) the pull-in and the hold on the shoulder
  worked (runs P7–P10).
- **The return to the lane FAILED in every simulation run** (P7, P8; the ambulance had passed). The coordinator
  restored the route, but Autoware's Start Planner found no forward pull-out from this shoulder ("Not found safe
  pull out path"; a probe without the coordinator found only backward paths near the shoulder start). The
  coordinator kept its stop and went to ERROR ("return plan or autonomous mode not available"): the vehicle
  stays held on the shoulder and **the operator drives it back to the lane**. Expect this on XM1 too until a
  forward Start Planner return from this shoulder has been shown.
- The target must also leave room before the mission goal: a target too close to the goal is refused
  (`insufficient_departure_length`), and the coordinator stops in the lane instead.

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
   - EVALUATING → REQUESTING_PULL_OVER: the temporary route is set and the goal is about 37 m ahead.
   - PULLING_OVER: Goal Planner path verified.
   - WAITING_FOR_AMBULANCE: stopped on the shoulder about 3 m right of the lane centre, with our hold.
   - After the passage: the original route is restored, the stop released, the vehicle re-engaged and back in
     the lane. COMPLETED, then auto-disarm.
   - Or, on this map with the vehicle settings: FALLBACK_STOP (in-lane), then automatic release after passage.
5. End of the run: **B** → disengage → `end_run.sh` → restart T2 → `cleanup.sh`, which should report `CLEAN`.

**Abort** (anyone calls STOP; the safety driver presses B): any lateral motion that leaves the drawn lane or
shoulder; no deceleration within 2 s of a stop request; speed above 3.5 m/s; any H2 abort rule; a latched
alarm.

## 3. Recovery order (any latch, alarm, ERROR or stuck state)

**B → disengage → new goal → `s ack` → R1 (`s reset --confirm-scene-clear`, or `end_run.sh`) → restart the T2
launch.**
- If the vehicle is on the shoulder after an ERROR or a vanish, the safety driver drives it back to the lane
  manually before the new goal.
- R1 is refused while the DBW is enabled or Autoware is AUTONOMOUS.
- `ack` does not clear supervisor latches.
- After an ERROR or a vanish on the shoulder, R1 is refused with "uncompleted native mission prevents release".
  Then: restart the T2 launch (the new coordinator adopts the stop as a protective hold), then new goal →
  `s ack` → R1 again → restart T2 once more. Check `cleanup.sh` reports `CLEAN`.

## 4. After the session

`kill -INT -$(cat /tmp/vehicle_hil_pullover_bag.pid)`. The stop-measurement tool (`h2b_run_analysis.py`)
applies to the in-lane fallback runs. For pull-over runs, report the native state timeline from
`/v2x/emergency_yield/status`.
