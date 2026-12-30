# H3 session commands: in-lane yield at 6 m/s (MLK, DBW ENABLED, automatic release)

**REQUIRES VEHICLE TEAM REVIEW — not deployable until approved.** Profile `vehicle_hil_h3` starts in approved mode
only with an approval that lists stage **`H3`** (`APPROVED_STAGE = ('H3', 'PULLOVER')` or `'H3'`). Every other
approved-mode rule of H2b applies unchanged (domain 5, host, machine-id, RMW, CycloneDDS hash, expiry).

What changes from H2b (H2B_SESSION_COMMANDS.md):
- **Speed:** Autoware drives at about 6 m/s. The speed lock is 7.0 m/s (`h2.max_speed_mps`). Arming still needs
  the DBW enabled, Autoware AUTONOMOUS and a known ego speed ≤ the lock.
- **Release:** the coordinator releases its stop automatically. It needs the ambulance passed, the SRM timeout,
  the 2 s grace, the route unchanged and the autonomous trajectory active. It also needs the supervisor to show
  no latch, no operator alarm and fresh status (fix for finding V3: a latched `h2_speed_lock` on the supervisor
  now blocks the release).
- **Auto-disarm:** after the automatic release the coordinator disarms itself, so the end of the route no longer
  latches `context_lost_route`. That alarm is now latched only while armed.
- **PASS:** decel onset ≤ 2.0 s after gate 0; stopped within **30 m** of the stop request; motion while held ≤ 0.2 m.

## 0. Map (once, on XM1)

The vehicle did not obey Autoware's velocity limit on 2026-12-23/29 (root cause unknown). Run Autoware on a map
copy with every lanelet limited to **22 km/h** (6.1 m/s):

```bash
ros2 run cuip_v2x_emergency_yield make_speed_limited_map.py <MLK map folder> ~/maps/mlk_22kmh --kmh 22
```

The copy symlinks the point cloud and writes `SPEED_LIMIT_MAP.txt` (source and output sha256). Point Autoware's
`map_path` at it. Keep the H2b velocity-limit procedure as a second limit: publish 6.0 instead of 3.0.

## 1. Session start (T1)

```bash
ros2 run cuip_v2x_emergency_yield start_session.sh vehicle_hil_h3
```

It starts the bag **first**. It refuses (and stops) if the bag is not recording, then prints the commands below.
- **Check:** `ros2 run cuip_v2x_emergency_yield vehicle_hil_approval_values.py --check --profile vehicle_hil_h3`
  → `all approved-mode rules pass`.
- **T2:** `ros2 launch cuip_v2x_emergency_yield vehicle_hil_h3.launch.py authorize_hil:=vehicle_hil_h3 vehicle_model:=pacifica_vehicle`
  → logs `VEHICLE HIL H3 — DBW ENABLED — vehicle moving`.
- **T3:** `ros2 run cuip_v2x_emergency_yield hil_test_station --profile vehicle_hil_h3 --status-socket /tmp/vehicle_hil_h3_station.sock --command-fifo /tmp/vehicle_hil_h3_cmd --log /tmp/vehicle_hil_h3_station.log`
- **T4:** `vehicle_test_arch_c_observer --status-socket /tmp/vehicle_hil_h3_station.sock`

The tools are installed with the package: `ros2 run cuip_v2x_emergency_yield s status`. Alternatively, put
`$(ros2 pkg prefix cuip_v2x_emergency_yield)/lib/cuip_v2x_emergency_yield` on `PATH` and run `s`, `v_auto.sh`,
`end_run.sh` and `cleanup.sh` directly.

## 2. Per run

1. Set a route goal far enough ahead: braking from 6 m/s needs about 15 m, plus latency.
2. Engage (AUTONOMOUS). Run `s status`: banner `H3 — DBW ENABLED — vehicle moving`, coordinator IDLE,
   supervisor alive with no alarm, `gate_sources []`.
3. `v_auto.sh`. It waits until the mode is AUTONOMOUS and the speed is between 5.5 and 6.5 m/s, then runs `arm`
   and `inject behind 60 15`. Override with `V_MIN` / `V_MAX` / `--inject`. Expect the stop request within about
   1.5 s.
4. The vehicle stops and holds. The ambulance passes, and about 2 s after the SRM timeout the coordinator
   releases. Autoware drives on, and the coordinator disarms itself (`auto_disarm` in the status).
5. End of the run: **B** → disengage → `end_run.sh` (`inject stop` + R1) → restart T2 → `cleanup.sh`. Expect
   `CLEAN`.

**Abort** (anyone calls STOP; the safety driver presses B): no deceleration within 2 s of the stop request; not
stopped within 30 m; any motion while held; any H2 abort rule; a latched `h2_speed_lock` or `dbw_fault_or_unknown`.

## 3. Recovery order (any latch, alarm or stuck state)

**B → disengage → new goal → `s ack` → R1 (`s reset --confirm-scene-clear`, or `end_run.sh`) → restart the T2
launch.** R1 is refused while the DBW is enabled or Autoware is AUTONOMOUS. `ack` does not clear supervisor
latches; only R1 plus the restart does.

## 4. After the session

```bash
kill -INT -$(cat /tmp/vehicle_hil_h3_bag.pid)
ros2 run cuip_v2x_emergency_yield h3_run_analysis.py <bag> --json h3_analysis.json --plot h3_plots/
```

The H3 thresholds are 2.0 s / 30 m / 0.2 m (`h2b_run_analysis.py --profile vehicle_hil_h3` gives the same result).
A FAIL is a finding and is never waived. Bench: `tools/bench/h3_bench.py`.
