# Arch C bench harness (BENCH ONLY — no physical vehicle, no Raptor, no CAN)

Development-machine fault campaign for the Arch C profiles. Everything runs in one isolated localhost DDS domain
(`ROS_LOCALHOST_ONLY=1`, domain in [128, 232]; default 146). Nothing here is installed or run on a vehicle.

| File | What |
| --- | --- |
| `c_compare.py` | the stack: map loader, bench plant, the real installed `vehicle_cmd_gate`, our launch (`vehicle_hil_stop_only` or `vehicle_hil_h2b`), `hil_test_station` as the only injector/operator, `fake_raptor.py` |
| `h2_bench.py` | H2 checks H2-0 … H2-14 (stationary, DBW disabled) |
| `h2_bench_4l.py` | H2-4L (14 s supervisor SIGSTOP, past the 10 s Cyclone lease) and H2-4R (forced lost set_stop response, the XM1 2026-12-22 R1 refusal); runs every H2 check plus these two |
| `h2b_bench.py` | H2b checks B1 … B8 (moving at 3 m/s, DBW enabled, `inject behind`); writes bags and runs `tools/h2b_run_analysis.py` on B2/B3 |
| `h3_bench.py` | H3 checks H1, V1, V4, V3 at 6 m/s (`vehicle_hil_h3`; automatic release + auto-disarm, vanish → hold, coordinator SIGKILL → watchdog, supervisor alarm → release blocked); not-approved scratch builds only |
| `h2b_plant.py` | H2b plant: the panel's bench plant with a speed-mode response to the gate's 0 target (decel / onset / D1 fault / forced speed) |
| `fake_raptor.py` | the three Raptor reports (enabled, faults, silence); `--emulate-cmd` also publishes the D1 `accelerator_pedal_cmd` / `brake_cmd` |

## Requirements

- ROS 2 Humble, `~/cuip_aai_ws` (Autoware messages, the gate, `raptor_dbw_msgs`), the panel repo's
  `vehicle_test_tools` built in `vehicle_shadow_ws` (bench plant, bench world, `bench_stack`).
- External test modules, found through environment variables (defaults are the development machine's paths):
  `ARCH_C_SHADOW_TEST` (the panel's `vehicle_test_tools/test`: `test_stop_bridge_b11`, `stop_path_fault_campaign`),
  `ARCH_C_NATIVE_COMPARE` (`native_compare.py` of the 2026-12-18 architecture review), `ARCH_C_OBSERVER` (the
  panel's `arch_c_observer.py`, H2-10 only).
- A **scratch** build of this package whose `vehicle_hil_approval.py` is NOT approved (for example X's file,
  sha256 `c887ae49…77d4`), so the profiles run in bench isolation. Never commit that substitution.

## Usage

```bash
# environment: ROS, ~/cuip_aai_ws, vehicle_shadow_ws, the scratch yield install; CYCLONEDDS_URI unset;
# ROS_LOCALHOST_ONLY=1; RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ARCH_C_PLANT_MODE=STOP            # H2: the plant is held out of AUTONOMOUS (card P10); h2b_bench forces AUTONOMOUS
python3 h2_bench_4l.py --out /tmp/h2_run --domain 146                   # H2-0 … H2-14, H2-4L, H2-4R
python3 h2_bench_4l.py --out /tmp/h2_4r --domain 146 --checks H2-4R     # one check
python3 h2b_bench.py   --out /tmp/h2b_run --domain 146                  # B1 … B8
python3 h2b_bench.py   --out /tmp/h2b_b2 --domain 146 --checks B2,B3
```

Results: `<out>/h2_bench.json` or `<out>/h2b_bench.json` (one row per check, `passed`), logs in `<out>/logs`,
H2b bags in `<out>/bags`, analyses `<out>/analysis_B2.json`, plots `<out>/plots/`. A check that reproduces a hazard
(B3: no deceleration on gate 0) passes only when the analysis reports it as FAIL; it is never a safety acceptance.
