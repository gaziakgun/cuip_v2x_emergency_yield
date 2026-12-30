#!/usr/bin/env python3
"""H3 bench checks (BENCH ONLY — NO PHYSICAL VEHICLE, NO RAPTOR, NO CAN): vehicle_hil_h3 at 6 m/s on the c_compare
stack, with the H2b plant (h2b_plant.py) and the fake Raptor reports (fake_raptor.py --emulate-cmd).

  H1  nominal: arm at 6 m/s -> inject behind 60 15 -> stop request -> plant stops -> the ambulance passes -> the
      station's test ends (SRM timeout) -> AUTOMATIC release (passage + SRM timeout + passed_release_grace_s 2 s,
      route unchanged, AUTONOMOUS, forward trajectory) -> the plant moves again; the arming window closes by itself
      (arming.disarm_after_release) and no Y6 alarm latches afterwards; bag analysis with the H3 thresholds PASS
  V1  ambulance vanishes before passing (`inject stop` right after the stop request): the stop is HELD (srm_hold),
      escalated after max_hold_s 30 s, never released; then takeover + R1
  V4  coordinator SIGKILL while moving (stop just placed): watchdog stop <= 1 s; no release while it is down and
      after its respawn (12 s); then takeover + R2/R1
  V3  supervisor-only operator alarm (vehicle finding 2026-12-29): a brief overspeed (7.5 m/s > the 7.0 lock) while
      armed latches h2_speed_lock on the coordinator AND the supervisor; `ack` clears only the coordinator's; a new
      encounter then places its stop, the ambulance passes and its test ends -> the release is BLOCKED (release
      blocker 'supervisor: supervisor operator alarms: h2_speed_lock'), our source stays; R1 clears it

  python3 h3_bench.py --out DIR [--domain 146] [--checks H1,V1,V4,V3]
Environment: as h2b_bench.py (tools/bench/README.md). The approved approval file of main refuses the bench: run it
from a scratch build with a NOT-approved approval file.
"""
import argparse
import json
import os
import signal
import sys
import time
import traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import c_compare as CC  # noqa: E402
import h2b_bench as B  # noqa: E402
import h2_bench as HB  # noqa: E402
import h2b_run_analysis as RA  # noqa: E402

PROFILE = 'vehicle_hil_h3'
CRUISE = 6.
B.PROFILE, B.CRUISE = PROFILE, CRUISE            # B.setup() reads these module globals
CC.STATE_FILES[PROFILE] = '/tmp/cuip_v2x_emergency_yield_vehicle_hil_h3_supervisor_state.json'
RELEASE_WAIT_S = 45.


def analyse(ctx, bag, name):
    series = RA.load_series(bag)
    result = RA.analyze(series, profile=PROFILE)
    result['plots'] = RA.plot(series, result, str(ctx['out'] / 'plots' / name))
    out = RA.public(result)
    (ctx['out'] / f'analysis_{name}.json').write_text(json.dumps(out, indent=2, default=str))
    return out


def armed(s):
    return bool((B.hs(s).get('arming') or {}).get('armed'))


def release_blockers(s):
    return s.coordinator().get('release_blockers') or []


def gate(s):
    return HB.gate_sources(s)


def h1(ctx):
    T, s = ctx['T'], ctx['s']
    B.setup(ctx)
    bag = B.Bag(ctx, 'H1_nominal')
    try:
        t0, r = B.inject_behind(s)
        t_req = B.stop_request(ctx, t0)
        t_src = B.own_source(ctx, t0)
        t_stop = CC.N.first_true(s, lambda: (s.speed() or 9.) < .1, 15.)
        # The station's test ends by itself (default duration) after the ambulance passed: SRM timeout.
        t_rel = CC.N.first_true(s, lambda: t_src and T.SOURCE not in gate(s), RELEASE_WAIT_S)
        t_moving = CC.N.first_true(s, lambda: (s.speed() or 0.) > 1., 15.)
        time.sleep(2.)
        disarmed = not armed(s)
        alarm_names = B.alarms(s)
        # The route end (ARRIVED) after a completed run must not latch a Y6 alarm: drop the route state.
        s.route_state(False)
        time.sleep(1.5)
        alarms_after_route_end = B.alarms(s)
        s.route_state(True)
        B.takeover(ctx)
        time.sleep(1.)
    finally:
        path = bag.stop()
    a = analyse(ctx, path, Path(path).name)
    run = (a['runs'] or [{}])[0]
    passed = bool(t_req and t_src and t_stop and t_rel and t_moving and disarmed and not alarm_names
                  and not alarms_after_route_end and a['result'] == 'PASS')
    return dict(passed=passed, inject_to_request_s=round(t_req - t0, 3) if t_req else None,
                stopped=bool(t_stop), auto_release_after_stop_s=round(t_rel - t_stop, 2) if t_rel and t_stop else None,
                moving_again=bool(t_moving), disarmed_after_release=disarmed, alarms_after_release=alarm_names,
                alarms_after_route_end=alarms_after_route_end, bag=path, analysis_result=a['result'],
                latency_s=run.get('latency_s'), decel_onset_s=run.get('decel_onset_s'),
                stop_time_s=run.get('stop_time_s'), stop_distance_m=run.get('stop_distance_m'),
                hold_motion_m=run.get('hold_motion_m'), failures=run.get('failures'))


def v1(ctx):
    T, s = ctx['T'], ctx['s']
    B.setup(ctx)
    t0, r = B.inject_behind(s)
    t_req = B.stop_request(ctx, t0)
    s.station.cmd('inject stop')                  # vanishes before passing (60 m behind at 15 m/s: ~4.5 s to pass)
    t_vanish = time.monotonic()
    t_stop = CC.N.first_true(s, lambda: (s.speed() or 9.) < .1, 15.)
    released = CC.N.first_true(s, lambda: T.SOURCE not in gate(s), 35.)
    hold = s.coordinator().get('srm_hold') or {}
    still = T.SOURCE in gate(s)
    B.takeover(ctx)
    rec = HB.r1(ctx)
    return dict(passed=bool(t_req and t_stop and not released and still and rec['r1_sources_gone']),
                vanish_after_request_s=round(t_vanish - t_req, 2) if t_req else None, stopped=bool(t_stop),
                released_within_35_s=bool(released), held_after_35_s=still,
                srm_hold_active_at_35_s=hold.get('active'), **rec)


def v4(ctx):
    T, s = ctx['T'], ctx['s']
    B.setup(ctx)
    t0, _ = B.inject_behind(s)
    t_src = B.own_source(ctx, t0)
    v_kill = s.speed()
    pid = s.launch_pid('emergency_yield')
    os.kill(pid, signal.SIGKILL)
    t_kill = time.monotonic()
    wd = CC.N.first_true(s, lambda: T.WATCHDOG_SOURCE in gate(s), 5.)
    t_stop = CC.N.first_true(s, lambda: (s.speed() or 9.) < .1, 15.)
    # No release while down, nor after the respawn (12 s) + adoption: watch 20 s.
    released = CC.N.first_true(s, lambda: T.WATCHDOG_SOURCE not in gate(s) and T.SOURCE not in gate(s), 20.)
    sup = s.supervisor()
    B.takeover(ctx)
    s.stop_launch()
    s.start_launch()
    T.wait(lambda: s.coordinator() and s.supervisor().get('node_state') == 'alive', 60., 'restarted', s.describe)
    time.sleep(1.)
    r = s.station.cmd('reset --confirm-scene-clear', timeout=60.)
    gone = T.wait(lambda: T.SOURCE not in gate(s) and T.WATCHDOG_SOURCE not in gate(s) and time.monotonic(), 20.,
                  'R2 removed our sources', s.describe)
    return dict(passed=bool(t_src) and bool(wd) and (wd - t_kill) <= 1. and bool(t_stop) and not released
                and bool(gone), speed_at_kill=v_kill, watchdog_stop_after_sigkill_s=round(wd - t_kill, 3) if wd else None,
                stopped_after_kill_s=round(t_stop - t_kill, 2) if t_stop else None, released_within_20_s=bool(released),
                supervisor_latch=sup.get('latch_reason'),
                r2_r1=dict(ok=r.get('ok'), message=str(r.get('message'))[:200]), r2_sources_gone=bool(gone))


def v3(ctx):
    T, s = ctx['T'], ctx['s']
    B.setup(ctx)
    B.plant_ctl(ctx, force_speed=7.5)              # overspeed while armed: both H2 locks latch
    lock = T.wait(lambda: 'h2_speed_lock' in B.alarms(s) and 'h2_speed_lock' in (s.supervisor().get('operator_alarms')
                                                                                   or []), 10., 'both locks latched',
                  s.describe)
    B.plant_ctl(ctx, force_speed=None)
    T.wait(lambda: abs((s.speed() or 0.) - CRUISE) < .1, 15., 'back at 6 m/s', s.describe)
    time.sleep(1.5)
    ack = s.station.cmd('ack')
    coordinator_clear = T.wait(lambda: 'h2_speed_lock' not in B.alarms(s), 5., 'coordinator alarm cleared', s.describe)
    sup_alarms = s.supervisor().get('operator_alarms') or []
    t0, r = B.inject_behind(s)
    t_src = B.own_source(ctx, t0)
    t_stop = CC.N.first_true(s, lambda: (s.speed() or 9.) < .1, 15.)
    released = CC.N.first_true(s, lambda: t_src and T.SOURCE not in gate(s), RELEASE_WAIT_S)
    blockers = release_blockers(s)
    still = T.SOURCE in gate(s)
    B.takeover(ctx)
    rec = HB.r1(ctx)
    sup_after_r1 = s.supervisor().get('operator_alarms') or []
    v3_blocker = any(b.startswith('supervisor:') and 'h2_speed_lock' in b for b in blockers)
    return dict(passed=bool(lock and coordinator_clear and 'h2_speed_lock' in sup_alarms and t_src and t_stop
                            and not released and still and v3_blocker and rec['r1_sources_gone'] and not sup_after_r1),
                both_locks_latched=bool(lock), ack=dict(ok=ack.get('ok'), message=str(ack.get('message'))[:240]),
                coordinator_alarm_cleared_by_ack=bool(coordinator_clear), supervisor_alarms_after_ack=sup_alarms,
                stop_placed=bool(t_src), stopped=bool(t_stop), released_within_45_s=bool(released),
                held=still, release_blockers=blockers, supervisor_alarms_after_r1=sup_after_r1, **rec)


CHECKS = {'H1': h1, 'V1': v1, 'V4': v4, 'V3': v3}


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--out', required=True)
    p.add_argument('--domain', type=int, default=146)
    p.add_argument('--checks', default=','.join(CHECKS))
    o = p.parse_args()
    os.environ['STOP_BRIDGE_B11'] = '1'
    os.environ['STOP_PATH_MITIGATION'] = '0'
    import test_stop_bridge_b11 as T
    out = Path(o.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / 'logs').mkdir(exist_ok=True)
    control = out / 'plant_control.json'
    control.write_text(json.dumps(B.DEFAULT_PLANT))
    s = CC.make_stack('c', out / 'logs', o.domain, profile=PROFILE,
                      plant_cmd=['python3', str(HERE / 'h2b_plant.py'), '--control-file', str(control)],
                      station_args=('--profile', PROFILE), raptor_args=('--emulate-cmd',))
    s.h2_override = None
    s.cruise = CRUISE
    ctx = dict(T=CC.TProxy(T, 'c'), s=s, out=out, control_file=control, plant_cfg=dict(B.DEFAULT_PLANT))
    rows = []
    try:
        s.start()
        ctx['rec'] = B.Recorder(s)
        for name in o.checks.split(','):
            t0 = time.monotonic()
            try:
                r = dict(check=name, **CHECKS[name](ctx))
            except Exception as exc:  # noqa: BLE001 - recorded as a failure
                r = dict(check=name, passed=False, harness_error=f'{type(exc).__name__}: {exc}'[:1200],
                         trace=traceback.format_exc()[-2500:])
            r['duration_s'] = round(time.monotonic() - t0, 1)
            rows.append(r)
            print('[h3] ' + json.dumps({k: v for k, v in r.items() if k not in ('trace', 'analysis')},
                                       default=str)[:1500], flush=True)
            (out / 'h3_bench.json').write_text(json.dumps(dict(label='BENCH ONLY — H3 checks (6 m/s)', rows=rows),
                                                          indent=1, default=str))
    finally:
        s.stop()
    print(f"[h3] passed {sum(bool(r['passed']) for r in rows)}/{len(rows)}", flush=True)


if __name__ == '__main__':
    main()
