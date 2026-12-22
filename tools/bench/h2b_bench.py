#!/usr/bin/env python3
"""H2b bench checks (BENCH ONLY — NO PHYSICAL VEHICLE, NO RAPTOR, NO CAN): vehicle_hil_h2b on the c_compare stack.

The plant (h2b_plant.py) emulates a moving, DBW-enabled vehicle: AUTONOMOUS at 3 m/s; the gate's 0 target gives a
configurable deceleration (default 1.5 m/s^2 after a 0.3 s onset) or none ("D1 fault"). fake_raptor.py publishes
the three Raptor reports (enabled true/false, faults, silence) and, with --emulate-cmd, the D1 command topics. The
station (--profile vehicle_hil_h2b) is the only injector (`inject behind`) and operator.

  B1  arm REFUSED: DBW disabled / one report stale / not AUTONOMOUS / speed 4 m/s (each names its condition);
      arm accepted with everything nominal
  B2  nominal: arm -> inject behind 60 15 -> stop request <= 1.5 s -> plant stops; bag analysis PASS
      (1.5 s = classifier min_track_age_s 1.0 s + its 10 Hz tick + BSM/status transport; measured 1.11-1.26 s)
  B3  D1 fault plant (no deceleration): bag analysis FAIL with "no decel onset" (a reproduced hazard: FAIL)
  B4  DBW disabled mid-run (takeover): (a) before the stop: no new stop; (b) after: our stop stays, no release,
      no alarm
  B5  R1 refused while AUTONOMOUS or DBW enabled (station and coordinator prepare_reset); OK once the DBW is
      disabled and Autoware not AUTONOMOUS
  B6  4 m/s while armed: (a) h2_speed_lock latches, a new stop is not sent; (b) stop placed, then the vehicle runs at
      4 m/s: lock latched, our stop kept, coordinator SIGSTOP -> the supervisor's protective stop still goes out
  B7  coordinator SIGKILL while moving (stop just placed): watchdog stop <= 1 s
  B8  inject behind geometry: start within 0.5 m of DIST back / M left of the ego, heading = ego heading (and the
      first BSM on that line); refused on a stale pose

  python3 h2b_bench.py --out DIR [--domain 146] [--checks B1,B2,...]
Environment: as h2_bench.py (tools/bench/README.md); ARCH_C_PLANT_MODE is forced to AUTONOMOUS here.
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
import traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
os.environ['ARCH_C_PLANT_MODE'] = 'AUTONOMOUS'          # H2b runs with Autoware AUTONOMOUS (read by c_compare)
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import c_compare as CC  # noqa: E402
import h2_bench as HB  # noqa: E402
import h2b_run_analysis as RA  # noqa: E402

PROFILE = 'vehicle_hil_h2b'
CRUISE = 3.
REPORTS = ('brake', 'accelerator_pedal', 'steering')
DEFAULT_PLANT = dict(decel=1.5, onset=.3, d1=False, force_speed=None)
INJECT_TO_REQUEST_MAX_S = 1.5   # H2B_SESSION_COMMANDS.md: stop request within 1.5 s of the inject
H2B_TOPICS = ['/raptor_dbw_interface/brake_report', '/raptor_dbw_interface/accelerator_pedal_report',
              '/raptor_dbw_interface/steering_report', '/raptor_dbw_interface/accelerator_pedal_cmd',
              '/raptor_dbw_interface/brake_cmd', '/control/vehicle_cmd_gate/is_stopped',
              '/control/command/control_cmd', '/v2x/emergency_yield/status', '/v2x/emergency_yield/heartbeat',
              '/v2x/emergency_yield/supervisor/status', '/v2x_hil/observations/bsm', '/localization/kinematic_state',
              '/api/operation_mode/state', '/raptor_dbw_interface/can_rx']


# ------------------------------------------------------------------------------ harness pieces
class Recorder:
    """Harness subscriptions on the observer node (vehicle domain): coordinator status and the BSM."""

    def __init__(self, s):
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        self.lock = threading.Lock()
        self.requests, self.bsm = [], []
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        s.robs.create_subscription(String, '/v2x/emergency_yield/status', self.on_status, latched)
        s.robs.create_subscription(String, '/v2x_hil/observations/bsm', self.on_bsm,
                                   QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))

    def on_status(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if data.get('executed_action') == 'request_stop':
            with self.lock:
                self.requests.append(time.monotonic())

    def on_bsm(self, msg):
        try:
            core = json.loads(msg.data)['value'][1]['coreData']
        except (ValueError, KeyError, IndexError, TypeError):
            return
        with self.lock:
            self.bsm.append((time.monotonic(), core['lat'] / 1e7, core['long'] / 1e7, core['heading'] * .0125,
                             core['speed'] * .02))

    def first_request(self, since):
        with self.lock:
            return next((t for t in self.requests if t >= since), None)

    def first_bsm(self, since):
        with self.lock:
            return next((b for b in self.bsm if b[0] >= since), None)


def plant_ctl(ctx, **update):
    ctx['plant_cfg'].update(update)
    path = ctx['control_file']
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(ctx['plant_cfg']))
    os.replace(tmp, path)
    ctx['s'].note('harness', ('plant_control', dict(ctx['plant_cfg'])))
    time.sleep(.1)


def dbw(s, enabled):
    """The Raptor reports: all three disabled (the safety driver's B) or all three enabled (engaged)."""
    s.raptor({'reset': True})
    if enabled:
        s.raptor({'set': {k: {'enabled': True} for k in REPORTS}})
    time.sleep(.4)


def hs(s):
    return s.coordinator().get('hil_safety') or {}


def alarms(s):
    return hs(s).get('alarms') or []


def verdict(s):
    return (hs(s).get('dbw') or {}).get('verdict') or ''


def setup(ctx, arm=True):
    """Fresh stack: AUTONOMOUS at 3 m/s, plant nominal, DBW enabled on all three reports; armed if asked."""
    T, s = ctx['T'], ctx['s']
    plant_ctl(ctx, **DEFAULT_PLANT)
    s.cruise = CRUISE
    t = T.fresh(s, arm=False)                    # resets the fake Raptor to disabled
    dbw(s, True)
    T.wait(lambda: verdict(s).startswith('H2b DBW ENABLED'), 10., 'coordinator sees the DBW enabled', s.describe)
    T.wait(lambda: abs((s.speed() or 0.) - CRUISE) < .05, 15., 'plant at 3 m/s', s.describe)
    if arm:
        end, r = time.monotonic() + 20., None
        while time.monotonic() < end:
            r = s.station.cmd('arm')
            if r.get('ok'):
                break
            time.sleep(.5)
        if not r or not r.get('ok'):
            raise RuntimeError(f'arming refused: {r}')
        s.note('operator', ('arm', r.get('message')))
    return t


def inject_behind(s, args='60 15'):
    t0 = time.monotonic()
    r = s.station.cmd(f'inject behind {args}')
    s.note('operator', ('inject behind', args, r.get('ok'), str(r.get('message'))[:160]))
    return t0, r


def stop_request(ctx, t0, timeout=10.):
    return CC.N.first_true(ctx['s'], lambda: ctx['rec'].first_request(t0) is not None, timeout) and \
        ctx['rec'].first_request(t0)


def own_source(ctx, t0, timeout=10.):
    T, s = ctx['T'], ctx['s']
    return CC.N.first_true(s, lambda: T.first_listing(s, T.SOURCE, t0) is not None, timeout) and \
        T.first_listing(s, T.SOURCE, t0)


def takeover(ctx):
    """The H2b end of a run: B (DBW disabled), disengage (mode LOCAL), inject stop."""
    s = ctx['s']
    dbw(s, False)
    s.plant_command(cmd='mode', mode='LOCAL')
    time.sleep(.5)
    s.station.cmd('inject stop')


class Bag:
    """ros2 bag record of the H2b topics in the bench domain (BENCH ONLY), stopped with SIGINT by PID."""

    def __init__(self, ctx, name):
        from vehicle_test_tools.bench_stack import localhost_env
        self.path = ctx['out'] / 'bags' / name
        self.path.parent.mkdir(parents=True, exist_ok=True)
        k = 1
        while self.path.exists():                 # a repeated check gets its own bag
            k += 1
            self.path = ctx['out'] / 'bags' / f'{name}_{k}'
        name = self.path.name
        self.log = open(ctx['out'] / 'logs' / f'bag_{name}.log', 'ab')
        self.p = subprocess.Popen(['ros2', 'bag', 'record', '-o', str(self.path), *H2B_TOPICS],
                                  env=localhost_env(ctx['s'].vehicle), stdout=self.log, stderr=subprocess.STDOUT,
                                  start_new_session=True)
        time.sleep(2.)                            # discovery before the run starts

    def stop(self):
        if self.p.poll() is None:
            os.killpg(self.p.pid, signal.SIGINT)
            try:
                self.p.wait(15.)
            except subprocess.TimeoutExpired:
                os.killpg(self.p.pid, signal.SIGKILL)
        self.log.close()
        return str(self.path)


def analyse(ctx, bag, name):
    series = RA.load_series(bag)
    result = RA.analyze(series)
    result['plots'] = RA.plot(series, result, str(ctx['out'] / 'plots' / name))
    out = RA.public(result)
    (ctx['out'] / f'analysis_{name}.json').write_text(json.dumps(out, indent=2, default=str))
    return out


def stopped_run(ctx, name, d1=False, hold_s=3.):
    """arm -> bag -> inject behind 60 15 -> request -> (stop) -> hold -> takeover -> R1 -> analysis."""
    T, s = ctx['T'], ctx['s']
    setup(ctx)
    if d1:
        plant_ctl(ctx, d1=True)
    bag = Bag(ctx, name)
    try:
        t0, r = inject_behind(s)
        t_req = stop_request(ctx, t0)
        t_src = own_source(ctx, t0)
        t_stop = CC.N.first_true(s, lambda: (s.speed() or 9.) < .1, 12.)
        if t_stop:
            time.sleep(hold_s)
        speed_before_b = s.speed()
        if d1:
            # The safety driver presses B first, then brakes (bench stand-in). B must reach the recorded Raptor
            # reports before the plant decelerates, or the driver's braking looks like a system onset.
            dbw(s, False)                         # B: all three reports disabled (+ 0.4 s)
            plant_ctl(ctx, d1=False)
        takeover(ctx)
        rec = HB.r1(ctx)
        time.sleep(1.)
    finally:
        path = bag.stop()
    a = analyse(ctx, path, Path(path).name)
    return dict(inject=dict(ok=r.get('ok'), message=str(r.get('message'))[:300], start=r.get('start')),
                inject_to_request_s=round(t_req - t0, 3) if t_req else None,
                inject_to_own_source_s=round(t_src - t0, 3) if t_src else None,
                harness_stopped=bool(t_stop), speed_before_takeover=speed_before_b, bag=path, analysis=a, **rec)


# ------------------------------------------------------------------------------ checks
def b1(ctx):
    T, s = ctx['T'], ctx['s']
    setup(ctx, arm=False)
    rows = []

    def attempt(condition, expect):
        time.sleep(.6)
        r = s.station.cmd('arm')
        refusal = (hs(s).get('arming') or {}).get('last_refusal') or ''
        good = (not r.get('ok')) and expect in str(r.get('message'))
        rows.append(dict(condition=condition, arm_ok=r.get('ok'), message=str(r.get('message'))[:240],
                         status_last_refusal=refusal[:200], passed=good))
        if r.get('ok'):
            s.station.cmd('disarm')
    dbw(s, False)
    attempt('DBW disabled (all three)', 'DBW not verified enabled (H2b)')
    dbw(s, True)
    s.raptor({'silence': ['steering']})
    attempt('steering report stale', 'steering report')
    dbw(s, True)
    s.plant_command(cmd='mode', mode='LOCAL')
    attempt('not AUTONOMOUS (LOCAL)', 'Autoware not AUTONOMOUS')
    s.plant_command(cmd='mode', mode='AUTONOMOUS')
    s.plant_command(cmd='cruise', v=4.)
    T.wait(lambda: (s.speed() or 0.) > 3.9, 15., 'plant at 4 m/s', s.describe)
    attempt('speed 4 m/s', 'H2 lock: ego speed')
    s.plant_command(cmd='cruise', v=CRUISE)
    T.wait(lambda: abs((s.speed() or 0.) - CRUISE) < .05, 15., 'plant back at 3 m/s', s.describe)
    time.sleep(1.2)                               # H2 lock: speed timeout window
    r = s.station.cmd('arm')
    accepted = bool(r.get('ok'))
    s.station.cmd('disarm')
    no_alarm = not alarms(s)
    return dict(passed=all(x['passed'] for x in rows) and accepted and no_alarm, conditions=rows,
                arm_nominal=dict(ok=r.get('ok'), message=str(r.get('message'))[:200]), refusals_never_latch=no_alarm)


def b2(ctx):
    r = stopped_run(ctx, 'B2')
    run = (r['analysis']['runs'] or [{}])[0]
    ok = r['analysis']['result'] == 'PASS' and r['inject_to_request_s'] is not None and \
        r['inject_to_request_s'] <= INJECT_TO_REQUEST_MAX_S and r['r1_sources_gone']
    return dict(passed=ok, inject_to_request_max_s=INJECT_TO_REQUEST_MAX_S, analysis_verdict=run.get('verdict'),
                analysis_failures=run.get('failures'), **r)


def b3(ctx):
    r = stopped_run(ctx, 'B3', d1=True, hold_s=0.)
    run = (r['analysis']['runs'] or [{}])[0]
    reproduced = run.get('verdict') == 'FAIL' and any('no decel onset' in f for f in run.get('failures') or [])
    return dict(passed=reproduced and r['r1_sources_gone'], hazard_reproduced=reproduced,
                note='a reproduced hazard (no deceleration on gate 0): the analysis must FAIL; not an acceptance',
                analysis_verdict=run.get('verdict'), analysis_failures=run.get('failures'), **r)


def b4(ctx):
    T, s = ctx['T'], ctx['s']
    # (a) takeover before the stop: no new stop, no alarm
    setup(ctx)
    dbw(s, False)
    t0, ra = inject_behind(s)
    quiet = HB.watch_no_source(s, T, 8.)
    a = dict(no_new_stop=quiet, alarms=alarms(s), dispatch_blocked=str(hs(s).get('dispatch_blocked'))[:200],
             verdict=verdict(s), inject_ok=ra.get('ok'))
    s.station.cmd('inject stop')
    s.station.cmd('disarm')
    a['passed'] = quiet and 'dbw_fault_or_unknown' not in a['alarms'] and 'DBW interlock' in a['dispatch_blocked']
    # (b) takeover after the stop: our stop stays, no release, no alarm
    setup(ctx)
    t0, rb = inject_behind(s)
    t_src = own_source(ctx, t0)
    dbw(s, False)
    kept = not HB.watch_no_source(s, T, 3.) and T.SOURCE in HB.gate_sources(s)
    ok_c, msg_c = s.confirm()
    kept_after_confirm = T.SOURCE in HB.gate_sources(s)
    b = dict(own_source_after_s=round(t_src - t0, 3) if t_src else None, stop_kept=kept,
             confirm=dict(success=ok_c, message=str(msg_c)[:200]), stop_kept_after_confirm=kept_after_confirm,
             alarms=alarms(s), verdict=verdict(s), encounter_armed=hs(s).get('encounter_armed'))
    b['passed'] = bool(t_src) and kept and kept_after_confirm and 'dbw_fault_or_unknown' not in b['alarms']
    takeover(ctx)                                 # (B already pressed) disengage, inject stop
    rec = HB.r1(ctx)
    return dict(passed=a['passed'] and b['passed'] and rec['r1_sources_gone'], before_stop=a, after_stop=b, **rec)


def b5(ctx):
    T, s = ctx['T'], ctx['s']
    setup(ctx)
    t0, _ = inject_behind(s)
    t_src = own_source(ctx, t0)
    CC.N.first_true(s, lambda: (s.speed() or 9.) < .1, 12.)
    s.station.cmd('inject stop')
    rows = []

    def attempt(label, dbw_enabled, mode, expect_ok):
        dbw(s, dbw_enabled)
        s.plant_command(cmd='mode', mode=mode)
        time.sleep(.6)
        if expect_ok:
            r = s.station.cmd('reset --confirm-scene-clear', timeout=60.)
            gone = T.wait(lambda: T.SOURCE not in HB.gate_sources(s) and T.WATCHDOG_SOURCE not in HB.gate_sources(s)
                          and time.monotonic(), 20., 'R1 removed our sources', s.describe)
            rows.append(dict(case=label, station=dict(ok=r.get('ok'), message=str(r.get('message'))[:240]),
                             sources_gone=bool(gone), passed=bool(r.get('ok')) and bool(gone)))
            return
        r = s.station.cmd('reset --confirm-scene-clear', timeout=60.)
        prep = HB.call_trigger(s, '/v2x/emergency_yield/prepare_reset')
        kept = T.SOURCE in HB.gate_sources(s)
        good = (not r.get('ok')) and 'take over (B) and disengage first' in str(r.get('message')) \
            and not prep['success'] and 'take over (B) and disengage first' in prep['response'] and kept
        rows.append(dict(case=label, station=dict(ok=r.get('ok'), message=str(r.get('message'))[:240]),
                         coordinator_prepare_reset=prep, stop_kept=kept, passed=good))
    attempt('DBW enabled, AUTONOMOUS', True, 'AUTONOMOUS', False)
    attempt('DBW disabled, AUTONOMOUS', False, 'AUTONOMOUS', False)
    attempt('DBW enabled, LOCAL', True, 'LOCAL', False)
    attempt('DBW disabled, LOCAL', False, 'LOCAL', True)
    return dict(passed=bool(t_src) and all(r['passed'] for r in rows), cases=rows)


def b6(ctx):
    T, s = ctx['T'], ctx['s']
    # (a) 4 m/s while armed, no stop yet: lock latched, a new stop is not sent
    setup(ctx)
    s.plant_command(cmd='cruise', v=4.)
    t0 = time.monotonic()
    t_alarm = CC.N.first_true(s, lambda: 'h2_speed_lock' in alarms(s), 15.)
    _, ra = inject_behind(s, '60 15')
    quiet = HB.watch_no_source(s, T, 8.)
    a = dict(alarm_after_s=round(t_alarm - t0, 3) if t_alarm else None, no_new_stop=quiet,
             dispatch_blocked=str(hs(s).get('dispatch_blocked'))[:200], speed=s.speed(), inject_ok=ra.get('ok'))
    a['passed'] = bool(t_alarm) and quiet and 'H2 lock' in a['dispatch_blocked']
    s.station.cmd('inject stop')
    s.plant_command(cmd='cruise', v=CRUISE)
    # (b) stop placed, then 4 m/s (the vehicle does not obey): lock latched, stop kept, supervisor protective stop
    setup(ctx)
    t0, _ = inject_behind(s)
    t_src = own_source(ctx, t0)
    plant_ctl(ctx, force_speed=4.)
    t_f = time.monotonic()
    t_lock = CC.N.first_true(s, lambda: 'h2_speed_lock' in alarms(s), 5.)
    t_sup = CC.N.first_true(s, lambda: 'h2_speed_lock' in (s.supervisor().get('operator_alarms') or []), 5.)
    kept = T.SOURCE in HB.gate_sources(s)
    pid = s.launch_pid('emergency_yield')
    os.kill(pid, signal.SIGSTOP)
    t_kill = time.monotonic()
    try:
        wd = CC.N.first_true(s, lambda: T.WATCHDOG_SOURCE in HB.gate_sources(s), 5.)
        sup = s.supervisor()
    finally:
        os.kill(pid, signal.SIGCONT)
    override = (sup.get('arch_c') or {}).get('h2_protective_override')
    b = dict(own_source_after_s=round(t_src - t0, 3) if t_src else None,
             lock_after_s=round(t_lock - t_f, 3) if t_lock else None,
             supervisor_alarm_after_s=round(t_sup - t_f, 3) if t_sup else None, own_stop_kept=kept,
             protective_stop_after_sigstop_s=round(wd - t_kill, 3) if wd else None, h2_protective_override=override,
             supervisor_latch=sup.get('latch_reason'), speed=s.speed())
    b['passed'] = bool(t_src) and bool(t_lock) and kept and bool(wd) and (wd - t_kill) <= 1.5
    plant_ctl(ctx, force_speed=None)
    takeover(ctx)
    rec = HB.r1(ctx)
    return dict(passed=a['passed'] and b['passed'] and rec['r1_sources_gone'], no_stop_yet=a, stop_placed=b, **rec)


def b7(ctx):
    T, s = ctx['T'], ctx['s']
    setup(ctx)
    t0, _ = inject_behind(s)
    t_src = own_source(ctx, t0)
    v_kill = s.speed()
    pid = s.launch_pid('emergency_yield')
    os.kill(pid, signal.SIGKILL)
    t_kill = time.monotonic()
    wd = CC.N.first_true(s, lambda: T.WATCHDOG_SOURCE in HB.gate_sources(s), 5.)
    t_stop = CC.N.first_true(s, lambda: (s.speed() or 9.) < .1, 12.)
    sup = s.supervisor()
    takeover(ctx)
    s.stop_launch()                              # R2: restart our launch (by PID), then R1
    s.start_launch()
    T.wait(lambda: s.coordinator() and s.supervisor().get('node_state') == 'alive', 60., 'restarted', s.describe)
    time.sleep(1.)
    r = s.station.cmd('reset --confirm-scene-clear', timeout=60.)
    gone = T.wait(lambda: T.SOURCE not in HB.gate_sources(s) and T.WATCHDOG_SOURCE not in HB.gate_sources(s)
                  and time.monotonic(), 20., 'R2 removed our sources', s.describe)
    return dict(passed=bool(t_src) and bool(wd) and (wd - t_kill) <= 1. and bool(gone),
                own_source_after_s=round(t_src - t0, 3) if t_src else None, speed_at_kill=v_kill,
                watchdog_stop_after_sigkill_s=round(wd - t_kill, 3) if wd else None,
                stopped_after_kill_s=round(t_stop - t_kill, 3) if t_stop else None,
                supervisor_latch=sup.get('latch_reason'), r2_r1=dict(ok=r.get('ok'), message=str(r.get('message'))[:200]),
                r2_sources_gone=bool(gone))


def b8(ctx):
    T, s = ctx['T'], ctx['s']
    from vehicle_test_tools import bench_world as W
    proj = W.projection()
    setup(ctx, arm=False)
    rows = []
    for args, lateral, side in (('60 15', 3.5, 'left'), ('40 12 --side right --lateral 0', 0., 'right')):
        t0, r = inject_behind(s, args)
        st = r.get('start') or {}
        ego = st.get('ego') or {}
        sgn = 1. if side == 'left' else -1.
        dist = float(args.split()[0])
        c, sn = math.cos(ego.get('yaw', 0.)), math.sin(ego.get('yaw', 0.))
        ex = ego.get('x', math.nan) - dist * c - sgn * lateral * sn
        ey = ego.get('y', math.nan) - dist * sn + sgn * lateral * c
        err_start = math.hypot(st.get('x', math.nan) - ex, st.get('y', math.nan) - ey)
        sx, sy = proj.forward(st['lat'], st['lon']) if 'lat' in st else (math.nan, math.nan)
        err_latlon = math.hypot(sx - ex, sy - ey)
        ego_heading = (90. - math.degrees(ego.get('yaw', 0.))) % 360.
        CC.N.first_true(s, lambda: ctx['rec'].first_bsm(t0) is not None, 3.)
        bsm = ctx['rec'].first_bsm(t0)
        if bsm:
            bx, by = proj.forward(bsm[1], bsm[2])
            along = (bx - ex) * c + (by - ey) * sn
            across = -(bx - ex) * sn + (by - ey) * c
            bsm_row = dict(along_m=round(along, 3), across_m=round(across, 3), heading_deg=round(bsm[3], 3),
                           speed_mps=round(bsm[4], 2))
        else:
            bsm_row, along, across = None, math.nan, math.nan
        heading_err = abs(((st.get('heading_deg', math.nan) - ego_heading) + 180.) % 360. - 180.)
        bsm_heading_err = abs(((bsm[3] - ego_heading) + 180.) % 360. - 180.) if bsm else math.nan
        good = bool(r.get('ok')) and err_start < .5 and err_latlon < .5 and heading_err < .5 and \
            abs(across) < .5 and -.5 < along < 3. and bsm_heading_err < .5
        rows.append(dict(command=f'inject behind {args}', ok=r.get('ok'), ego=ego, start=st,
                         start_error_m=round(err_start, 4), latlon_error_m=round(err_latlon, 4),
                         heading_error_deg=round(heading_err, 4), first_bsm=bsm_row,
                         bsm_heading_error_deg=None if not bsm else round(bsm_heading_err, 4), passed=good))
        s.station.cmd('inject stop')
    s.plant_command(cmd='ego', on=False)
    time.sleep(.8)
    r = s.station.cmd('inject behind 60 15')
    s.plant_command(cmd='ego', on=True)
    stale = dict(ok=r.get('ok'), message=str(r.get('message'))[:200])
    stale_ok = (not r.get('ok')) and 'ego pose' in stale['message'] and 'old > 0.5 s' in stale['message']
    if r.get('ok'):
        s.station.cmd('inject stop')
    return dict(passed=all(x['passed'] for x in rows) and stale_ok, geometry=rows, stale_pose=stale,
                stale_refused=stale_ok)


CHECKS = {'B1': b1, 'B2': b2, 'B3': b3, 'B4': b4, 'B5': b5, 'B6': b6, 'B7': b7, 'B8': b8}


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
    control.write_text(json.dumps(DEFAULT_PLANT))
    s = CC.make_stack('c', out / 'logs', o.domain, profile=PROFILE,
                      plant_cmd=['python3', str(HERE / 'h2b_plant.py'), '--control-file', str(control)],
                      station_args=('--profile', PROFILE), raptor_args=('--emulate-cmd',))
    s.h2_override = None
    s.cruise = CRUISE
    ctx = dict(T=CC.TProxy(T, 'c'), s=s, out=out, control_file=control, plant_cfg=dict(DEFAULT_PLANT))
    rows = []
    try:
        s.start()
        ctx['rec'] = Recorder(s)
        for name in o.checks.split(','):
            t0 = time.monotonic()
            try:
                r = dict(check=name, **CHECKS[name](ctx))
            except Exception as exc:  # noqa: BLE001 - recorded as a failure
                r = dict(check=name, passed=False, harness_error=f'{type(exc).__name__}: {exc}'[:1200],
                         trace=traceback.format_exc()[-2500:])
            r['duration_s'] = round(time.monotonic() - t0, 1)
            rows.append(r)
            print('[h2b] ' + json.dumps({k: v for k, v in r.items() if k not in ('trace', 'analysis')},
                                        default=str)[:1200], flush=True)
            (out / 'h2b_bench.json').write_text(json.dumps(dict(label='BENCH ONLY — H2b checks', rows=rows),
                                                           indent=1, default=str))
    finally:
        s.stop()
    print(f"[h2b] passed {sum(bool(r['passed']) for r in rows)}/{len(rows)}", flush=True)


if __name__ == '__main__':
    main()
