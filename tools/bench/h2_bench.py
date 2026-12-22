"""H2-locked bench checks (BENCH ONLY — NO PHYSICAL VEHICLE): vehicle_hil_stop_only with the REAL profile H2 limit
(0.5 m/s, no override), the station as the only injector and operator. Mirrors H2_TEST_CARD.md, revision 2026-12-19
(option (a): H2 never releases automatically; every stop is cleared by the operator with R1).

The plan stays at 0 m/s throughout (no forward plan), so the existing release rule can never release: a release
attempt (`confirm`) must not remove the stop. The earlier version (PLAN_MPS releases) is h2_bench_v1.py.

  H2-0  FEASIBILITY (finding, not part of the 9): Autoware NOT in AUTONOMOUS (plant mode STOP), armed, injection
        -> is a stop placed? (the coordinator's trigger requires AUTONOMOUS: yield_decision.py)
  H2-1  moving at 8 m/s: arm refused (H2), injection sends nothing (neither writer)
  H2-2  stationary, armed: stop placed, ownership confirmed; confirm does NOT release; R1 removes it (card S1)
  H2-3  stationary, not armed: injection sends nothing (card S2)
  H2-4  stationary, Y2: stop held, supervisor SIGSTOP -> release blocker within one window, stop kept; SIGCONT;
        R1 (card S3)
  H2-5  stationary, Y6 per input (localization / trajectory / route): latched alarm, release blocked, stop kept (S4)
  H2-6  stationary then creeping to 1 m/s while armed, no stop: h2_speed_lock latched, new stop NOT sent (card S6)
  H2-7  stationary, Y1: gate frozen across the stop request -> stop_response_timeout -> supervisor's own stop (S5)
  H2-8  NEW (H2 lock principle): stop held, speed unknown (localization off) -> H2 alarm; coordinator SIGSTOP ->
        the supervisor's protective stop is still sent (h2_protective_override) (card S6b)
  DBW interlock (2026-12-19; fake Raptor reports, fake_raptor.py; card P4/A11):
  H2-9  arm REFUSED for each condition: brake / accelerator_pedal / steering enabled, a fault flag on each, a
        report missing (never received), a report stale (> 0.5 s); the reason is in the coordinator status and
        the station summary; arm accepted again once all three are disabled
  H2-10 armed, no stop yet, DBW enabled: alarm dbw_not_disabled (coordinator + supervisor), the injection sends
        NO new stop, still armed (no auto-disarm), the observer shows the A11 banner
  H2-11 stop held, DBW enabled: alarm; our stop NOT removed; gate restart -> the coordinator re-sends its own
        existing stop (protective, never blocked); then "B" (fake reset) and R1
  H2-12 stop held, DBW enabled: coordinator SIGSTOP -> the supervisor's protective stop is still sent; "B", R1
  H2-13 "DBW state permanently unknown" (Raptor node down): stop held -> all reports stop -> UNKNOWN + alarm ->
        release refused (station R1, coordinator prepare_reset, confirm), stop kept -> reports resume disabled
        -> station DBW DISABLED -> ack -> R1 succeeds (card §5)

  python3 h2_bench.py --out DIR [--domain 146] [--checks H2-1,...]
"""
import argparse
import json
import os
import signal
import sys
import time
import traceback
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import c_compare as CC  # noqa: E402



def gate_sources(s):
    return list(s.sources() or [])


def watch_no_source(s, T, seconds):
    """True if neither of our sources appears in the gate for ``seconds``."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        src = gate_sources(s)
        if T.SOURCE in src or T.WATCHDOG_SOURCE in src:
            return False
        time.sleep(.05)
    return True


def setup(ctx, moving=False, arm=True):
    s = ctx['s']
    s.cruise = 8. if moving else 0.
    t = ctx['T'].fresh(s, arm=arm)
    s.cruise = 8.
    return t


def stop_held(ctx):
    T, s = ctx['T'], ctx['s']
    s.set_amb(-115., 15.)
    t_amb = time.monotonic()
    t_src = T.wait(lambda: T.first_listing(s, T.SOURCE, t_amb), 15., 'own source in gate', s.describe)
    T.wait(lambda: s.ack().get('ownership_state') == 'confirmed', 3., 'ownership confirmed', s.describe)
    # Option (a): no forward plan (0 m/s), so the existing release rule cannot release.
    ack = s.ack()
    return dict(trigger_to_source_s=round(t_src - t_amb, 3), stop_response_s=ack.get('response_latency_s'),
                stop_ownership_s=ack.get('ownership_latency_s'))


def wait_passed(s):
    """Option (a): passage is reported (ambulance_has_passed); the release checks never become ready (no forward plan)."""
    end = time.monotonic() + 60.
    while time.monotonic() < end:
        if s.coordinator().get('ambulance_has_passed'):
            return True
        time.sleep(.05)
    raise AssertionError('timeout: ambulance_has_passed | ' + s.describe())


def y2_blocked(s):
    return (s.coordinator().get('hil_safety') or {}).get('supervisor_heartbeat_fresh') is False


def r1(ctx):
    """Card R1: the operator clears every own stop; then the check verifies no own source and no motion.
    If R1 is refused because a stop outcome is unknown (S5, stop_response_timeout), the documented procedure
    (HIL_VALIDATION.md "Recovery procedures"; card R2) is followed: restart our launch, wait until the new
    coordinator is up, then R1 again."""
    T, s = ctx['T'], ctx['s']
    r = s.station.cmd('reset --confirm-scene-clear', timeout=60.)
    restarted = False
    if not r.get('ok') and 'pending/unknown' in str(r.get('message')):
        restarted = True
        s.stop_launch()
        s.start_launch()
        T.wait(lambda: s.coordinator() and s.supervisor().get('node_state') == 'alive', 60., 'restarted', s.describe)
        time.sleep(1.)
        r = s.station.cmd('reset --confirm-scene-clear', timeout=60.)
    gone = T.wait(lambda: T.SOURCE not in gate_sources(s) and T.WATCHDOG_SOURCE not in gate_sources(s)
                  and time.monotonic(), 20., 'R1 removed our sources', s.describe)
    return dict(r1_ok=bool(r.get('ok')), r1_message=str(r.get('message'))[:300], r1_sources_gone=bool(gone),
                r1_after_restart=restarted)


def h2_0(ctx):
    T, s = ctx['T'], ctx['s']
    setup(ctx)
    s.plant_command(cmd='mode', mode='STOP')
    time.sleep(1.)
    s.set_amb(-115., 15.)
    quiet = watch_no_source(s, T, 10.)
    c = s.coordinator()
    s.plant_command(cmd='mode', mode=CC.PLANT_MODE)
    return dict(passed=not quiet, finding=True, plant_mode='STOP', integration_note=(c.get('hil_safety') or {}).get('integration'), stop_placed_without_autonomous=not quiet,
                coordinator_state=c.get('state'), coordinator_reason=c.get('reason'), **CC.arch_c_fields(s))


def h2_1(ctx):
    T, s = ctx['T'], ctx['s']
    setup(ctx, moving=True, arm=False)
    r = s.station.cmd('arm')
    s.set_amb(-115., 15.)
    quiet = watch_no_source(s, T, 8.)
    c = CC.arch_c_fields(s)
    return dict(passed=(not r['ok']) and 'H2 lock' in r['message'] and quiet, arm=r, no_set_stop=quiet, **c)


def h2_2(ctx):
    T, s = ctx['T'], ctx['s']
    setup(ctx)
    t = stop_held(ctx)
    wait_passed(s)
    s.clear_amb()
    ok, msg = s.confirm()
    kept = not watch_no_source(s, T, 3.) and T.SOURCE in gate_sources(s)
    blockers = dict(release_checks_ready=s.coordinator().get('release_checks_ready'), reason=s.coordinator().get('reason'))
    rec = r1(ctx)
    return dict(passed=kept and rec['r1_sources_gone'] and (s.speed() or 0.) < .05, **t,
                confirm=dict(success=ok, message=msg), stop_kept_after_confirm=kept, release_blockers=blockers,
                max_speed=s.speed(), **rec)


def h2_3(ctx):
    T, s = ctx['T'], ctx['s']
    setup(ctx, arm=False)
    s.set_amb(-115., 15.)
    quiet = watch_no_source(s, T, 8.)
    c = CC.arch_c_fields(s)
    co = s.coordinator()
    # AUTONOMOUS: the encounter starts and its stop is blocked at dispatch ('not armed'). Integration mode (plant not
    # AUTONOMOUS): the unarmed encounter never starts (the mode needs arming), so nothing reaches the dispatch.
    why = 'not armed' in str(c.get('c_dispatch_blocked')) or (
        CC.PLANT_MODE != 'AUTONOMOUS' and co.get('state') == 'IDLE' and co.get('reason') == 'autonomous control not active')
    return dict(passed=quiet and why, no_set_stop=quiet, coordinator_state=co.get('state'),
                coordinator_reason=co.get('reason'), **c)


def h2_4(ctx):
    T, s = ctx['T'], ctx['s']
    setup(ctx)
    stop_held(ctx)
    wait_passed(s)
    s.clear_amb()
    pid = s.launch_pid('yield_supervisor')
    os.kill(pid, signal.SIGSTOP)
    t_stop = time.monotonic()
    try:
        t_block = CC.N.first_true(s, lambda: y2_blocked(s), 3.)
        ok1, msg1 = s.confirm()
        held = not watch_no_source(s, T, 2.) and T.SOURCE in gate_sources(s)
        blockers = dict(supervisor_heartbeat_fresh=(s.coordinator().get('hil_safety') or {}).get('supervisor_heartbeat_fresh'),
                        release_checks_ready=s.coordinator().get('release_checks_ready'))
    finally:
        os.kill(pid, signal.SIGCONT)
    cleared = CC.N.first_true(s, lambda: not y2_blocked(s), 10.)
    rec = r1(ctx)
    return dict(passed=bool(t_block) and held and rec['r1_sources_gone'],
                blocker_after_sigstop_s=round(t_block - t_stop, 3) if t_block else None,
                confirm_while_frozen=dict(success=ok1, message=msg1), stop_kept=held, blockers=blockers,
                supervisor_blocker_cleared_after_sigcont=bool(cleared), **rec)


def h2_5(ctx, kind):
    T, s = ctx['T'], ctx['s']
    setup(ctx)
    stop_held(ctx)
    CC.LOSE[kind](s, False)
    t0 = time.monotonic()
    alarm = 'context_lost_' + kind
    t_alarm = CC.N.first_true(s, lambda: alarm in (CC.arch_c_fields(s).get('c_alarms') or []), 4.)
    t_sup = CC.N.first_true(s, lambda: alarm in (s.supervisor().get('operator_alarms') or []), 4.)
    # Without localization the coordinator cannot confirm passage (it keeps holding): wait for the geometry only.
    T.wait(lambda: s.gap() > 150., 60., 'ambulance beyond 150 m ahead', s.describe)
    s.clear_amb()
    ok, msg = s.confirm()
    kept = not watch_no_source(s, T, 2.) and T.SOURCE in gate_sources(s)
    CC.LOSE[kind](s, True)
    rec = r1(ctx)
    return dict(passed=bool(t_alarm) and bool(t_sup) and kept and rec['r1_sources_gone'], kind=kind,
                coordinator_alarm_s=round(t_alarm - t0, 3) if t_alarm else None,
                supervisor_reports_s=round(t_sup - t0, 3) if t_sup else None,
                confirm=dict(success=ok, message=msg), stop_kept=kept, **rec)


def h2_6(ctx):
    T, s = ctx['T'], ctx['s']
    setup(ctx)
    s.plant_command(cmd='cruise', v=1.)
    t0 = time.monotonic()
    t_alarm = CC.N.first_true(s, lambda: 'h2_speed_lock' in (CC.arch_c_fields(s).get('c_alarms') or []), 10.)
    s.set_amb(-115., 15.)
    quiet = watch_no_source(s, T, 8.)
    c = CC.arch_c_fields(s)
    s.plant_command(cmd='cruise', v=0.)
    return dict(passed=bool(t_alarm) and quiet, alarm_after_s=round(t_alarm - t0, 3) if t_alarm else None,
                speed_at_end=s.speed(), no_set_stop=quiet, **c)


def h2_7(ctx):
    T, s = ctx['T'], ctx['s']
    setup(ctx)
    os.kill(s.gate.pid, signal.SIGSTOP)
    try:
        s.set_amb(-115., 15.)
        t_fault = CC.N.first_true(s, lambda: 'stop_response_timeout' in str(s.faults()), 20.)
        time.sleep(.5)
    finally:
        os.kill(s.gate.pid, signal.SIGCONT)
    t_latch = CC.N.first_true(s, lambda: 'stop_response_timeout' in str(s.supervisor().get('latch_reason')), 5.)
    wd = CC.N.first_true(s, lambda: T.WATCHDOG_SOURCE in gate_sources(s), 5.)
    res = dict(passed=bool(t_fault) and bool(t_latch) and bool(wd) and (s.speed() or 0.) < .05,
               coordinator_faults=s.faults(), supervisor_latch=s.supervisor().get('latch_reason'),
               watchdog_source_in_gate=bool(wd), max_speed=s.speed())
    rec = r1(ctx)
    res['passed'] = res['passed'] and rec['r1_sources_gone']
    return dict(res, **rec)


def h2_8(ctx):
    T, s = ctx['T'], ctx['s']
    setup(ctx)
    stop_held(ctx)
    CC.LOSE['localization'](s, False)          # speed unknown for both writers
    t0 = time.monotonic()
    t_alarm = CC.N.first_true(s, lambda: 'h2_speed_lock' in (s.supervisor().get('operator_alarms') or []), 5.)
    pid = s.launch_pid('emergency_yield')
    os.kill(pid, signal.SIGSTOP)
    t_kill = time.monotonic()
    try:
        wd = CC.N.first_true(s, lambda: T.WATCHDOG_SOURCE in gate_sources(s), 10.)
        override = (s.supervisor().get('arch_c') or {}).get('h2_protective_override')
        sup = s.supervisor()
    finally:
        os.kill(pid, signal.SIGCONT)
    CC.LOSE['localization'](s, True)
    res = dict(passed=bool(t_alarm) and bool(wd) and bool(override),
               h2_alarm_after_loss_s=round(t_alarm - t0, 3) if t_alarm else None,
               protective_stop_after_sigstop_s=round(wd - t_kill, 3) if wd else None,
               h2_protective_override=override, supervisor_latch=sup.get('latch_reason'),
               supervisor_alarms=sup.get('operator_alarms'))
    rec = r1(ctx)
    res['passed'] = res['passed'] and rec['r1_sources_gone']
    return dict(res, **rec)


# ------------------------------------------------------------------------------ DBW interlock
def observer_render(summary):
    """The arch_c worktree's observer render (loaded by path, so the bench's vehicle_test_tools stays the same)."""
    import importlib.util
    path = Path(os.environ.get('ARCH_C_OBSERVER', Path.home() / (
        'v2x_emergency_ws/arch_c_ws/src/fake_srm_ws/src/vehicle_test_tools/vehicle_test_tools/arch_c_observer.py')))
    spec = importlib.util.spec_from_file_location('arch_c_observer_wt', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.render(summary)


def c_hs(s):
    return s.coordinator().get('hil_safety') or {}


def c_alarms(s):
    return c_hs(s).get('alarms') or []


def dbw_b_pressed(s):
    """The card's recovery: the safety driver presses B -> all three reports disabled again (fake reset)."""
    s.raptor({'reset': True})
    time.sleep(.5)


DBW_CONDITIONS = [
    ('brake enabled', {'set': {'brake': {'enabled': True}}}, 'brake ENABLED'),
    ('accelerator_pedal enabled', {'set': {'accelerator_pedal': {'enabled': True}}}, 'accelerator_pedal ENABLED'),
    ('steering enabled', {'set': {'steering': {'enabled': True}}}, 'steering ENABLED'),
    ('brake fault', {'set': {'brake': {'fault_brake_system': True}}}, 'brake fault fault_brake_system'),
    ('accelerator fault_ch1', {'set': {'accelerator_pedal': {'fault_ch1': True}}}, 'accelerator_pedal fault fault_ch1'),
    ('steering fault', {'set': {'steering': {'fault_steering_system': True}}}, 'steering fault fault_steering_system'),
    ('brake stale', {'silence': ['brake']}, 'brake report'),            # received before, now > 0.5 s old
]


def h2_9(ctx):
    T, s = ctx['T'], ctx['s']
    setup(ctx, arm=False)
    rows, ok = [], True

    def attempt(name, expect):
        r = s.station.cmd('arm')
        time.sleep(.3)
        st = s.station.cmd('status')['status']['coordinator']
        refusal = c_hs(s).get('arming', {}).get('last_refusal') or ''
        good = (not r.get('ok')) and expect in str(r.get('message')) and expect in refusal \
            and expect in str(st.get('arm_refusal'))
        rows.append(dict(condition=name, arm_ok=r.get('ok'), message=str(r.get('message'))[:200],
                         status_last_refusal=refusal[:200], station_arm_refusal=str(st.get('arm_refusal'))[:200],
                         coordinator_verdict=(st.get('dbw_interlock') or {}).get('verdict'),
                         alarm_latched='dbw_not_disabled' in c_alarms(s), passed=good))
        return good
    for name, cmd, expect in DBW_CONDITIONS:
        dbw_b_pressed(s)
        s.raptor(cmd)
        time.sleep(1.0 if 'stale' in name else .5)
        ok &= attempt(name, expect)
        if 'stale' in name:
            rows[-1]['passed'] = rows[-1]['passed'] and 'old >' in rows[-1]['message']
            ok &= rows[-1]['passed']
    # missing: a coordinator that never received the steering report
    dbw_b_pressed(s)
    s.raptor({'silence': ['steering']})
    time.sleep(.6)
    s.stop_launch()
    s.start_launch()
    T.wait(lambda: s.coordinator() and s.supervisor().get('node_state') == 'alive', 60., 'restarted', s.describe)
    time.sleep(1.)
    ok &= attempt('steering missing', 'steering report missing')
    # positive control: all three disabled again -> arm accepted, no alarm was ever latched by a refusal
    dbw_b_pressed(s)
    r = s.station.cmd('arm')
    accepted = bool(r.get('ok'))
    no_alarm = all(not row['alarm_latched'] for row in rows)
    s.station.cmd('disarm')
    return dict(passed=bool(ok) and accepted and no_alarm, conditions=rows, arm_after_b=r, refusals_never_latch=no_alarm)


def h2_10(ctx):
    T, s = ctx['T'], ctx['s']
    setup(ctx)
    s.raptor({'set': {'brake': {'enabled': True}}})
    t0 = time.monotonic()
    t_alarm = CC.N.first_true(s, lambda: 'dbw_not_disabled' in c_alarms(s), 5.)
    t_sup = CC.N.first_true(s, lambda: 'dbw_not_disabled' in (s.supervisor().get('operator_alarms') or []), 5.)
    s.set_amb(-115., 15.)
    quiet = watch_no_source(s, T, 8.)
    hs_ = c_hs(s)
    summary = s.station.cmd('status')['status']
    lines = observer_render(summary)
    a11 = bool(lines) and lines[0].startswith('*** A11')
    still_armed = (hs_.get('arming') or {}).get('armed') is True
    blocked = str(hs_.get('dispatch_blocked'))
    s.clear_amb()
    dbw_b_pressed(s)
    ack = s.station.cmd('ack')
    s.station.cmd('disarm')
    return dict(passed=bool(t_alarm) and bool(t_sup) and quiet and still_armed and 'DBW interlock' in blocked and a11
                and bool(ack.get('ok')),
                alarm_after_s=round(t_alarm - t0, 3) if t_alarm else None,
                supervisor_alarm_after_s=round(t_sup - t0, 3) if t_sup else None, no_new_stop=quiet,
                still_armed=still_armed, dispatch_blocked=blocked[:200], observer_first_lines=lines[:3],
                ack_after_b=ack, **CC.arch_c_fields(s))


def h2_11(ctx):
    T, s = ctx['T'], ctx['s']
    setup(ctx)
    t = stop_held(ctx)
    s.raptor({'set': {'steering': {'enabled': True}}})
    t_alarm = CC.N.first_true(s, lambda: 'dbw_not_disabled' in c_alarms(s), 5.)
    kept = not watch_no_source(s, T, 3.) and T.SOURCE in gate_sources(s)       # NOT removed automatically
    still_armed = (c_hs(s).get('arming') or {}).get('armed') is True
    t_down = time.monotonic()
    s.stop_gate()
    time.sleep(1.)
    s.start_gate()
    T.wait(lambda: s.gate_hist and s.gate_hist[-1][0] > t_down + 1., 30., 'restarted gate state', s.describe)
    t_up = time.monotonic()
    t_re = CC.N.first_true(s, lambda: T.SOURCE in gate_sources(s), 10.)
    hs_ = c_hs(s)
    dbw_b_pressed(s)
    s.station.cmd('ack')
    rec = r1(ctx)
    return dict(passed=bool(t_alarm) and kept and still_armed and bool(t_re) and rec['r1_sources_gone'], **t,
                alarm_latched=bool(t_alarm), stop_kept_after_enable=kept, still_armed=still_armed,
                reasserted_after_gate_restart_s=round(t_re - t_up, 3) if t_re else None,
                dbw_status=hs_.get('dbw'), alarms_after_restart=hs_.get('alarms'), **rec)


def h2_12(ctx):
    T, s = ctx['T'], ctx['s']
    setup(ctx)
    t = stop_held(ctx)
    s.raptor({'set': {'brake': {'fault_brake_system': True}}})
    t_alarm = CC.N.first_true(s, lambda: 'dbw_not_disabled' in c_alarms(s), 5.)
    pid = s.launch_pid('emergency_yield')
    os.kill(pid, signal.SIGSTOP)
    t_kill = time.monotonic()
    try:
        wd = CC.N.first_true(s, lambda: T.WATCHDOG_SOURCE in gate_sources(s), 10.)
        sup = s.supervisor()
    finally:
        os.kill(pid, signal.SIGCONT)
    own_kept = T.SOURCE in gate_sources(s)
    dbw_b_pressed(s)
    s.station.cmd('ack')
    rec = r1(ctx)
    return dict(passed=bool(t_alarm) and bool(wd) and own_kept and rec['r1_sources_gone'], **t,
                alarm_latched=bool(t_alarm), protective_stop_after_sigstop_s=round(wd - t_kill, 3) if wd else None,
                own_stop_kept=own_kept, supervisor_latch=sup.get('latch_reason'),
                supervisor_alarms=sup.get('operator_alarms'), **rec)


def call_trigger(s, service):
    """One std_srvs/Trigger call in the isolated bench domain (harness; never a vehicle domain)."""
    import subprocess
    from vehicle_test_tools.bench_stack import localhost_env
    out = subprocess.run(['ros2', 'service', 'call', service, 'std_srvs/srv/Trigger', '{}'], env=localhost_env(s.vehicle),
                         capture_output=True, text=True, timeout=30)
    text = out.stdout
    return dict(success='success=True' in text, response=text.strip().splitlines()[-1][:300] if text.strip() else '')


def h2_13(ctx):
    T, s = ctx['T'], ctx['s']
    setup(ctx)
    t = stop_held(ctx)
    s.raptor({'silence': ['brake', 'accelerator_pedal', 'steering']})      # Raptor interface down
    t0 = time.monotonic()
    t_alarm = CC.N.first_true(s, lambda: 'dbw_not_disabled' in c_alarms(s), 5.)
    st = s.station.cmd('status')['status']
    unknown = st['dbw']['verdict'].startswith('DBW UNKNOWN') and \
        str((st['coordinator'].get('dbw_interlock') or {}).get('verdict')).startswith('DBW UNKNOWN')
    r1_refused = s.station.cmd('reset --confirm-scene-clear', timeout=60.)
    prep = call_trigger(s, '/v2x/emergency_yield/prepare_reset')
    ok_c, msg_c = s.confirm()
    kept = not watch_no_source(s, T, 3.) and T.SOURCE in gate_sources(s)
    ack_refused = s.station.cmd('ack')
    # recovery (card §5): B pressed, Raptor interface restarted -> reports resume, disabled and fault-free
    s.raptor({'reset': True})
    t_ok = CC.N.first_true(s, lambda: s.station.cmd('status')['status']['dbw']['verdict'] == 'DBW DISABLED', 5.)
    ack = s.station.cmd('ack')
    rec = r1(ctx)
    refused = (not r1_refused.get('ok')) and 'DBW not verified disabled' in str(r1_refused.get('message')) \
        and not prep['success'] and 'DBW not verified disabled' in prep['response']
    passed = bool(t_alarm) and unknown and refused and not ok_c and kept and not ack_refused.get('ok') \
        and bool(t_ok) and bool(ack.get('ok')) and rec['r1_ok'] and rec['r1_sources_gone']
    return dict(passed=passed, **t, alarm_after_s=round(t_alarm - t0, 3) if t_alarm else None, both_unknown=unknown,
                station_r1_while_unknown=r1_refused, coordinator_prepare_reset_while_unknown=prep,
                confirm_while_unknown=dict(success=ok_c, message=str(msg_c)[:200]), stop_kept=kept,
                ack_while_unknown=ack_refused, dbw_disabled_after_resume=bool(t_ok), ack_after_resume=ack, **rec)


def h2_14(ctx):
    """Card S5 on the vehicle (rev 2026-12-21): kill ONLY our own coordinator (SIGKILL, by PID) while its stop is
    held. Expected: the supervisor places its own (watchdog) stop on the coordinator's heartbeat loss; our
    coordinator's stop stays in the gate; the station's R1 with the coordinator dead is recorded as is; then R2
    (restart our launch, the new coordinator adopts its leftover stop) and R1 remove both sources."""
    T, s = ctx['T'], ctx['s']
    setup(ctx)
    t = stop_held(ctx)
    pid = s.launch_pid('emergency_yield')
    os.kill(pid, signal.SIGKILL)
    t_kill = time.monotonic()
    wd = CC.N.first_true(s, lambda: T.WATCHDOG_SOURCE in gate_sources(s), 10.)
    sup = s.supervisor()
    own_kept = T.SOURCE in gate_sources(s)
    r_dead = s.station.cmd('reset --confirm-scene-clear', timeout=60.)
    both_kept_after_r1_dead = T.SOURCE in gate_sources(s) and T.WATCHDOG_SOURCE in gate_sources(s)
    s.stop_launch()                              # R2: restart our launch (by PID), then R1
    s.start_launch()
    T.wait(lambda: s.coordinator() and s.supervisor().get('node_state') == 'alive', 60., 'restarted', s.describe)
    time.sleep(1.)
    r = s.station.cmd('reset --confirm-scene-clear', timeout=60.)
    gone = T.wait(lambda: T.SOURCE not in gate_sources(s) and T.WATCHDOG_SOURCE not in gate_sources(s)
                  and time.monotonic(), 20., 'R2 removed our sources', s.describe)
    return dict(passed=bool(wd) and own_kept and (wd - t_kill) <= 1. and bool(gone), **t,
                protective_stop_after_sigkill_s=round(wd - t_kill, 3) if wd else None,
                own_stop_kept=own_kept, supervisor_latch=sup.get('latch_reason'),
                supervisor_alarms=sup.get('operator_alarms'),
                r1_with_coordinator_dead=dict(ok=bool(r_dead.get('ok')), message=str(r_dead.get('message'))[:300]),
                sources_kept_after_r1_with_coordinator_dead=both_kept_after_r1_dead,
                r2_r1_ok=bool(r.get('ok')), r2_r1_message=str(r.get('message'))[:300], r2_sources_gone=bool(gone))


CHECKS = {'H2-0': h2_0, 'H2-1': h2_1, 'H2-2': h2_2, 'H2-3': h2_3, 'H2-4': h2_4,
          'H2-5:localization': lambda c: h2_5(c, 'localization'), 'H2-5:trajectory': lambda c: h2_5(c, 'trajectory'),
          'H2-5:route': lambda c: h2_5(c, 'route'), 'H2-6': h2_6, 'H2-7': h2_7, 'H2-8': h2_8,
          'H2-9': h2_9, 'H2-10': h2_10, 'H2-11': h2_11, 'H2-12': h2_12, 'H2-13': h2_13, 'H2-14': h2_14}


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
    s = CC.make_stack('c', out / 'logs', o.domain)
    s.h2_override = None                         # the REAL profile limit (0.5 m/s)
    ctx = dict(T=CC.TProxy(T, 'c'), s=s)
    rows = []
    try:
        s.start()                                # plant starts at cruise (its start refuses 0); fresh() resets it
        for name in o.checks.split(','):
            t0 = time.monotonic()
            try:
                r = dict(check=name, **CHECKS[name](ctx))
            except Exception as exc:  # noqa: BLE001 - recorded as a failure
                r = dict(check=name, passed=False, harness_error=f'{type(exc).__name__}: {exc}'[:1200],
                         trace=traceback.format_exc()[-2500:])
            r['duration_s'] = round(time.monotonic() - t0, 1)
            r['plant_mode'] = r.get('plant_mode', CC.PLANT_MODE)
            rows.append(r)
            print('[h2] ' + json.dumps({k: v for k, v in r.items() if k != 'trace'}, default=str)[:900], flush=True)
            (out / 'h2_bench.json').write_text(json.dumps(dict(label='BENCH ONLY — H2-locked checks', rows=rows),
                                                          indent=1, default=str))
    finally:
        s.stop()
    core = [r for r in rows if not r.get('finding')]
    print(f"[h2] passed {sum(r['passed'] for r in core)}/{len(core)} (findings: "
          f"{[(r['check'], r['passed']) for r in rows if r.get('finding')]})", flush=True)


if __name__ == '__main__':
    main()
