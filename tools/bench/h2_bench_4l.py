"""H2-4L (BENCH ONLY — NO PHYSICAL VEHICLE): card S3 with a LONG supervisor SIGSTOP (2026-12-22, H2 session finding
F2(b)). Same stack, profile and station as h2_bench.py H2-4 (this file imports h2_bench and adds one check; the
original harness is unchanged).

  H2-4L stationary, stop held, ambulance passed; supervisor SIGSTOP for STALL_S (14 s, past the 10 s Cyclone DDS
        participant lease); Y2 release blocker visible while stalled and our stop kept; SIGCONT; the resumed
        supervisor may latch and place its watchdog stop (accepted: F2(a)/(c) are not fixed); station `ack`;
        then ONE R1 `reset --confirm-scene-clear`, recorded as is (no automatic retry).
        Expected with F2(b): R1 succeeds and the gate shows none of our sources.
        Unfixed (XM1 2026-12-22): R1 refused "... watchdog set_stop request(s) without a response ...".
        If R1 is refused, R2 (restart our launch, then R1) cleans up for the following checks (recorded apart).

  H2-4R FORCED reproduction of the XM1 lost set_stop response (the localhost H2-4L may not lose it): stop held,
        ambulance passed; the gate is frozen (SIGSTOP); the coordinator is frozen until the supervisor latches and
        its watchdog set_stop is pending at the frozen gate; the coordinator resumes; the supervisor is frozen;
        the gate stays frozen until STALL_S-1 s, then resumes (applies the queued request: watchdog source in the
        gate; the supervisor is past its lease, so no matched client gets the answer); 1.5 s later the
        supervisor resumes: response timeout, no response ever, the gate lists the watchdog source. Then `ack` and ONE R1.
        Expected with F2(b): resolved_by_gate, R1 succeeds. Unfixed: R1 refused (unanswered request).

  python3 h2_bench_4l.py --out DIR [--domain 146] [--checks H2-4L]     (all h2_bench checks plus H2-4L by default)
"""
import os
import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import h2_bench as HB  # noqa: E402

CC = HB.CC
STALL_S = 14.


def _summary(s):
    try:
        return s.station.cmd('status')['status']
    except Exception as exc:  # noqa: BLE001 - recorded
        return dict(error=str(exc))


def h2_4l(ctx):
    T, s = ctx['T'], ctx['s']
    HB.setup(ctx)
    held = HB.stop_held(ctx)
    HB.wait_passed(s)
    s.clear_amb()
    pid = s.launch_pid('yield_supervisor')
    os.kill(pid, signal.SIGSTOP)
    t_stop = time.monotonic()
    try:
        t_block = CC.N.first_true(s, lambda: HB.y2_blocked(s), 3.)
        stalled = _summary(s).get('coordinator') or {}
        kept = True
        while time.monotonic() - t_stop < STALL_S:
            if T.SOURCE not in HB.gate_sources(s):
                kept = False
            time.sleep(.1)
        stalled_s = round(time.monotonic() - t_stop, 2)
    finally:
        os.kill(pid, signal.SIGCONT)
    t_cont = time.monotonic()
    wd = CC.N.first_true(s, lambda: T.WATCHDOG_SOURCE in HB.gate_sources(s), 8.)
    time.sleep(3.)                                        # let deadlines (1 s response) and gate evidence settle
    sup = s.supervisor()
    ack_sup = sup.get('stop_acknowledgment') or {}
    after = _summary(s)
    ack = s.station.cmd('ack')
    r = s.station.cmd('reset --confirm-scene-clear', timeout=60.)
    gone = T.wait(lambda: T.SOURCE not in HB.gate_sources(s) and T.WATCHDOG_SOURCE not in HB.gate_sources(s)
                  and time.monotonic(), 20., 'R1 removed our sources', s.describe) if r.get('ok') else False
    r2 = None
    if not r.get('ok'):                                   # R2 cleanup (card): restart our launch, then R1
        s.stop_launch()
        s.start_launch()
        T.wait(lambda: s.coordinator() and s.supervisor().get('node_state') == 'alive', 60., 'restarted', s.describe)
        time.sleep(1.)
        rr = s.station.cmd('reset --confirm-scene-clear', timeout=60.)
        r2 = dict(ok=bool(rr.get('ok')), message=str(rr.get('message'))[:200],
                  sources_gone=bool(T.wait(lambda: T.SOURCE not in HB.gate_sources(s)
                                           and T.WATCHDOG_SOURCE not in HB.gate_sources(s) and time.monotonic(),
                                           20., 'R2 removed our sources', s.describe)))
    return dict(passed=bool(t_block) and kept and bool(r.get('ok')) and bool(gone), **held,
                stall_s=stalled_s, blocker_after_sigstop_s=round(t_block - t_stop, 3) if t_block else None,
                stop_kept_while_stalled=kept,
                stalled_release_blockers=stalled.get('release_blockers'),
                stalled_status_truncated=stalled.get('status_truncated'),
                watchdog_stop_after_sigcont_s=round(wd - t_cont, 3) if wd else None,
                supervisor_latch=sup.get('latch_reason'), supervisor_operator_alarms=sup.get('operator_alarms'),
                supervisor_unanswered=ack_sup.get('unanswered_requests'),
                supervisor_ack_faults=[f.get('name') for f in ack_sup.get('faults') or []],
                supervisor_resolved_by_gate=ack_sup.get('resolved_by_gate'),
                gate_sources_before_r1=after.get('gate_sources'),
                station_ack=str(ack.get('message'))[:300],
                r1_ok=bool(r.get('ok')), r1_message=str(r.get('message'))[:300], r1_sources_gone=bool(gone),
                r2_cleanup=r2, gate_sources_end=HB.gate_sources(s))


def h2_4r(ctx):
    T, s = ctx['T'], ctx['s']
    HB.setup(ctx)
    held = HB.stop_held(ctx)
    HB.wait_passed(s)
    s.clear_amb()
    coord, sup_pid, gate = s.launch_pid('emergency_yield'), s.launch_pid('yield_supervisor'), s.gate.pid
    frozen = set()
    try:
        os.kill(gate, signal.SIGSTOP); frozen.add(gate)
        os.kill(coord, signal.SIGSTOP); frozen.add(coord)
        pending = CC.N.first_true(s, lambda: (s.supervisor().get('stop_acknowledgment') or {}).get('response_state')
                                  == 'pending' and s.supervisor().get('stop_acknowledgment', {}).get('request') is True,
                                  5.)
        os.kill(coord, signal.SIGCONT); frozen.discard(coord)
        os.kill(sup_pid, signal.SIGSTOP); frozen.add(sup_pid)
        # The gate stays frozen too, until late in the stall: when it resumes, the silent supervisor is past its
        # lease, so the gate applies the queued request but has no matched client to answer.
        time.sleep(STALL_S - 1.)
        os.kill(gate, signal.SIGCONT); frozen.discard(gate)
        applied = CC.N.first_true(s, lambda: T.WATCHDOG_SOURCE in HB.gate_sources(s), 5.)
        time.sleep(1.5)
        os.kill(sup_pid, signal.SIGCONT); frozen.discard(sup_pid)
    finally:
        for pid in frozen:
            os.kill(pid, signal.SIGCONT)
    time.sleep(4.)
    sup = s.supervisor()
    ack_sup = sup.get('stop_acknowledgment') or {}
    before = HB.gate_sources(s)
    ack = s.station.cmd('ack')
    r = s.station.cmd('reset --confirm-scene-clear', timeout=60.)
    gone = T.wait(lambda: T.SOURCE not in HB.gate_sources(s) and T.WATCHDOG_SOURCE not in HB.gate_sources(s)
                  and time.monotonic(), 20., 'R1 removed our sources', s.describe) if r.get('ok') else False
    r2 = None
    if not r.get('ok'):
        s.stop_launch()
        s.start_launch()
        T.wait(lambda: s.coordinator() and s.supervisor().get('node_state') == 'alive', 60., 'restarted', s.describe)
        time.sleep(1.)
        rr = s.station.cmd('reset --confirm-scene-clear', timeout=60.)
        r2 = dict(ok=bool(rr.get('ok')), message=str(rr.get('message'))[:200],
                  sources_gone=bool(T.wait(lambda: T.SOURCE not in HB.gate_sources(s)
                                           and T.WATCHDOG_SOURCE not in HB.gate_sources(s) and time.monotonic(),
                                           20., 'R2 removed our sources', s.describe)))
    # Lost = the gate applied it, the request timed out, and no (late) response ever arrived.
    lost = bool(applied) and 'stop_response_timeout' in [f.get('name') for f in ack_sup.get('faults') or []] \
        and not ack_sup.get('late_responses')
    return dict(passed=lost and bool(r.get('ok')) and bool(gone), reproduced_lost_response=lost, **held,
                request_pending_at_frozen_gate=bool(pending), watchdog_source_applied=bool(applied),
                supervisor_latch=sup.get('latch_reason'), supervisor_response_state=ack_sup.get('response_state'),
                supervisor_unanswered=ack_sup.get('unanswered_requests'),
                supervisor_ack_faults=[f.get('name') for f in ack_sup.get('faults') or []],
                supervisor_late_responses=ack_sup.get('late_responses'),
                supervisor_resolved_by_gate=ack_sup.get('resolved_by_gate'), gate_sources_before_r1=before,
                station_ack=str(ack.get('message'))[:300],
                r1_ok=bool(r.get('ok')), r1_message=str(r.get('message'))[:300], r1_sources_gone=bool(gone),
                r2_cleanup=r2, gate_sources_end=HB.gate_sources(s))


HB.CHECKS['H2-4L'] = h2_4l
HB.CHECKS['H2-4R'] = h2_4r

if __name__ == '__main__':
    HB.main()
