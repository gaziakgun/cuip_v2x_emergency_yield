"""Architecture C (ARCH_C.md): Y1, Y2, Y6, arming, the H2 lock, the vehicle_hil_stop_only profile and the
HIL test station. Pure logic and mocked ROS boundaries only; the bench campaign is in validation/arch_c_*.
"""
import json
import math
import os
import time
from types import SimpleNamespace as NS

import pytest
import yaml
from tier4_control_msgs.msg import IsStopped

from cuip_v2x_emergency_yield import action_authority as aa
from cuip_v2x_emergency_yield.arch_c_node import ArchCNodeMixin
from cuip_v2x_emergency_yield import deployment as dep
from cuip_v2x_emergency_yield import heartbeat as hb
from cuip_v2x_emergency_yield import hil_safety as hs
from cuip_v2x_emergency_yield import stop_supervision as ss
from cuip_v2x_emergency_yield import status_split as split
from cuip_v2x_emergency_yield.autoware_adapter import AutowareAdapter
from cuip_v2x_emergency_yield.yield_supervisor import Watchdog, WatchdogConfig

from test_f5_retry_deadline import Client
from test_vehicle_deployment_hardening import PACKAGE

# The Arch C vehicle profiles (DBW interlock, compact status): H2, H2b, H3, PULLOVER.
ARCH_C_YAMLS = ('vehicle_hil_stop_only.yaml', 'vehicle_hil_h2b.yaml', 'vehicle_hil_h3.yaml', 'vehicle_hil_pullover.yaml')

ISOLATED = {'ROS_LOCALHOST_ONLY': '1', 'ROS_DOMAIN_ID': '150'}
GATE = (1,)*16


# ================================================================ arming
def test_arming_window_opens_expires_and_refuses():
    a = hs.Arming(10.)
    assert not a.armed(0.)
    ok, msg = a.arm(0., refusal='faults present: x')
    assert not ok and 'faults present' in msg and not a.armed(0.)
    ok, _ = a.arm(1.)
    assert ok and a.armed(10.9) and not a.armed(11.1)          # time-limited
    assert a.status(11.1)['armed'] is False
    a.arm(20.)
    assert a.disarm('operator') is True and not a.armed(20.1)
    assert a.disarm('again') is False


@pytest.mark.parametrize('window', [0., -1., hs.ARMING_MAX_WINDOW_S+1, math.inf, math.nan])
def test_arming_window_must_be_bounded(window):
    with pytest.raises(ValueError):
        hs.Arming(window)


def test_dispatch_block_rules():
    d = hs.dispatch_block
    assert d(stop=True, armed=True, encounter_armed=False, h2_block='') == ''
    assert d(stop=False, armed=True, encounter_armed=False, h2_block='') == ''
    assert 'not armed' in d(stop=True, armed=False, encounter_armed=False, h2_block='')
    assert 'not armed' in d(stop=False, armed=False, encounter_armed=False, h2_block='')
    # The protective retries of an encounter armed in time continue after the window closed.
    assert d(stop=True, armed=False, encounter_armed=True, h2_block='') == ''
    # A release needs a currently open window.
    assert 'not armed' in d(stop=False, armed=False, encounter_armed=True, h2_block='')
    # H2 lock (2026-12-19): it blocks STARTING new behaviour (a new stop, any release) ...
    for armed in (True, False):
        assert 'H2 lock' in d(stop=True, armed=armed, encounter_armed=False, h2_block='ego speed 1 m/s')
        for enc in (True, False):
            assert 'H2 lock' in d(stop=False, armed=armed, encounter_armed=enc, h2_block='ego speed 1 m/s')
    # ... but never a protective stop (reasserting the stop of an armed encounter).
    for armed in (True, False):
        assert d(stop=True, armed=armed, encounter_armed=True, h2_block='ego speed unknown') == ''


# ================================================================ H2 lock
def test_h2_lock_blocks_overspeed_and_unknown_speed_and_latches():
    h = hs.H2Lock(.5, 1.)
    assert 'unknown' in h.block(0., latch=False) and h.latched is None   # no speed yet
    assert 'unknown' in h.block(0.) and h.latched is not None           # unknown speed latches too
    h.observe(0., 0.)
    assert h.acknowledge(0.)[0] and h.latched is None
    h.observe(0., .3)
    assert h.block(.5) == '' and h.latched is None
    assert 'unknown' in h.block(1.6, latch=False)           # stale
    h.observe(2., .51)
    assert '0.51' in h.block(2.) and h.latched is not None
    h.observe(3., 0.)
    assert h.block(3.) == '' and h.latched is not None      # latched until acknowledged
    ok, _ = h.acknowledge(3.)
    assert ok and h.latched is None


def test_h2_status_and_queries_never_latch():
    h = hs.H2Lock(.5)
    h.observe(0., 3.)
    assert h.status(0.)['blocking'] and h.latched is None
    assert h.block(0., latch=False) and h.latched is None
    assert h.acknowledge(0.)[0] is False and h.latched is None
    h.block(0.)
    assert h.latched is not None


def test_h2_acknowledge_refused_while_moving():
    h = hs.H2Lock(.5)
    h.observe(0., 2.)
    h.block(0.)
    ok, why = h.acknowledge(0.)
    assert not ok and 'still active' in why and h.latched is not None


def test_h2_limit_is_capped_in_the_profile_not_in_the_lock():
    assert hs.H2_MAX_SPEED_LIMIT_MPS == .5
    with pytest.raises(ValueError):
        hs.H2Lock(0.)


# ================================================================ Y6 context alarm
@pytest.mark.parametrize('kind', hs.CONTEXT_KINDS)
def test_y6_latches_on_loss_of_each_context_input(kind):
    c = hs.ContextAlarm()
    all_ok = {k: True for k in hs.CONTEXT_KINDS}
    assert c.update(0., all_ok) == [] and c.all_fresh()
    lost = dict(all_ok, **{kind: False})
    assert c.update(.1, lost) == ['context_lost_'+kind]
    assert c.update(.2, lost) == []                          # latched once
    assert c.update(.3, all_ok) == [] and 'context_lost_'+kind in c.latched   # stays latched when it returns
    ok, _ = c.acknowledge()
    assert ok and not c.latched


def test_y6_needs_the_input_seen_first_and_refuses_ack_while_stale():
    c = hs.ContextAlarm()
    assert c.update(0., {}) == []                            # never seen: no alarm (startup)
    c.update(.1, dict(localization=True, trajectory=True, route=True))
    c.update(.2, dict(localization=False, trajectory=False, route=True))
    assert set(c.latched) == {'context_lost_localization', 'context_lost_trajectory'}
    ok, why = c.acknowledge()
    assert not ok and 'localization' in why and c.latched


# ================================================================ Y2 supervisor heartbeat
def shb(seq, pid=7, alarm=False, ready=True):
    return json.dumps(dict(seq=seq, pid=pid, alarm=alarm, stop_path_ready=ready))


def live_monitor(window=.2):
    m = ss.SupervisorMonitor(3., 0., heartbeat_window_s=window)
    m.receive(0., json.dumps(dict(alarm=False)))
    return m


def test_y2_release_requires_a_heartbeat_within_one_period():
    m = live_monitor(.2)
    assert not m.usable_for_release(.1)                       # status alive but no heartbeat yet
    m.receive_heartbeat(.1, shb(1))
    assert m.usable_for_release(.3)
    assert not m.usable_for_release(.31)                      # the old rule would allow it until 3 s
    assert m.alive(.31) and m.heartbeat_fault(.31) == ss.SUPERVISOR_HEARTBEAT_STALE


def test_y2_heartbeat_with_alarm_or_without_stop_path_blocks():
    m = live_monitor()
    m.receive_heartbeat(0., shb(1, alarm=True))
    assert not m.usable_for_release(.05)
    m.receive_heartbeat(.1, shb(2, ready=False))
    assert not m.usable_for_release(.15)
    m.receive_heartbeat(.2, shb(3))
    assert m.usable_for_release(.25)


def test_y2_replayed_or_malformed_heartbeat_does_not_refresh():
    m = live_monitor()
    m.receive_heartbeat(0., shb(5))
    m.receive_heartbeat(.15, shb(5))                          # duplicate seq, same process
    m.receive_heartbeat(.16, shb(4))
    m.receive_heartbeat(.17, '{"bad": 1}')
    assert not m.usable_for_release(.25)
    assert m.hb_regressions == 2 and m.hb_malformed == 1
    m.receive_heartbeat(.3, shb(1, pid=8))                    # a new supervisor process starts at 1
    assert m.usable_for_release(.35)


def test_y2_window_zero_keeps_the_earlier_behaviour():
    m = live_monitor(0.)
    assert m.usable_for_release(2.9) and not m.usable_for_release(3.1)
    with pytest.raises(ValueError):
        ss.SupervisorMonitor(3., 0., heartbeat_window_s=-1.)


# ================================================================ Y1 supervisor on stop faults
def node_hb(seq, mode=hb.STOPPING, stop_faults=(), armed=True, encounter=False, own=False, pid=11, alarms=()):
    return hb.encode(seq, mode, own_stop=own, watchdog_stop_adopted=False, pid=pid,
                     extra=dict(stop_faults=list(stop_faults), alarms=list(alarms), armed=armed,
                                encounter_armed=encounter))


def wd(y1=True, arming=True, h2=None):
    w = Watchdog(WatchdogConfig(.5, 1., True, 1., 1.))
    w.configure_arch_c(alarm_on_stop_faults=y1, arming_required=arming, h2_lock=h2)
    assert w.gate_message(False, [], GATE)
    return w


@pytest.mark.parametrize('fault', ss.ACK_FAULTS + (ss.STOP_SERVICE_UNAVAILABLE,))
def test_y1_armed_stop_fault_latches_the_watchdog_stop(fault):
    w = wd()
    w.heartbeat(0., node_hb(1, stop_faults=[fault], mode=hb.MONITORING))   # in ANY mode (F11 is after release)
    assert w.step(.05) is True and w.latched and 'Y1' in w.latch_reason and fault in w.latch_reason


def test_y1_unarmed_stop_fault_raises_an_operator_alarm_without_a_stop():
    w = wd()
    w.heartbeat(0., node_hb(1, stop_faults=[ss.STOP_RESPONSE_TIMEOUT], armed=False))
    assert w.step(.05) is None and not w.latched
    assert 'stop_fault_unarmed' in w.status(.05)['operator_alarms']


def test_y1_handled_once_per_process_and_cleared_by_reset():
    w = wd()
    w.heartbeat(0., node_hb(1, stop_faults=[ss.RELEASE_RESPONSE_TIMEOUT]))
    assert w.step(.05) is True
    w.reset(.1)
    w.heartbeat(.1, node_hb(2, stop_faults=[ss.RELEASE_RESPONSE_TIMEOUT]))
    assert w.step(.15) is not True and not w.latched               # same (pid, fault): not again
    w.heartbeat(.2, node_hb(1, pid=12, stop_faults=[ss.RELEASE_RESPONSE_TIMEOUT]))
    w.step(.25)
    assert w.latched                                                # a new process reports it again


def test_y1_off_keeps_the_earlier_behaviour():
    w = wd(y1=False, arming=False)
    w.heartbeat(0., node_hb(1, stop_faults=[ss.RELEASE_RESPONSE_TIMEOUT], mode=hb.MONITORING))
    assert w.step(.05) is None and not w.latched


def test_y1_ignores_non_stop_path_faults():
    w = wd()
    w.heartbeat(0., node_hb(1, stop_faults=['supervisor_lost', 'context_lost_route']))
    assert w.step(.05) is None and not w.latched


def test_arming_required_heartbeat_loss_unarmed_is_no_stop_armed_is_a_stop():
    w = wd()
    w.heartbeat(0., node_hb(1, armed=False))
    assert w.step(.6) is None and not w.latched                     # lost while protective but unarmed
    w = wd()
    w.heartbeat(0., node_hb(1, armed=True))
    assert w.step(.6) is True and w.latched


def test_heartbeat_loss_while_armed_and_idle_is_an_operator_alarm():
    w = wd()
    w.heartbeat(0., node_hb(1, mode=hb.MONITORING, armed=True))
    assert w.step(.6) is None
    assert 'yield_node_lost' in w.status(.6)['operator_alarms']


def test_node_alarms_are_reported_by_the_supervisor():
    w = wd()
    w.heartbeat(0., node_hb(1, mode=hb.MONITORING, alarms=['context_lost_route']))
    w.step(.05)
    assert 'context_lost_route' in w.status(.05)['operator_alarms']


@pytest.mark.parametrize('speed', [3., None])        # speed > max, speed unknown
def test_supervisor_protective_stop_is_never_blocked_by_h2(speed):
    h = hs.H2Lock(.5)
    w = wd(h2=h)
    if speed is not None:
        h.observe(0., speed)
    w.heartbeat(0., node_hb(1, armed=True))
    assert w.step(.6) is True and w.latched                        # heartbeat lost: the stop goes out
    assert w.h2_protective and not w.h2_blocked and h.latched is not None
    assert hs.H2_SPEED_LOCK in w.status(.6)['operator_alarms']
    assert w.status(.6)['arch_c']['h2_protective_override']
    assert any('H2 ALARM' in text for _, text in w.events)


@pytest.mark.parametrize('speed', [3., None])
def test_supervisor_y1_stop_on_coordinator_fault_is_never_blocked_by_h2(speed):
    h = hs.H2Lock(.5)
    w = wd(h2=h)
    if speed is not None:
        h.observe(0., speed)
    w.heartbeat(0., node_hb(1, stop_faults=['stop_response_timeout'], armed=True, encounter=True))
    assert w.step(.05) is True and w.h2_protective
    assert hs.H2_SPEED_LOCK in w.status(.05)['operator_alarms']


@pytest.mark.parametrize('speed', [3., None])
def test_supervisor_release_is_blocked_by_h2(speed):
    h = hs.H2Lock(.5)
    w = wd(h2=h)
    h.observe(0., 0.)
    w.heartbeat(0., node_hb(1, armed=True))
    assert w.step(.6) is True                                      # stationary: stop placed, no alarm
    assert not w.h2_protective and h.latched is None
    w._step = lambda now: False                                    # the watchdog now wants its stop released
    if speed is not None:
        h.observe(.7, speed)
    assert w.step(1.5) is None and w.h2_blocked and h.latched is not None
    assert any('release not sent' in text for _, text in w.events)


def test_supervisor_h2_stationary_stop_raises_no_alarm():
    h = hs.H2Lock(.5)
    w = wd(h2=h)
    h.observe(0., 0.)
    w.heartbeat(0., node_hb(1, armed=True))
    assert w.step(.6) is True and not w.h2_protective and h.latched is None


class _FakeLog:
    def __init__(self):
        self.lines = []

    def error(self, text):
        self.lines.append(text)

    info = warning = warn = error


class _FakeCoord(ArchCNodeMixin):
    def __init__(self, speed, encounter_armed, armed=True):
        self.arming = hs.Arming(300.)
        if armed:
            self.arming.arm(time.monotonic())
        self.h2 = hs.H2Lock(.5)
        if speed is not None:
            self.h2.observe(time.monotonic(), speed)
        self.encounter_armed = encounter_armed
        self.log = _FakeLog()

    def get_logger(self):
        return self.log


@pytest.mark.parametrize('speed', [3., None])
def test_coordinator_new_stop_blocked_by_h2_and_alarm_raised(speed):
    c = _FakeCoord(speed, encounter_armed=False)
    assert 'H2 lock' in c.arch_c_dispatch_block(True)
    assert not c.encounter_armed and c.h2.latched is not None


@pytest.mark.parametrize('speed', [3., None])
def test_coordinator_reasserting_an_active_stop_is_never_blocked_by_h2(speed):
    for armed in (True, False):                     # also after the arming window closed
        c = _FakeCoord(speed, encounter_armed=True, armed=armed)
        assert c.arch_c_dispatch_block(True) == ''
        assert c.h2.latched is not None and any('H2 ALARM' in line for line in c.log.lines)


@pytest.mark.parametrize('speed', [3., None])
def test_coordinator_release_blocked_by_h2_with_an_active_stop(speed):
    c = _FakeCoord(speed, encounter_armed=True)
    assert 'H2 lock' in c.arch_c_dispatch_block(False)


def test_coordinator_stationary_dispatch_unaffected_by_h2():
    c = _FakeCoord(0., encounter_armed=False)
    assert c.arch_c_dispatch_block(True) == '' and c.encounter_armed and c.h2.latched is None
    assert c.arch_c_dispatch_block(False) == ''


# ================================================================ DBW interlock (decision 2026-12-19)
def _dbw_ok(il, now, **override):
    """Feed all three reports (disabled, fault-free) at ``now``; ``override``: key -> dict of message fields."""
    for key, (_, faults) in hs.DBW_REPORTS.items():
        fields = dict(enabled=False, **{f: False for f in faults})
        fields.update(override.get(key, {}))
        il.observe(key, NS(**fields), now)


class _DbwCoord(ArchCNodeMixin):
    """The coordinator's arming/dispatch logic with the DBW interlock (no H2 lock, no Y6)."""

    def __init__(self, encounter_armed=False, armed=True):
        self.arming = hs.Arming(300.)
        self.h2 = None
        self.context_alarm = None
        self.dbw = hs.DbwInterlock(.5)
        _dbw_ok(self.dbw, time.monotonic())
        self.encounter_armed = encounter_armed
        self.log = _FakeLog()
        self.adapter = NS(released=False, outcome_unknown=False, dispatch_blocked=None)
        self.actions_inhibited = False
        self.faults = []
        self.p = {'watchdog.enabled': False}
        if armed:
            assert self.arming.arm(time.monotonic(), self.arm_refusal(time.monotonic()))[0]

    def get_logger(self):
        return self.log


def _arm(c):
    resp = NS(success=None, message='')
    c.on_arm(None, resp)
    return resp


def test_dbw_interlock_verified_disabled_allows_arming_and_new_stops():
    c = _DbwCoord(armed=False)
    assert c.dbw.verdict(time.monotonic()) == hs.DBW_DISABLED and c.arm_refusal(time.monotonic()) == ''
    assert _arm(c).success is True
    assert c.arch_c_dispatch_block(True) == '' and c.encounter_armed and c.dbw.latched is None


@pytest.mark.parametrize('key', list(hs.DBW_REPORTS))
def test_dbw_arm_refused_when_any_report_is_enabled(key):
    c = _DbwCoord(armed=False)
    _dbw_ok(c.dbw, time.monotonic(), **{key: dict(enabled=True)})
    r = _arm(c)
    assert r.success is False and f'{key} ENABLED' in r.message and 'DBW not verified disabled' in r.message
    assert c.arming.status(time.monotonic())['last_refusal'].endswith(f'{key} ENABLED')
    assert c.dbw.latched is None                    # a refused arm query never latches the alarm


@pytest.mark.parametrize('key,flag', [(k, f) for k, (_, fs) in hs.DBW_REPORTS.items() for f in fs])
def test_dbw_arm_refused_on_any_dbw_fault_flag(key, flag):
    c = _DbwCoord(armed=False)
    _dbw_ok(c.dbw, time.monotonic(), **{key: {flag: True}})
    r = _arm(c)
    assert r.success is False and f'{key} fault {flag}' in r.message
    assert c.dbw.verdict(time.monotonic()) == hs.DBW_ENABLED


@pytest.mark.parametrize('key', list(hs.DBW_REPORTS))
def test_dbw_arm_refused_when_a_report_is_missing(key):
    il = hs.DbwInterlock(.5)
    for k, (_, faults) in hs.DBW_REPORTS.items():
        if k != key:
            il.observe(k, NS(enabled=False, **{f: False for f in faults}), 10.)
    assert il.block(10., latch=False) == f'{key} report missing' and il.verdict(10.) == hs.DBW_UNKNOWN


@pytest.mark.parametrize('key', list(hs.DBW_REPORTS))
def test_dbw_arm_refused_when_a_report_is_stale(key):
    il = hs.DbwInterlock(.5)
    _dbw_ok(il, 10.)
    _dbw_ok(il, 10.6, **{})                         # all fresh again at 10.6 ...
    il.reports[key]['t'] = 10.                      # ... except this one: 0.6 s old > 0.5
    why = il.block(10.6, latch=False)
    assert why.startswith(f'{key} report 0.60 s old > dbw_report_max_age_s 0.5') and il.verdict(10.6) == hs.DBW_UNKNOWN
    il.reports[key]['t'] = 10.1                     # exactly 0.5 s old: still fresh
    assert il.block(10.6, latch=False) == ''


def test_dbw_without_raptor_messages_never_verifies():
    il = hs.DbwInterlock(.5, available=False)
    _dbw_ok(il, 0.)
    assert il.block(0., latch=False) == 'raptor_dbw_msgs not installed'


@pytest.mark.parametrize('bad', [0., -1., math.nan, math.inf, True])
def test_dbw_max_age_must_be_positive_and_finite(bad):
    with pytest.raises(ValueError):
        hs.DbwInterlock(bad)


@pytest.mark.parametrize('change', [dict(enabled=True), dict(fault_steering_system=True), 'stale'])
def test_dbw_mid_session_no_new_stop_or_release_alarm_and_still_armed(change):
    c = _DbwCoord()
    now = time.monotonic()
    if change == 'stale':
        for r in c.dbw.reports.values():
            r['t'] = now - 1.
    else:
        _dbw_ok(c.dbw, now, steering=change)
    c.arch_c_tick(now)                              # alarm latches while armed
    assert c.dbw.latched is not None and hs.DBW_NOT_DISABLED in c.arch_c_alarms()
    assert any('ALARM dbw_not_disabled' in line and 'A11' in line for line in c.log.lines)
    assert 'DBW interlock' in c.arch_c_dispatch_block(True)          # no new test-initiated stop
    assert not c.encounter_armed
    assert 'DBW interlock' in c.arch_c_dispatch_block(False)         # no release either
    assert c.arming.armed(time.monotonic())                         # NO automatic disarm
    status = c.dbw.status(time.monotonic())
    assert status['verdict'] in (hs.DBW_ENABLED, hs.DBW_UNKNOWN) and status['blocking']


@pytest.mark.parametrize('armed', [True, False])
def test_dbw_protective_stop_is_never_blocked_and_raises_the_alarm(armed):
    c = _DbwCoord(encounter_armed=True, armed=armed)  # our stop already placed (also after the window closed)
    _dbw_ok(c.dbw, time.monotonic(), brake=dict(enabled=True))
    assert c.arch_c_dispatch_block(True) == ''        # re-sending our own existing stop: sent
    assert c.dbw.latched is not None and 'protective stop sent while brake ENABLED' in c.dbw.latched['detail']
    assert any('DBW ALARM: protective stop sent' in line for line in c.log.lines)
    assert c.encounter_armed                          # nothing removed, nothing disarmed


def test_dbw_interlock_never_removes_a_stop_or_disarms():
    """Structural: the interlock is pure (no ROS, no arming, no adapter) and only answers questions."""
    import ast
    import inspect
    import textwrap
    tree = ast.parse(textwrap.dedent(inspect.getsource(hs.DbwInterlock)))
    names = {n.id for n in ast.walk(tree) if isinstance(n, ast.Name)} | \
        {n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute)}
    for forbidden in ('disarm', 'release', 'set_stop', 'adapter', 'arming', 'publish', 'call', 'call_async'):
        assert forbidden not in names, forbidden


def test_dbw_supervisor_is_unaffected():
    """The supervisor's stops do not read the DBW interlock at all (protective stops never blocked)."""
    src = open(os.path.join(PACKAGE, 'cuip_v2x_emergency_yield', 'yield_supervisor.py')).read()
    assert 'DbwInterlock' not in src and 'dbw' not in src.lower().replace('dbw_interlock.', '')


def test_dbw_alarm_acknowledged_only_after_the_dbw_is_disabled_again():
    c = _DbwCoord()
    now = time.monotonic()
    _dbw_ok(c.dbw, now, accelerator_pedal=dict(enabled=True))
    c.arch_c_tick(now)
    resp = NS(success=None, message='')
    c.on_acknowledge_alarms(None, resp)
    assert resp.success is False and 'DBW not verified disabled' in resp.message
    _dbw_ok(c.dbw, time.monotonic())                 # B pressed: all three disabled again
    c.on_acknowledge_alarms(None, resp)
    assert resp.success is True and 'DBW alarm cleared' in resp.message and c.arch_c_alarms() == []


def test_refused_then_accepted_arm_and_ack_do_not_crash_the_real_rclpy_logger():
    """Bench finding 2026-12-19 (h2_bench H2-9): one call site logging first ERROR (refused arm) then WARN
    (accepted arm) raised 'Logger severity cannot be changed between calls' and killed the coordinator."""
    from rclpy.logging import get_logger
    c = _DbwCoord(armed=False)
    logger = get_logger('test_arch_c_severity_%d' % os.getpid())
    c.get_logger = lambda: logger
    _dbw_ok(c.dbw, time.monotonic(), brake=dict(enabled=True))
    assert _arm(c).success is False
    _dbw_ok(c.dbw, time.monotonic())
    assert _arm(c).success is True                   # raised ValueError before the fix
    assert _arm(c).success is True
    c2 = _DbwCoord()
    c2.get_logger = lambda: logger
    _dbw_ok(c2.dbw, time.monotonic(), brake=dict(enabled=True))
    c2.arch_c_tick(time.monotonic())
    resp = NS(success=None, message='')
    c2.on_acknowledge_alarms(None, resp)
    assert resp.success is False
    _dbw_ok(c2.dbw, time.monotonic())
    c2.on_acknowledge_alarms(None, resp)            # raised ValueError before the fix
    assert resp.success is True


@pytest.mark.parametrize('state', ['unknown', 'enabled', 'disabled'])
def test_prepare_reset_refused_while_the_dbw_is_not_verified_disabled(state):
    """R1 removes a stop: the coordinator refuses prepare_reset while the DBW is unknown or enabled."""
    from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
    c = _DbwCoord(encounter_armed=True)
    now = time.monotonic()
    if state == 'unknown':                           # Raptor node down: no reports arrive any more
        for r in c.dbw.reports.values():
            r['t'] = now - 5.
    elif state == 'enabled':
        _dbw_ok(c.dbw, now, brake=dict(enabled=True))
    c.adapter = NS(future=None, outcome_unknown=False, faults=set())
    c.native = None
    resp = EmergencyYieldNode.prepare_reset(c, None, NS(success=None, message=''))
    assert c.actions_inhibited is True
    if state == 'disabled':
        assert resp.success is True and 'own source may now be released' in resp.message
    else:
        assert resp.success is False and 'release refused: DBW not verified disabled' in resp.message


def test_station_reset_refused_unless_it_sees_the_dbw_disabled():
    """Second layer: R1 is refused by the station itself (covers a coordinator that is down)."""
    from cuip_v2x_emergency_yield.hil_test_station import DbwMonitor, Injector, Station
    calls = []
    fake = NS(dbw=DbwMonitor(), injector=Injector(), run_reset=lambda: calls.append('reset'),
              inject_stop=lambda why: None, state=NS(requested_sources=[]))
    r = Station.command(fake, 'reset --confirm-scene-clear')           # no reports at all
    assert r['ok'] is False and 'reset refused: DBW not verified disabled' in r['message'] and calls == []
    now = time.monotonic()
    for key, (_, faults) in hs.DBW_REPORTS.items():
        fake.dbw.update(key, NS(enabled=key == 'steering', **{f: False for f in faults}), now)
    assert Station.command(fake, 'reset --confirm-scene-clear')['ok'] is False and calls == []
    for key, (_, faults) in hs.DBW_REPORTS.items():
        fake.dbw.update(key, NS(enabled=False, **{f: False for f in faults}), time.monotonic())
    assert Station.command(fake, 'reset --confirm-scene-clear')['ok'] is True and calls == ['reset']


def test_dbw_interlock_default_off_and_only_the_vehicle_profile_enables_it():
    assert hs.DEFAULTS['dbw_interlock.enabled'] is False and hs.DEFAULTS[hs.DBW_REPORT_MAX_AGE_S] == .5
    params, flat = profile_params()
    assert params['dbw_interlock'] == dict(enabled=True, namespace='/raptor_dbw_interface')
    assert params['dbw_report_max_age_s'] == .5
    for name in os.listdir(os.path.join(PACKAGE, 'config')):
        if name not in ARCH_C_YAMLS and name.endswith('.yaml'):
            assert 'dbw_interlock' not in open(os.path.join(PACKAGE, 'config', name)).read(), name


def test_compact_status_carries_the_dbw_verdict_and_the_arm_refusal():
    full = full_status()
    il = hs.DbwInterlock(.5)
    full['hil_safety']['dbw'] = il.status(0.)
    full['hil_safety']['arming']['last_refusal'] = 'DBW not verified disabled: ' + il.block(0., latch=False)
    c = json.loads(split.encode_compact(full))
    assert c['hil_safety']['dbw']['verdict'] == hs.DBW_UNKNOWN
    assert 'brake report missing' in c['hil_safety']['dbw']['blocking']
    assert c['hil_safety']['arming']['last_refusal'].startswith('DBW not verified disabled')
    assert len(split.encode_compact(full).encode()) <= split.COMPACT_MAX_BYTES


def test_coordinator_dbw_subscriptions_only_and_live_reports():
    """Live (domain 128): the coordinator's interlock subscribes to the three reports, publishes nothing there,
    refuses while a report is enabled and verifies once all three are disabled."""
    raptor = pytest.importorskip('raptor_dbw_msgs.msg')
    import rclpy
    from rclpy.node import Node
    ns = '/test_coord_dbw_%d' % os.getpid()

    class Live(ArchCNodeMixin, Node):
        def __init__(self):
            Node.__init__(self, 'coord_dbw_%d' % os.getpid())
            self.setup_dbw_interlock(ns, .5)

    rclpy.init()
    try:
        node = Live()
        fake = rclpy.create_node('fake_raptor_c_%d' % os.getpid())
        pubs = {k: fake.create_publisher(getattr(raptor, n), f'{ns}/{k}_report', 20)
                for k, (n, _) in hs.DBW_REPORTS.items()}

        def spin_until(pred, steering_enabled):
            end = time.monotonic() + 5.
            while time.monotonic() < end and not pred():
                for k, p in pubs.items():
                    m = p.msg_type()
                    m.enabled = steering_enabled and k == 'steering'
                    p.publish(m)
                for n in (node, fake):
                    rclpy.spin_once(n, timeout_sec=.02)
            return pred()
        assert spin_until(lambda: node.dbw.block(time.monotonic(), latch=False) == 'steering ENABLED', True)
        assert spin_until(lambda: node.dbw.block(time.monotonic(), latch=False) == '', False)
        own = [t for t, _ in node.get_publisher_names_and_types_by_node(node.get_name(), '/')]
        assert not [t for t in own if t.startswith(ns)]
        subs = {t for t, _ in node.get_subscriber_names_and_types_by_node(node.get_name(), '/')}
        assert {f'{ns}/{k}_report' for k in hs.DBW_REPORTS} <= subs
        fake.destroy_node()
        node.destroy_node()
    finally:
        rclpy.shutdown()


# ================================================================ heartbeat fields
def test_heartbeat_arch_c_fields_round_trip_and_are_optional():
    d = hb.decode(node_hb(3, stop_faults=['stop_response_timeout'], alarms=['h2_speed_lock'], encounter=True))
    assert d['stop_faults'] == ['stop_response_timeout'] and d['alarms'] == ['h2_speed_lock']
    assert d['armed'] and d['encounter_armed'] and d['arming_reported']
    plain = hb.decode(hb.encode(1, hb.IDLE, own_stop=False, watchdog_stop_adopted=False))
    assert plain['stop_faults'] == [] and not plain['armed'] and not plain['arming_reported']
    junk = json.loads(node_hb(4))
    junk.update(stop_faults='x', armed='yes')
    d = hb.decode(json.dumps(junk))
    assert d['stop_faults'] == [] and d['armed'] is False


# ================================================================ dispatch gate in the adapter
@pytest.fixture
def adapter(monkeypatch):
    clock = [100.]
    monkeypatch.setattr('cuip_v2x_emergency_yield.autoware_adapter.time.monotonic', lambda: clock[0])
    client = Client()
    a = AutowareAdapter(NS(create_client=lambda *args: client), '/fixture/set_stop', 'ours')
    a.clock, a.client = clock, client
    a.observe(IsStopped())
    return a


def test_dispatch_gate_blocks_before_anything_is_sent(adapter):
    adapter.dispatch_gate = lambda stop: 'not armed (operator arming window closed)'
    adapter.request(True)
    assert adapter.client.requests == [] and 'not armed' in adapter.ack_status()['dispatch_blocked']
    adapter.dispatch_gate = lambda stop: ''
    adapter.clock[0] += 1.
    adapter.request(True)
    assert len(adapter.client.requests) == 1 and adapter.client.requests[0].stop is True


def test_no_dispatch_gate_is_the_earlier_behaviour(adapter):
    adapter.request(True)
    assert len(adapter.client.requests) == 1


# ================================================================ profile
def profile_params():
    with open(os.path.join(PACKAGE, 'config', 'vehicle_hil_stop_only.yaml')) as f:
        params = yaml.safe_load(f)['/**']['ros__parameters']
    flat = dict(params)
    for group in ('watchdog', 'arming', 'h2', 'context_alarm', 'native_pull_over', 'pull_over', 'move_over',
                  'multilane', 'oncoming', 'pullover', 'status', 'dbw_interlock'):
        for k, v in (params.get(group) or {}).items():
            flat[f'{group}.{k}'] = v
    # The supervisor's own declared default (yield_supervisor.py; not a profile key).
    flat.setdefault('watchdog.stop_service', '/control/vehicle_cmd_gate/set_stop')
    return params, flat


def test_profile_file_is_new_and_marked_for_review():
    text = open(os.path.join(PACKAGE, 'config', 'vehicle_hil_stop_only.yaml')).read()
    assert 'REQUIRES VEHICLE TEAM REVIEW — not deployable until approved' in text
    assert 'OUT OF SCOPE' in text and 'not preclude' in text
    # The signed profile states no current approval value (the approval lives in its own file).
    assert 'VEHICLE_HIL_APPROVED' not in text and 'vehicle_hil_approval.py' in text


def test_profile_passes_its_invariants_on_an_isolated_bench_only():
    params, flat = profile_params()
    assert flat['deployment_profile'] == dep.VEHICLE_HIL_PROFILE
    assert dep.deployment_profile_refusal(flat, ISOLATED) == ''
    assert dep.vehicle_hil_refusal(flat, ISOLATED) == ''
    assert dep.supervisor_vehicle_hil_refusal(flat, ISOLATED) == ''
    for env in ({}, {'ROS_LOCALHOST_ONLY': '1', 'ROS_DOMAIN_ID': '5'},
                dict(ISOLATED, CYCLONEDDS_URI='file:///vehicle.xml')):
        assert dep.vehicle_hil_refusal(flat, env) != ''
    assert dep.vehicle_hil_domain_refusal(5) and dep.vehicle_hil_domain_refusal(None)
    assert dep.vehicle_hil_domain_refusal(150) == ''


def test_profile_inputs_are_only_the_hil_topics_and_reserved_station():
    params, flat = profile_params()
    assert params['srm_topic'].startswith('/v2x_hil/') and params['bsm_topic'].startswith('/v2x_hil/')
    assert params['station_id'] == dep.HIL_STATION_ID and params['monitored_station_ids'] == [dep.HIL_STATION_ID]
    for key, value in (('srm_topic', '/v2x/srm'), ('bsm_topic', '/v2x/bsm'), ('monitored_station_ids', [1, 2]),
                       ('station_id', 5)):
        assert key in dep.vehicle_hil_refusal(dict(flat, **{key: value}), ISOLATED)


@pytest.mark.parametrize('key,value,expect', [
    ('arming.enabled', False, 'arming.enabled'),
    ('arming.window_s', 0., 'arming.window_s'),
    ('arming.window_s', 901., 'arming.window_s'),
    ('h2.max_speed_mps', 0., 'h2.max_speed_mps'),
    ('h2.max_speed_mps', .6, 'h2.max_speed_mps'),
    ('watchdog.alarm_on_stop_faults', False, 'Y1'),
    ('watchdog.supervisor_heartbeat_window_s', .6, 'Y2'),
    ('watchdog.supervisor_heartbeat_window_s', .05, 'Y2'),          # not above the period
    ('watchdog.supervisor_heartbeat_period_s', 0., 'Y2'),
    ('context_alarm.enabled', False, 'Y6'),
    ('watchdog.enabled', False, 'watchdog.enabled'),
    ('request_source', 'other', 'request_source'),
    ('stop_service', '/other/set_stop', 'stop_service'),
    ('pull_over.enabled', True, ''),
    ('native_pull_over.enabled', True, ''),
    ('dbw_interlock.enabled', False, 'dbw_interlock.enabled'),
    ('dbw_report_max_age_s', 0., 'dbw_report_max_age_s'),
    ('dbw_report_max_age_s', 1.5, 'dbw_report_max_age_s'),
    ('dbw_interlock.namespace', '', 'dbw_interlock.namespace'),
])
def test_profile_refuses_weakened_settings(key, value, expect):
    _, flat = profile_params()
    text = dep.deployment_profile_refusal(dict(flat, **{key: value}), ISOLATED)
    assert text and expect in text


def test_bench_h2_override_only_on_an_isolated_bench():
    _, flat = profile_params()
    bench = dict(flat, **{'h2.max_speed_mps': 12., 'h2.bench_override': True})
    assert dep.vehicle_hil_refusal(bench, ISOLATED) == ''
    assert dep.supervisor_vehicle_hil_refusal(bench, ISOLATED) == ''
    assert 'h2.max_speed_mps' in dep.vehicle_hil_refusal(dict(bench, **{'h2.bench_override': False}), ISOLATED)


def test_authority_is_set_stop_only():
    granted = aa.PROFILE_INTERFACES[dep.VEHICLE_HIL_PROFILE]
    assert granted == frozenset((aa.STOP,))
    a = aa.ActionAuthority(dep.VEHICLE_HIL_PROFILE, True)
    for other in (aa.VELOCITY_LIMIT, aa.ROUTE, aa.LATERAL, aa.LANE_CHANGE):
        assert not a.permits(other)


def test_existing_profiles_are_unchanged():
    import subprocess
    out = subprocess.run(['git', 'diff', '--name-only', '--diff-filter=MDR', '7bccd21', '--', 'config/', 'launch/'], cwd=PACKAGE,
                         capture_output=True, text=True)
    if out.returncode != 0:
        pytest.skip('not a git checkout')
    changed = [p for p in out.stdout.split() if p]
    assert changed == [], changed


def test_launch_refuses_without_authorization_and_flattens_the_groups():
    import importlib.util
    spec = importlib.util.spec_from_file_location('vlaunch', os.path.join(PACKAGE, 'launch',
                                                                         'vehicle_hil_stop_only.launch.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    params, _ = profile_params()
    assert 'authorize_hil' in mod.refusal('', ISOLATED, params)
    assert 'authorize_hil' in mod.refusal('hil_stop_only', ISOLATED, params)
    assert mod.refusal(mod.PROFILE, ISOLATED, params) == ''
    assert mod.refusal(mod.PROFILE, {}, params) != ''
    weak = dict(params, h2=dict(params['h2'], max_speed_mps=2.))
    assert 'h2.max_speed_mps' in mod.refusal(mod.PROFILE, ISOLATED, weak)


# ================================================================ station (injector + operator)
def test_injector_only_inside_a_test_and_bounded():
    from cuip_v2x_emergency_yield.hil_test_station import MAX_TEST_S, Injector
    i = Injector()
    assert i.step(0.) is None and i.status(0.) == dict(active=False)
    i.start(0., 35.0, -85.3, 90., 10., 5.)
    with pytest.raises(ValueError):
        i.start(0., 35.0, -85.3, 90., 10.)                     # one test at a time
    lat, lon, speed, heading, count = i.step(1.)
    assert lat == pytest.approx(35.0) and lon > -85.3 and count == 1
    assert i.step(5.) == 'expired' and i.test is None
    for bad in ((91., 0., 0., 1.), (0., 0., 0., -1.), (0., 0., 0., math.nan)):
        with pytest.raises(ValueError):
            i.start(0., *bad)
    with pytest.raises(ValueError):
        i.start(0., 0., 0., 0., 1., MAX_TEST_S+1)


def test_injector_dead_reckoning_distance():
    from cuip_v2x_emergency_yield.hil_test_station import advance
    lat, lon = advance(35.0, -85.3, 0., 111.2)
    assert lat-35.0 == pytest.approx(.001, rel=.01) and lon == pytest.approx(-85.3)


def test_station_bsm_is_the_reserved_emergency_station():
    from cuip_v2x_emergency_yield.hil_test_station import BSM_TOPIC, bsm_json
    assert BSM_TOPIC == '/v2x_hil/observations/bsm'
    d = json.loads(bsm_json(130, 35.0, -85.3, 10., 90., 1000.5))
    core = d['value'][1]['coreData']
    assert core['id'] == 'F0000001' and core['msgCnt'] == 2 and core['speed'] == 500 and core['heading'] == 7200
    va = d['value'][1]['partII'][0]['partII-Value'][1]['vehicleAlerts']
    assert va['responseType'] == 'emergency' and va['sirenUse'] == 'inUse'


def test_station_status_stream_is_read_only(tmp_path):
    import socket
    from cuip_v2x_emergency_yield.hil_test_station import StatusStream
    path = str(tmp_path/'s.sock')
    s = StatusStream(path)
    c = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    c.connect(path)
    s.broadcast(dict(a=1))
    c.settimeout(2.)
    assert json.loads(c.recv(100).decode().splitlines()[0]) == dict(a=1)
    try:
        c.sendall(b'arm\n')                                      # ignored: the server shut down its read side
    except OSError:
        pass
    s.broadcast(dict(a=2))
    assert b'"a": 2' in c.recv(100)
    assert oct(os.stat(path).st_mode & 0o777) == '0o600'
    c.close()
    s.close()
    assert not os.path.exists(path)


# ---------------------------------------------------------------- DBW monitor (XM1_DBW_FINDINGS.md §4)
def _rep(**kw):
    return NS(**kw)


def test_dbw_monitor_disabled_only_with_all_three_fresh_disabled_and_fault_free():
    from cuip_v2x_emergency_yield.hil_test_station import DBW_DISABLED, DBW_ENABLED, DBW_UNKNOWN, DbwMonitor
    m = DbwMonitor()
    s = m.summary(0.)
    assert s['verdict'] == DBW_UNKNOWN and not s['disabled'] and len(s['alarms']) == 3   # no report = unknown
    m.update('brake', _rep(enabled=False, fault_brake_system=False), 0.)
    m.update('accelerator_pedal', _rep(enabled=False, fault_accel_pedal_system=False, fault_ch1=False, fault_ch2=False), 0.)
    assert m.summary(0.1)['verdict'] == DBW_UNKNOWN                                   # steering missing
    m.update('steering', _rep(enabled=False, fault_steering_system=False), 0.)
    s = m.summary(0.5)
    assert s['verdict'] == DBW_DISABLED and s['disabled'] and s['alarms'] == [] and s['seen_this_session'] == []
    assert m.topic('brake') == '/raptor_dbw_interface/brake_report'
    s = m.summary(1.6)                                                                # all stale
    assert s['verdict'] == DBW_UNKNOWN and all('stale' in a for a in s['alarms'])
    m.update('steering', _rep(enabled=True, fault_steering_system=False), 2.)
    s = m.summary(2.)
    assert s['verdict'] == DBW_ENABLED and 'steering: ENABLED' in s['alarms']


def test_dbw_monitor_faults_abort_and_are_latched_for_the_session():
    from cuip_v2x_emergency_yield.hil_test_station import DBW_DISABLED, DBW_ENABLED, DbwMonitor
    m = DbwMonitor('/ns/')
    ok = dict(brake=dict(fault_brake_system=False), steering=dict(fault_steering_system=False),
              accelerator_pedal=dict(fault_accel_pedal_system=False, fault_ch1=False, fault_ch2=False))
    for k, f in ok.items():
        m.update(k, _rep(enabled=False, **f), 0.)
    m.update('accelerator_pedal', _rep(enabled=False, fault_accel_pedal_system=False, fault_ch1=True, fault_ch2=False), 0., wall=5.)
    s = m.summary(0.)
    assert s['verdict'] == DBW_ENABLED and s['reports']['accelerator_pedal']['faults'] == ['fault_ch1']
    assert m.topic('steering') == '/ns/steering_report'
    m.update('accelerator_pedal', _rep(enabled=False, **ok['accelerator_pedal']), 0.)
    s = m.summary(0.)
    assert s['verdict'] == DBW_DISABLED                                               # live state recovers ...
    assert s['seen_this_session'] == [dict(t=5., report='accelerator_pedal', kind='fault')]   # ... the record stays


def test_dbw_fields_exist_in_the_installed_raptor_messages():
    raptor = pytest.importorskip('raptor_dbw_msgs.msg')
    from cuip_v2x_emergency_yield.hil_test_station import DBW_REPORTS, dbw_message_types
    for key, (name, faults) in DBW_REPORTS.items():
        fields = getattr(raptor, name).get_fields_and_field_types()
        assert fields.get('enabled') == 'boolean', key
        assert all(fields.get(f) == 'boolean' for f in faults), key
    assert set(dbw_message_types()) == set(DBW_REPORTS)


def test_station_dbw_monitor_subscribes_only_and_reads_the_reports():
    raptor = pytest.importorskip('raptor_dbw_msgs.msg')
    import rclpy
    from cuip_v2x_emergency_yield.hil_test_station import DBW_DISABLED, DBW_ENABLED, Station
    ns = '/test_dbw_%d' % os.getpid()
    rclpy.init()
    try:
        station = Station(ns)
        fake = rclpy.create_node('fake_raptor_%d' % os.getpid())
        pubs = {k: fake.create_publisher(getattr(raptor, n), f'{ns}/{k}_report', 20)
                for k, n in (('brake', 'BrakeReport'), ('accelerator_pedal', 'AcceleratorPedalReport'),
                             ('steering', 'SteeringReport'))}

        def spin_until(pred, enabled):
            end = time.monotonic()+5.
            while time.monotonic() < end and not pred():
                for k, p in pubs.items():
                    msg = p.msg_type()
                    msg.enabled = enabled and k == 'brake'
                    p.publish(msg)
                for n in (station, fake):
                    rclpy.spin_once(n, timeout_sec=.02)
            return pred()
        assert spin_until(lambda: station.summary()['dbw']['verdict'] == DBW_DISABLED, False)
        assert spin_until(lambda: station.summary()['dbw']['verdict'] == DBW_ENABLED, True)
        assert 'brake: ENABLED' in station.summary()['dbw']['alarms']
        own = [t for t, _ in station.get_publisher_names_and_types_by_node(station.get_name(), '/')]
        assert not [t for t in own if t.startswith(ns)]                               # subscribe only
        subs = [t for t, _ in station.get_subscriber_names_and_types_by_node(station.get_name(), '/')]
        assert {f'{ns}/{k}_report' for k in pubs} <= set(subs)
        fake.destroy_node()
        station.destroy_node()
    finally:
        rclpy.shutdown()


def test_station_dbw_monitor_without_raptor_messages_is_unknown(monkeypatch):
    import builtins
    from cuip_v2x_emergency_yield import hil_test_station as st
    real = builtins.__import__

    def no_raptor(name, *a, **kw):
        if name.startswith('raptor_dbw_msgs'):
            raise ImportError(name)
        return real(name, *a, **kw)
    monkeypatch.setattr(builtins, '__import__', no_raptor)
    assert st.dbw_message_types() is None
    s = st.DbwMonitor(available=False).summary(0.)
    assert s['verdict'] == st.DBW_UNKNOWN and s['msgs_available'] is False


def test_station_refuses_outside_isolation(monkeypatch):
    from cuip_v2x_emergency_yield import hil_test_station
    monkeypatch.delenv('ROS_LOCALHOST_ONLY', raising=False)
    with pytest.raises(SystemExit):
        hil_test_station.main([])


def test_new_files_installed_and_registered():
    cm = open(os.path.join(PACKAGE, 'CMakeLists.txt')).read()
    assert 'scripts/hil_test_station' in cm and 'test/test_arch_c.py' in cm


def test_supervisor_refuses_a_different_stop_service_or_source():
    _, flat = profile_params()
    for key, value in (('watchdog.stop_service', '/other/set_stop'), ('watchdog.source', 'other'),
                       ('watchdog.alarm_on_stop_faults', False), ('arming.enabled', False)):
        assert dep.supervisor_vehicle_hil_refusal(dict(flat, **{key: value}), ISOLATED) != ''


def test_supervisor_heartbeat_keeps_its_period_despite_timer_jitter():
    import random
    rng = random.Random(1)
    t, last, sent = 0., -1., []
    while t < 60.:
        t += .05 + rng.uniform(-.004, .004)            # 0.05 s timer with jitter
        if hs.periodic_due(t, last, .1, .05):
            sent.append(t)
            last = t
    gaps = [b-a for a, b in zip(sent, sent[1:])]
    assert 9.5 <= len(sent)/60. <= 10.5               # ~10 Hz (the strict rule gave ~7.9 Hz)
    assert max(gaps) < .2                              # always inside the 0.2 s Y2 window


# ================================================================ status split (publishing only)
def full_status(faults=(), alarms=(), focus=4026531841, tau=6.2, tracks=3):
    """A full coordinator status shaped like the bench one (17.7 KB measured on 2026-12-19)."""
    track = lambda sid, t: dict(station=sid, cls='BEHIND_APPROACHING', tau_s=t, distance_m=90.04, trigger=True,
                                inputs=dict(sources={'bsm': dict(quality='ok', values=list(range(40)))}),
                                history=['x'*60]*6, flags=['measured']*4, time=dict(mode='source_validated'))
    ev = dict(focus_station=focus, trigger=True, track_count=tracks, latency_monitor=dict(p50=.01, p99=.05),
              ambiguous_clusters=[[1, 2]] if tracks > 2 else [],
              tracks=[track(focus, tau)] + [dict(cluster='ambiguous cluster (2 tracks)', stations=[1, 2],
                                                tracks=[track(1, None), track(2, None)])])
    return dict(state='STOPPING', reason='emergency vehicle requires a yield; requesting controlled stop',
                recommended_action='request_stop', executed_action='request_stop', deployment_profile='vehicle_hil_stop_only',
                faults=[dict(name=f, detail='d'*80) for f in faults], ambulance_has_passed=False,
                release_checks_ready=False, autonomous=True, route_ready=True, resume_ready=False,
                stop_acknowledgment=dict(request=dict(stop=True, request_source='cuip_v2x_emergency_yield'),
                                         response_state='success', response_latency_s=.002,
                                         ownership_state='confirmed', ownership_latency_s=.007,
                                         own_source_in_gate=True, other_sources=[], hold_confirmed=True,
                                         outcome_unknown=False, dispatch_blocked=None, late_responses=[],
                                         standstill=dict(speed_mps=0., confirmed_under_own_stop=True)),
                hil_safety=dict(profile_note='EXPERIMENTAL', arming=dict(armed=True, remaining_s=273.2, window_s=300.),
                                encounter_armed=True, h2=dict(max_speed_mps=.5, speed_mps=0., blocking=None, alarm=None),
                                context=dict(fresh=dict(localization=True, trajectory=True, route=True)),
                                alarms=list(alarms), dispatch_blocked=None, supervisor_heartbeat_fresh=True),
                srm_hold=dict(active=False, detail='y'*400), watchdog=dict(watchdog_stop_in_gate=False),
                ev_classifier=ev, shoulder_safety_checks=['z'*100]*40, timing=dict(ros_now_s=1797696524.554))


def test_full_status_fixture_is_bench_sized():
    assert len(json.dumps(full_status())) > 8000


def test_compact_status_is_small_and_carries_the_essentials():
    text = split.encode_compact(full_status())
    assert len(text.encode()) < split.COMPACT_MAX_BYTES - 150          # margin in the nominal case (~850 B)
    c = json.loads(text)
    assert c['schema'] == split.COMPACT_SCHEMA and 'truncated' not in c
    assert c['state'] == 'STOPPING' and c['recommended_action'] == 'request_stop'
    assert c['decision']['station'] == 4026531841 and c['decision']['tau_s'] == 6.2
    assert c['decision']['tracks'] == 3 and c['decision']['clusters'] == 1
    assert c['stop_acknowledgment']['ownership_state'] == 'confirmed'
    assert c['hil_safety']['arming']['armed'] is True and c['hil_safety']['encounter_armed'] is True
    assert c['hil_safety']['alarms'] == [] and c['hil_safety']['context']['stale'] == []
    assert c['release_blockers'] == ['no forward plan']
    for heavy in ('ev_classifier', 'shoulder_safety_checks', 'tracker', 'timing'):
        assert heavy not in c


def test_compact_status_keeps_the_full_status_key_names_for_existing_consumers():
    """bench_stack / station / harness read state, faults, stop_acknowledgment, hil_safety unchanged."""
    full = full_status(faults=['stop_response_timeout'])
    c = json.loads(split.encode_compact(full))
    for key in ('state', 'faults', 'stop_acknowledgment', 'ambulance_has_passed', 'release_checks_ready',
                'hil_safety', 'recommended_action', 'executed_action'):
        assert key in c and key in full
    assert c['faults'] == ['stop_response_timeout']
    assert c['stop_acknowledgment']['response_state'] == full['stop_acknowledgment']['response_state']


def test_compact_status_bounded_in_a_pathological_case():
    full = full_status(faults=['f%02d_' % i + 'x'*40 for i in range(20)], alarms=list(hs.OPERATOR_ALARMS))
    full['reason'] = 'r'*5000
    full['hil_safety']['dispatch_blocked'] = 'H2 lock: '+'u'*500
    full['stop_acknowledgment']['other_sources'] = ['s'*200]*10
    text = split.encode_compact(full)
    c = json.loads(text)
    assert len(text.encode()) <= split.COMPACT_MAX_BYTES and c.get('truncated')
    assert c['stop_acknowledgment']['ownership_state'] == 'confirmed'      # the essentials survive
    assert c['hil_safety']['alarms'] == list(hs.OPERATOR_ALARMS)


def test_release_blockers_are_derived_from_reported_fields_only():
    full = full_status(alarms=['h2_speed_lock'])
    full.update(autonomous=False, route_ready=False)
    full['hil_safety']['supervisor_heartbeat_fresh'] = False
    assert split.release_blockers(full) == ['not AUTONOMOUS', 'route not ready', 'no forward plan',
                                            'Y2 supervisor stale', 'alarms']


def test_deciding_track_falls_back_to_the_in_lane_fields_without_the_classifier():
    d = split.deciding_track(dict(station_id=7, tta_s=4.44, distance_m=55.55, inside_yield_radius=True))
    assert d['station'] == 7 and d['tau_s'] == 4.4 and d['cls'] is None and d['trigger'] is True


def test_detail_schedule_period_and_on_change():
    d = split.DetailSchedule(1.)
    assert d.due(0., 'a') and not d.due(.5, 'a') and d.due(1., 'a')
    assert d.due(1.1, 'b')                                               # changed: at once
    assert not d.due(1.2, 'b')
    with pytest.raises(ValueError):
        split.DetailSchedule(0.)


def test_detail_change_key_follows_state_faults_alarms_ownership_and_tracks():
    base = split.detail_change_key(full_status())
    assert split.detail_change_key(full_status()) == base
    assert split.detail_change_key(full_status(faults=['x'])) != base
    assert split.detail_change_key(full_status(alarms=['h2_speed_lock'])) != base
    assert split.detail_change_key(full_status(tracks=4)) != base


class _Pub:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg.data)


def _publisher_stub(compact, detail):
    from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
    stub = NS(status_compact=compact, status_pub=_Pub(), detail_pub=_Pub() if detail else None,
              detail_schedule=split.DetailSchedule(1.) if detail else None,
              p={'status.detail_topic': split.DETAIL_TOPIC})
    return stub, lambda status: EmergencyYieldNode.publish_status(stub, status)


def test_publish_status_default_is_the_full_status_unchanged():
    stub, publish = _publisher_stub(False, False)
    full = full_status()
    publish(full)
    assert json.loads(stub.status_pub.sent[0]) == full


def test_publish_status_compact_with_and_without_detail():
    stub, publish = _publisher_stub(True, False)
    publish(full_status())
    assert json.loads(stub.status_pub.sent[0])['schema'] == split.COMPACT_SCHEMA
    assert 'detail_topic' not in json.loads(stub.status_pub.sent[0])
    stub, publish = _publisher_stub(True, True)
    for _ in range(10):                                                  # one tick burst, unchanged: detail once
        publish(full_status())
    assert len(stub.status_pub.sent) == 10 and len(stub.detail_pub.sent) == 1
    assert json.loads(stub.detail_pub.sent[0]) == full_status()
    assert json.loads(stub.status_pub.sent[0])['detail_topic'] == split.DETAIL_TOPIC
    publish(full_status(faults=['stop_response_timeout']))               # change: detail at once
    assert len(stub.detail_pub.sent) == 2


def test_status_split_is_pure_and_used_only_for_publishing():
    import ast
    src = open(split.__file__).read()
    mods = {n.module or '' for n in ast.walk(ast.parse(src)) if isinstance(n, ast.ImportFrom)} | \
        {a.name for n in ast.walk(ast.parse(src)) if isinstance(n, ast.Import) for a in n.names}
    assert mods <= {'json', 'math'}, mods
    node = open(os.path.join(PACKAGE, 'cuip_v2x_emergency_yield', 'emergency_yield_node.py')).read()
    used = set(__import__('re').findall(r'status_split\.(\w+)', node))
    assert used - {'py'} == {'DEFAULTS', 'DetailSchedule', 'encode_compact', 'detail_change_key'}, used


def test_status_split_defaults_leave_every_other_profile_unchanged():
    assert split.DEFAULTS['status.compact'] is False
    for name in os.listdir(os.path.join(PACKAGE, 'config')):
        if name.endswith('.yaml') and name not in ARCH_C_YAMLS:
            with open(os.path.join(PACKAGE, 'config', name)) as f:
                assert 'status:' not in f.read().replace('_status:', ''), name


def test_profile_publishes_compact_status_without_detail():
    _, flat = profile_params()
    assert flat['status.compact'] is True and flat['status.detail_enabled'] is False
    assert dep.vehicle_hil_refusal(flat, ISOLATED) == ''
    assert 'status.compact' in dep.vehicle_hil_refusal(dict(flat, **{'status.compact': False}), ISOLATED)
    # The detailed status is a bench-only diagnostic (isolated domain).
    assert dep.vehicle_hil_refusal(dict(flat, **{'status.detail_enabled': True}), ISOLATED) == ''


# ================================================================ H2 integration mode (B-A option 1, 2026-12-19)
from cuip_v2x_emergency_yield.action_authority import reject_parameter_updates  # noqa: E402
from cuip_v2x_emergency_yield.yield_decision import Observation as YObs, YieldDecision  # noqa: E402

RESERVED = dep.HIL_STATION_ID


@pytest.mark.parametrize('enabled,armed,autonomous,station,expect', [
    (True, True, False, RESERVED, True),
    (False, True, False, RESERVED, False),        # flag off (every other profile)
    ('true', True, False, RESERVED, False),       # only a real boolean True enables it
    (True, False, False, RESERVED, False),        # not armed
    (True, True, False, 0x12345678, False),       # another station
    (True, True, False, None, False),             # no deciding station
    (True, True, True, RESERVED, False),          # AUTONOMOUS anyway: not needed, not reported as used
])
def test_hil_integration_trigger_needs_flag_arming_and_the_reserved_station(enabled, armed, autonomous, station, expect):
    assert hs.hil_integration_trigger(enabled, armed, autonomous, station, RESERVED) is expect


def yobs(**kw):
    v = dict(valid=True, sample_time=0., distance=50., longitudinal=-50., closing_speed=10., ambulance_speed=15.,
             tta=5., autonomous=False, route_ready=True, resume_ready=False, ego_speed=0.)
    v.update(kw)
    return YObs(**v)


def test_without_the_mode_a_non_autonomous_encounter_never_starts_as_before():
    p = YieldDecision()
    for t in (0., .6, 1.2):
        assert p.step(t, yobs(sample_time=t)) == 'none'
    assert not p.active and p.reason == 'autonomous control not active'


def test_with_the_mode_the_encounter_starts_but_never_releases_without_autonomous():
    p = YieldDecision()
    p.step(0., yobs(hil_integration=True))
    assert p.step(.6, yobs(sample_time=.6, hil_integration=True)) == 'request_stop' and p.active
    hold = dict(hold_observed=True, stop_accepted=True, hil_integration=False)
    p.step(.7, yobs(sample_time=.7, **hold))
    p.step(1.8, yobs(sample_time=1.8, **hold))
    actions = [p.step(t, yobs(sample_time=t, distance=200., longitudinal=200., tta=math.inf, **hold))
               for t in (2., 3., 4.1, 6., 9.)]
    assert 'release_stop' not in actions                   # resume_ready stays false without AUTONOMOUS


def test_release_checks_still_require_autonomous_in_the_node():
    src = open(os.path.join(PACKAGE, 'cuip_v2x_emergency_yield', 'emergency_yield_node.py')).read()
    expr = src[src.index('self.release_checks_ready = bool('):][:200]
    assert 'o.autonomous' in expr and 'hil_integration' not in expr


class _IntegNode(ArchCNodeMixin):
    def __init__(self, flag, armed, station=RESERVED, ev=False, autonomous=False):
        self.p = {hs.HIL_TRIGGER_WITHOUT_AUTONOMOUS: flag, 'station_id': station}
        self.arming = hs.Arming(300.)
        if armed:
            self.arming.arm(time.monotonic())
        self.ev_enabled, self.focus_station = ev, station
        self.policy = NS(active=False)
        self.log = _FakeLog()
        self._auto = autonomous

    def get_logger(self):
        return self.log

    def autonomous(self):
        return self._auto


def test_node_mode_active_only_armed_with_the_reserved_station_and_logged():
    n = _IntegNode(True, True)
    assert n.hil_integration_active(False) is True
    assert any(hs.HIL_INTEGRATION_NOTE in line for line in n.log.lines)
    assert n.hil_integration_status()['note'] == hs.HIL_INTEGRATION_NOTE
    assert _IntegNode(True, False).hil_integration_active(False) is False              # unarmed
    assert _IntegNode(True, True, station=7).hil_integration_active(False) is False    # other station
    assert _IntegNode(True, True, station=7, ev=True).hil_integration_active(False) is False
    assert _IntegNode(True, True, ev=True).hil_integration_active(False) is True        # classifier focus
    assert _IntegNode(False, True).hil_integration_active(False) is False              # flag off
    assert _IntegNode(False, True).hil_integration_status() is None
    assert _IntegNode(True, True, autonomous=True).hil_integration_status()['note'] is None


def test_mode_note_is_in_the_compact_status():
    full = full_status()
    full['hil_safety']['integration'] = dict(enabled=True, autonomous=False, note=hs.HIL_INTEGRATION_NOTE)
    text = split.encode_compact(full)
    assert len(text.encode()) <= split.COMPACT_MAX_BYTES and 'truncated' not in text
    # F1 (2026-12-22): the fixed note travels as a short code; consumers expand it to the full text.
    assert json.loads(text)['hil_safety']['integration'] == 'hil_integration'
    assert split.expand_integration('hil_integration') == hs.HIL_INTEGRATION_NOTE
    assert split.expand_integration('older coordinator text') == 'older coordinator text'


@pytest.mark.parametrize('profile', ['', 'in_lane_stop', 'hil_stop_only', 'shadow'])
def test_every_other_profile_refuses_the_flag(profile):
    params = {'deployment_profile': profile, hs.HIL_TRIGGER_WITHOUT_AUTONOMOUS: True, 'execute_actions': False}
    assert 'hil_trigger_without_autonomous' in dep.deployment_profile_refusal(params, ISOLATED)
    params[hs.HIL_TRIGGER_WITHOUT_AUTONOMOUS] = False
    assert 'hil_trigger_without_autonomous' not in dep.deployment_profile_refusal(params, ISOLATED)


def test_flag_default_false_and_set_only_in_vehicle_hil_stop_only():
    assert hs.DEFAULTS[hs.HIL_TRIGGER_WITHOUT_AUTONOMOUS] is False
    for name in os.listdir(os.path.join(PACKAGE, 'config')):
        if name.endswith('.yaml'):
            text = open(os.path.join(PACKAGE, 'config', name)).read()
            assert ('hil_trigger_without_autonomous: true' in text) == (name == 'vehicle_hil_stop_only.yaml'), name
    _, flat = profile_params()
    assert flat[hs.HIL_TRIGGER_WITHOUT_AUTONOMOUS] is True and dep.deployment_profile_refusal(
        dict(flat, deployment_profile=dep.VEHICLE_HIL_PROFILE), ISOLATED) == ''


def test_flag_cannot_be_enabled_at_runtime():
    from rclpy.parameter import Parameter
    captured, log = [], _FakeLog()
    node = NS(add_on_set_parameters_callback=captured.append, get_logger=lambda: log)
    reject_parameter_updates(node, 'the emergency yield node')
    result = captured[0]([Parameter(hs.HIL_TRIGGER_WITHOUT_AUTONOMOUS, value=True)])
    assert result.successful is False and 'hil_trigger_without_autonomous' in log.lines[0]
    node_src = open(os.path.join(PACKAGE, 'cuip_v2x_emergency_yield', 'emergency_yield_node.py')).read()
    assert "reject_parameter_updates(self, 'the emergency yield node')" in node_src


# ---- Vehicle approval in its own data-only file (vehicle_hil_approval.py, A2_DEPLOYMENT_PLAN.md §1a) ----
# Approved-mode rules (H2_REVIEW_PACKAGE.md item 1, decided 2026-12-19): stage, expiry and clock, host binding,
# ROS_LOCALHOST_ONLY, RMW, CycloneDDS inline XML by hash, and the domain.

import datetime as _dt
import sys as _sys
import types as _types

APPROVAL_FILE = os.path.join(PACKAGE, 'cuip_v2x_emergency_yield', 'vehicle_hil_approval.py')
XM1_XML = dep.XM1_CYCLONEDDS_REFERENCE
XM1_MACHINE_ID = '0123456789abcdef0123456789abcdef\n'
XM1_ENV = {'ROS_DOMAIN_ID': '5', 'ROS_LOCALHOST_ONLY': '0', 'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp',
           'CYCLONEDDS_URI': XM1_XML}
XM1_APPROVAL = dict(VEHICLE_HIL_APPROVED=True, APPROVED_DOMAIN_ID=5, APPROVED_STAGE='H2',
                    APPROVED_UNTIL='2027-01-15', APPROVED_HOSTNAME='XM1',
                    APPROVED_MACHINE_ID_SHA256=dep.machine_id_sha256(XM1_MACHINE_ID),
                    APPROVED_CYCLONEDDS_SHA256=dep.cyclonedds_sha256(XM1_XML))
NOT_APPROVED = dict.fromkeys(dep.APPROVAL_FIELDS[1:], None, ) | {'VEHICLE_HIL_APPROVED': False}


def _approval(monkeypatch, **values):
    module = _types.ModuleType(dep.APPROVAL_MODULE)
    for k, v in values.items():
        setattr(module, k, v)
    monkeypatch.setitem(_sys.modules, dep.APPROVAL_MODULE, module)


def _host(monkeypatch, host='XM1', machine_id=XM1_MACHINE_ID, today=_dt.date(2027, 1, 10)):
    def read_machine_id():
        if isinstance(machine_id, Exception):
            raise machine_id
        return machine_id

    def utc_today():
        if isinstance(today, Exception):
            raise today
        return today
    monkeypatch.setattr(dep, '_read_hostname', lambda: host)
    monkeypatch.setattr(dep, '_read_machine_id', read_machine_id)
    monkeypatch.setattr(dep, '_utc_today', utc_today)


@pytest.fixture(autouse=True)
def _not_approved_by_default(monkeypatch):
    """Every test in this file sees a NOT approved approval unless it installs its own (_approval, xm1). The real
    vehicle_hil_approval.py is read only by the structural test (from disk) and by test_vehicle_hil_approval.py,
    so the approval commit (which changes only those values) changes no result here, on any machine."""
    _approval(monkeypatch, **NOT_APPROVED)


def test_this_file_does_not_depend_on_the_real_approval_values():
    # The autouse fixture replaces the module: no file behind it, and not approved.
    assert not hasattr(_sys.modules[dep.APPROVAL_MODULE], '__file__')
    assert dep.vehicle_hil_approval() == (False, dict.fromkeys(dep.APPROVAL_FIELDS[1:]), '')


@pytest.fixture
def xm1(monkeypatch):
    """An approved, complete XM1-like approval on an XM1-like host; tests deviate one thing."""
    _approval(monkeypatch, **XM1_APPROVAL)
    _host(monkeypatch)
    return monkeypatch


def test_approval_file_holds_exactly_the_allowed_literal_assignments():
    """Structural: whatever the values, the file is exactly the seven allowed literal assignments, in this
    order. This test is not changed by the approval commit (that changes the file and
    test_vehicle_hil_approval.py only)."""
    import ast
    tree = ast.parse(open(APPROVAL_FILE).read())
    assert [type(n) for n in tree.body] == [ast.Assign] * len(dep.APPROVAL_FIELDS)
    values = {}
    for node in tree.body:
        assert len(node.targets) == 1 and isinstance(node.targets[0], ast.Name)
        name = node.targets[0].id
        if name == 'APPROVED_STAGE' and isinstance(node.value, ast.Tuple):
            # A SET of stages (2026-12-29): a tuple of string literals only, no names or expressions.
            assert node.value.elts and all(isinstance(e, ast.Constant) and type(e.value) is str
                                           for e in node.value.elts), 'literal values only'
            values[name] = tuple(e.value for e in node.value.elts)
            continue
        assert isinstance(node.value, ast.Constant), 'literal values only'
        values[name] = node.value.value
    assert tuple(values) == dep.APPROVAL_FIELDS == (
        'VEHICLE_HIL_APPROVED', 'APPROVED_DOMAIN_ID', 'APPROVED_STAGE', 'APPROVED_UNTIL', 'APPROVED_HOSTNAME',
        'APPROVED_MACHINE_ID_SHA256', 'APPROVED_CYCLONEDDS_SHA256')
    assert type(values['VEHICLE_HIL_APPROVED']) is bool
    for name in dep.APPROVAL_FIELDS[1:]:
        assert values[name] is None or dep._field_problem(name, values[name]) == '', name
    assert not hasattr(dep, 'VEHICLE_HIL_APPROVED'), 'deployment.py must not keep its own approval value'


def test_not_approved_keeps_the_isolated_bench_rule(monkeypatch):
    _approval(monkeypatch, **NOT_APPROVED)
    assert dep.vehicle_hil_approval() == (False, dict.fromkeys(dep.APPROVAL_FIELDS[1:]), '')
    assert dep.vehicle_hil_isolation_refusal(ISOLATED) == '' and dep.vehicle_hil_domain_refusal(150) == ''
    for domain in (5, None, 0, 127, 233, True):
        assert dep.vehicle_hil_domain_refusal(domain)
    assert dep.vehicle_hil_isolation_refusal(XM1_ENV)
    # Values without approval change nothing, even XM1's.
    _approval(monkeypatch, **dict(XM1_APPROVAL, VEHICLE_HIL_APPROVED=False))
    _host(monkeypatch)
    assert dep.vehicle_hil_isolation_refusal(XM1_ENV) and dep.vehicle_hil_domain_refusal(5)
    assert dep.vehicle_hil_domain_refusal(150) == '' and dep.vehicle_hil_approval_warnings(XM1_ENV) == []


def test_all_rules_pass_with_xm1_values(xm1):
    assert dep.vehicle_hil_approval() == (True, {k: v for k, v in XM1_APPROVAL.items()
                                                 if k != 'VEHICLE_HIL_APPROVED'}, '')
    assert dep.vehicle_hil_approved_refusal(XM1_ENV) == ''
    assert dep.vehicle_hil_isolation_refusal(XM1_ENV) == ''
    assert dep.vehicle_hil_domain_refusal(5, XM1_ENV) == ''
    assert dep.vehicle_hil_isolation_refusal({k: v for k, v in XM1_ENV.items() if k != 'ROS_LOCALHOST_ONLY'}) == ''
    params, flat = profile_params()
    assert dep.vehicle_hil_refusal(flat, XM1_ENV) == '' and dep.supervisor_vehicle_hil_refusal(flat, XM1_ENV) == ''
    assert dep.deployment_profile_refusal(flat, XM1_ENV) == ''
    # The profile invariants still apply, and bench-only overrides stay bench-only.
    assert 'stop_service' in dep.vehicle_hil_refusal(dict(flat, stop_service='/x'), XM1_ENV)
    bench = dict(flat, **{'h2.max_speed_mps': 3.0, 'h2.bench_override': True})
    assert dep.vehicle_hil_refusal(bench, XM1_ENV) != ''
    assert dep.vehicle_hil_refusal(dict(flat, **{'status.detail_enabled': True}), XM1_ENV) != ''
    # The approval date itself is still valid; the bench environment is not.
    _host(xm1, today=_dt.date(2027, 1, 15))
    assert dep.vehicle_hil_approved_refusal(XM1_ENV) == ''
    assert 'ROS_DOMAIN_ID' in dep.vehicle_hil_isolation_refusal(dict(XM1_ENV, ROS_DOMAIN_ID='150'))


def test_cyclonedds_normalization_is_whitespace_only():
    messy = '  ' + XM1_XML.replace('><', '>\n\t <').replace(' max=', '   max=') + '\n'
    assert dep.normalize_cyclonedds_xml(messy) == XM1_XML
    assert dep.cyclonedds_sha256(messy) == dep.cyclonedds_sha256(XM1_XML)
    assert dep.cyclonedds_sha256(XM1_XML.replace('enp3s0f3', 'ENP3S0F3')) != dep.cyclonedds_sha256(XM1_XML)
    assert dep.machine_id_sha256('ab cd\n') == dep.machine_id_sha256('abcd')


def test_reformatted_cyclonedds_xml_still_passes(xm1):
    messy = XM1_XML.replace('><', '>\n    <')
    assert dep.vehicle_hil_approved_refusal(dict(XM1_ENV, CYCLONEDDS_URI=messy)) == ''


ENV_DEVIATIONS = [
    ({'ROS_LOCALHOST_ONLY': '1'}, 'ROS_LOCALHOST_ONLY=1 refused: domain 5 spans XM1 and the control computer; '
                                  'localhost-only would hide the Raptor reports'),
    ({'CYCLONEDDS_URI': None}, 'CYCLONEDDS_URI is unset or empty'),
    ({'CYCLONEDDS_URI': '   '}, 'CYCLONEDDS_URI is unset or empty'),
    ({'CYCLONEDDS_URI': 'file:///etc/cyclonedds.xml'}, 'CYCLONEDDS_URI is a file path or URI'),
    ({'CYCLONEDDS_URI': '/etc/cyclonedds.xml'}, 'CYCLONEDDS_URI is a file path or URI'),
    ({'CYCLONEDDS_URI': 'CycloneDDS'}, 'CYCLONEDDS_URI is not inline XML'),
    ({'CYCLONEDDS_URI': XM1_XML.replace('enp3s0f3', 'eth0')},
     "NetworkInterface expected ['enp3s0f3'] found ['eth0']"),
    ({'CYCLONEDDS_URI': XM1_XML.replace('1400B', '8000B')}, "FragmentSize expected ['1400B'] found ['8000B']"),
    ({'CYCLONEDDS_URI': XM1_XML.replace('<Domain>', '<Domain id="any">')},
     'none in NetworkInterface, FragmentSize or socket buffers'),
    ({'RMW_IMPLEMENTATION': None}, 'unset defaults to Fast DDS, which silently ignores CYCLONEDDS_URI'),
    ({'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp'}, "RMW_IMPLEMENTATION must be exactly rmw_cyclonedds_cpp (got 'rmw_fastrtps_cpp')"),
    ({'ROS_DOMAIN_ID': '6'}, "ROS_DOMAIN_ID '6' is not the approved domain 5"),
    ({'ROS_DOMAIN_ID': None}, "ROS_DOMAIN_ID '' is not the approved domain 5"),
]


@pytest.mark.parametrize('change,expected', ENV_DEVIATIONS)
def test_each_environment_deviation_refuses(xm1, change, expected):
    env = dict(XM1_ENV)
    for k, v in change.items():
        if v is None:
            env.pop(k)
        else:
            env[k] = v
    refusal = dep.vehicle_hil_isolation_refusal(env)
    assert expected in refusal, refusal
    assert refusal.startswith("deployment profile 'vehicle_hil_stop_only' refuses to start (approved mode): ")
    assert ' | ' not in refusal, 'exactly one reason'


HOST_DEVIATIONS = [
    ({'host': 'ri-eric'}, 'this approval is for XM1, running on ri-eric'),
    ({'machine_id': 'ffffffffffffffffffffffffffffffff\n'}, 'this approval is for the machine of XM1 (machine-id sha256'),
    ({'machine_id': FileNotFoundError(2, 'missing')}, '/etc/machine-id unreadable (FileNotFoundError)'),
    ({'today': _dt.date(2027, 1, 16)}, 'approval expired: APPROVED_UNTIL 2027-01-15, today (UTC) 2027-01-16'),
    ({'today': _dt.date(2026, 12, 18)}, 'clock not trustworthy: UTC date 2026-12-18 is before 2026-12-19'),
    ({'today': _dt.date(2028, 1, 16)}, 'clock not trustworthy: UTC date 2028-01-16 is more than 365 days after'),
    ({'today': RuntimeError('no clock')}, 'clock not trustworthy: the UTC date could not be read'),
]


@pytest.mark.parametrize('change,expected', HOST_DEVIATIONS)
def test_each_host_or_clock_deviation_refuses(xm1, change, expected):
    _host(xm1, **change)
    for refusal in (dep.vehicle_hil_isolation_refusal(XM1_ENV), dep.vehicle_hil_domain_refusal(5, XM1_ENV)):
        assert expected in refusal, refusal


def test_expiry_boundary_and_one_year_window(xm1):
    _host(xm1, today=_dt.date(2028, 1, 15))          # exactly 365 days after: expired, clock still plausible
    assert 'approval expired' in dep.vehicle_hil_approved_refusal(XM1_ENV)
    _host(xm1, today=_dt.date(2026, 12, 19))         # the floor itself is plausible
    assert dep.vehicle_hil_approved_refusal(XM1_ENV) == ''


@pytest.mark.parametrize('stage', ['H2b', 'H3', 'h2', 'H2 '.strip() + 'x'])
def test_only_stage_h2_starts_this_profile(xm1, stage):
    _approval(xm1, **dict(XM1_APPROVAL, APPROVED_STAGE=stage))
    assert f"this profile accepts only APPROVED_STAGE 'H2' (the approval is for {stage!r})" in \
        dep.vehicle_hil_isolation_refusal(XM1_ENV)


@pytest.mark.parametrize('domain', [6, 150, None, True, '5', 5.0])
def test_joined_domain_must_be_the_approved_one(xm1, domain):
    assert f'the process joined DDS domain {domain!r}, not the approved domain 5' in \
        dep.vehicle_hil_domain_refusal(domain, XM1_ENV)


def test_approved_values_other_than_xm1_need_their_own_host(xm1):
    _approval(xm1, **dict(XM1_APPROVAL, APPROVED_DOMAIN_ID=7))
    refusal = dep.vehicle_hil_isolation_refusal(XM1_ENV)
    assert "ROS_DOMAIN_ID '5' is not the approved domain 7" in refusal
    assert dep.vehicle_hil_isolation_refusal(dict(XM1_ENV, ROS_DOMAIN_ID='7')) == ''


def test_fastrtps_profiles_file_warns_only(xm1):
    env = dict(XM1_ENV, FASTRTPS_DEFAULT_PROFILES_FILE='/opt/fastdds.xml')
    assert dep.vehicle_hil_isolation_refusal(env) == ''
    assert dep.vehicle_hil_approval_warnings(env) and 'FASTRTPS_DEFAULT_PROFILES_FILE' in dep.vehicle_hil_approval_warnings(env)[0]
    assert dep.vehicle_hil_approval_warnings(XM1_ENV) == []


@pytest.mark.parametrize('field', dep.APPROVAL_FIELDS[1:])
def test_approved_with_an_unset_value_refuses_every_start(xm1, field):
    _approval(xm1, **dict(XM1_APPROVAL, **{field: None}))
    approved, values, problem = dep.vehicle_hil_approval()
    assert approved is True and values[field] is None and problem == ''
    for refusal in (dep.vehicle_hil_isolation_refusal(XM1_ENV), dep.vehicle_hil_isolation_refusal(ISOLATED),
                    dep.vehicle_hil_domain_refusal(5, XM1_ENV), dep.vehicle_hil_domain_refusal(150, ISOLATED)):
        assert f'approved with unset {field}' in refusal and 'every start is refused' in refusal


@pytest.mark.parametrize('field', dep.APPROVAL_FIELDS)
def test_missing_field_fails_closed(xm1, field):
    _approval(xm1, **{k: v for k, v in XM1_APPROVAL.items() if k != field})
    approved, values, problem = dep.vehicle_hil_approval()
    assert (approved, values) == (False, {}) and f'lacks {field}' in problem
    assert problem in dep.vehicle_hil_isolation_refusal(XM1_ENV)
    assert dep.vehicle_hil_isolation_refusal(ISOLATED) == '' and dep.vehicle_hil_domain_refusal(150) == ''


WRONG_TYPES = [
    ('VEHICLE_HIL_APPROVED', v) for v in ('True', 1, None, 0)] + [
    ('APPROVED_DOMAIN_ID', v) for v in ('5', 5.0, True, -1, 233, [5])] + [
    ('APPROVED_STAGE', v) for v in ('', 2, ' H2', b'H2')] + [
    ('APPROVED_UNTIL', v) for v in ('2027-1-15', '2027-02-30', '15.01.2027', 20270115, '2027-01-15T00:00',
                                    _dt.date(2027, 1, 15))] + [
    ('APPROVED_HOSTNAME', v) for v in ('', 'XM1\n', 5)] + [
    (name, v) for name in ('APPROVED_MACHINE_ID_SHA256', 'APPROVED_CYCLONEDDS_SHA256')
    for v in ('abc', 'A' * 64, 'g' * 64, 'a' * 63, 'a' * 65, 1)]


@pytest.mark.parametrize('field,value', WRONG_TYPES)
def test_wrong_type_fails_closed(xm1, field, value):
    _approval(xm1, **dict(XM1_APPROVAL, **{field: value}))
    approved, values, problem = dep.vehicle_hil_approval()
    assert (approved, values) == (False, {}) and field in problem and problem.endswith('not approved')
    refusal = dep.vehicle_hil_isolation_refusal(XM1_ENV)
    assert refusal and problem in refusal and dep.VEHICLE_HIL_REVIEW_NOTE in refusal
    assert dep.vehicle_hil_domain_refusal(5, XM1_ENV)
    # Not approved means the isolated bench rule, which is unaffected.
    assert dep.vehicle_hil_domain_refusal(150) == '' and dep.vehicle_hil_isolation_refusal(ISOLATED) == ''


@pytest.mark.parametrize('how', ['blocked', 'absent'])
def test_missing_approval_module_fails_closed(monkeypatch, how):
    if how == 'blocked':
        monkeypatch.setitem(_sys.modules, dep.APPROVAL_MODULE, None)      # import raises ImportError
    else:
        monkeypatch.setattr(dep, 'APPROVAL_MODULE', 'cuip_v2x_emergency_yield.no_such_approval_module')
    approved, values, problem = dep.vehicle_hil_approval()
    assert (approved, values) == (False, {}) and 'unavailable' in problem
    assert problem in dep.vehicle_hil_domain_refusal(5)
    assert dep.vehicle_hil_domain_refusal(150) == ''


def test_approval_module_that_raises_on_import_fails_closed(monkeypatch, tmp_path):
    (tmp_path / 'broken_approval_mod.py').write_text('raise RuntimeError("boom")\n')
    monkeypatch.syspath_prepend(str(tmp_path))
    monkeypatch.delitem(_sys.modules, 'broken_approval_mod', raising=False)
    monkeypatch.setattr(dep, 'APPROVAL_MODULE', 'broken_approval_mod')
    approved, values, problem = dep.vehicle_hil_approval()
    assert (approved, values) == (False, {}) and 'RuntimeError' in problem


def test_approval_values_helper_prints_the_hashes_and_checks(xm1, capsys):
    import importlib.util
    spec = importlib.util.spec_from_file_location('approval_values_tool',
                                                  os.path.join(PACKAGE, 'tools', 'vehicle_hil_approval_values.py'))
    tool = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tool)
    for k in ('FASTRTPS_DEFAULT_PROFILES_FILE',):
        xm1.delenv(k, raising=False)
    for k, v in XM1_ENV.items():
        xm1.setenv(k, v)
    assert tool.main(['--check', '--until', '2027-01-15']) == 0
    out = capsys.readouterr().out
    assert XM1_APPROVAL['APPROVED_MACHINE_ID_SHA256'] in out and XM1_APPROVAL['APPROVED_CYCLONEDDS_SHA256'] in out
    assert 'hostname:                    XM1' in out and 'equals the XM1 reference' in out
    assert "APPROVED_UNTIL = '2027-01-15'" in out and 'all approved-mode rules pass' in out
    xm1.setenv('ROS_LOCALHOST_ONLY', '1')
    assert tool.main(['--check']) == 1 and 'hide the Raptor reports' in capsys.readouterr().out


def _approval_values_tool():
    import importlib.util
    spec = importlib.util.spec_from_file_location('approval_values_tool',
                                                  os.path.join(PACKAGE, 'tools', 'vehicle_hil_approval_values.py'))
    tool = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tool)
    return tool


@pytest.mark.parametrize('stage,good,bad', [('H2b', 'vehicle_hil_h2b', 'vehicle_hil_stop_only'),
                                            ('H2', 'vehicle_hil_stop_only', 'vehicle_hil_h2b')])
def test_approval_values_helper_checks_the_selected_profile_only(xm1, capsys, stage, good, bad):
    """--check --profile runs that profile's approved-mode rules: each profile accepts only its own stage."""
    _approval(xm1, **dict(XM1_APPROVAL, APPROVED_STAGE=stage))
    xm1.delenv('FASTRTPS_DEFAULT_PROFILES_FILE', raising=False)
    for k, v in XM1_ENV.items():
        xm1.setenv(k, v)
    tool = _approval_values_tool()
    assert tool.main(['--check', '--profile', good]) == 0
    out = capsys.readouterr().out
    assert f'--check ({good}): all approved-mode rules pass' in out
    assert f"APPROVED_STAGE = {stage!r}" in out and f"accepts only APPROVED_STAGE {stage!r}" in out
    assert tool.main(['--check', '--profile', bad]) == 1
    out = capsys.readouterr().out
    other = dep.VEHICLE_HIL_STAGES[bad]
    assert f"this profile accepts only APPROVED_STAGE {other!r} (the approval is for {stage!r})" in out
    assert f"deployment profile {bad!r} refuses to start" in out and f"APPROVED_STAGE = {other!r}" in out


def test_approval_values_helper_default_profile_is_stop_only(xm1, capsys):
    tool = _approval_values_tool()
    assert tool.main([]) == 0
    out = capsys.readouterr().out
    assert "profile:                     vehicle_hil_stop_only (accepts only APPROVED_STAGE 'H2')" in out
    assert "APPROVED_STAGE = 'H2'" in out
    with pytest.raises(SystemExit):
        tool.main(['--profile', 'vehicle_hil_shadow'])


def test_several_failures_are_all_reported(xm1):
    _host(xm1, host='ri-eric', today=_dt.date(2027, 2, 1))
    refusal = dep.vehicle_hil_isolation_refusal(dict(XM1_ENV, ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION=''))
    reasons = refusal.split(' | ')
    assert len(reasons) == 4, refusal       # the machine-id still matches: only the hostname differs
    for text in ('approval expired', 'running on ri-eric', 'ROS_LOCALHOST_ONLY=1', 'RMW_IMPLEMENTATION'):
        assert text in refusal
    assert 'machine-id' not in refusal


def test_approval_warnings_are_reported_by_every_vehicle_participant():
    for name in ('emergency_yield_node.py', 'yield_supervisor.py', 'hil_test_station.py'):
        text = open(os.path.join(PACKAGE, 'cuip_v2x_emergency_yield', name)).read()
        assert 'vehicle_hil_approval_warnings(' in text, name


# ---- H2 session finding F2(d) (2026-12-22): the station's ack reports the supervisor too
def _station_ack(coordinator_reply, supervisor_status):
    from cuip_v2x_emergency_yield.hil_test_station import Station
    calls = []
    fake = NS(trigger=lambda name: (calls.append(name), coordinator_reply)[1],
              latest={'supervisor': (supervisor_status, 1.)} if supervisor_status is not None else {})
    r = Station.command(fake, 'ack')
    assert calls == ['ack']                               # still only the coordinator's acknowledge_alarms
    return r


def test_f2d_ack_without_any_alarm():
    r = _station_ack((True, 'no latched alarm'), dict(node_state='alive', alarm=False, latch_reason=None,
                                                      operator_alarms=[]))
    assert r['ok'] is True
    assert r['message'] == 'coordinator: no latched alarm; supervisor: no latch, no operator alarms'


def test_f2d_ack_with_a_coordinator_alarm_only():
    r = _station_ack((True, 'H2 alarm cleared'), dict(alarm=False, latch_reason=None, operator_alarms=[]))
    assert r['message'].startswith('coordinator: H2 alarm cleared; supervisor: no latch, no operator alarms')
    assert 'cleared by R1' not in r['message']


def test_f2d_ack_with_a_supervisor_latch_only():
    latch = 'yield node heartbeat missing for 0.53 s; last mode hold'
    r = _station_ack((True, 'no latched alarm'), dict(alarm=True, latch_reason=latch,
                                                      operator_alarms=['h2_speed_lock']))
    assert r['message'].startswith('coordinator: no latched alarm; supervisor: latch ')
    assert latch in r['message'] and "['h2_speed_lock']" in r['message']
    assert 'not cleared by ack; cleared by R1' in r['message']


def test_f2d_ack_without_a_supervisor_status():
    r = _station_ack((False, 'DBW not verified disabled'), None)
    assert r['ok'] is False and r['message'].endswith('supervisor: no supervisor status received')


# ---- H2 session finding F1 (2026-12-22): the compact status must not silently drop release_blockers
S3_FAULTS = ['supervisor_lost', 'own_stop_held_without_autonomy', 'supervisor_heartbeat_stale']


def h2_status_at_passage(faults=S3_FAULTS, other_sources=()):
    """The vehicle H2 status at passage (S1/S3 shape): integration note, DBW block, the S3 faults, passed,
    ownership confirmed, armed, Autoware not AUTONOMOUS, supervisor heartbeat stale."""
    full = full_status(faults=faults, tracks=1)          # H2: one injected station, no ambiguous cluster
    full['ev_classifier'].update(ambiguous_clusters=[], tracks=full['ev_classifier']['tracks'][:1])
    full.update(state='STOPPING', ambulance_has_passed=True, autonomous=False, resume_ready=False,
                reason='ambulance has passed; operator recovery: confirm clearance in AUTONOMOUS, or R1 in H2 '
                       '(integration mode)')
    full['stop_acknowledgment']['other_sources'] = list(other_sources)
    hsafe = full['hil_safety']
    hsafe['supervisor_heartbeat_fresh'] = False
    hsafe['integration'] = dict(enabled=True, autonomous=False, note=hs.HIL_INTEGRATION_NOTE)
    hsafe['dbw'] = dict(verdict='disabled', blocking=None, reports=dict(brake=dict(enabled=False)))
    hsafe['arming']['last_refusal'] = None
    return full


@pytest.mark.parametrize('other_sources, faults', [
    ((), S3_FAULTS),                                                      # S3 while the supervisor is stalled
    (('cuip_v2x_emergency_yield_watchdog',),                              # S3 after SIGCONT
     ['watchdog_stop_in_gate', 'own_stop_held_without_autonomy', 'supervisor_heartbeat_stale'])])
def test_f1_h2_status_at_passage_keeps_release_blockers(other_sources, faults):
    text = split.encode_compact(h2_status_at_passage(faults, other_sources))
    c = json.loads(text)
    assert len(text.encode()) <= split.COMPACT_MAX_BYTES
    # Still above 1 KB in this shape (1038 / 1098 B untruncated): only reason (and decision) may go, flagged.
    assert set(c.get('dropped', [])) <= {'reason', 'decision'}
    assert bool(c.get('truncated')) == bool(c.get('dropped'))
    assert c['ambulance_has_passed'] is True and c['faults'] == faults
    assert c['stop_acknowledgment']['ownership_state'] == 'confirmed'
    assert c['hil_safety']['arming']['armed'] is True and c['hil_safety']['integration'] == 'hil_integration'
    assert 'Y2 supervisor stale' in c['release_blockers'] and 'not AUTONOMOUS' in c['release_blockers']


def test_f1_forced_oversize_status_reports_truncation_and_the_dropped_keys():
    full = h2_status_at_passage()
    full['faults'] = [dict(name='f%02d_' % i + 'x'*30) for i in range(12)]
    full['hil_safety']['alarms'] = list(hs.OPERATOR_ALARMS)
    full['stop_acknowledgment']['other_sources'] = ['s'*60]*4
    text = split.encode_compact(full)
    c = json.loads(text)
    assert len(text.encode()) <= split.COMPACT_MAX_BYTES and c['truncated'] is True
    assert c['dropped'][:2] == ['reason', 'decision']                     # dropped before release_blockers
    assert 'reason' not in c and 'decision' not in c
    assert split.truncation_note(c) == 'status truncated: ' + ', '.join(c['dropped'])
    assert split.truncation_note({'truncated': True}) == 'status truncated: dropped keys not reported'
    assert split.truncation_note(json.loads(split.encode_compact(full_status()))) is None


def test_f1_integration_code_text_equals_the_hil_note():
    assert split.INTEGRATION_CODES['hil_integration'] == hs.HIL_INTEGRATION_NOTE
    assert split.integration_code(hs.HIL_INTEGRATION_NOTE) == 'hil_integration'
    assert split.integration_code(None) is None and split.integration_code('other') == 'other'


def test_f1_drop_order_keeps_release_blockers_after_reason_and_decision():
    assert split.DROP_ORDER.index('reason') < split.DROP_ORDER.index('release_blockers')
    assert split.DROP_ORDER.index('decision') < split.DROP_ORDER.index('release_blockers')


def test_f1_station_summary_expands_the_code_and_shows_truncation():
    from cuip_v2x_emergency_yield.hil_test_station import DbwMonitor, Injector, Station
    nominal = json.loads(split.encode_compact(full_status()))
    nominal['hil_safety']['integration'] = 'hil_integration'
    for compact, note in ((nominal, None),
                          (dict(schema=split.COMPACT_SCHEMA, truncated=True, dropped=['reason', 'decision'],
                                hil_safety=dict(integration='hil_integration')),
                           'status truncated: reason, decision')):
        fake = NS(latest={'coordinator': (compact, time.monotonic())}, dbw=DbwMonitor(), injector=Injector(),
                  state=None)
        c = Station.summary(fake)['coordinator']
        assert c['integration'] == hs.HIL_INTEGRATION_NOTE                 # full text for the operator, as before
        assert c['status_truncated'] == note
