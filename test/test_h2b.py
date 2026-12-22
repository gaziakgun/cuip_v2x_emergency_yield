"""H2b (creep-speed braking test, DBW ENABLED, Autoware-driven): the vehicle_hil_h2b profile and its stage rule,
the H2b DBW interlock (arming, takeover, faults, the R1 rule in the coordinator and the station), and the station's
`inject behind`. Pure logic and mocked ROS boundaries only; the bench campaign is tools/bench/h2b_bench.py.
"""
import math
import os
import time
from types import SimpleNamespace as NS

import pytest
import yaml

from cuip_v2x_emergency_yield import action_authority as aa
from cuip_v2x_emergency_yield.arch_c_node import ArchCNodeMixin
from cuip_v2x_emergency_yield import deployment as dep
from cuip_v2x_emergency_yield import hil_safety as hs
from cuip_v2x_emergency_yield import hil_test_station as st

from test_arch_c import (ISOLATED, NOT_APPROVED, XM1_APPROVAL, XM1_ENV, _approval, _dbw_ok, _FakeLog, _host,
                         profile_params)
from test_vehicle_deployment_hardening import PACKAGE

H2B_YAML = os.path.join(PACKAGE, 'config', 'vehicle_hil_h2b.yaml')
GROUPS = ('watchdog', 'arming', 'h2', 'context_alarm', 'native_pull_over', 'pull_over', 'move_over', 'multilane',
          'oncoming', 'pullover', 'status', 'dbw_interlock')


@pytest.fixture(autouse=True)
def _not_approved_by_default(monkeypatch):
    """As in test_arch_c.py: never the real approval values (they change only in the approval commit)."""
    _approval(monkeypatch, **NOT_APPROVED)


def h2b_params():
    with open(H2B_YAML) as f:
        params = yaml.safe_load(f)['/**']['ros__parameters']
    flat = dict(params)
    for group in GROUPS:
        for k, v in (params.get(group) or {}).items():
            flat[f'{group}.{k}'] = v
    flat.setdefault('watchdog.stop_service', '/control/vehicle_cmd_gate/set_stop')
    return params, flat


# ================================================================ profile and stage
def test_h2b_profile_differs_from_stop_only_exactly_in_the_reviewed_keys():
    _, h2 = profile_params()
    _, h2b = h2b_params()
    keys = set(h2) | set(h2b)
    diff = {k: (h2.get(k, '<absent>'), h2b.get(k, '<absent>')) for k in keys
            if h2.get(k, '<absent>') != h2b.get(k, '<absent>') and k not in GROUPS}
    assert diff == {
        'deployment_profile': ('vehicle_hil_stop_only', 'vehicle_hil_h2b'),
        'h2.max_speed_mps': (.5, 3.5),
        'arming.require_autonomous': ('<absent>', True),
        'hil_trigger_without_autonomous': (True, False),
        'dbw_interlock.require': ('<absent>', 'enabled'),
        'watchdog.state_file': ('/tmp/cuip_v2x_emergency_yield_vehicle_hil_supervisor_state.json',
                                '/tmp/cuip_v2x_emergency_yield_vehicle_hil_h2b_supervisor_state.json'),
    }, diff
    text = open(H2B_YAML).read()
    assert 'REQUIRES VEHICLE TEAM REVIEW — not deployable until approved' in text and "'H2b'" in text


def test_h2b_profile_passes_its_invariants_on_an_isolated_bench_only():
    _, flat = h2b_params()
    assert dep.deployment_profile_refusal(flat, ISOLATED) == ''
    assert dep.vehicle_hil_refusal(flat, ISOLATED) == ''
    assert dep.supervisor_vehicle_hil_refusal(flat, ISOLATED) == ''
    for env in ({}, {'ROS_LOCALHOST_ONLY': '1', 'ROS_DOMAIN_ID': '5'}):
        assert "'vehicle_hil_h2b'" in dep.vehicle_hil_refusal(flat, env)
    assert dep.vehicle_hil_domain_refusal(150, profile=dep.VEHICLE_HIL_H2B_PROFILE) == ''
    assert dep.vehicle_hil_domain_refusal(5, profile=dep.VEHICLE_HIL_H2B_PROFILE)


@pytest.mark.parametrize('key,value,expect', [
    ('dbw_interlock.require', 'disabled', 'dbw_interlock.require'),
    ('arming.require_autonomous', False, 'arming.require_autonomous'),
    ('hil_trigger_without_autonomous', True, 'hil_trigger_without_autonomous'),
    ('h2.max_speed_mps', 3.6, 'h2.max_speed_mps'),
    ('h2.max_speed_mps', 0., 'h2.max_speed_mps'),
    ('dbw_interlock.enabled', False, 'dbw_interlock.enabled'),
    ('arming.enabled', False, 'arming.enabled'),
    ('watchdog.enabled', False, 'watchdog.enabled'),
    ('context_alarm.enabled', False, 'Y6'),
])
def test_h2b_profile_refuses_weakened_settings(key, value, expect):
    _, flat = h2b_params()
    text = dep.deployment_profile_refusal(dict(flat, **{key: value}), ISOLATED)
    assert text and expect in text, text


def test_h2b_supervisor_lock_limit_is_3_5():
    _, flat = h2b_params()
    assert 'h2.max_speed_mps' in dep.supervisor_vehicle_hil_refusal(dict(flat, **{'h2.max_speed_mps': 3.6}), ISOLATED)
    _, h2 = profile_params()
    assert 'h2.max_speed_mps' in dep.supervisor_vehicle_hil_refusal(dict(h2, **{'h2.max_speed_mps': 3.5}), ISOLATED)


@pytest.mark.parametrize('key,value', [('dbw_interlock.require', 'enabled'), ('arming.require_autonomous', True)])
def test_h2_profile_and_every_other_profile_refuse_the_h2b_keys(key, value):
    _, h2 = profile_params()
    assert key in dep.deployment_profile_refusal(dict(h2, **{key: value}), ISOLATED)
    for profile in ('', 'in_lane_stop', 'shadow', 'hil_stop_only'):
        text = dep.deployment_profile_refusal({'deployment_profile': profile, 'execute_actions': False, key: value},
                                              ISOLATED)
        assert "only in the 'vehicle_hil_h2b' profile" in text, (profile, text)


def test_stage_h2b_starts_only_vehicle_hil_h2b_and_stage_h2_only_stop_only(monkeypatch):
    _host(monkeypatch)
    _approval(monkeypatch, **dict(XM1_APPROVAL, APPROVED_STAGE='H2b'))
    assert dep.vehicle_hil_approved_refusal(XM1_ENV, profile=dep.VEHICLE_HIL_H2B_PROFILE) == ''
    assert dep.vehicle_hil_domain_refusal(5, XM1_ENV, profile=dep.VEHICLE_HIL_H2B_PROFILE) == ''
    text = dep.vehicle_hil_isolation_refusal(XM1_ENV)          # vehicle_hil_stop_only
    assert "'vehicle_hil_stop_only'" in text and \
        "this profile accepts only APPROVED_STAGE 'H2' (the approval is for 'H2b')" in text
    _approval(monkeypatch, **XM1_APPROVAL)                       # stage 'H2'
    assert dep.vehicle_hil_isolation_refusal(XM1_ENV) == ''
    text = dep.vehicle_hil_isolation_refusal(XM1_ENV, profile=dep.VEHICLE_HIL_H2B_PROFILE)
    assert "'vehicle_hil_h2b'" in text and "accepts only APPROVED_STAGE 'H2b' (the approval is for 'H2')" in text


def test_h2b_approved_mode_keeps_every_other_rule(monkeypatch):
    _host(monkeypatch, host='devbox')
    _approval(monkeypatch, **dict(XM1_APPROVAL, APPROVED_STAGE='H2b'))
    env = dict(XM1_ENV, ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp', ROS_DOMAIN_ID='6')
    text = dep.vehicle_hil_approved_refusal(env, profile=dep.VEHICLE_HIL_H2B_PROFILE)
    for part in ('running on devbox', 'ROS_LOCALHOST_ONLY=1 refused', 'RMW_IMPLEMENTATION must be exactly',
                 "ROS_DOMAIN_ID '6' is not the approved domain 5"):
        assert part in text, text


def test_unknown_vehicle_profile_is_refused():
    with pytest.raises(ValueError):
        dep.vehicle_hil_approved_refusal({}, profile='vehicle_hil_h3')


def test_h2b_authority_is_set_stop_only():
    assert aa.PROFILE_INTERFACES[dep.VEHICLE_HIL_H2B_PROFILE] == frozenset((aa.STOP,))


def test_h2b_launch_refuses_without_authorization():
    import importlib.util
    spec = importlib.util.spec_from_file_location('h2blaunch', os.path.join(PACKAGE, 'launch',
                                                                            'vehicle_hil_h2b.launch.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    params, _ = h2b_params()
    assert mod.PROFILE == dep.VEHICLE_HIL_H2B_PROFILE
    assert 'authorize_hil' in mod.refusal('vehicle_hil_stop_only', ISOLATED, params)
    assert mod.refusal(mod.PROFILE, ISOLATED, params) == ''
    assert mod.refusal(mod.PROFILE, {}, params) != ''
    weak = dict(params, dbw_interlock=dict(params['dbw_interlock'], require='disabled'))
    assert 'dbw_interlock.require' in mod.refusal(mod.PROFILE, ISOLATED, weak)


# ================================================================ H2b DBW interlock (pure)
def _enabled(il, now, **override):
    for key, (_, faults) in hs.DBW_REPORTS.items():
        fields = dict(enabled=True, **{f: False for f in faults})
        fields.update(override.get(key, {}))
        il.observe(key, NS(**fields), now)


def test_h2b_interlock_requires_all_three_enabled_fresh_fault_free_to_arm():
    il = hs.DbwInterlock(.5, require=hs.DBW_REQUIRE_ENABLED)
    assert il.arm_problem(10.) == 'brake report missing; accelerator_pedal report missing; steering report missing'
    _enabled(il, 10.)
    assert il.arm_problem(10.) == '' and il.state(10.) == 'enabled' and il.verdict(10.) == hs.H2B_ENABLED
    _enabled(il, 10., steering=dict(enabled=False))
    assert il.arm_problem(10.) == 'steering not enabled'
    _enabled(il, 10., brake=dict(fault_brake_system=True))
    assert il.arm_problem(10.) == 'brake fault fault_brake_system' and il.verdict(10.) == hs.H2B_FAULT
    _enabled(il, 10.)
    il.reports['accelerator_pedal']['t'] = 9.4
    assert il.arm_problem(10.).startswith('accelerator_pedal report 0.60 s old') and il.state(10.) == 'unknown'
    with pytest.raises(ValueError):
        hs.DbwInterlock(.5, require='maybe')


def test_h2b_takeover_blocks_without_alarm_fault_and_stale_latch():
    il = hs.DbwInterlock(.5, require=hs.DBW_REQUIRE_ENABLED)
    _dbw_ok(il, 10.)                                             # all three disabled: takeover
    assert il.block(10.).startswith('DBW disabled by the safety driver (takeover)') and il.latched is None
    assert il.protective(10.) == '' and il.latched is None
    _enabled(il, 10., brake=dict(enabled=False))                 # disengagement in progress
    assert il.state(10.) == 'takeover' and il.block(10.) and il.latched is None
    _enabled(il, 10., steering=dict(fault_steering_system=True))
    assert il.block(10.) and il.latched is not None and il.alarm_name == hs.DBW_FAULT
    assert il.acknowledge(10.)[0] is False
    _dbw_ok(il, 10.)
    assert il.acknowledge(10.) == (True, '') and il.latched is None
    il2 = hs.DbwInterlock(.5, require=hs.DBW_REQUIRE_ENABLED)
    _enabled(il2, 10.)
    assert il2.protective(10.6) and il2.latched is not None      # stale while protecting: alarm, never blocked


def test_h2b_release_problem_needs_verified_disabled_in_both_modes():
    for require in (hs.DBW_REQUIRE_DISABLED, hs.DBW_REQUIRE_ENABLED):
        il = hs.DbwInterlock(.5, require=require)
        _enabled(il, 10.)
        assert 'ENABLED' in il.release_problem(10.)
        _dbw_ok(il, 10.)
        assert il.release_problem(10.) == ''


def test_h2_interlock_behaviour_is_unchanged_by_the_require_switch():
    il = hs.DbwInterlock(.5)
    assert il.require == hs.DBW_REQUIRE_DISABLED and il.alarm_name == hs.DBW_NOT_DISABLED
    _dbw_ok(il, 10.)
    assert il.arm_problem(10.) == '' and il.verdict(10.) == hs.DBW_DISABLED
    _enabled(il, 10.)
    assert il.arm_problem(10.) and il.block(10.) and il.latched is not None


# ================================================================ H2b coordinator (mixin with fakes)
class _H2bCoord(ArchCNodeMixin):
    def __init__(self, speed=3., autonomous=True, dbw='enabled', armed=False, encounter_armed=False):
        now = time.monotonic()
        self.arming = hs.Arming(300.)
        self.h2 = hs.H2Lock(3.5)
        if speed is not None:
            self.h2.observe(now, speed)
        self.context_alarm = None
        self.dbw = hs.DbwInterlock(.5, require=hs.DBW_REQUIRE_ENABLED)
        (_enabled if dbw == 'enabled' else _dbw_ok)(self.dbw, now)
        self._autonomous = autonomous
        self.encounter_armed = encounter_armed
        self.log = _FakeLog()
        self.adapter = NS(released=False, outcome_unknown=False, dispatch_blocked=None, future=None, faults=set())
        self.native = None
        self.actions_inhibited = False
        self.faults = []
        self.p = {'watchdog.enabled': False, hs.ARMING_REQUIRE_AUTONOMOUS: True,
                  hs.DBW_REQUIRE: hs.DBW_REQUIRE_ENABLED}
        if armed:
            assert self.arming.arm(now, self.arm_refusal(now))[0], self.arm_refusal(now)

    def autonomous(self):
        return self._autonomous

    def context_freshness(self, now):
        return {}                                   # no Y6 here; the speed is fed to the lock directly

    def get_logger(self):
        return self.log


def test_h2b_arm_nominal():
    c = _H2bCoord()
    assert c.arm_refusal(time.monotonic()) == ''


@pytest.mark.parametrize('kw,expect', [
    (dict(dbw='disabled'), 'DBW not verified enabled (H2b): brake not enabled'),
    (dict(autonomous=False), 'Autoware not AUTONOMOUS'),
    (dict(speed=4.), 'H2 lock: ego speed 4.00 m/s > h2.max_speed_mps 3.5'),
    (dict(speed=None), 'H2 lock: ego speed unknown'),
])
def test_h2b_arm_refusals_name_the_failing_condition(kw, expect):
    c = _H2bCoord(**kw)
    assert expect in c.arm_refusal(time.monotonic())


def test_h2b_arm_refused_when_one_report_is_stale():
    c = _H2bCoord()
    c.dbw.reports['steering']['t'] -= 1.
    assert 'steering report' in c.arm_refusal(time.monotonic())


def test_h2b_nominal_stop_then_takeover_keeps_our_stop_blocks_release_no_alarm():
    c = _H2bCoord(armed=True)
    assert c.arch_c_dispatch_block(True) == '' and c.encounter_armed           # the stop goes out
    _dbw_ok(c.dbw, time.monotonic())                                            # B: takeover
    c.arch_c_tick(time.monotonic())
    assert c.arch_c_alarms() == [] and c.dbw.latched is None
    assert c.arch_c_dispatch_block(True) == ''                                  # our stop stays (reassertion)
    assert 'DBW interlock: DBW disabled by the safety driver' in c.arch_c_dispatch_block(False)  # no release


def test_h2b_takeover_before_the_stop_blocks_a_new_stop():
    c = _H2bCoord(armed=True)
    _dbw_ok(c.dbw, time.monotonic())
    assert 'DBW interlock' in c.arch_c_dispatch_block(True) and not c.encounter_armed
    assert c.arch_c_alarms() == []


@pytest.mark.parametrize('change', ['fault', 'stale'])
def test_h2b_fault_or_unknown_latches_the_alarm_protective_stop_still_goes_out(change):
    c = _H2bCoord(armed=True)
    assert c.arch_c_dispatch_block(True) == ''
    now = time.monotonic()
    if change == 'fault':
        _enabled(c.dbw, now, brake=dict(fault_brake_system=True))
    else:
        for r in c.dbw.reports.values():
            r['t'] = now - 1.
    c.arch_c_tick(now)
    assert hs.DBW_FAULT in c.arch_c_alarms()
    assert any('ALARM dbw_fault_or_unknown' in line for line in c.log.lines)
    assert c.arch_c_dispatch_block(True) == ''                                  # protective: never blocked
    assert c.arch_c_dispatch_block(False)                                       # release blocked


def test_h2b_overspeed_while_armed_latches_the_lock_protective_stop_still_goes_out():
    c = _H2bCoord(armed=True)
    assert c.arch_c_dispatch_block(True) == ''
    c.h2.observe(time.monotonic(), 4.)
    assert c.arch_c_dispatch_block(True) == '' and c.h2.latched is not None
    assert hs.H2_SPEED_LOCK in c.arch_c_alarms()


@pytest.mark.parametrize('dbw,autonomous,ok', [('enabled', True, False), ('enabled', False, False),
                                               ('disabled', True, False), ('disabled', False, True)])
def test_h2b_prepare_reset_needs_dbw_disabled_and_not_autonomous(dbw, autonomous, ok):
    from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
    c = _H2bCoord(dbw=dbw, autonomous=autonomous, encounter_armed=True)
    resp = EmergencyYieldNode.prepare_reset(c, None, NS(success=None, message=''))
    assert resp.success is ok, resp.message
    if not ok:
        assert 'take over (B) and disengage first' in resp.message
        assert ('DBW not verified disabled' in resp.message) == (dbw == 'enabled')
        assert ('Autoware still AUTONOMOUS' in resp.message) == autonomous


# ================================================================ station: R1 rule, banner, DBW view
def _station(h2b=True, mode='STOP'):
    calls = []
    fake = NS(dbw=st.DbwMonitor(h2b=h2b), injector=st.Injector(), run_reset=lambda: calls.append('reset'),
              inject_stop=lambda why: None, state=NS(requested_sources=[]), h2b=h2b, operation_mode=mode)
    return fake, calls


def _feed(mon, enabled, **faults):
    for key, (_, flags) in hs.DBW_REPORTS.items():
        mon.update(key, NS(enabled=enabled, **{f: faults.get(f, False) for f in flags}), time.monotonic())


@pytest.mark.parametrize('enabled,mode,ok', [(True, 'AUTONOMOUS', False), (True, 'LOCAL', False),
                                             (False, 'AUTONOMOUS', False), (False, None, False),
                                             (False, 'LOCAL', True), (False, 'STOP', True)])
def test_station_h2b_reset_needs_dbw_disabled_and_not_autonomous(enabled, mode, ok):
    fake, calls = _station(mode=mode)
    _feed(fake.dbw, enabled)
    r = st.Station.command(fake, 'reset --confirm-scene-clear')
    assert r['ok'] is ok, r
    assert calls == (['reset'] if ok else [])
    if not ok:
        assert r['message'].startswith('reset refused: take over (B) and disengage first')


def test_station_h2_reset_rule_is_unchanged():
    fake, calls = _station(h2b=False, mode='AUTONOMOUS')     # H2 never looked at the operation mode
    _feed(fake.dbw, False)
    assert st.Station.command(fake, 'reset --confirm-scene-clear')['ok'] is True


def test_station_h2b_dbw_view_and_banner():
    mon = st.DbwMonitor(h2b=True)
    assert mon.summary(time.monotonic())['verdict'] == hs.H2B_UNKNOWN
    _feed(mon, True)
    s = mon.summary(time.monotonic())
    assert s['verdict'] == hs.H2B_ENABLED and s['enabled_all'] and not s['disabled'] and mon.seen_bad == []
    assert st.mode_banner(True, s) == 'H2b — DBW ENABLED — vehicle moving'
    _feed(mon, False)
    s = mon.summary(time.monotonic())
    assert s['verdict'] == hs.H2B_TAKEOVER and s['disabled']
    assert st.mode_banner(True, s) == 'H2b — ' + hs.H2B_TAKEOVER
    _feed(mon, True, fault_brake_system=True)
    assert mon.summary(time.monotonic())['verdict'] == hs.H2B_FAULT
    assert st.mode_banner(False, s) == st.H2_BANNER


# ================================================================ station: inject behind
def test_behind_offset_geometry():
    x, y = st.behind_offset(100., 50., 0., 60.)                  # heading +x, 3.5 m left = +y
    assert (x, y) == pytest.approx((40., 53.5))
    x, y = st.behind_offset(100., 50., math.pi / 2, 60., 2., 'right')
    assert (x, y) == pytest.approx((102., -10.))
    with pytest.raises(ValueError):
        st.behind_offset(0., 0., 0., 10., side='up')


def test_behind_duration():
    assert st.behind_duration(60., 15., 3.) == 19.               # ceil(100/12 + 10)
    assert st.behind_duration(60., 15., 0.) == 17.               # ceil(100/15 + 10)
    assert st.behind_duration(2000., 1.1, 1.) == st.MAX_TEST_S
    with pytest.raises(ValueError, match='never close'):
        st.behind_duration(60., 3., 3.)


def test_parse_behind():
    assert st.parse_behind(['60', '15']) == dict(dist=60., speed=15., lateral=3.5, side='left', duration=None)
    assert st.parse_behind(['60', '15', '--side', 'right', '--lateral', '0', '--duration', '30']) == \
        dict(dist=60., speed=15., lateral=0., side='right', duration=30.)
    for bad in ([], ['60'], ['60', '15', '--side'], ['0', '15'], ['60', '-1']):
        with pytest.raises(ValueError):
            st.parse_behind(bad)


def _geo():
    info = NS(projector_type='TransverseMercator', vertical_datum='WGS84', scale_factor=1.,
              map_origin=NS(latitude=35.0422327201, longitude=-85.2924486507, altitude=0.))
    return st.MapGeo(info)


@pytest.mark.parametrize('yaw', [0., 1.1, -2.5])
def test_inject_behind_start_is_within_half_a_metre_and_heading_is_the_ego_heading(yaw):
    geo = _geo()
    started = []
    fake = NS(pose=dict(x=120., y=-35., yaw=yaw, speed=3., t=100.), geo=geo, geo_error='',
              inject_start=lambda *a: started.append(a) or 'test started')
    message, start = st.Station.inject_behind(fake, st.parse_behind(['60', '15']), now=100.2)
    lat, lon, heading, speed, duration = started[0]
    ex, ey = st.behind_offset(120., -35., yaw, 60.)
    fx, fy = geo.forward(lat, lon)
    assert math.hypot(fx - ex, fy - ey) < .5 and (start['x'], start['y']) == pytest.approx((ex, ey), abs=1e-3)
    assert heading == pytest.approx(geo.heading_deg(ex, ey, yaw)) == pytest.approx(start["heading_deg"], abs=1e-3)
    # The BSM heading points along the ego's map heading: advancing along it moves along yaw.
    lat2, lon2 = st.advance(lat, lon, heading, 50.)
    gx, gy = geo.forward(lat2, lon2)
    assert math.hypot(gx - (fx + 50. * math.cos(yaw)), gy - (fy + 50. * math.sin(yaw))) < .5
    assert speed == 15. and duration == 19. and 'ego heading' in message


def test_inject_behind_refused_on_a_stale_or_missing_pose_or_projector():
    fake = NS(pose=dict(x=0., y=0., yaw=0., speed=0., t=100.), geo=_geo(), geo_error='',
              inject_start=lambda *a: pytest.fail('must not start'))
    with pytest.raises(RuntimeError, match='ego pose 0.60 s old > 0.5 s'):
        st.Station.inject_behind(fake, st.parse_behind(['60', '15']), now=100.6)
    fake.pose = None
    with pytest.raises(RuntimeError, match='no ego pose'):
        st.Station.inject_behind(fake, st.parse_behind(['60', '15']), now=100.)
    fake.pose, fake.geo = dict(x=0., y=0., yaw=0., speed=0., t=100.), None
    with pytest.raises(RuntimeError, match='no map projector'):
        st.Station.inject_behind(fake, st.parse_behind(['60', '15']), now=100.)
