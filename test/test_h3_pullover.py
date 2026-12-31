"""H3 (in-lane yield at 6 m/s, vehicle_hil_h3) and PULLOVER (native pull-over, vehicle_hil_pullover): the profiles
and their invariants, the approval stage set, the V3 fix (supervisor latch / operator alarms block every release),
automatic disarm after an automatic release, Y6 only while armed, the PULLOVER route gate, the departure-length
target rule, the speed-limited map tool, the per-profile run analysis thresholds and the station's FIFO / log.
Pure logic and mocked ROS boundaries only; the bench is tools/bench/h3_bench.py, the simulation
validation/h3_pullover_20261229.
"""
import json
import os
import re
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from types import SimpleNamespace as NS

import pytest
import yaml

from cuip_v2x_emergency_yield import action_authority as aa
from cuip_v2x_emergency_yield import deployment as dep
from cuip_v2x_emergency_yield import hil_safety as hs
from cuip_v2x_emergency_yield import hil_test_station as st
from cuip_v2x_emergency_yield import status_split as ss
from cuip_v2x_emergency_yield.arch_c_node import ArchCNodeMixin
from cuip_v2x_emergency_yield.shoulder_search import SearchConfig, ShoulderSearch
from cuip_v2x_emergency_yield.stop_supervision import SupervisorMonitor

from test_arch_c import ISOLATED, NOT_APPROVED, XM1_APPROVAL, XM1_ENV, _approval, _dbw_ok, _FakeLog, _host
from test_h2b import _enabled
from test_shoulder_search import limits, motion, snapshot
from test_vehicle_deployment_hardening import PACKAGE

sys.path.insert(0, os.path.join(PACKAGE, 'tools'))
import h2b_run_analysis as RA  # noqa: E402
import make_speed_limited_map as MSL  # noqa: E402

GROUPS = ('watchdog', 'arming', 'h2', 'context_alarm', 'native_pull_over', 'pull_over', 'move_over', 'multilane',
          'oncoming', 'pullover', 'status', 'dbw_interlock', 'simulation', 'ev_classifier')
SIM_ENV = {'ROS_DOMAIN_ID': '42'}


@pytest.fixture(autouse=True)
def _not_approved_by_default(monkeypatch):
    _approval(monkeypatch, **NOT_APPROVED)


def params(name):
    with open(os.path.join(PACKAGE, 'config', name)) as f:
        raw = yaml.safe_load(f)['/**']['ros__parameters']
    flat = dict(raw)
    for group in GROUPS:
        for k, v in (raw.get(group) or {}).items():
            flat[f'{group}.{k}'] = v
    flat.setdefault('watchdog.stop_service', '/control/vehicle_cmd_gate/set_stop')
    return raw, flat


def h3():
    return params('vehicle_hil_h3.yaml')


def pullover():
    return params('vehicle_hil_pullover.yaml')


def _diff(a, b):
    keys = set(a) | set(b)
    return {k: (a.get(k, '<absent>'), b.get(k, '<absent>')) for k in keys
            if a.get(k, '<absent>') != b.get(k, '<absent>') and k not in GROUPS}


# ================================================================ profiles
def test_h3_differs_from_h2b_exactly_in_the_reviewed_keys():
    _, h2b = params('vehicle_hil_h2b.yaml')
    _, flat = h3()
    assert _diff(h2b, flat) == {
        'deployment_profile': ('vehicle_hil_h2b', 'vehicle_hil_h3'),
        'h2.max_speed_mps': (3.5, 7.0),
        'arming.disarm_after_release': ('<absent>', True),
        'context_alarm.only_while_armed': ('<absent>', True),
        'watchdog.state_file': ('/tmp/cuip_v2x_emergency_yield_vehicle_hil_h2b_supervisor_state.json',
                                '/tmp/cuip_v2x_emergency_yield_vehicle_hil_h3_supervisor_state.json'),
    }
    text = open(os.path.join(PACKAGE, 'config', 'vehicle_hil_h3.yaml')).read()
    assert 'REQUIRES VEHICLE TEAM REVIEW — not deployable until approved' in text


def test_pullover_keeps_the_h2b_safety_layers_and_sets_the_pullover_keys():
    _, h2b = params('vehicle_hil_h2b.yaml')
    _, flat = pullover()
    diff = _diff(h2b, flat)
    for key in ('dbw_interlock.require', 'arming.require_autonomous', 'hil_trigger_without_autonomous',
                'watchdog.enabled', 'arming.enabled', 'arming.window_s', 'context_alarm.enabled',
                'dbw_interlock.enabled', 'h2.max_speed_mps'):
        assert key not in diff, (key, diff.get(key))
    assert flat['h2.max_speed_mps'] == 3.5 and flat['deployment_profile'] == dep.VEHICLE_HIL_PULLOVER_PROFILE
    for key, value in dep.PULLOVER_NATIVE_SETTINGS.items():
        assert flat[key] is value, key
    assert flat['arming.disarm_after_release'] is True and flat['context_alarm.only_while_armed'] is True
    # 10 m departure rule + 1.5 m target allowance (vehicle team decision 2026-12-30): the setting is the floor.
    assert flat['pull_over.departure_length_m'] == dep.PULLOVER_MIN_DEPARTURE_M == 10.0
    assert flat['pull_over.departure_refinement_m'] == 1.5
    # Turn-in clearance gated on the smoothed trajectory only (same decision); 0.30 m kept.
    assert flat['native_pull_over.pull_in_path_clearance_gate'] is False
    # Return clearance: same rule; shoulder sampled every 0.5 m (decision 2026-12-30, second).
    assert flat['native_pull_over.return_path_clearance_gate'] is False
    assert flat['pull_over.sample_interval_m'] == dep.PULLOVER_MAX_SAMPLE_INTERVAL_M == 0.5
    # Return path: doubled-back tail at the mission goal dropped within 2.0 m (decision 2026-12-30, sixth).
    assert flat['native_pull_over.return_goal_tail_reach_m'] == dep.PULLOVER_MAX_RETURN_GOAL_TAIL_M == 2.0
    # Return trajectory clearance 0.29 m in PULLOVER only (decision 2026-12-30, seventh).
    assert flat['native_pull_over.return_trajectory_clearance_m'] == dep.PULLOVER_RETURN_TRAJECTORY_CLEARANCE_M == .29
    assert flat['pull_over.maneuver_sweep_margin_m'] + flat['pull_over.localization_uncertainty_m'] >= .30 - 1e-9
    assert flat['pull_over.target_position_fraction'] == 1.0
    assert flat['pull_over.localization_uncertainty_m'] == dep.PULLOVER_MIN_LOCALIZATION_M == .1


def test_pullover_localization_budget_may_be_zero_only_in_simulation():
    _, flat = pullover()
    sim = dict(flat, **{'simulation.planning_simulator': True, 'pull_over.localization_uncertainty_m': 0.})
    assert dep.deployment_profile_refusal(sim, SIM_ENV) == ''
    bad = dict(sim, **{'pull_over.localization_uncertainty_m': -.1})
    assert 'pull_over.localization_uncertainty_m' in dep.deployment_profile_refusal(bad, SIM_ENV)


@pytest.mark.parametrize('loader', [h3, pullover])
def test_new_profiles_pass_their_invariants_on_an_isolated_bench_and_in_simulation(loader):
    _, flat = loader()
    for check in (dep.deployment_profile_refusal, dep.vehicle_hil_refusal, dep.supervisor_vehicle_hil_refusal):
        assert check(flat, ISOLATED) == '', check
    sim = dict(flat, **{'simulation.planning_simulator': True})
    for check in (dep.deployment_profile_refusal, dep.vehicle_hil_refusal, dep.supervisor_vehicle_hil_refusal):
        assert check(sim, SIM_ENV) == '', (check, check(sim, SIM_ENV))
    # Not in simulation mode, the planning-simulator domain is not isolated.
    assert dep.vehicle_hil_refusal(flat, SIM_ENV)


@pytest.mark.parametrize('loader,key,value,expect', [
    (h3, 'h2.max_speed_mps', 7.1, 'h2.max_speed_mps'),
    (h3, 'arming.disarm_after_release', False, 'arming.disarm_after_release'),
    (h3, 'context_alarm.only_while_armed', False, 'context_alarm.only_while_armed'),
    (h3, 'dbw_interlock.require', 'disabled', 'dbw_interlock.require'),
    (h3, 'arming.require_autonomous', False, 'arming.require_autonomous'),
    (pullover, 'h2.max_speed_mps', 3.6, 'h2.max_speed_mps'),
    (pullover, 'native_pull_over.dry_run', True, 'native_pull_over.dry_run'),
    (pullover, 'native_pull_over.auto_resume_after_pass', False, 'native_pull_over.auto_resume_after_pass'),
    (pullover, 'pullover.enabled', False, 'pullover.enabled'),
    (pullover, 'pull_over.enabled', True, 'pull_over.enabled'),
    (pullover, 'pull_over.departure_length_m', 9.9, 'pull_over.departure_length_m'),
    (pullover, 'native_pull_over.pull_in_path_clearance_gate', True, 'native_pull_over.pull_in_path_clearance_gate'),
    (h3, 'native_pull_over.pull_in_path_clearance_gate', False, 'native_pull_over.pull_in_path_clearance_gate'),
    (pullover, 'native_pull_over.return_path_clearance_gate', True, 'native_pull_over.return_path_clearance_gate'),
    (h3, 'native_pull_over.return_path_clearance_gate', False, 'native_pull_over.return_path_clearance_gate'),
    (pullover, 'native_pull_over.return_goal_tail_reach_m', 2.01, 'native_pull_over.return_goal_tail_reach_m'),
    (pullover, 'native_pull_over.return_goal_tail_reach_m', 0.0, 'native_pull_over.return_goal_tail_reach_m'),
    (pullover, 'native_pull_over.return_goal_tail_reach_m', None, 'native_pull_over.return_goal_tail_reach_m'),
    (pullover, 'native_pull_over.return_goal_tail_reach_m', True, 'native_pull_over.return_goal_tail_reach_m'),
    (pullover, 'native_pull_over.return_goal_tail_reach_m', float('nan'), 'native_pull_over.return_goal_tail_reach_m'),
    (h3, 'native_pull_over.return_goal_tail_reach_m', 2.0, 'native_pull_over.return_goal_tail_reach_m'),
    (h3, 'native_pull_over.return_goal_tail_reach_m', 0.5, 'native_pull_over.return_goal_tail_reach_m'),
    (pullover, 'pull_over.sample_interval_m', 2.0, 'pull_over.sample_interval_m'),
    (pullover, 'native_pull_over.return_trajectory_clearance_m', 0.28, 'native_pull_over.return_trajectory_clearance_m'),
    (pullover, 'native_pull_over.return_trajectory_clearance_m', 0.0, 'native_pull_over.return_trajectory_clearance_m'),
    (pullover, 'native_pull_over.return_trajectory_clearance_m', True, 'native_pull_over.return_trajectory_clearance_m'),
    (h3, 'native_pull_over.return_trajectory_clearance_m', 0.29, 'native_pull_over.return_trajectory_clearance_m'),
    (pullover, 'pull_over.sample_interval_m', 0.0, 'pull_over.sample_interval_m'),
    (pullover, 'pull_over.sample_interval_m', None, 'pull_over.sample_interval_m'),
    (pullover, 'pull_over.departure_length_m', 0.0, 'pull_over.departure_length_m'),
    (pullover, 'watchdog.enabled', False, 'watchdog.enabled'),
    (pullover, 'pull_over.localization_uncertainty_m', 0.0, 'pull_over.localization_uncertainty_m'),
    (pullover, 'pull_over.localization_uncertainty_m', None, 'pull_over.localization_uncertainty_m'),
    (pullover, 'dbw_interlock.require', 'disabled', 'dbw_interlock.require'),
])
def test_new_profiles_refuse_weakened_settings(loader, key, value, expect):
    _, flat = loader()
    text = dep.deployment_profile_refusal(dict(flat, **{key: value}), ISOLATED)
    assert text and expect in text, text


@pytest.mark.parametrize('key', ['arming.disarm_after_release', 'context_alarm.only_while_armed',
                                 'simulation.planning_simulator'])
def test_other_profiles_refuse_the_h3_pullover_keys(key):
    _, h2b = params('vehicle_hil_h2b.yaml')
    assert key in dep.deployment_profile_refusal(dict(h2b, **{key: True}), ISOLATED)
    text = dep.deployment_profile_refusal({'deployment_profile': '', 'execute_actions': False, key: True}, ISOLATED)
    assert key in text


def test_supervisor_lock_limits_per_profile():
    _, flat = h3()
    assert dep.supervisor_vehicle_hil_refusal(dict(flat, **{'h2.max_speed_mps': 7.0}), ISOLATED) == ''
    assert 'h2.max_speed_mps' in dep.supervisor_vehicle_hil_refusal(dict(flat, **{'h2.max_speed_mps': 7.5}),
                                                                    ISOLATED)
    _, flat = pullover()
    assert 'h2.max_speed_mps' in dep.supervisor_vehicle_hil_refusal(dict(flat, **{'h2.max_speed_mps': 4.0}),
                                                                    ISOLATED)


def test_simulation_isolation_rules():
    p = dep.VEHICLE_HIL_PULLOVER_PROFILE
    assert dep.simulation_isolation_refusal({'ROS_DOMAIN_ID': '42'}, profile=p) == ''
    assert dep.simulation_isolation_refusal({'ROS_DOMAIN_ID': '42', 'ROS_LOCALHOST_ONLY': '1'}, profile=p) == ''
    for env, part in (({'ROS_DOMAIN_ID': '5'}, 'operational domain 5'),
                      ({}, 'DDS domain'),
                      ({'ROS_DOMAIN_ID': '300'}, 'DDS domain'),
                      ({'ROS_DOMAIN_ID': '42', 'CYCLONEDDS_URI': 'file:///x.xml'}, 'CYCLONEDDS_URI'),
                      ({'ROS_DOMAIN_ID': '42', 'FASTRTPS_DEFAULT_PROFILES_FILE': '/x'}, 'FASTRTPS')):
        assert part in dep.simulation_isolation_refusal(env, profile=p), env
    assert 'only for' in dep.simulation_isolation_refusal({'ROS_DOMAIN_ID': '42'},
                                                          profile=dep.VEHICLE_HIL_H2B_PROFILE)


def test_approved_mode_never_runs_in_simulation(monkeypatch):
    _host(monkeypatch)
    _approval(monkeypatch, **dict(XM1_APPROVAL, APPROVED_STAGE=('H3', 'PULLOVER')))
    for profile in dep.VEHICLE_HIL_SIM_PROFILES:
        assert dep.vehicle_hil_domain_refusal(5, XM1_ENV, profile=profile) == ''
        text = dep.vehicle_hil_domain_refusal(5, XM1_ENV, profile=profile, simulation=True)
        assert 'planning-simulator mode' in text
        assert 'planning-simulator mode' in dep.vehicle_hil_isolation_refusal(XM1_ENV, profile, simulation=True)


def test_launch_files_refuse_without_authorization_and_expose_simulation():
    import importlib.util
    for name, loader in (('vehicle_hil_h3', h3), ('vehicle_hil_pullover', pullover)):
        spec = importlib.util.spec_from_file_location(name, os.path.join(PACKAGE, 'launch', name + '.launch.py'))
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        raw, _ = loader()
        assert mod.PROFILE == name
        assert 'authorize_hil' in mod.refusal('vehicle_hil_h2b', ISOLATED, raw)
        assert mod.refusal(mod.PROFILE, ISOLATED, raw) == ''
        assert mod.refusal(mod.PROFILE, {}, raw) != ''
        text = open(os.path.join(PACKAGE, 'launch', name + '.launch.py')).read()
        assert "'simulation'" in text and 'planning_simulator' in text


def test_action_authority_per_profile():
    assert aa.PROFILE_INTERFACES[dep.VEHICLE_HIL_H3_PROFILE] == frozenset((aa.STOP,))
    assert aa.PROFILE_INTERFACES[dep.VEHICLE_HIL_PULLOVER_PROFILE] == frozenset((aa.STOP, aa.ROUTE, aa.ENGAGE))
    assert aa.PROFILE_INTERFACES[dep.VEHICLE_HIL_H2B_PROFILE] == frozenset((aa.STOP,))


def test_pullover_profile_skips_the_simulation_clock_requirement_only_for_itself():
    _, flat = pullover()
    assert dep.startup_refusal(flat, False) == ''
    assert dep.startup_refusal(dict(flat, deployment_profile='vehicle_hil_h2b'), False) != ''


# ================================================================ approval stage set
@pytest.mark.parametrize('value,expect', [
    ('H2', ('H2',)), ('H2b', ('H2b',)), (('H3', 'PULLOVER'), ('H3', 'PULLOVER')), (('H3',), ('H3',)),
    ('', None), (' H3', None), ((), None), (('H3', 'H3'), None), (('H3', ''), None), (['H3'], None),
    (('H3', 5), None), (None, None), (5, None), ({'H3'}, None)])
def test_approved_stages(value, expect):
    assert dep.approved_stages(value) == expect


def test_stage_set_lets_each_profile_accept_only_its_own_stage(monkeypatch):
    _host(monkeypatch)
    _approval(monkeypatch, **dict(XM1_APPROVAL, APPROVED_STAGE=('H3', 'PULLOVER')))
    assert dep.vehicle_hil_approved_refusal(XM1_ENV, profile=dep.VEHICLE_HIL_H3_PROFILE) == ''
    assert dep.vehicle_hil_approved_refusal(XM1_ENV, profile=dep.VEHICLE_HIL_PULLOVER_PROFILE) == ''
    for profile in (dep.VEHICLE_HIL_H2B_PROFILE, dep.VEHICLE_HIL_PROFILE):
        text = dep.vehicle_hil_approved_refusal(XM1_ENV, profile=profile)
        assert 'this profile accepts only APPROVED_STAGE' in text, (profile, text)
    _approval(monkeypatch, **dict(XM1_APPROVAL, APPROVED_STAGE='H3'))
    assert dep.vehicle_hil_approved_refusal(XM1_ENV, profile=dep.VEHICLE_HIL_H3_PROFILE) == ''
    assert 'accepts only' in dep.vehicle_hil_approved_refusal(XM1_ENV, profile=dep.VEHICLE_HIL_PULLOVER_PROFILE)
    _approval(monkeypatch, **dict(XM1_APPROVAL, APPROVED_STAGE='H2b'))      # backward compatible: a string
    assert dep.vehicle_hil_approved_refusal(XM1_ENV, profile=dep.VEHICLE_HIL_H2B_PROFILE) == ''


@pytest.mark.parametrize('bad', [('H3', 'H3'), (), ['H3', 'PULLOVER'], ('H3', '')])
def test_malformed_stage_set_is_refused(monkeypatch, bad):
    _host(monkeypatch)
    _approval(monkeypatch, **dict(XM1_APPROVAL, APPROVED_STAGE=bad))
    assert 'APPROVED_STAGE' in dep.vehicle_hil_approved_refusal(XM1_ENV, profile=dep.VEHICLE_HIL_H3_PROFILE)


# ================================================================ V3: supervisor latch / operator alarms
def _sup(status=None, heartbeat=None, window=0., now=100.):
    m = SupervisorMonitor(2., 0., heartbeat_window_s=window)
    if status is not None:
        m.receive(now, json.dumps(status))
    if heartbeat is not None:
        m.receive_heartbeat(now, json.dumps(heartbeat))
    return m


OK_STATUS = dict(alarm=False, latch_reason=None, operator_alarms=[], node_state='alive')
OK_HB = dict(seq=1, pid=7, alarm=False, stop_path_ready=True, operator_alarms=[])


@pytest.mark.parametrize('status,expect', [
    (OK_STATUS, ''),
    (dict(OK_STATUS, operator_alarms=None), ''),
    ({'alarm': False}, ''),
    (dict(OK_STATUS, operator_alarms=['h2_speed_lock']), 'supervisor operator alarms: h2_speed_lock'),
    (dict(OK_STATUS, operator_alarms=['b', 'a']), 'supervisor operator alarms: a, b'),
    (dict(OK_STATUS, operator_alarms='h2_speed_lock'), 'operator_alarms malformed'),
    (dict(OK_STATUS, operator_alarms=[1]), 'operator_alarms malformed'),
    (dict(OK_STATUS, alarm=True, latch_reason='coordinator lost'), 'supervisor watchdog latched: coordinator lost'),
    (dict(OK_STATUS, latch_reason='x'), 'supervisor latch reason set: x'),
])
def test_v3_release_block_from_the_supervisor_status(status, expect):
    m = _sup(status)
    got = m.release_block(100.5)
    assert (got == '' if expect == '' else expect in got), got
    assert m.usable_for_release(100.5) is (expect == '')


def test_v3_release_block_when_unseen_or_stale():
    assert _sup().release_block(1.) == 'supervisor status not seen'
    m = _sup(OK_STATUS)
    assert m.release_block(101.9) == '' and 'stale' in m.release_block(102.5)


@pytest.mark.parametrize('hb,expect', [
    (OK_HB, ''),
    (dict(OK_HB, operator_alarms=['h2_speed_lock']), 'heartbeat operator alarms: h2_speed_lock'),
    (dict(OK_HB, operator_alarms=7), 'heartbeat operator_alarms malformed'),
    (dict(OK_HB, alarm=True), 'Y2'),
    (dict(OK_HB, stop_path_ready=False), 'Y2'),
    (None, 'Y2'),
])
def test_v3_release_block_from_the_y2_heartbeat(hb, expect):
    m = _sup(OK_STATUS, hb, window=.5)
    got = m.release_block(100.2)
    assert (got == '' if expect == '' else expect in got), got


def test_v3_release_blockers_list_names_the_supervisor():
    full = dict(hil_safety=dict(supervisor_release_block='supervisor operator alarms: h2_speed_lock'))
    assert 'supervisor: supervisor operator alarms: h2_speed_lock' in ss.release_blockers(full)
    assert not any(b.startswith('supervisor:') for b in ss.release_blockers(dict(hil_safety={})))


def test_v3_node_release_gate_uses_the_new_rule():
    from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
    sup = _sup(dict(OK_STATUS, operator_alarms=['h2_speed_lock']), now=time.monotonic())
    fake = NS(action_authority=aa.ActionAuthority('vehicle_hil_h3', True), p={'watchdog.enabled': True},
              supervisor=sup)
    assert EmergencyYieldNode.supervisor_allows_release(fake) is False
    sup.receive(time.monotonic(), json.dumps(OK_STATUS))
    assert EmergencyYieldNode.supervisor_allows_release(fake) is True


# ================================================================ coordinator: auto-disarm, Y6, route gate
class _Coord(ArchCNodeMixin):
    def __init__(self, disarm_after_release=True, only_while_armed=True, native_active=False, watchdog=True,
                 supervisor_status=OK_STATUS):
        now = time.monotonic()
        self.arming = hs.Arming(300.)
        self.h2 = hs.H2Lock(7.)
        self.h2.observe(now, 6.)
        self.context_alarm = hs.ContextAlarm()
        self.dbw = hs.DbwInterlock(.5, require=hs.DBW_REQUIRE_ENABLED)
        _enabled(self.dbw, now)
        self.encounter_armed = False
        self.disarm_after_release = disarm_after_release
        self.context_only_while_armed = only_while_armed
        self.disarm_pending = False
        self.last_auto_disarm = None
        self.route_block_last = ''
        self.log = _FakeLog()
        self.adapter = NS(released=False, outcome_unknown=False, dispatch_blocked=None, future=None, faults=set(),
                          own_hold=False)
        self.native = NS(policy=NS(active=native_active, owns_maneuver=native_active))
        self.faults = []
        self.actions_inhibited = False
        self.ego = NS(twist=NS(twist=NS(linear=NS(x=6., y=0.))))
        self.supervisor = _sup(supervisor_status, now=now)
        self.p = {'watchdog.enabled': watchdog, hs.ARMING_REQUIRE_AUTONOMOUS: True,
                  hs.DBW_REQUIRE: hs.DBW_REQUIRE_ENABLED}
        self._fresh = dict(localization=True, trajectory=True, route=True)

    def autonomous(self):
        return True

    def context_freshness(self, now):
        return dict(self._fresh)

    def get_logger(self):
        return self.log

    def arm(self):
        self.arch_c_tick(time.monotonic())             # context inputs seen fresh
        now = time.monotonic()
        ok, msg = self.arming.arm(now, self.arm_refusal(now))
        assert ok, msg


def test_auto_disarm_after_our_automatic_release():
    c = _Coord()
    c.arm()
    assert c.arch_c_dispatch_block(True) == '' and c.encounter_armed
    c.arch_c_tick(time.monotonic())
    assert c.arming.armed(time.monotonic())
    c.adapter.released = True                       # our release observed in the gate
    c.arch_c_tick(time.monotonic())
    assert not c.arming.armed(time.monotonic()) and not c.encounter_armed
    assert c.arming.last_disarm == 'automatic release: encounter complete'
    assert c.last_auto_disarm['was_armed'] is True
    assert any('arming window closed' in line for line in c.log.lines)
    # Route end afterwards: no context alarm latches (unarmed, only_while_armed).
    c.adapter.released = False
    c._fresh['route'] = False
    c.arch_c_tick(time.monotonic())
    assert c.arch_c_alarms() == []


def test_without_the_flag_nothing_disarms_and_route_end_latches_while_armed():
    c = _Coord(disarm_after_release=False, only_while_armed=False)
    c.arm()
    c.arch_c_dispatch_block(True)
    c.arch_c_tick(time.monotonic())
    c.adapter.released = True
    c.arch_c_tick(time.monotonic())
    assert c.arming.armed(time.monotonic())
    c._fresh['route'] = False
    c.arch_c_tick(time.monotonic())
    assert hs.CONTEXT_LOST['route'] in c.arch_c_alarms()


def test_auto_disarm_waits_for_the_native_lifecycle_then_closes():
    c = _Coord(native_active=True)
    c.arm()
    c.arch_c_dispatch_block(True)
    c.adapter.released = True
    c.arch_c_tick(time.monotonic())
    assert c.disarm_pending and c.arming.armed(time.monotonic())   # the return still needs the window
    c.adapter.released = False
    c.native.policy.active = False
    c.arch_c_tick(time.monotonic())
    assert not c.disarm_pending and not c.arming.armed(time.monotonic())


def test_a_new_stop_cancels_a_pending_auto_disarm():
    c = _Coord(native_active=True)
    c.arm()
    c.arch_c_dispatch_block(True)
    c.adapter.released = True
    c.arch_c_tick(time.monotonic())
    assert c.disarm_pending
    c.adapter.released = False
    assert c.arch_c_dispatch_block(True) == ''
    assert not c.disarm_pending


def test_unarmed_release_does_not_disarm():
    c = _Coord()
    c.adapter.released = True
    c.arch_c_tick(time.monotonic())
    assert not c.disarm_pending and c.last_auto_disarm is None


def test_context_alarm_only_while_armed():
    a = hs.ContextAlarm()
    assert a.update(1., dict(localization=True, trajectory=True, route=True)) == []
    assert a.update(2., dict(localization=True, trajectory=True, route=False), latch=False) == []
    assert a.latched == {} and a.fresh['route'] is False
    assert a.update(3., dict(localization=True, trajectory=True, route=True), latch=True) == []
    assert a.update(4., dict(localization=True, trajectory=True, route=False), latch=True) == [hs.CONTEXT_LOST['route']]


def test_arm_refusal_names_the_supervisor_operator_alarm():
    c = _Coord(supervisor_status=dict(OK_STATUS, operator_alarms=['h2_speed_lock']))
    assert 'supervisor not usable: supervisor operator alarms: h2_speed_lock' in c.arm_refusal(time.monotonic())


def test_route_gate_needs_window_locks_dbw_supervisor_and_no_alarm():
    c = _Coord()
    assert 'not armed' in c.arch_c_route_block('route')
    c.arm()
    assert c.arch_c_route_block('route') == ''
    c.supervisor.receive(time.monotonic(), json.dumps(dict(OK_STATUS, operator_alarms=['h2_speed_lock'])))
    assert 'supervisor operator alarms: h2_speed_lock' in c.arch_c_route_block('engage')
    assert any('native engage request refused by the Arch C gate' in line for line in c.log.lines)
    c.supervisor.receive(time.monotonic(), json.dumps(OK_STATUS))
    _dbw_ok(c.dbw, time.monotonic())                     # takeover
    assert 'DBW interlock' in c.arch_c_route_block('route')
    _enabled(c.dbw, time.monotonic())
    c.h2.observe(time.monotonic(), 7.5)
    assert 'H2 lock' in c.arch_c_route_block('route')


def test_native_bridge_gate_only_where_arming_exists():
    from cuip_v2x_emergency_yield.native_bridge import NativeBridge
    assert NativeBridge.arch_c_ok(NS(node=NS(arming=None)), 'route') is True
    blocked = NS(node=NS(arming=object(), arch_c_route_block=lambda kind: 'not armed'))
    assert NativeBridge.arch_c_ok(blocked, 'route') is False
    free = NS(node=NS(arming=object(), arch_c_route_block=lambda kind: ''))
    assert NativeBridge.arch_c_ok(free, 'engage') is True


# ================================================================ departure-length target rule
def test_departure_rule_keeps_the_target_far_enough_from_the_shoulder_end():
    # Shoulder 10: road stations 100..190 (90 m).
    base = ShoulderSearch(snapshot(), SearchConfig(target_position_fraction=1.)).evaluate(
        route_ids=[1, 2], ego=(0., 0., 0., 3.), goal=(490., 0.), motion=motion(), limits=limits(), obstacles=[])
    ruled = ShoulderSearch(snapshot(), SearchConfig(target_position_fraction=1., departure_length_m=32.,
                                                    departure_refinement_m=5.)).evaluate(
        route_ids=[1, 2], ego=(0., 0., 0., 3.), goal=(490., 0.), motion=motion(), limits=limits(), obstacles=[])
    x_base, x_ruled = base['selected']['target']['x'], ruled['selected']['target']['x']
    assert 190. - x_ruled >= 37. - 1e-6 > 190. - x_base
    row = ruled['selected']
    assert row['departure_length_m'] == 32. and row['departure_rejected_samples'] > 0


def test_departure_rule_refuses_a_too_short_shoulder():
    r = ShoulderSearch(snapshot(), SearchConfig(departure_length_m=88.)).evaluate(
        route_ids=[1, 2], ego=(0., 0., 0., 3.), goal=(490., 0.), motion=motion(), limits=limits(), obstacles=[])
    assert r['selected'] is None
    assert 'insufficient_departure_length' in r['candidates'][0]['rejection_reasons']


def test_departure_rule_keeps_the_return_before_the_mission_goal():
    # Goal on road 1 at x=150: the return must fit before it, not only before the shoulder end (190).
    def run(**kw):
        return ShoulderSearch(snapshot(), SearchConfig(target_position_fraction=1., **kw)).evaluate(
            route_ids=[1], ego=(0., 0., 0., 3.), goal=(150., 0.), motion=motion(), limits=limits(), obstacles=[])
    free = run()
    ruled = run(departure_length_m=32., departure_refinement_m=5.)
    assert free['selected']['target']['x'] > 113.
    assert ruled['selected']['target']['x'] <= 150. - 37. + 1e-6
    assert run(departure_length_m=45.)['selected'] is None


@pytest.mark.parametrize('key,value', [('departure_length_m', -1.), ('departure_length_m', float('nan')),
                                       ('departure_refinement_m', -0.1), ('departure_length_m', True)])
def test_departure_config_fails_closed(key, value):
    with pytest.raises(ValueError):
        SearchConfig(**{key: value})


def test_refined_goal_departure_check():
    from cuip_v2x_emergency_yield.native_bridge import NativeBridge
    shoulder = dict(center=[[100., -3.5], [190., -3.5]])
    bridge = NS(node=NS(search_config=SearchConfig(departure_length_m=32.)))
    pose = lambda x: dict(position=dict(x=x, y=-3.5, z=0.))   # noqa: E731
    assert NativeBridge.departure_ok(bridge, pose(150.), shoulder) is True
    assert bridge.last_departure_check == dict(remaining_m=40., required_m=32.)
    assert NativeBridge.departure_ok(bridge, pose(160.), shoulder) is False
    goal = NS(data=lambda: {'goal_pose': {'position': {'x': 170., 'y': 0., 'z': 0.}}})
    near = NS(node=bridge.node, policy=NS(mission=goal))
    assert NativeBridge.departure_ok(near, pose(150.), shoulder) is False       # 40 m of shoulder, 20.3 m to goal
    assert near.last_departure_check['to_mission_goal_m'] == pytest.approx(20.3, abs=.01)
    far = NS(node=bridge.node, policy=NS(mission=NS(data=lambda: {'goal_pose': {'position': {'x': 400., 'y': 0.}}})))
    assert NativeBridge.departure_ok(far, pose(150.), shoulder) is True
    off = NS(node=NS(search_config=SearchConfig()))
    assert NativeBridge.departure_ok(off, pose(189.), shoulder) is True


# ================================================================ map tool
OSM = """<?xml version='1.0' encoding='UTF-8'?>
<osm version="0.6">
  <relation id="1"><tag k="type" v="lanelet" /><tag k="subtype" v="road" /><tag k="speed_limit" v="30" /></relation>
  <relation id="2"><tag k="type" v="lanelet" /><tag k="subtype" v="road_shoulder" /></relation>
  <relation id="3"><tag k="type" v="regulatory_element" /><tag k="speed_limit" v="50" /></relation>
  <relation id="4"><tag k="type" v="lanelet" /><tag k="speed_limit" v="22" /></relation>
</osm>
"""


def _src(tmp_path):
    src = tmp_path / 'map'
    src.mkdir()
    (src / 'lanelet2_map.osm').write_text(OSM)
    (src / 'map_projector_info.yaml').write_text('projector_type: TransverseMercator\n')
    (src / 'pointcloud_map.pcd').write_text('pcd')
    return src


def test_speed_limited_map(tmp_path):
    src = _src(tmp_path)
    out = tmp_path / 'map_22'
    r = MSL.make(str(src), str(out), 22)
    assert (r['total'], r['changed'], r['added']) == (3, 1, 1)
    root = ET.parse(out / 'lanelet2_map.osm').getroot()
    limits_ = {rel.get('id'): {t.get('k'): t.get('v') for t in rel.findall('tag')}.get('speed_limit')
               for rel in root.findall('relation')}
    assert limits_ == {'1': '22', '2': '22', '3': '50', '4': '22'}
    assert os.path.islink(out / 'pointcloud_map.pcd') and os.readlink(out / 'pointcloud_map.pcd') == \
        str(src / 'pointcloud_map.pcd')
    assert (out / 'map_projector_info.yaml').read_text().startswith('projector_type')
    note = (out / 'SPEED_LIMIT_MAP.txt').read_text()
    assert 'speed_limit_kmh: 22' in note and 'source_sha256' in note
    assert (src / 'lanelet2_map.osm').read_text() == OSM                       # source untouched


def test_speed_limited_map_refusals(tmp_path):
    src = _src(tmp_path)
    with pytest.raises(ValueError):
        MSL.make(str(src), str(src / 'inside'), 10)
    with pytest.raises(ValueError):
        MSL.make(str(src), str(tmp_path / 'o'), 0)
    MSL.make(str(src), str(tmp_path / 'o'), 10)
    with pytest.raises(FileExistsError):
        MSL.make(str(src), str(tmp_path / 'o'), 10)
    MSL.make(str(src), str(tmp_path / 'o'), 10.5, force=True)
    assert 'speed_limit_kmh: 10.5' in (tmp_path / 'o' / 'SPEED_LIMIT_MAP.txt').read_text()
    assert MSL.main([str(tmp_path / 'missing'), str(tmp_path / 'x'), '--kmh', '10']) == 1


# ================================================================ analysis thresholds
def test_run_analysis_thresholds_per_profile():
    assert RA.CRITERIA['vehicle_hil_h2b'] == dict(decel_onset_max_s=2., stop_distance_max_m=15., hold_motion_max_m=.2)
    assert RA.CRITERIA['vehicle_hil_h3'] == dict(decel_onset_max_s=2., stop_distance_max_m=30., hold_motion_max_m=.2)
    out = RA.analyze(dict(_topics=[]), profile='vehicle_hil_h3')
    assert out['profile'] == 'vehicle_hil_h3' and out['criteria']['stop_distance_max_m'] == 30.
    assert out['result'] == 'FAIL'                                              # no run: never a PASS
    h3_tool = os.path.join(PACKAGE, 'tools', 'h3_run_analysis.py')
    assert "default_profile='vehicle_hil_h3'" in open(h3_tool).read()


# ================================================================ station: banner, FIFO, log
def test_station_banner_per_stage():
    on = dict(verdict=hs.H2B_ENABLED)
    assert st.mode_banner(True, on) == 'H2b — DBW ENABLED — vehicle moving'
    assert st.mode_banner(True, on, 'H3') == 'H3 — DBW ENABLED — vehicle moving'
    assert st.mode_banner(True, on, 'PULLOVER') == 'PULLOVER — DBW ENABLED — vehicle moving'
    assert st.mode_banner(True, dict(verdict=hs.H2B_TAKEOVER), 'H3') == 'H3 — ' + hs.H2B_TAKEOVER


def test_station_result_log_and_fifo(tmp_path):
    import queue
    log = st.ResultLog(str(tmp_path / 'station.log'))
    log.write('{"ok": true, "command": "status"}')
    log.close()
    line = (tmp_path / 'station.log').read_text().strip()
    assert line.endswith('{"ok": true, "command": "status"}') and line[:4].isdigit() and 'Z ' in line
    fifo = str(tmp_path / 'cmd')
    q = queue.Queue()
    st.fifo_reader(fifo, q)
    for cmd in ('status', 'arm'):
        with open(fifo, 'w') as f:
            f.write(cmd + '\n')
        assert q.get(timeout=3) == cmd
    plain = tmp_path / 'plain'
    plain.write_text('x')
    with pytest.raises(SystemExit):
        st.fifo_reader(str(plain), q)


def test_operator_scripts_are_installed_and_executable():
    cmake = open(os.path.join(PACKAGE, 'CMakeLists.txt')).read()
    for name in ('s', 'start_session.sh', 'v_auto.sh', 'end_run.sh', 'cleanup.sh'):
        path = os.path.join(PACKAGE, 'tools', 'vehicle', name)
        assert os.access(path, os.X_OK), name
        assert f'tools/vehicle/{name}' in cmake, name
        assert subprocess.run(['bash', '-n', path]).returncode == 0, name
    for name in ('make_speed_limited_map.py', 'make_split_map.py', 'h3_run_analysis.py'):
        assert f'tools/{name}' in cmake, name
        assert os.access(os.path.join(PACKAGE, 'tools', name), os.X_OK), name
    for name in ('H3_SESSION_COMMANDS.md', 'PULLOVER_SESSION_COMMANDS.md'):
        assert name in cmake and os.path.isfile(os.path.join(PACKAGE, name)), name


def test_start_session_refuses_an_unknown_profile():
    r = subprocess.run(['bash', os.path.join(PACKAGE, 'tools', 'vehicle', 'start_session.sh'), 'vehicle_hil_x'],
                       capture_output=True, text=True)
    assert r.returncode == 2 and 'usage' in r.stderr


def test_s_without_station_exits_3(tmp_path):
    env = dict(os.environ, V2X_PROFILE='vehicle_hil_nosuch')
    r = subprocess.run([os.path.join(PACKAGE, 'tools', 'vehicle', 's'), 'status'], capture_output=True, text=True,
                       env=env)
    assert r.returncode == 3 and 'no station FIFO' in r.stderr


def test_structural_approval_check_accepts_a_stage_tuple_of_literals(tmp_path, monkeypatch):
    """The approval commit for ('H3', 'PULLOVER') changes only the approval file and its test: the unchanged
    structural test must accept a tuple of string literals for APPROVED_STAGE, and nothing else."""
    import test_arch_c as mod
    src = open(mod.APPROVAL_FILE).read()
    good = tmp_path / 'good.py'
    good.write_text(re.sub(r"APPROVED_STAGE = .*", "APPROVED_STAGE = ('H3', 'PULLOVER')", src))
    monkeypatch.setattr(mod, 'APPROVAL_FILE', str(good))
    mod.test_approval_file_holds_exactly_the_allowed_literal_assignments()
    for bad_value in ("('H3', STAGE)", "('H3', 'H3')", "()", "('H3',) + ('PULLOVER',)", "['H3']"):
        bad = tmp_path / 'bad.py'
        bad.write_text(re.sub(r"APPROVED_STAGE = .*", 'APPROVED_STAGE = ' + bad_value, src))
        monkeypatch.setattr(mod, 'APPROVAL_FILE', str(bad))
        with pytest.raises(AssertionError):
            mod.test_approval_file_holds_exactly_the_allowed_literal_assignments()
