"""HIL readiness remediation (2026-12-11, HIL_VALIDATION.md): stop acknowledgment deadlines in
the coordinator and the supervisor, explicit fault indications, supervisor restart state, and
the isolated hil_stop_only profile. Mocked ROS boundary only; no DDS, no vehicle services."""
import json

import pytest
from tier4_control_msgs.msg import IsStopped

from cuip_v2x_emergency_yield import heartbeat as hb
from cuip_v2x_emergency_yield import stop_supervision as ss
from cuip_v2x_emergency_yield.action_authority import (STOP, VELOCITY_LIMIT, ActionAuthority,
                                                       PROFILE_INTERFACES)
from cuip_v2x_emergency_yield.autoware_adapter import StopAckConfig
from cuip_v2x_emergency_yield.deployment import (HIL_PROFILE, HIL_STATION_ID, deployment_profile_refusal,
                                                 hil_isolation_refusal)
from cuip_v2x_emergency_yield.yield_supervisor import (Watchdog, WatchdogConfig, load_state,
                                                       state_record)
from types import SimpleNamespace as NS

from test_native_node import boundary  # noqa: F401 - fixture
from test_phase1_readiness import adapter, success  # noqa: F401 - fixture
from test_vehicle_deployment_hardening import PACKAGE, control_used, make, profile

ISOLATED = dict(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='147')


# ================================================================ coordinator adapter
def confirmed_stop(adapter):
    adapter.observe(IsStopped())
    adapter.request(True)
    adapter.clock[0] += .2
    adapter.client.future.finish(success())
    adapter.clock[0] += .1
    adapter.observe(IsStopped(data=True, requested_sources=['ours']))
    return adapter


def test_three_evidences_are_reported_separately(adapter):
    confirmed_stop(adapter)
    s = adapter.ack_status(adapter.clock[0])
    assert s['response_state'] == 'success' and s['response_latency_s'] == pytest.approx(.2)
    assert s['ownership_state'] == 'confirmed' and s['ownership_latency_s'] == pytest.approx(.3)
    assert s['own_source_in_gate'] is True and s['hold_confirmed'] and s['faults'] == []
    # Standstill is not part of the adapter evidence (the node adds it from localization).
    assert 'standstill' not in s


def test_stop_ownership_deadline_latches_a_fault_and_still_allows_a_stop_retry(adapter):
    adapter.observe(IsStopped())
    adapter.request(True)
    adapter.client.future.finish(success())          # the gate answered ...
    adapter.clock[0] += 1.5                           # ... but is_stopped never lists us
    adapter.poll()
    assert adapter.ownership_state == 'timeout' and 'stop_ownership_timeout' in adapter.faults
    assert not adapter.hold_confirmed and not adapter.release_path_ready
    adapter.request(True)                             # stopping stays allowed
    assert len(adapter.client.requests) == 2 and adapter.client.requests[-1].stop
    adapter.client.future.finish(success())
    adapter.observe(IsStopped(data=True, requested_sources=['ours']))
    assert not adapter.hold_confirmed                 # latched: confirmed ownership does not clear it
    adapter.clock[0] += 2.
    adapter.request(False)
    assert len(adapter.client.requests) == 2 and adapter.error.startswith('release refused')


def test_release_response_timeout_is_not_a_release(adapter):
    confirmed_stop(adapter)
    adapter.clock[0] += 2.
    adapter.request(False)
    assert adapter.client.requests[-1].stop is False
    adapter.clock[0] += 1.5
    adapter.poll()
    assert 'release_response_timeout' in adapter.faults and adapter.outcome_unknown
    adapter.observe(IsStopped())                      # even the gate dropping us is not trusted now
    assert not adapter.released
    assert adapter.ack_status()['automatic_release_blocked'] and adapter.unanswered_requests == 1


def test_release_ownership_deadline(adapter):
    confirmed_stop(adapter)
    adapter.clock[0] += 2.
    adapter.request(False)
    adapter.client.future.finish(success())
    adapter.clock[0] += 1.5
    adapter.poll()                                    # gate still lists us
    assert 'release_ownership_timeout' in adapter.faults and not adapter.released


def test_adopted_source_already_in_gate_is_confirmed_without_a_new_message(adapter):
    # Coordinator restart: the gate already lists our source; set_stop(true) changes nothing and
    # the publish-on-change gate sends no new is_stopped. Must not raise an ownership fault.
    adapter.observe(IsStopped(data=True, requested_sources=['ours']))
    adapter.request(True)
    adapter.client.future.finish(success())
    adapter.clock[0] += 3.
    adapter.poll()
    assert not adapter.faults and adapter.ownership_state == 'confirmed'
    assert adapter.ownership_basis == 'unchanged_gate_state' and adapter.hold_confirmed


def test_unchanged_state_that_does_not_match_still_times_out(adapter):
    adapter.observe(IsStopped(data=True, requested_sources=['other']))
    adapter.request(True)
    adapter.client.future.finish(success())
    adapter.clock[0] += 1.5
    adapter.poll()
    assert 'stop_ownership_timeout' in adapter.faults


def test_late_and_later_successes_never_clear_a_latched_fault(adapter):
    adapter.observe(IsStopped())
    adapter.request(True)
    late = adapter.client.future
    adapter.clock[0] += 1.5
    adapter.poll()
    late.finish(success())                                # late: recorded only
    adapter.observe(IsStopped(data=True, requested_sources=['ours']))
    adapter.clock[0] += 1.
    adapter.request(True)                                 # retry: success and confirmed ownership
    adapter.client.future.finish(success())
    adapter.observe(IsStopped(data=True, requested_sources=['ours']))
    assert adapter.response_state == 'success' and adapter.ownership_state == 'confirmed'
    assert 'stop_response_timeout' in adapter.faults and adapter.outcome_unknown
    assert not adapter.hold_confirmed and adapter.ack_status()['automatic_release_blocked']
    assert adapter.unanswered_requests == 0


def test_refused_stand_in_is_not_a_response(adapter):
    class Refused:
        refused = True
        def add_done_callback(self, cb): pass
    adapter.client.call_async = lambda request: Refused()
    adapter.request(True)
    assert adapter.future is None and adapter.response_state == 'refused' and not adapter.faults


@pytest.mark.parametrize('bad', [0., -1., 10.5, float('nan'), True])
def test_ack_config_is_bounded(bad):
    with pytest.raises(ValueError):
        StopAckConfig(response_timeout_s=bad)
    with pytest.raises(ValueError):
        StopAckConfig(ownership_timeout_s=bad)


# ================================================================ supervisor logic
def beat(w, now, mode=hb.WAITING, own_stop=True, pid=1, stop_fault='', seq=[0]):
    seq[0] += 1
    w.heartbeat(now, hb.encode(seq[0], mode, own_stop=own_stop, watchdog_stop_adopted=False, pid=pid,
                               stop_fault=stop_fault))


def watchdog(**kw):
    return Watchdog(WatchdogConfig(.5, 1., True, **kw))


def test_heartbeat_carries_stop_fault():
    d = hb.decode(hb.encode(1, hb.WAITING, own_stop=False, watchdog_stop_adopted=False, stop_fault='x'))
    assert d['stop_fault'] == 'x'
    legacy = json.loads(hb.encode(1, hb.IDLE, own_stop=False, watchdog_stop_adopted=False))
    legacy.pop('stop_fault')
    assert hb.decode(json.dumps(legacy))['stop_fault'] == ''


def test_supervisor_response_deadline_and_late_answer():
    w = watchdog()
    w.ack.begin(0., 1, True, w.gate_version)
    w.step(.5)
    assert not w.ack.faults
    w.step(1.2)
    assert 'stop_response_timeout' in w.ack.faults and w.ack.outcome_unknown and w.ack.pending is None
    assert w.ack.answered(2., 1, True, 'late') == 'late'
    assert w.ack.late[-1]['latency_s'] == 2. and w.ack.response_state == 'timeout'
    assert any('not trusted' in t for _, t in w.events + w.ack.events) or w.ack.late


def test_supervisor_ownership_deadline_and_confirmation():
    w = watchdog()
    w.gate([])
    w.ack.begin(0., 1, True, w.gate_version)
    w.ack.answered(.1, 1, True)
    w.step(1.)
    assert w.ack.ownership_state == 'awaiting'
    w.step(1.2)
    assert 'stop_ownership_timeout' in w.ack.faults
    w2 = watchdog()
    w2.gate([])
    w2.ack.begin(0., 1, True, w2.gate_version)
    w2.ack.answered(.1, 1, True)
    w2.gate([hb.WATCHDOG_SOURCE])
    w2.step(.2)
    assert w2.ack.ownership_state == 'confirmed' and not w2.ack.faults


def test_supervisor_matching_gate_state_confirms_and_unanswered_is_counted():
    w = watchdog()
    w.gate([hb.WATCHDOG_SOURCE])
    w.ack.begin(0., 1, True, w.gate_version)
    assert w.ack.unanswered() == 1
    w.ack.answered(.1, 1, True)
    w.step(2.)
    assert w.ack.ownership_state == 'confirmed' and not w.ack.faults and w.ack.unanswered() == 0
    w.ack.begin(3., 2, False, w.gate_version)
    w.step(4.5)                                           # timed out: still unanswered
    assert w.ack.unanswered() == 1
    w.ack.answered(5., 2, True)                           # late answer: no longer outstanding
    assert w.ack.unanswered() == 0 and 'release_response_timeout' in w.ack.faults


def test_supervisor_reset_refuses_with_unanswered_requests():
    text = (PACKAGE/'cuip_v2x_emergency_yield/yield_supervisor.py').read_text()
    body = text[text.index('def on_reset'):text.index('def request(self, stop)')]
    assert body.index('self.logic.ack.unanswered()') < body.index('self.logic.reset(')
    assert 'response.success = False' in body


def test_supervisor_invalid_response_is_unknown():
    w = watchdog()
    w.ack.begin(0., 1, False, 0)
    assert w.ack.answered(.1, 1, None, 'boom') == 'invalid'
    assert w.ack.outcome_unknown and 'stop_outcome_unknown' in w.ack.faults


def adopted_after_loss():
    """Loss latch, then the node is back with its own confirmed stop and the gate lists both."""
    w = watchdog()
    w.gate([])
    beat(w, 0.)
    w.step(1.)                                  # loss -> latched
    assert w.latched
    w.gate([hb.WATCHDOG_SOURCE, hb.YIELD_SOURCE])
    return w


def test_release_only_with_fresh_own_stop_and_the_nodes_source():
    w = adopted_after_loss()
    beat(w, 1.1, pid=2)
    assert w.step(1.2) is True                  # adoption hold not yet elapsed
    beat(w, 2.2, pid=2)
    assert w.step(2.3) is False and w.release_allowed(2.3)
    # Node source gone from the gate: release is no longer allowed.
    w.gate([hb.WATCHDOG_SOURCE])
    assert w.step(2.35) is None and 'release guard' in w.release_blocked
    # Heartbeat stale: no release either (and the loss latches again).
    w.gate([hb.WATCHDOG_SOURCE, hb.YIELD_SOURCE])
    assert w.step(4.) is True


def test_ack_fault_blocks_automatic_release_until_operator_reset():
    w = adopted_after_loss()
    beat(w, 1.1, pid=2)
    w.step(1.2)
    beat(w, 2.2, pid=2)
    assert w.step(2.3) is False                 # adopted: the node asks for the release
    w.ack.begin(2.3, 9, False, w.gate_version)
    beat(w, 3.2, pid=2)
    w.step(3.4)                                 # release response deadline missed
    assert 'release_response_timeout' in w.ack.faults
    beat(w, 3.5, pid=2)
    assert w.step(3.6) is None and 'acknowledgment fault' in w.release_blocked
    w.reset(3.7)
    assert not w.ack.faults and w.step(3.8) is False      # operator-commanded release
    w.gate([])
    w.step(3.9)
    assert not w.operator_release


def test_node_stop_fault_latches_the_watchdog_stop_once():
    w = watchdog()
    w.gate([])
    beat(w, 0., mode=hb.STOPPING, own_stop=False, stop_fault='stop_response_timeout')
    assert w.step(.1) is True and 'stop_response_timeout' in w.latch_reason
    w.reset(.2)
    beat(w, .3, mode=hb.STOPPING, own_stop=False, stop_fault='stop_response_timeout')
    assert w.step(.4) is None and not w.latched           # same (pid, fault): handled by the operator
    beat(w, .5, mode=hb.IDLE, own_stop=False, stop_fault='x')
    assert w.step(.6) is None                             # not protective: no stop


def test_node_state_is_unknown_until_the_first_heartbeat():
    w = watchdog()
    assert w.status(0.)['node_state'].startswith('unknown')
    beat(w, 0.)
    assert w.status(.1)['node_state'] == 'alive' and w.status(2.)['node_state'] == 'heartbeat lost'


def restored(mode, age=3.):
    record = state_record(dict(mode=mode, pid=7, seq=1), 1000.)
    return load_state(record, 1000.+age, 20.)


def test_restart_state_protective_and_silent_latches():
    w = watchdog()
    w.restore(*restored(hb.WAITING))
    w.gate([])
    assert w.step(0.) is None
    assert w.step(.6) is True and 'supervisor restarted' in w.latch_reason


def test_restart_state_same_process_is_not_a_restart_but_another_process_is():
    w = watchdog()
    w.restore(*restored(hb.WAITING))
    w.gate([])
    w.step(0.)
    beat(w, .1, pid=7)
    assert w.step(.2) is None and not w.latched
    w = watchdog()
    w.restore(*restored(hb.WAITING))
    w.gate([])
    w.step(0.)
    beat(w, .1, pid=8)
    assert w.step(.2) is True and 'process changed' in w.latch_reason


def test_restart_state_idle_stale_or_invalid_is_ignored():
    for state, note in (restored(hb.IDLE), restored(hb.WAITING, age=60.), load_state('nope', 0., 20.),
                        load_state(json.dumps(dict(mode='flying', wall_time=0.)), 0., 20.)):
        w = watchdog()
        w.restore(state, note)
        w.gate([])
        w.step(0.)
        assert w.step(1.) is None and not w.latched


# ================================================================ coordinator supervision
def test_supervisor_monitor():
    m = ss.SupervisorMonitor(3., 0.)
    assert m.fault(1.) == '' and m.fault(3.5) == ss.SUPERVISOR_NOT_SEEN and not m.usable_for_release(3.5)
    m.receive(4., json.dumps(dict(alarm=False, level='OK')))
    assert m.fault(5.) == '' and m.usable_for_release(5.)
    m.receive(5., json.dumps(dict(alarm=True)))
    assert m.fault(5.1) == ss.SUPERVISOR_ALARM and not m.usable_for_release(5.1)
    assert m.fault(9.) == ss.SUPERVISOR_LOST
    m.receive(9., 'not json')
    assert m.malformed == 1


def test_condition_faults():
    f = ss.condition_faults(stop_wanted=True, service_ready=False, supervisor_fault=ss.SUPERVISOR_LOST,
                            watchdog_in_gate=True, own_hold=True, autonomous=False, watchdog_enabled=True)
    assert f == [ss.STOP_SERVICE_UNAVAILABLE, ss.SUPERVISOR_LOST, ss.WATCHDOG_STOP_IN_GATE,
                 ss.OWN_STOP_WITHOUT_AUTONOMY]
    assert ss.condition_faults(stop_wanted=False, service_ready=True, supervisor_fault=ss.SUPERVISOR_LOST,
                               watchdog_in_gate=False, own_hold=False, autonomous=True,
                               watchdog_enabled=False) == []


# ================================================================ hil_stop_only profile
def hil(monkeypatch, boundary, env=ISOLATED, domain='env', **overrides):
    from rclpy.node import Node
    joined = int(env['ROS_DOMAIN_ID']) if domain == 'env' and env.get('ROS_DOMAIN_ID', '').isdigit() else domain
    if joined is None:
        monkeypatch.setattr(Node, 'context', property(lambda self: (_ for _ in ()).throw(RuntimeError('no context'))),
                            raising=False)
    else:
        monkeypatch.setattr(Node, 'context', property(lambda self: NS(get_domain_id=lambda: joined)), raising=False)
    for key in ('CYCLONEDDS_URI', 'FASTRTPS_DEFAULT_PROFILES_FILE', 'ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY'):
        monkeypatch.delenv(key, raising=False)
    for key, value in env.items():
        monkeypatch.setenv(key, value)
    return make(boundary, 'hil_stop_only.yaml', **overrides)


def test_hil_profile_grants_the_stop_only():
    assert PROFILE_INTERFACES[HIL_PROFILE] == frozenset((STOP,))
    a = ActionAuthority(HIL_PROFILE, True)
    assert a.permits(STOP) and not a.permits(VELOCITY_LIMIT)


def test_hil_node_has_a_stop_client_and_no_other_control_endpoint(monkeypatch, boundary):
    node = hil(monkeypatch, boundary)
    services, topics, requests, sent = control_used(boundary)
    assert services == {'/control/vehicle_cmd_gate/set_stop'} and topics == set() and requests == sent == 0
    assert node.action_authority.granted == frozenset((STOP,))
    assert node.adapter.config == StopAckConfig(1., 1.)


@pytest.mark.parametrize('env, text', [
    (dict(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='5'), 'operational domain 5'),
    (dict(ROS_LOCALHOST_ONLY='1'), 'ROS_DOMAIN_ID'),
    (dict(ROS_DOMAIN_ID='147'), 'ROS_LOCALHOST_ONLY'),
    (dict(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='147', CYCLONEDDS_URI='file:///vehicle.xml'), 'CYCLONEDDS_URI'),
    (dict(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='42'), 'ROS_DOMAIN_ID'),
])
def test_hil_node_refuses_outside_isolation(monkeypatch, boundary, env, text):
    with pytest.raises(ValueError, match=text):
        hil(monkeypatch, boundary, env=env)


@pytest.mark.parametrize('override, text', [
    ({'srm_topic': '/v2x/srm'}, 'srm_topic'), ({'bsm_topic': '/v2x/bsm'}, 'bsm_topic'),
    ({'monitored_station_ids': [19]}, 'monitored_station_ids'),
    ({'watchdog.enabled': False}, 'watchdog.enabled'),
    ({'move_over.enabled': True}, 'move_over.enabled'),
])
def test_hil_node_refuses_operational_inputs_and_lateral_features(monkeypatch, boundary, override, text):
    with pytest.raises(ValueError, match=text.replace('.', r'\.')):
        hil(monkeypatch, boundary, **override)


@pytest.mark.parametrize('joined', [5, 0, 42, None])
def test_hil_node_refuses_the_domain_actually_joined(monkeypatch, boundary, joined):
    # ROS_DOMAIN_ID says 147, but rclpy.init(domain_id=...) can join another domain.
    with pytest.raises(ValueError, match='joined DDS domain'):
        hil(monkeypatch, boundary, domain=joined)


def test_isolation_refusal_is_pure():
    assert hil_isolation_refusal(ISOLATED) == ''
    assert 'domain' in hil_isolation_refusal(dict(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='abc'))
    # Other profiles do not depend on the environment.
    assert deployment_profile_refusal(dict(deployment_profile='in_lane_stop', execute_actions=True),
                                      dict(ROS_DOMAIN_ID='5')) == ''


def test_hil_release_requires_a_live_supervisor(monkeypatch, boundary):
    node = hil(monkeypatch, boundary)
    assert not node.supervisor_allows_release()
    node.supervisor.receive(__import__('time').monotonic(), json.dumps(dict(alarm=False)))
    assert node.supervisor_allows_release()
    node.supervisor.receive(__import__('time').monotonic(), json.dumps(dict(alarm=True)))
    assert not node.supervisor_allows_release()


def test_development_profile_keeps_release_without_supervisor_status(boundary):
    node = make(boundary, None, execute_actions=True)
    assert node.action_authority.profile == '' and node.supervisor_allows_release()


def test_faults_are_published_and_named(monkeypatch, boundary):
    node = hil(monkeypatch, boundary)
    node.adapter.faults['stop_response_timeout'] = dict(since=1., detail='fixture')
    node.adapter.outcome_unknown = True
    node.tick()
    msg = json.loads(boundary.pubs[ss.FAULT_TOPIC][-1].data)
    assert 'stop_response_timeout' in msg['faults'] and msg['automatic_release_blocked']
    st = json.loads(boundary.pubs['/v2x/emergency_yield/status'][-1].data)
    assert 'stop_response_timeout' in st['faults']
    assert st['stop_acknowledgment']['standstill']['source'] == 'localization'
    assert set(st['supervisor']) >= {'alive', 'alarm', 'node_state'}
    # No new diagnostic names: the faults topic is not /diagnostics.
    assert '/diagnostics' not in boundary.pubs


# ================================================================ reviewed files
def test_production_in_lane_profile_is_unchanged_by_the_hil_profile():
    prod, hil_p = profile('vehicle_in_lane_stop.yaml'), profile('hil_stop_only.yaml')
    assert prod['deployment_profile'] == 'in_lane_stop' and 'stop_ack' not in prod
    assert set(prod['watchdog']) == {'enabled', 'timeout_s', 'adopt_hold_s', 'respawn_delay_s', 'source',
                                     'heartbeat_topic'}
    differ = {k for k in set(prod) | set(hil_p) if prod.get(k) != hil_p.get(k)}
    assert differ == {'deployment_profile', 'srm_topic', 'bsm_topic', 'station_id', 'monitored_station_ids',
                      'stop_ack', 'watchdog'}
    assert hil_p['monitored_station_ids'] == [HIL_STATION_ID] == [hil_p['station_id']]
    assert {k: v for k, v in hil_p['watchdog'].items() if k in prod['watchdog']} == prod['watchdog']


def test_vehicle_launch_has_no_hil_mode():
    text = (PACKAGE/'launch/vehicle.launch.py').read_text()
    assert 'hil_stop_only' not in text and 'authorize_hil' not in text


def load_hil_launch():
    import importlib.util
    spec = importlib.util.spec_from_file_location('hil_launch', PACKAGE/'launch/hil_stop_only.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_hil_launch_refuses_before_starting():
    pytest.importorskip('launch')
    module = load_hil_launch()
    params = profile('hil_stop_only.yaml')
    assert module.refusal('hil_stop_only', ISOLATED, params) == ''
    assert 'authorize_hil' in module.refusal('', ISOLATED, params)
    assert 'operational domain 5' in module.refusal('hil_stop_only', dict(ISOLATED, ROS_DOMAIN_ID='5'), params)
    assert 'srm_topic' in module.refusal('hil_stop_only', ISOLATED, dict(params, srm_topic='/v2x/srm'))
    assert 'changed' in module.refusal('hil_stop_only', ISOLATED, dict(params, execute_actions=False))


def test_new_test_module_is_registered():
    assert 'test/test_hil_stop_acknowledgment.py' in (PACKAGE/'CMakeLists.txt').read_text()


# ---- H2 session finding F2(b) (2026-12-22): a timed-out STOP request settled by trusted gate evidence
def _timed_out_request(stop, gate_before=()):
    """A watchdog whose request (stop or release) timed out without any response."""
    w = watchdog()
    w.gate(list(gate_before))
    w.ack.begin(0., 1, stop, w.gate_version)
    w.step(1.5)                                           # > response_timeout_s 1.0
    assert w.ack.unanswered() == 1 and w.ack.response_state == 'timeout'
    return w


def test_f2b_timed_out_stop_settled_by_newer_gate_evidence_allows_the_reset():
    w = _timed_out_request(True)
    w.gate([hb.WATCHDOG_SOURCE])                          # newer trusted observation lists the watchdog source
    w.step(1.6)
    assert w.ack.unanswered() == 0
    status = w.ack.status(1.6)
    assert status['unanswered_requests'] == 0 and len(status['resolved_by_gate']) == 1
    assert status['resolved_by_gate'][0]['stop'] is True
    assert 'stop_response_timeout' in w.ack.faults and w.ack.outcome_unknown   # fault stays until R1
    assert any('resolved_by_gate' in text for _, text in w.events)
    assert w.reset(2.) is False and not w.ack.faults      # the operator reset (R1) now proceeds and clears it
    assert w.ack.answered(3., 1, True) == 'late' and len(w.ack.late) == 1     # a late answer is only recorded


def test_f2b_timed_out_stop_without_gate_evidence_still_refuses_the_reset():
    w = _timed_out_request(True)
    w.gate([])                                            # newer observation, watchdog source absent
    w.step(1.6)
    w.gate_invalidate('test: publisher replaced')         # unknown / untrusted gate state never settles
    w.step(1.7)
    w.ack.settle_by_gate(1.7, w.gate_own, w.gate_version)
    assert w.ack.unanswered() == 1 and w.ack.status(1.7)['resolved_by_gate'] == []


def test_f2b_timed_out_release_is_never_settled_by_gate_evidence():
    w = _timed_out_request(False, gate_before=[hb.WATCHDOG_SOURCE])
    w.gate([])                                            # the release even looks applied
    w.gate([hb.WATCHDOG_SOURCE])                          # and the source present again: still no settlement
    w.step(1.6)
    assert w.ack.unanswered() == 1 and w.ack.status(1.6)['resolved_by_gate'] == []


def test_f2b_gate_observation_older_than_the_request_does_not_settle_it():
    w = _timed_out_request(True, gate_before=[hb.WATCHDOG_SOURCE])   # only an observation from before the request
    w.ack.settle_by_gate(1.6, w.gate_own, w.gate_version)
    w.step(1.6)
    assert w.gate_own is True and w.ack.unanswered() == 1


def test_f2b_supervisor_reset_settles_by_gate_before_counting_unanswered():
    text = (PACKAGE/'cuip_v2x_emergency_yield/yield_supervisor.py').read_text()
    body = text[text.index('def on_reset'):text.index('def request(self, stop)')]
    assert body.index('settle_by_gate(') < body.index('self.logic.ack.unanswered()') < body.index('self.logic.reset(')
