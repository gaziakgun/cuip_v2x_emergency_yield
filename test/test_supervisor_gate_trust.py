"""Supervisor trust in the command gate's is_stopped (2026-12-14, HIL_VALIDATION.md §1.5).

Before: YieldSupervisor.on_gate applied every is_stopped message from any publisher. A second
(stale or foreign) publisher could confirm the watchdog's ownership or, by listing the yield node's
source, authorize the watchdog release and the adoption. Now the coordinator's rules apply: a
single trusted publisher (non-zero GID, RELIABLE, TRANSIENT_LOCAL), consistent messages, and an
unknown state when the publisher disappears, is duplicated or is replaced. Unknown state never
confirms, never releases, and is never reported as a held stop. Mocked ROS boundary only.
"""
from types import SimpleNamespace as NS

import pytest
from tier4_control_msgs.msg import IsStopped

from cuip_v2x_emergency_yield import heartbeat as hb
from cuip_v2x_emergency_yield import stop_supervision as ss
from cuip_v2x_emergency_yield.yield_supervisor import Watchdog, WatchdogConfig, trusted_endpoint

from test_f5_retry_deadline import Coordinator, Supervisor, adapter  # noqa: F401 - fixture
from test_vehicle_deployment_hardening import PACKAGE

W, Y = hb.WATCHDOG_SOURCE, hb.YIELD_SOURCE
GATE, OTHER = (1,)*16, (2,)*16                   # publisher GIDs
RELIABLE, BEST_EFFORT, TRANSIENT_LOCAL, VOLATILE = 'reliable', 'best_effort', 'transient_local', 'volatile'


def endpoint(gid=GATE, reliability=RELIABLE, durability=TRANSIENT_LOCAL):
    return NS(endpoint_gid=list(gid), qos_profile=NS(reliability=reliability, durability=durability))


def trusted(*endpoints):
    return trusted_endpoint(list(endpoints), RELIABLE, TRANSIENT_LOCAL)


# ================================================================ publisher identity
def test_trusted_endpoint_is_the_coordinators_rule():
    assert trusted(endpoint()) == GATE
    assert trusted() is None                                         # disappeared
    assert trusted(endpoint(), endpoint(OTHER)) is None              # duplicate publisher
    assert trusted(endpoint((0,)*16)) is None                        # no identity
    assert trusted(endpoint(reliability=BEST_EFFORT)) is None
    assert trusted(endpoint(durability=VOLATILE)) is None


def watchdog():
    w = Watchdog(WatchdogConfig(.5, 1., True, 1., 1.))
    assert w.gate_message(False, [], GATE)
    return w


def msg(w, sources, gid=GATE, data=None):
    return w.gate_message(bool(sources) if data is None else data, sources, gid)


def test_unknown_before_the_first_trusted_message():
    w = Watchdog(WatchdogConfig(.5, 1., True, 1., 1.))
    assert w.gate_own is None and w.gate_yield is None and not w.gate_seen
    assert w.status(0.)['gate_watchdog_source'] is None


@pytest.mark.parametrize('data, sources', [(False, [W]), (True, []), (True, [W, W])])
def test_inconsistent_message_is_rejected_and_makes_the_state_unknown(data, sources):
    w = watchdog()
    assert msg(w, [W])
    assert not w.gate_message(data, sources, GATE)
    assert w.gate_own is None and w.gate_yield is None and 'inconsistent' in w.gate_invalid


# ================================================================ ownership acknowledgment
def test_duplicate_publisher_listing_the_watchdog_source_never_confirms_ownership():
    w = watchdog()
    w.ack.begin(0., 1, True, w.gate_version)
    w.ack.answered(.05, 1, True)
    assert not msg(w, [W], gid=None)                 # two publishers on is_stopped at receipt
    w.step(.5)
    assert w.ack.ownership_state == 'awaiting'
    w.step(1.051)
    assert 'stop_ownership_timeout' in w.ack.faults and w.ack.ownership_state == 'timeout'


def test_unchanged_state_confirmation_needs_a_trusted_current_state():
    # Publish-on-change gate: a request that changes nothing is confirmed by the current state,
    # but only while that state is trusted.
    w = watchdog()
    assert msg(w, [W])
    w.gate_session(None)                             # duplicate appears: state unknown
    w.ack.begin(0., 1, True, w.gate_version)
    w.ack.answered(.05, 1, True)
    w.step(1.06)
    assert 'stop_ownership_timeout' in w.ack.faults


def test_message_from_a_replacement_publisher_after_the_request_confirms():
    w = watchdog()
    w.ack.begin(0., 1, True, w.gate_version)
    w.ack.answered(.05, 1, True)
    w.gate_session(OTHER)                            # gate restarted: new publisher
    assert w.gate_own is None and 'replaced' in w.gate_invalid
    assert msg(w, [W], gid=OTHER)                    # the new gate applied our request
    w.step(.3)
    assert w.ack.ownership_state == 'confirmed' and not w.ack.faults


# ================================================================ release and adoption
def latched_and_held(pid=1):
    """Heartbeat loss latched the watchdog stop; the gate lists the watchdog source (confirmed)."""
    w = watchdog()
    w.heartbeat(0., hb.encode(1, hb.WAITING, own_stop=False, watchdog_stop_adopted=False, pid=pid))
    assert w.step(.6) is True and w.latched
    w.ack.begin(.6, 1, True, w.gate_version)
    w.ack.answered(.62, 1, True)
    assert msg(w, [W])
    w.step(.65)
    assert w.ack.ownership_state == 'confirmed'
    return w


def node_back(w, t, pid=2):
    w.heartbeat(t, hb.encode(int(t*10), hb.WAITING, own_stop=True, watchdog_stop_adopted=False, pid=pid))


def test_duplicate_publisher_listing_the_yield_source_cannot_authorize_adoption_or_release():
    w = latched_and_held()
    assert not msg(w, [W, Y], gid=None)              # foreign publisher claims the node's source
    t = 1.
    while t < 4.:
        node_back(w, t)
        assert w.step(t) is True                     # never adopted, never released
        t += .1
    assert w.latched and w.adopt_since is None and not w.release_allowed(t)
    assert w.status(t)['gate_state_unknown']


def test_duplicate_publisher_after_adoption_blocks_the_release():
    w = latched_and_held()
    assert msg(w, [W, Y])
    for k in range(13):                              # 1.3 s with the node's own stop: adopted
        node_back(w, 1.+k*.1)
        w.step(1.+k*.1)
    assert not w.latched
    w.gate_session(None)                             # duplicate publisher before the release
    node_back(w, 2.35)
    assert w.step(2.4) is None and 'gate state unknown' in w.release_blocked
    assert not w.release_allowed(2.4) and w.gate_own is None


def test_operator_release_waits_for_a_trusted_gate_state():
    w = latched_and_held()
    w.reset(1.)
    w.gate_session(None)                             # publisher disappeared
    assert w.step(1.1) is None and w.operator_release
    assert msg(w, [W], gid=GATE)                     # trusted state again (same gate)
    assert w.step(1.2) is False                      # now the operator-commanded release


def test_stale_state_is_not_reused_after_the_duplicate_disappears():
    w = latched_and_held()
    assert msg(w, [W, Y])
    w.gate_session(None)                             # duplicate present
    w.gate_session(GATE)                             # duplicate gone; the gate sends nothing new
    assert w.gate_own is None and w.gate_yield is None
    node_back(w, 1.)
    assert w.step(1.05) is True and not w.release_allowed(1.05)


def test_publisher_disappearance_makes_the_state_unknown():
    w = latched_and_held()
    w.gate_session(None)
    assert w.gate_own is None and 'disappeared' in w.gate_invalid
    assert w.status(1.)['gate_watchdog_source'] is None


# ================================================================ representation
def test_stop_is_reported_held_only_with_a_trusted_listing():
    w = latched_and_held()
    assert w.status(1.)['message'].startswith('stop held')
    w.gate_session(None)
    m = w.status(1.)['message']
    assert m.startswith('stop requested, NOT confirmed') and 'disappeared' in m
    assert w.status(1.)['level'] == 'ERROR'


def test_exhausted_supervisor_retries_stay_faulted_and_are_never_reported_held():
    w = Watchdog(WatchdogConfig(.5, 1., True, 1., 1.))
    w.gate_message(False, [], GATE)
    s = Supervisor(w, latency=.05)                   # answers, never lists the watchdog source
    w.heartbeat(s.now, hb.encode(1, hb.WAITING, own_stop=False, watchdog_stop_adopted=False, pid=1))
    s.run(60.)
    st = w.status(s.now)
    assert st['stop_acknowledgment']['retry_blocked'] == ss.RETRY_EXHAUSTED
    assert [f['name'] for f in st['stop_acknowledgment']['faults']] == ['stop_ownership_timeout']
    assert st['level'] == 'ERROR' and st['alarm'] and st['message'].startswith('stop requested, NOT confirmed')
    assert st['stop_acknowledgment']['ownership_state'] == 'timeout' and not st['gate_watchdog_source']
    # A late listing is reported as held in the gate, but the fault stays latched.
    w.gate_message(True, [W], GATE)
    st = w.status(s.now)
    assert st['message'].startswith('stop held') and st['stop_acknowledgment']['faults']
    assert not w.release_allowed(s.now)


def test_exhausted_coordinator_retries_stay_faulted_and_unconfirmed(adapter):  # noqa: F811
    Coordinator(adapter, latency=.05).run(60.)
    s = adapter.ack_status()
    assert s['retry_blocked'] == ss.RETRY_EXHAUSTED and s['faults'] and s['automatic_release_blocked']
    assert s['ownership_state'] == 'timeout' and not s['hold_confirmed'] and s['own_source_in_gate'] is False
    adapter.invalidate_status()
    s = adapter.ack_status()
    assert s['own_source_in_gate'] is None and not s['hold_confirmed']


# ================================================================ gate restart and the F5 re-arm
def test_supervisor_gate_restart_rearms_the_exhausted_retry_budget():
    w = Watchdog(WatchdogConfig(.5, 1., True, 1., 1.))
    w.gate_message(False, [], GATE)
    s = Supervisor(w, latency=.05)
    w.heartbeat(s.now, hb.encode(1, hb.WAITING, own_stop=False, watchdog_stop_adopted=False, pid=1))
    s.run(60.)
    assert w.ack.blocked == ss.RETRY_EXHAUSTED
    w.gate_message(True, [W], GATE)                  # late listing by the old gate
    n = len(s.sent)
    w.gate_session(None)                             # the old gate's publisher disappears ...
    w.gate_session(OTHER)
    assert w.gate_message(False, [], OTHER)          # ... the new gate starts empty
    s.run(1.)
    assert len(s.sent) == n+1 and w.ack.faults       # the stop is reasserted, the fault stays


def test_coordinator_gate_restart_seen_as_publisher_change_rearms(adapter):  # noqa: F811
    c = Coordinator(adapter, latency=.05)
    c.run(60.)
    adapter.observe(IsStopped(data=True, requested_sources=['ours']))     # late listing
    n = len(c.sent)
    adapter.invalidate_status()                      # the node sees the publisher change first
    adapter.observe(IsStopped())                     # then the new gate's empty map
    assert adapter.fault_retries == 0
    c.run(1.)
    assert len(c.sent) == n+1 and adapter.faults


# ================================================================ node wiring
def test_supervisor_node_uses_the_trusted_gate_path():
    text = (PACKAGE/'cuip_v2x_emergency_yield/yield_supervisor.py').read_text()
    on_gate = text[text.index('        def on_gate(self, msg):'):text.index('        def on_reset')]
    assert 'self.logic.gate_message(msg.data, msg.requested_sources, self.gate_endpoint()' in on_gate
    assert 'self.logic.gate(' not in on_gate
    tick = text[text.index('        def tick(self):'):text.index('        def publish_diag')]
    assert tick.index('self.logic.gate_session(self.gate_endpoint())') < tick.index('self.logic.step(now)')
    endpoint_fn = text[text.index('        def gate_endpoint(self):'):text.index('        def on_gate')]
    assert 'ReliabilityPolicy.RELIABLE, DurabilityPolicy.TRANSIENT_LOCAL' in endpoint_fn


def test_new_test_module_is_registered():
    assert 'test/test_supervisor_gate_trust.py' in (PACKAGE/'CMakeLists.txt').read_text()
