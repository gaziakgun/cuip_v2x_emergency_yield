"""Finding F5 (HIL_VALIDATION.md §11.2, §12): a set_stop retry must never reset or extend an
outstanding acknowledgment deadline. Deterministic fake-clock regression tests of the coordinator
adapter (driven like emergency_yield_node: request every 0.1 s tick) and of the supervisor
(driven like YieldSupervisor.tick: every 0.05 s). Mocked ROS boundary only; no DDS.

Before the fix the 1 s retry at request+1.0 s came before the ownership deadline at
response+1.0 s and restarted it, so the fault came up to one retry period late (H1b run6 T5:
2.096 s). Here the deadline is asserted for every tick phase and response latency.
"""
import math

import pytest
from tier4_control_msgs.msg import IsStopped
from types import SimpleNamespace as NS

from cuip_v2x_emergency_yield import heartbeat as hb
from cuip_v2x_emergency_yield import stop_supervision as ss
from cuip_v2x_emergency_yield.autoware_adapter import AutowareAdapter
from cuip_v2x_emergency_yield.yield_supervisor import Watchdog, WatchdogConfig

from test_vehicle_deployment_hardening import PACKAGE

DEADLINE = 1.
NODE_TICK = .1          # control_update_rate_hz 10 (hil_stop_only.yaml)
SUP_TICK = .05          # YieldSupervisor timer
EPS = 1e-9


def ok():
    return NS(status=NS(success=True, message='fixture'))


# ================================================================ coordinator adapter
class Future:
    def __init__(self):
        self.callback = self.value = None

    def add_done_callback(self, callback):
        self.callback = callback

    def result(self):
        return self.value

    def finish(self, value):
        self.value = value
        self.callback(self)


class Client:
    def __init__(self):
        self.requests, self.futures, self.ready = [], [], True

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.requests.append(request)
        self.futures.append(Future())
        return self.futures[-1]


@pytest.fixture
def adapter(monkeypatch):
    clock = [100.]
    monkeypatch.setattr('cuip_v2x_emergency_yield.autoware_adapter.time.monotonic', lambda: clock[0])
    client = Client()
    a = AutowareAdapter(NS(create_client=lambda *args: client), '/fixture/set_stop', 'ours')
    a.clock, a.client = clock, client
    a.observe(IsStopped())               # the gate lists nobody
    return a


class Coordinator:
    """The node's use of the adapter: poll every tick, then request(stop); responses are
    delivered by the fixture `latency` after the request; the gate publishes is_stopped only if
    `listing`. Every request and every fault is recorded with its fake time."""

    def __init__(self, a, latency=.2, listing=False, phase=0.):
        self.a, self.latency, self.listing = a, latency, listing
        self.t0 = a.clock[0]+phase
        a.clock[0] = self.t0
        self.sent = []                   # (time, stop)
        self.due = []                    # (time, future)
        self.fault_time = {}

    def run(self, seconds, stop=True, tick=NODE_TICK, step=.001):
        """Advance in `step`; the node ticks every `tick`; responses arrive at their time."""
        a = self.a
        end = a.clock[0]+seconds
        next_tick = a.clock[0]
        while a.clock[0] < end-EPS:
            now = a.clock[0]
            for item in [d for d in self.due if d[0] <= now+EPS]:
                self.due.remove(item)
                if self.latency is not None:
                    item[1].finish(ok())
                    if self.listing:
                        a.observe(IsStopped(data=True, requested_sources=['ours']))
            if now >= next_tick-EPS:
                next_tick += tick
                a.poll(now)
                before = len(a.client.requests)
                a.request(stop)
                if len(a.client.requests) > before:
                    self.sent.append((now, a.client.requests[-1].stop))
                    if self.latency is not None:
                        self.due.append((now+self.latency, a.client.futures[-1]))
            for name in a.faults:
                self.fault_time.setdefault(name, now)
            a.clock[0] = round(now+step, 9)


@pytest.mark.parametrize('latency', [.001, .05, .2, .5, .9, .95])
@pytest.mark.parametrize('phase', [0., .013, .037, .05, .071, .099])
def test_coordinator_ownership_fault_is_never_late(adapter, latency, phase):
    """T5 at unit level: the gate answers but never lists the source."""
    c = Coordinator(adapter, latency=latency, phase=phase)
    c.run(1.)                                   # well inside both deadlines: one request only
    assert len(c.sent) == 1 and adapter.ownership_state == 'awaiting'
    c.run(2.)
    t_req = c.sent[0][0]
    t_resp = t_req+latency
    fault = c.fault_time['stop_ownership_timeout']
    # Latched at the first poll after response+1.0 s: never earlier, at most one tick later.
    assert DEADLINE < fault-t_resp <= DEADLINE+NODE_TICK+.002, (fault-t_resp, c.sent)
    # The only request before the fault is the original one: no retry restarted the deadline.
    assert [t for t, _ in c.sent if t < fault] == [t_req]
    assert adapter.faults['stop_ownership_timeout']['since'] == pytest.approx(fault, abs=.002)


def test_coordinator_retry_at_request_plus_interval_is_blocked_by_the_ownership_deadline(adapter):
    adapter.request(True)
    adapter.clock[0] += .2
    adapter.client.futures[-1].finish(ok())     # response at +0.2: ownership deadline +1.2
    adapter.clock[0] += .8+.001                 # +1.001: retry interval elapsed
    adapter.request(True)
    assert len(adapter.client.requests) == 1
    assert adapter.retry_blocked == ss.RETRY_OWNERSHIP and adapter.ownership_state == 'awaiting'
    adapter.clock[0] = 100.+1.2                 # exactly response+1.0: not yet (strictly later)
    adapter.request(True)
    assert not adapter.faults and len(adapter.client.requests) == 1
    adapter.clock[0] += .001
    adapter.request(True)                       # deadline first, then the protective retry
    assert 'stop_ownership_timeout' in adapter.faults
    assert adapter.faults['stop_ownership_timeout']['since'] == pytest.approx(101.201)
    assert len(adapter.client.requests) == 2 and adapter.fault_retries == 1


def test_coordinator_delayed_response_just_inside_the_response_deadline(adapter):
    c = Coordinator(adapter, latency=.999)
    c.run(3.5)
    t_req = c.sent[0][0]
    assert 'stop_response_timeout' not in adapter.faults
    fault = c.fault_time['stop_ownership_timeout']
    assert DEADLINE < fault-(t_req+.999) <= DEADLINE+NODE_TICK+.002
    assert [t for t, _ in c.sent if t < fault] == [t_req]


def test_coordinator_response_after_its_deadline_is_late_untrusted_and_bounded(adapter):
    adapter.request(True)
    first = adapter.client.futures[-1]
    adapter.clock[0] += 1.
    adapter.request(True)                       # exactly the deadline: still pending, no retry
    assert len(adapter.client.requests) == 1 and adapter.retry_blocked == ss.RETRY_PENDING
    adapter.clock[0] += .001
    adapter.request(True)                       # response timeout, then one protective retry
    assert 'stop_response_timeout' in adapter.faults and adapter.outcome_unknown
    assert len(adapter.client.requests) == 2 and adapter.unanswered_requests == 2
    first.finish(ok())                          # the late answer
    assert adapter.late_responses[-1]['latency_s'] == pytest.approx(1.001)
    assert adapter.outcome_unknown and 'stop_response_timeout' in adapter.faults
    adapter.client.futures[-1].finish(ok())     # the retry succeeds ...
    adapter.observe(IsStopped(data=True, requested_sources=['ours']))   # ... and is acknowledged
    assert adapter.ownership_state == 'confirmed'
    assert not adapter.hold_confirmed and adapter.ack_status()['automatic_release_blocked']
    adapter.clock[0] += 5.
    adapter.request(False)
    assert adapter.client.requests[-1].stop is True and adapter.error.startswith('release refused')


def test_coordinator_frozen_gate_does_not_accumulate_requests(adapter):
    c = Coordinator(adapter, latency=None)      # the gate never answers
    c.run(30.)
    assert len(c.sent) == ss.RETRY_POLICY.max_unanswered == adapter.unanswered_requests
    assert adapter.retry_blocked == ss.RETRY_UNANSWERED
    assert 'stop_response_timeout' in adapter.faults
    # Two answers come in late: one new protective request is allowed again.
    for f in adapter.client.futures:
        f.finish(ok())
    assert adapter.unanswered_requests == 0 and len(adapter.late_responses) == 2
    c.latency = .1
    c.run(5.)
    assert len(c.sent) > 2 and adapter.outcome_unknown and 'stop_response_timeout' in adapter.faults


def test_coordinator_repeated_ownership_failures_are_bounded_and_rate_limited(adapter):
    c = Coordinator(adapter, latency=.05)       # answers, never lists
    c.run(60.)
    first_fault = c.fault_time['stop_ownership_timeout']
    retries = [t for t, _ in c.sent if t >= first_fault]
    assert len(retries) == ss.RETRY_POLICY.max_fault_retries == adapter.fault_retries
    assert all(stop for _, stop in c.sent)
    gaps = [b-a for (a, _), (b, _) in zip(c.sent, c.sent[1:])]
    # Each retry waits for its own response and ownership deadline (>= 1.05 s here).
    assert min(gaps) >= DEADLINE+.05-EPS, gaps
    assert adapter.retry_blocked == ss.RETRY_EXHAUSTED
    # The fault keeps its first time; the latch is never refreshed or cleared by retries.
    assert adapter.faults['stop_ownership_timeout']['since'] == pytest.approx(first_fault, abs=.002)
    assert set(adapter.faults) == {'stop_ownership_timeout'}
    assert not adapter.hold_confirmed and not adapter.release_path_ready


def test_coordinator_late_ownership_and_rearm_by_gate_evidence(adapter):
    c = Coordinator(adapter, latency=.05)
    c.run(60.)
    assert adapter.retry_blocked == ss.RETRY_EXHAUSTED
    n = len(c.sent)
    # Late ownership acknowledgment: the gate lists the source after all.
    adapter.observe(IsStopped(data=True, requested_sources=['ours']))
    assert 'stop_ownership_timeout' in adapter.faults and not adapter.hold_confirmed
    c.run(3.)
    assert len(c.sent) == n                     # listed: nothing to retry
    # Gate restart: the source is dropped. That is new evidence: retries are armed again.
    adapter.observe(IsStopped())
    assert adapter.fault_retries == 0
    c.run(1.)                                   # one retry (its own deadline runs ~1.05 s)
    assert len(c.sent) == n+1 and 'stop_ownership_timeout' in adapter.faults


def test_coordinator_duplicate_publisher_invalidation_does_not_restart_the_deadline(adapter):
    """T6/F3 at unit level: after a confirmed stop a second is_stopped publisher appears; the node
    invalidates the stop state on every message (emergency_yield_node.invalidate_state('stop')),
    so ownership can no longer be observed and the node keeps asking for the stop."""
    c = Coordinator(adapter, latency=.05, listing=True)
    c.run(2.)
    assert adapter.hold_confirmed and len(c.sent) == 1
    t_dup = adapter.clock[0]
    adapter.invalidate_status()
    c.listing = False
    end = t_dup+6.
    while adapter.clock[0] < end and 'stop_ownership_timeout' not in adapter.faults:
        adapter.invalidate_status()             # every message of the duplicate pair
        c.run(.1)
    assert len(c.sent) >= 2
    retry = c.sent[1][0]
    fault = c.fault_time['stop_ownership_timeout']
    assert retry-t_dup <= NODE_TICK+.002        # the stop is re-requested at the next tick
    assert DEADLINE < fault-(retry+.05) <= DEADLINE+NODE_TICK+.002
    assert [t for t, _ in c.sent if retry < t < fault] == []
    assert fault-t_dup <= 1.3                   # H1b run5 F5 failure: 5.1 s


def test_coordinator_protective_stop_supersedes_an_outstanding_release(adapter):
    adapter.request(True)
    adapter.client.futures[-1].finish(ok())
    adapter.observe(IsStopped(data=True, requested_sources=['ours']))
    adapter.clock[0] += 2.
    adapter.request(False)
    adapter.client.futures[-1].finish(ok())     # release answered, gate still lists us
    assert adapter.ownership_state == 'awaiting' and adapter.last_request['stop'] is False
    adapter.clock[0] += 1.
    adapter.request(False)                      # a second release would restart the deadline
    assert len(adapter.client.requests) == 2 and adapter.ownership_state == 'awaiting'
    adapter.request(True)                       # a protective stop may supersede it
    assert len(adapter.client.requests) == 3 and adapter.client.requests[-1].stop is True


def test_coordinator_release_is_never_sent_while_a_stop_ownership_is_outstanding(adapter):
    adapter.request(True)
    adapter.client.futures[-1].finish(ok())
    adapter.clock[0] += 1.05
    adapter.request(False)
    assert len(adapter.client.requests) == 1


def test_coordinator_status_reports_the_retry_state(adapter):
    Coordinator(adapter, latency=.05).run(60.)
    s = adapter.ack_status()
    assert s['retry_blocked'] == ss.RETRY_EXHAUSTED and s['fault_retries'] == s['max_fault_retries'] == 5


# ================================================================ supervisor
def watchdog():
    w = Watchdog(WatchdogConfig(.5, 1., True, 1., 1.))
    w.gate([])
    return w


class Supervisor:
    """YieldSupervisor.tick and request (the node's own code path is Watchdog.request_due + StopAck)."""

    def __init__(self, w, latency=.2, listing=False, phase=0.):
        self.w, self.latency, self.listing = w, latency, listing
        self.now = 50.+phase
        self.token = 0
        self.sent, self.due, self.fault_time = [], [], {}

    def run(self, seconds, step=.001):
        w = self.w
        end = self.now+seconds
        next_tick = self.now
        while self.now < end-EPS:
            now = self.now
            for item in [d for d in self.due if d[0] <= now+EPS]:
                self.due.remove(item)
                w.ack.answered(now, item[1], True)
                if self.listing:
                    w.gate([hb.WATCHDOG_SOURCE])
            if now >= next_tick-EPS:
                next_tick += SUP_TICK
                want = w.step(now)
                stop = True if want is True and not w.gate_own else False if want is False and w.gate_own else None
                if stop is not None and w.request_due(now, stop):
                    self.token += 1
                    w.ack.begin(now, self.token, stop, w.gate_version)
                    self.sent.append((now, stop))
                    if self.latency is not None:
                        self.due.append((now+self.latency, self.token))
                w.events.clear()
            for name in w.ack.faults:
                self.fault_time.setdefault(name, now)
            self.now = round(now+step, 9)


def latched(w, s, t=None):
    """Heartbeat loss -> the supervisor wants its stop."""
    hb_time = s.now if t is None else t
    w.heartbeat(hb_time, hb.encode(1, hb.WAITING, own_stop=False, watchdog_stop_adopted=False, pid=1))
    s.run(.7)
    assert w.latched


@pytest.mark.parametrize('latency', [.001, .05, .2, .5, .9, .95])
@pytest.mark.parametrize('phase', [0., .013, .029, .049])
def test_supervisor_ownership_fault_is_never_late(latency, phase):
    w = watchdog()
    s = Supervisor(w, latency=latency, phase=phase)
    latched(w, s)
    s.run(3.)
    t_req = s.sent[0][0]
    fault = s.fault_time['stop_ownership_timeout']
    assert DEADLINE < fault-(t_req+latency) <= DEADLINE+SUP_TICK+.002, (fault-t_req-latency, s.sent)
    assert [t for t, _ in s.sent if t < fault] == [t_req]
    assert w.ack.faults['stop_ownership_timeout']['since'] == pytest.approx(fault, abs=.002)


def test_supervisor_retry_at_request_plus_interval_is_blocked_by_the_ownership_deadline():
    w = watchdog()
    w.ack.begin(0., 1, True, w.gate_version)
    w.ack.answered(.3, 1, True)
    assert not w.request_due(1.001, True) and w.ack.blocked == ss.RETRY_OWNERSHIP
    assert not w.request_due(1.3, True) and not w.ack.faults        # exactly the deadline
    assert w.request_due(1.301, True) and 'stop_ownership_timeout' in w.ack.faults
    assert w.ack.faults['stop_ownership_timeout']['since'] == pytest.approx(1.301)


def test_supervisor_delayed_and_late_responses():
    w = watchdog()
    w.ack.begin(0., 1, True, w.gate_version)
    assert not w.request_due(1., True) and w.ack.blocked == ss.RETRY_PENDING
    assert w.request_due(1.001, True) and 'stop_response_timeout' in w.ack.faults
    w.ack.begin(1.001, 2, True, w.gate_version)
    assert w.ack.answered(1.5, 1, True) == 'late'                   # recorded, never trusted
    assert w.ack.outcome_unknown and w.ack.late[-1]['latency_s'] == 1.5
    w.ack.answered(1.6, 2, True)
    w.gate([hb.WATCHDOG_SOURCE])
    w.ack.poll(1.7, w.gate_own, w.gate_version)
    assert w.ack.ownership_state == 'confirmed' and 'stop_response_timeout' in w.ack.faults
    assert not w.release_allowed(5.)            # faults block an automatic release


def test_supervisor_frozen_gate_does_not_accumulate_requests():
    w = watchdog()
    s = Supervisor(w, latency=None)
    latched(w, s)
    s.run(30.)
    assert len(s.sent) == ss.RETRY_POLICY.max_unanswered == w.ack.unanswered()
    assert w.ack.blocked == ss.RETRY_UNANSWERED and 'stop_response_timeout' in w.ack.faults


def test_supervisor_repeated_ownership_failures_are_bounded():
    w = watchdog()
    s = Supervisor(w, latency=.05)
    latched(w, s)
    s.run(60.)
    first = s.fault_time['stop_ownership_timeout']
    assert len([t for t, _ in s.sent if t >= first]) == ss.RETRY_POLICY.max_fault_retries
    gaps = [b-a for (a, _), (b, _) in zip(s.sent, s.sent[1:])]
    assert min(gaps) >= DEADLINE+.05-EPS
    assert w.ack.blocked == ss.RETRY_EXHAUSTED and w.ack.faults['stop_ownership_timeout']['since'] == \
        pytest.approx(first, abs=.002)
    st = w.status(s.now)['stop_acknowledgment']
    assert st['retry_blocked'] == ss.RETRY_EXHAUSTED and st['fault_retries'] == 5


def test_supervisor_late_ownership_keeps_the_fault_and_gate_restart_rearms():
    w = watchdog()
    s = Supervisor(w, latency=.05)
    latched(w, s)
    s.run(60.)
    n = len(s.sent)
    w.gate([hb.WATCHDOG_SOURCE])                # late listing
    s.run(2.)
    assert 'stop_ownership_timeout' in w.ack.faults and len(s.sent) == n
    w.gate([])                                  # gate restart drops the source
    s.run(1.)
    assert len(s.sent) == n+1 and 'stop_ownership_timeout' in w.ack.faults
    w.reset(s.now)                              # only the operator reset clears the latch
    assert not w.ack.faults and w.ack.fault_retries == 0


def test_supervisor_duplicate_publishers_do_not_restart_deadlines():
    """Two is_stopped publishers: one lists the watchdog source, a stale one does not. Every
    request must keep its own deadline; at most one request per second, none outstanding twice."""
    w = watchdog()
    s = Supervisor(w, latency=.05, listing=True)
    latched(w, s)
    s.run(2.)
    assert w.gate_own and not w.ack.faults
    for k in range(80):                          # 4 s of alternating messages at 20 Hz
        w.gate([] if k % 2 else [hb.WATCHDOG_SOURCE])
        s.run(SUP_TICK)
    gaps = [b-a for (a, _), (b, _) in zip(s.sent, s.sent[1:])]
    assert min(gaps) >= ss.RETRY_POLICY.interval_s-EPS
    assert w.ack.unanswered() <= 1
    # The stale publisher alone: the next request's ownership deadline must fire on time.
    s.listing = False
    t_switch = s.now
    w.gate([])
    s.run(3.)
    t_first = next(t for t, _ in s.sent if t >= t_switch)
    fault = s.fault_time.get('stop_ownership_timeout')
    assert fault is not None and DEADLINE < fault-(t_first+.05) <= DEADLINE+SUP_TICK+.002
    assert [t for t, _ in s.sent if t_first < t < fault] == []


def test_supervisor_node_uses_request_due():
    text = (PACKAGE/'cuip_v2x_emergency_yield/yield_supervisor.py').read_text()
    body = text[text.index('        def request(self, stop):'):text.index('        def done(self, future')]
    assert 'self.logic.request_due(now, stop)' in body and 'last_attempt' not in body
    assert body.index('request_due') < body.index('ack.begin(')


# ================================================================ policy
def test_retry_block_rules():
    p = ss.RetryPolicy()
    base = dict(now=10., stop=True, pending=False, last_attempt=0., awaiting_ownership=None, unanswered=0,
                faulted=False, fault_retries=0)
    assert ss.retry_block(p, **base) == ''
    assert ss.retry_block(p, **dict(base, pending=True)) == ss.RETRY_PENDING
    assert ss.retry_block(p, **dict(base, awaiting_ownership=True)) == ss.RETRY_OWNERSHIP
    assert ss.retry_block(p, **dict(base, awaiting_ownership=False)) == ''        # stop over a release
    assert ss.retry_block(p, **dict(base, stop=False, awaiting_ownership=False)) == ss.RETRY_OWNERSHIP
    assert ss.retry_block(p, **dict(base, last_attempt=9.5)) == ss.RETRY_RATE
    assert ss.retry_block(p, **dict(base, unanswered=2)) == ss.RETRY_UNANSWERED
    assert ss.retry_block(p, **dict(base, faulted=True, fault_retries=5)) == ss.RETRY_EXHAUSTED
    assert ss.retry_block(p, **dict(base, faulted=False, fault_retries=5)) == ''
    assert ss.retry_block(p, **dict(base, now=math.inf, last_attempt=-math.inf)) == ''


@pytest.mark.parametrize('kw', [dict(interval_s=0.), dict(interval_s=float('nan')), dict(interval_s=True),
                                dict(max_unanswered=0), dict(max_fault_retries=1.5)])
def test_retry_policy_is_validated(kw):
    with pytest.raises(ValueError):
        ss.RetryPolicy(**kw)


def test_retry_policy_is_immutable_and_not_a_ros_parameter():
    with pytest.raises(AttributeError):
        ss.RETRY_POLICY.interval_s = 0.
    for name in ('autoware_adapter.py', 'emergency_yield_node.py', 'heartbeat.py'):
        assert 'retry' not in ''.join(
            line for line in (PACKAGE/'cuip_v2x_emergency_yield'/name).read_text().splitlines()
            if 'declare_parameter' in line or "'stop_ack." in line)


def test_new_test_module_is_registered():
    assert 'test/test_f5_retry_deadline.py' in (PACKAGE/'CMakeLists.txt').read_text()
