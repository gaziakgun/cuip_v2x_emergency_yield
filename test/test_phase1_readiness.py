"""Phase 1 regressions: mocked ROS boundary only; no DDS or vehicle services."""
from types import SimpleNamespace as NS

import pytest
from tier4_control_msgs.msg import IsStopped
from cuip_v2x_emergency_yield.autoware_adapter import AutowareAdapter
from test_native_node import boundary, feed


class Future:
    def add_done_callback(self, callback):
        self.callback = callback

    def result(self):
        if isinstance(self.value, Exception):
            raise self.value
        return self.value

    def finish(self, value):
        self.value = value
        self.callback(self)


class Client:
    def __init__(self):
        self.requests = []
        self.ready = True

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.requests.append(request)
        self.future = Future()
        return self.future


@pytest.fixture
def adapter(monkeypatch):
    clock = [10.]
    monkeypatch.setattr('cuip_v2x_emergency_yield.autoware_adapter.time.monotonic', lambda: clock[0])
    client = Client()
    result = AutowareAdapter(NS(create_client=lambda *a: client), '/fixture/set_stop', 'ours')
    result.clock = clock
    return result


def success():
    return NS(status=NS(success=True, message='fixture'))


def test_release_requires_post_request_ownership_observation(adapter):
    adapter.observe(IsStopped())  # old empty status, prior to acquiring our stop
    adapter.request(True)
    adapter.client.future.finish(success())
    adapter.observe(IsStopped(data=True, requested_sources=['ours']))
    adapter.clock[0] += 2.
    adapter.request(False)
    adapter.client.future.finish(success())
    assert not adapter.released
    adapter.observe(IsStopped())
    assert adapter.released


def test_restart_never_releases_without_local_stop_acceptance(adapter):
    adapter.observe(IsStopped(data=True, requested_sources=['ours', 'safety']))
    adapter.request(False)
    assert not adapter.client.requests
    assert adapter.own_hold and adapter.other_sources == ['safety']


def test_pending_requests_are_serialized_and_a_result_within_the_deadline_is_observed(adapter):
    adapter.request(True)
    original = adapter.client.future
    adapter.clock[0] += .5     # inside stop_ack.response_timeout_s (1 s)
    adapter.request(False)
    assert len(adapter.client.requests) == 1 and adapter.future is original
    assert not adapter.hold_confirmed and not adapter.released
    original.finish(success())
    adapter.observe(IsStopped(data=True, requested_sources=['ours']))
    assert adapter.hold_confirmed


def test_a_result_after_the_response_deadline_is_recorded_but_never_trusted(adapter):
    # Before 2026-12-11 a response 4 s late was accepted. It is now an uncertain outcome.
    adapter.request(True)
    original = adapter.client.future
    adapter.clock[0] += 4.
    adapter.request(False)
    assert len(adapter.client.requests) == 1 and adapter.future is None
    assert adapter.outcome_unknown and 'stop_response_timeout' in adapter.faults
    original.finish(success())
    adapter.observe(IsStopped(data=True, requested_sources=['ours']))
    assert not adapter.hold_confirmed and adapter.command_state is None
    assert adapter.late_responses[-1]['success'] is True and adapter.late_responses[-1]['latency_s'] == 4.


@pytest.mark.parametrize('result', [None, NS(), NS(status=NS(success='yes', message='bad')), RuntimeError('lost reply')])
def test_untrusted_outcome_blocks_release_and_opposite_requests(adapter, result):
    adapter.request(True)
    adapter.client.future.finish(result)
    adapter.observe(IsStopped(data=True, requested_sources=['ours']))
    adapter.clock[0] += 2.
    adapter.request(False)
    assert len(adapter.client.requests) == 1
    assert adapter.outcome_unknown and not adapter.hold_confirmed and not adapter.released


def test_failed_stop_must_not_reuse_previous_release_ack(adapter):
    adapter.command_state = False
    adapter.request(True)
    assert adapter.command_state is None
    adapter.client.future.finish(NS(status=NS(success=False, message='rejected')))
    assert not adapter.released
    adapter.clock[0] += 2.
    adapter.request(True)
    adapter.client.future.finish(success())
    adapter.observe(IsStopped(data=True, requested_sources=['ours']))
    assert adapter.hold_confirmed
    assert all(r.request_source == 'ours' and r.stop for r in adapter.client.requests)


def test_other_sources_block_release_in_adapter_itself(adapter):
    adapter.request(True)
    adapter.client.future.finish(success())
    adapter.observe(IsStopped(data=True, requested_sources=['ours', 'safety']))
    adapter.clock[0] += 2.
    adapter.request(False)
    assert len(adapter.client.requests) == 1 and adapter.other_sources == ['safety']


def test_lost_status_invalidates_cached_ownership_and_command_evidence(adapter):
    adapter.request(True)
    adapter.client.future.finish(success())
    adapter.observe(IsStopped(data=True, requested_sources=['ours']))
    adapter.invalidate_status()
    assert not adapter.seen_status and not adapter.hold_confirmed and not adapter.released
    adapter.clock[0] += 2.
    adapter.request(False)
    assert len(adapter.client.requests) == 1


def ready_node(boundary, execute=False, **overrides):
    """execute: construct the node with execute_actions true. The action authority is
    fixed at construction (action_authority.py); setting node.p afterwards has no effect."""
    from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
    from autoware_planning_msgs.msg import Trajectory, TrajectoryPoint
    boundary.overrides['execute_actions'] = execute
    boundary.overrides.update(overrides)
    node = EmergencyYieldNode()
    feed(node, boundary, 1., ambulance_x=300.)
    trajectory = Trajectory(header=node.ego.header)
    for x in (100., 110., 120.):
        pt = TrajectoryPoint()
        pt.pose.position.x = x
        pt.pose.orientation.w = 1.
        pt.longitudinal_velocity_mps = 2.
        trajectory.points.append(pt)
    node.on_trajectory(trajectory)
    node.adapter.observe(IsStopped(data=True, requested_sources=[node.adapter.source]))
    node.adapter.command_state = True
    node.policy.adopt_hold()
    node.saved_route_id, node.saved_map_id = node.route_id, node.map_id
    node.context_changed = False
    return node


def test_event_states_do_not_expire_by_receipt_age_but_require_confirmation(boundary):
    node = ready_node(boundary)
    node.mode_receipt = node.route_state_receipt = node.stop_receipt = -float('inf')
    o = node.observe(1.)
    assert node.release_checks_ready and not o.resume_ready
    node.resume_confirmed = True
    assert node.observe(1.).resume_ready


@pytest.mark.parametrize('fault', ['zero', 'past_positive', 'nan', 'nan_acceleration', 'empty', 'one_point', 'old_stamp', 'bad_frame'])
def test_positive_velocity_alone_does_not_prove_trajectory_readiness(boundary, fault):
    node = ready_node(boundary)
    points = node.trajectory.points
    if fault == 'zero':
        for p in points: p.longitudinal_velocity_mps = 0.
    elif fault == 'past_positive':
        points[0].pose.position.x = 99.
        points[1].pose.position.x = 100.
        points[1].longitudinal_velocity_mps = points[2].longitudinal_velocity_mps = 0.
    elif fault == 'nan': points[2].pose.position.x = float('nan')
    elif fault == 'nan_acceleration': points[2].acceleration_mps2 = float('nan')
    elif fault == 'empty': node.trajectory.points = []
    elif fault == 'one_point': node.trajectory.points = points[:1]
    elif fault == 'old_stamp': node.trajectory.header.stamp.sec = 0
    elif fault == 'bad_frame': node.trajectory.header.frame_id = 'odom'
    node.resume_confirmed = True
    assert not node.observe(1.1).resume_ready and not node.resume_confirmed


@pytest.mark.parametrize('fault', ['localization', 'srm_timeout', 'routing', 'mode', 'other_stop', 'service'])
def test_readiness_loss_revokes_confirmation_and_holds(boundary, fault):
    from autoware_adapi_v1_msgs.msg import RouteState, OperationModeState
    node = ready_node(boundary)
    node.resume_confirmed = True
    if fault == 'localization': node.ego_receipt = -float('inf')
    elif fault == 'srm_timeout': node.srm_receipt = -float('inf')
    elif fault == 'routing': node.on_route_state(RouteState(state=RouteState.UNSET))
    elif fault == 'mode': node.on_mode(OperationModeState(mode=OperationModeState.STOP))
    elif fault == 'other_stop':
        node.on_stop(IsStopped(data=True, requested_sources=[node.adapter.source, 'safety']))
    elif fault == 'service': node.adapter.client.service_is_ready = lambda: False
    o = node.observe(1.)
    assert not o.resume_ready and not node.resume_confirmed
    assert node.policy.step(1., o) != 'release_stop' and node.policy.active


@pytest.mark.parametrize('key', ['mode', 'route_state', 'stop', 'route', 'info'])
def test_publisher_restart_invalidates_latched_state_even_with_one_publisher(boundary, monkeypatch, key):
    from rclpy.node import Node
    original = Node.get_publishers_info_by_topic
    node = ready_node(boundary)
    node.resume_confirmed = True
    topic = node.state_topics[key]
    def endpoints(self, name):
        result = original(self, name)
        if name == topic: result[0].endpoint_gid = [42]
        return result
    monkeypatch.setattr(Node, 'get_publishers_info_by_topic', endpoints)
    o = node.observe(1.)
    assert not o.resume_ready and node.context_changed and not node.resume_confirmed
    if key == 'stop': assert not node.adapter.seen_status
    # Even delivery of a new latched sample cannot undo the active context latch.
    node.accept_state(key)
    assert node.context_changed


@pytest.mark.parametrize('publishers', [0, 2])
def test_missing_or_ambiguous_state_publishers_hold_stop(boundary, publishers):
    node = ready_node(boundary)
    boundary.publisher_count[0] = publishers
    assert not node.observe(1.).resume_ready
    assert node.context_changed and not node.adapter.seen_status


def test_route_and_projection_changes_latch_release_inhibit(boundary):
    import copy
    node = ready_node(boundary)
    changed = copy.deepcopy(node.route)
    changed.uuid.uuid[0] = 8
    node.on_route(changed)
    assert node.context_changed
    node.context_changed = False
    changed = copy.deepcopy(node.info)
    changed.map_origin.latitude += .001
    node.on_info(changed)
    assert node.context_changed and node.info is None


@pytest.mark.parametrize('now', [.1, 5.])
def test_ros_clock_jumps_reset_tracking_and_confirmation(boundary, now):
    node = ready_node(boundary)
    node.resume_confirmed = True
    boundary.clock[0] = now
    node.tick()
    assert node.context_changed and not node.resume_confirmed
    assert not node.tracker.samples and node.policy.active


def test_restart_adopts_own_stop_without_release_authority(boundary):
    from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
    boundary.overrides['execute_actions'] = False
    node = EmergencyYieldNode()
    node.on_stop(IsStopped(data=True, requested_sources=[node.adapter.source]))
    assert node.policy.active and node.context_changed
    assert not node.adapter.hold_confirmed and not node.adapter.released


def test_explicit_confirmation_requires_clearance_and_cannot_bypass_context(boundary):
    from std_srvs.srv import Trigger
    node = ready_node(boundary, execute=True)
    node.policy.state = 'WAITING_FOR_AMBULANCE'
    def confirm(): return node.confirm_resume(Trigger.Request(), Trigger.Response())
    assert not confirm().success
    node.policy.passed = True
    assert confirm().success and node.observe(1.).resume_ready
    node.context_changed = True
    assert not confirm().success


def test_inconsistent_stop_status_cannot_authorize_release(adapter):
    adapter.observe(IsStopped(data=False, requested_sources=['ours']))
    assert not adapter.seen_status and not adapter.released


def test_synchronous_transport_exception_is_unknown_and_blocks_reset(boundary, adapter):
    def fail(request): raise RuntimeError('send outcome unknown')
    adapter.client.call_async = fail
    adapter.request(True)
    assert adapter.outcome_unknown and adapter.future is None
    from std_srvs.srv import Trigger
    node = ready_node(boundary)
    node.adapter = adapter
    result = node.prepare_reset(Trigger.Request(), Trigger.Response())
    assert node.actions_inhibited and not result.success


def test_failed_release_reasserts_hold_and_requires_new_confirmation(boundary):
    node = ready_node(boundary)
    node.resume_confirmed = True
    node.policy.state = 'RESUMING'
    node.adapter.command_state = None  # definitive failed release
    o = node.observe(1.)
    assert not o.resume_ready and not node.resume_confirmed
    assert node.policy.step(1., o) == 'request_stop'
    # Communication recovery restores physical gates, not expired confirmation.
    node.adapter.command_state = True
    assert not node.observe(1.).resume_ready and node.release_checks_ready


def test_pause_and_wall_timeout_cannot_supply_clearance(boundary):
    node = ready_node(boundary)
    node.resume_confirmed = True
    # Even when ROS time has paused, wall receipt timeout blocks release.
    node.trajectory_receipt = -float('inf')
    assert not node.observe(1.).resume_ready
    node.srm_receipt = -float('inf')
    assert not node.observe(1.).valid
    assert node.policy.active


def test_reentry_revokes_explicit_confirmation(boundary):
    node = ready_node(boundary)
    node.resume_confirmed = True
    node.tracker.samples.clear()
    node.tracker.update(1., 100., 0.)
    assert not node.observe(1.).resume_ready and not node.resume_confirmed


def test_initial_stop_event_acquisition_does_not_invalidate_known_route(boundary):
    node = ready_node(boundary)
    node.state_gids['stop'] = None
    node.adapter.invalidate_status()
    node.observe(1.)
    assert not node.context_changed and not node.release_checks_ready


def test_new_own_stop_is_adopted_even_after_previous_release(boundary):
    from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
    boundary.overrides['execute_actions'] = False
    node = EmergencyYieldNode()
    node.adapter.command_state = False
    node.on_stop(IsStopped(data=True, requested_sources=[node.adapter.source]))
    assert node.policy.active and node.context_changed


def test_concurrent_adapter_calls_have_one_writer(adapter):
    from concurrent.futures import ThreadPoolExecutor
    with ThreadPoolExecutor(max_workers=4) as executor:
        list(executor.map(adapter.request, [True]*12))
    assert len(adapter.client.requests) == 1


def test_production_imports_without_carla_in_fresh_process():
    import subprocess
    import sys
    result = subprocess.run([sys.executable, '-c', '''
import builtins
original = builtins.__import__
def guarded(name, *args, **kwargs):
    if name == 'carla' or name.startswith('carla.'):
        raise AssertionError('production import depends on CARLA')
    return original(name, *args, **kwargs)
builtins.__import__ = guarded
from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
from cuip_v2x_emergency_yield.map_info_projection import MapInfoProjection
assert 'carla' not in __import__('sys').modules
'''], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
