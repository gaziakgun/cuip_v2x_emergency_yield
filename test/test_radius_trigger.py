"""Direction-independent 100 m trigger: policy level and real node methods (no DDS)."""
from types import SimpleNamespace as NS
import json
import math
import pathlib

import pytest
import yaml
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from autoware_map_msgs.msg import MapProjectorInfo
from autoware_planning_msgs.msg import LaneletRoute, LaneletSegment, LaneletPrimitive
from autoware_adapi_v1_msgs.msg import OperationModeState, RouteState
from tier4_control_msgs.msg import IsStopped

from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
from cuip_v2x_emergency_yield.native_bridge import NativeBridge
from cuip_v2x_emergency_yield.yield_decision import Config, Observation, YieldDecision
from test_native_node import boundary  # noqa: F401  (mocked ROS boundary fixture)

EGO = (100., 0.)   # heading +x, driving at 8 m/s
TIMES = [1.+.1*i for i in range(8)]   # 0.7 s of 10 Hz samples; debounce is 0.5 s


def srm_payload(**changes):
    data = dict(intersection='fixture', vehicle_type='emergency', lat=35., lon=-85.,
                request_type='preemptionRequest', srm={'value': ['SignalRequestMessage', {
                    'requestor': {'id': ['stationID', 19]},
                    'requests': [{'request': {'inBoundLane': ['lane', 159], 'signalGroup': 2}}]}]})
    data.update(changes)
    return data


def step(node, b, now, ambulance, *, payload=None, raw=None, info=True, send_srm=True,
         mode=OperationModeState.AUTONOMOUS, route_state=RouteState.SET,
         ego_frame='map', ego_x=EGO[0]):
    b.clock[0] = now
    if info:
        msg = MapProjectorInfo(projector_type='TransverseMercator', vertical_datum='WGS84', scale_factor=1.)
        msg.map_origin.latitude = 35.; msg.map_origin.longitude = -85.
        node.on_info(msg)
        if ambulance is not None:
            node.projection.forward = lambda lat, lon: ambulance
    route = LaneletRoute(); route.header.frame_id = 'map'; route.goal_pose.orientation.w = 1.
    route.goal_pose.position.x = 390.; route.uuid.uuid[0] = 1
    section = LaneletSegment(); p = LaneletPrimitive(id=1, primitive_type='lane')
    section.preferred_primitive = p; section.primitives = [p]; route.segments = [section]
    node.on_route(route)
    node.on_mode(OperationModeState(mode=mode, is_autoware_control_enabled=True))
    node.on_route_state(RouteState(state=route_state))
    node.on_stop(IsStopped())
    ego = Odometry(); ego.header.frame_id = ego_frame; ego.header.stamp = node.get_clock().now().to_msg()
    ego.child_frame_id = 'base_link'; ego.pose.pose.orientation.w = 1.
    ego.pose.pose.position.x = ego_x; ego.pose.pose.position.y = EGO[1]
    ego.twist.twist.linear.x = 8.
    node.on_ego(ego)
    if send_srm:
        node.on_srm(String(data=raw if raw is not None else json.dumps(payload or srm_payload())))
    node.tick()


def run(node, b, start, velocity=(0., 0.), **kw):
    for t in TIMES:
        dt = t-TIMES[0]
        step(node, b, t, (start[0]+velocity[0]*dt, start[1]+velocity[1]*dt), **kw)
    return json.loads(b.pubs['/v2x/emergency_yield/status'][-1].data)


def no_commands(b):
    return not any(client.requests for client in b.clients.values())


# Start position and velocity; every start is 80 m (horizontal) from the ego.
DIRECTIONS = {
    'behind_approaching': ((20., 0.), (15., 0.)),
    'opposite_direction_oncoming': ((180., 0.), (-15., 0.)),
    'front_approaching': ((180., 0.), (-5., 0.)),
    'adjacent_lane': ((20.08, 3.5), (15., 0.)),
    'opposite_carriageway': ((179.095, 12.), (-15., 0.)),
    'moving_away_ahead': ((180., 0.), (20., 0.)),
    'moving_away_behind': ((20., 0.), (-15., 0.)),
    'crossing_road': ((100., -80.), (0., 15.)),
    'stationary': ((20., 0.), (0., 0.)),
}


@pytest.mark.parametrize('name', DIRECTIONS)
def test_ambulance_80m_triggers_from_every_direction(boundary, name):
    start, velocity = DIRECTIONS[name]
    assert math.hypot(start[0]-EGO[0], start[1]-EGO[1]) == pytest.approx(80., abs=.05)
    node = EmergencyYieldNode()
    status = run(node, boundary, start, velocity)
    assert node.policy.active and node.policy.state == 'STOPPING'
    assert status['inside_yield_radius'] is True and status['yield_radius_m'] == 100.
    assert status['selected_action'] == 'request_stop'
    # Direction evidence is not consulted by the trigger.
    assert status['relative_motion']['reliable'] is False and status['relative_motion']['converging'] is False
    assert status['relative_motion']['reason'] == 'relative_motion_not_evaluated'
    assert status['relative_position'] == 'not_evaluated'
    assert status['execute_actions'] is False and no_commands(boundary)


def test_trigger_waits_for_existing_debounce(boundary):
    node = EmergencyYieldNode()
    step(node, boundary, 1., (20., 0.))
    assert node.policy.state == 'MONITORING' and not node.policy.active
    step(node, boundary, 1.4, (20., 0.))
    assert node.policy.state == 'MONITORING' and not node.policy.active
    step(node, boundary, 1.5, (20., 0.))
    assert node.policy.active


@pytest.mark.parametrize('ambulance_x,triggers', [(0., True), (-.1, False), (-49., False)])
def test_inclusive_100m_boundary_in_node(boundary, ambulance_x, triggers):
    node = EmergencyYieldNode()
    status = run(node, boundary, (ambulance_x, 0.))
    assert status['distance_m'] == pytest.approx(EGO[0]-ambulance_x)
    assert node.policy.active is triggers
    assert status['inside_yield_radius'] is triggers
    assert no_commands(boundary)


def test_distance_is_horizontal_only(boundary):
    node = EmergencyYieldNode()
    for t in TIMES:
        step(node, boundary, t, (20., 0.))
        node.ego.pose.pose.position.z = 500.
        node.tick()
    assert node.policy.active
    assert json.loads(boundary.pubs['/v2x/emergency_yield/status'][-1].data)['distance_m'] == pytest.approx(80.)


@pytest.mark.parametrize('distance,inside', [(80., True), (100., True), (100.1, False), (149., False), (151., False)])
def test_policy_radius(distance, inside):
    policy = YieldDecision()
    o = dict(valid=True, autonomous=True, route_ready=True, distance=distance)
    policy.step(0., Observation(sample_time=0., **o))
    assert (policy.state == 'MONITORING') is inside
    assert (policy.step(.5, Observation(sample_time=.5, **o)) == 'request_stop') is inside


def test_band_between_radii_neither_triggers_nor_releases():
    hold = dict(valid=True, autonomous=True, route_ready=True, resume_ready=True,
                hold_observed=True, stop_accepted=True, ego_speed=0.)
    policy = YieldDecision()
    policy.step(0., Observation(sample_time=0., distance=100., **hold))
    policy.step(.5, Observation(sample_time=.5, distance=100., **hold))
    policy.step(.6, Observation(sample_time=.6, distance=100., **hold))
    policy.step(1.7, Observation(sample_time=1.7, distance=100., **hold))
    assert policy.state == 'WAITING_FOR_AMBULANCE'
    t = 1.7
    for _ in range(3):       # oscillating around 100 m, and at the release boundary
        for distance in (100.1, 99.9, 120., 150.):
            t += .7          # every observation has a strictly later timestamp
            assert policy.step(t, Observation(sample_time=t, distance=distance, **hold)) == 'none'
            assert policy.active and not policy.passed
    policy.step(t+.7, Observation(sample_time=t+.7, distance=150.1, **hold))
    assert policy.step(t+2.6, Observation(sample_time=t+2.6, distance=150.1, **hold)) == 'none'
    assert policy.step(t+2.7, Observation(sample_time=t+2.7, distance=150.1, **hold)) == 'release_stop'


def test_release_radius_cannot_be_smaller_than_trigger_radius():
    with pytest.raises(ValueError):
        Config(yield_trigger_distance_m=100., yield_release_distance_m=99.)
    assert Config().yield_trigger_distance_m == 100. and Config().yield_release_distance_m == 150.


# ---- input validity still prevents triggering ----

def lat_change(**kw):
    return dict(payload=srm_payload(**kw))


def station(value):
    data = srm_payload()
    data['srm']['value'][1]['requestor']['id'][1] = value
    return dict(payload=data)


def without(key):
    data = srm_payload(); del data[key]
    return dict(payload=data)


@pytest.mark.parametrize('kw', [
    station(20), station('19'), without('lat'), without('lon'), without('srm'),
    lat_change(lat=95.), lat_change(lat='35.0'), lat_change(lon=None),
    lat_change(vehicle_type='bus'),
    dict(raw='{not json'), dict(raw='{"lat": NaN}'),
    dict(ego_frame='odom'), dict(ego_x=math.nan),
    dict(info=False), dict(send_srm=False),
    dict(mode=OperationModeState.STOP), dict(route_state=RouteState.UNSET),
], ids=['wrong_station', 'station_not_integer', 'missing_lat', 'missing_lon', 'missing_srm_body',
        'lat_out_of_range', 'lat_not_number', 'lon_null', 'not_emergency', 'malformed_json',
        'nonfinite_json', 'ego_wrong_frame', 'ego_nonfinite', 'no_projection_no_distance',
        'no_srm', 'not_autonomous', 'route_not_set'])
def test_invalid_inputs_inside_radius_do_not_trigger(boundary, kw):
    node = EmergencyYieldNode()
    status = run(node, boundary, (20., 0.), (15., 0.), **kw)
    assert not node.policy.active and node.policy.state == 'IDLE'
    assert status['selected_action'] == 'none' and no_commands(boundary)


def test_position_outside_map_region_is_rejected(boundary):
    node = EmergencyYieldNode()
    def far(lat, lon):
        raise ValueError('GNSS outside local map region')
    for t in TIMES:
        step(node, boundary, t, None, send_srm=False)
        node.projection.forward = far
        node.on_srm(String(data=json.dumps(srm_payload())))
        node.tick()
    assert not node.policy.active and node.parse_error == 'GNSS outside local map region'


def test_stale_srm_does_not_trigger(boundary):
    node = EmergencyYieldNode()
    step(node, boundary, 1., (20., 0.))
    assert node.policy.state == 'MONITORING'
    for t in (2.2, 2.4, 2.6, 2.8, 3.0):   # SRM stream stopped; ego stays fresh
        step(node, boundary, t, (20., 0.), send_srm=False)
        assert not node.policy.active and node.policy.state == 'IDLE'
    assert no_commands(boundary)


# ---- radius detection authorizes nothing ----

def test_shipped_defaults_stay_non_executing():
    path = pathlib.Path(__file__).resolve().parents[1]/'config'/'emergency_yield.yaml'
    params = yaml.safe_load(path.read_text())['/**']['ros__parameters']
    assert params['execute_actions'] is False
    assert params['native_pull_over']['dry_run'] is True
    assert params['native_pull_over']['route_actions_enabled'] is False
    assert params['native_pull_over']['enabled'] is False
    assert params['yield_trigger_distance_m'] == 100.
    assert params['yield_release_distance_m'] == 150.
    assert params['native_pull_over']['critical_distance_m'] == 50.
    assert params['native_pull_over']['yield_radius_m'] == 150.
    assert params['pull_over']['minimum_ambulance_distance_m'] == 50.


def test_detection_alone_sends_no_stop_and_keeps_resume_confirmation(boundary):
    node = EmergencyYieldNode()
    assert node.p['execute_actions'] is False
    assert node.p['native_pull_over.dry_run'] is True
    assert node.p['native_pull_over.route_actions_enabled'] is False
    status = run(node, boundary, (180., 0.), (-15., 0.))
    assert node.policy.active and status['selected_action'] == 'request_stop'
    assert no_commands(boundary) and status['stop_service_request'] is None
    assert status['maneuver_accepted'] is False and status['own_stop_observed'] is False
    assert status['resume_confirmation_required'] is True and status['resume_confirmed'] is False
    response = node.confirm_resume(None, NS(success=None, message=''))
    assert response.success is False and node.resume_confirmed is False
    assert no_commands(boundary)


def test_native_dry_run_detection_keeps_task5h_fail_closed(boundary):
    boundary.overrides.update({'native_pull_over.enabled': True})
    node = EmergencyYieldNode()
    status = run(node, boundary, (180., 0.), (-15., 0.))
    native = status['native_pull_over']
    assert NativeBridge.request_scope_verified(node.native) is False
    assert native['execution_authorized'] is False
    assert native.get('request_scope_verified') in (False, None)
    assert status['planning_available'] is False
    assert node.p['native_pull_over.dry_run'] is True
    assert node.p['native_pull_over.route_actions_enabled'] is False
    assert node.native.policy.mission is None and not node.native.policy.route_attempted
    assert no_commands(boundary)
