import json
import math
from types import SimpleNamespace as NS

import pytest

from cuip_v2x_emergency_yield.srm_subscriber import parse_srm
from cuip_v2x_emergency_yield.emergency_tracker import EmergencyTracker
from cuip_v2x_emergency_yield.projection import CarlaProjection
from cuip_v2x_emergency_yield.road_geometry import RoadGeometry
from cuip_v2x_emergency_yield.yield_decision import Config, Observation, YieldDecision


def payload():
    return {'intersection': 'nv2x_lab_device', 'vehicle_type': 'emergency',
            'lat': 35.0459032109614, 'lon': -85.28869084200946,
            'request_type': 'preemptionRequest', 'srm': {'value': ['SignalRequestMessage', {
                'requestor': {'id': ['stationID', 19]}, 'requests': [{'request': {
                    'inBoundLane': ['lane', 159], 'signalGroup': 2}}]}]}}


def test_exact_srm_preserves_application_fields():
    data = payload()
    parsed = parse_srm(json.dumps(data))
    assert parsed.station_id == 19 and parsed.lat == data['lat']
    assert parsed.intersection == data['intersection']
    assert parsed.requests == tuple(data['srm']['value'][1]['requests'])


@pytest.mark.parametrize('raw', ['null', '[]', '{}', '{', '"hello"',
                                '{"lat":NaN}', '{"lat":1,"lat":2}', '['*10000])
def test_malformed_srm_is_rejected(raw):
    with pytest.raises(ValueError):
        parse_srm(raw)


@pytest.mark.parametrize('key,value', [('lat', True), ('lon', '35.0'), ('lat', 90),
                                     ('lon', 181), ('lat', float('inf')),
                                     ('vehicle_type', 'car'), ('request_type', 'cancel'),
                                     ('intersection', '')])
def test_srm_rejects_invalid_required_field(key, value):
    data = payload(); data[key] = value
    with pytest.raises(ValueError):
        parse_srm(json.dumps(data))


@pytest.mark.parametrize('station', [True, '19', 20, -1, 2**32])
def test_invalid_or_unmonitored_station(station):
    data = payload(); data['srm']['value'][1]['requestor']['id'][1] = station
    with pytest.raises(ValueError):
        parse_srm(json.dumps(data))


def test_srm_nested_required_fields():
    data = payload(); data['srm']['value'][1]['requests'][0]['request']['inBoundLane'] = 159
    with pytest.raises(ValueError):
        parse_srm(json.dumps(data))
    data = payload(); data['srm']['value'][1]['requestor']['id'][1] = 42
    assert parse_srm(json.dumps(data), 42).station_id == 42


def test_regression_velocity_timeout_stationary_and_jumps():
    tracker = EmergencyTracker()
    for i in range(15):
        tracker.update(i*.1, 10*i*.1, 2*i*.1)
    track = tracker.estimate(1.4)
    assert track.reliable and track.vx == pytest.approx(10) and track.vy == pytest.approx(2)
    assert tracker.estimate(2.5) is None
    tracker.update(2.6, 20, 5)
    assert not tracker.estimate(2.6).reliable
    generation = tracker.generation
    tracker.update(2.7, 1000, 0)
    assert tracker.generation > generation and tracker.estimate(2.7) is None
    for i in range(10):
        tracker.update(3+i*.1, 20., 5.)
    assert tracker.estimate(3.9).speed == 0
    assert tracker.estimate(3.9).reliable
    tracker.update(.1, 20., 5.)
    assert not tracker.estimate(.1).reliable


def test_noisy_gnss_velocity_is_unknown():
    tracker = EmergencyTracker(noise=.2)
    for i in range(15):
        tracker.update(i*.1, i+(.4 if i%2 else -.4), 0.)
    assert not tracker.estimate(1.4).reliable


def fixture_geometry():
    def lane(x0, x1, y, following=(), adjacent=()):
        return dict(center=[[x0, y], [x1, y]],
                    polygon=[[x0, y-1.5], [x1, y-1.5], [x1, y+1.5], [x0, y+1.5]],
                    following=list(following), adjacent=list(adjacent))
    return RoadGeometry(dict(valid=True, frame_id='map', shoulder_count=0, lanes={
        '1': lane(0, 100, 0, [2], [3]), '2': lane(100, 300, 0),
        '3': lane(0, 100, 3.5, [], [1]), '4': lane(0, 100, 20),
        '5': lane(0, 100, -3.5)}))


def test_signed_distance_curved_graph_and_adjacent_pass():
    g = fixture_geometry()
    ego = g.match(60, 0, 0, {1, 2})
    behind = g.match(20, 0, 0)
    ahead = g.match(130, 0, 0)
    adjacent = g.match(80, 3.5, 0)
    assert g.relative(ego, behind, 20, 0) == -40
    assert g.relative(ego, ahead, 130, 0) == 70
    assert g.relative(ego, adjacent, 80, 3.5) == 20
    unrelated = g.match(60, 20, 0)
    assert g.relative(ego, unrelated, 60, 20) is None
    assert g.match(60, 0, math.pi) is None
    assert g.match(60, 0, 0, {2}) is None
    assert g.match(60, 9, 0) is None


def test_curve_uses_arc_distance_not_ego_heading_dot_product():
    g = fixture_geometry()
    g.lanes[1]['center'] = [[0, 0], [50, 0], [50, 50]]
    a = dict(id=1, station=10., length=100.)
    b = dict(id=1, station=90., length=100.)
    assert g.relative(a, b, 50, 40) == 80.


def near(**kw):
    values = dict(valid=True, sample_time=0., distance=100., longitudinal=-100.,
                  closing_speed=10., ambulance_speed=15., tta=10., autonomous=True,
                  route_ready=True, resume_ready=True, ego_speed=5.)
    values.update(kw)
    return Observation(**values)


def activate(policy, **kw):
    assert policy.step(0, near(**kw)) == 'none'
    assert policy.state == 'MONITORING'
    assert policy.step(.6, near(sample_time=.6, **kw)) == 'request_stop'
    assert policy.active and policy.state == 'STOPPING'


def waiting(policy):
    hold = near(hold_observed=True, stop_accepted=True, ego_speed=0.)
    policy.step(.7, hold); policy.step(1.8, hold)
    assert policy.state == 'WAITING_FOR_AMBULANCE'


def outside(t, **kw):
    values = dict(sample_time=t, distance=200., longitudinal=200., tta=math.inf,
                  hold_observed=True, stop_accepted=True, ego_speed=0.)
    values.update(kw)
    return near(**values)


def test_radius_entry_stop_wait_exit_and_release_own_stop():
    p = YieldDecision(); activate(p); waiting(p)
    assert p.step(2., outside(2.)) == 'none'
    assert p.step(3., outside(3.)) == 'none'
    assert p.step(4.1, outside(4.1)) == 'release_stop'
    assert p.passed and p.state == 'RESUMING'
    p.step(4.2, outside(4.2, released=False))
    assert not p.resumed
    p.step(4.3, outside(4.3, released=True, hold_observed=False, stop_accepted=False))
    assert p.resumed and not p.active and p.state == 'IDLE'
    p.step(4.4, outside(4.4, released=True, hold_observed=False))
    assert p.resumed


def test_distance_confirmation_does_not_depend_on_tta():
    p = YieldDecision()
    assert p.step(0, near(distance=15., longitudinal=-15., tta=1.5)) == 'none'
    assert p.step(.6, near(distance=15., tta=1.5)) == 'request_stop'


@pytest.mark.parametrize('changes', [dict(distance=150.001), dict(distance=300., tta=1.),
                                   dict(valid=False), dict(route_ready=False), dict(autonomous=False),
                                   dict(distance=math.inf), dict(distance=math.nan), dict(distance=-1.)])
def test_outside_radius_invalid_or_inactive_inputs_do_not_trigger(changes):
    p = YieldDecision()
    p.step(0, near(**changes)); p.step(10, near(**changes))
    assert not p.active


@pytest.mark.parametrize('changes', [dict(longitudinal=100.), dict(longitudinal=0.),
                                   dict(closing_speed=-10., tta=math.inf),
                                   dict(ambulance_speed=0., closing_speed=0., tta=math.inf)])
def test_nearby_ahead_crossing_receding_and_stationary_ambulance_all_trigger(changes):
    activate(YieldDecision(), **changes)


def test_same_radius_includes_boundary_and_releases_only_strictly_outside():
    p = YieldDecision(); activate(p, distance=150.); waiting(p)
    for t in (2., 5., 10.):
        assert p.step(t, outside(t, distance=150.)) != 'release_stop'
    p.step(11., outside(11., distance=150.001))
    assert p.step(13.1, outside(13.1, distance=150.001)) == 'release_stop'


def test_timeout_holds_until_fresh_positions_confirm_radius_exit():
    p = YieldDecision(); activate(p); waiting(p)
    p.step(2., outside(2.))
    assert p.step(5., Observation(reason='SRM timeout')) != 'release_stop'
    assert p.active and 'holding' in p.reason and not p.passed
    p.step(8., outside(8., longitudinal=-200., closing_speed=-5., ambulance_speed=0.))
    assert p.active and not p.passed
    assert p.step(10.1, outside(10.1, longitudinal=-200., ambulance_speed=0.)) == 'release_stop'


def test_repeated_old_sample_cannot_confirm_pass():
    p = YieldDecision(); activate(p); waiting(p)
    for t in range(2, 10):
        assert p.step(float(t), outside(2.)) != 'release_stop'
    assert not p.passed


@pytest.mark.parametrize('block', [dict(context_changed=True), dict(resume_ready=False),
                                 dict(stop_accepted=False)])
def test_clearance_does_not_override_route_control_or_service_guards(block):
    p = YieldDecision(); activate(p); waiting(p)
    p.step(2, outside(2, **block))
    assert p.step(5, outside(5, **block)) != 'release_stop'
    assert p.active


def test_rolling_vehicle_never_releases():
    p = YieldDecision(); activate(p)
    p.step(2., outside(2., ego_speed=2.))
    assert p.step(5., outside(5., ego_speed=2.)) != 'release_stop'


def test_lost_clearance_during_release_reasserts_hold():
    p = YieldDecision(); activate(p); waiting(p)
    p.step(2, outside(2)); p.step(5, outside(5))
    assert p.state == 'RESUMING'
    assert p.step(5.1, near()) == 'request_stop'
    assert p.active and not p.passed


def test_reentry_resets_exit_confirmation():
    p = YieldDecision(); activate(p); waiting(p)
    p.step(2., outside(2.))
    p.step(3.9, near(sample_time=3.9, hold_observed=True, stop_accepted=True, ego_speed=0.))
    p.step(4., outside(4.))
    assert p.step(5., outside(5.)) != 'release_stop'
    assert p.step(6.1, outside(6.1)) == 'release_stop'


def test_clock_jump_and_route_change_latch_release_inhibit():
    p = YieldDecision(); activate(p); waiting(p)
    p.step(.1, outside(.1))
    p.step(3., outside(3.))
    assert p.active and p.context_changed


@pytest.mark.parametrize('key,value', [('yield_trigger_distance_m', 0),
                                     ('passed_confirmation_s', float('nan')),
                                     ('stopped_confirmation_s', -1.)])
def test_config_validation(key, value):
    with pytest.raises(ValueError):
        Config(**{key: value})


def test_projection_matches_actual_carla_library_offline():
    carla = pytest.importorskip('carla')
    xml = '''<?xml version="1.0"?><OpenDRIVE><header revMajor="1" revMinor="4">
    <geoReference>+proj=tmerc +lat_0=35 +lon_0=-85 +k=1 +datum=WGS84 +units=m</geoReference>
    </header><road name="fixture" length="100" id="1" junction="-1">
    <planView><geometry s="0" x="0" y="0" hdg="0" length="100"><line/></geometry></planView>
    <lanes><laneSection s="0"><center><lane id="0" type="none" level="false"/></center>
    <right><lane id="-1" type="driving" level="false"><width sOffset="0" a="3.5" b="0" c="0" d="0"/></lane></right>
    </laneSection></lanes></road></OpenDRIVE>'''
    cmap = carla.Map('projection_fixture', xml)
    projection = CarlaProjection(cmap, carla.Location)
    for x, y in ((1250., -800.), (-900., 600.), (0., 0.)):
        geo = cmap.transform_to_geolocation(carla.Location(x=x, y=y))
        assert projection.forward(geo.latitude, geo.longitude) == pytest.approx((x, -y), abs=.002)
    info = NS(map_origin=NS(latitude=35., longitude=-85.), projector_type='TransverseMercator',
              vertical_datum='WGS84', scale_factor=1.)
    projection.verify_autoware_info(info)
    info.map_origin.latitude = 36.
    with pytest.raises(ValueError):
        projection.verify_autoware_info(info)


def test_duplicate_sim_clock_times_do_not_destroy_velocity_window():
    tracker = EmergencyTracker()
    for i in range(20):
        stamp = i*.1
        tracker.update(stamp, 8*stamp, 0.)
        tracker.update(stamp, 8*stamp, 0.)
    result = tracker.estimate(1.9)
    assert result.reliable and result.vx == pytest.approx(8.)
    assert tracker.generation == 0
    assert tracker.diagnostics()['duplicate_timestamps'] == 20
    tracker.update(0., 0., 0.)
    assert tracker.generation == 1  # Actual time reversal still reacquires.
    assert not tracker.estimate(0.).reliable


def test_adjacent_upstream_segment_connects_to_ego_corridor_for_relevance():
    g = fixture_geometry()
    # Ambulance is in lane 3 beside upstream lane 1; ego has reached segment 2.
    ego = g.match(130, 0, 0, {1, 2})
    ambulance = g.match(60, 3.5, 0)
    assert g.relative(ego, ambulance, 60, 3.5) == pytest.approx(-70.)
    unrelated = g.match(60, 20, 0)
    assert g.relative(ego, unrelated, 60, 20) is None


def test_opposite_heading_inside_polygon_is_diagnosed_and_rejected():
    g = fixture_geometry()
    assert g.match(60, 0, math.pi) is None
    details = g.match_details(60, 0, math.pi)
    assert details[0]['lanelet_id'] == 1
    assert abs(details[0]['heading_error_rad']) == pytest.approx(math.pi)


@pytest.mark.parametrize('x,y', [(60, 1.7), (60, 5.2), (-1, 0), (301, 0)])
def test_nearby_centerline_outside_lane_polygon_never_matches(x, y):
    # These lie within the former 4.5 m fallback, but outside every lane polygon.
    assert fixture_geometry().match(x, y, 0) is None


def test_opposing_lane_cannot_fall_back_to_nearby_same_direction_lane():
    g = fixture_geometry()
    g.lanes[3]['center'].reverse()
    assert g.match(60, 3.5, 0) is None
    assert g.match(60, 3.5, math.pi)['id'] == 3
    assert g.match(60, 0, 0, {3}) is None
