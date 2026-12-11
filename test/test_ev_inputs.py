"""EV input adapters (BSM primary, SRM adapter), observation quality flags and the
per-station BSM/SRM fusion (source selection, fallback, conflicts). Pure (no ROS graph)."""
import calendar
import json
import math
from types import SimpleNamespace

import pytest

from cuip_v2x_emergency_yield.bsm_adapter import parse_bsm, read_bsm
from cuip_v2x_emergency_yield.ev_coordinator import CoordinatorConfig, EvCoordinator
from cuip_v2x_emergency_yield.ev_input import (DERIVED, MEASURED, MISSING, EmergencyVehicleObservation,
                                               InputStats, quality_flags)
from cuip_v2x_emergency_yield.input_fusion import InputConfig
from cuip_v2x_emergency_yield.srm_adapter import parse_srm, read_srm

UTC = float(calendar.timegm((2026, 12, 4, 12, 0, 0)))     # a minute boundary
LAT, LON = 35.0456, -85.3097


# ------------------------------------------------------------------ BSM
def bsm_body(station='00000013', sec=30000, lat=LAT, lon=LON, speed=750, heading=7200, alerts=True,
             count=5, response='emergency', **core):
    c = dict(msgCnt=count, id=station, secMark=sec, lat=int(round(lat*1e7)), long=int(round(lon*1e7)),
             elev=2500, speed=speed, heading=heading)
    if count is None:
        del c['msgCnt']
    c.update(core)
    body = {'coreData': c}
    if alerts:
        va = {'sspRights': 0, 'sirenUse': 'inUse', 'lightsUse': 'inUse', 'multi': 'unavailable'}
        if response is not None:
            va['responseType'] = response
        if isinstance(alerts, dict):
            va.update(alerts)
        body['partII'] = [{'partII-Id': 1, 'partII-Value': ['SpecialVehicleExtensions', {'vehicleAlerts': va}]}]
    return body


def bsm(frame=True, **kw):
    body = bsm_body(**kw)
    return json.dumps({'messageId': 20, 'value': ['BasicSafetyMessage', body]} if frame else body)


def test_bsm_valid_frame_and_bare_forms_decode_every_field():
    for frame in (True, False):
        obs = read_bsm(bsm(frame=frame), UTC+30.2)
        assert obs.source == 'bsm' and obs.station_id == 19
        assert obs.lat == pytest.approx(LAT) and obs.lon == pytest.approx(LON)
        assert obs.speed_mps == pytest.approx(15.) and obs.heading_deg == pytest.approx(90.)
        assert obs.elevation_m == pytest.approx(250.) and obs.msg_count == 5
        assert obs.source_timestamp == pytest.approx(UTC+30.)
        assert obs.arrival_time == UTC+30.2
        assert (obs.lightbar_active, obs.siren_active, obs.response_type) == (True, True, 'emergency')
        assert all(obs.q(k) == MEASURED for k in ('position', 'elevation', 'heading', 'speed', 'time',
                                                  'lightbar', 'siren', 'response_type'))
        assert obs.q('intent') == MISSING


def test_bsm_integer_id_and_enum_codes():
    obs = read_bsm(bsm(station=19, alerts={'lightsUse': 1, 'sirenUse': 0}, response=4), UTC)
    assert obs.station_id == 19
    assert obs.lightbar_active is False and obs.lightbar_raw == 'notInUse'
    assert obs.siren_active is None and obs.q('siren') == MISSING          # unavailable
    assert obs.response_type == 'stationary'


def test_bsm_missing_optional_fields_are_derived_or_missing():
    obs = read_bsm(bsm(speed=8191, heading=28800, sec=65535, count=None, elev=-4096, response=None),
                   UTC+1.)
    assert obs.speed_mps is None and obs.heading_deg is None and obs.source_timestamp is None
    assert (obs.q('speed'), obs.q('heading'), obs.q('time')) == (DERIVED, DERIVED, DERIVED)
    assert obs.q('elevation') == MISSING and obs.q('response_type') == MISSING
    assert obs.msg_count is None
    # Monitored station without SpecialVehicleExtensions: lightbar/siren missing.
    obs = read_bsm(bsm(alerts=False), UTC, monitored=(19,))
    assert obs.lightbar_active is None and obs.q('lightbar') == MISSING and obs.q('siren') == MISSING


def test_bsm_minute_rollover_and_leap_second():
    # Sent 50 ms before the minute boundary, received 50 ms after it.
    obs = read_bsm(bsm(sec=59950), UTC+.05)
    assert obs.source_timestamp == pytest.approx(UTC-.05, abs=1e-6)
    # Sent just after the boundary, received (clock ahead) just before it.
    obs = read_bsm(bsm(sec=20), UTC-.03)
    assert obs.source_timestamp == pytest.approx(UTC+.02, abs=1e-6)
    obs = read_bsm(bsm(sec=60500), UTC+.6)        # leap second 60.5 s of the previous minute
    assert obs.source_timestamp == pytest.approx(UTC+.5, abs=1e-6)


@pytest.mark.parametrize('payload, reason', [
    ('{"coreData": 1', 'Expecting'),
    ('[]', 'invalid BSM'),
    (json.dumps({'messageId': 19, 'value': ['BasicSafetyMessage', bsm_body()]}), 'not a BasicSafetyMessage'),
    (json.dumps({'value': ['BasicSafetyMessage', bsm_body()]}), 'malformed'),
    (bsm(station='13'), 'invalid id'),
    (bsm(station=-1), 'invalid id'),
    (bsm(station=True), 'invalid id'),
    (bsm(sec=70000), 'invalid secMark'),
    (bsm(sec=1.5), 'invalid secMark'),
    (bsm(lat=90.00000011), 'position unavailable'),
    (bsm(speed=9000), 'invalid speed'),
    (bsm(heading=-1), 'invalid heading'),
    (bsm(count=128), 'invalid msgCnt'),
    (bsm(elev=70000), 'invalid elev'),
    (bsm(alerts={'lightsUse': 'flashing'}), 'invalid lightsUse'),
    (bsm(alerts={'sirenUse': 9}), 'invalid sirenUse'),
    (bsm(response='ambulance'), 'invalid responseType'),
    (bsm(alerts={'sspRights': 99}), 'invalid sspRights'),
    ('{"coreData": {"id": 1, "id": 2}}', 'duplicate JSON key'),
    ('{"coreData": NaN}', 'nonfinite'),
    ('x'*70000, 'size'),
])
def test_bsm_malformed_messages_are_rejected_with_a_reason(payload, reason):
    with pytest.raises(ValueError, match=reason):
        parse_bsm(payload)


def test_bsm_core_keys_are_required():
    for key in ('id', 'secMark', 'lat', 'long', 'elev', 'speed', 'heading'):
        body = bsm_body()
        del body['coreData'][key]
        with pytest.raises(ValueError, match='missing coreData '+key):
            parse_bsm(json.dumps(body))


def test_bsm_partii_structure_and_station_filter():
    body = bsm_body()
    body['partII'].insert(0, {'partII-Id': 0, 'partII-Value': {'pathHistory': {}}})
    assert parse_bsm(json.dumps(body)).has_alerts
    for bad in ({'partII-Id': 'x', 'partII-Value': {}}, {'partII-Id': 1},
                {'partII-Id': 1, 'partII-Value': ['Other', {}]}, {'partII-Id': 1, 'partII-Value': 3}):
        body = bsm_body()
        body['partII'] = [bad]
        with pytest.raises(ValueError):
            parse_bsm(json.dumps(body))
    with pytest.raises(ValueError, match='unmonitored'):
        parse_bsm(bsm(), monitored=(20,))
    assert parse_bsm(bsm(), monitored=(19, 20)).station_id == 19


# ------------------------------------------------------------------ SRM
def srm(station=19, request=None, position=None, **body):
    value = {'requestor': {'id': ['stationID', station]},
             'requests': [{'request': dict({'inBoundLane': ['lane', 3], 'signalGroup': 2}, **(request or {}))}]}
    if position is not None:
        value['requestor']['position'] = position
    value.update(body)
    return json.dumps({'vehicle_type': 'emergency', 'request_type': 'preemptionRequest', 'lat': LAT,
                       'lon': LON, 'intersection': 'mlk_central', 'srm': {'value': ['SignalRequestMessage', value]}})


def full_position(lat=LAT, lon=LON):
    return {'position': {'lat': int(round(lat*1e7)), 'long': int(round(lon*1e7)), 'elevation': 2500},
            'heading': 14400, 'speed': {'transmisson': 'unavailable', 'speed': 500}}


def test_srm_legacy_required_fields_only_marks_kinematics_derived():
    obs = read_srm(srm(), UTC+3.)
    assert obs.source == 'srm' and obs.station_id == 19 and obs.lat == LAT
    assert obs.heading_deg is None and obs.speed_mps is None and obs.source_timestamp is None
    assert (obs.q('heading'), obs.q('speed'), obs.q('time')) == (DERIVED, DERIVED, DERIVED)
    assert obs.q('position') == MEASURED and obs.q('intent') == MEASURED
    assert obs.q('lightbar') == MISSING and obs.q('siren') == MISSING and obs.q('response_type') == MISSING
    assert obs.intent['intersection'] == 'mlk_central'
    assert obs.intent['requests'][0]['in_bound_lane'] == ['lane', 3]
    assert obs.intent['requests'][0]['out_bound'] is None
    assert obs.flags == ()


def test_srm_optional_j2735_fields_are_read():
    minute = (UTC-calendar.timegm((2026, 1, 1, 0, 0, 0)))//60
    obs = read_srm(srm(timeStamp=int(minute), second=1500, sequenceNumber=9, position=full_position(),
                       request={'outBoundLane': ['lane', 7], 'id': {'region': 0, 'id': 1201},
                                'requestID': 4, 'requestType': 'priorityRequest'}), UTC+1.6)
    assert obs.source_timestamp == pytest.approx(UTC+1.5)
    assert obs.heading_deg == pytest.approx(180.) and obs.speed_mps == pytest.approx(10.)
    assert obs.elevation_m == pytest.approx(250.) and obs.msg_count == 9
    assert all(obs.q(k) == MEASURED for k in ('heading', 'speed', 'time', 'elevation', 'intent'))
    r = obs.intent['requests'][0]
    assert r['out_bound'] == ['lane', 7] and r['intersection_id'] == {'region': 0, 'id': 1201}
    assert r['request_id'] == 4 and r['request_type'] == 'priorityRequest'
    assert obs.flags == ()
    # The J2735 position far from the wrapper lat/lon is flagged, the wrapper position is kept.
    far = read_srm(srm(position=full_position(lat=LAT+.001)), UTC)
    assert far.flags == ('srm_position_mismatch',) and far.lat == LAT


@pytest.mark.parametrize('kw', [
    dict(request={'outBoundLane': ['road', 1]}), dict(request={'outBoundLane': ['lane', 70000]}),
    dict(request={'id': {'region': 0}}), dict(request={'id': 5}), dict(request={'requestID': 256}),
    dict(request={'requestType': 3}), dict(position={'position': {'lat': 1}}),
    dict(position={'position': {'lat': 'x', 'long': 1}}), dict(position={'position': [1, 2]}),
    dict(position={'position': {'lat': 1, 'long': 1, 'elevation': 1e9}}),
])
def test_srm_malformed_optional_fields_reject(kw):
    with pytest.raises(ValueError):
        parse_srm(srm(**kw))


def test_srm_unavailable_j2735_position_is_ignored():
    s = parse_srm(srm(position={'position': {'lat': 900000001, 'long': 1800000001}}))
    assert s.j2735_lat is None and s.lat == LAT


def test_observation_rejects_invalid_quality():
    with pytest.raises(ValueError):
        EmergencyVehicleObservation(1, 'bsm', 0., 0., 0., quality={'speed': 'guessed'})
    with pytest.raises(ValueError):
        EmergencyVehicleObservation(1, 'cam', 0., 0., 0.)
    assert quality_flags() == dict(position=MEASURED, elevation=MISSING, heading=DERIVED, speed=DERIVED,
                                   time=DERIVED, lightbar=MISSING, siren=MISSING, response_type=MISSING,
                                   intent=MISSING)


# --------------------------------------------------------------- fusion
def obs(source, station=19, utc=1e9, lights=None, intent=None, timed=False):
    return EmergencyVehicleObservation(
        station_id=station, source=source, lat=0., lon=0., arrival_time=utc,
        source_timestamp=utc-.05 if timed else None, lightbar_active=lights, siren_active=lights,
        response_type='emergency' if lights is not None else None, intent=intent,
        quality=quality_flags(time=timed, lightbar=lights is not None, siren=lights is not None,
                              response_type=lights is not None, intent=intent is not None))


INTENT = dict(intersection='x', requests=[dict(in_bound_lane=['lane', 3], out_bound=['lane', 7])],
              raw_requests=[])


def run(coord, seconds, start, sources, x=lambda t: -200.+15.*t, offset=None, check=None):
    """10 Hz per source; BSM at t, SRM 50 ms later. ``sources(t)`` -> active source names."""
    for k in range(int(round(seconds*10))):
        t = start+k*.1
        for src in sources(t):
            ts = t+(.05 if src == 'srm' else 0.)
            dx = (offset or {}).get(src, 0.)
            accepted, _ = coord.ingest(obs(src, utc=1e9+ts, lights=True if src == 'bsm' else None,
                                           intent=INTENT if src == 'srm' else None),
                                       x(ts)+dx, 0., ts, ts, True)
            assert accepted
        coord.step(t+.09, t+.09, (0., 0.), 0.)
        if check:
            check(t)


def test_bsm_and_srm_of_the_same_station_fuse_into_one_track():
    coord = EvCoordinator()
    run(coord, 2., 0., lambda t: ('bsm', 'srm'))
    assert list(coord.stations) == [19]
    st = coord.stations[19]
    assert st.inputs.active == 'bsm'
    status = coord.status(2.)['tracks'][0]['inputs']
    f = status['fields']
    assert f['position'] == dict(source='bsm', quality=MEASURED, field='coreData')
    assert f['speed']['source'] == 'bsm' and f['speed']['quality'] == DERIVED
    assert f['time']['quality'] == DERIVED and f['time']['mode'] == 'receipt'
    assert f['lightbar']['source'] == 'bsm' and f['lightbar']['value'] is True
    assert f['intent'] == dict(source='srm', quality=MEASURED, used=False)
    assert status['intent']['requests'][0]['out_bound'] == ['lane', 7]
    assert status['sources']['srm']['fresh'] and status['sources']['bsm']['warm']
    assert not status['position_conflict']['active']
    track = st.tracker.estimate(1.95)
    assert track.reliable and track.speed == pytest.approx(15., abs=.2)


def test_bsm_drop_falls_back_to_srm_without_a_track_gap_and_returns():
    coord = EvCoordinator()
    run(coord, 2., 0., lambda t: ('bsm', 'srm'))
    st = coord.stations[19]
    gen = st.tracker.estimate(1.95).generation
    seen = []

    def check(t):
        track = st.tracker.estimate(t+.09)
        assert track is not None and track.generation == gen      # no gap, same vehicle
        seen.append(st.inputs.active)
    run(coord, 2., 2., lambda t: ('srm',) if t < 3. else ('bsm', 'srm'), check=check)
    # Fallback within 0.5 s of the last BSM; back to BSM once its new track is warm.
    assert seen[:4] == ['bsm']*4 and 'srm' in seen[4:7]
    assert seen[-1] == 'bsm' and st.tracker.switches == 2
    assert coord.stations[19].settle['settling'] is False
    names = [(e[2], e[3]) for e in coord.events if e[1] == 19 and e[4] == 'input source switch']
    assert names == [('source bsm', 'source srm'), ('source srm', 'source bsm')]


def test_joint_acquisition_does_not_flap():
    """SRM first by a few ms, then BSM: one switch to the primary, none afterwards
    (sim 2026-12-04: the SRM track warmed one sample earlier and the source flapped)."""
    coord = EvCoordinator()
    for k in range(30):
        t = k*.1
        for src, dt in (('srm', 0.), ('bsm', .01)):
            coord.ingest(obs(src, utc=1e9+t+dt), -200.+15.*(t+dt), 0., t+dt, t+dt, True)
        coord.step(t+.09, t+.09, (0., 0.), 0.)
    st = coord.stations[19]
    assert st.inputs.active == 'bsm' and st.tracker.switches == 2     # bsm -> srm (first message) -> bsm
    assert [e for e in coord.events if e[4] == 'input source switch'] == [
        (.01, 19, 'source srm', 'source bsm', 'input source switch')]


def test_srm_only_legacy_feed_uses_srm_and_derives_kinematics():
    coord = EvCoordinator()
    run(coord, 2., 0., lambda t: ('srm',))
    st = coord.stations[19]
    assert st.inputs.active == 'srm' and st.tracker.switches == 1
    f = coord.status(2.)['tracks'][0]['inputs']['fields']
    assert f['position']['source'] == 'srm' and f['speed']['quality'] == DERIVED
    assert f['lightbar']['quality'] == MISSING and f['intent']['quality'] == MEASURED
    assert not any(e[4] == 'input source switch' for e in coord.events)


def test_conflicting_positions_same_id_make_the_track_unreliable_and_kinematics_stay_primary():
    coord = EvCoordinator()
    run(coord, 2., 0., lambda t: ('bsm', 'srm'), offset={'srm': 25.})
    st = coord.stations[19]
    status = coord.status(2.)['tracks'][0]
    c = status['inputs']['position_conflict']
    assert c['active'] and c['value'] == pytest.approx(25., abs=1.) and c['count'] > 10
    assert status['unreliable'].startswith('source conflict') and 'source conflict' in status['flags']
    assert len([e for e in coord.events if e[3] == 'unreliable']) == 1          # one onset event
    assert list(coord.stations) == [19]                                       # same id: no split
    assert st.inputs.active == 'bsm'
    assert st.tracker.estimate(1.95).x == pytest.approx(-200.+15.*1.9, abs=.5)   # BSM position
    # Small disagreement (GNSS noise) is not a conflict.
    coord = EvCoordinator()
    run(coord, 1., 0., lambda t: ('bsm', 'srm'), offset={'srm': 3.})
    assert not coord.stations[19].inputs.conflict.active


def test_primary_srm_and_disabled_inputs():
    coord = EvCoordinator(input_config=InputConfig(primary='srm'))
    run(coord, 2., 0., lambda t: ('bsm', 'srm'))
    assert coord.stations[19].inputs.active == 'srm'
    coord = EvCoordinator(input_config=InputConfig(primary='bsm', srm_enabled=False))
    accepted, reason = coord.ingest(obs('srm'), 0., 0., 0., 0., True)
    assert not accepted and 'disabled' in reason and coord.rejected_by_source['srm'] == 1
    for bad in (dict(primary='cam'), dict(bsm_enabled=False, srm_enabled=False),
                dict(primary='bsm', bsm_enabled=False), dict(fallback_after_s=0.),
                dict(position_conflict_m=math.nan)):
        with pytest.raises(ValueError):
            InputConfig(**bad)


def test_source_time_per_source_clock():
    """Each source has its own clock: a BSM with source time does not make the SRM
    (no source time) look replayed or stale, and vice versa."""
    coord = EvCoordinator()
    for k in range(20):
        t = k*.1
        a = coord.ingest(EmergencyVehicleObservation(
            19, 'bsm', 0., 0., 1e9+t, source_timestamp=1e9+t-.05, msg_count=k % 128,
            quality=quality_flags(time=True)), -200.+15*t, 0., t, t, True)
        b = coord.ingest(obs('srm', utc=1e9+t+.05), -200.+15*(t+.05), 0., t+.05, t+.05, True)
        assert a[0] and b[0]
    st = coord.stations[19]
    assert st.inputs.sources['bsm'].verdict.mode != 'receipt'
    assert st.inputs.sources['srm'].verdict.mode == 'receipt'
    coord.step(2., 2., (0., 0.), 0.)
    f = coord.status(2.)['tracks'][0]['inputs']['fields']
    assert f['time']['source'] == 'bsm' and f['time']['quality'] == MEASURED


def test_fused_tracker_generation_changes_on_reset_and_active_gap():
    coord = EvCoordinator()
    run(coord, 1., 0., lambda t: ('bsm',))
    st = coord.stations[19]
    g1 = st.tracker.estimate(.95).generation
    st.tracker.reset('ROS clock discontinuity')
    assert st.tracker.estimate(.95) is None
    run(coord, 1., 3., lambda t: ('bsm',))            # after a 2 s gap
    g2 = st.tracker.estimate(3.95).generation
    assert g2 != g1
    run(coord, 1., 6., lambda t: ('bsm',))            # BSM gap: the BSM track restarts
    assert st.tracker.estimate(6.95).generation not in (g1, g2)
    assert st.tracker.diagnostics()['source'] == 'bsm'


def test_input_stats_counts_reasons():
    s = InputStats()
    s.accept('bsm', 1.)
    s.reject('bsm', 'invalid secMark', 2.)
    s.reject('bsm', 'station 19 bsm: too old: age 1.3 s', 3.)
    s.ignore('srm')
    out = s.status()
    assert out['bsm']['accepted'] == 1 and out['bsm']['rejected'] == 2
    assert out['bsm']['reject_counts'] == {'invalid secMark': 1, 'station 19 bsm': 1}
    assert out['srm']['ignored'] == 1


# --------------------------------------------------- node callbacks (no ROS graph)
class FakeClock:
    def __init__(self):
        self.t = 0.

    def now(self):
        return SimpleNamespace(nanoseconds=int(self.t*1e9))


def fake_node(**inputs):
    from cuip_v2x_emergency_yield.ev_node import EvNodeMixin
    from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
    cfg = InputConfig(**inputs)
    clock = FakeClock()
    n = SimpleNamespace(
        input_config=cfg, input_stats=InputStats(), ev=EvCoordinator(input_config=cfg), ev_enabled=True,
        p={'monitored_station_ids': [], 'station_id': 19}, info=object(), parse_error='',
        projection=SimpleNamespace(forward=lambda lat, lon: ((lon-LON)*1e5, (lat-LAT)*1e5)),
        host_clock={'synced': True}, yield_station=None, get_clock=lambda: clock, clock=clock)
    n.ev_ingest = lambda o, x, y, a=None: EvNodeMixin.ev_ingest(n, o, x, y, a)
    n.on_bsm = lambda m: EvNodeMixin.on_bsm(n, m)
    n.on_srm = lambda m: EmergencyYieldNode.on_srm(n, m)
    return n


def test_node_callbacks_go_through_the_adapters_and_report_rejections():
    # The node stamps arrivals with the wall clock: the valid BSM carries the current
    # second of the minute (a fixed secMark made this test depend on when it ran).
    import time
    n = fake_node()
    n.on_bsm(SimpleNamespace(data=bsm(sec=int(time.time() % 60*1000))))
    n.on_srm(SimpleNamespace(data=srm()))
    n.on_bsm(SimpleNamespace(data=bsm(sec=70000)))
    n.on_bsm(SimpleNamespace(data=bsm(alerts=False)))
    n.on_srm(SimpleNamespace(data='{}'))
    stats = n.input_stats.status()
    assert stats['bsm']['accepted'] == 1 and stats['bsm']['rejected'] == 1
    assert stats['bsm']['reject_counts'] == {'invalid secMark': 1}
    assert stats['bsm']['ignored_stations']['19']['reason'] == 'ignored: not active: no vehicleAlerts'
    assert stats['srm']['accepted'] == 1 and stats['srm']['rejected'] == 1
    assert n.parse_error == 'malformed SRM structure'
    st = n.ev.stations[19]
    assert st.inputs.sources['bsm'].last_obs.lightbar_active is True
    assert st.inputs.intent['intersection'] == 'mlk_central'
    n = fake_node(bsm_enabled=False, primary='srm')
    n.on_bsm(SimpleNamespace(data=bsm()))
    assert n.input_stats.status()['bsm']['ignored'] == 1 and not n.ev.stations
