from collections import deque
"""Emergency-vehicle classifier: SRM time fields, latency/skew, tracker, route
geometry, classification and hysteresis, time trigger, follow law, arbitration,
divided-road detection, multi-station coordination. Pure (no ROS graph)."""
import json
import math
from types import SimpleNamespace

import pytest

from cuip_v2x_emergency_yield.srm_subscriber import parse_srm
from cuip_v2x_emergency_yield.ev_time import (StationClock, TimeConfig, source_time_utc, chrony_offset,
                                              host_synced)
from cuip_v2x_emergency_yield.emergency_tracker import EmergencyTracker, Track
from cuip_v2x_emergency_yield.route_geometry import Lane, LaneGraph, RouteCorridor
from cuip_v2x_emergency_yield.ev_classifier import (ClassifierConfig, EvClassifier, Facts, track_facts,
                                                    crossing_facts, RESPONSE)
from cuip_v2x_emergency_yield.follow_policy import FollowConfig, FollowBand, follow_limit
from cuip_v2x_emergency_yield.response_arbiter import (Entry, TriggerConfig, arbitrate, yield_trigger,
                                                       crossing_stop)
from cuip_v2x_emergency_yield.ev_coordinator import EvCoordinator, CoordinatorConfig, j2735_velocity
from cuip_v2x_emergency_yield.yield_decision import Config, Observation, YieldDecision


# ------------------------------------------------------------------ SRM
def srm(station=19, **body):
    value = {'requestor': {'id': ['stationID', station]},
             'requests': [{'request': {'inBoundLane': ['lane', 1], 'signalGroup': 1}}]}
    position = body.pop('position', None)
    if position is not None:
        value['requestor']['position'] = position
    value.update(body)
    return json.dumps({'vehicle_type': 'emergency', 'request_type': 'preemptionRequest', 'lat': 35.,
                       'lon': -85., 'intersection': 'x', 'srm': {'value': ['SignalRequestMessage', value]}})


def test_srm_optional_fields_decode_and_unavailable_values():
    s = parse_srm(srm(timeStamp=1000, second=59999, sequenceNumber=5,
                      position={'heading': 7200, 'speed': {'transmisson': 'unavailable', 'speed': 750}}))
    assert (s.minute_of_year, s.second_ms, s.msg_count) == (1000, 59999, 5)
    assert s.heading_deg == pytest.approx(90.) and s.speed_mps == pytest.approx(15.)
    s = parse_srm(srm(timeStamp=527040, second=65535, position={'heading': 28800, 'speed': 8191}))
    assert s.minute_of_year is None and s.second_ms is None and s.heading_deg is None and s.speed_mps is None
    legacy = parse_srm(srm())
    assert legacy.second_ms is None and legacy.heading_deg is None


@pytest.mark.parametrize('body', [dict(second=-1), dict(second=1.5), dict(timeStamp=527041),
                                  dict(sequenceNumber=128), dict(position={'heading': 'n'}),
                                  dict(position={'speed': {'speed': 9000}}), dict(position=[1])])
def test_srm_optional_fields_reject_wrong_types_and_ranges(body):
    with pytest.raises(ValueError):
        parse_srm(srm(**body))


def test_station_allowlist():
    assert parse_srm(srm(20), 19, ()).station_id == 20          # empty: all stations
    assert parse_srm(srm(20), 19, (20, 21)).station_id == 20
    with pytest.raises(ValueError, match='unmonitored'):
        parse_srm(srm(22), 19, (20, 21))
    with pytest.raises(ValueError, match='unmonitored'):
        parse_srm(srm(20), 19)                                    # legacy single station


# ----------------------------------------------------------------- time
def test_source_time_minute_and_year_resolution():
    receipt = 1_700_000_000.3     # 2023-11-14T22:13:20.3Z
    minute = math.floor(receipt/60)
    assert source_time_utc(None, int((receipt-minute*60)*1000)-200, receipt) == pytest.approx(receipt-.2, abs=1e-3)
    # Received just after a minute boundary, sent just before it.
    late = minute*60+.1
    assert source_time_utc(None, 59900, late) == pytest.approx(minute*60-.1, abs=1e-6)
    import calendar
    year_start = calendar.timegm((2024, 1, 1, 0, 0, 0))
    assert source_time_utc(0, 100, year_start+.5) == pytest.approx(year_start+.1)
    # New Year: sent in the last minute of 2023, received in 2024.
    assert source_time_utc(525599, 59900, year_start+.2) == pytest.approx(year_start-.1, abs=1e-6)
    assert source_time_utc(None, None, receipt) is None


def feed(clock, n, latency, start=1000., period=.1, jitter=lambda k: 0., synced=True, skew=0.):
    out = []
    for k in range(n):
        src = start+k*period
        out.append(clock.update(src+latency+jitter(k), src+skew, k % 128, synced))
    return out


def test_validated_source_time_corrects_latency_and_rejects_replay():
    clock = StationClock(TimeConfig())
    v = feed(clock, 10, .3, jitter=lambda k: .05*(k % 3))
    assert all(x.accepted for x in v)
    assert v[0].mode == 'source_relative' and 'clock_validation_pending' in v[0].flags
    assert v[-1].mode == 'source_validated'
    # Jitter removed (o - o_min); the constant latency goes to extrapolation only.
    assert v[-1].correction_s == pytest.approx(.05*(9 % 3)) and v[-1].latency_s == pytest.approx(.3)
    assert v[0].correction_s == pytest.approx(0.) and v[0].latency_s == 0.
    # Replay of an older message and a duplicate source time are dropped.
    assert not clock.update(1002., 1000.5, 99, True).accepted
    assert not clock.update(1002., 1000.9, 10, True).accepted


def test_too_old_rejected_and_future_skew_flagged_not_trusted():
    clock = StationClock(TimeConfig())
    v = feed(clock, 5, 1.5)
    assert not any(x.accepted for x in v) and 'too old' in v[0].reason
    clock = StationClock(TimeConfig())
    v = feed(clock, 10, .1, skew=2.)          # sender clock 2 s ahead
    assert all(x.accepted for x in v)
    assert v[-1].mode == 'source_relative' and 'clock_skew_detected' in v[-1].flags
    assert v[-1].correction_s == pytest.approx(0.)        # never looks fresher than receipt
    clock = StationClock(TimeConfig(source='source'))
    assert not feed(clock, 1, .1, skew=2.)[0].accepted


def test_unsynced_host_and_receipt_modes():
    clock = StationClock(TimeConfig())
    v = feed(clock, 10, 5., synced=False)    # cannot judge the age without a synced host
    assert all(x.accepted and x.mode == 'source_relative' for x in v)
    assert 'host_clock_unsynced' in v[-1].flags
    clock = StationClock(TimeConfig(source='receipt'))
    v = feed(clock, 3, .3)
    assert all(x.mode == 'receipt' and x.correction_s == 0 for x in v)
    clock = StationClock(TimeConfig(source='source'))
    assert not clock.update(1., None, None, True).accepted
    clock = StationClock(TimeConfig())
    assert clock.update(1., None, 3, True).flags == ['no_source_time']
    assert not clock.update(1.1, None, 3, True).accepted       # repeated msgCount
    assert clock.update(1.2, None, 4, True).accepted


def test_relative_mode_removes_jitter_from_velocity():
    """Receipt times with 0.1 s jitter give a noisy regression; source spacing does not."""
    def run(source):
        tracker, clock = EmergencyTracker(), StationClock(TimeConfig(source=source))
        for k in range(15):
            src = 1000.+.1*k
            rcv = src+.3+(.1 if k % 2 else 0.)
            v = clock.update(rcv, src, k, True)
            tracker.update(rcv-v.correction_s, 15.*.1*k, 0.)
        return tracker.estimate(1000.+.1*14+.3+.1)
    noisy, clean = run('receipt'), run('auto')
    assert abs(clean.vx-15.) < .05 and clean.reliable
    assert abs(noisy.vx-15.) > abs(clean.vx-15.)


def test_host_clock_parsing():
    class R:
        def __init__(self, out, code=0):
            self.stdout, self.returncode = out, code
    line = 'AC1C000B,172.28.0.11,3,1796322389.25,0.000664265,-0.0006,0.00027,-13.9,-0.08,0.67,0.03,0.0006,259.7,Normal'
    assert chrony_offset(lambda *a, **k: R(line)) == (True, pytest.approx(0.000664265), 'chrony')
    assert host_synced('auto', .0001, lambda *a, **k: R(line))['synced'] is False
    assert chrony_offset(lambda *a, **k: R(line.replace('Normal', 'Not synchronised')))[0] is False
    assert host_synced('assume_synced', .05)['synced'] and not host_synced('unsynced', .05)['synced']


# -------------------------------------------------------------- tracker
def test_tracker_extrapolates_reliable_track_capped():
    tracker = EmergencyTracker()
    for k in range(10):
        tracker.update(.1*k, 20.*.1*k, 0.)
    track = tracker.estimate(.9+.3, max_extrapolation_s=1.)
    assert track.x == pytest.approx(18.+6., abs=.1) and track.extrapolated_s == pytest.approx(.3)
    assert tracker.estimate(.9+.3).x == pytest.approx(18.)                      # default: none
    tracker2 = EmergencyTracker(timeout=5.)
    for k in range(10):
        tracker2.update(.1*k, 20.*.1*k, 0.)
    assert tracker2.estimate(.9+3., max_extrapolation_s=1.).extrapolated_s == pytest.approx(1.)


def test_tracker_keeps_reported_velocity_and_unique_generations():
    a, b = EmergencyTracker(), EmergencyTracker()
    assert a.generation != b.generation
    a.update(0., 0., 0., reported=j2735_velocity(90., 15.))       # east
    t = a.estimate(0.)
    assert not t.reliable and t.reported_vx == pytest.approx(15.) and abs(t.reported_vy) < 1e-9


# ------------------------------------------------------------ geometry
def lane(lid, pts, **kw):
    return Lane(id=lid, center=pts, **kw)


def road_graph(opposite_offset=3.5, divided_gap=0.):
    """Eastbound route y=0 (lanes 1, 2, 3); westbound lanes at y=+opposite_offset;
    a parallel eastbound street y=60; a northbound street x=500 crossing at (500, 0)."""
    half = 1.75
    east = [lane(1, [(-2000., 0.), (0., 0.)], left=[(-2000., half), (0., half)], succ=[2]),
            lane(2, [(0., 0.), (1000., 0.)], left=[(0., half), (1000., half)], pred=[1], succ=[3]),
            lane(3, [(1000., 0.), (2000., 0.)], left=[(1000., half), (2000., half)], pred=[2])]
    y, yl = opposite_offset, half+divided_gap
    west = [lane(11, [(2000., y), (0., y)], left=[(2000., yl), (0., yl)], succ=[12]),
            lane(12, [(0., y), (-2000., y)], left=[(0., yl), (-2000., yl)], pred=[11])]
    parallel = [lane(21, [(-2000., 60.), (2000., 60.)])]
    cross = [lane(31, [(500., -800.), (500., -10.)], succ=[32]),
             lane(32, [(500., -10.), (500., 10.)], pred=[31], succ=[33], turn_direction='straight'),
             lane(33, [(500., 10.), (500., 800.)], pred=[32])]
    return LaneGraph(east+west+parallel+cross)


@pytest.fixture
def corridor():
    return RouteCorridor(road_graph(), [2, 3], [[2], [3]], lookback_m=1500., lookahead_m=500.)


def test_corridor_stations_lookback_and_projection(corridor):
    assert corridor.s0[2] == 0. and corridor.s0[3] == 1000. and corridor.s0[1] == -2000.
    assert corridor.role[1] == 'lookback'
    p = corridor.project(-300., 1.)
    assert p.s == pytest.approx(-300.) and p.d == pytest.approx(1.) and p.lane_id == 1
    assert corridor.project(100., 3.5).d == pytest.approx(3.5)   # opposite lane, left


def test_predicted_paths_and_first_conflict(corridor):
    paths, start = corridor.predicted_paths(500., -300., math.pi/2, 600.)
    assert start == 31 and len(paths) == 1
    hit = corridor.first_conflict(paths[0], 0., 2000., radius=2.)
    assert hit[0] == pytest.approx(298., abs=2.5) and hit[1] == pytest.approx(500., abs=2.5)
    paths, start = corridor.predicted_paths(0., 60., 0., 600.)
    assert start == 21 and corridor.first_conflict(paths[0], 0., 2000.) is None


def test_divided_road_detection():
    undivided = RouteCorridor(road_graph(), [2], [[2]])
    assert undivided.divided_status(2)[0] == 'undivided'
    divided = RouteCorridor(road_graph(opposite_offset=6.5, divided_gap=3.), [2], [[2]])
    status, evidence = divided.divided_status(2)
    assert status == 'divided' and evidence['gap_median_m'] == pytest.approx(3.)
    lonely = RouteCorridor(LaneGraph([lane(2, [(0., 0.), (100., 0.)], left=[(0., 1.75), (100., 1.75)])]), [2])
    assert lonely.divided_status(2)[0] == 'no_opposite'
    barrier = LaneGraph([lane(2, [(0., 0.), (100., 0.)], left=[(0., 1.75), (100., 1.75)], left_type='road_border')])
    assert RouteCorridor(barrier, [2]).divided_status(2)[0] == 'divided'


# ---------------------------------------------------------- classifier
def mk(x, y, vx=0., vy=0., reliable=True, t=0.):
    return Track(x, y, vx, vy, t, math.hypot(vx, vy), reliable, 1)


def classify(corridor, track, ego=(0., 0.), ego_speed=11., seconds=3., c=ClassifierConfig()):
    cl = EvClassifier(c)
    f = None
    for k in range(int(seconds*10)+1):
        f = track_facts(corridor, track, ego, ego_speed, c)
        f.crossing = crossing_facts(corridor, track, f, c, ego_speed) if (
            abs(f.d_lat) > c.corridor_half_width_m or f.heading_rel is not None and
            min(abs(f.heading_rel), abs(abs(f.heading_rel)-math.pi)) > c.heading_tolerance_rad) else None
        cl.step(.1*k, f)
    return cl.cls, f


@pytest.mark.parametrize('track, ego_speed, expected', [
    (mk(-300., 0., 15.), 11., 'BEHIND_APPROACHING'),
    (mk(-300., 0., 8.), 11., 'BEHIND_NOT_CLOSING'),
    (mk(300., 0., 5.), 11., 'AHEAD_MOVING'),
    (mk(300., 0., 0.), 11., 'AHEAD_STOPPED'),
    (mk(300., 3.5, -15.), 11., 'ONCOMING'),
    (mk(300., .3, -15.), 11., 'WRONG_WAY'),
    (mk(-300., 3.5, -15.), 11., 'PASSED'),
    (mk(0., 60., 15.), 11., 'IRRELEVANT'),
    (mk(0., 60., -15.), 11., 'IRRELEVANT'),
    (mk(500., -200., 0., 15.), 11., 'IRRELEVANT'),     # crossing, arrival windows apart
    (mk(500., -500., 0., 15.), 15., 'CROSSING'),       # ego at 500/15 = 33 s, ambulance 33 s
    (mk(100., 0., reliable=False), 11., 'UNKNOWN_AHEAD'),
    (mk(-100., 0., reliable=False), 11., 'UNKNOWN_BEHIND'),
    (mk(0., 400., reliable=False), 11., 'UNKNOWN'),
])
def test_classification_table(corridor, track, ego_speed, expected):
    assert classify(corridor, track, ego_speed=ego_speed)[0] == expected


def test_stopped_ahead_without_scene_geometry_never_on_scene(corridor):
    # ON_SCENE needs the on-scene geometry (test_move_over.py); a dwell alone is not enough.
    assert classify(corridor, mk(300., 0.), seconds=30.)[0] == 'AHEAD_STOPPED'


def facts(**kw):
    base = dict(valid=True, reliable=True, distance=300., s_rel=-300., d_lat=0., heading_rel=0., speed=15.,
                v_along=15., ego_speed=11.)
    base.update(kw)
    return Facts(**base)


def test_hysteresis_speed_band_and_relax_time():
    cl = EvClassifier(ClassifierConfig())
    t = 0.
    for _ in range(10):
        cl.step(t, facts(s_rel=300., speed=5., v_along=5.)); t += .1
    assert cl.cls == 'AHEAD_MOVING'
    # 1.5 m/s is inside the 1.0..2.0 band: stays moving.
    for _ in range(30):
        cl.step(t, facts(s_rel=300., speed=1.5, v_along=1.5, heading_rel=None)); t += .1
    assert cl.cls == 'AHEAD_MOVING'
    # Stationary: HOLD_BEHIND is more protective -> escalates after 0.5 s.
    for _ in range(7):
        cl.step(t, facts(s_rel=300., speed=.2, v_along=.2, heading_rel=None)); t += .1
    assert cl.cls == 'AHEAD_STOPPED'
    # Moving again: relaxing needs 2 s.
    for _ in range(15):
        cl.step(t, facts(s_rel=300., speed=5., v_along=5.)); t += .1
    assert cl.cls == 'AHEAD_STOPPED'
    for _ in range(7):
        cl.step(t, facts(s_rel=300., speed=5., v_along=5.)); t += .1
    assert cl.cls == 'AHEAD_MOVING'


@pytest.mark.parametrize('field, inside, band, outside', [
    ('d_lat', 7.9, 9., 10.5),           # corridor 8 m + 2 m hysteresis
    ('heading_rel', .55, .7, .8),       # 0.6 rad + 0.15
])
def test_band_edges_do_not_flicker(field, inside, band, outside):
    cl = EvClassifier(ClassifierConfig())
    t = 0.
    for _ in range(10):
        cl.step(t, facts(**{field: inside})); t += .1
    assert cl.cls == 'BEHIND_APPROACHING'
    for k in range(100):   # oscillating within the band: no class change
        cl.step(t, facts(**{field: band if k % 2 else inside})); t += .1
    assert cl.cls == 'BEHIND_APPROACHING' and cl.transitions == 1
    for _ in range(25):
        cl.step(t, facts(**{field: outside})); t += .1
    assert cl.cls == 'IRRELEVANT'


def test_beside_band_keeps_side_and_short_blips_are_ignored():
    cl = EvClassifier(ClassifierConfig())
    t = 0.
    for _ in range(10):
        cl.step(t, facts(s_rel=-20.)); t += .1
    assert cl.cls == 'BEHIND_APPROACHING'
    for _ in range(30):                 # within +-5 m of the ego: still 'behind'
        cl.step(t, facts(s_rel=3.)); t += .1
    assert cl.cls == 'BEHIND_APPROACHING'
    cl2 = EvClassifier(ClassifierConfig())
    for k in range(10):
        cl2.step(k*.1, facts(s_rel=300., speed=5., v_along=5.))
    for k in range(10, 13):             # 0.3 s stationary blip < 0.5 s escalate time
        cl2.step(k*.1, facts(s_rel=300., speed=.1, v_along=.1, heading_rel=None))
    cl2.step(1.3, facts(s_rel=300., speed=5., v_along=5.))
    assert cl2.cls == 'AHEAD_MOVING' and cl2.transitions == 1


def test_wrong_way_lateral_hysteresis():
    cl = EvClassifier(ClassifierConfig())
    t = 0.
    f = dict(s_rel=200., heading_rel=math.pi, v_along=-15.)
    for _ in range(6):
        cl.step(t, facts(d_lat=.5, **f)); t += .1
    assert cl.cls == 'WRONG_WAY'
    for k in range(40):                 # GNSS noise up to 2.1 m: stays WRONG_WAY (1.6 + 0.6)
        cl.step(t, facts(d_lat=2.1 if k % 2 else 1., **f)); t += .1
    assert cl.cls == 'WRONG_WAY'


# --------------------------------------------------- trigger and follow
def test_time_trigger_behind_and_distance_backstop():
    c = TriggerConfig(trigger_mode='time', trigger_time_s=30.)
    assert yield_trigger('BEHIND_APPROACHING', facts(s_rel=-449., v_along=15.), c)[0]       # 29.9 s
    trig, tau, _ = yield_trigger('BEHIND_APPROACHING', facts(s_rel=-460., v_along=15., distance=460.), c)
    assert not trig and tau == pytest.approx(30.67, abs=.01)
    assert yield_trigger('BEHIND_APPROACHING', facts(s_rel=-90., v_along=.05, distance=90.), c)[0]
    d = TriggerConfig(trigger_mode='distance')
    assert not yield_trigger('BEHIND_APPROACHING', facts(s_rel=-449., v_along=15., distance=449.), d)[0]
    assert yield_trigger('BEHIND_APPROACHING', facts(s_rel=-99., distance=99.), d)[0]
    for cls in ('IRRELEVANT', 'AHEAD_MOVING', 'AHEAD_STOPPED', 'PASSED', 'UNKNOWN'):
        assert not yield_trigger(cls, facts(distance=10., s_rel=10.), c)[0]
    assert yield_trigger('BEHIND_NOT_CLOSING', facts(s_rel=-40., distance=40.), c)[0]
    assert not yield_trigger('BEHIND_NOT_CLOSING', facts(s_rel=-60., distance=60.), c)[0]
    assert yield_trigger('WRONG_WAY', facts(s_rel=900., distance=900.), c)[0]


def test_oncoming_meeting_time_trigger():
    off = TriggerConfig(trigger_mode='time', oncoming_enabled=False)
    on = TriggerConfig(trigger_mode='time', oncoming_enabled=True, oncoming_trigger_time_s=20.)
    f = facts(s_rel=500., v_along=-15., ego_speed=11., distance=500.)     # meet in 19.2 s
    assert not yield_trigger('ONCOMING', f, off)[0]
    trig, tau, _ = yield_trigger('ONCOMING', f, on)
    assert trig and tau == pytest.approx(500/26.)
    assert not yield_trigger('ONCOMING', facts(s_rel=600., v_along=-15., distance=600.), on)[0]


def test_queue_stop_behind_a_stopped_vehicle():
    """AHEAD_STOPPED (red light, traffic): front bumper stop_behind_unconfirmed_m (20 m)
    behind the rear edge, not min_follow_distance_m; BSM length moves the stop point."""
    from cuip_v2x_emergency_yield.follow_policy import stop_limit_behind
    c = FollowConfig()
    at = 20.+3.5+4.049                              # default 7 m vehicle, pacifica front
    assert stop_limit_behind(at, None, 0., c).limit == 0.
    assert stop_limit_behind(at+.1, None, 0., c).limit == 0.          # below min_speed_mps
    gap = 50.
    v = stop_limit_behind(at+gap, None, 5., c).limit
    assert v == pytest.approx(-1.5+math.sqrt(1.5**2+2*gap))           # v*t_r + v^2/2a = gap
    assert stop_limit_behind(at+1., 10., 0., c).limit == 0.            # 10 m long: 1.5 m further back
    near = stop_limit_behind(at+10., None, 11., c)
    assert near.hard and near.exceeds_max                               # 121/20 m/s^2 needed


def test_follow_for_queues_stopped_follows_moving_holds_unknown():
    from cuip_v2x_emergency_yield.response_arbiter import follow_for
    c = FollowConfig()
    f = lambda s, v=0.: SimpleNamespace(s_rel=s, v_along=v)
    stop = follow_for(Entry(19, 'AHEAD_STOPPED', f(27.6)), c, 0.)
    assert stop.limit == 0.
    assert follow_for(Entry(19, 'AHEAD_STOPPED', f(60.)), c, 0.).limit > 0.        # creeps up to the queue point
    moving = follow_for(Entry(19, 'AHEAD_MOVING', f(27.6, 4.)), c, 0.)
    assert moving.limit == pytest.approx(4.*27.6/152.4)                              # proportional floor: gap opens
    assert follow_for(Entry(19, 'UNKNOWN_AHEAD', f(100.)), c, 0.).limit == 0.       # unknown: 152.4 m hold
    assert follow_for(Entry(19, 'ON_SCENE', f(27.6)), c, 0.).limit == 0.            # Move Over off: queued too


def test_follow_law():
    c = FollowConfig()
    assert follow_limit(152.4, 5., 11., c).limit == pytest.approx(5.)
    assert follow_limit(252.4, 5., 11., c).limit == pytest.approx(math.sqrt(25+200))
    stop = follow_limit(152.4, 0., 0., c)
    assert stop.limit == 0. and not stop.hard
    assert follow_limit(152.5, 0., 0., c).limit == 0.          # below min_speed_mps -> hold
    near = follow_limit(160., 5., 15., c)
    assert near.hard and near.required_decel == pytest.approx((225-25)/(2*7.6))
    assert near.exceeds_max
    band = FollowBand(c)
    assert band.step(299.) and band.step(310.) and not band.step(321.) and not band.step(310.)


def test_crossing_stop_feasibility():
    c = TriggerConfig(crossing_enabled=True)
    f = facts(s_rel=900., ego_speed=11., crossing=dict(conflict_ahead_m=110.))
    x = crossing_stop(f, c)
    assert x['feasible'] and not x['hard'] and x['limit'] == pytest.approx(-1.5+math.sqrt(1.5**2+2*(100.-4.049)))   # front bumper 10 m short
    x = crossing_stop(facts(ego_speed=11., crossing=dict(conflict_ahead_m=30.)), c)
    assert x['hard'] and x['feasible'] and x['required_decel_mps2'] == pytest.approx(121/(2*(20.-4.049)), abs=.01) or not x['feasible']
    assert not crossing_stop(facts(ego_speed=15., crossing=dict(conflict_ahead_m=20.)), c)['feasible']


def entry(station, cls, distance, trigger=False, tau=math.inf, follow=None):
    return Entry(station, cls, facts(distance=distance), trigger, tau, 'x', follow)


def test_arbiter_priority_minimum_limit_and_release():
    c = TriggerConfig()
    fa, fb = follow_limit(200., 5., 11.), follow_limit(170., 0., 11.)
    d = arbitrate([entry(1, 'AHEAD_MOVING', 200., follow=fa), entry(2, 'AHEAD_STOPPED', 170., follow=fb),
                   entry(3, 'BEHIND_APPROACHING', 400., True, 25.)], False, None, c)
    assert d.focus == 3 and d.trigger and d.velocity_limit == pytest.approx(fb.limit)
    d = arbitrate([entry(1, 'IRRELEVANT', 20.), entry(2, 'BEHIND_NOT_CLOSING', 300.)], False, None, c)
    assert not d.trigger and d.focus == 2 and d.velocity_limit is None
    # Yield active for 3: another vehicle asking for a yield blocks the release.
    d = arbitrate([entry(3, 'AHEAD_MOVING', 200.), entry(4, 'BEHIND_APPROACHING', 300., True)], True, 3, c)
    assert d.focus == 3 and not d.clear
    d = arbitrate([entry(3, 'AHEAD_MOVING', 200.), entry(4, 'BEHIND_NOT_CLOSING', 300.)], True, 3, c)
    assert d.clear
    d = arbitrate([entry(3, 'AHEAD_MOVING', 120.)], True, 3, c)
    assert not d.clear                                            # inside the release distance
    d = arbitrate([entry(3, 'BEHIND_APPROACHING', 400.)], True, 3, c)
    assert not d.clear                                            # still a yield class
    # A suppressed station cannot start a yield; its follow limit still applies.
    e = entry(5, 'BEHIND_APPROACHING', 90., True)
    e.suppressed = True
    assert not arbitrate([e], False, None, c).trigger


def test_yield_decision_overrides():
    pol = YieldDecision(Config())
    o = dict(valid=True, autonomous=True, route_ready=True, distance=400., sample_time=0.)
    for k in range(7):
        pol.step(k*.1, Observation(trigger=True, **o))
    assert pol.active                                   # 400 m but the classifier triggers
    pol2 = YieldDecision(Config())
    for k in range(7):
        pol2.step(k*.1, Observation(trigger=False, **dict(o, distance=20.)))
    assert not pol2.active                              # 20 m but irrelevant


# --------------------------------------------------------- coordinator
class FakeSrm:
    def __init__(self, station, minute=None, second=None, count=None, heading=None, speed=None):
        self.station_id, self.minute_of_year, self.second_ms = station, minute, second
        self.msg_count, self.heading_deg, self.speed_mps = count, heading, speed


def ingest(coord, fake, x, y, ros_now, utc_now, mono_now, synced, protected=(), source='srm'):
    """Coordinator input through an observation (as the SRM adapter builds it)."""
    from cuip_v2x_emergency_yield.ev_input import EmergencyVehicleObservation, quality_flags
    src = source_time_utc(fake.minute_of_year, fake.second_ms, utc_now)
    obs = EmergencyVehicleObservation(
        station_id=fake.station_id, source=source, lat=0., lon=0., arrival_time=utc_now, source_timestamp=src,
        heading_deg=fake.heading_deg, speed_mps=fake.speed_mps, msg_count=fake.msg_count,
        quality=quality_flags(heading=fake.heading_deg is not None, speed=fake.speed_mps is not None,
                              time=src is not None))
    return coord.ingest(obs, x, y, ros_now, mono_now, synced, protected=protected)


def drive(coord, stations, seconds, ego=(0., 0.), ego_speed=11., yield_active=False, yield_station=None,
          start=0.):
    """stations: {id: f(t) -> (x, y)}; ego fixed. Returns the last decision."""
    d = None
    for k in range(int(seconds*10)):
        t = start+k*.1
        for sid, pos in stations.items():
            x, y = pos(t)
            ingest(coord, FakeSrm(sid), x, y, t, 1e9+t, t, True)
        d = coord.step(t, t, ego, ego_speed, yield_active, yield_station)
    return d


def test_coordinator_multi_station_and_relevance(corridor):
    coord = EvCoordinator(CoordinatorConfig(), TimeConfig(), ClassifierConfig(),
                          TriggerConfig(trigger_mode='time', trigger_time_s=31.), FollowConfig())
    coord.set_corridor(corridor)
    d = drive(coord, {19: lambda t: (-500.+15.*t, 0.),       # behind, approaching 15 m/s
                      20: lambda t: (250.+5.*t, 0.),          # ahead, slower
                      21: lambda t: (-100.+15.*t, 60.)}, 3.)  # parallel street
    classes = {s: coord.station(s).classifier.cls for s in (19, 20, 21)}
    assert classes == {19: 'BEHIND_APPROACHING', 20: 'AHEAD_MOVING', 21: 'IRRELEVANT'}
    assert d.focus == 19 and d.trigger                        # gap ~456 m / 15 m/s = 30.4 s <= 31 s
    entry19 = coord.station(19).entry
    assert entry19.tau == pytest.approx(-entry19.facts.s_rel/entry19.facts.v_along)
    assert d.velocity_limit is not None and d.limit_source.startswith('ahead_moving')
    status = coord.status(3.)
    assert {t['station'] for t in status['tracks']} == {19, 20, 21}


def test_coordinator_late_detection_and_unavailable_corridor(corridor):
    coord = EvCoordinator(trigger_config=TriggerConfig(trigger_mode='time', trigger_time_s=31.))
    drive(coord, {19: lambda t: (-200.+15.*t, 0.)}, 2.)
    assert coord.decision.focus is None and coord.status(2.)['available'] is False
    coord.set_corridor(corridor)
    drive(coord, {19: lambda t: (-200.+15.*t, 0.)}, 2., start=2.)
    assert coord.station(19).late_detection is not None
    assert coord.station(19).late_detection['cls'] == 'BEHIND_APPROACHING'


def test_coordinator_max_tracks_evicts_oldest_not_protected(corridor):
    coord = EvCoordinator(CoordinatorConfig(max_tracks=2))
    coord.set_corridor(corridor)
    # Distinct positions: stations at one point would be associated as one vehicle.
    ingest(coord, FakeSrm(1), 0., 0., 0., 1e9, 0., True)
    ingest(coord, FakeSrm(2), 100., 0., 0., 1e9, 1., True)
    assert ingest(coord, FakeSrm(3), 200., 0., 0., 1e9, 2., True, protected=(1,))[0]
    assert set(coord.stations) == {1, 3}
    assert not ingest(coord, FakeSrm(4), 300., 0., 0., 1e9, 3., True, protected=(1, 3))[0]


def test_coordinator_lost_tracks_forgotten_except_yield_station(corridor):
    coord = EvCoordinator(CoordinatorConfig(lost_forget_s=2.))
    coord.set_corridor(corridor)
    ingest(coord, FakeSrm(1), -100., 0., 0., 1e9, 0., True)
    ingest(coord, FakeSrm(2), -200., 0., 0., 1e9, 0., True)
    coord.step(5., 5., (0., 0.), 0., True, 1)
    assert set(coord.stations) == {1}


def test_route_at_the_map_edge_is_extended():
    graph = LaneGraph([lane(2, [(0., 0.), (1000., 0.)])])
    corridor = RouteCorridor(graph, [2], lookback_m=1500., lookahead_m=500.)
    assert corridor.open_ends == dict(start=True, end=True)
    p = corridor.project(-300., 1.)
    assert p.s == pytest.approx(-300.) and p.distance == pytest.approx(1.)
    assert corridor.project(-1700., 0.).distance > 100.          # beyond the extension cap
    joined = RouteCorridor(road_graph(), [2, 3], [[2], [3]])
    assert joined.open_ends == dict(start=False, end=True)


def test_time_base_is_stable_across_validation_changes():
    """Mode changes (pending -> validated -> jitter too high) must not shift sample times."""
    clock = StationClock(TimeConfig(max_latency_jitter_s=.12))
    samples = []
    for k in range(40):
        src = 1000.+.1*k
        jitter = .15 if k in (20, 21) else .05*(k % 2)
        v = clock.update(src+.3+jitter, src, k, True)
        samples.append((src+.3+jitter)-v.correction_s-src)
    modes = {clock.update(1100., 1099.9, 99, True).mode}
    spread = max(samples)-min(samples)
    assert spread < .051, spread


def test_time_trigger_hysteresis():
    c = TriggerConfig(trigger_mode='time', trigger_time_s=30.)
    f = facts(s_rel=-15.*31., v_along=15., distance=465.)        # tau 31 s
    assert not yield_trigger('BEHIND_APPROACHING', f, c)[0]
    assert yield_trigger('BEHIND_APPROACHING', f, c, was_triggered=True)[0]
    assert not yield_trigger('BEHIND_APPROACHING', facts(s_rel=-15.*32.5, v_along=15., distance=490.), c, True)[0]


def test_validated_latency_is_extrapolated():
    tracker = EmergencyTracker()
    for k in range(10):
        tracker.update(.1*k, 20.*.1*k, 0.)
    assert tracker.estimate(.9, 1., latency_s=.3).x == pytest.approx(18.+6., abs=.1)


def test_o_min_drop_does_not_inflate_speed():
    """Early in a track o_min falls as lower-latency messages arrive; the stored
    samples are rebased so the speed estimate stays exact (s2_reorder_drop)."""
    from cuip_v2x_emergency_yield.ev_coordinator import EvCoordinator
    clock, tracker = StationClock(TimeConfig()), EmergencyTracker()
    lat = [.6, .5, .45, .4, .3, .25, .2, .2, .2, .2]       # falling latency: o_min drops every message
    for k, l in enumerate(lat):
        src = 1000.+.1*k
        v = clock.update(src+l, src, k, True)
        tracker.shift(v.rebase_s)
        tracker.update(src+l-v.correction_s, 15.*.1*k, 0.)
    assert tracker.estimate(1000.9+.2).speed == pytest.approx(15., abs=.01)


def _feed(clock, tracker, delays, t0=1000., rate=10., v=15.):
    """Feed messages with the given per-message delays; return speed estimates."""
    speeds = []
    for k, d in enumerate(delays):
        src = t0+k/rate
        verdict = clock.update(src+d, src, k % 128, True)
        assert verdict.accepted, verdict.reason
        tracker.shift(verdict.rebase_s)
        tracker.update(src+d-verdict.correction_s, v*k/rate, 0.)
        est = tracker.estimate(src+d-verdict.correction_s)
        if est and est.reliable:
            speeds.append(est.speed)
    return speeds, verdict


def test_delay_step_increase_follows_after_delay_window():
    """Permanent delay rise (path change): o_min follows after delay_window_s; the
    speed stays exact through the step and the rebase; nothing is rejected."""
    cfg = TimeConfig(delay_window_s=60.)
    clock, tracker = StationClock(cfg), EmergencyTracker()
    speeds, v = _feed(clock, tracker, [.2]*700+[.6]*700)
    assert min(speeds) == pytest.approx(15., abs=1e-6) and max(speeds) == pytest.approx(15., abs=1e-6)
    assert clock.offset_stats()[0] == pytest.approx(.6)              # window has moved past the old minimum
    assert v.correction_s == pytest.approx(0., abs=1e-9)
    assert clock.rejected == 0


def test_delay_step_increase_before_window_expiry():
    clock, tracker = StationClock(TimeConfig(delay_window_s=60.)), EmergencyTracker()
    _, v = _feed(clock, tracker, [.2]*100+[.6]*100)                  # 10 s after the step
    assert clock.offset_stats()[0] == pytest.approx(.2)               # old minimum still in the window
    assert v.correction_s == pytest.approx(.4)


def test_delay_step_decrease_rebases_at_once():
    clock, tracker = StationClock(TimeConfig()), EmergencyTracker()
    speeds, v = _feed(clock, tracker, [.6]*100+[.2]*100)
    assert clock.offset_stats()[0] == pytest.approx(.2)
    assert min(speeds) == pytest.approx(15., abs=1e-6) and max(speeds) == pytest.approx(15., abs=1e-6)
    assert v.correction_s == pytest.approx(0., abs=1e-9)


def test_delay_window_must_be_positive():
    with pytest.raises(ValueError):
        TimeConfig(delay_window_s=0.)


def test_settle_state():
    from cuip_v2x_emergency_yield.ev_coordinator import SettleConfig, settle_state
    c = SettleConfig()
    ok, d = settle_state(c, 10., 9.5, 6, [(9.6, 15.), (9.8, 15.), (10., 15.)])
    assert not ok and d['waiting_for'] == ['age'] and d['settling']
    ok, d = settle_state(c, 10., 8.5, 4, [(9.6, 15.), (9.8, 15.), (10., 15.)])
    assert not ok and d['waiting_for'] == ['samples']
    ok, d = settle_state(c, 10., 8.5, 20, [(9.6, 12.), (9.8, 15.), (10., 18.9)])
    assert not ok and d['waiting_for'] == ['speed_spread'] and d['speed_std_mps'] > 1.5
    ok, d = settle_state(c, 10., 8.5, 20, [(9.6, 15.2), (9.8, 15.), (10., 14.9)])
    assert ok and not d['settling']


def test_settling_blocks_only_speed_dependent_triggers():
    c = TriggerConfig(trigger_mode='time', trigger_time_s=30.)
    far = facts(s_rel=-15.*25., v_along=15., distance=375.)          # tau 25 s
    assert not yield_trigger('BEHIND_APPROACHING', far, c, settled=False)[0]
    assert 'settling' in yield_trigger('BEHIND_APPROACHING', far, c, settled=False)[2]
    assert yield_trigger('BEHIND_APPROACHING', far, c, settled=True)[0]
    assert yield_trigger('BEHIND_APPROACHING', far, c, was_triggered=True, settled=False)[0]   # not withdrawn
    near = facts(s_rel=-80., v_along=15., distance=80.)               # distance backstop
    assert yield_trigger('BEHIND_APPROACHING', near, c, settled=False)[0]
    assert yield_trigger('WRONG_WAY', near, c, settled=False)[0]


def test_coordinator_reports_settling_and_delays_trigger(corridor):
    """A fresh track already inside tau (13 s < 31 s) and outside the distance
    backstop cannot trigger until it is settled; the status shows "settling"."""
    coord = EvCoordinator(trigger_config=TriggerConfig(trigger_mode='time', trigger_time_s=31.))
    coord.set_corridor(corridor)
    first_trigger, seen_settling = None, False
    for k in range(40):
        t = .1*k
        ingest(coord, FakeSrm(19), -200.+15.*t, 0., t, 1e9+t, t, True)
        d = coord.step(t, t, (0., 0.), 0.)
        tr = coord.status(t)['tracks'][0]
        seen_settling |= tr['settle']['settling']
        if d.trigger and first_trigger is None:
            first_trigger = t
            assert not tr['settle']['settling']
    assert seen_settling
    assert first_trigger is not None and 1. <= first_trigger <= 2.


def test_latency_monitor_percentiles_and_stale_count():
    from cuip_v2x_emergency_yield.ev_time import LatencyMonitor
    m = LatencyMonitor(window_s=300.)
    for k in range(1000):
        m.add(1000.+.1*k, .001*k, stale=.001*k > .9)
    s = m.stats()
    assert s['samples'] == 1000 and s['p50_s'] == pytest.approx(.499) and s['p95_s'] == pytest.approx(.949)
    assert s['p99_s'] == pytest.approx(.989) and s['max_s'] == pytest.approx(.999)
    assert s['stale_rejected_window'] == 99 and s['stale_rejected_total'] == 99
    assert s['suggested_max_srm_age_s'] == pytest.approx(1.29)


def test_latency_monitor_window_and_small_sample():
    from cuip_v2x_emergency_yield.ev_time import LatencyMonitor
    m = LatencyMonitor(window_s=10.)
    for k in range(50):
        m.add(float(k), .2)
    s = m.stats()
    assert s['samples'] == 11 and s['samples_total'] == 50 and s['suggested_max_srm_age_s'] is None


def test_station_clock_records_stale_and_reordered_delays():
    """Stale-rejected and reordered messages are counted in the delay statistics;
    exact duplicates are not."""
    clock = StationClock(TimeConfig(max_srm_age_s=1.))
    clock.update(1000.3, 1000.0, 0, True)          # accepted
    clock.update(1001.6, 1000.1, 1, True)          # stale (age 1.5): rejected, still measured
    clock.update(1000.5, 999.95, 2, True)          # reordered (older than the last accepted): rejected, measured
    clock.update(1000.4, 1000.2, 3, True)          # accepted
    clock.update(1000.6, 1000.2, 4, True)          # exact duplicate source time: rejected, not measured
    s = clock.status()['latency_monitor']
    assert clock.rejected == 3
    assert s['samples_total'] == 4 and s['stale_rejected_total'] == 1 and s['max_s'] == pytest.approx(1.5)


def test_coordinator_latency_monitor_survives_forgotten_station(corridor):
    coord = EvCoordinator(CoordinatorConfig(lost_forget_s=2.))
    coord.set_corridor(corridor)
    class Timed(FakeSrm):
        pass
    srm = FakeSrm(7)
    srm.second_ms, srm.minute_of_year = 30000, None
    ingest(coord, srm, -100., 0., 0., 60.*1000+30.25, 0., True)
    coord.step(5., 5., (0., 0.), 0.)
    assert 7 not in coord.stations
    assert coord.status(5.)['latency_monitor']['samples_total'] == 1


# ------------------------------------------------------------- Phase 2
def test_wrong_way_is_immediate_in_distance_mode_too():
    d = TriggerConfig(trigger_mode='distance', oncoming_enabled=False)
    assert yield_trigger('WRONG_WAY', facts(s_rel=800., distance=800., v_along=-15.), d)[0]
    assert not yield_trigger('ONCOMING', facts(s_rel=800., distance=800., v_along=-15.), d)[0]


def test_oncoming_turning_across_the_route_gets_a_junction_stop(corridor):
    """Oncoming on the opposite lane whose path turns left across the route
    (lane 11 continues into the northbound street at x=500 in this map)."""
    lanes = [l for l in road_graph().lanes.values() if l.id not in (11, 12)]
    lanes += [lane(11, [(2000., 3.5), (520., 3.5)], left=[(2000., 1.75), (520., 1.75)], succ=[12, 41]),
              lane(12, [(520., 3.5), (-2000., 3.5)], left=[(520., 1.75), (-2000., 1.75)], pred=[11]),
              lane(41, [(520., 3.5), (505., 0.), (500., -20.), (500., -300.)], pred=[11], turn_direction='left')]
    c = RouteCorridor(LaneGraph(lanes), [2, 3], [[2], [3]])
    coord = EvCoordinator(trigger_config=TriggerConfig(trigger_mode='time', oncoming_enabled=True,
                                                       crossing_enabled=True))
    coord.set_corridor(c)
    # Ambulance at x=800 on lane 11 heading west at 10 m/s; ego at x=0, 11 m/s:
    # junction at x=500: ambulance 30 s, ego 45 s -> overlap within 10 s? no; ego at x=150.
    drive(coord, {19: lambda t: (800.-10.*t, 3.5)}, 3., ego=(150., 0.), ego_speed=11.)
    st = coord.station(19)
    assert st.classifier.cls == 'ONCOMING'
    assert st.entry.facts.crossing and st.entry.facts.crossing['overlap']
    assert st.entry.stop_limit is not None and st.entry.stop_limit['feasible']


def test_right_bias_and_lane_change_plan():
    from cuip_v2x_emergency_yield.ev_node import lane_right_bias, lane_change_plan
    ln = lane(2, [(0., 0.), (100., 0.)], left=[(0., 1.75), (100., 1.75)], right=[(0., -1.75), (100., -1.75)])
    assert lane_right_bias(ln, 50., 0., 1.0, .2, .8) == pytest.approx(.55)
    assert lane_right_bias(ln, 50., 0., 1.0, .2, .3) == pytest.approx(.3)
    narrow = lane(3, [(0., 0.), (100., 0.)], left=[(0., 1.2), (100., 1.2)], right=[(0., -1.2), (100., -1.2)])
    assert lane_right_bias(narrow, 50., 0., 1.0, .2, .8) == 0.
    idle = dict(state='idle', since=None, result=None)
    assert lane_change_plan(idle, 'BEHIND_APPROACHING', 30., True, 0., 12., 12., True) == 'request'
    assert lane_change_plan(idle, 'BEHIND_APPROACHING', 30., False, 0., 12., 12., True) == 'skip'
    assert lane_change_plan(idle, 'BEHIND_APPROACHING', 8., True, 0., 12., 12., True) == 'tau_low'
    assert lane_change_plan(idle, 'WRONG_WAY', 30., True, 0., 12., 12., True) == 'skip'
    pending = dict(state='pending', since=0., result=None)
    assert lane_change_plan(pending, 'BEHIND_APPROACHING', 25., True, 5., 12., 12., True) == 'wait'
    assert lane_change_plan(pending, 'BEHIND_APPROACHING', 25., False, 5., 12., 12., True) == 'done'
    assert lane_change_plan(pending, 'BEHIND_APPROACHING', 25., True, 13., 12., 12., True) == 'timeout'
    assert lane_change_plan(dict(pending, result=(False, 'x')), 'BEHIND_APPROACHING', 25., True, 1., 12., 12.,
                            True) == 'failed'


# ------------------------------------------------ crossing clearance (sim 2026-12-03)
def test_crossing_stop_holds_a_standing_ego_inside_the_margin():
    from cuip_v2x_emergency_yield.response_arbiter import crossing_stop, TriggerConfig
    from cuip_v2x_emergency_yield.ev_classifier import Facts
    c = TriggerConfig(crossing_enabled=True)
    stopped = crossing_stop(Facts(ego_speed=0., crossing=dict(conflict_ahead_m=8.)), c)
    assert stopped['feasible'] and stopped['limit'] == 0.
    moving = crossing_stop(Facts(ego_speed=8., crossing=dict(conflict_ahead_m=8.)), c)
    assert not moving['feasible']                         # 8 m/s, 8 m: 4 m/s^2 > 2.5 -> proceed (flagged)
    # Late for the margin point (front bumper 7.4 m, base_link 3.35 m ahead) but can stop
    # 17.4 m before the conflict: keep braking.
    late = crossing_stop(Facts(ego_speed=4.4, crossing=dict(conflict_ahead_m=17.4)), c)
    assert late['feasible'] and late['hard'] and late['required_decel_mps2'] > 2.5
    assert late['conflict_decel_mps2'] == pytest.approx(.56, abs=.01)
    past = crossing_stop(Facts(ego_speed=3., crossing=dict(conflict_ahead_m=6.)), c)
    assert past['feasible'] and past['limit'] == 0.       # inside the margin: stop now


def test_crossing_conflict_held_until_ambulance_clear_of_corridor():
    from types import SimpleNamespace as NS
    from cuip_v2x_emergency_yield.ev_coordinator import EvCoordinator
    from cuip_v2x_emergency_yield.ev_classifier import Facts
    coord = EvCoordinator()
    st = NS(classifier=NS(cls='CROSSING'), last_conflict=None)
    found = Facts(valid=True, ego_s=100., d_lat=-3., crossing=dict(conflict_s=116., conflict_ahead_m=16.,
                                                                   eta_ambulance_s=.5, overlap=True))
    assert coord._sticky_crossing(st, found, 10.)['overlap']
    # Ambulance 3 m past our centreline: its path no longer meets the corridor.
    past = Facts(valid=True, ego_s=102., d_lat=3., crossing=dict(conflict_s=None, overlap=False))
    x = coord._sticky_crossing(st, past, 10.6)
    assert x['overlap'] and x['clearing'] and x['conflict_ahead_m'] == 14.
    clear = Facts(valid=True, ego_s=103., d_lat=8.5, crossing=dict(conflict_s=None, overlap=False))
    assert not coord._sticky_crossing(st, clear, 11.4)['overlap']          # clear of the corridor
    st.last_conflict = (116., 10.)
    late = Facts(valid=True, ego_s=103., d_lat=3., crossing=None)
    assert coord._sticky_crossing(st, late, 20.5) is None                    # hold capped at 10 s
    st.last_conflict = (116., 10.)
    passed = Facts(valid=True, ego_s=117., d_lat=3., crossing=None)
    assert coord._sticky_crossing(st, passed, 11.) is None                   # ego past the conflict


# ------------------------------------- follow after an overtake (sim 2026-12-03)
def test_follow_limit_after_overtake_opens_gap_smoothly():
    from cuip_v2x_emergency_yield.follow_policy import follow_limit, FollowConfig
    c = FollowConfig()
    # Was 0 m/s at 40 m (kinematic law only); now v_a * s / d_min, still below v_a.
    assert follow_limit(40., 15., 0., c).limit == pytest.approx(15.*40./152.4)
    prev = 0.
    for s in range(1, 301):                               # monotone and continuous in the gap
        lim = follow_limit(float(s), 15., 0., c).limit
        assert lim >= prev-1e-9 and lim-prev < 1.
        if s < 152.4:
            assert lim < 15.                              # gap keeps opening
        else:
            assert lim >= 15.-1e-9                        # never below v_a at >= d_min
        prev = lim
    assert follow_limit(100., 0., 5., c).limit == 0.      # stopped ambulance: hold at d_min


def test_overtaking_ambulance_keeps_speed_estimate_and_follow_limit(corridor):
    """Behind -> ahead with one continuous track: the speed estimate is not reset on
    the class change and the follow limit opens the gap without dropping to 0."""
    coord = EvCoordinator(CoordinatorConfig(), TimeConfig(), ClassifierConfig(),
                          TriggerConfig(trigger_mode='time', trigger_time_s=15.), FollowConfig())
    coord.set_corridor(corridor)
    track = lambda t: (-60.+15.*t, 0.)                    # passes the stopped ego at t = 4 s
    drive(coord, {19: track}, 3., ego_speed=0., yield_active=True, yield_station=19)
    st = coord.station(19)
    assert st.classifier.cls == 'BEHIND_APPROACHING'
    generation = st.tracker.generation
    limits = []
    for k in range(30, 120):
        t = k*.1
        ingest(coord, FakeSrm(19), *track(t), t, 1e9+t, t, True)
        d = coord.step(t, t, (0., 0.), 0., True, 19)
        if st.classifier.cls == 'AHEAD_MOVING':
            limits.append(d.velocity_limit)
            assert st.entry.facts.v_along == pytest.approx(15., abs=.3)
    assert st.tracker.generation == generation           # no reacquisition at the pass
    assert limits and min(limits) > 2.                    # was 0-1.8 m/s
    assert all(b >= a-1e-6 for a, b in zip(limits, limits[1:]))


# ------------------------------------------- junction entry stop (session 3)
def test_crossing_stop_targets_the_junction_entry():
    from cuip_v2x_emergency_yield.response_arbiter import crossing_stop, TriggerConfig
    from cuip_v2x_emergency_yield.ev_classifier import Facts
    c = TriggerConfig(crossing_enabled=True)
    # Conflict 60 m ahead; the corridor put the front-bumper target 40 m ahead (1 m
    # before a stop line): base_link stops 40 - 4.049 = 35.95 m ahead, not near the conflict.
    x = crossing_stop(Facts(ego_speed=8., crossing=dict(conflict_ahead_m=60., entry_ahead_m=40.,
                                                         entry_kind='stop_line')), c)
    assert x['target'] == 'stop_line' and x['stop_distance_m'] == pytest.approx(35.95, abs=.1)
    # At the entry and standing: limit 0 (full stop), always feasible.
    held = crossing_stop(Facts(ego_speed=0., crossing=dict(conflict_ahead_m=26., entry_ahead_m=4.)), c)
    assert held['limit'] == 0. and held['feasible'] and held['target'] == 'junction_entry'
    # Already inside the junction: fall back to the margin before the conflict.
    inside = crossing_stop(Facts(ego_speed=3., crossing=dict(conflict_ahead_m=25., entry_ahead_m=-6.,
                                                              margin_ahead_m=15.)), c)
    assert inside['target'] == 'conflict_margin' and inside['stop_distance_m'] == pytest.approx(10.95, abs=.06)   # rounded to 0.1
    # No mapped junction lanelet: margin point.
    plain = crossing_stop(Facts(ego_speed=3., crossing=dict(conflict_ahead_m=25.)), c)
    assert plain['target'] == 'conflict_margin'


def test_junction_entry_station(corridor):
    # Route 2 -> 3: no stop line, crosswalk or junction area: no entry.
    assert corridor.junction_entry_s(500.) is None
    from cuip_v2x_emergency_yield.route_geometry import RouteCorridor
    # Lane 32 is tagged 'straight' only (no conflicts mapped): not a junction.
    cross = RouteCorridor(road_graph(), [31, 32, 33], [[31], [32], [33]], lookback_m=100., lookahead_m=100.)
    assert cross.junction_entry_s(cross.s0[32]+10.) is None
    # A left-turn lanelet is junction area.
    lanes = [lane(61, [(0., 0.), (100., 0.)], succ=[62]),
             lane(62, [(100., 0.), (120., 20.)], pred=[61], succ=[63], turn_direction='left'),
             lane(63, [(120., 20.), (120., 200.)], pred=[62])]
    from cuip_v2x_emergency_yield.route_geometry import LaneGraph
    turn = RouteCorridor(LaneGraph(lanes), [61, 62, 63], lookback_m=10., lookahead_m=10.)
    s62 = turn.s0[62]
    assert turn.junction_entry(s62+10.) == (pytest.approx(s62), 'junction_area')
    assert turn.junction_entry_s(s62-10.) is None                     # before it


def test_junction_entry_prefers_the_stop_line_and_ignores_long_straight_runs():
    from cuip_v2x_emergency_yield.route_geometry import RouteCorridor, LaneGraph
    # Every lanelet tagged 'straight' (as on edney_fhwa); a traffic-light stop line
    # across lane 52 at x=730, the conflict at x=742.
    lanes = [lane(51, [(0., 0.), (700., 0.)], succ=[52], turn_direction='straight'),
             lane(52, [(700., 0.), (760., 0.)], pred=[51], succ=[53], turn_direction='straight',
                  stop_lines=[[(730., -1.6), (730., 1.6)]]),
             lane(53, [(760., 0.), (900., 0.)], pred=[52], turn_direction='straight')]
    c = RouteCorridor(LaneGraph(lanes), [51, 52, 53], lookback_m=10., lookahead_m=10.)
    assert c.stop_line_s == [pytest.approx(730.)]
    assert c.junction_entry_s(742.) == pytest.approx(730.)
    # Conflict 60 m past the stop line: outside the 50 m window. The 'straight' run
    # starts at 0 (742 m back), which is not a junction: no entry.
    assert c.junction_entry_s(790.) is None
    no_line = RouteCorridor(LaneGraph([lane(l.id, l.center, pred=l.pred, succ=l.succ, turn_direction='straight')
                                       for l in lanes]), [51, 52, 53], lookback_m=10., lookahead_m=10.)
    assert no_line.junction_entry_s(742.) is None


def test_crossing_stop_profile_leads_the_planner():
    from cuip_v2x_emergency_yield.response_arbiter import crossing_stop, TriggerConfig
    from cuip_v2x_emergency_yield.ev_classifier import Facts
    c = TriggerConfig(crossing_enabled=True)
    lim = lambda d: crossing_stop(Facts(ego_speed=11., crossing=dict(conflict_ahead_m=d+10.+4.049)), c)['limit']
    # v*1.5 + v^2/2 <= d: 60 m -> 9.56 m/s (plain sqrt(2 a d) would give 10.95)
    assert lim(60.) == pytest.approx(9.56, abs=.01)
    for d in (2., 5., 10., 30., 60.):
        v = lim(d)
        assert v*c.crossing_response_time_s+v*v/(2*c.crossing_comfort_decel_mps2) == pytest.approx(d)
    assert lim(.2) == 0.
    # Without the response time the old profile is recovered.
    c0 = TriggerConfig(crossing_enabled=True, crossing_response_time_s=0.)
    assert crossing_stop(Facts(ego_speed=11., crossing=dict(conflict_ahead_m=74.049)), c0)['limit'] == pytest.approx(math.sqrt(120.))


def _straight_route(n_lanes=3, length=100., extra=None):
    """Eastbound route y=0 of ``n_lanes`` lanelets 3.5 m wide (ids 71, 72, ...)."""
    from cuip_v2x_emergency_yield.route_geometry import Lane
    ids = [71+k for k in range(n_lanes)]
    lanes = []
    for k, lid in enumerate(ids):
        x0, x1 = k*length, (k+1)*length
        lanes.append(Lane(id=lid, center=[(x0, 0.), (x1, 0.)], left=[(x0, 1.75), (x1, 1.75)],
                          right=[(x0, -1.75), (x1, -1.75)], pred=ids[k-1:k] if k else [],
                          succ=ids[k+1:k+2], **(extra or {}).get(lid, {})))
    return lanes, ids


def _crossing_lane(lid, x, conflicts=()):
    from cuip_v2x_emergency_yield.route_geometry import Lane
    # Northbound road 7 m wide across the route at x (x-3.5 .. x+3.5).
    return Lane(id=lid, center=[(x, -50.), (x, 50.)], left=[(x-3.5, -50.), (x-3.5, 50.)],
                right=[(x+3.5, -50.), (x+3.5, 50.)], conflicts=list(conflicts))


def _rect(x0, x1, y0=-6., y1=6.):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def test_junction_entry_fallback_order():
    from cuip_v2x_emergency_yield.route_geometry import LaneGraph, RouteCorridor
    lanes, ids = _straight_route(extra={72: dict(conflicts=[90])})
    cross = _crossing_lane(90, 150., conflicts=[72])
    # Junction area only (conflicting lanelet 146.5 .. 153.5): entry at its boundary.
    c = RouteCorridor(LaneGraph(lanes+[cross]), ids, lookback_m=10., lookahead_m=10.)
    assert c.junction_intervals == [(pytest.approx(146.5), pytest.approx(153.5))]
    assert c.junction_entry(150.) == (pytest.approx(146.5), 'junction_area')
    t = c.stop_target(150., gap_m=1., margin_m=10.)
    assert t['entry_kind'] == 'junction_area' and t['entry_s'] == pytest.approx(145.5)
    assert t['margin_s'] == pytest.approx(140.)
    # A crosswalk 141..144 before the junction: its start wins over the junction area.
    c = RouteCorridor(LaneGraph(lanes+[cross], crosswalks=[_rect(141., 144.)]), ids, lookback_m=10., lookahead_m=10.)
    assert c.crosswalk_intervals == [(pytest.approx(141.), pytest.approx(144.))]
    t = c.stop_target(150.)
    assert t['entry_kind'] == 'crosswalk' and t['entry_s'] == pytest.approx(140.)
    # A mapped stop line at 138 wins over both.
    lanes[1].stop_lines = [[(138., -1.75), (138., 1.75)]]
    c = RouteCorridor(LaneGraph(lanes+[cross], crosswalks=[_rect(141., 144.)]), ids, lookback_m=10., lookahead_m=10.)
    t = c.stop_target(150.)
    assert t['entry_kind'] == 'stop_line' and t['entry_s'] == pytest.approx(137.)
    # Nothing within 50 m before the conflict: no entry (the margin point is used).
    plain, ids = _straight_route()
    assert RouteCorridor(LaneGraph(plain), ids, lookback_m=10., lookahead_m=10.).stop_target(150.)['entry_s'] is None


def test_stop_target_never_inside_crosswalk_or_junction_area():
    from cuip_v2x_emergency_yield.route_geometry import LaneGraph, RouteCorridor
    lanes, ids = _straight_route(extra={72: dict(conflicts=[90])})
    cross = _crossing_lane(90, 150., conflicts=[72])
    # Stop line at 143 drawn inside a crosswalk 141..145: target moves to 1 m before the crosswalk.
    lanes[1].stop_lines = [[(143., -1.75), (143., 1.75)]]
    c = RouteCorridor(LaneGraph(lanes+[cross], crosswalks=[_rect(141., 145.)]), ids, lookback_m=10., lookahead_m=10.)
    t = c.stop_target(150.)
    assert t['entry_kind'] == 'stop_line' and t['entry_s'] == pytest.approx(140.)
    # Margin point (conflict 150 - 6 = 144) inside the crosswalk: moved before it too.
    assert c.stop_target(150., margin_m=6.)['margin_s'] == pytest.approx(140.)
    # Margin point inside the junction area (150 - 2 = 148 in 146.5..153.5): moved out.
    lanes, ids = _straight_route(extra={72: dict(conflicts=[90])})
    c = RouteCorridor(LaneGraph(lanes+[cross]), ids, lookback_m=10., lookahead_m=10.)
    assert c.stop_target(150., margin_m=2.)['margin_s'] == pytest.approx(145.5)
    # Intersection_area polygon 130..160: the whole box is forbidden and is the entry.
    plain, ids = _straight_route()
    c = RouteCorridor(LaneGraph(plain, intersection_areas=[_rect(130., 160.)]), ids, lookback_m=10., lookahead_m=10.)
    t = c.stop_target(150.)
    assert t['entry_kind'] == 'junction_area' and t['entry_s'] == pytest.approx(129.)
    assert t['margin_s'] == pytest.approx(129.)
    # Chained areas: a crosswalk right before the junction area pushes the target past both.
    c = RouteCorridor(LaneGraph(lanes+[cross], crosswalks=[_rect(143., 146.)]), ids, lookback_m=10., lookahead_m=10.)
    x = c.clear_of_junction(147., 1.)     # in the junction -> 145.5 in the crosswalk -> 142
    assert x == pytest.approx(142.) and not any(a < x < b for a, b in c.crosswalk_intervals+c.junction_intervals)


def test_crossing_facts_carry_the_stop_targets():
    from cuip_v2x_emergency_yield.response_arbiter import crossing_stop, TriggerConfig
    from cuip_v2x_emergency_yield.ev_classifier import Facts
    c = TriggerConfig(crossing_enabled=True)
    # Corridor targets 40 m (junction area entry) and 35 m (margin) ahead, front bumper.
    x = crossing_stop(Facts(ego_speed=5., crossing=dict(conflict_ahead_m=50., entry_ahead_m=40.,
                                                         entry_kind='junction_area', margin_ahead_m=35.)), c)
    assert x['target'] == 'junction_area' and x['stop_distance_m'] == pytest.approx(35.95, abs=.06)
    # Past the entry target: the margin target (never inside the junction) is used.
    x = crossing_stop(Facts(ego_speed=2., crossing=dict(conflict_ahead_m=12., entry_ahead_m=2.,
                                                         entry_kind='crosswalk', margin_ahead_m=2.)), c)
    assert x['target'] == 'conflict_margin' and x['stop_distance_m'] == pytest.approx(-2.05, abs=.06)


def test_standstill_latch_keeps_a_published_zero_until_one_mps():
    """Sim red light: BSM noise toggled the queue stop 0 <-> 0.5 m/s at standstill;
    after a 0.5 -> 0 step Autoware's smoother lost the stop and the ego drove past
    the stopped ambulance. A published 0 stays 0 until the limit reaches 1 m/s."""
    from cuip_v2x_emergency_yield.follow_policy import standstill_latch
    seq = [3., 1., .5, 0., .5, 0., .5, .75, .5, 1., 2., .5, 0., None, .5]
    out, latched = [], False
    for v in seq:
        v, latched = standstill_latch(v, latched)
        out.append(v)
    assert out == [3., 1., .5, 0., 0., 0., 0., 0., 0., 1., 2., .5, 0., None, .5]


def test_ev_velocity_limit_applies_the_standstill_latch():
    from cuip_v2x_emergency_yield.ev_node import EvNodeMixin
    decision = SimpleNamespace(velocity_limit=0., hard=False)
    node = SimpleNamespace(ev_enabled=True, ev_available=lambda: True, ev_decision=decision)
    out = []
    for v in (0., .6, .9, 1.1, .3):
        decision.velocity_limit = v
        out.append(EvNodeMixin.ev_velocity_limit(node, True)[0])
    assert out == [0., 0., 0., 1., .25] and node.zero_limit_latched is False
    decision.velocity_limit = 0.
    EvNodeMixin.ev_velocity_limit(node, True)
    assert EvNodeMixin.ev_velocity_limit(node, False) == (None, False) and node.zero_limit_latched is False
