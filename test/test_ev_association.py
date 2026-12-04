"""EV input decisions (2026-12-04): BSM emergency activity, ID rotation / position
association, BSM-SRM conflicts (split / unreliable), measured kinematics priority,
SRM J2735 position cross-check. Pure (no ROS graph)."""
import math
from types import SimpleNamespace

import pytest

from cuip_v2x_emergency_yield.bsm_adapter import emergency_active
from cuip_v2x_emergency_yield.emergency_tracker import Track
from cuip_v2x_emergency_yield.ev_classifier import ClassifierConfig, track_facts
from cuip_v2x_emergency_yield.ev_coordinator import CoordinatorConfig, EvCoordinator
from cuip_v2x_emergency_yield.ev_input import EmergencyVehicleObservation, quality_flags
from cuip_v2x_emergency_yield.ev_time import TimeConfig
from cuip_v2x_emergency_yield.follow_policy import FollowConfig
from cuip_v2x_emergency_yield.planning_factors import describe
from cuip_v2x_emergency_yield.response_arbiter import Entry, TriggerConfig, arbitrate
from cuip_v2x_emergency_yield.route_geometry import RouteCorridor

from test_ev_classifier import road_graph   # noqa: E402  (same test directory)


@pytest.fixture
def corridor():
    return RouteCorridor(road_graph(), [2, 3], [[2], [3]], lookback_m=1500., lookahead_m=500.)


def coordinator(corridor, **trigger):
    c = EvCoordinator(CoordinatorConfig(), TimeConfig(), ClassifierConfig(),
                      TriggerConfig(**dict(dict(trigger_mode='time', trigger_time_s=15., oncoming_enabled=True,
                                                oncoming_trigger_time_s=15.), **trigger)), FollowConfig())
    c.set_corridor(corridor)
    return c


def ob(sid, source, t, heading=None, speed=None):
    return EmergencyVehicleObservation(
        station_id=sid, source=source, lat=0., lon=0., arrival_time=1e9+t, heading_deg=heading, speed_mps=speed,
        quality=quality_flags(heading=heading is not None, speed=speed is not None))


def simulate(coord, seconds, feeds, ego=(0., 0.), ego_speed=0., yield_after_trigger=False, start=0.):
    """feeds(t) -> [(sid, source, x, y, heading, speed, alt_xy)]; 10 Hz. Returns per-tick log."""
    log = []
    active, station = False, None
    for k in range(int(round(seconds*10))):
        t = start+k*.1
        for i, (sid, source, x, y, heading, speed, alt) in enumerate(feeds(t)):
            ts = t+.01*i
            coord.ingest(ob(sid, source, ts, heading, speed), x, y, ts, ts, True, alt_xy=alt)
        d = coord.step(t+.09, t+.09, ego, ego_speed, active, station)
        if yield_after_trigger and d.trigger and not active:
            active, station = True, d.focus
        log.append(SimpleNamespace(t=t, d=d, keys=sorted(coord.stations), active=active,
                                   cls={k: s.classifier.cls for k, s in coord.stations.items()},
                                   gen={k: s.generation for k, s in coord.stations.items()},
                                   settled={k: not s.settle.get('settling', True) for k, s in coord.stations.items()}))
    return log


# ------------------------------------------------------------ decision 1
@pytest.mark.parametrize('response, lights, siren, counts', [
    ('emergency', True, False, True),        # on scene: lights on, siren off
    ('emergency', False, True, True),
    ('emergency', True, True, True),
    ('emergency', False, False, False),      # both off
    ('nonEmergency', True, True, False),
    (None, None, None, False),               # no vehicleAlerts
])
def test_bsm_counts_only_as_an_active_emergency_vehicle(response, lights, siren, counts):
    o = EmergencyVehicleObservation(19, 'bsm', 0., 0., 0., lightbar_active=lights, siren_active=siren,
                                    lightbar_raw=None if lights is None else ('inUse' if lights else 'notInUse'),
                                    siren_raw=None if siren is None else ('inUse' if siren else 'notInUse'),
                                    response_type=response)
    ok, why = emergency_active(o)
    assert ok is counts
    assert why == 'active' if counts else why.startswith('not active')


# ------------------------------------------------------------ decision 2
def behind_feed(rotations, source='bsm', offset=0.):
    """Ambulance east on the route at 15 m/s from x=-400; the BSM id rotates at the
    given times (19 -> 1019 -> 2019 ...)."""
    def feed(t):
        sid = 19+1000*sum(1 for r in rotations if t >= r)
        return [(sid, source, -400.+15.*t+offset, 0., 90., 15., None)]
    return feed


def assert_continuous(log, key=19):
    """One track all along, class and generation never reset after the first
    classification, the trigger never dropped once raised."""
    assert all(e.keys == [key] for e in log[1:])
    classified = [e for e in log if e.cls[key] not in ('ACQUIRING', 'UNKNOWN')]
    first = classified[0]
    assert all(e.cls[key] == first.cls[key] for e in classified)
    gen = [e.gen[key] for e in log if e.settled.get(key)]
    assert gen and len(set(gen)) == 1
    trig = [e.d.trigger for e in log]
    on = trig.index(True)
    assert all(trig[on:])
    return on


def test_bsm_id_rotation_behind_keeps_track_state_and_trigger(corridor):
    reference = simulate(coordinator(corridor), 20., behind_feed([]))
    coord = coordinator(corridor)
    log = simulate(coord, 20., behind_feed([8., 14.]))      # before and after the trigger
    on = assert_continuous(log)
    on_ref = assert_continuous(reference)
    assert abs(log[on].t-log[on_ref].t) <= .11                # same trigger time as without rotation
    assert all(e.cls[19] == 'BEHIND_APPROACHING' for e in log[on:])
    changes = [ev for ev in coord.events if 'id change' in ev[4]]
    assert [(c[2], c[3]) for c in changes] == [('bsm id 19', 'bsm id 1019'), ('bsm id 1019', 'bsm id 2019')]
    st = coord.stations[19]
    assert st.inputs.sources['bsm'].station_id == 2019 and st.inputs.sources['bsm'].link == 'position'
    assert st.inputs.sources['bsm'].ids_seen == {19, 1019, 2019}
    assert not any(ev[3] == 'BEHIND_APPROACHING' for ev in coord.events if ev[0] > 2.)   # no re-classification


def test_bsm_id_rotation_oncoming_keeps_track_state_and_trigger(corridor):
    def feed(t):
        sid = 19+1000*sum(1 for r in (5., 9.) if t >= r)
        return [(sid, 'bsm', 500.-15.*t, 3.5, 270., 15., None)]
    coord = coordinator(corridor)
    log = simulate(coord, 12., feed, ego_speed=10.)
    on = assert_continuous(log)
    assert all(e.cls[19] == 'ONCOMING' for e in log[on:])
    # meeting time 15 s at a gap of 375 m: t = (500-375)/15 = 8.3 s
    assert log[on].t == pytest.approx(8.3, abs=.4)
    assert len([ev for ev in coord.events if 'id change' in ev[4]]) == 2


def test_two_vehicles_close_together_do_not_merge(corridor):
    coord = coordinator(corridor)

    def feed(t):
        return [(19, 'bsm', -300.+15.*t, 0., 90., 15., None), (20, 'bsm', -300.+15.*t, 3., 90., 15., None)]
    log = simulate(coord, 3., feed)
    assert log[-1].keys == [19, 20]
    assert coord.stations[20].inputs.sources['bsm'].link == 'id'
    assert not coord.pending


def test_srm_with_another_id_associates_with_the_bsm_track(corridor):
    coord = coordinator(corridor)

    def feed(t):
        return [(19, 'bsm', -300.+15.*t, 0., 90., 15., None), (77, 'srm', -300.+15.*t, 0., None, None, None)]
    simulate(coord, 3., feed)
    assert list(coord.stations) == [19]
    inputs = coord.stations[19].inputs
    assert inputs.ids() == {'bsm': 19, 'srm': 77} and inputs.sources['srm'].link == 'position'
    assert not inputs.ids_identical()


# ------------------------------------------------------------ decision 3
def test_persistent_conflict_without_identical_ids_splits_the_tracks(corridor):
    coord = coordinator(corridor)

    def feed(t):
        dy = min(15., max(0., 15.*(t-2.)))           # SRM drifts 15 m sideways from t = 2 s
        return [(19, 'bsm', -300.+15.*t, 0., 90., 15., None), (77, 'srm', -300.+15.*t, dy, None, None, None)]
    log = simulate(coord, 5., feed)
    assert log[-1].keys == [19, 77]
    split = [ev for ev in coord.events if ev[3] == 'split']
    assert len(split) == 1 and split[0][0] == pytest.approx(3.9, abs=.4)       # 10 m at 2.67 s + 1 s
    assert coord.stations[19].inputs.ids() == {'bsm': 19}
    assert coord.stations[77].inputs.ids() == {'srm': 77}
    assert coord.stations[19].inputs.unreliable is None


def test_persistent_conflict_with_identical_ids_is_unreliable_conservative_and_never_released(corridor):
    def feed(t):
        # The SRM of the same id reports 30 m closer to the ego until t = 40 s.
        off = 30. if t < 40. else max(0., 30.-15.*(t-40.))
        return [(19, 'bsm', -400.+15.*t, 0., 90., 15., None), (19, 'srm', -400.+15.*t+off, 0., None, None, None)]
    reference = simulate(coordinator(corridor), 14., behind_feed([]))
    coord = coordinator(corridor)
    log = simulate(coord, 55., feed, yield_after_trigger=True)
    st = coord.stations[19]
    on = [e.d.trigger for e in log].index(True)
    on_ref = [e.d.trigger for e in reference].index(True)
    # More threatening SRM position (gap 30 m smaller): trigger 2 s earlier.
    assert log[on_ref].t-log[on].t == pytest.approx(2., abs=.25)
    assert '(srm position)' in log[on].d.reason
    assert len(coord.stations) == 1
    # Ambulance far ahead (x > 150 m) while still unreliable: never cleared.
    held = [e for e in log if 37. <= e.t < 40.]
    assert held and all(e.d.clear is False for e in held)
    assert any('source conflict' in e.d.reason for e in held)
    # After the conflict resolves (t >= 42 s + 1 s persistence) the release proceeds.
    assert any(e.d.clear for e in log if e.t > 44.)
    assert st.inputs.unreliable is None
    events = [ev[3] for ev in coord.events]
    assert 'unreliable' in events and any(ev[4] == 'source conflict resolved' for ev in coord.events)


def test_source_conflict_in_factor_detail_and_arbitration():
    f = SimpleNamespace(s_rel=-120., distance=120., valid=True)
    e = Entry(19, 'BEHIND_APPROACHING', f, True, 8., 'tau', unreliable='source conflict (x)')
    assert describe(e, 19).endswith('; source conflict')
    e2 = Entry(19, 'AHEAD_MOVING', SimpleNamespace(s_rel=400., distance=400., valid=True), unreliable='source conflict')
    d = arbitrate([e2], True, 19, TriggerConfig())
    assert d.clear is False and 'operator' in d.reason
    e2.unreliable = None
    assert arbitrate([e2], True, 19, TriggerConfig()).clear is True


def test_node_withholds_the_timeout_release_while_the_yield_track_is_unreliable():
    from cuip_v2x_emergency_yield.ev_node import EvNodeMixin
    st = SimpleNamespace(inputs=SimpleNamespace(unreliable='source conflict (BSM/SRM positions disagree)'))
    n = SimpleNamespace(ev_enabled=True, yield_station=19, ev=SimpleNamespace(station=lambda k: st))
    assert EvNodeMixin.ev_release_block(n).startswith('source conflict')
    st.inputs.unreliable = None
    assert EvNodeMixin.ev_release_block(n) is None


# ------------------------------------------------------------ decision 4
def track(**kw):
    base = dict(x=-100., y=0., vx=12., vy=0., time=0., speed=12., reliable=True, generation=1)
    base.update(kw)
    return Track(**base)


def test_measured_speed_and_heading_take_priority(corridor):
    cfg = ClassifierConfig()
    f = track_facts(corridor, track(measured_yaw=0., measured_speed=15.), (0., 0.), 0., cfg)
    assert f.velocity_source == 'measured' and f.speed == pytest.approx(15.) and f.v_along == pytest.approx(15.)
    # Unavailable (None) measured values: the regression is used.
    f = track_facts(corridor, track(), (0., 0.), 0., cfg)
    assert f.velocity_source == 'regression' and f.speed == pytest.approx(12.)
    # Measured speed, no measured heading: derived heading above the minimum speed.
    f = track_facts(corridor, track(measured_speed=14.), (0., 0.), 0., cfg)
    assert f.velocity_source == 'measured_speed+derived_heading' and f.v_along == pytest.approx(14.)


def test_heading_never_derived_below_the_minimum_speed(corridor):
    cfg = ClassifierConfig()
    assert cfg.min_speed_for_heading_mps == 1.
    f = track_facts(corridor, track(vx=.8, speed=.8), (0., 0.), 0., cfg)
    assert f.heading_rel is None
    f = track_facts(corridor, track(vx=.8, speed=.8, measured_yaw=math.pi), (0., 0.), 0., cfg)
    assert f.heading_rel == pytest.approx(math.pi)        # measured heading still used


def test_inconsistent_measured_speed_triggers_on_the_higher_closing_speed(corridor):
    def feed(t):          # moves at 15 m/s, reports 10 m/s
        return [(19, 'bsm', -400.+15.*t, 0., 90., 10., None)]
    coord = coordinator(corridor)
    log = simulate(coord, 14., feed)
    on = [e.d.trigger for e in log].index(True)
    # derived 15 m/s: tau 15 s at gap 225 m -> t = 11.7 s (measured 10 m/s alone: gap 150 m, t = 16.7 s)
    assert log[on].t == pytest.approx(11.7, abs=.4)
    status = coord.status(14.)['tracks'][0]
    assert status['inputs']['kinematics_check']['active'] and 'kinematics inconsistent' in status['flags']
    assert status['velocity_source'] == 'measured'
    assert 'position-derived velocity' in coord.entries[0].trigger_reason


# ------------------------------------------------------------ decision 6
def test_srm_position_mismatch_marks_the_track_unreliable(corridor):
    coord = coordinator(corridor)

    def feed(t):          # J2735 position used; the wrapper lat/lon is 8 m away
        x = -300.+15.*t
        return [(19, 'srm', x, 0., None, None, (x+8., 0.))]
    simulate(coord, 2.5, feed)
    st = coord.stations[19]
    assert st.inputs.unreliable == 'source conflict (SRM J2735 position vs lat/lon)'
    assert coord.status(2.5)['tracks'][0]['inputs']['srm_position_mismatch']['value'] == pytest.approx(8.)
    # Within 5 m: no mismatch.
    coord = coordinator(corridor)
    simulate(coord, 2.5, lambda t: [(19, 'srm', -300.+15.*t, 0., None, None, (-300.+15.*t+3., 0.))])
    assert coord.stations[19].inputs.unreliable is None
