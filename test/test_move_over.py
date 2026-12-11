"""Move Over (Phase 3): on-scene detection, approach, pass options, clearance, resume and
edge cases (design doc section 14; EV_CLASSIFIER.md "Move Over"). Pure (no ROS graph)."""
import json
import math
from types import SimpleNamespace

import pytest
import yaml

from cuip_v2x_emergency_yield import planning_factors as pf
from cuip_v2x_emergency_yield.bsm_adapter import emergency_active, read_bsm
from cuip_v2x_emergency_yield.ev_classifier import (ClassifierConfig, EvClassifier, Facts, MOVE_OVER, HOLD_BEHIND,
                                                    response_of)
from cuip_v2x_emergency_yield.ev_coordinator import CoordinatorConfig, EvCoordinator, SettleConfig
from cuip_v2x_emergency_yield.ev_input import EmergencyVehicleObservation, quality_flags
from cuip_v2x_emergency_yield.ev_time import TimeConfig
from cuip_v2x_emergency_yield.follow_policy import FollowConfig
from cuip_v2x_emergency_yield.input_fusion import InputConfig
from cuip_v2x_emergency_yield.move_over import (APPROACH, HOLD, IDLE, PASSING, RESUME, STOP_ALONGSIDE, EgoState,
                                                Member, MoveOverConfig, MoveOverPolicy, clearance, clusters,
                                                pass_speed, scene_facts, slowdown_start, stop_limit)
from cuip_v2x_emergency_yield.response_arbiter import Entry, TriggerConfig
from cuip_v2x_emergency_yield.route_geometry import Lane, LaneGraph, RouteCorridor

V40 = 40/3.6      # 40 km/h lanelet speed limit (edney_fhwa route)
HALF = 1.5        # 3 m lanes
SHOULDER_END_X = 450.
STOP_LINE_X = 600.


def mo_graph(two_lanes=False):
    """Eastbound route y=0 (lanes 1, 2, 3; 3 m wide; 40 km/h); a shoulder lanelet to the
    right of lane 2 from x=0 to 450 (y -1.5..-4.5); a stop line across lane 2 at x=600.
    ``two_lanes``: same-direction left lanes 101..103 at y=3."""
    def lane(lid, x0, x1, y, **kw):
        return Lane(id=lid, center=[(x0, y), (x1, y)], left=[(x0, y+HALF), (x1, y+HALF)],
                    right=[(x0, y-HALF), (x1, y-HALF)], speed_limit=V40, **kw)
    lefts = (lambda k: [100+k]) if two_lanes else (lambda k: [])
    lanes = [lane(1, -2000., 0., 0., succ=[2], lefts=lefts(1)),
             lane(2, 0., 1000., 0., pred=[1], succ=[3], lefts=lefts(2),
                  stop_lines=[[(STOP_LINE_X, -HALF), (STOP_LINE_X, HALF)]]),
             lane(3, 1000., 2000., 0., pred=[2], lefts=lefts(3)),
             Lane(id=50, center=[(0., -3.), (SHOULDER_END_X, -3.)], left=[(0., -HALF), (SHOULDER_END_X, -HALF)],
                  right=[(0., -4.5), (SHOULDER_END_X, -4.5)], subtype='road_shoulder')]
    if two_lanes:
        for k, (x0, x1) in enumerate(((-2000., 0.), (0., 1000.), (1000., 2000.)), start=1):
            lanes.append(lane(100+k, x0, x1, 3., rights=[k], succ=[100+k+1] if k < 3 else [],
                              pred=[100+k-1] if k > 1 else []))
    return LaneGraph(lanes)


@pytest.fixture
def corridor():
    return RouteCorridor(mo_graph(), [2, 3], [[2], [3]], lookback_m=1500., lookahead_m=500.)


def obs(sid, source, t, heading=90., speed=0., response='emergency', width=None, length=None, accuracy=None):
    acc = None if accuracy is None else dict(semi_major_m=accuracy, semi_minor_m=accuracy, orientation_deg=0.)
    return EmergencyVehicleObservation(
        station_id=sid, source=source, lat=0., lon=0., arrival_time=1e9+t, heading_deg=heading, speed_mps=speed,
        response_type=response if source == 'bsm' else None, lightbar_active=True if source == 'bsm' else None,
        vehicle_width_m=width, vehicle_length_m=length, accuracy=acc,
        quality=quality_flags(heading=heading is not None, speed=speed is not None))


def coordinator(corridor, **mo):
    c = EvCoordinator(CoordinatorConfig(), TimeConfig(), ClassifierConfig(),
                      TriggerConfig(trigger_mode='time', trigger_time_s=15.), FollowConfig(), SettleConfig(),
                      InputConfig(), MoveOverConfig(**dict(dict(enabled=True), **mo)))
    c.set_corridor(corridor)
    return c


def drive(coord, seconds, vehicles, ego_x=0., ego_v=V40, cruise=V40, start=0., yield_active=False):
    """Ego driving east under the coordinator's velocity limit (first-order: +1 / -2.5
    m/s^2); ``vehicles(t, ego_x)`` -> [(sid, source, x, y, speed, kwargs)]. 10 Hz."""
    log = []
    ego_y = 0.
    for k in range(int(round(seconds*10))):
        t = start+k*.1
        for i, (sid, source, x, y, speed, kw) in enumerate(vehicles(t, ego_x)):
            ts = t+.01*i
            coord.ingest(obs(sid, source, ts, speed=speed, **kw), x, y, ts, ts, True)
        d = coord.step(t+.09, t+.09, (ego_x, ego_y), ego_v, yield_active, None)
        mo = d.move_over
        target = cruise if d.velocity_limit is None else min(cruise, d.velocity_limit)
        dv = target-ego_v
        ego_v = max(0., ego_v+(min(dv, .1) if dv > 0 else max(dv, -.25 if not d.hard else -.25)))
        ego_x += ego_v*.1
        ego_y = mo.shift_m if mo is not None else 0.
        log.append(SimpleNamespace(t=t, x=ego_x, v=ego_v, d=d, mo=mo, limit=d.velocity_limit, hard=d.hard,
                                   state=mo.state if mo else None,
                                   cls={s: st.classifier.cls for s, st in coord.stations.items()}))
    return log


def first(log, pred):
    return next((r for r in log if pred(r)), None)


def parked(x, y, source='bsm', **kw):
    return lambda t, ego_x: [(19, source, x, y, 0., kw)]


# ------------------------------------------------------------ geometry
def test_scene_facts_edge_shoulder_junction_size_and_sigma(corridor):
    o = obs(19, 'bsm', 0., response='stationary', width=2.2, length=6.5, accuracy=.3)
    on_shoulder = scene_facts(corridor, 300., -3.2, None, o, True)
    assert on_shoulder['shoulder'] == 50 and on_shoulder['edge_m'] == pytest.approx(-1.7)
    assert on_shoulder['d'] == pytest.approx(-3.2) and on_shoulder['right_d'] == pytest.approx(-HALF)
    assert (on_shoulder['width_m'], on_shoulder['length_m'], on_shoulder['sigma_m']) == (2.2, 6.5, .3)
    assert on_shoulder['stationary_response'] and on_shoulder['size_source'] == 'bsm'
    assert on_shoulder['speed_limit'] == pytest.approx(V40)
    curb = scene_facts(corridor, 520., -2.0)         # no shoulder lanelet beyond x=450
    assert curb['shoulder'] is None and curb['edge_m'] == pytest.approx(-.5)
    assert curb['width_m'] is None and curb['size_source'] == 'default' and curb['sigma_source'] == 'default'
    red = scene_facts(corridor, STOP_LINE_X-5., 0.)
    assert red['junction_m'] == pytest.approx(5.) and red['junction_kind'] == 'stop_line'
    assert red['edge_m'] == pytest.approx(HALF)
    # A stale BSM's responseType does not count.
    assert not scene_facts(corridor, 300., -3.2, None, o, False)['stationary_response']


def test_route_frame_uses_the_route_lane_for_a_vehicle_in_a_neighbour_lane():
    c = RouteCorridor(mo_graph(two_lanes=True), [2, 3], [[2], [3]], lookback_m=100., lookahead_m=100.)
    rf = c.route_frame(300., 3.1)
    assert rf['lane_id'] == 2 and rf['d'] == pytest.approx(3.1) and rf['left_d'] == pytest.approx(HALF)


def test_junction_distance(corridor):
    assert corridor.junction_distance(STOP_LINE_X+40.) == (pytest.approx(40.), 'stop_line')
    empty = RouteCorridor(LaneGraph([Lane(id=9, center=[(0., 0.), (100., 0.)])]), [9])
    assert empty.junction_distance(50.) == (math.inf, None)


# ------------------------------------------------------------ BSM fields
def bsm_payload(response='stationary', lights='inUse', siren='notInUse', size=None):
    core = {'id': 19, 'secMark': 1000, 'lat': 350000000, 'long': -850000000, 'elev': 0, 'speed': 0,
            'heading': 7200}
    if size is not None:
        core['size'] = size
    alerts = {'lightsUse': lights, 'sirenUse': siren, 'responseType': response}
    return json.dumps({'coreData': core, 'partII': [{'partII-Id': 1, 'partII-Value': {'vehicleAlerts': alerts}}]})


def test_bsm_size_field_present_absent_and_unavailable():
    o = read_bsm(bsm_payload(size={'width': 240, 'length': 700}), 1e9)
    assert (o.vehicle_width_m, o.vehicle_length_m) == (2.4, 7.)
    o = read_bsm(bsm_payload(), 1e9)
    assert (o.vehicle_width_m, o.vehicle_length_m) == (None, None)
    o = read_bsm(bsm_payload(size={'width': 0, 'length': 1000}), 1e9)
    assert (o.vehicle_width_m, o.vehicle_length_m) == (None, 10.)
    for bad in ({'width': 1024, 'length': 1}, {'width': 1}, [1]):
        with pytest.raises(ValueError):
            read_bsm(bsm_payload(size=bad), 1e9)


@pytest.mark.parametrize('response, lights, siren, counts', [
    ('stationary', 'inUse', 'notInUse', True),       # on scene: lights on, siren off
    ('stationary', 'notInUse', 'notInUse', False),
    ('emergency', 'inUse', 'notInUse', True),
    ('nonEmergency', 'inUse', 'inUse', False),
])
def test_stationary_response_type_counts_as_active_with_lights_or_siren(response, lights, siren, counts):
    assert emergency_active(read_bsm(bsm_payload(response, lights, siren), 1e9))[0] is counts


# ------------------------------------------------------------ classification
def scene(**kw):
    base = dict(junction_m=100., junction_kind='stop_line', edge_m=-1.7, shoulder=50, stationary_response=False)
    base.update(kw)
    return base


def facts(sc, s_rel=200., d=-3.2, heading=0., speed=0.):
    return Facts(valid=True, reliable=True, distance=s_rel, s_rel=s_rel, d_lat=d, heading_rel=heading, speed=speed,
                 v_along=speed, ego_speed=10., scene=sc)


def run(cl, seconds, f_of_t, start=0.):
    out = []
    for k in range(int(round(seconds*10))+1):
        t = start+k*.1
        out.append((t, cl.step(t, f_of_t(t))))
    return out


def became(trace, cls):
    return next((t for t, c in trace if c == cls), None)


def test_on_scene_needs_10_s_stationary_without_a_stationary_bsm():
    trace = run(EvClassifier(ClassifierConfig(), True), 15., lambda t: facts(scene()))
    assert became(trace, 'AHEAD_STOPPED') is not None
    assert became(trace, 'ON_SCENE') == pytest.approx(10.5, abs=.11)     # 10 s + 0.5 s confirmation


def test_on_scene_is_immediate_with_bsm_response_type_stationary():
    trace = run(EvClassifier(ClassifierConfig(), True), 3., lambda t: facts(scene(stationary_response=True)))
    assert became(trace, 'ON_SCENE') == pytest.approx(.5, abs=.11) and became(trace, 'AHEAD_STOPPED') is None


@pytest.mark.parametrize('sc, f_kw, why', [
    (scene(junction_m=8., shoulder=None, edge_m=.2), {}, 'stop_line 8 m away'),            # red light
    (scene(shoulder=None, edge_m=HALF), dict(d=0.), 'mid-lane'),                            # stopped in traffic
    (scene(), dict(heading=math.pi), 'opposite heading'),
    (scene(), dict(heading=None), 'direction unknown'),
    (scene(junction_m=0., junction_kind='junction_area'), {}, 'junction_area 0 m away'),
])
def test_never_on_scene_when_a_condition_fails(sc, f_kw, why):
    cl = EvClassifier(ClassifierConfig(), True)
    trace = run(cl, 30., lambda t: facts(dict(sc, stationary_response=True), **f_kw))
    assert became(trace, 'ON_SCENE') is None
    assert why in cl.state.reason and (cl.onscene is None or cl.onscene['ok'] is False)


def test_edge_band_and_shoulder():
    c = ClassifierConfig()
    assert run(EvClassifier(c, True), 2., lambda t: facts(scene(shoulder=None, edge_m=.7, stationary_response=True),
                                                         d=-.8))[-1][1] == 'ON_SCENE'
    assert run(EvClassifier(c, True), 2., lambda t: facts(scene(shoulder=None, edge_m=.8, stationary_response=True),
                                                         d=-.7))[-1][1] == 'AHEAD_STOPPED'
    assert run(EvClassifier(c, True), 2., lambda t: facts(scene(shoulder=50, edge_m=1.2, stationary_response=True),
                                                         d=-.3))[-1][1] == 'ON_SCENE'


def test_on_scene_hysteresis_keeps_the_class_on_edge_and_junction_noise():
    cl = EvClassifier(ClassifierConfig(), True)
    run(cl, 2., lambda t: facts(scene(shoulder=None, edge_m=.6, stationary_response=True), d=-.9))
    assert cl.cls == 'ON_SCENE'
    run(cl, 5., lambda t: facts(scene(shoulder=None, edge_m=1.1, junction_m=27., stationary_response=True), d=-.4,
                                speed=.8), start=2.1)
    assert cl.cls == 'ON_SCENE'        # band 0.75 + 0.5, junction 30 - 5, speed < 1.0 while held
    run(cl, 2., lambda t: facts(scene(shoulder=None, edge_m=1.4, stationary_response=True), d=-.1), start=7.2)
    assert cl.cls == 'AHEAD_STOPPED'


def test_restart_moving_reclassifies_ahead_moving():
    cl = EvClassifier(ClassifierConfig(), True)
    run(cl, 2., lambda t: facts(scene(stationary_response=True)))
    run(cl, 3., lambda t: facts(None, speed=6.), start=2.1)
    assert cl.cls == 'AHEAD_MOVING'


def test_on_scene_response_is_move_over_only_when_enabled():
    assert response_of('ON_SCENE', True) == MOVE_OVER and response_of('ON_SCENE', False) == HOLD_BEHIND
    assert Entry(19, 'ON_SCENE', Facts(), move_over=True).response == MOVE_OVER
    assert Entry(19, 'AHEAD_STOPPED', Facts(), move_over=True).response == HOLD_BEHIND


# ------------------------------------------------------------ policy (pure)
MO = MoveOverConfig(enabled=True)


def member(sid=19, s=300., d=-3.2, cls='ON_SCENE', speed=0., width=2.4, length=7., sigma=.3, limit=V40):
    return Member(sid, cls, s, d, speed, width, length, sigma, speed_limit=limit)


def ego(s, v=V40, d=0., left_lane=None, ready=False):
    return EgoState(s=s, speed=v, lane_id=2, d=d, right_d=-HALF, left_d=HALF, speed_limit=V40,
                    left_lane=left_lane, lane_change_ready=ready)


def test_pass_speed_and_slowdown_start():
    assert pass_speed(MO, V40) == pytest.approx(V40-9.)             # 40 km/h: 2.1 m/s
    assert pass_speed(MO, 25.) == 4.5 and pass_speed(MO, None) == 4.5
    assert pass_speed(MO, 5.) == MO.min_pass_speed_mps
    assert slowdown_start(MO, V40, 2.1) == 250.
    assert slowdown_start(MO, 30., 4.5) == pytest.approx((900-4.5**2)/2+30+10)    # beyond 250 m


def test_clearance_size_sigma_and_narrowest_member():
    m = member(d=-3.2, width=2.4, sigma=.3)
    assert clearance(m, .39, MO) == pytest.approx((.39-1.01)-(-3.2+1.2)-.3)
    assert clearance(member(width=2.0, sigma=.3), .39, MO) > clearance(m, .39, MO)      # BSM size narrower
    assert clearance(member(sigma=1.), .39, MO) == pytest.approx(clearance(m, .39, MO)-.7)
    a, b = member(19, 300., -3.2), member(20, 312., -2.6, width=2.5, length=10.)
    assert [len(g) for g in clusters([a, b], 30.)] == [2]
    assert [len(g) for g in clusters([a, member(21, 360.)], 30.)] == [1, 1]
    p = MoveOverPolicy(MO)
    out = p.step(0., [a, b], ego(300.-4.049-3.5-200.))
    assert out.state == HOLD                  # the fire truck closer to the lane decides
    assert out.scene['narrowest'] == 20 and out.scene['vehicles'] == 2


def approach(p, s0, members, v=V40, dt=.1, until=None, ego_of=None):
    """Advance the ego along s at the policy limit; returns the outputs."""
    out, s = [], s0
    t = 0.
    while until is None or not until(out):
        e = ego_of(s, v) if ego_of else ego(s, v)
        o = p.step(t, members(t, s) if callable(members) else members, e)
        out.append(SimpleNamespace(t=t, s=s, v=v, o=o))
        target = V40 if o.limit is None else min(V40, o.limit)
        v = max(0., v+max(-2.5, min(1., (target-v)/dt))*dt)
        s += v*dt
        t += dt
        if t > 400:
            break
    return out


def test_approach_slows_to_the_pass_speed_shifts_passes_and_resumes():
    p = MoveOverPolicy(MO)
    rear = 300.-3.5
    out = approach(p, 0., [member()], until=lambda o: o and o[-1].o.state == IDLE and o[-1].t > 5)
    start = first(out, lambda r: r.o.state == APPROACH)
    assert rear-(start.s+MO.base_link_to_front_m) == pytest.approx(250., abs=1.2)
    assert start.o.shift_m == pytest.approx(HALF-1.01-.1)            # 0.39 m in a 3 m lane
    passing = [r for r in out if r.o.state == PASSING]
    assert passing and max(r.v for r in passing) <= V40-9.+.05
    assert all(r.o.limit == pytest.approx(V40-9.) for r in passing)
    resume = first(out, lambda r: r.o.state == RESUME)
    assert resume.s-MO.base_link_to_rear_m >= 300.+3.5+20.-.2 and resume.o.shift_m == 0.
    assert out[-1].o.limit is None and 'resume_done_time' in p.stats or p.state == IDLE
    # The pass speed is reached before the scene.
    at_rear = first(out, lambda r: r.s+MO.base_link_to_front_m >= rear-MO.reach_before_m)
    assert at_rear.v <= V40-9.+.3


def test_insufficient_clearance_holds_15_m_behind_until_the_operator_releases():
    p = MoveOverPolicy(MO)
    m = member(d=-1.6, sigma=.3)                              # partly in the lane
    out = approach(p, 0., [m], until=lambda o: len(o) > 900)
    held = [r for r in out if r.o.state == HOLD]
    assert held and 'HOLD BEHIND: insufficient clearance' in held[-1].o.text
    assert any(lvl == 'warn' and 'insufficient clearance' in txt for r in out for lvl, txt in r.o.events)
    stop = out[-1]
    assert stop.v == pytest.approx(0., abs=.05)
    gap = (300.-3.5)-(stop.s+MO.base_link_to_front_m)
    assert 15. <= gap <= 17.                                   # at least 15 m behind the rear edge
    # No timeout: still holding much later.
    assert p.step(10_000., [m], ego(stop.s, 0.)).state == HOLD
    ok, msg = p.operator_release(10_000., 'operator note')
    assert ok and p.operator_pass['note'] == 'operator note'
    o = p.step(10_000.1, [m], ego(stop.s, 0.))
    assert o.state == APPROACH and o.shift_m == pytest.approx(.39) and o.limit > 0.
    assert any('operator allowed the pass' in txt for _, txt in o.events)
    assert '(operator release)' in o.text


def test_operator_release_outside_a_clearance_hold_is_refused():
    p = MoveOverPolicy(MO)
    assert p.operator_release(0., 'x')[0] is False


def test_lane_change_first_when_a_non_adjacent_lane_exists_then_shift_on_timeout():
    p = MoveOverPolicy(MO)
    o = p.step(0., [member()], ego(50., left_lane=102, ready=True))
    assert o.state == APPROACH and o.lane_change == 'LEFT' and p.option == 'lane_change' and o.shift_m == 0.
    # Completed: the ego centre is in the left lane; RIGHT is requested back after the pass.
    o = p.step(1., [member()], ego(40., d=3.))
    assert p.lc_done
    p2 = MoveOverPolicy(MO)
    p2.step(0., [member()], ego(50., left_lane=102, ready=True))
    o = p2.step(MO.lane_change_timeout_s+.1, [member()], ego(100.))
    assert p2.option == 'shift' and o.shift_m == pytest.approx(.39)
    assert any('in-lane shift instead' in txt for _, txt in o.events)
    # No service / no left lane: the shift directly.
    p3 = MoveOverPolicy(MO)
    assert p3.step(0., [member()], ego(50., left_lane=102, ready=False)).shift_m == pytest.approx(.39)


def test_lane_change_returns_right_after_the_pass():
    p = MoveOverPolicy(MO)
    p.step(0., [member()], ego(50., left_lane=102, ready=True))
    p.step(1., [member()], ego(60., d=3.))
    p.step(2., [member()], ego(296., d=3.))                    # alongside
    o = p.step(3., [member()], ego(300.+3.5+20.+MO.base_link_to_rear_m+.1, d=3.))
    assert o.state == RESUME and o.lane_change == 'RIGHT'


def test_vehicle_restarting_during_the_approach_hands_over_to_the_follow_rule():
    p = MoveOverPolicy(MO)
    p.step(0., [member()], ego(100.))
    assert p.state == APPROACH
    o = p.step(.1, [member(speed=3., cls='AHEAD_MOVING')], ego(101.))
    assert o.state == IDLE and o.limit is None and o.shift_m == 0.
    assert any('started moving' in txt and 'follow rule' in txt for _, txt in o.events)


def test_no_clearance_hold_while_a_scene_vehicle_is_creeping_off():
    """A vehicle creeping (0.5 <= v < restart speed) with a noisy low clearance does not
    start a clearance hold (no spurious operator warning); once still it does."""
    p = MoveOverPolicy(MoveOverConfig(enabled=True))
    p.step(0., [member(s=300., d=-3.2)], ego(60.), {})
    assert p.state == APPROACH
    out = p.step(.1, [member(s=300., d=-2.4, speed=.7)], ego(61.), {})
    assert p.state == APPROACH and not [e for e in out.events if e[0] == 'warn']
    p.step(.2, [member(s=300., d=-2.4, speed=0.)], ego(62.), {})
    assert p.state == HOLD


def test_vehicle_restarting_while_alongside_stops_the_ego_and_lets_it_pull_out():
    p = MoveOverPolicy(MO)
    p.step(0., [member()], ego(100.))
    p.step(.1, [member()], ego(294.))                          # front past the rear edge
    assert p.state == PASSING
    o = p.step(.2, [member(speed=1.5)], ego(295., v=2.))
    assert o.state == STOP_ALONGSIDE and o.limit == 0. and o.hard
    assert any(lvl == 'warn' and 'letting it pull out' in txt for lvl, txt in o.events)
    o = p.step(3., [member(s=302., speed=4.)], ego(295., v=0.))
    assert o.state == STOP_ALONGSIDE and o.limit == 0.
    o = p.step(5., [member(s=295.+4.049+5.+3.5+.5, speed=6., cls='AHEAD_MOVING')], ego(295., v=0.))
    assert o.state == IDLE and o.limit is None
    assert any('pulled out ahead' in txt for _, txt in o.events)


def test_unconfirmed_vehicle_is_held_behind_by_the_existing_rule_not_passed():
    p = MoveOverPolicy(MO)
    o = p.step(0., [member(cls='AHEAD_STOPPED')], ego(100.))
    assert o.state == IDLE and o.limit is None
    assert o.unconfirmed.startswith('HOLD BEHIND: stopped ambulance 19 (not confirmed on scene)')
    # A two-vehicle scene with one unconfirmed member: not passed.
    o = p.step(.1, [member(), member(20, 312., cls='AHEAD_STOPPED')], ego(100.))
    assert o.state == IDLE and o.unconfirmed is not None
    # Losing the confirmation during the approach: back to the hold behind.
    p.step(.2, [member(), member(20, 312.)], ego(100.))
    assert p.state == APPROACH
    o = p.step(.3, [member(), member(20, 312., cls='AHEAD_STOPPED')], ego(101.))
    assert o.state == IDLE and any('no longer confirmed' in txt for _, txt in o.events)


def test_scene_of_two_vehicles_is_passed_as_one_and_text_matches():
    p = MoveOverPolicy(MO)
    a, b = member(19, 300., -3.2), member(20, 315., -3.4, width=2.5, length=10.)
    o = p.step(0., [a, b], ego(100.))
    assert o.state == APPROACH and o.scene['vehicles'] == 2
    assert o.text.startswith('MOVE OVER: scene of 2 vehicles') and 'clearance' in o.text and 'pass 2.1 m/s' in o.text
    p.step(.1, [a, b], ego(293.))
    assert p.state == PASSING
    # Still passing alongside the second vehicle; resume only past the whole scene.
    assert p.step(.2, [a, b], ego(320.)).state == PASSING
    assert p.step(.3, [a, b], ego(315.+5.+20.+1.13+.1)).state == RESUME


def test_resume_ramps_the_limit_then_clears_it():
    p = MoveOverPolicy(MO)
    p.step(0., [member()], ego(100.))
    p.step(.1, [member()], ego(294.))
    o = p.step(.2, [member()], ego(330., v=2.))
    assert o.state == RESUME and o.limit == pytest.approx(V40-9.) and o.shift_m == 0.
    o = p.step(4.2, [member()], ego(340., v=4.))
    assert o.limit == pytest.approx(V40-9.+.5*4.)
    o = p.step(20., [member()], ego(400., v=V40))
    assert o.state == IDLE and o.limit is None


def test_passed_stationary_vehicles_leave_the_set_when_they_move():
    p = MoveOverPolicy(MO)
    p.step(0., [member()], ego(100.))
    p.step(.1, [member()], ego(294.))
    assert 19 in p.passed
    p.step(.2, [], ego(340.), speeds={19: 0.})
    assert 19 in p.passed
    p.step(.3, [], ego(341.), speeds={19: 3.})
    assert 19 not in p.passed


def test_stop_limit_profile():
    assert stop_limit(MO, 0.) == 0. and stop_limit(MO, -5.) == 0.
    v = stop_limit(MO, 50.)
    assert v*MO.response_time_s+v*v/(2*MO.comfort_decel_mps2) == pytest.approx(50.)


def test_config_validation():
    with pytest.raises(ValueError, match='encroach_opposite'):
        MoveOverConfig(encroach_opposite=True)
    with pytest.raises(ValueError):
        MoveOverConfig(pass_speed_mps=-1.)
    assert MoveOverConfig().enabled is False


def test_disabled_policy_does_nothing():
    p = MoveOverPolicy(MoveOverConfig())
    assert p.step(0., [member()], ego(100.)).state == IDLE and p.last.limit is None


# ------------------------------------------------------------ end to end (coordinator)
def test_e2e_shoulder_bsm_stationary_slows_shifts_passes_resumes(corridor):
    coord = coordinator(corridor)
    log = drive(coord, 90., parked(380., -3.2, response='stationary', accuracy=.3))
    cls = [r.cls.get(19) for r in log]
    assert 'ON_SCENE' in cls and 'AHEAD_STOPPED' not in cls
    start = first(log, lambda r: r.state == APPROACH)
    assert start is not None and 240. <= (380.-3.5)-(start.x+4.049) <= 262.
    passing = [r for r in log if r.state == PASSING]
    assert passing and max(r.v for r in passing) <= V40-9.+.1 and min(r.v for r in passing) > 1.
    assert first(log, lambda r: r.state == RESUME) is not None
    assert log[-1].state == IDLE and log[-1].limit is None
    # No yield after passing the stationary vehicle (no close-behind trigger).
    assert not any(r.d.trigger for r in log)
    assert any(r.mo.shift_m == pytest.approx(.39) for r in log)


def test_e2e_srm_only_needs_10_s_before_move_over(corridor):
    coord = coordinator(corridor)
    log = drive(coord, 20., parked(380., -3.2, source='srm'), ego_x=-400.)
    on = first(log, lambda r: r.cls.get(19) == 'ON_SCENE')
    stopped = first(log, lambda r: r.cls.get(19) == 'AHEAD_STOPPED')
    assert stopped is not None and on is not None and 10. <= on.t-stopped.t <= 11.5


def test_e2e_red_light_and_mid_lane_never_on_scene(corridor):
    for x, y in ((STOP_LINE_X-4., -.9), (380., 0.)):
        coord = coordinator(corridor)
        log = drive(coord, 60., parked(x, y, response='stationary'), ego_x=100.)
        assert all(r.cls.get(19) != 'ON_SCENE' for r in log)
        assert all(r.state == IDLE for r in log)
        # Queue stop: front bumper follow.stop_behind_unconfirmed_m (20 m) behind the rear edge.
        gap = (x-3.5)-(log[-1].x+4.049)
        assert log[-1].v == pytest.approx(0., abs=.1) and 19.5 <= gap <= 22.


def test_e2e_red_light_queue_stop_then_restart_follows_with_the_gap_opening(corridor):
    """Not confirmed on scene (stop line 4 m ahead): queued 20 m behind the rear edge;
    when it drives off, the follow rule applies (no close following, gap opens)."""
    x0, go = STOP_LINE_X-4., 50.

    def veh(t, ego_x):
        if t < go:
            return [(19, 'bsm', x0, -.9, 0., dict(response='emergency', accuracy=.3))]
        dt = t-go
        v = min(8., 2.*dt)
        x = x0+(dt*dt if dt < 4. else 16.+8.*(dt-4.))
        return [(19, 'bsm', x, -.9, v, dict(response='emergency', accuracy=.3))]
    log = drive(coord := coordinator(corridor), 110., veh, ego_x=300.)
    stopped = [r for r in log if r.t < go]
    gap = (x0-3.5)-(stopped[-1].x+4.049)
    assert stopped[-1].v == pytest.approx(0., abs=.1) and 19.5 <= gap <= 22.
    after = [r for r in log if r.t >= go]
    first_move = first(after, lambda r: r.v > .5)
    assert first_move is not None and first_move.t-go < 8.
    # The ego never closes in after the restart; the gap grows towards 152.4 m.
    def amb_x(t):
        dt = t-go
        return x0+(dt*dt if dt < 4. else 16.+8.*(dt-4.))
    gaps = [(amb_x(r.t)-3.5)-(r.x+4.049) for r in after]
    assert min(gaps) >= gap-1. and gaps[-1] > 100.
    assert coord.stations[19].classifier.cls == 'AHEAD_MOVING'


def test_e2e_partly_blocking_holds_15_m_behind(corridor):
    coord = coordinator(corridor)
    log = drive(coord, 80., parked(380., -1.6, response='stationary', accuracy=.3))
    assert log[-1].state == HOLD and log[-1].v == pytest.approx(0., abs=.05)
    gap = (380.-3.5)-(log[-1].x+4.049)
    assert 14.5 <= gap <= 18.
    assert coord.move_over_status()['text'].startswith('HOLD BEHIND: insufficient clearance')


def test_e2e_restart_alongside_stops_the_ego(corridor):
    coord = coordinator(corridor)

    def veh(t, ego_x):
        x = 380.
        if ego_x+4.049 > 380.-3.5+2.:                 # ego front 2 m past the rear edge
            veh.go = veh.go or t
        if veh.go:
            x += .5*2.*(t-veh.go)**2
        return [(19, 'bsm', x, -3.2, 2.*(t-veh.go) if veh.go else 0., dict(response='stationary', accuracy=.3))]
    veh.go = None
    log = drive(coord, 80., veh)
    stop = first(log, lambda r: r.state == STOP_ALONGSIDE)
    assert stop is not None and stop.limit == 0. and stop.hard
    after = [r for r in log if r.t >= stop.t]
    assert min(r.v for r in after[:40]) == pytest.approx(0., abs=.05)


def test_e2e_size_field_changes_the_clearance(corridor):
    out = {}
    for w in (None, 2.0):
        coord = coordinator(corridor)
        kw = dict(response='stationary', accuracy=.3)
        if w:
            kw.update(width=w, length=6.)
        log = drive(coord, 30., parked(380., -3.0, **kw))
        out[w] = first(log, lambda r: r.mo and r.mo.scene).mo.scene
    assert out[None]['sizes']['19']['size_source'] == 'default'
    assert out[2.0]['sizes']['19']['size_source'] == 'bsm'
    assert out[2.0]['clearance_m'] == pytest.approx(out[None]['clearance_m']+.2, abs=.02)


def test_from_lanelet2_speed_limit_is_in_m_per_s():
    """The lanelet tag is km/h; Lane.speed_limit must be m/s (40 -> 11.11), else the
    pass speed (limit - 9 m/s) would never drop below 4.5 m/s."""
    lanelet2 = pytest.importorskip('lanelet2')
    from lanelet2.core import AttributeMap, Lanelet, LineString3d, Point3d, getId
    from cuip_v2x_emergency_yield.route_geometry import from_lanelet2
    left = LineString3d(getId(), [Point3d(getId(), 0., 1.5, 0.), Point3d(getId(), 50., 1.5, 0.)])
    right = LineString3d(getId(), [Point3d(getId(), 0., -1.5, 0.), Point3d(getId(), 50., -1.5, 0.)])
    ll = Lanelet(getId(), left, right, AttributeMap({'type': 'lanelet', 'subtype': 'road', 'location': 'urban',
                                                    'one_way': 'yes', 'speed_limit': '40'}))
    m = lanelet2.core.LaneletMap()
    m.add(ll)
    rules = lanelet2.traffic_rules.create(lanelet2.traffic_rules.Locations.Germany,
                                          lanelet2.traffic_rules.Participants.Vehicle)
    g = from_lanelet2(m, lanelet2.routing.RoutingGraph(m, rules))
    assert g.lanes[ll.id].speed_limit == pytest.approx(V40, abs=.01)
    assert pass_speed(MoveOverConfig(), g.lanes[ll.id].speed_limit) == pytest.approx(V40-9., abs=.01)


def test_e2e_noisy_position_does_not_make_the_clearance_decision_flicker(corridor):
    """The scene geometry uses the mean position while the vehicle stands: lateral noise
    of +-0.6 m around a passable position (clearance ~1.1 m) gives one steady decision."""
    import random
    rnd = random.Random(7)
    coord = coordinator(corridor)
    log = drive(coord, 60., lambda t, ego_x: [(19, 'bsm', 380.+rnd.uniform(-.6, .6), -3.2+rnd.uniform(-.6, .6), 0.,
                                               dict(response='stationary', accuracy=.3))])
    states = [r.state for r in log if r.state in (APPROACH, HOLD)]
    flips = sum(1 for a, b in zip(states, states[1:]) if a != b)
    assert states and flips == 0 and HOLD not in states
    assert any(r.state == PASSING for r in log)


def test_e2e_move_over_limit_and_factor_text(corridor):
    coord = coordinator(corridor)
    log = drive(coord, 40., parked(380., -3.2, response='stationary', accuracy=.3))
    r = first(log, lambda r: r.state == APPROACH)
    assert r.d.limit_source == 'move over' and r.d.limit_station == 19
    specs = pf.build_specs(False, None, r.limit, 19, {}, {}, limit_detail=r.mo.text)
    assert specs[0].detail.startswith('MOVE OVER: on-scene ambulance') and specs[0].behavior == pf.SLOW_DOWN
    s = pf.steering_spec(None, 19, pf.CLASSIFIER, 'move_over', .4, 30., None, r.mo.text)
    assert s.behavior == pf.SHIFT_LEFT and s.detail.endswith('shift 0.40 m left')


# ------------------------------------------------------------ profiles and parameters
def profile(name):
    import os
    here = os.path.join(os.path.dirname(__file__), '..', 'config', name)
    return yaml.safe_load(open(here))['/**']['ros__parameters']


def test_move_over_enabled_only_in_the_sim_profile():
    assert profile('sim_ev_classifier.yaml')['move_over']['enabled'] is True
    for name in ('vehicle_shadow.yaml', 'vehicle_in_lane_stop.yaml', 'vehicle_native_pull_over.yaml'):
        assert profile(name)['move_over']['enabled'] is False, name
    for name in ('sim_ev_classifier.yaml', 'vehicle_in_lane_stop.yaml', 'vehicle_shadow.yaml'):
        p = profile(name)
        assert p['move_over']['encroach_opposite'] is False
        assert p['classify']['onscene_min_stationary_s'] == 10. and 'on_scene_dwell_s' not in p['classify']


def test_profile_keys_are_declared_parameters():
    from cuip_v2x_emergency_yield.ev_node import ev_defaults, move_over_config
    d = ev_defaults()
    for name in ('sim_ev_classifier.yaml', 'vehicle_in_lane_stop.yaml', 'vehicle_shadow.yaml'):
        for key in profile(name)['move_over']:
            assert 'move_over.'+key in d, key
        for key in profile(name)['classify']:
            assert 'classify.'+key in d, key
    c = move_over_config(dict(d, **{'follow.comfort_decel_mps2': 1., 'follow.max_decel_mps2': 2.5,
                                    'move_over.enabled': True}))
    assert c.enabled and c.comfort_decel_mps2 == 1. and c.pass_speed_mps == 4.5


# ------------------------------------------------------------ node glue (no ROS graph)
class FakeNode:
    """EvNodeMixin methods on a stub (lateral offset, operator release)."""
    from cuip_v2x_emergency_yield.ev_node import EvNodeMixin as _M
    update_lateral_offset = _M.update_lateral_offset
    move_over_output = _M.move_over_output
    move_over_release = _M.move_over_release
    shift_lead_entry = _M.shift_lead_entry

    def __init__(self, mo_out, policy=None):
        self.published, self.logs = [], []
        self.lateral_pub = SimpleNamespace(publish=self.published.append)
        self.lateral_msg = lambda lateral_offset: SimpleNamespace(lateral_offset=lateral_offset, stamp=None)
        clock = SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: None))
        self.get_clock = lambda: clock
        log = SimpleNamespace(info=self.logs.append, warn=self.logs.append)
        self.get_logger = lambda: log
        self.ev_available = lambda: True
        self.right_bias_m = lambda: .6
        self.policy = SimpleNamespace(active=False)
        self.yield_class = None
        self.ev_decision = SimpleNamespace(move_over=mo_out)
        self.lateral_offset, self.lateral_offset_owned, self.lateral_kind = 0., False, None
        self.ev_enabled = self.move_over_enabled = True
        self.ev = SimpleNamespace(entries=[], move_over=policy or MoveOverPolicy(MO))
        self.p = {'trigger_time_oncoming_s': 15., 'oncoming.shift_lead_s': 8.}


def test_node_publishes_the_move_over_shift_and_resets_it():
    from cuip_v2x_emergency_yield.move_over import MoveOverOutput
    n = FakeNode(MoveOverOutput(state=APPROACH, shift_m=.39))
    n.update_lateral_offset(True)
    assert [m.lateral_offset for m in n.published] == [pytest.approx(.4)] and n.lateral_kind == 'move_over'
    assert 'move over' in n.logs[-1]
    n.update_lateral_offset(True)
    assert len(n.published) == 1                                  # no republish
    n.ev_decision.move_over = MoveOverOutput(state=RESUME, shift_m=0.)
    n.update_lateral_offset(True)
    assert n.published[-1].lateral_offset == 0. and not n.lateral_offset_owned
    # Actions not allowed: never published.
    n2 = FakeNode(MoveOverOutput(state=APPROACH, shift_m=.39))
    n2.update_lateral_offset(False)
    assert n2.published == []


def test_node_oncoming_right_bias_takes_precedence_over_the_move_over_shift():
    from cuip_v2x_emergency_yield.move_over import MoveOverOutput
    n = FakeNode(MoveOverOutput(state=APPROACH, shift_m=.39))
    n.policy.active, n.yield_class = True, 'ONCOMING'
    n.update_lateral_offset(True)
    assert n.published[-1].lateral_offset == pytest.approx(-.6) and n.lateral_kind == 'right_bias'


def test_node_operator_release_allows_the_pass_only_in_a_clearance_hold():
    p = MoveOverPolicy(MO)
    n = FakeNode(None, p)
    assert n.move_over_release(0., 'ctx')[0] is False             # nothing held
    p.step(0., [member(d=-1.6)], ego(100.))
    assert p.state == HOLD
    handled, ok, msg = n.move_over_release(1., 'state=IDLE wall_time=x caller=unknown')
    assert handled and ok and 'operator allows the pass' in msg
    assert any('OPERATOR allowed the pass' in line for line in n.logs)


def test_node_logs_move_over_events_of_both_levels_with_a_real_rclpy_logger():
    """rclpy refuses a severity change at one call site: the node crashed in the sim when
    a WARN followed an INFO event through a shared call."""
    rclpy_logging = pytest.importorskip('rclpy.logging')
    from cuip_v2x_emergency_yield.ev_node import log_move_over_event
    logger = rclpy_logging.get_logger('test_move_over_events')
    for level in ('info', 'warn', 'info', 'warn'):
        log_move_over_event(logger, level, f'event {level}')
