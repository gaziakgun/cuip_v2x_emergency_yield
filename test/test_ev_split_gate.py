"""EV input decisions (2026-12-05): SRM-only track after a split (kept triggering,
marked unconfirmed) and re-merge; factor text and status with both source values;
adaptive association gate from the BSM accuracy; simultaneous ID rotation warning.
Pure (no ROS graph)."""
import json
import math
from types import SimpleNamespace

import pytest

from cuip_v2x_emergency_yield.bsm_adapter import parse_bsm, read_bsm
from cuip_v2x_emergency_yield.input_fusion import InputConfig
from cuip_v2x_emergency_yield.planning_factors import describe
from cuip_v2x_emergency_yield.response_arbiter import Entry

from test_ev_association import coordinator, corridor, simulate, two_vehicle_feed   # noqa: F401


def conflict_feed(offset_until=math.inf, rotate_at=8., offset=15.):
    """BSM 19 (rotating to 1019 at ``rotate_at``) and SRM 19 ``offset`` m ahead of it
    until ``offset_until``, then at the same position; 15 m/s east."""
    def feed(t):
        sid = 19 if t < rotate_at else 1019
        x = -400.+15.*t
        return [(sid, 'bsm', x, 0., 90., 15., None),
                (19, 'srm', x+(offset if t < offset_until else 0.), 0., None, None, None)]
    return feed


def by_kind(coord, kind):
    return [ev for ev in coord.events if ev[3] == kind]


# --------------------------------------------- decision 1: split / re-merge
def test_srm_only_track_after_a_split_keeps_triggering_marked_unconfirmed(corridor):
    """A second real vehicle (SRM 15 m ahead for the whole run): split at the rotation,
    the SRM-only track keeps triggering, is marked unconfirmed, and is never merged
    back while the two are apart."""
    coord = coordinator(corridor)
    log = simulate(coord, 24., conflict_feed(), yield_after_trigger=True)    # still behind the ego
    assert len(by_kind(coord, 'split')) == 1
    assert not by_kind(coord, 'merged')
    assert all(e.keys == [19, 1019] for e in log if e.t >= 9.)
    srm_only = coord.stations[19]
    assert srm_only.unconfirmed == 'SRM-only after split'
    assert coord.stations[1019].unconfirmed is None
    e = srm_only.entry
    assert e.trigger and e.unconfirmed == 'SRM-only after split'
    assert 'unconfirmed: SRM-only after split' in e.flags
    assert describe(e, 19).endswith('; unconfirmed: SRM-only after split')
    status = {t["station"]: t for t in coord.status(24.)["tracks"]}
    assert status[19]['unconfirmed'] == 'SRM-only after split' and status[19]['split_partners'] == [1019]
    assert status[1019]['unconfirmed'] is None
    # The yield started on the more threatening (SRM-only) track and is still held.
    assert log[-1].active and log[-1].d.focus == 19


def test_split_tracks_merge_back_once_consistent_keeping_identity_and_state(corridor):
    """The SRM offset disappears at 14 s: after remerge_persist_s (2 s) the tracks merge
    back into the older one (key 19) without a reset or re-trigger."""
    coord = coordinator(corridor)
    log = simulate(coord, 24., conflict_feed(offset_until=14.), yield_after_trigger=True)
    split, merged = by_kind(coord, 'split'), by_kind(coord, 'merged')
    assert len(split) == 1 and len(merged) == 1
    t_merge = merged[0][0]
    assert 16. <= t_merge <= 17.5, t_merge           # >= 2 s after the positions agree
    assert merged[0][1] == 19 and 'track 1019' in merged[0][4]
    assert all(e.keys == [19] for e in log if e.t > t_merge)
    st = coord.stations[19]
    assert st.inputs.ids() == {'bsm': 1019, 'srm': 19}
    assert st.unconfirmed is None and st.split_partners == set()
    assert coord.resolve(1019) == 19
    # No state reset: no class transition and the same fused generation across the merge,
    # the trigger and the yield continue without a gap.
    before = [e for e in log if e.t < t_merge-.05][-1]
    after = [e for e in log if e.t > t_merge+.05]
    assert not [ev for ev in coord.events if ev[1] == 19 and ev[0] > t_merge-.05 and ev[3] not in ('merged',)
                and not str(ev[3]).startswith('source')]
    assert all(e.gen[19] == before.gen[19] for e in after)
    assert all(e.cls[19] == before.cls[19] for e in after[:20])
    assert all(e.active and e.d.focus == 19 and e.d.trigger for e in log if e.t >= before.t)
    assert all(e.settled[19] for e in after)


def test_merge_into_the_older_track_renames_the_yield_station(corridor):
    """The yield runs on the younger (BSM) track; after the merge the node-side yield
    station resolves to the surviving key and stays active."""
    coord = coordinator(corridor)
    simulate(coord, 12., conflict_feed(offset_until=11.))
    # Pretend the yield had been started on 1019; the step resolves it after the merge.
    d = None
    for k in range(80):
        t = 12.+k*.1
        for i, (sid, source, x, y, h, v, alt) in enumerate(conflict_feed(offset_until=11.)(t)):
            from test_ev_association import ob
            coord.ingest(ob(sid, source, t+.01*i, h, v), x, y, t+.01*i, t+.01*i, True, alt_xy=alt)
        d = coord.step(t+.09, t+.09, (0., 0.), 0., True, 1019)
    assert coord.resolve(1019) == 19
    assert d.focus == 19 and d.reason != 'yield station not tracked'


# ---------------------------------------------- decision 2: factor / status
def test_factor_text_shows_both_distances_only_during_a_source_conflict():
    f = SimpleNamespace(s_rel=-120., distance=120., valid=True)
    plain = Entry(19, 'BEHIND_APPROACHING', f, True, 8., 'tau')
    assert describe(plain, 19) == 'ambulance 19 behind, 120 m, tau 8.0 s'
    conflict = Entry(19, 'BEHIND_APPROACHING', f, True, 8., 'tau', unreliable='source conflict (x)',
                     sources=dict(used='SRM', distances={'BSM': 135., 'SRM': 120.}))
    assert describe(conflict, 19) == 'ambulance 19 behind, 120 m (used: SRM) / BSM 135 m, tau 8.0 s, source conflict'
    missing = Entry(19, 'BEHIND_APPROACHING', f, True, 8., 'tau', unreliable='source conflict (x)',
                    sources=dict(used='BSM', distances={'BSM': 41., 'SRM': None}))
    assert describe(missing, 19) == 'ambulance 19 behind, 41 m (used: BSM) / SRM n/a, tau 8.0 s, source conflict'
    follow = Entry(19, 'AHEAD_MOVING', SimpleNamespace(s_rel=37., distance=37., valid=True),
                   unreliable='source conflict', sources=dict(used='BSM', distances={'BSM': 37., 'SRM': 52.}))
    assert describe(follow, 19, limit=3.5) == \
        'ambulance 19 ahead, following at 37 m (used: BSM) / SRM 52 m (limit 3.5 m/s), source conflict'


def test_conflict_entry_names_the_source_that_drives_the_decision(corridor):
    """Same id, SRM 15 m ahead (closer to the ego behind it): unreliable; the SRM
    position drives the trigger and both distances are in the entry and status."""
    coord = coordinator(corridor)
    simulate(coord, 12., conflict_feed(rotate_at=math.inf))
    e = coord.stations[19].entry
    assert e.unreliable and e.sources['used'] == 'SRM'
    assert e.sources['distances']['BSM'] - e.sources['distances']['SRM'] == pytest.approx(15., abs=1.5)
    text = describe(e, 19)
    assert '(used: SRM) / BSM' in text and text.endswith(', source conflict')
    tr = coord.status(12.)['tracks'][0]
    assert tr['position_sources']['used'] == 'SRM'
    json.dumps(coord.status(12.))


def test_status_always_carries_per_source_values(corridor):
    def feed(t):
        x = -400.+15.*t
        return [(19, 'bsm', x, 0., 90., 15., None), (19, 'srm', x, 0., None, None, None)]
    coord = coordinator(corridor)
    simulate(coord, 6., feed)
    tr = coord.status(6.)['tracks'][0]
    assert tr['position_sources'] is None                       # no conflict: short text
    assert describe(coord.stations[19].entry, 19).count(' m') == 1
    for name in ('bsm', 'srm'):
        src = tr['inputs']['sources'][name]
        v = src['values']
        assert v['available'] and v['distance_m'] > 0 and v['tau_s'] is not None
        assert v['speed_mps'] == pytest.approx(15., abs=.5) and v['heading_deg'] == pytest.approx(90., abs=2.)
        assert src['quality'] is not None
    assert tr['inputs']['sources']['bsm']['values']['velocity_source'] == 'measured'


# ------------------------------------------------ decision 3: adaptive gate
def bsm_json(accuracy=None, major=None):
    core = {'id': '00000013', 'secMark': 1000, 'lat': 350000000, 'long': -850000000, 'elev': 0,
            'speed': 750, 'heading': 7200}
    if accuracy is not None:
        core['accuracy'] = accuracy
    return json.dumps({'coreData': core})


def test_bsm_accuracy_is_parsed_and_unavailable_is_none():
    a = parse_bsm(bsm_json(dict(semiMajor=40, semiMinor=20, orientation=16384))).accuracy
    assert a == dict(semi_major_m=2.0, semi_minor_m=1.0, orientation_deg=pytest.approx(90., abs=.01))
    assert parse_bsm(bsm_json()).accuracy is None
    assert parse_bsm(bsm_json(dict(semiMajor=255, semiMinor=255, orientation=65535))).accuracy is None
    o = parse_bsm(bsm_json(dict(semiMajor=10, semiMinor=255, orientation=65535))).accuracy
    assert o == dict(semi_major_m=.5, semi_minor_m=None, orientation_deg=None)
    assert read_bsm(bsm_json(dict(semiMajor=10, semiMinor=10, orientation=0)), 1e9).accuracy['semi_major_m'] == .5
    for bad in (dict(semiMajor=256, semiMinor=1, orientation=0), dict(semiMajor=1, semiMinor=1),
                dict(semiMajor='x', semiMinor=1, orientation=0), [1, 2, 3]):
        with pytest.raises(ValueError):
            parse_bsm(bsm_json(bad))


def test_gate_scales_with_the_accuracy_and_is_clamped():
    from cuip_v2x_emergency_yield.ev_time import TimeConfig, LatencyMonitor
    from cuip_v2x_emergency_yield.input_fusion import StationInputs
    c = InputConfig()
    inputs = StationInputs(c, 1., TimeConfig(), LatencyMonitor(5.))
    assert inputs.gate() == (5., 'default')
    assert inputs.conflict_threshold() == 10.
    for sigma, gate in ((.2, 2.), (1., 4.), (2., 8.), (5., 10.)):
        inputs.sources['bsm'].last_obs = SimpleNamespace(accuracy=dict(semi_major_m=sigma))
        assert inputs.gate() == (pytest.approx(gate), 'bsm accuracy')
    inputs.sources['bsm'].last_obs = SimpleNamespace(accuracy=dict(semi_major_m=1.))
    assert inputs.gate(dict(semi_major_m=2.))[0] == pytest.approx(8.)      # the larger one
    assert inputs.conflict_threshold() == 10.                               # never below the default
    inputs.sources['bsm'].last_obs = SimpleNamespace(accuracy=dict(semi_major_m=3.))
    assert inputs.conflict_threshold() == 15.
    inputs.sources['bsm'].last_obs = SimpleNamespace(accuracy=dict(semi_major_m=12.7))
    assert inputs.conflict_threshold() == 25.
    for bad in (dict(assoc_gate_min_m=11.), dict(assoc_gate_k=0.), dict(position_conflict_max_m=5.),
                dict(remerge_persist_s=-1.), dict(rotation_sync_radius_m=math.nan)):
        with pytest.raises(ValueError):
            InputConfig(**bad)


@pytest.mark.parametrize('accuracy, jump, joins', [
    (None, 4., True),       # default gate 5 m
    (.5, 4., False),        # gate 2 m: a new vehicle
    (2., 7., True),         # gate 8 m: the same vehicle
    (None, 7., False)])
def test_rotation_association_uses_the_gate_from_the_accuracy(corridor, accuracy, jump, joins):
    """A rotated id that appears ``jump`` m (lateral) from the prediction joins the track
    only within the gate in use; the status shows that gate."""
    def feed(t):
        x = -500.+15.*t
        if t < 3.:
            return [(19, 'bsm', x, 0., 90., 15., None, accuracy)]
        return [(1019, 'bsm', x, jump, 90., 15., None, accuracy)]
    coord = coordinator(corridor)
    simulate(coord, 5., feed)
    assert (sorted(coord.stations) == [19]) is joins
    gate = coord.status(5.)['tracks'][0]['inputs']
    assert gate['assoc_gate_m'] == (5. if accuracy is None else max(2., min(10., 4.*accuracy)))
    assert gate['gate_basis'] == ('default' if accuracy is None else 'bsm accuracy')


# ----------------------------------------- decision 4: rotation sync WARN
def rotation_warnings(coord, log):
    return [e for e in log if any('simultaneous ID rotation nearby' in f for f in e.d.flags)]


def test_simultaneous_rotation_of_two_nearby_vehicles_warns(corridor):
    coord = coordinator(corridor)
    log = simulate(coord, 20., two_vehicle_feed(3., 0., phase=0.))
    warned = rotation_warnings(coord, log)
    assert warned and warned[0].t == pytest.approx(8.3, abs=.4)
    assert coord.warnings and 'stations 19 and 20' in coord.warnings[0][1]
    assert sorted(coord.status(20.)['rotation_warning']['stations']) == [19, 20]


@pytest.mark.parametrize('lateral, longitudinal, phase', [(3., 0., 4.), (0., 80., 0.)])
def test_staggered_or_distant_rotations_do_not_warn(corridor, lateral, longitudinal, phase):
    coord = coordinator(corridor)
    log = simulate(coord, 20., two_vehicle_feed(lateral, longitudinal, phase=phase))
    assert not rotation_warnings(coord, log) and not coord.warnings
    assert coord.status(20.)['rotation_warning'] is None


def test_tracker_noise_tolerance_follows_the_bsm_accuracy():
    from cuip_v2x_emergency_yield.ev_time import TimeConfig, LatencyMonitor
    from cuip_v2x_emergency_yield.input_fusion import StationInputs
    inputs = StationInputs(InputConfig(), 1., TimeConfig(), LatencyMonitor(5.))
    assert inputs.tracker_noise('bsm', None) == 1.
    assert inputs.tracker_noise('bsm', dict(semi_major_m=.3)) == 1.          # never below the default
    assert inputs.tracker_noise('bsm', dict(semi_major_m=2.)) == 4.
    assert inputs.tracker_noise('srm', dict(semi_major_m=2.)) == 1.          # SRM unchanged


def test_prediction_survives_a_gnss_jump_reset():
    """A single outlier resets the tracker; association still predicts from before it."""
    from cuip_v2x_emergency_yield.emergency_tracker import EmergencyTracker
    tr = EmergencyTracker()
    for k in range(10):
        tr.update(k*.1, 15.*k*.1, 0.)
    tr.update(1., 15.+30., 0.)                     # jump: reset, the outlier is dropped
    assert tr.last_reset_reason.startswith('GNSS jump') and not tr.samples
    x, y, vx, vy = tr.predict(1.1)
    assert x == pytest.approx(16.5, abs=.1) and vx == pytest.approx(15., abs=.1)
    assert tr.predict(2.5) is None                 # beyond max_ahead_s
    assert tr.estimate(1.1) is None                # the legacy estimate is unchanged


@pytest.mark.parametrize('sigma', [1., 2.])
@pytest.mark.parametrize('seed', [1, 2, 3])
def test_one_noisy_rotating_vehicle_stays_one_track_with_accuracy(corridor, sigma, seed):
    import random
    rnd = random.Random(seed)

    def feed(t):
        x = -500.+15.*t
        return [(19+1000*int(t//4.), 'bsm', x+rnd.gauss(0., sigma), rnd.gauss(0., sigma), 90., 15., None, sigma)]
    coord = coordinator(corridor)
    log = simulate(coord, 30., feed)
    assert all(e.keys == [19] for e in log[5:])
