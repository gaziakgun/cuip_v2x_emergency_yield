"""EV input decisions, round 4 (2026-12-05): the yield handover (INFO log with old / new
track, reason and tau; status; factor "handover A -> B"), clean-up of duplicate tracks
(silent superseded tracks pruned, one factor entry per active yield, ambiguous clusters
in the status, the max_tracks safety cap) and the inherited velocity prior of a track
opened by an ambiguous id change. Pure (no ROS graph)."""
import math
import random
import re

import pytest

from cuip_v2x_emergency_yield import planning_factors as pf
from cuip_v2x_emergency_yield.emergency_tracker import PRIOR_MAX_AGE_S, EmergencyTracker
from cuip_v2x_emergency_yield.ev_classifier import Facts
from cuip_v2x_emergency_yield.ev_coordinator import CoordinatorConfig, EvCoordinator
from cuip_v2x_emergency_yield.response_arbiter import Entry

from test_ev_association import coordinator, corridor, ob, simulate   # noqa: F401
from test_ev_split_gate import first_triggers, noisy_pair_feed

HANDOVER = re.compile(r'handover (\d+) -> (\d+): track \1 silent [\d.]+ s after an ambiguous id change; '
                      r'most threatening successor, tau -?[\d.]+ s')


def flat(tracks):
    """Status track entries with the ambiguous clusters expanded."""
    out = []
    for t in tracks:
        out += t['tracks'] if 'cluster' in t else [t]
    return out


# ------------------------------------------------------------- handover
def test_handover_is_logged_with_old_new_reason_and_tau(corridor):
    """BSM only, yield on track 19; the simultaneous rotation at 18 s opens new tracks:
    once 19 has been silent for coast_max_s the yield moves to the most threatening
    successor. The INFO event names both tracks, the reason and tau; the status and the
    factor detail show it."""
    got, coord, log = first_triggers(corridor, noisy_pair_feed(1, 6., False, sigma=.5), seconds=21.)
    hand = [e for e in coord.events if e[3] == 'yield handover']
    assert len(hand) == 1
    t, new, old_text, _, why = hand[0]
    m = HANDOVER.fullmatch(why)
    assert m, why
    old = int(m.group(1))
    assert int(m.group(2)) == new and old_text == f'yield station {old}' and old % 1000 == new % 1000
    assert 18. < t <= 18.+coord.input_config.coast_max_s+.3          # prompt, after coast_max_s
    h = coord.handovers[-1]
    assert (h['old'], h['new']) == (old, new) and 'silent' in h['reason']
    assert 13. < h['tau_s'] < 16.          # the trigger's tau (gap / speed), near the 15 s threshold
    status = coord.status(log[-1].t+.09)
    assert status['yield_handover'] == h and coord.last_handover(new) == h
    assert coord.resolve(old) == new
    entries = {e.station: e for e in coord.entries}
    detail = pf.build_specs(True, new, None, None, entries, {}, handover=(old, new))[0].detail
    assert detail.endswith(f'; handover {old} -> {new}')
    assert all(e.d.reason != 'yield station not tracked' for e in log if e.active)


def entry(station, cls='BEHIND_APPROACHING', s_rel=-120., tau=8.):
    return Entry(station, cls, Facts(valid=True, distance=abs(s_rel), s_rel=s_rel), tau=tau)


def test_one_factor_entry_per_yield_showing_the_deciding_track():
    """A limit from another track of the yield track's ambiguous cluster is noted in the
    yield's entry instead of a second entry; a limit from an unrelated track stays its
    own entry."""
    entries = {7020: entry(7020), 7019: entry(7019, 'AHEAD_MOVING', 33.)}
    one = pf.build_specs(True, 7020, 3., 7019, entries, {}, same_yield={7019, 7020})
    assert len(one) == 1 and one[0].station == 7020 and one[0].behavior == pf.STOP
    assert one[0].detail == 'ambulance 7020 behind, 120 m, tau 8.0 s; limit 3.0 m/s'
    two = pf.build_specs(True, 7020, 3., 7019, entries, {}, same_yield={7020})
    assert [s.station for s in two] == [7020, 7019]
    assert pf.build_specs(False, None, 3., 7019, entries, {}, same_yield={7019, 7020})[0].station == 7019
    # the yield track's own follow limit: one entry too
    own = pf.build_specs(True, 7019, 3.8, 7019, entries, {}, same_yield={7019})
    assert len(own) == 1
    assert own[0].detail == 'ambulance 7019 ahead, following at 33 m; limit 3.8 m/s'


# --------------------------------------------------------------- pruning
def test_silent_superseded_tracks_are_pruned_after_coast_max_s(corridor):
    """BSM only, sigma 1 m, simultaneous rotations every 6 s: each old track is removed
    coast_max_s after it fell silent; between rotations only the two vehicles' tracks
    are left. Trigger timing as without pruning (handled by the prior test below)."""
    coord = coordinator(corridor)
    log = simulate(coord, 30., noisy_pair_feed(3, 6., False, sigma=1.))
    assert coord.pruned >= 8
    c = coord.input_config.coast_max_s
    for e in log:
        if e.t > 1. and (e.t % 6.) > c+.25:
            assert len(e.keys) == 2, (e.t, e.keys)
        assert len(e.keys) <= 4


def test_yield_track_is_not_pruned_before_its_handover(corridor):
    coord = coordinator(corridor)
    simulate(coord, 5., noisy_pair_feed(1, 1e9, False, sigma=.5))
    old = 19
    coord.successors[old] = {20}
    mono = coord.stations[old].last_receipt+1.
    coord._prune_superseded(mono, old)
    assert old in coord.stations
    coord._prune_superseded(mono, None)
    assert old not in coord.stations and coord.pruned == 1


def test_steady_track_count_with_srms(corridor):
    """BSM+SRM (stable SRM ids), sigma 2 m: each vehicle's SRM track and its current
    BSM track stay apart while the other vehicle is inside the gate (no merge while
    ambiguous), superseded BSM tracks are pruned: 4 tracks between rotations, at most
    6 during the coast_max_s after a rotation."""
    coord = coordinator(corridor)
    log = simulate(coord, 30., noisy_pair_feed(2, 8., True, sigma=2.))
    c = coord.input_config.coast_max_s
    assert max(len(e.keys) for e in log) <= 6
    assert all(len(e.keys) <= 4 for e in log if e.t > 1. and (e.t % 8.) > c+.25)


# ---------------------------------------------------------------- status
def test_status_groups_tracks_within_each_others_gate(corridor):
    coord = coordinator(corridor)
    log = simulate(coord, 10., noisy_pair_feed(1, 1e9, False, sigma=1.))
    tracks = coord.status(log[-1].t+.09)['tracks']
    assert len(tracks) == 1 and tracks[0]['cluster'] == 'ambiguous cluster (2 tracks)'
    assert tracks[0]['stations'] == [19, 20] and [t['station'] for t in tracks[0]['tracks']] == [19, 20]
    assert coord.status(log[-1].t+.09)['ambiguous_clusters'] == [[19, 20]]
    far = coordinator(corridor)
    log = simulate(far, 10., noisy_pair_feed(1, 1e9, False, sigma=1., lateral=40.))
    assert [t['station'] for t in far.status(log[-1].t+.09)['tracks']] == [19, 20]


# ----------------------------------------------------------- max_tracks
def test_max_tracks_warns_and_drops_the_oldest_silent_track_first(corridor):
    assert CoordinatorConfig().max_tracks == 16
    coord = EvCoordinator(CoordinatorConfig(max_tracks=3))
    coord.set_corridor(corridor)

    def send(sid, x, t):
        coord.ingest(ob(sid, 'bsm', t, 90., 15.), x, 0., t, t, True)
    send(1, -900., 0.)                      # oldest by creation, keeps sending
    send(2, -700., 0.)                      # falls silent
    for k in range(10):
        send(1, -900.+1.5*k, .1*k)
        send(3, -500.+1.5*k, .1*k)
    send(4, -300., 1.)
    assert set(coord.stations) == {1, 3, 4}
    assert any('max_tracks 3 reached: dropped track 2 (silent' in w for _, w in coord.warnings)
    coord.warnings.clear()
    send(1, -880., 1.05)
    send(3, -480., 1.05)
    send(5, -100., 1.1)                     # none silent: the least recently received goes
    assert 4 not in coord.stations and 5 in coord.stations
    assert any('dropped track 4 (no silent track' in w for _, w in coord.warnings)
    assert coord.status(2.)['dropped_at_max_tracks'] == 2


# ------------------------------------------------------------ the prior
def test_prior_is_the_velocity_until_own_samples_suffice():
    tr = EmergencyTracker(noise=4.)
    tr.set_prior(0., 15., 0., .5, 'track 19 (measured)')
    tr.update(.1, 1.5, 0.)
    tr.update(.2, 3., 0.)
    est = tr.estimate(.2)
    assert est.reliable and est.velocity_basis == 'prior' and (est.vx, est.vy) == (15., 0.)
    assert tr.diagnostics()['prior']['source'] == 'track 19 (measured)'


def test_prior_fusion_reduces_the_velocity_error_at_sigma_2():
    own, fused = [], []
    for seed in range(20):
        rnd = random.Random(seed)
        tr = EmergencyTracker(noise=4.)
        tr.set_prior(0., 15., 0., .5)
        for k in range(1, 16):
            t = .1*k
            tr.update(t, 15.*t+rnd.gauss(0., 2.), rnd.gauss(0., 2.))
        est = tr.estimate(1.5)
        assert est.velocity_basis == 'regression+prior'
        own.append(abs(math.hypot(est.own_vx, est.own_vy)-15.))
        fused.append(abs(est.speed-15.))
    assert sum(fused) < .5*sum(own)


def test_inconsistent_or_expired_prior_is_not_used():
    tr = EmergencyTracker()
    tr.set_prior(0., 5., 0., .5)
    for k in range(1, 16):
        tr.update(.1*k, 15.*.1*k, 0.)
    est = tr.estimate(1.5)
    assert est.velocity_basis == 'regression (prior inconsistent)' and est.speed == pytest.approx(15.)
    late = EmergencyTracker()
    late.set_prior(0., 15., 0., .5)
    for k in range(1, 16):
        late.update(PRIOR_MAX_AGE_S+.1*k, 10.*.1*k, 0.)
    est = late.estimate(PRIOR_MAX_AGE_S+1.5)
    assert est.prior_vx is None and est.velocity_basis == 'regression'


def test_new_track_inherits_the_nearest_predecessor(corridor):
    coord = coordinator(corridor)
    simulate(coord, 7., noisy_pair_feed(1, 6., False, sigma=.5))
    new = [st for st in coord.stations.values() if st.inherited]
    assert sorted(st.id for st in new) == [1019, 1020]
    for st in new:
        assert st.inherited['from'] % 1000 == st.id % 1000 and st.inherited['choice'] == 'nearest'
        assert st.inherited['speed_mps'] == pytest.approx(15.) and st.inherited['basis'] == 'measured'
        assert st.settle['inherited_from'] == st.inherited['from'] or not st.settle['settling']


def test_disagreeing_predecessors_give_the_higher_closing_speed(corridor):
    """Two vehicles 2 m apart reporting 15 and 20 m/s; a new id between them (nearer the
    15 m/s one) is ambiguous and inherits the 20 m/s one (closing on the ego ahead)."""
    coord = coordinator(corridor)

    def feed(t):
        x = -500.+15.*t
        out = [(19, 'bsm', x, 0., 90., 15., None), (20, 'bsm', x, 2., 90., 20., None)]
        if t >= 3.:
            out.append((77, 'bsm', x, .5, None, None, None))
        return out
    simulate(coord, 3.2, feed)
    st = coord.stations[77]
    assert st.inherited['from'] == 20 and st.inherited['choice'].startswith('higher closing speed')
    assert st.inputs.sources['bsm'].tracker.prior[1] == pytest.approx(20.)


def srm_pair_feed(seed, rotation, sigma=.3, lateral=3.):
    """SRM only (no measured speed; no BSM accuracy, so the fixed 1 m tracker
    tolerance), ids rotating together every ``rotation`` s."""
    rnd = random.Random(seed)

    def feed(t):
        x, k = -500.+15.*t, int(t//rotation)
        return [(19+1000*k, 'srm', x+rnd.gauss(0., sigma), rnd.gauss(0., sigma), None, None, None),
                (20+1000*k, 'srm', x+rnd.gauss(0., sigma), lateral+rnd.gauss(0., sigma), None, None, None)]
    return feed


@pytest.mark.parametrize('feed', [
    lambda s: noisy_pair_feed(s, 6., False, phase=.6), lambda s: noisy_pair_feed(s, 6., False, phase=1.2),
    lambda s: srm_pair_feed(s, 6.), lambda s: srm_pair_feed(s, 5.5)])
@pytest.mark.parametrize('seed', [1, 2, 3])
def test_the_prior_never_delays_a_trigger(corridor, monkeypatch, feed, seed):
    with_prior, _, _ = first_triggers(corridor, feed(seed))
    monkeypatch.setattr(EvCoordinator, '_inherit', lambda *a, **k: None)
    without, _, _ = first_triggers(corridor, feed(seed))
    assert set(with_prior) == set(without) == {19, 20}
    for lin in (19, 20):
        assert with_prior[lin] <= without[lin]+1e-9, (lin, with_prior[lin], without[lin])


@pytest.mark.parametrize('phase', [0., .6, 1.2])
@pytest.mark.parametrize('seed', [1, 2, 3, 4, 5])
def test_side_by_side_sigma_2_bsm_triggers_within_1_s_of_stable_ids(corridor, phase, seed):
    base, _, _ = first_triggers(corridor, noisy_pair_feed(seed, 1e9, False))
    got, _, _ = first_triggers(corridor, noisy_pair_feed(seed, 6., False, phase))
    for lin in (19, 20):
        assert abs(got[lin]-base[lin]) <= 1., (lin, got[lin], base[lin])
