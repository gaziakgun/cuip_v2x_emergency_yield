"""Simulator rear response policy: measured classes and native safety stay intact."""
from copy import deepcopy
from types import SimpleNamespace as NS
import math

import pytest

from cuip_v2x_emergency_yield.ev_coordinator import EvCoordinator
from cuip_v2x_emergency_yield.ev_input import EmergencyVehicleObservation, quality_flags
from cuip_v2x_emergency_yield.ev_node import EvNodeMixin, ev_defaults
from cuip_v2x_emergency_yield.ev_classifier import Facts, ClassifierConfig
from cuip_v2x_emergency_yield.ev_pullover import classifier_motion, select, PULL_OVER, IN_LANE
from cuip_v2x_emergency_yield.native_bridge import approach_side
from cuip_v2x_emergency_yield.pullover_node import PulloverNodeMixin
from cuip_v2x_emergency_yield.response_arbiter import (
    Entry, TriggerConfig, arbitrate, rear_yield_candidate, yield_trigger,
)
from cuip_v2x_emergency_yield.route_geometry import RouteCorridor
from cuip_v2x_emergency_yield.yield_decision import Observation, YieldDecision
from test_ev_classifier import road_graph
from test_ev_pullover import config, shoulder


def run_track(speed, enabled=True, gap=250., ego=10.):
    coordinator=EvCoordinator(trigger_config=TriggerConfig(trigger_mode='time', trigger_time_s=15.))
    coordinator.rear_yield_enabled=enabled
    coordinator.set_corridor(RouteCorridor(road_graph(), [2,3], lookback_m=1500.,lookahead_m=1500.))
    for index in range(45):
        elapsed=index*.1
        utc,mono=1000.+elapsed,10.+elapsed
        obs=EmergencyVehicleObservation(19,'bsm',35.,-85.,utc,source_timestamp=utc,
            heading_deg=90.,speed_mps=speed,msg_count=index%128,
            lightbar_active=True,siren_active=True,response_type='emergency',
            quality=quality_flags(heading=True,speed=True,time=True))
        assert coordinator.ingest(obs,200.-gap+speed*elapsed,0.,utc,mono,True)[0]
        coordinator.step(utc,mono,(200.+ego*elapsed,0.),ego)
    return coordinator,coordinator.entries[0]


@pytest.mark.parametrize('speed,expected_class,closing', [
    (15.,'BEHIND_APPROACHING',5.), (10.,'BEHIND_NOT_CLOSING',0.),
    (9.5,'BEHIND_NOT_CLOSING',-.5),
])
def test_faster_equal_and_slower_request_yield_without_reclassifying_motion(speed, expected_class, closing):
    coordinator,entry=run_track(speed)
    assert entry.cls==expected_class
    assert entry.facts.v_along-entry.facts.ego_speed==pytest.approx(closing)
    assert entry.rear_yield_request and entry.response=='YIELD'
    assert entry.tau==pytest.approx(-entry.facts.s_rel/speed)
    assert coordinator.decision.focus==entry.station
    before=deepcopy(vars(entry.facts))
    motion=classifier_motion(entry)
    assert motion['closing_speed_mps']==pytest.approx(closing)
    assert motion['converging'] is (closing>0.)
    assert approach_side(motion)==('behind' if closing>0. else None)
    assert vars(entry.facts)==before


@pytest.mark.parametrize('speed', [10.,9.5])
def test_default_policy_does_not_add_equal_or_slower_rear_yield(speed):
    _,entry=run_track(speed,enabled=False)
    assert not entry.rear_yield_request and not entry.trigger
    assert entry.cls=='BEHIND_NOT_CLOSING' and entry.response!='YIELD'
    assert ev_defaults()['simulator.rear_yield.enabled'] is False


@pytest.mark.parametrize('speed,gap', [(0.,250.),(10.,-250.),(15.,-250.)])
def test_stationary_and_already_passed_vehicles_do_not_enter_new_policy(speed,gap):
    _,entry=run_track(speed,gap=gap)
    assert not entry.rear_yield_request
    if speed==0.:
        assert not entry.trigger and entry.cls=='BEHIND_NOT_CLOSING'
    else:
        assert entry.cls=='AHEAD_MOVING'


@pytest.mark.parametrize('changes', [dict(valid=False),dict(reliable=False),dict(speed=0.),
    dict(v_along=-10.),dict(heading_rel=math.pi),dict(s_rel=0.),dict(s_rel=100.),
    dict(heading_rel=None),dict(speed=float('nan'))])
def test_policy_never_bypasses_valid_motion_geometry(changes):
    facts=Facts(valid=True,reliable=True,s_rel=-200.,distance=200.,speed=10.,v_along=10.,
                ego_speed=10.,heading_rel=0.)
    for key,value in changes.items(): setattr(facts,key,value)
    assert not rear_yield_candidate('BEHIND_NOT_CLOSING',facts,ClassifierConfig())


def select_mode(entry,candidates,**extra):
    host=NS(ev_pullover=True,policy=NS(active=False),
        native=NS(policy=NS(state='NORMAL',active=False,candidate=None)),
        p={'max_trigger_distance_m':1500.},pullover_config=config(trigger_time_s=75.),
        pullover_mode=None,native_trigger=None,shoulder_result={'ranked_candidates':candidates},
        native_busy=lambda:False,ev_available=lambda:True,pullover_entry=lambda:entry,
        pullover_scenes=lambda now:[],shoulder_polygons=lambda:{},**extra)
    observation=NS(ego_speed=entry.facts.ego_speed,trigger=False)
    PulloverNodeMixin.pullover_select(host,100.,observation)
    return host,observation


def test_feasible_pull_over_is_considered_before_in_lane_stop():
    _,entry=run_track(15.)
    host,observation=select_mode(entry,[shoulder(required=4.)])
    assert host.pullover_mode.mode==PULL_OVER and host.native_trigger
    assert observation.trigger is False


@pytest.mark.parametrize('speed', [15.,10.,9.5])
@pytest.mark.parametrize('candidates', [[],[shoulder(required=100.)],
                                      [shoulder(required=float('nan'))]])
def test_no_shoulder_or_rejected_timing_requests_normal_in_lane_policy(speed,candidates):
    _,entry=run_track(speed)
    host,observation=select_mode(entry,candidates)
    assert host.pullover_mode.mode==IN_LANE and not host.native_trigger
    assert observation.trigger is True
    assert entry.facts.v_along-entry.facts.ego_speed==pytest.approx(speed-10.)


def test_native_preflight_fallback_is_kept_for_the_encounter():
    _,entry=run_track(10.)
    assert approach_side(classifier_motion(entry)) is None
    host,observation=select_mode(entry,[shoulder(required=4.)],
        pullover_fallback_station=entry.station,pullover_fallback_reason='native preflight rejected')
    assert host.pullover_mode.mode==IN_LANE and observation.trigger
    assert host.pullover_mode.reason=='native preflight rejected'


@pytest.mark.parametrize('attested', [False,True])
def test_runtime_simulator_attestation_gates_coordinator_policy(attested):
    class StopAfterGate(Exception): pass
    def stop(*args): raise StopAfterGate()
    host=NS(p={'simulator.rear_yield.enabled':True},ev=NS(step=stop),
        rebuild_corridor=lambda:None,simulation_attested=lambda:attested,
        ego=None,yield_active_any=lambda:False,retrigger=NS(active=False),yield_station=None)
    with pytest.raises(StopAfterGate): EvNodeMixin.ev_update(host,100.)
    assert host.ev.rear_yield_enabled is attested


def test_config_requires_the_existing_native_preflight_pipeline():
    host=NS(p={'pullover.enabled':False,'simulator.rear_yield.enabled':True},ev_enabled=True)
    with pytest.raises(ValueError,match='requires classifier pull-over mode'):
        PulloverNodeMixin.setup_pullover(host)


def test_passage_and_resume_remain_required_for_rear_yield():
    _,entry=run_track(10.)
    config=TriggerConfig()
    decision=arbitrate([entry],True,19,config)
    assert not decision.clear  # rear position is not passage even outside release radius
    entry.facts.s_rel,entry.cls,entry.rear_yield_request=200.,'AHEAD_MOVING',False
    entry.trigger=False
    assert arbitrate([entry],True,19,config).clear
    policy=YieldDecision()
    observation=Observation(valid=True,autonomous=True,route_ready=True,distance=250.,
                            trigger=True,clear=False,ego_speed=0.)
    policy.step(0.,observation)
    assert policy.step(.6,observation)=='request_stop'
    observation.hold_observed=observation.stop_accepted=True
    policy.step(1.,observation)
    policy.step(2.1,observation)
    assert policy.state=='WAITING_FOR_AMBULANCE'
    observation.trigger,observation.clear=False,True
    observation.sample_time=3.
    policy.step(3.,observation)
    observation.sample_time=6.
    assert policy.step(6.,observation)!='release_stop'  # no resume readiness/confirmation
    observation.resume_ready=True
    assert policy.step(7.,observation)=='release_stop'


def test_class_hysteresis_cannot_falsify_convergence():
    facts=Facts(valid=True,reliable=True,s_rel=-200.,distance=200.,speed=9.5,v_along=9.5,ego_speed=10.)
    motion=classifier_motion(Entry(19,'BEHIND_APPROACHING',facts))
    assert motion['closing_speed_mps']==-.5 and not motion['converging']
