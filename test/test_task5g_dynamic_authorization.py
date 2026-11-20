"""Offline dynamic screening alone never grants request-scoped execution authority."""
import copy

import pytest

from cuip_v2x_emergency_yield.native_bridge import DEFAULTS
from cuip_v2x_emergency_yield.native_pull_over import NativeInput, Intent
from test_native_node import boundary as _boundary, prepare_route_observer
from test_generic_shoulders import preflight_node, scenario, screen
from test_native_pull_over import pose
from cuip_v2x_emergency_yield.shoulder_search import ShoulderSearch

boundary = _boundary


@pytest.mark.parametrize('road,shoulder',[(73,821),(5129,73011),(-7,423)])
def test_new_shoulders_need_no_record_or_allowlist_in_dry_run(boundary,monkeypatch,road,shoulder):
    node=preflight_node(boundary,monkeypatch)
    source,route=scenario(road,shoulder)
    node.shoulder_search=ShoulderSearch(source)
    node.shoulder_result=screen(source,route)
    chosen=node.native.preflight_candidates(1.,{},pose())
    assert chosen['lanelet_id']==shoulder
    assert 'native_pull_over.validation_record' not in DEFAULTS
    node.native.observation=NativeInput(candidate=chosen,blocker=node.native.blocker)
    status=node.native.status()
    assert status['candidate_preflight_ready']
    assert not status['candidate_verified'] and not status['execution_authorized']
    assert not status['planning_available']
    # Preflight is not a request scope: nothing has bound it to an encounter.
    assert status['request_scope']['verified'] is False
    assert status['request_scope']['reasons'] and status['request_scope']['binding'] is None
    assert not any(c.requests for c in boundary.clients.values())


@pytest.mark.parametrize('fault',['no_shoulders','unsafe_footprint','unknown_crossing','missing_height','unsafe_plan'])
def test_absent_or_unsafe_dynamic_shoulders_retain_fallback(boundary,monkeypatch,fault):
    node=preflight_node(boundary,monkeypatch)
    if fault=='no_shoulders':
        source,route=scenario();source['shoulders']={};source['shoulder_count']=0
        for lane in source['lanes'].values():lane['right_shoulders']=[]
        node.shoulder_search=ShoulderSearch(source)
        node.shoulder_result=screen(source,route)
        assert not node.shoulder_search.shoulders and not node.shoulder_result['candidates']
    elif fault=='unsafe_plan':monkeypatch.setattr(node.native,'current_plan_safe',lambda *a:False)
    elif fault=='unknown_crossing':
        for lane in node.shoulder_search.geometry.lanes.values():lane['right_shoulder_permissions']={}
    else:
        for shoulder in node.shoulder_search.shoulders.values():
            if fault=='missing_height':shoulder.pop('center3d')
            else:shoulder['polygon']=[[0,20],[10,20],[10,21],[0,21]]
    assert node.native.preflight_candidates(1.,{},pose()) is None
    f=node.native.policy
    for now in (0.,.6,1.1):
        intent=f.step(now,NativeInput(fresh=True,autonomous=True,route_state='SET',
            distance=140.,sample_time=now,context_valid=True,planner_ready=True,reroute_ready=True))
    assert f.state=='FALLBACK_STOP' and intent.kind=='request_stop'
    assert not f.route_attempted and f.mission is None
    assert not any(c.requests for c in boundary.clients.values())


def test_even_enabled_real_route_writer_cannot_bypass_request_authorization(boundary,monkeypatch):
    node=preflight_node(boundary,monkeypatch)
    node.p.update({'execute_actions':True,'native_pull_over.dry_run':False,
                   'native_pull_over.route_actions_enabled':True})
    node.native.router.enabled=True;node.native.router.dry_run=False
    chosen=node.native.preflight_candidates(1.,{},pose())
    assert chosen
    f=node.native.policy;f.candidate=copy.deepcopy(chosen)
    # Force an intent and candidate verification to exercise the final RPC gate.
    monkeypatch.setattr(node.native,'make_input',lambda *a:NativeInput(context_valid=True,candidate_verified=True))
    monkeypatch.setattr(f,'step',lambda *a:Intent('pull_over','test:pull_over'))
    node.native.tick(1.,None,authorized=True)
    assert not node.native.request_scope_verified()
    assert node.native.router.outcome.state=='suppressed'
    assert not any(c.requests for c in boundary.clients.values())


def test_runtime_input_never_promotes_preflight_candidate_to_authorized(boundary,monkeypatch):
    from builtin_interfaces.msg import Time
    from tier4_planning_msgs.msg import RerouteAvailability
    from cuip_v2x_emergency_yield.emergency_yield_node import EmergencyYieldNode
    boundary.overrides['native_pull_over.enabled']=True
    node=EmergencyYieldNode();original,base=prepare_route_observer(node,boundary)
    f=node.native.policy;chosen=copy.deepcopy(f.candidate)
    f.mission=None;f.route_attempted=False;f.candidate=None;f.state='NORMAL'
    monkeypatch.setattr(node.native,'preflight_candidates',lambda *a:chosen)
    node.native.on_ready(RerouteAvailability(stamp=Time(sec=1),availability=True))
    o=node.native.make_input(1.,base)
    assert o.context_valid and o.planner_ready and o.reroute_ready
    assert o.candidate==chosen and not o.candidate_verified
    assert 'native_pull_over.validation_record' not in node.p
    # No encounter is under evaluation; approach direction is not required.
    assert o.blocker.startswith('request_scope_unverified: ')
    assert 'no_encounter_under_evaluation' in node.native.scope_reasons
    assert 'approach_direction_not_established' not in node.native.scope_reasons
    f.step(0.,o);o.sample_time+=.6
    f.step(.6,o)
    assert f.state=='EVALUATING'          # waits for a cycle with complete evidence
    o.sample_time+=.5
    f.step(1.1,o)
    assert f.state=='FALLBACK_STOP' and not f.route_attempted
    assert f.reason==o.blocker
    assert not any(c.requests for c in boundary.clients.values())
