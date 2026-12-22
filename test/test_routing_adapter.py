"""Actual installed message schemas, mocked clients/futures; no ROS node or services."""
from types import SimpleNamespace as NS
import copy

import pytest
from builtin_interfaces.msg import Time
from autoware_adapi_v1_msgs.srv import SetRoute, SetRoutePoints
from cuip_v2x_emergency_yield.routing_adapter import RoutingAdapter, SERVICES, request_message


class Future:
    def __init__(self):self.callback=None;self.value=None;self.exception=None
    def add_done_callback(self,cb):self.callback=cb
    def result(self):
        if self.exception:raise self.exception
        return self.value
    def finish(self,success=True,message=''):
        self.value=NS(status=NS(success=success,message=message));self.callback(self)


class Client:
    def __init__(self):self.requests=[];self.available=True;self.future=Future()
    def service_is_ready(self):return self.available
    def call_async(self,req):self.requests.append(req);return self.future


class Node:
    def __init__(self):self.clients={};self.types={}
    def create_client(self,cls,name):
        self.types[name]=cls;self.clients[name]=Client();return self.clients[name]
    def get_clock(self):return NS(now=lambda:NS(to_msg=lambda:Time(sec=10)))


def data():
    p=dict(position=dict(x=10.,y=-4.,z=2.),orientation=dict(x=0.,y=0.,z=0.,w=1.))
    a=dict(id=8,primitive_type='lane');b=dict(id=9,primitive_type='lane')
    return dict(goal=p,allow_goal_modification=False,
                segments=[dict(preferred_primitive=a,primitives=[a,b])])


def test_installed_supported_api_and_lossless_message_conversion():
    n=Node();adapter=RoutingAdapter(n)
    assert n.types['/api/routing/change_route'] is SetRoute
    assert n.types['/api/routing/change_route_points'] is SetRoutePoints
    assert n.types['/api/routing/set_route'] is SetRoute
    req=request_message('return',data(),Time(sec=20))
    assert req.segments[0].preferred.id==8
    assert [p.id for p in req.segments[0].alternatives]==[9]
    assert req.goal.position.z==2. and not req.option.allow_goal_modification
    assert req.header.frame_id=='map' and req.header.stamp.sec==20
    assert request_message('pull_over',data(),Time()).waypoints==[]


@pytest.mark.parametrize('enabled,dry_run,authorized',[(False,False,True),(True,True,True),(True,False,False)])
def test_default_and_permission_gates_never_call_mock_service(enabled,dry_run,authorized):
    n=Node();a=RoutingAdapter(n,enabled=enabled,dry_run=dry_run)
    assert a.submit('one','pull_over',data(),0.,authorized=authorized).state=='suppressed'
    assert not any(c.requests for c in n.clients.values())
    assert a.last_intent['request']==data()


def test_idempotent_serialization_and_definitive_rejection():
    n=Node();a=RoutingAdapter(n,enabled=True,dry_run=False)
    r=a.submit('one','pull_over',data(),0.,authorized=True)
    assert r.state=='pending'
    for i in range(5):assert a.submit('one','pull_over',data(),i,authorized=True) is r
    assert a.submit('two','return',data(),1.,authorized=True) is None
    client=a.clients['pull_over'];assert len(client.requests)==1
    client.future.finish(False,'fixture rejection')
    assert r.state=='rejected' and a.future is None
    assert a.submit('one','pull_over',data(),2.,authorized=True) is r
    assert len(client.requests)==1


def test_unknown_outcome_never_retries_or_allows_another_route():
    n=Node();a=RoutingAdapter(n,enabled=True,dry_run=False,timeout_s=1.)
    first=a.submit('one','pull_over',data(),0.,authorized=True)
    a.poll(2.)
    assert first.state=='unknown' and a.future is not None
    assert a.submit('two','return',data(),2.,authorized=True) is None
    a.clients['pull_over'].future.finish(True)  # late success does not authorize motion
    assert first.state=='unknown' and a.future is None
    assert a.submit('two','return',data(),3.,authorized=True) is None


def test_pending_stop_prevents_route_and_requests_are_immutable():
    n=Node();a=RoutingAdapter(n,enabled=True,dry_run=True)
    assert a.submit('one','pull_over',data(),0.,authorized=True,stop_pending=True) is None
    request=data();a.submit('one','pull_over',request,0.,authorized=True)
    request['goal']['position']['x']=999.
    assert a.last_intent['request']['goal']['position']['x']==10.


def test_clear_and_engage_requests_are_empty_service_requests():
    from autoware_adapi_v1_msgs.srv import ClearRoute, ChangeOperationMode
    from builtin_interfaces.msg import Time
    from cuip_v2x_emergency_yield.routing_adapter import request_message, SERVICES
    assert SERVICES['clear'][0]=='/api/routing/clear_route'
    assert SERVICES['engage'][0]=='/api/operation_mode/change_to_autonomous'
    assert isinstance(request_message('clear',{},Time()),ClearRoute.Request)
    assert isinstance(request_message('engage',{},Time()),ChangeOperationMode.Request)
