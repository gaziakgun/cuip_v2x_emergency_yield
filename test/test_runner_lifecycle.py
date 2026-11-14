"""Runner guards: no vehicle RPC or live DDS is used by these tests."""
from collections import Counter
import io
import itertools
import json
import time
from types import SimpleNamespace as NS

import carla
import pytest
from cuip_v2x_emergency_yield import integration_runner as module


@pytest.mark.parametrize('encounter_started', [False, True])
def test_cleanup_releases_only_after_this_runner_started_and_removed_encounter(tmp_path, encounter_started):
    calls=[]
    runner=NS(failures=[],initial_mode=None,auto=lambda:False,
        ambulance_spawned=False,encounter_started=encounter_started,processes=[],
        pump=lambda _:None,latest={'gate':NS(requested_sources=[module.SOURCE])},
        reset_stop=lambda:calls.append('reset'),limit_applied=False,checks={},
        args=NS(preflight_only=not encounter_started),scope='test',counts={},
        wall_start=time.monotonic(),output=tmp_path,stream=io.StringIO(),
        event=lambda *a,**kw:None)
    module.IntegrationRunner.cleanup(runner)
    assert calls == (['reset'] if encounter_started else [])


@pytest.mark.parametrize('preflight_only', [False, True])
def test_map_failure_precedes_route_speed_and_auto_commands(monkeypatch, preflight_only):
    checks=[];forbidden=[];frames=itertools.count(1)
    left=NS(lane_type=carla.LaneType.Driving,road_id=1,lane_id=-1,
            transform=carla.Transform(carla.Location(x=5,y=3.5)))
    wp=NS(get_left_lane=lambda:left,transform=carla.Transform())
    ego=NS(attributes={'role_name':'ego_vehicle'},type_id='vehicle.chrysler.pacifica',id=1,
           get_location=lambda:carla.Location())
    actors=NS(filter=lambda _:[ego])
    geometry=NS(lanes={1:{}},match=lambda *a:None,match_details=lambda *a:[])
    monkeypatch.setattr(module,'RoadGeometry',lambda _:geometry)
    def check(name, passed, **evidence):
        checks.append(name)
        if not passed:raise RuntimeError(name+' failed')
    runner=NS(args=NS(preflight_only=preflight_only,reset_stop=False),
        pump=lambda _:None,node_counts=lambda:Counter(),check=check,
        world=NS(get_snapshot=lambda:NS(frame=next(frames)),get_actors=lambda:actors),
        cmap=NS(name='MLKEdney/Maps/MLKEdney',get_waypoint=lambda _:wp),
        client=NS(get_server_version=lambda:'0.9.15'),
        latest={'active_map':NS(data='{}')},wait=lambda *a:None,
        prepare_route=lambda:forbidden.append('route'),
        apply_speed_limit=lambda:forbidden.append('speed'),
        ensure=lambda *a:forbidden.append('launch'),
        stop_owned_component=lambda *a:forbidden.append('stop_process'))
    with pytest.raises(RuntimeError,match='map_direction_consistency'):
        module.IntegrationRunner.run(runner)
    assert checks[-1]=='map_direction_consistency'
    assert forbidden==[]


@pytest.mark.parametrize('fresh,valid,state_speed,physical_speed,expected', [
    (False,True,0.,0.,False), (True,False,0.,0.,False),
    (True,True,0.,5.,False), (True,True,5.,0.,False),
    (True,True,0.,0.,True)])
def test_cleanup_requires_valid_fresh_and_physically_stopped_ambulance(
        fresh,valid,state_speed,physical_speed,expected):
    actor=NS(id=10,attributes={'role_name':'emergency_vehicle'},
             get_velocity=lambda:carla.Vector3D(x=physical_speed))
    runner=NS(fresh=lambda _:fresh,
        latest={'ambulance_state':NS(measurement_valid=valid,speed_mps=state_speed,actor_id=10)},
        world=NS(get_actors=lambda:NS(filter=lambda _:[actor])))
    assert module.IntegrationRunner.ambulance_stopped(runner) is expected


@pytest.mark.parametrize('autonomous,fresh,ros_speed,physical_speed,expected', [
    (True,True,1.94,1.94,True), (True,True,5.,0.,False),
    (True,True,0.,5.,False), (True,False,1.94,1.94,False),
    (False,True,1.94,1.94,False), (True,True,.1,.1,False)])
def test_real_autonomous_motion_in_slow_map_section(
        autonomous,fresh,ros_speed,physical_speed,expected):
    runner=NS(auto=lambda:autonomous,fresh=lambda _:fresh,ego_speed=lambda:ros_speed,
              samples=[{'ego_vehicle':{'speed_mps':physical_speed}}])
    assert module.IntegrationRunner.ego_moving(runner) is expected


@pytest.mark.parametrize('moving', [False, True])
def test_stop_request_records_initial_motion_and_never_replaces_it(moving):
    from std_msgs.msg import String
    events=[]
    runner=NS(latest={},receipts={},counts=Counter(),yield_statuses=[],
        stop_request_motion_evidence=None,ego_moving=lambda:moving,
        ego_speed=lambda:3. if moving else 0.,
        samples=[{'ego_vehicle':{'speed_mps':3. if moving else 0.}}],
        event=lambda kind,**data:events.append((kind,data)),last_status_key=None)
    msg=String(data=json.dumps(dict(state='STOPPING',reason='test',
        stop_service_request={'stop':True,'request_source':module.SOURCE})))
    module.IntegrationRunner.received(runner,'yield',msg)
    assert runner.stop_request_motion_evidence['ego_moving'] is moving
    before=runner.stop_request_motion_evidence.copy()
    runner.ego_moving=lambda:not moving
    module.IntegrationRunner.received(runner,'yield',msg)
    assert runner.stop_request_motion_evidence==before
    assert len([kind for kind,_ in events if kind=='yield_stop_motion_context'])==1


@pytest.mark.parametrize('moving,displacement,expected', [
    (True,.44,False), (True,1.,False), (True,1.1,True),
    (False,2.,False)])
def test_resume_waits_for_motion_and_actual_displacement(moving,displacement,expected):
    runner=NS(ego_moving=lambda:moving,stop_position=[0.,0.],
              samples=[{'ego_vehicle':{'xy':[displacement,0.]}}])
    assert module.IntegrationRunner.ego_resumed(runner) is expected
