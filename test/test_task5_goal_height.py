"""Regression against an actual native Goal Planner/Mission Planner refinement."""
import importlib.util
import json
from pathlib import Path


def test_matches_recorded_native_goal_height_projection():
    package=Path(__file__).resolve().parents[1]
    evidence=package/'validation/task5a_20261111/refinement_observation.json'
    spec=importlib.util.spec_from_file_location('task5_goal_height',package/'scripts/task5_goal_height.py')
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    data=json.loads(evidence.read_text())
    route=data['route'];modified=data['modified_goal']
    assert route['uuid']==modified['uuid']
    assert route['header']==modified['header']
    # The real Mission Planner changes Z; raw pose equality cannot correlate it.
    assert abs(route['goal_pose']['position']['z']-modified['pose']['position']['z'])>.009
    height=module.projected_goal_height(package.parents[1]/'maps/mlk_mdrb_refuge_3p5m_75m_test/lanelet2_map.osm',
                                      route['segments'][-1]['preferred_primitive']['id'],modified['pose'])
    assert abs(height-route['goal_pose']['position']['z'])<1e-6
