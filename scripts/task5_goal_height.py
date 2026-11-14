"""Test-harness correlation of Mission Planner's native goal-height projection.

Matches generateFineCenterline(lanelet, 5.0) and project_goal_to_map from the
installed Autoware sources. It never modifies a planner path or trajectory.
"""
from functools import lru_cache
import math
import xml.etree.ElementTree as ET
import numpy as np


@lru_cache(maxsize=4)
def borders(filename):
    root=ET.parse(filename).getroot()
    nodes={}
    for n in root.findall('node'):
        tags={t.get('k'):t.get('v') for t in n.findall('tag')}
        nodes[n.get('id')]=[float(tags[k]) for k in ('local_x','local_y','ele')]
    ways={w.get('id'):np.asarray([nodes[n.get('ref')] for n in w.findall('nd')]) for w in root.findall('way')}
    lanes={}
    for r in root.findall('relation'):
        members={m.get('role'):m.get('ref') for m in r.findall('member') if m.get('type')=='way'}
        if 'left' in members and 'right' in members:
            lanes[int(r.get('id'))]=(ways[members['left']],ways[members['right']])
    return lanes


def projected_goal_height(filename,lane_id,pose):
    left,right=borders(str(filename))[int(lane_id)]
    def lengths(points):
        return np.r_[0.,np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))]
    l,r=lengths(left),lengths(right)
    count=max(math.ceil(max(l[-1],r[-1])/5.),1)
    def interpolate(points,distances):
        stations=np.linspace(0.,distances[-1],count+1)
        return np.column_stack([np.interp(stations,distances,points[:,k]) for k in range(3)])
    center=(interpolate(left,l)+interpolate(right,r))/2.
    p=np.asarray([pose['position'][k] for k in ('x','y','z')])
    delta=np.diff(center,axis=0)
    weight=np.clip(np.sum((p-center[:-1])*delta,axis=1)/np.sum(delta*delta,axis=1),0.,1.)
    projections=center[:-1]+weight[:,None]*delta
    closest=projections[np.argmin(np.linalg.norm(projections-p,axis=1))]
    return float(closest[2])
