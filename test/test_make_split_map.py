"""tools/make_split_map.py: the lane is split at the road shoulder so that the middle lane's right bound IS the
shoulder's left bound (the bound-id adjacency Autoware needs), the shoulder is extended, pieces share end nodes,
and every unsupported input is refused."""
import math
import os
import sys
import xml.etree.ElementTree as ET

import pytest

from test_vehicle_deployment_hardening import PACKAGE

sys.path.insert(0, os.path.join(PACKAGE, 'tools'))
import make_split_map as MSM  # noqa: E402

LAT0, LON0 = 35.0, -85.0
M_PER_DEG_LAT = 111320.


def _node(nid, x, y):
    lat = LAT0 + y/M_PER_DEG_LAT
    lon = LON0 + x/(M_PER_DEG_LAT*math.cos(math.radians(LAT0)))
    return (f'<node id="{nid}" lat="{lat:.11f}" lon="{lon:.11f}"><tag k="local_x" v="{x}"/>'
            f'<tag k="local_y" v="{y}"/><tag k="ele" v="1.0"/></node>')


def _way(wid, refs, typ='line_thin', sub='solid'):
    return (f'<way id="{wid}">' + ''.join(f'<nd ref="{r}"/>' for r in refs)
            + f'<tag k="type" v="{typ}"/><tag k="subtype" v="{sub}"/></way>')


def _osm(shoulder_start_on_bound=True, extra=''):
    """Straight lane x 0..100 (width 3, centerline y 0), shoulder x 20..40 drawn with its own left way: shared
    nodes at x 20 / 30, its own end node at x 40 on the lane edge (as on the parking-lot map); outer edge at
    y -4.9 (3.4 m)."""
    n = []
    for i, x in enumerate(range(0, 101, 10)):
        n += [_node(100+i, x, 1.5), _node(200+i, x, -1.5), _node(300+i, x, 0.)]
    n += [_node(400, 40, -1.5), _node(401, 20, -4.9), _node(402, 40, -4.9), _node(403, 20, -1.6)]
    start = '202' if shoulder_start_on_bound else '403'
    ways = [_way(10, [100+i for i in range(11)]), _way(11, [200+i for i in range(11)], sub='dashed'),
            _way(12, [300+i for i in range(11)]), _way(13, [start, 203, 400], sub='dashed'), _way(14, [401, 402])]
    rels = ['<relation id="1"><member type="way" role="left" ref="10"/><member type="way" role="right" ref="11"/>'
            '<member type="way" role="centerline" ref="12"/><tag k="type" v="lanelet"/><tag k="subtype" v="road"/>'
            '<tag k="speed_limit" v="30"/><tag k="one_way" v="yes"/></relation>',
            '<relation id="2"><member type="way" role="left" ref="13"/><member type="way" role="right" ref="14"/>'
            '<tag k="type" v="lanelet"/><tag k="subtype" v="road_shoulder"/><tag k="speed_limit" v="10"/>'
            '</relation>']
    return ('<?xml version="1.0" encoding="UTF-8"?><osm version="0.6">' + ''.join(n) + ''.join(ways)
            + ''.join(rels) + extra + '</osm>')


def _src(tmp_path, **kw):
    src = tmp_path / 'map'
    src.mkdir()
    (src / 'lanelet2_map.osm').write_text(_osm(**kw))
    (src / 'map_projector_info.yaml').write_text('projector_type: TransverseMercator\n')
    (src / 'pointcloud_map.pcd').write_text('pcd')
    return src


def _load(path):
    return MSM.OsmMap(ET.parse(path).getroot())


def test_split_links_the_shoulder_by_bound_id_and_extends_it(tmp_path):
    src = _src(tmp_path)
    before = (src / 'lanelet2_map.osm').read_bytes()
    r = MSM.make(str(src), str(tmp_path / 'out'), '1', '2', 55.)
    assert (src / 'lanelet2_map.osm').read_bytes() == before                    # source untouched
    m = _load(tmp_path / 'out' / 'lanelet2_map.osm')
    lane, mid, end = '1', r['mid'], r['end']
    assert int(mid) > 403 and int(end) > 403
    # the middle lane's right bound IS the shoulder's left bound (same way id)
    assert m.members(mid)['right'] == m.members('2')['left'] == '13' == r['shared']
    # shoulder left way: lane right-bound nodes from x 20 to 50, plus a new node at x 55; its own node 400 gone
    sl = m.refs('13')
    assert sl[:4] == ['202', '203', '204', '205'] and len(sl) == 5 and '400' not in m.nodes
    assert m.xy(sl[-1]) == pytest.approx((55., -1.5), abs=1e-3)
    assert m.tags(m.ways['13'])['subtype'] == 'dashed'
    # outer edge: drawn nodes kept, one node appended at x 55, same 3.4 m width
    outer = m.refs('14')
    assert outer[:2] == ['401', '402'] and m.xy(outer[2]) == pytest.approx((55., -4.9), abs=1e-3)
    # pieces share their end nodes (lanelet2 predecessor / successor) and copy the lane tags
    for a, b in ((lane, mid), (mid, end)):
        for role in ('left', 'right', 'centerline'):
            assert m.refs(m.members(a)[role])[-1] == m.refs(m.members(b)[role])[0], (a, b, role)
        assert m.tags(m.rels[b]) == m.tags(m.rels[lane])
    assert m.members(lane) == dict(left='10', right='11', centerline='12')          # ids kept
    assert m.refs('11')[-1] == '202'
    rows = {row['id']: row for row in r['summary']}
    assert rows[lane]['s1'] == pytest.approx(20.) and rows[mid]['s1'] == pytest.approx(55.)
    assert rows['2']['wmin'] == pytest.approx(3.4) and rows['2']['length'] == pytest.approx(35.)
    assert r['lane_after'] == pytest.approx(45.)
    # lat/lon of a new node follows the fit
    n = m.nodes[sl[-1]]
    assert float(n.get('lat')) == pytest.approx(LAT0 - 1.5/M_PER_DEG_LAT, abs=1e-9)
    text = (tmp_path / 'out' / 'MAP_SPLIT.txt').read_text()
    assert 'shared boundary: way 13' in text and 'source_sha256' in text
    assert os.path.islink(tmp_path / 'out' / 'pointcloud_map.pcd')
    assert (tmp_path / 'out' / 'map_projector_info.yaml').is_file()


def test_split_refusals(tmp_path):
    src = _src(tmp_path)
    with pytest.raises(ValueError):
        MSM.make(str(src), str(src / 'inside'), '1', '2', 55.)
    MSM.make(str(src), str(tmp_path / 'o'), '1', '2', 55.)
    with pytest.raises(FileExistsError):
        MSM.make(str(src), str(tmp_path / 'o'), '1', '2', 55.)
    MSM.make(str(src), str(tmp_path / 'o'), '1', '2', 50., force=True)
    with pytest.raises(MSM.MapError, match='leave'):                           # < 30 m of lane after
        MSM.make(str(src), str(tmp_path / 'o2'), '1', '2', 75.)
    with pytest.raises(MSM.MapError, match='width'):                           # drawn 3.4 m < 3.5 m
        MSM.make(str(src), str(tmp_path / 'o3'), '1', '2', 55., min_width=3.5)
    with pytest.raises(MSM.MapError, match='is not a road lanelet'):
        MSM.make(str(src), str(tmp_path / 'o4'), '2', '1', 55.)
    assert not (tmp_path / 'o2').exists() and not (tmp_path / 'o3').exists()
    assert MSM.main([str(tmp_path / 'missing'), str(tmp_path / 'x'), '--lane', '1', '--shoulder', '2',
                     '--shoulder-end-s', '55']) == 1


def test_split_refuses_a_shoulder_not_starting_on_the_bound(tmp_path):
    src = _src(tmp_path, shoulder_start_on_bound=False)
    with pytest.raises(MSM.MapError, match='must start on a node'):
        MSM.make(str(src), str(tmp_path / 'o'), '1', '2', 55.)


def test_split_refuses_a_way_shared_with_another_relation(tmp_path):
    other = ('<relation id="3"><member type="way" role="left" ref="11"/><member type="way" role="right" ref="14"/>'
             '<tag k="type" v="lanelet"/><tag k="subtype" v="road"/></relation>')
    src = _src(tmp_path, extra=other)
    with pytest.raises(MSM.MapError, match='used by'):
        MSM.make(str(src), str(tmp_path / 'o'), '1', '2', 55.)
