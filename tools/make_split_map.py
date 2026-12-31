#!/usr/bin/env python3
"""Copy a lanelet2 map folder with a road lane split at a road shoulder, so that Autoware links the shoulder.

  make_split_map.py SOURCE_DIR OUT_DIR --lane 2013350 --shoulder 2013364 --shoulder-end-s 52

Why (planning simulator, 2026-12-29): Autoware links a road_shoulder to a lane only when the lane's RIGHT bound
IS the shoulder's LEFT bound (the same way id: route_handler getRightRoadShoulder, the drivable-area expansion,
Start Planner's pull-out lanes, and our shoulder search). A shoulder drawn next to a lane with its own boundary
way, even one lying exactly on the lane edge, is ignored: Goal Planner never pulls in and a vehicle on the
shoulder cannot leave it. A lane longer than the shoulder cannot share its whole right bound with it, so the
lane is split into three lanelets at the shoulder's start and end.

What it does (it refuses any input it does not recognise; nothing in SOURCE_DIR is modified):
  * the shoulder's left way must start on a node of the lane's right bound (the drawn start of the shoulder);
  * the shoulder is extended or shortened to end at lane station --shoulder-end-s (m along the lane's
    centerline): its left way becomes the lane's right-bound nodes from the shoulder start to that station (a
    node is added there unless a bound node lies within 5 cm), keeping its id and tags, which must be a dashed
    line; its right (outer) way keeps its drawn nodes and gets one node appended at the same station, at the
    outer width of its last drawn node (at least --min-width). Only an extension is supported. Old shoulder-left nodes no longer used anywhere are dropped;
  * the lane is split at the shoulder start and end: the first piece keeps the lane's id and its (shortened)
    left / right / centerline ways; the middle piece's right bound IS the shoulder's left way; the last piece
    gets new ways. Pieces share their end nodes, so lanelet2 links them as predecessor / successor. New ways
    copy the tags of the way they come from; new lanelets copy the lane's tags. New ids start above the
    largest id in the file;
  * latitude / longitude of new or moved nodes come from an affine fit of local_x / local_y to lat / lon over
    the lane and shoulder nodes (refused if the fit's residual exceeds 1 cm); local_x / local_y / ele are set
    too;
  * checks: shoulder width >= --min-width over its length, >= --min-lane-after m of lane after the shoulder,
    no other relation uses the changed ways;
  * writes OUT_DIR/lanelet2_map.osm, copies the other regular non-.osm files, symlinks point clouds, and writes
    OUT_DIR/MAP_SPLIT.txt (source / output sha256, the changes, per-lanelet length / width / station range).
Speed limits are not changed: run make_speed_limited_map.py on OUT_DIR afterwards.
"""
import argparse
import hashlib
import math
import os
import shutil
import sys
import xml.etree.ElementTree as ET

POINT_CLOUD_DIR = 'pointcloud_map'
SNAP_M = 0.05             # an existing node this close to a split point is used instead of a new node
FIT_TOLERANCE_M = 0.01    # max residual of the local_xy -> lat/lon affine fit


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


class MapError(ValueError):
    pass


class OsmMap:
    def __init__(self, root):
        self.root = root
        self.nodes = {n.get('id'): n for n in root.findall('node')}
        self.ways = {w.get('id'): w for w in root.findall('way')}
        self.rels = {r.get('id'): r for r in root.findall('relation')}
        self.next_id = max(int(i) for i in list(self.nodes) + list(self.ways) + list(self.rels)) + 1
        self.log = []

    def new_id(self):
        self.next_id += 1
        return str(self.next_id - 1)

    @staticmethod
    def tags(e):
        return {t.get('k'): t.get('v') for t in e.findall('tag')}

    def xy(self, nid):
        t = self.tags(self.nodes[nid])
        try:
            return float(t['local_x']), float(t['local_y'])
        except KeyError:
            raise MapError(f'node {nid} has no local_x / local_y') from None

    def refs(self, wid):
        return [nd.get('ref') for nd in self.ways[wid].findall('nd')]

    def pts(self, wid):
        return [self.xy(i) for i in self.refs(wid)]

    def members(self, rid):
        return {m.get('role'): m.get('ref') for m in self.rels[rid].findall('member')}

    def users(self, wid):
        return sorted({r.get('id') for r in self.root.findall('relation') for m in r.findall('member')
                       if m.get('type') == 'way' and m.get('ref') == wid})

    def set_refs(self, wid, ids):
        w = self.ways[wid]
        for nd in w.findall('nd'):
            w.remove(nd)
        tags = w.findall('tag')
        for t in tags:
            w.remove(t)
        for i in ids:
            ET.SubElement(w, 'nd', ref=i)
        for t in tags:
            w.append(t)

    def add_way(self, ids, like):
        wid = self.new_id()
        w = ET.SubElement(self.root, 'way', id=wid)
        for i in ids:
            ET.SubElement(w, 'nd', ref=i)
        for k, v in self.tags(self.ways[like]).items():
            ET.SubElement(w, 'tag', k=k, v=v)
        self.ways[wid] = w
        return wid


# ------------------------------------------------------------------ geometry
def polyline_length(p):
    return sum(math.dist(a, b) for a, b in zip(p, p[1:]))


def project(p, q):
    """(station, distance, segment index, t) of the closest point of polyline p to point q."""
    best, acc = None, 0.
    for k, (a, b) in enumerate(zip(p, p[1:])):
        dx, dy = b[0]-a[0], b[1]-a[1]
        L2 = dx*dx+dy*dy
        t = 0. if L2 == 0 else max(0., min(1., ((q[0]-a[0])*dx+(q[1]-a[1])*dy)/L2))
        d = math.hypot(a[0]+t*dx-q[0], a[1]+t*dy-q[1])
        if best is None or d < best[1] - 1e-12:
            best = (acc+t*math.sqrt(L2), d, k, t)
        acc += math.sqrt(L2)
    return best


def point_at(p, s):
    acc = 0.
    for a, b in zip(p, p[1:]):
        L = math.dist(a, b)
        if acc + L >= s or b is p[-1]:
            t = 0. if L == 0 else (s-acc)/L
            return (a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1])), (b[0]-a[0])/L, (b[1]-a[1])/L
        acc += L


def widths(left, right, step=0.5, trim=0.5):
    """Distances from points of polyline ``left`` (every ``step`` m, ``trim`` m in from each end) to ``right``."""
    L = polyline_length(left)
    out, s = [], trim
    while s <= L - trim + 1e-9:
        out.append(project(right, point_at(left, s)[0])[1])
        s += step
    return out


def affine_fit(samples):
    """Least-squares lat = a0 + a1 x + a2 y and lon = b0 + b1 x + b2 y over [(x, y, lat, lon)]."""
    n = len(samples)
    if n < 3:
        raise MapError('too few nodes for the lat/lon fit')
    sx = sum(s[0] for s in samples)/n
    sy = sum(s[1] for s in samples)/n
    sxx = sum((s[0]-sx)**2 for s in samples)
    syy = sum((s[1]-sy)**2 for s in samples)
    sxy = sum((s[0]-sx)*(s[1]-sy) for s in samples)
    det = sxx*syy - sxy*sxy
    if abs(det) < 1e-9:
        raise MapError('degenerate node layout for the lat/lon fit')

    def solve(col):
        m = sum(s[col] for s in samples)/n
        cx = sum((s[0]-sx)*(s[col]-m) for s in samples)
        cy = sum((s[1]-sy)*(s[col]-m) for s in samples)
        a1 = (cx*syy - cy*sxy)/det
        a2 = (cy*sxx - cx*sxy)/det
        return lambda x, y: m + a1*(x-sx) + a2*(y-sy)

    return solve(2), solve(3)


# ------------------------------------------------------------------ the split
def split(m, lane, shoulder, end_s, min_width=3.3, min_lane_after=30.):
    for rid, kind in ((lane, 'road'), (shoulder, 'road_shoulder')):
        if rid not in m.rels or m.tags(m.rels[rid]).get('type') != 'lanelet':
            raise MapError(f'{rid} is not a lanelet')
        if m.tags(m.rels[rid]).get('subtype') != kind:
            raise MapError(f'{rid} is not a {kind} lanelet')
    lm, sm = m.members(lane), m.members(shoulder)
    if set(lm) - {'left', 'right', 'centerline'} or not {'left', 'right'} <= set(lm):
        raise MapError(f'lane {lane}: only left / right / centerline members are supported, got {sorted(lm)}')
    if set(sm) != {'left', 'right'}:
        raise MapError(f'shoulder {shoulder}: only left / right members are supported, got {sorted(sm)}')
    LW, RW, CW, SL, SR = lm['left'], lm['right'], lm.get('centerline'), sm['left'], sm['right']
    if SL == RW:
        raise MapError('the shoulder already shares the lane right bound')
    for wid, owner in ((LW, lane), (RW, lane), (CW, lane), (SL, shoulder), (SR, shoulder)):
        if wid is not None and m.users(wid) != [owner]:
            raise MapError(f'way {wid} is used by {m.users(wid)}, expected only {owner}')
    sl_tags = m.tags(m.ways[SL])
    if sl_tags.get('subtype') != 'dashed':
        raise MapError(f'shoulder left way {SL} must be a dashed line, got {sl_tags}')
    ref_w = CW or RW
    ref = m.pts(ref_w)
    lane_len = polyline_length(ref)
    station = lambda nid: project(ref, m.xy(nid))[0]           # noqa: E731
    right = m.refs(RW)
    s0 = m.refs(SL)[0]
    if s0 not in right:
        raise MapError(f'shoulder left way {SL} must start on a node of the lane right bound {RW}')
    i0 = right.index(s0)
    start_s = station(s0)
    if not start_s < end_s <= lane_len - min_lane_after:
        raise MapError(f'shoulder end station {end_s} must be after the start {start_s:.2f} and leave '
                       f'{min_lane_after} m of the {lane_len:.2f} m lane')
    fit_ids = set(m.refs(LW)) | set(right) | set(m.refs(SL)) | set(m.refs(SR))
    lat_of, lon_of = affine_fit([m.xy(i) + (float(m.nodes[i].get('lat')), float(m.nodes[i].get('lon')))
                                 for i in fit_ids])
    worst = 0.
    for i in fit_ids:   # residual in metres (1 deg lat ~ 111 km; lon scaled by cos(lat))
        x, y = m.xy(i)
        lat = float(m.nodes[i].get('lat'))
        dlat = (lat_of(x, y)-lat)*111320.
        dlon = (lon_of(x, y)-float(m.nodes[i].get('lon')))*111320.*math.cos(math.radians(lat))
        worst = max(worst, math.hypot(dlat, dlon))
    if worst > FIT_TOLERANCE_M:
        raise MapError(f'lat/lon affine fit residual {worst:.4f} m > {FIT_TOLERANCE_M} m')

    def ele_near(x, y):
        nid = min((i for i in fit_ids if 'local_x' in m.tags(m.nodes[i])), key=lambda i: math.dist(m.xy(i), (x, y)))
        return m.tags(m.nodes[nid]).get('ele', '0')

    def place(nid, x, y):
        n = m.nodes.get(nid)
        if n is None:
            n = ET.SubElement(m.root, 'node', id=nid)
            m.nodes[nid] = n
        n.set('lat', '%.11f' % lat_of(x, y))
        n.set('lon', '%.11f' % lon_of(x, y))
        old = m.tags(n)
        values = dict(old, local_x='%.4f' % x, local_y='%.4f' % y)
        if 'ele' not in values:
            values['ele'] = ele_near(x, y)
        for t in n.findall('tag'):
            n.remove(t)
        for k, v in values.items():
            ET.SubElement(n, 'tag', k=k, v=v)
        return nid

    def cut(wid, s):
        """Index after which way wid is cut at lane station s, and the node there (existing or new)."""
        ids = m.refs(wid)
        st = [station(i) for i in ids]
        for k, si in enumerate(st):
            if abs(si - s) <= SNAP_M:
                return k, ids[k], False
        for k in range(len(ids)-1):
            if st[k] < s < st[k+1]:
                (ax, ay), (bx, by) = m.xy(ids[k]), m.xy(ids[k+1])
                t = (s-st[k])/(st[k+1]-st[k])
                return k, place(m.new_id(), ax+t*(bx-ax), ay+t*(by-ay)), True
        raise MapError(f'way {wid} does not reach lane station {s:.2f}')

    # 1. shoulder left = lane right-bound nodes from the shoulder start to end_s (shared way, id SL kept)
    old_sl = m.refs(SL)
    ke, e_node, e_new = cut(RW, end_s)
    if ke < i0:
        raise MapError('shoulder end before its start')
    shared = right[i0:ke+1] + ([e_node] if e_new else [])
    m.set_refs(SL, shared)
    m.log.append(f'way {SL} (shoulder left, now also the middle lane right bound): {len(old_sl)} -> '
                 f'{len(shared)} nodes, lane right-bound nodes {shared[0]}..{shared[-1]}'
                 + (f' (new node {e_node} at s {end_s:g})' if e_new else ''))
    # 2. shoulder outer way: extended to end_s at the outer width of its last drawn node
    sr = m.refs(SR)
    rpts = m.pts(RW)
    old_end = m.xy(sr[-1])
    w_end = project(rpts, old_end)[1]
    w = max(w_end, min_width)
    (px, py), ux, uy = point_at(ref, end_s)
    pe = project(rpts, (px, py))
    (bx, by), bux, buy = point_at(rpts, pe[0])
    side = (old_end[0]-bx)*(-buy) + (old_end[1]-by)*bux        # > 0: outer edge to the right of the bound
    nx, ny = (-buy, bux) if side > 0 else (buy, -bux)
    end_xy = (bx + w*nx, by + w*ny)
    if station(sr[-1]) < end_s - SNAP_M:
        new_end = place(m.new_id(), *end_xy)        # the drawn outer edge stays; one segment is appended
        m.set_refs(SR, sr + [new_end])
        m.log.append(f'way {SR} (shoulder outer edge): node {new_end} appended at s {end_s:g}, outer width '
                     f'{w:.2f} m (drawn nodes unchanged)')
    else:
        raise MapError(f'shoulder outer way {SR} already reaches s {end_s}: shortening is not supported')
    # 3. split the lane into three pieces sharing end nodes
    left = m.refs(LW)
    ka, A, _ = cut(LW, start_s)
    kb, B, _ = cut(LW, end_s)
    L1, L2, L3 = left[:ka+1] + [A], [A] + left[ka+1:kb+1] + [B], [B] + left[kb+1:]
    L1, L2, L3 = (list(dict.fromkeys(x)) for x in (L1, L2, L3))       # a snapped node appears once
    R1, R3 = right[:i0+1], [e_node] + right[ke+1:]
    R3 = list(dict.fromkeys(R3))
    pieces = [(L1, R1), (L2, None), (L3, R3)]
    if CW:
        cent = m.refs(CW)
        kca, CA, _ = cut(CW, start_s)
        kcb, CB, _ = cut(CW, end_s)
        C = [cent[:kca+1] + [CA], [CA] + cent[kca+1:kcb+1] + [CB], [CB] + cent[kcb+1:]]
        C = [list(dict.fromkeys(x)) for x in C]
    for p in (L1, L2, L3, R1, R3) + (tuple(C) if CW else ()):
        if len(p) < 2:
            raise MapError('a split piece has fewer than two nodes')
    lane_tags = m.tags(m.rels[lane])
    m.set_refs(LW, L1)
    m.set_refs(RW, R1)
    if CW:
        m.set_refs(CW, C[0])
    mid_l, end_l, end_r = m.add_way(L2, LW), m.add_way(L3, LW), m.add_way(R3, RW)
    mid_c = end_c = None
    if CW:
        mid_c, end_c = m.add_way(C[1], CW), m.add_way(C[2], CW)
    created = []
    for lw, rw, cw in ((mid_l, SL, mid_c), (end_l, end_r, end_c)):
        rid = m.new_id()
        r = ET.SubElement(m.root, 'relation', id=rid)
        ET.SubElement(r, 'member', type='way', role='left', ref=lw)
        ET.SubElement(r, 'member', type='way', role='right', ref=rw)
        if cw:
            ET.SubElement(r, 'member', type='way', role='centerline', ref=cw)
        for k, v in lane_tags.items():
            ET.SubElement(r, 'tag', k=k, v=v)
        m.rels[rid] = r
        created.append(rid)
    mid, end = created
    m.log.append(f'lane {lane} split: {lane} (L {LW} R {RW}' + (f' C {CW}' if CW else '') + f'), {mid} (L {mid_l} '
                 f'R {SL}' + (f' C {mid_c}' if CW else '') + f'), {end} (L {end_l} R {end_r}'
                 + (f' C {end_c}' if CW else '') + ')')
    # 4. drop nodes no longer referenced by any way (old shoulder-left nodes only)
    used = {nd.get('ref') for w in m.root.findall('way') for nd in w.findall('nd')}
    for nid in old_sl:
        if nid not in used and nid in m.nodes:
            m.root.remove(m.nodes.pop(nid))
            m.log.append(f'node {nid} dropped (old shoulder-left end, no longer used)')
    # 5. checks and summary
    summary = []
    for rid in (lane, mid, end, shoulder):
        mm = m.members(rid)
        lp, rp = m.pts(mm['left']), m.pts(mm['right'])
        cp = m.pts(mm['centerline']) if 'centerline' in mm else None
        s_a = project(ref, ((lp[0][0]+rp[0][0])/2, (lp[0][1]+rp[0][1])/2))[0]
        s_b = project(ref, ((lp[-1][0]+rp[-1][0])/2, (lp[-1][1]+rp[-1][1])/2))[0]
        wd = widths(lp, rp)
        summary.append(dict(id=rid, subtype=m.tags(m.rels[rid]).get('subtype'), left=mm['left'], right=mm['right'],
                            length=polyline_length(cp) if cp else (polyline_length(lp)+polyline_length(rp))/2,
                            s0=s_a, s1=s_b, wmin=min(wd), wmax=max(wd)))
    sh = summary[-1]
    if sh['wmin'] < min_width - 0.005:
        raise MapError(f"shoulder width {sh['wmin']:.2f} m < {min_width} m")
    after = lane_len - end_s
    if after < min_lane_after:
        raise MapError(f'{after:.2f} m of lane after the shoulder < {min_lane_after} m')
    return dict(lane=lane, mid=mid, end=end, shoulder=shoulder, shared=SL, summary=summary, lane_after=after,
                log=m.log)


def make(source, out, lane, shoulder, end_s, min_width=3.3, min_lane_after=30., osm_name='lanelet2_map.osm',
         force=False):
    source, out = os.path.realpath(source), os.path.abspath(out)
    osm = os.path.join(source, osm_name)
    if not os.path.isfile(osm):
        raise FileNotFoundError(f'{osm} not found')
    if os.path.realpath(out) == source or os.path.realpath(out).startswith(source + os.sep):
        raise ValueError('OUT_DIR must not be SOURCE_DIR or inside it')
    if os.path.lexists(out) and not force:
        raise FileExistsError(f'{out} exists (use --force to replace it)')
    tree = ET.parse(osm)
    m = OsmMap(tree.getroot())
    r = split(m, lane, shoulder, end_s, min_width, min_lane_after)
    if os.path.lexists(out):
        shutil.rmtree(out)
    os.makedirs(out)
    for name in sorted(os.listdir(source)):
        src, dst = os.path.join(source, name), os.path.join(out, name)
        if name == osm_name:
            continue
        if name.endswith('.pcd') or name == POINT_CLOUD_DIR:
            os.symlink(os.path.realpath(src), dst)
        elif os.path.isfile(src) and not name.endswith('.osm') and name not in ('MAP_SPLIT.txt',
                                                                               'SPEED_LIMIT_MAP.txt'):
            shutil.copy2(src, dst)
    target = os.path.join(out, osm_name)
    tree.write(target, encoding='UTF-8', xml_declaration=True)
    r['text'] = report(r, osm, target)
    with open(os.path.join(out, 'MAP_SPLIT.txt'), 'w') as note:
        note.write(r['text'])
    r['out'] = out
    return r


def report(r, osm, target):
    lines = [f'source: {osm}', f'source_sha256: {sha256(osm)}', f'output_sha256: {sha256(target)}', 'changes:']
    lines += [f'  - {x}' for x in r['log']]
    lines.append('lanelets (s = station along the original lane centerline):')
    for row in r['summary']:
        lines.append(f"  {row['id']} {row['subtype']:13s} L {row['left']} R {row['right']}  length {row['length']:.2f} m"
                     f"  width {row['wmin']:.2f}-{row['wmax']:.2f} m  s {row['s0']:.2f}-{row['s1']:.2f}")
    lines.append(f"shared boundary: way {r['shared']} = right of {r['mid']} = left of {r['shoulder']}")
    lines.append(f"lane after the shoulder end: {r['lane_after']:.2f} m")
    lines.append('point cloud: symlinked to the source (not copied); speed limits unchanged')
    return '\n'.join(lines) + '\n'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('source_dir')
    parser.add_argument('out_dir')
    parser.add_argument('--lane', required=True, help='road lanelet id to split')
    parser.add_argument('--shoulder', required=True, help='road_shoulder lanelet id to link')
    parser.add_argument('--shoulder-end-s', type=float, required=True,
                        help='lane station (m along the lane centerline) where the shoulder ends')
    parser.add_argument('--min-width', type=float, default=3.3, help='minimum shoulder width (m)')
    parser.add_argument('--min-lane-after', type=float, default=30., help='minimum lane after the shoulder (m)')
    parser.add_argument('--osm', default='lanelet2_map.osm', help='lanelet2 file name inside SOURCE_DIR')
    parser.add_argument('--force', action='store_true', help='replace an existing OUT_DIR')
    a = parser.parse_args(argv)
    try:
        r = make(a.source_dir, a.out_dir, a.lane, a.shoulder, a.shoulder_end_s, a.min_width, a.min_lane_after,
                 a.osm, a.force)
    except (OSError, ValueError, ET.ParseError) as exc:
        print(f'make_split_map: {exc}', file=sys.stderr)
        return 1
    print(r['text'], end='')
    return 0


if __name__ == '__main__':
    sys.exit(main())
