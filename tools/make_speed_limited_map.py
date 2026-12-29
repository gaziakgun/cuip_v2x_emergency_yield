#!/usr/bin/env python3
"""Copy a lanelet2 map folder with every lanelet's speed_limit set to one value (km/h).

  make_speed_limited_map.py SOURCE_DIR OUT_DIR --kmh 22          # H3 (6 m/s runs): 22 km/h
  make_speed_limited_map.py SOURCE_DIR OUT_DIR --kmh 10          # PULLOVER: 10 km/h

Why: on XM1 (2026-12-23/29) the vehicle ignored Autoware's external velocity limit (3.0 m/s on
/planning/scenario_planning/max_velocity_default) and reached 4-4.5 m/s; the root cause is unknown. The
lanelet speed_limit is honoured by the planner, so the session maps cap the speed through the map instead.

What it does:
  * reads SOURCE_DIR/lanelet2_map.osm (or --osm NAME), sets the tag speed_limit=<kmh> on EVERY relation
    whose type is 'lanelet' (road, road_shoulder, crosswalk, ...), adding the tag where it is missing;
  * writes OUT_DIR/lanelet2_map.osm (other files' bytes and the rest of the XML are unchanged);
  * copies every other regular file of SOURCE_DIR that is not a point cloud (map_projector_info.yaml,
    map_config.yaml, ...), and SYMLINKS the point cloud (*.pcd files and a pointcloud_map/ folder) to the
    source, so the 1-2 GB cloud is not duplicated;
  * writes OUT_DIR/SPEED_LIMIT_MAP.txt: source path, source and output sha256, the value, the count of
    lanelets changed / added.
It refuses to write into SOURCE_DIR, refuses an existing OUT_DIR unless --force, and refuses a value outside
(0, 130] km/h. Nothing in SOURCE_DIR is modified.
"""
import argparse
import hashlib
import os
import shutil
import sys
import xml.etree.ElementTree as ET

POINT_CLOUD_DIR = 'pointcloud_map'


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def format_kmh(kmh):
    return str(int(kmh)) if float(kmh).is_integer() else repr(float(kmh))


def set_speed_limits(root, kmh):
    """Set speed_limit on every lanelet relation of the parsed OSM ``root``. Returns (changed, added, total)."""
    value = format_kmh(kmh)
    changed = added = total = 0
    for rel in root.findall('relation'):
        tags = {t.get('k'): t for t in rel.findall('tag')}
        if 'type' not in tags or tags['type'].get('v') != 'lanelet':
            continue
        total += 1
        tag = tags.get('speed_limit')
        if tag is None:
            ET.SubElement(rel, 'tag', k='speed_limit', v=value)
            added += 1
        elif tag.get('v') != value:
            tag.set('v', value)
            changed += 1
    return changed, added, total


def make(source, out, kmh, osm_name='lanelet2_map.osm', force=False):
    source, out = os.path.realpath(source), os.path.abspath(out)
    if not 0 < kmh <= 130:
        raise ValueError('--kmh must be in (0, 130]')
    osm = os.path.join(source, osm_name)
    if not os.path.isfile(osm):
        raise FileNotFoundError(f'{osm} not found')
    if os.path.realpath(out) == source or os.path.realpath(out).startswith(source + os.sep):
        raise ValueError('OUT_DIR must not be SOURCE_DIR or inside it')
    if os.path.lexists(out):
        if not force:
            raise FileExistsError(f'{out} exists (use --force to replace it)')
        shutil.rmtree(out)
    tree = ET.parse(osm)
    changed, added, total = set_speed_limits(tree.getroot(), kmh)
    if total == 0:
        raise ValueError(f'{osm} has no lanelet relation')
    os.makedirs(out)
    for name in sorted(os.listdir(source)):
        src = os.path.join(source, name)
        dst = os.path.join(out, name)
        if name == osm_name:
            continue
        if name.endswith('.pcd') or name == POINT_CLOUD_DIR:
            os.symlink(src, dst)
        elif os.path.isfile(src) and not name.endswith('.osm'):
            shutil.copy2(src, dst)
    target = os.path.join(out, osm_name)
    tree.write(target, encoding='UTF-8', xml_declaration=True)
    with open(os.path.join(out, 'SPEED_LIMIT_MAP.txt'), 'w') as note:
        note.write(f'source: {osm}\nsource_sha256: {sha256(osm)}\noutput_sha256: {sha256(target)}\n'
                   f'speed_limit_kmh: {format_kmh(kmh)}\nlanelets: {total} (changed {changed}, added {added})\n'
                   'point cloud: symlinked to the source (not copied)\n'
                   'other .osm files of the source folder are not copied\n')
    return dict(out=out, total=total, changed=changed, added=added)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('source_dir')
    parser.add_argument('out_dir')
    parser.add_argument('--kmh', type=float, required=True, help='speed_limit for every lanelet (km/h)')
    parser.add_argument('--osm', default='lanelet2_map.osm', help='lanelet2 file name inside SOURCE_DIR')
    parser.add_argument('--force', action='store_true', help='replace an existing OUT_DIR')
    a = parser.parse_args(argv)
    try:
        r = make(a.source_dir, a.out_dir, a.kmh, a.osm, a.force)
    except (OSError, ValueError, ET.ParseError) as exc:
        print(f'make_speed_limited_map: {exc}', file=sys.stderr)
        return 1
    print(f"{r['out']}: speed_limit {format_kmh(a.kmh)} km/h on {r['total']} lanelets "
          f"(changed {r['changed']}, added {r['added']}); point cloud symlinked")
    return 0


if __name__ == '__main__':
    sys.exit(main())
