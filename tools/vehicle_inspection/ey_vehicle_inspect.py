#!/usr/bin/env python3
"""Stage B physical-vehicle compatibility inspection for CUIP Emergency Yield. STRICTLY READ-ONLY.

Follows VEHICLE_COMPATIBILITY_CHECKLIST.md (package cuip_v2x_emergency_yield, commit 3e9a284).
Writes a timestamped report directory with report.md (summary, missing evidence), report.json
(all collected data) and samples/ (recorded messages).

What it does:
  * reads the environment, files, /proc and read-only tool queries (git, timedatectl, chronyc);
  * joins the existing ROS graph as ONE hidden observer node that has no publisher, no
    service, no client and no parameter services, and only subscribes for a bounded window.

What it never does (enforced in code, see ReadOnlyNode and run_cmd):
  * launch the emergency yield coordinator or any ROS node besides the observer itself;
  * publish a ROS message (create_publisher returns an inert object; rclpy's
    /parameter_events publisher is therefore never created, rosout is disabled);
  * call a service (create_client / create_service raise), change a parameter, change a
    route or the operation mode;
  * change DDS, network, time or vehicle configuration, install software, or use sudo;
  * use the ros2 CLI daemon (nothing persistent is left running).
Joining the graph is itself visible: DDS discovery announces one participant, which is
unavoidable for any observation. Run it in the vehicle operator's normal shell; it never
changes ROS_DOMAIN_ID, RMW_IMPLEMENTATION or the DDS configuration.

Usage (vehicle computer, vehicle setup sourced, Autoware started by its operator):
  python3 ey_vehicle_inspect.py --autoware-ws /path/to/autoware_ws [--window-s 30]
  python3 ey_vehicle_inspect.py --host-only        # no ROS participant at all
Exit code 0 once the report is written (also with missing evidence); 2 on bad arguments.
"""
import argparse
import datetime
import hashlib
import json
import os
import platform
import re
import signal
import statistics
import subprocess
import sys
import time

SCRIPT_VERSION = '2026-12-11.1'
REFERENCE_AUTOWARE_LAUNCH_COMMIT = '78b135ddf5189d27d457cb756e9c7c7071045672'  # dev cuip_aai_ws
REFERENCE_INTERFACES = {
 "autoware_adapi_v1_msgs/msg/OperationModeState": {
  "is_autonomous_mode_available": "boolean",
  "is_autoware_control_enabled": "boolean",
  "is_in_transition": "boolean",
  "is_local_mode_available": "boolean",
  "is_remote_mode_available": "boolean",
  "is_stop_mode_available": "boolean",
  "mode": "uint8",
  "stamp": "builtin_interfaces/Time"
 },
 "autoware_adapi_v1_msgs/msg/RouteState": {
  "stamp": "builtin_interfaces/Time",
  "state": "uint16"
 },
 "autoware_adapi_v1_msgs/srv/ChangeOperationMode": {
  "request": {},
  "response": {
   "status": "autoware_adapi_v1_msgs/ResponseStatus"
  }
 },
 "autoware_adapi_v1_msgs/srv/ClearRoute": {
  "request": {},
  "response": {
   "status": "autoware_adapi_v1_msgs/ResponseStatus"
  }
 },
 "autoware_adapi_v1_msgs/srv/SetRoute": {
  "request": {
   "goal": "geometry_msgs/Pose",
   "header": "std_msgs/Header",
   "option": "autoware_adapi_v1_msgs/RouteOption",
   "segments": "sequence<autoware_adapi_v1_msgs/RouteSegment>"
  },
  "response": {
   "status": "autoware_adapi_v1_msgs/ResponseStatus"
  }
 },
 "autoware_adapi_v1_msgs/srv/SetRoutePoints": {
  "request": {
   "goal": "geometry_msgs/Pose",
   "header": "std_msgs/Header",
   "option": "autoware_adapi_v1_msgs/RouteOption",
   "waypoints": "sequence<geometry_msgs/Pose>"
  },
  "response": {
   "status": "autoware_adapi_v1_msgs/ResponseStatus"
  }
 },
 "autoware_internal_planning_msgs/msg/PathWithLaneId": {
  "header": "std_msgs/Header",
  "left_bound": "sequence<geometry_msgs/Point>",
  "points": "sequence<autoware_internal_planning_msgs/PathPointWithLaneId>",
  "right_bound": "sequence<geometry_msgs/Point>"
 },
 "autoware_internal_planning_msgs/msg/PlanningFactorArray": {
  "factors": "sequence<autoware_internal_planning_msgs/PlanningFactor>",
  "header": "std_msgs/Header"
 },
 "autoware_internal_planning_msgs/msg/VelocityLimit": {
  "constraints": "autoware_internal_planning_msgs/VelocityLimitConstraints",
  "max_velocity": "float",
  "sender": "string",
  "stamp": "builtin_interfaces/Time",
  "use_constraints": "boolean"
 },
 "autoware_internal_planning_msgs/msg/VelocityLimitClearCommand": {
  "command": "boolean",
  "sender": "string",
  "stamp": "builtin_interfaces/Time"
 },
 "autoware_map_msgs/msg/LaneletMapBin": {
  "data": "sequence<uint8>",
  "header": "std_msgs/Header",
  "name_map": "string",
  "version_map": "string",
  "version_map_format": "string"
 },
 "autoware_map_msgs/msg/MapProjectorInfo": {
  "map_origin": "geographic_msgs/GeoPoint",
  "mgrs_grid": "string",
  "projector_type": "string",
  "scale_factor": "float",
  "vertical_datum": "string"
 },
 "autoware_planning_msgs/msg/LaneletRoute": {
  "allow_modification": "boolean",
  "goal_pose": "geometry_msgs/Pose",
  "header": "std_msgs/Header",
  "segments": "sequence<autoware_planning_msgs/LaneletSegment>",
  "start_pose": "geometry_msgs/Pose",
  "uuid": "unique_identifier_msgs/UUID"
 },
 "autoware_planning_msgs/msg/PoseWithUuidStamped": {
  "header": "std_msgs/Header",
  "pose": "geometry_msgs/Pose",
  "uuid": "unique_identifier_msgs/UUID"
 },
 "autoware_planning_msgs/msg/Trajectory": {
  "header": "std_msgs/Header",
  "points": "sequence<autoware_planning_msgs/TrajectoryPoint>"
 },
 "diagnostic_msgs/msg/DiagnosticArray": {
  "header": "std_msgs/Header",
  "status": "sequence<diagnostic_msgs/DiagnosticStatus>"
 },
 "nav_msgs/msg/Odometry": {
  "child_frame_id": "string",
  "header": "std_msgs/Header",
  "pose": "geometry_msgs/PoseWithCovariance",
  "twist": "geometry_msgs/TwistWithCovariance"
 },
 "std_msgs/msg/String": {
  "data": "string"
 },
 "tier4_control_msgs/msg/IsStopped": {
  "data": "boolean",
  "requested_sources": "sequence<string>",
  "stamp": "builtin_interfaces/Time"
 },
 "tier4_control_msgs/srv/SetStop": {
  "request": {
   "request_source": "string",
   "stop": "boolean"
  },
  "response": {
   "status": "autoware_common_msgs/ResponseStatus"
  }
 },
 "tier4_external_api_msgs/srv/SetPreferredLane": {
  "request": {
   "lane_change_direction": "uint8"
  },
  "response": {
   "status": "autoware_common_msgs/ResponseStatus"
  }
 },
 "tier4_planning_msgs/msg/LateralOffset": {
  "lateral_offset": "float",
  "stamp": "builtin_interfaces/Time"
 },
 "tier4_planning_msgs/msg/RerouteAvailability": {
  "availability": "boolean",
  "stamp": "builtin_interfaces/Time"
 }
}

# What the coordinator subscribes (topic, type, requested reliability, requested durability,
# sample mode, needed by). Sample modes: text (std_msgs/String, keep payload), full (small
# message, keep YAML), header (keep stamps only), none (graph only, never subscribe).
SUBSCRIBED = [
    ('/v2x/srm', 'std_msgs/msg/String', 'BEST_EFFORT', 'VOLATILE', 'text', 'all modes'),
    ('/v2x/bsm', 'std_msgs/msg/String', 'BEST_EFFORT', 'VOLATILE', 'text', 'classifier (shadow, in_lane_stop)'),
    ('/localization/kinematic_state', 'nav_msgs/msg/Odometry', 'BEST_EFFORT', 'VOLATILE', 'header', 'all modes'),
    ('/planning/scenario_planning/trajectory', 'autoware_planning_msgs/msg/Trajectory', 'BEST_EFFORT', 'VOLATILE', 'header', 'all modes'),
    ('/planning/mission_planning/route', 'autoware_planning_msgs/msg/LaneletRoute', 'RELIABLE', 'TRANSIENT_LOCAL', 'route', 'all modes'),
    ('/map/map_projector_info', 'autoware_map_msgs/msg/MapProjectorInfo', 'RELIABLE', 'TRANSIENT_LOCAL', 'full', 'all modes'),
    ('/map/vector_map', 'autoware_map_msgs/msg/LaneletMapBin', 'RELIABLE', 'TRANSIENT_LOCAL', 'none', 'classifier'),
    ('/api/operation_mode/state', 'autoware_adapi_v1_msgs/msg/OperationModeState', 'RELIABLE', 'TRANSIENT_LOCAL', 'full', 'all modes'),
    ('/api/routing/state', 'autoware_adapi_v1_msgs/msg/RouteState', 'RELIABLE', 'TRANSIENT_LOCAL', 'full', 'all modes'),
    ('/control/vehicle_cmd_gate/is_stopped', 'tier4_control_msgs/msg/IsStopped', 'RELIABLE', 'TRANSIENT_LOCAL', 'full', 'all modes, watchdog'),
    ('/planning/scenario_planning/lane_driving/behavior_planning/path_with_lane_id', 'autoware_internal_planning_msgs/msg/PathWithLaneId', 'BEST_EFFORT', 'VOLATILE', 'header', 'native pull-over only'),
    ('/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/output/is_reroute_available', 'tier4_planning_msgs/msg/RerouteAvailability', 'RELIABLE', 'VOLATILE', 'full', 'native pull-over only'),
    ('/planning/scenario_planning/modified_goal', 'autoware_planning_msgs/msg/PoseWithUuidStamped', 'RELIABLE', 'TRANSIENT_LOCAL', 'full', 'native pull-over only'),
]
# What the coordinator would publish in an active mode (topic, type, offered reliability,
# offered durability, granted in). Checked against the existing subscribers' requested QoS.
PUBLISHED = [
    ('/planning/scenario_planning/max_velocity_candidates', 'autoware_internal_planning_msgs/msg/VelocityLimit', 'RELIABLE', 'TRANSIENT_LOCAL', 'in_lane_stop'),
    ('/planning/scenario_planning/clear_velocity_limit', 'autoware_internal_planning_msgs/msg/VelocityLimitClearCommand', 'RELIABLE', 'TRANSIENT_LOCAL', 'in_lane_stop'),
    ('/planning/planning_factors/v2x_emergency_yield', 'autoware_internal_planning_msgs/msg/PlanningFactorArray', 'RELIABLE', 'VOLATILE', 'in_lane_stop'),
    ('/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/input/lateral_offset', 'tier4_planning_msgs/msg/LateralOffset', 'RELIABLE', 'VOLATILE', 'none (lateral not granted)'),
]
# Other topics observed for context (topic, type, sample mode).
OBSERVED = [
    ('/planning/scenario_planning/max_velocity', 'autoware_internal_planning_msgs/msg/VelocityLimit', 'full'),
    ('/planning/scenario_planning/max_velocity_candidates', 'autoware_internal_planning_msgs/msg/VelocityLimit', 'full'),
    ('/planning/scenario_planning/clear_velocity_limit', 'autoware_internal_planning_msgs/msg/VelocityLimitClearCommand', 'full'),
    ('/diagnostics', 'diagnostic_msgs/msg/DiagnosticArray', 'diag'),
]
# Services the coordinator may call (name, type, granted in). Presence and type only: never called.
SERVICES = [
    ('/control/vehicle_cmd_gate/set_stop', 'tier4_control_msgs/srv/SetStop', 'in_lane_stop (stop) and watchdog'),
    ('/api/routing/change_route_points', 'autoware_adapi_v1_msgs/srv/SetRoutePoints', 'native pull-over only'),
    ('/api/routing/change_route', 'autoware_adapi_v1_msgs/srv/SetRoute', 'native pull-over only'),
    ('/api/routing/set_route', 'autoware_adapi_v1_msgs/srv/SetRoute', 'native pull-over only'),
    ('/api/routing/clear_route', 'autoware_adapi_v1_msgs/srv/ClearRoute', 'native pull-over only'),
    ('/api/operation_mode/change_to_autonomous', 'autoware_adapi_v1_msgs/srv/ChangeOperationMode', 'native pull-over only'),
    ('/planning/mission_planning/manual_lane_change_handler/set_preferred_lane', 'tier4_external_api_msgs/srv/SetPreferredLane', 'none (lane change not granted)'),
]
# Must have NO publisher on the vehicle before stage B.
MUST_BE_ABSENT = {
    '/clock': 'simulation clock on a vehicle (the node runs use_sim_time false)',
    '/v2x/emergency_yield/status': 'an emergency yield coordinator is already running',
    '/v2x/emergency_yield/heartbeat': 'an emergency yield coordinator is already running',
}
V2X_PATTERN = re.compile(r'v2x|srm|bsm|obu|rsu|j2735|cv2x|dsrc|emergency', re.I)
PACKAGES = ['autoware_launch', 'autoware_vehicle_cmd_gate', 'autoware_behavior_path_planner',
            'autoware_external_velocity_limit_selector', 'autoware_mission_planner',
            'autoware_adapi_v1_msgs', 'tier4_control_msgs', 'autoware_internal_planning_msgs',
            'cuip_v2x_emergency_yield']


# --------------------------------------------------------------------------- helpers

def utc_now():
    return datetime.datetime.now(datetime.timezone.utc)


def run_cmd(argv, timeout=10):
    """Run a read-only query command (fixed argv from this file, never a shell, never sudo)."""
    assert argv and argv[0] not in ('sudo', 'su', 'ros2', 'sh', 'bash'), argv
    env = dict(os.environ, GIT_OPTIONAL_LOCKS='0', LC_ALL='C')
    try:
        p = subprocess.run(argv, capture_output=True, text=True, timeout=timeout, env=env,
                           stdin=subprocess.DEVNULL)
        return dict(cmd=' '.join(argv), rc=p.returncode, out=p.stdout[-20000:], err=p.stderr[-4000:])
    except FileNotFoundError:
        return dict(cmd=' '.join(argv), rc=None, out='', err='command not found')
    except subprocess.TimeoutExpired:
        return dict(cmd=' '.join(argv), rc=None, out='', err=f'timeout after {timeout} s')


def read_text(path, limit=200000):
    try:
        with open(path, 'r', errors='replace') as stream:
            return stream.read(limit)
    except OSError as exc:
        return None if isinstance(exc, FileNotFoundError) else f'<unreadable: {exc}>'


def redact_url(url):
    return re.sub(r'//[^/@\s]+@', '//<redacted>@', url or '')


def sha256(path):
    try:
        with open(path, 'rb') as stream:
            return hashlib.sha256(stream.read()).hexdigest()
    except OSError:
        return None


def pctl(values, q):
    if not values:
        return None
    ordered = sorted(values)
    return ordered[min(len(ordered)-1, int(round(q*(len(ordered)-1))))]


def r3(v):
    return None if v is None else round(v, 3)


class Report:
    def __init__(self):
        self.data = {}
        self.missing = []     # (item, why)
        self.attention = []   # (item, what)

    def miss(self, item, why):
        self.missing.append((item, why))

    def flag(self, item, what):
        self.attention.append((item, what))


# --------------------------------------------------------------------------- host section

def inspect_host(rep, args):
    d = rep.data['host'] = {}
    d['os_release'] = read_text('/etc/os-release')
    d['uname'] = platform.uname()._asdict()
    d['python'] = sys.version
    env = {k: v for k, v in os.environ.items()
           if re.match(r'^(ROS_|RMW_|CYCLONEDDS_|FASTRTPS_|FASTDDS_|AMENT_PREFIX_PATH|COLCON_PREFIX_PATH'
                       r'|LD_LIBRARY_PATH|PYTHONPATH|ZENOH|RCUTILS_)', k)}
    d['ros_env'] = env
    if not env.get('ROS_DISTRO'):
        rep.miss('ROS distribution', 'ROS_DISTRO unset: the vehicle setup is not sourced in this shell')
    d['ros_domain_id'] = env.get('ROS_DOMAIN_ID', '(unset = 0)')
    d['rmw_implementation'] = env.get('RMW_IMPLEMENTATION', '(unset = distro default)')
    d['ros_localhost_only'] = env.get('ROS_LOCALHOST_ONLY', '(unset)')
    d['overlays'] = [p for p in env.get('AMENT_PREFIX_PATH', '').split(':') if p]
    d['colcon_prefixes'] = [p for p in env.get('COLCON_PREFIX_PATH', '').split(':') if p]
    inspect_dds(rep, env)
    inspect_packages(rep, args)
    inspect_processes(rep)
    inspect_clock(rep)


def inspect_dds(rep, env):
    d = rep.data['dds'] = dict(files={}, lease_notes=[])
    sources = []
    uri = env.get('CYCLONEDDS_URI')
    if uri:
        if '<' in uri:
            d['files']['CYCLONEDDS_URI (inline)'] = uri
        else:
            sources += [('CYCLONEDDS_URI', p.strip().replace('file://', '')) for p in re.split(r'[,\s]+', uri) if p.strip()]
    for key in ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE'):
        if env.get(key):
            sources.append((key, env[key]))
    for key, path in sources:
        d['files'][f'{key}: {path}'] = read_text(os.path.expanduser(path)) or '<missing file>'
    text = '\n'.join(v for v in d['files'].values() if v)
    leases = re.findall(r'<\s*(LeaseDuration|leaseDuration)\s*>(.*?)<', text, re.S)
    leases += re.findall(r'<leaseDuration>\s*<sec>(.*?)</sec>', text, re.S)
    d['lease_settings'] = [' '.join(map(str, x)) if isinstance(x, tuple) else x for x in leases]
    rmw = env.get('RMW_IMPLEMENTATION', '')
    if not d['lease_settings']:
        default = ('Cyclone default 10 s' if 'cyclone' in rmw else
                   'Fast DDS default 20 s' if 'fastrtps' in rmw or 'fastdds' in rmw else 'unknown RMW default')
        d['lease_notes'].append(f'no explicit lease in the DDS config: {default}')
        if 'cyclone' not in rmw:
            rep.flag('DDS lease vs watchdog.respawn_delay_s (12 s)',
                     f'{default}; with Fast DDS the reviewed respawn delay must be 22 s')
    if not sources and not uri:
        d['lease_notes'].append('no DDS configuration file in the environment (RMW defaults)')


def inspect_packages(rep, args):
    d = rep.data['software'] = dict(packages={}, autoware_ws=None, repositories=[])
    try:
        from ament_index_python.packages import get_package_prefix
    except ImportError:
        get_package_prefix = None
        rep.miss('package prefixes', 'ament_index_python not importable (setup not sourced)')
    for name in PACKAGES:
        try:
            d['packages'][name] = get_package_prefix(name) if get_package_prefix else None
        except Exception as exc:  # noqa: BLE001 - PackageNotFoundError and others
            d['packages'][name] = f'<not found: {type(exc).__name__}>'
    ws = args.autoware_ws
    prefix = d['packages'].get('autoware_launch') or ''
    if not ws and prefix and os.path.isabs(prefix):
        # <ws>/install/autoware_launch (isolated) or <ws>/install (merged)
        for cand in (os.path.dirname(os.path.dirname(prefix)), os.path.dirname(prefix)):
            if os.path.isdir(os.path.join(cand, 'src')):
                ws = cand
                break
    d['autoware_ws'] = ws
    if not ws or not os.path.isdir(os.path.join(ws, 'src')):
        rep.miss('Autoware Git commits', 'Autoware workspace not found; rerun with --autoware-ws <path>')
    else:
        d['repositories'] = git_repositories(os.path.join(ws, 'src'), args.max_repos)
        launch = [r for r in d['repositories'] if r['path'].rstrip('/').endswith('autoware_launch')]
        d['autoware_launch_commit'] = launch[0]['head'] if launch else None
        if not launch:
            rep.miss('autoware_launch commit', 'no autoware_launch Git repository under the workspace src')
        elif launch[0]['head'] != REFERENCE_AUTOWARE_LAUNCH_COMMIT:
            rep.flag('autoware_launch commit', f'{launch[0]["head"]} differs from the development '
                     f'reference {REFERENCE_AUTOWARE_LAUNCH_COMMIT}')
        dirty = [r['path'] for r in d['repositories'] if r.get('dirty_files')]
        if dirty:
            rep.flag('Autoware working trees', f'{len(dirty)} repositories have uncommitted changes '
                     '(see report.json software.repositories)')
    preset = None
    if prefix and os.path.isabs(prefix):
        preset = os.path.join(prefix, 'share', 'autoware_launch', 'config', 'planning', 'preset',
                              'default_preset.yaml')
    text = read_text(preset) if preset else None
    if text and not text.startswith('<'):
        modules = {}
        lines = text.splitlines()
        for i, line in enumerate(lines):
            m = re.search(r'launch_(side_shift|goal_planner|start_planner|static_obstacle_avoidance)_module', line)
            if m:
                default = next((l.split('default:')[-1].strip() for l in lines[i:i+3] if 'default' in l), '?')
                modules[m.group(1)] = default.strip('"\'')
        d['behavior_modules'] = dict(file=preset, modules=modules)
    else:
        rep.miss('behavior module preset', 'default_preset.yaml not found under autoware_launch')
    ey = d['packages'].get('cuip_v2x_emergency_yield') or ''
    if ey and os.path.isabs(ey):
        cfg = os.path.join(ey, 'share', 'cuip_v2x_emergency_yield', 'config')
        d['emergency_yield_install'] = {f: sha256(os.path.join(cfg, f)) for f in sorted(os.listdir(cfg))
                                        if f.endswith('.yaml')} if os.path.isdir(cfg) else '<no config dir>'
    else:
        d['emergency_yield_install'] = 'not installed (expected before stage B; not needed for this inspection)'


def git_repositories(src, limit):
    found = []
    for root, dirs, _files in os.walk(src):
        depth = root[len(src):].count(os.sep)
        if '.git' in dirs or os.path.isfile(os.path.join(root, '.git')):
            found.append(root)     # keep descending: a fork checkout can nest repositories
        dirs[:] = [x for x in dirs if not x.startswith('.')] if depth < 4 else []
        if len(found) >= limit:
            break
    repos = []
    for path in sorted(found):
        g = lambda *a: run_cmd(['git', '--no-optional-locks', '-C', path, *a])
        head = g('rev-parse', 'HEAD')
        info = dict(path=os.path.relpath(path, src), head=head['out'].strip() or None,
                    error=head['err'].strip() or None)
        if info['head']:
            info['branch'] = g('rev-parse', '--abbrev-ref', 'HEAD')['out'].strip()
            info['describe'] = g('describe', '--tags', '--always')['out'].strip()
            info['commit'] = g('log', '-1', '--format=%cI %s')['out'].strip()[:200]
            info['remote'] = redact_url(g('config', '--get', 'remote.origin.url')['out'].strip())
            status = g('status', '--porcelain', '--untracked-files=no')
            info['dirty_files'] = len([l for l in status['out'].splitlines() if l.strip()])
        repos.append(info)
    return repos


def inspect_processes(rep):
    d = rep.data['processes'] = dict(autoware_launch=[], v2x=[], emergency_yield=[], models={})
    for pid in filter(str.isdigit, os.listdir('/proc')):
        raw = read_text(f'/proc/{pid}/cmdline', 8000)
        if not raw or raw.startswith('<'):
            continue
        args = [a for a in raw.split('\0') if a]
        line = ' '.join(args)
        if str(os.getpid()) == pid:
            continue
        for a in args:
            m = re.match(r'^(vehicle_model|sensor_model|map_path|vehicle_id):=(.*)$', a)
            if m:
                d['models'].setdefault(m.group(1), set()).add(m.group(2))
        if 'launch' in line and 'autoware' in line and len(d['autoware_launch']) < 10:
            d['autoware_launch'].append(dict(pid=int(pid), cmd=line[:600]))
        if 'emergency_yield' in line or 'yield_supervisor' in line:
            d['emergency_yield'].append(dict(pid=int(pid), cmd=line[:300]))
        elif V2X_PATTERN.search(line) and len(d['v2x']) < 30:
            d['v2x'].append(dict(pid=int(pid), cmd=line[:300]))
    d['models'] = {k: sorted(v) for k, v in d['models'].items()}
    for key in ('vehicle_model', 'sensor_model'):
        if key not in d['models']:
            rep.miss(key, 'not found in running launch arguments; ask the vehicle operator')
    if d['emergency_yield']:
        rep.flag('running processes', 'an emergency_yield / yield_supervisor process is already running')
    model = (d['models'].get('vehicle_model') or [None])[0]
    if model:
        try:
            from ament_index_python.packages import get_package_share_directory
            path = os.path.join(get_package_share_directory(model + '_description'), 'config',
                                'vehicle_info.param.yaml')
            d['vehicle_info'] = dict(file=path, content=read_text(path), sha256=sha256(path))
        except Exception as exc:  # noqa: BLE001
            d['vehicle_info'] = f'<{model}_description not found: {type(exc).__name__}>'
            rep.miss('vehicle_info', f'{model}_description package not found')


def inspect_clock(rep):
    d = rep.data['clock'] = {}
    d['timedatectl'] = run_cmd(['timedatectl', 'show'])
    d['chrony_tracking'] = run_cmd(['chronyc', '-n', 'tracking'])
    d['chrony_sources'] = run_cmd(['chronyc', '-n', 'sources', '-v'])
    d['host_utc'] = utc_now().isoformat()
    sync = re.search(r'NTPSynchronized=(\w+)', d['timedatectl']['out'])
    d['ntp_synchronized'] = sync.group(1) if sync else None
    offset = re.search(r'System time\s*:\s*([\d.]+) seconds (fast|slow)', d['chrony_tracking']['out'])
    if offset:
        d['chrony_offset_s'] = float(offset.group(1)) * (1 if offset.group(2) == 'fast' else -1)
        if abs(d['chrony_offset_s']) > 0.05:
            rep.flag('host clock', f'chrony offset {d["chrony_offset_s"]:+.4f} s exceeds host_max_clock_offset_s 0.05 s')
    else:
        rep.miss('host clock offset', 'chronyc tracking unavailable; record the time source manually')
    if d['ntp_synchronized'] not in ('yes', None):
        rep.flag('host clock', f'timedatectl NTPSynchronized={d["ntp_synchronized"]}')
    rep.miss('OBU/RSU time source', 'not observable from the AV computer; record from the V2X device '
             '(compare with the J2735 time offsets in the SRM/BSM section)')


# --------------------------------------------------------------------------- ROS section

def qos_dict(q):
    dur = lambda d: getattr(d, 'nanoseconds', None)
    return dict(reliability=q.reliability.name, durability=q.durability.name, history=q.history.name,
                depth=q.depth, deadline_ns=dur(q.deadline), lifespan_ns=dur(q.lifespan),
                liveliness=q.liveliness.name, liveliness_lease_ns=dur(q.liveliness_lease_duration))


def endpoint_dict(info):
    return dict(node=(info.node_namespace.rstrip('/') + '/' + info.node_name), type=info.topic_type,
                qos=qos_dict(info.qos_profile))


def compatible(offered, requested):
    """DDS request-vs-offered for the policies the coordinator depends on."""
    problems = []
    if requested['reliability'] == 'RELIABLE' and offered['reliability'] == 'BEST_EFFORT':
        problems.append('reliability: requested RELIABLE, offered BEST_EFFORT')
    if requested['durability'] == 'TRANSIENT_LOCAL' and offered['durability'] == 'VOLATILE':
        problems.append('durability: requested TRANSIENT_LOCAL, offered VOLATILE')
    return problems


def make_node(rclpy, node_name):
    from rclpy.node import Node

    class InertPublisher:
        """Stand-in: rclpy's internal /parameter_events publisher is never created."""
        def publish(self, _msg):
            pass

        def destroy(self):
            pass

    class ReadOnlyNode(Node):
        def create_publisher(self, *_a, **_k):
            return InertPublisher()

        def create_client(self, *_a, **_k):
            raise RuntimeError('read-only inspection: service clients are forbidden')

        def create_service(self, *_a, **_k):
            raise RuntimeError('read-only inspection: services are forbidden')

    return ReadOnlyNode(node_name, enable_rosout=False, start_parameter_services=False,
                        parameter_overrides=[], automatically_declare_parameters_from_overrides=False)


def inspect_ros(rep, args):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
    rclpy.init()
    name = f'_ey_readonly_inspect_{os.getpid()}'   # hidden, unique: no duplicate-name MRM risk
    node = make_node(rclpy, name)
    d = rep.data['ros'] = dict(observer_node='/' + name)
    try:
        spin_for(rclpy, node, args.discovery_s)
        graph(rep, node)
        d['sampling'] = sample(rep, rclpy, node, args, QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                               HistoryPolicy)
        graph(rep, node, again=True)
        own = dict(publishers=node.get_publisher_names_and_types_by_node(name, '/'),
                   services=node.get_service_names_and_types_by_node(name, '/'),
                   clients=node.get_client_names_and_types_by_node(name, '/'))
        d['observer_self_check'] = own
        if own['publishers'] or own['services'] or own['clients']:
            rep.flag('READ-ONLY SELF-CHECK FAILED', f'the observer node had endpoints: {own}')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def spin_for(rclpy, node, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=min(0.1, max(0.0, end - time.monotonic())))


def graph(rep, node, again=False):
    d = rep.data['ros']
    nodes = node.get_node_names_and_namespaces()
    full = sorted((ns.rstrip('/') + '/' + n) for n, ns in nodes)
    topics = dict(node.get_topic_names_and_types())
    services = dict(node.get_service_names_and_types())
    if again:
        d['graph_after_sampling'] = dict(node_count=len(full), topic_count=len(topics),
                                         service_count=len(services))
        return
    d['nodes'] = full
    d['duplicate_node_names'] = sorted({n for n in full if full.count(n) > 1})
    if d['duplicate_node_names']:
        rep.flag('duplicate node names', ', '.join(d['duplicate_node_names']))
    d['topics'] = {k: v for k, v in sorted(topics.items())}
    d['services'] = {k: v for k, v in sorted(services.items())}
    if len(full) <= 1:
        rep.miss('ROS graph', 'no other node discovered: wrong ROS_DOMAIN_ID / RMW / DDS config, '
                 'Autoware not running, or discovery slower than --discovery-s')
    d['v2x_like_topics'] = sorted(t for t in topics if V2X_PATTERN.search(t))
    d['v2x_like_nodes'] = sorted(n for n in full if V2X_PATTERN.search(n))
    # Service servers by node (local graph cache, no call).
    servers = {}
    for n, ns in nodes:
        try:
            for srv, _types in node.get_service_names_and_types_by_node(n, ns):
                servers.setdefault(srv, []).append(ns.rstrip('/') + '/' + n)
        except Exception:  # noqa: BLE001 - a node may vanish between calls
            pass
    d['service_checks'] = []
    for srv, typ, granted in SERVICES:
        found = services.get(srv)
        item = dict(service=srv, expected_type=typ, granted_in=granted, advertised_types=found,
                    servers=servers.get(srv, []), definition=definition(typ, service=True))
        if not found:
            (rep.miss if 'set_stop' in srv else rep.flag)(f'service {srv}', 'not advertised' +
                ('' if 'set_stop' in srv else f' (needed: {granted})'))
        elif typ not in found:
            rep.flag(f'service {srv}', f'type {found}, expected {typ}')
        if len(item['servers']) > 1:
            rep.flag(f'service {srv}', f'several servers: {item["servers"]}')
        d['service_checks'].append(item)
    d['subscribed_checks'] = [topic_check(rep, node, topics, t, typ, rel, dur, need)
                              for t, typ, rel, dur, _mode, need in SUBSCRIBED]
    d['published_checks'] = []
    for t, typ, rel, dur, granted in PUBLISHED:
        subs = [endpoint_dict(i) for i in node.get_subscriptions_info_by_topic(t)]
        pubs = [endpoint_dict(i) for i in node.get_publishers_info_by_topic(t)]
        offered = dict(reliability=rel, durability=dur)
        problems = [(s['node'], compatible(offered, s['qos'])) for s in subs]
        problems = [p for p in problems if p[1]]
        item = dict(topic=t, expected_type=typ, our_offered_qos=offered, granted_in=granted,
                    subscribers=subs, other_publishers=pubs, incompatible_subscribers=problems,
                    definition=definition(typ))
        if not subs and granted == 'in_lane_stop':
            rep.flag(f'topic {t}', 'no subscriber: an active in-lane message would reach nobody')
        for s in subs:
            if s['type'] != typ:
                rep.flag(f'topic {t}', f'subscriber {s["node"]} type {s["type"]}, expected {typ}')
        if problems:
            rep.flag(f'topic {t}', f'QoS incompatible with subscribers: {problems}')
        d['published_checks'].append(item)
    d['must_be_absent'] = {}
    for t, why in MUST_BE_ABSENT.items():
        pubs = [endpoint_dict(i) for i in node.get_publishers_info_by_topic(t)]
        d['must_be_absent'][t] = pubs
        if pubs:
            rep.flag(f'topic {t} has publishers', why + ': ' + ', '.join(p['node'] for p in pubs))


def topic_check(rep, node, topics, t, typ, rel, dur, need):
    pubs = [endpoint_dict(i) for i in node.get_publishers_info_by_topic(t)]
    subs = [endpoint_dict(i) for i in node.get_subscriptions_info_by_topic(t)]
    requested = dict(reliability=rel, durability=dur)
    problems = [(p['node'], compatible(p['qos'], requested)) for p in pubs]
    problems = [p for p in problems if p[1]]
    item = dict(topic=t, expected_type=typ, advertised_types=topics.get(t), needed_by=need,
                our_requested_qos=requested, publishers=pubs, subscribers=subs,
                incompatible_publishers=problems, definition=definition(typ))
    optional = 'native' in need
    if not pubs:
        (rep.flag if optional else rep.miss)(f'topic {t}', f'no publisher (needed by: {need})')
    for p in pubs:
        if p['type'] != typ:
            rep.flag(f'topic {t}', f'publisher {p["node"]} type {p["type"]}, expected {typ}')
    if problems:
        rep.flag(f'topic {t}', f'QoS incompatible with the coordinator\'s subscription: {problems}')
    if len(pubs) > 1:
        rep.flag(f'topic {t}', f'{len(pubs)} publishers: ' + ', '.join(p['node'] for p in pubs))
    return item


def definition(typ, service=False):
    """Field definitions in this environment vs the development reference."""
    try:
        from rosidl_runtime_py.utilities import get_message, get_service
        if service:
            s = get_service(typ)
            here = dict(request=s.Request.get_fields_and_field_types(),
                        response=s.Response.get_fields_and_field_types())
        else:
            here = get_message(typ).get_fields_and_field_types()
    except Exception as exc:  # noqa: BLE001
        return dict(status='not importable here', error=f'{type(exc).__name__}: {exc}'[:200])
    ref = REFERENCE_INTERFACES.get(typ)
    return dict(status='matches reference' if here == ref else
                ('no reference' if ref is None else 'DIFFERS from reference'), fields=here,
                reference=None if here == ref else ref)


# --------------------------------------------------------------------------- sampling

def stamp_of(msg):
    for path in (('header', 'stamp'), ('stamp',)):
        obj = msg
        try:
            for attr in path:
                obj = getattr(obj, attr)
            return obj.sec + obj.nanosec * 1e-9
        except AttributeError:
            continue
    return None


def sample(rep, rclpy, node, args, QoSProfile, Rel, Dur, Hist):
    from rosidl_runtime_py.utilities import get_message
    from rosidl_runtime_py import message_to_yaml
    plan = {}
    for t, typ, _rel, _dur, mode, need in SUBSCRIBED:
        plan[t] = (typ, mode, need)
    for t, typ, mode in OBSERVED:
        plan.setdefault(t, (typ, mode, 'context'))
    for t in rep.data['ros'].get('v2x_like_topics', []):
        types = rep.data['ros']['topics'].get(t) or []
        if t not in plan and types and not t.startswith('/v2x/emergency_yield'):
            plan[t] = (types[0], 'text' if types[0] == 'std_msgs/msg/String' else 'full', 'V2X discovery')
    state, subs, results = {}, [], {}
    os.makedirs(os.path.join(args.out, 'samples'), exist_ok=True)
    for t, (typ, mode, need) in plan.items():
        res = results[t] = dict(type=typ, mode=mode, needed_by=need)
        if mode == 'none':
            res['skipped'] = 'graph only (large latched message, never subscribed)'
            continue
        advertised = rep.data['ros']['topics'].get(t) or []
        use_type = typ if (not advertised or typ in advertised) else advertised[0]
        try:
            cls = get_message(use_type)
        except Exception as exc:  # noqa: BLE001
            res['skipped'] = f'type {use_type} not importable here: {type(exc).__name__}'
            rep.miss(f'samples of {t}', res['skipped'])
            continue
        pubs = node.get_publishers_info_by_topic(t)
        latched = bool(pubs) and all(p.qos_profile.durability.name == 'TRANSIENT_LOCAL' for p in pubs)
        # RELIABLE only where needed to receive a latched message; BEST_EFFORT elsewhere puts
        # no acknowledgement load on the vehicle's publishers.
        reliable = latched and all(p.qos_profile.reliability.name == 'RELIABLE' for p in pubs)
        qos = QoSProfile(depth=50, history=Hist.KEEP_LAST,
                         reliability=Rel.RELIABLE if reliable else Rel.BEST_EFFORT,
                         durability=Dur.TRANSIENT_LOCAL if latched else Dur.VOLATILE)
        res['observer_qos'] = dict(reliability=qos.reliability.name, durability=qos.durability.name)
        st = state[t] = dict(recv=[], stamps=[], ages=[], kept=[], publisher_gids=set(), n=0)

        def callback(msg, t=t, mode=mode, st=st):
            now = time.time()
            st['n'] += 1
            st['recv'].append(time.monotonic())
            stamp = stamp_of(msg)
            if stamp is not None:
                st['stamps'].append(stamp)
                st['ages'].append(now - stamp)
            if mode == 'text' and len(st['kept']) < args.max_samples:
                st['kept'].append(dict(recv_utc=now, data=msg.data))
            elif mode in ('full', 'route', 'diag') and (len(st['kept']) < 3):
                if mode == 'route':
                    text = dict(recv_utc=now, uuid=bytes(msg.uuid.uuid).hex(), segments=len(msg.segments),
                                start=message_to_yaml(msg.start_pose), goal=message_to_yaml(msg.goal_pose),
                                frame=msg.header.frame_id, allow_modification=msg.allow_modification)
                elif mode == 'diag':
                    text = dict(recv_utc=now, statuses=[dict(name=s.name, level=int.from_bytes(s.level, 'little')
                                if isinstance(s.level, bytes) else int(s.level), message=s.message[:120])
                                for s in msg.status[:200]])
                else:
                    text = dict(recv_utc=now, yaml=message_to_yaml(msg)[:6000])
                st['kept'].append(text)
            elif mode == 'header' and len(st['kept']) < 3:
                hdr = getattr(msg, 'header', None)
                st['kept'].append(dict(recv_utc=now, frame_id=getattr(hdr, 'frame_id', None), stamp=stamp,
                                       points=len(msg.points) if hasattr(msg, 'points') else None))

        try:
            subs.append(node.create_subscription(cls, t, callback, qos))
        except Exception as exc:  # noqa: BLE001
            res['skipped'] = f'subscription failed: {exc}'[:200]
    window = args.window_s
    rep.data['ros']['sampling_window_s'] = window
    print(f'[inspect] observing {len(subs)} topics for {window:g} s (subscribe only) ...', flush=True)
    spin_for(rclpy, node, window)
    for s in subs:
        node.destroy_subscription(s)
    for t, st in state.items():
        res = results[t]
        n, recv = st['n'], st['recv']
        gaps = [b - a for a, b in zip(recv, recv[1:])]
        res.update(count=n, rate_hz=r3((n - 1) / (recv[-1] - recv[0])) if n > 1 and recv[-1] > recv[0] else None,
                   gap_s=dict(min=r3(min(gaps)) if gaps else None, median=r3(statistics.median(gaps)) if gaps else None,
                              p95=r3(pctl(gaps, .95)), max=r3(max(gaps)) if gaps else None),
                   header_age_s=dict(min=r3(min(st['ages'])) if st['ages'] else None,
                                     median=r3(statistics.median(st['ages'])) if st['ages'] else None,
                                     p95=r3(pctl(st['ages'], .95)), max=r3(max(st['ages'])) if st['ages'] else None),
                   future_stamped=sum(1 for a in st['ages'] if a < -0.2),
                   non_monotonic_stamps=sum(1 for a, b in zip(st['stamps'], st['stamps'][1:]) if b < a))
        fname = re.sub(r'[^A-Za-z0-9]+', '_', t).strip('_')
        if st['kept']:
            path = os.path.join(args.out, 'samples', fname + '.jsonl')
            with open(path, 'w') as stream:
                for item in st['kept']:
                    stream.write(json.dumps(item, default=str) + '\n')
            res['samples_file'] = os.path.relpath(path, args.out)
        if res['mode'] == 'text':
            res['payload'] = v2x_summary(st['kept'])
        needed = res['needed_by'] not in ('context', 'V2X discovery') and 'native' not in res['needed_by']
        if n == 0:
            latched_note = ' (latched topic: no stored message either)' if res['observer_qos']['durability'] == 'TRANSIENT_LOCAL' else ''
            (rep.miss if needed else rep.flag)(f'messages on {t}', f'none received in {window:g} s{latched_note}')
        if res['future_stamped']:
            rep.flag(f'timestamps on {t}', f'{res["future_stamped"]} messages stamped > 0.2 s in the future')
    return results


def v2x_summary(kept):
    """Schema fingerprint and J2735 time offsets of recorded String payloads (no adapter logic)."""
    out = dict(json_ok=0, json_errors=0, schema_paths=set(), station_ids=set(), response_types=set(),
               j2735_ms_offsets=[])
    for item in kept:
        try:
            data = json.loads(item['data'])
        except (ValueError, TypeError):
            out['json_errors'] += 1
            continue
        out['json_ok'] += 1
        walk(data, '', out, item['recv_utc'])
    offsets = out.pop('j2735_ms_offsets')
    out['j2735_dsecond_offset_ms'] = dict(n=len(offsets), median=statistics.median(offsets) if offsets else None,
                                          min=min(offsets) if offsets else None, max=max(offsets) if offsets else None,
                                          note='host ms-in-minute minus secMark/second; latency plus clock offset')
    out['schema_paths'] = sorted(out['schema_paths'])[:400]
    out['station_ids'] = sorted(map(str, out['station_ids']))[:50]
    out['response_types'] = sorted(map(str, out['response_types']))
    return out


def walk(obj, path, out, recv_utc, depth=0):
    if depth > 12:
        return
    if isinstance(obj, dict):
        for k, v in obj.items():
            p = f'{path}.{k}'
            if k in ('secMark', 'second') and isinstance(v, int) and 0 <= v <= 65535:
                host_ms = int((recv_utc % 60) * 1000)
                out['j2735_ms_offsets'].append(((host_ms - v + 30000) % 60000) - 30000)
            if k == 'responseType':
                out['response_types'].add(v if not isinstance(v, (dict, list)) else json.dumps(v))
            if k == 'id' and isinstance(v, list) and len(v) == 2 and v[0] == 'stationID':
                out['station_ids'].add(v[1])
            if k == 'id' and path.endswith('coreData'):
                out['station_ids'].add(json.dumps(v) if isinstance(v, (dict, list)) else v)
            walk(v, p, out, recv_utc, depth + 1)
    elif isinstance(obj, list):
        out['schema_paths'].add(path + '[]')
        for v in obj[:5]:
            walk(v, path + '[]', out, recv_utc, depth + 1)
    else:
        out['schema_paths'].add(f'{path}:{type(obj).__name__}')


# --------------------------------------------------------------------------- report

def write_report(rep, args, started, aborted=None):
    rep.data['meta'] = dict(script_version=SCRIPT_VERSION, script_sha256=sha256(os.path.abspath(__file__)),
                            started_utc=started.isoformat(), finished_utc=utc_now().isoformat(),
                            local_time=datetime.datetime.now().astimezone().isoformat(),
                            args=vars(args), aborted=aborted, read_only=True)
    rep.data['missing_evidence'] = rep.missing
    rep.data['attention'] = rep.attention
    with open(os.path.join(args.out, 'report.json'), 'w') as stream:
        json.dump(rep.data, stream, indent=1, default=lambda o: sorted(o) if isinstance(o, set) else str(o))
    L = []
    m = rep.data['meta']
    L += [f'# Emergency Yield vehicle compatibility inspection (read-only)', '',
          f'- Started {m["started_utc"]} UTC, finished {m["finished_utc"]} UTC (local {m["local_time"]})',
          f'- Script {SCRIPT_VERSION}, sha256 `{m["script_sha256"]}`',
          f'- Arguments: `{json.dumps(m["args"])}`']
    if aborted:
        L.append(f'- **INCOMPLETE: {aborted}**')
    L += ['- Nothing was launched, published, called or configured. Observer node: '
          f'`{rep.data.get("ros", {}).get("observer_node", "none (host only)")}`', '']
    L += ['## Missing evidence', ''] + ([f'- **{a}**: {b}' for a, b in rep.missing] or ['- none']) + ['']
    L += ['## Needs attention (mismatch, conflict or risk)', ''] + \
         ([f'- **{a}**: {b}' for a, b in rep.attention] or ['- none']) + ['']
    h = rep.data.get('host', {})
    sw = rep.data.get('software', {})
    L += ['## Software and environment', '',
          f'- ROS_DISTRO `{h.get("ros_env", {}).get("ROS_DISTRO")}`, ROS_DOMAIN_ID `{h.get("ros_domain_id")}`, '
          f'RMW `{h.get("rmw_implementation")}`, ROS_LOCALHOST_ONLY `{h.get("ros_localhost_only")}`',
          f'- DDS: files {list(rep.data.get("dds", {}).get("files", {}))}, lease '
          f'{rep.data.get("dds", {}).get("lease_settings") or rep.data.get("dds", {}).get("lease_notes")}',
          f'- Overlays (AMENT_PREFIX_PATH order): ' + ', '.join(f'`{o}`' for o in h.get('overlays', [])),
          f'- Autoware workspace `{sw.get("autoware_ws")}`, autoware_launch commit `{sw.get("autoware_launch_commit")}` '
          f'(reference `{REFERENCE_AUTOWARE_LAUNCH_COMMIT[:12]}`), {len(sw.get("repositories", []))} repositories recorded',
          f'- Behavior modules: {sw.get("behavior_modules", {}).get("modules")}',
          f'- Emergency yield install: {sw.get("emergency_yield_install")}']
    pr = rep.data.get('processes', {})
    L += [f'- Models from launch arguments: {pr.get("models")}',
          f'- vehicle_info: {(pr.get("vehicle_info") or {}).get("file") if isinstance(pr.get("vehicle_info"), dict) else pr.get("vehicle_info")}',
          f'- V2X-like processes: {len(pr.get("v2x", []))} (see report.json)', '']
    c = rep.data.get('clock', {})
    L += ['## Clock', '', f'- NTPSynchronized `{c.get("ntp_synchronized")}`, chrony offset '
          f'`{c.get("chrony_offset_s")}` s (limit 0.05 s)', '']
    ros = rep.data.get('ros')
    if ros:
        L += ['## ROS graph', '', f'- {len(ros.get("nodes", []))} nodes, {len(ros.get("topics", {}))} topics, '
              f'{len(ros.get("services", {}))} services; duplicates: {ros.get("duplicate_node_names")}',
              f'- V2X-like topics: {ros.get("v2x_like_topics")}', f'- V2X-like nodes: {ros.get("v2x_like_nodes")}',
              f'- Observer self-check (must be empty): {ros.get("observer_self_check")}', '',
              '### Inputs the coordinator subscribes', '',
              '| topic | publishers (node: reliability/durability) | type ok | QoS ok | definition | rate Hz | msgs | header age median s |',
              '|---|---|---|---|---|---|---|---|']
        samp = ros.get('sampling', {})
        for it in ros.get('subscribed_checks', []):
            s = samp.get(it['topic'], {})
            pubs = '; '.join(f'{p["node"]}: {p["qos"]["reliability"][:4]}/{p["qos"]["durability"][:5]}'
                             for p in it['publishers']) or '**none**'
            type_ok = all(p['type'] == it['expected_type'] for p in it['publishers']) if it['publishers'] else '-'
            L.append(f'| `{it["topic"]}` | {pubs} | {type_ok} | {not it["incompatible_publishers"]} | '
                     f'{it["definition"]["status"]} | {s.get("rate_hz")} | {s.get("count", s.get("skipped"))} | '
                     f'{(s.get("header_age_s") or {}).get("median")} |')
        L += ['', '### Outputs the coordinator would publish (active modes only)', '',
              '| topic | granted in | subscribers | QoS ok | other publishers |', '|---|---|---|---|---|']
        for it in ros.get('published_checks', []):
            L.append(f'| `{it["topic"]}` | {it["granted_in"]} | {", ".join(s["node"] for s in it["subscribers"]) or "none"} | '
                     f'{not it["incompatible_subscribers"]} | {", ".join(p["node"] for p in it["other_publishers"]) or "none"} |')
        L += ['', '### Services (presence and type only; never called)', '',
              '| service | granted in | type | servers | definition |', '|---|---|---|---|---|']
        for it in ros.get('service_checks', []):
            L.append(f'| `{it["service"]}` | {it["granted_in"]} | {it["advertised_types"] or "**absent**"} | '
                     f'{", ".join(it["servers"]) or "-"} | {it["definition"]["status"]} |')
        L += ['', '### SRM / BSM and other V2X payloads', '']
        for t, s in samp.items():
            if s.get('mode') == 'text':
                p = s.get('payload', {})
                L += [f'- `{t}`: {s.get("count", 0)} msgs, {s.get("rate_hz")} Hz, JSON ok {p.get("json_ok")}, '
                      f'errors {p.get("json_errors")}, station ids {p.get("station_ids")}, responseType '
                      f'{p.get("response_types")}, J2735 offset ms {p.get("j2735_dsecond_offset_ms", {}).get("median")}, '
                      f'samples `{s.get("samples_file")}`']
        L += ['', '### Velocity limit, stop gate, diagnostics (context)', '']
        for t in ('/planning/scenario_planning/max_velocity', '/planning/scenario_planning/max_velocity_candidates',
                  '/control/vehicle_cmd_gate/is_stopped', '/diagnostics'):
            s = samp.get(t, {})
            L.append(f'- `{t}`: {s.get("count")} msgs, {s.get("rate_hz")} Hz, samples `{s.get("samples_file")}`')
    L += ['', 'Full data: `report.json`; recorded messages: `samples/`. Offline next step on the development '
          'machine: feed `samples/v2x_srm.jsonl` / `samples/v2x_bsm.jsonl` to `srm_adapter` / `bsm_adapter`.', '']
    with open(os.path.join(args.out, 'report.md'), 'w') as stream:
        stream.write('\n'.join(L))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out-dir', default=None, help='report directory (default ~/ey_vehicle_inspection_<UTC>)')
    ap.add_argument('--autoware-ws', default=None, help='Autoware workspace root (for Git commits)')
    ap.add_argument('--window-s', type=float, default=30., help='subscription window, 5-300 s (default 30)')
    ap.add_argument('--discovery-s', type=float, default=5., help='graph discovery wait, 1-60 s (default 5)')
    ap.add_argument('--max-samples', type=int, default=50, help='SRM/BSM payloads kept per topic (default 50)')
    ap.add_argument('--max-repos', type=int, default=400)
    ap.add_argument('--max-runtime-s', type=int, default=600, help='hard stop; a partial report is written')
    ap.add_argument('--host-only', action='store_true', help='no ROS participant: environment, files, clock only')
    args = ap.parse_args()
    if not (5 <= args.window_s <= 300 and 1 <= args.discovery_s <= 60 and 1 <= args.max_samples <= 1000):
        ap.error('window 5-300 s, discovery 1-60 s, max-samples 1-1000')
    started = utc_now()
    args.out = os.path.abspath(os.path.expanduser(
        args.out_dir or f'~/ey_vehicle_inspection_{started.strftime("%Y%m%dT%H%M%SZ")}'))
    os.makedirs(args.out, exist_ok=False)   # never overwrite an earlier report
    rep = Report()

    def stop(signum, _frame):
        raise TimeoutError('max runtime reached' if signum == signal.SIGALRM else 'interrupted')
    signal.signal(signal.SIGALRM, stop)
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    signal.alarm(args.max_runtime_s)
    aborted = None
    try:
        print(f'[inspect] host and software (read-only) -> {args.out}', flush=True)
        inspect_host(rep, args)
        if args.host_only:
            rep.miss('ROS graph, QoS, samples', '--host-only: not collected')
        else:
            print('[inspect] joining the ROS graph as a passive observer ...', flush=True)
            inspect_ros(rep, args)
    except TimeoutError as exc:
        aborted = str(exc)
    except Exception as exc:  # noqa: BLE001 - always write what was collected
        aborted = f'error: {type(exc).__name__}: {exc}'
    finally:
        signal.alarm(0)
        write_report(rep, args, started, aborted)
    print(f'[inspect] report: {os.path.join(args.out, "report.md")}  '
          f'(missing evidence: {len(rep.missing)}, attention: {len(rep.attention)})', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
