"""Architecture C stop-only entry point (ARCH_C.md). EXPERIMENTAL.

REQUIRES VEHICLE TEAM REVIEW — not deployable until approved.

  ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=<128..232> \\
  ros2 launch cuip_v2x_emergency_yield vehicle_hil_stop_only.launch.py \\
      authorize_hil:=vehicle_hil_stop_only vehicle_model:=<model>

Starts the coordinator and its supervisor (two processes) with
config/vehicle_hil_stop_only.yaml. The operator/injector is the third process
(hil_test_station), started separately. Refuses before starting anything unless
authorize_hil equals vehicle_hil_stop_only and the profile's invariants hold
(deployment.vehicle_hil_refusal); the node and the supervisor check them again at start.

bench_h2_override_mps:=<v> (bench only): runs the moving-vehicle fault campaign with the H2
speed lock raised to <v>; written to a temporary copy of the profile with
h2.bench_override true, which the node, the supervisor and this launch refuse outside an
isolated bench domain. The reviewed profile file is never changed.

bench_status_detail:=true (bench only): also publishes the detailed coordinator status on
/v2x/emergency_yield/status_detail (1 Hz or on change; status_split.py), likewise through a
temporary copy; refused outside an isolated bench domain.
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml

PROFILE = 'vehicle_hil_stop_only'
CONFIG = 'vehicle_hil_stop_only.yaml'
GROUPS = ('watchdog', 'native_pull_over', 'pull_over', 'move_over', 'multilane', 'oncoming', 'pullover',
          'arming', 'h2', 'context_alarm', 'status', 'dbw_interlock')


def flatten(params):
    flat = dict(params)
    for group in GROUPS:
        for key, value in (params.get(group) or {}).items():
            flat[f'{group}.{key}'] = value
    return flat


def refusal(authorize_hil, environ, params):
    """Text if this launch must not start anything, else ''."""
    from cuip_v2x_emergency_yield.deployment import deployment_profile_refusal, VEHICLE_HIL_REVIEW_NOTE
    if authorize_hil != PROFILE:
        return (f'{PROFILE} commands a command gate: add authorize_hil:={PROFILE} '
                f'(got {authorize_hil!r}). {VEHICLE_HIL_REVIEW_NOTE}. Nothing was started.')
    if params.get('deployment_profile') != PROFILE or params.get('execute_actions') is not True \
            or params.get('use_sim_time') is not False:
        return f'{CONFIG}: deployment_profile, execute_actions or use_sim_time changed. Nothing was started.'
    text = deployment_profile_refusal(flatten(params), environ)
    return text + ' Nothing was started.' if text else ''


def include(context):
    share = get_package_share_directory('cuip_v2x_emergency_yield')
    path = os.path.join(share, 'config', CONFIG)
    with open(path) as stream:
        doc = yaml.safe_load(stream)
    params = doc['/**']['ros__parameters']
    override = LaunchConfiguration('bench_h2_override_mps').perform(context).strip()
    notes = []
    detail = LaunchConfiguration('bench_status_detail').perform(context).strip().lower() in ('1', 'true', 'yes')
    if detail:
        params.setdefault('status', {}).update(detail_enabled=True)
        notes.append('BENCH DETAILED STATUS on (isolated bench only)')
    if override:
        params.setdefault('h2', {}).update(max_speed_mps=float(override), bench_override=True)
        notes.append(f'BENCH H2 OVERRIDE {float(override):g} m/s (isolated bench only)')
    text = refusal(LaunchConfiguration('authorize_hil').perform(context), os.environ, params)
    if text:
        raise ValueError(text)
    if override or detail:
        handle = tempfile.NamedTemporaryFile('w', prefix='vehicle_hil_bench_', suffix='.yaml', delete=False)
        with handle:
            yaml.safe_dump(doc, handle)
        path = handle.name
    return [
        LogInfo(msg=f'VEHICLE HIL STOP-ONLY (REQUIRES VEHICLE TEAM REVIEW): set_stop only, isolated domain '
                    f'{os.environ.get("ROS_DOMAIN_ID")}, {path}. {" ".join(notes)}'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'emergency_yield.launch.py')),
            launch_arguments=dict(
                params_file=path, use_sim_time='false', execute_actions='true',
                deployment_profile=PROFILE, authorize_active=PROFILE,
                vehicle_model=LaunchConfiguration('vehicle_model'),
                vehicle_info_file=LaunchConfiguration('vehicle_info_file'),
                start_map_observer='false').items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('authorize_hil', default_value='', description=f'must equal {PROFILE}'),
        DeclareLaunchArgument('vehicle_model', default_value=''),
        DeclareLaunchArgument('vehicle_info_file', default_value=''),
        DeclareLaunchArgument('bench_h2_override_mps', default_value='',
                              description='bench only: raise the H2 lock for the moving fault campaign'),
        DeclareLaunchArgument('bench_status_detail', default_value='false',
                              description='bench only: also publish the detailed coordinator status at 1 Hz'),
        OpaqueFunction(function=include),
    ])
