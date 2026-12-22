"""Architecture C H2b entry point: creep-speed braking test, DBW ENABLED, Autoware-driven. EXPERIMENTAL.

REQUIRES VEHICLE TEAM REVIEW — not deployable until approved (APPROVED_STAGE 'H2b').

  ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=<128..232> \\
  ros2 launch cuip_v2x_emergency_yield vehicle_hil_h2b.launch.py \\
      authorize_hil:=vehicle_hil_h2b vehicle_model:=<model>

Mirrors vehicle_hil_stop_only.launch.py with config/vehicle_hil_h2b.yaml: the coordinator and its
supervisor (two processes); the operator/injector (hil_test_station) is started separately. Refuses
before starting anything unless authorize_hil equals vehicle_hil_h2b and the profile's invariants
hold (deployment.vehicle_hil_refusal, H2b rules); the node and the supervisor check them again.

There is no bench H2 override here (the H2b lock is 3.5 m/s). bench_status_detail:=true (bench only)
also publishes the detailed coordinator status, through a temporary copy; refused outside an isolated
bench domain.
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml

PROFILE = 'vehicle_hil_h2b'
CONFIG = 'vehicle_hil_h2b.yaml'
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
    notes = []
    detail = LaunchConfiguration('bench_status_detail').perform(context).strip().lower() in ('1', 'true', 'yes')
    if detail:
        params.setdefault('status', {}).update(detail_enabled=True)
        notes.append('BENCH DETAILED STATUS on (isolated bench only)')
    text = refusal(LaunchConfiguration('authorize_hil').perform(context), os.environ, params)
    if text:
        raise ValueError(text)
    if detail:
        handle = tempfile.NamedTemporaryFile('w', prefix='vehicle_hil_h2b_bench_', suffix='.yaml', delete=False)
        with handle:
            yaml.safe_dump(doc, handle)
        path = handle.name
    return [
        LogInfo(msg=f'VEHICLE HIL H2b — DBW ENABLED — vehicle moving (REQUIRES VEHICLE TEAM REVIEW): set_stop only, domain '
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
        DeclareLaunchArgument('bench_status_detail', default_value='false',
                              description='bench only: also publish the detailed coordinator status at 1 Hz'),
        OpaqueFunction(function=include),
    ])
