"""Isolated HIL stop-only validation entry point (HIL_VALIDATION.md). NOT a vehicle launch.

  ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=<128..232> \\
  ros2 launch cuip_v2x_emergency_yield hil_stop_only.launch.py \\
      authorize_hil:=hil_stop_only vehicle_model:=<model>

Starts the yield node and its watchdog supervisor with config/hil_stop_only.yaml: the
moderate stop is the only granted interface; inputs are synthetic /v2x_hil/* topics of the
reserved station. Refuses before starting anything unless authorize_hil equals
hil_stop_only and the DDS environment is isolated (deployment.hil_isolation_refusal: no
operational domain 5, localhost only, no vehicle DDS configuration). The node and the
supervisor check the same conditions again at start.

Physical motion must be inhibited independently of this software (HIL_VALIDATION.md,
"Independent motion inhibition"); this launch does not and cannot verify that.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml

PROFILE = 'hil_stop_only'
CONFIG = 'hil_stop_only.yaml'


def refusal(authorize_hil, environ, params):
    """Text if this launch must not start anything, else ''."""
    from cuip_v2x_emergency_yield.deployment import deployment_profile_refusal, hil_isolation_refusal
    if authorize_hil != PROFILE:
        return (f'the HIL stop-only profile commands a command gate: add authorize_hil:={PROFILE} '
                f'(got {authorize_hil!r}). Nothing was started.')
    isolation = hil_isolation_refusal(environ)
    if isolation:
        return isolation + ' Nothing was started.'
    if params.get('deployment_profile') != PROFILE or params.get('execute_actions') is not True \
            or params.get('use_sim_time') is not False:
        return f'{CONFIG}: deployment_profile, execute_actions or use_sim_time changed. Nothing was started.'
    flat = dict(params)
    for group in ('watchdog', 'native_pull_over', 'pull_over', 'move_over', 'multilane', 'oncoming', 'pullover'):
        for key, value in (params.get(group) or {}).items():
            flat[f'{group}.{key}'] = value
    text = deployment_profile_refusal(flat, environ)
    return text + ' Nothing was started.' if text else ''


def include(context):
    path = os.path.join(get_package_share_directory('cuip_v2x_emergency_yield'), 'config', CONFIG)
    with open(path) as stream:
        params = yaml.safe_load(stream)['/**']['ros__parameters']
    text = refusal(LaunchConfiguration('authorize_hil').perform(context), os.environ, params)
    if text:
        raise ValueError(text)
    share = get_package_share_directory('cuip_v2x_emergency_yield')
    return [
        LogInfo(msg=f'HIL STOP-ONLY: moderate stop only, isolated domain {os.environ.get("ROS_DOMAIN_ID")}, '
                    f'{path}. Physical motion must be inhibited independently.'),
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
        DeclareLaunchArgument('authorize_hil', default_value='',
                              description=f'must equal {PROFILE}'),
        DeclareLaunchArgument('vehicle_model', default_value='',
                              description='Autoware vehicle model; reads <vehicle_model>_description vehicle_info'),
        DeclareLaunchArgument('vehicle_info_file', default_value=''),
        OpaqueFunction(function=include),
    ])
