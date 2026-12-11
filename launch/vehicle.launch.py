"""Vehicle deployment entry point. Selects one explicit profile; no simulation options.

  ros2 launch cuip_v2x_emergency_yield vehicle.launch.py profile:=in_lane_stop vehicle_model:=<model>

profile:=in_lane_stop      controlled in-lane stop (config/vehicle_in_lane_stop.yaml)
profile:=native_pull_over  refuge pull-over (config/vehicle_native_pull_over.yaml); the node
                           refuses to start while a required capability is unverified
profile:=ev_classifier     stage 4: in-lane stop with the emergency-vehicle classifier, BSM
                           primary + SRM fallback (config/vehicle_ev_classifier.yaml); the other
                           profiles are SRM-only with the legacy distance radius
"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import os
import yaml

PROFILES = {'in_lane_stop': 'vehicle_in_lane_stop.yaml',
            'native_pull_over': 'vehicle_native_pull_over.yaml',
            'ev_classifier': 'vehicle_ev_classifier.yaml'}


def profile_file(profile):
    if profile not in PROFILES:
        raise ValueError('profile must be one of: ' + ', '.join(sorted(PROFILES)))
    return os.path.join(get_package_share_directory('cuip_v2x_emergency_yield'), 'config', PROFILES[profile])


def include(context):
    profile = LaunchConfiguration('profile').perform(context)
    path = profile_file(profile)
    with open(path) as stream:
        params = yaml.safe_load(stream)['/**']['ros__parameters']
    if params.get('use_sim_time') is not False:
        raise ValueError('a vehicle profile must set use_sim_time: false')
    if type(params.get('execute_actions')) is not bool:
        raise ValueError('a vehicle profile must state execute_actions explicitly')
    native = params.get('native_pull_over', {}).get('enabled') is True
    share = get_package_share_directory('cuip_v2x_emergency_yield')
    return [
        LogInfo(msg=f'Emergency Yield vehicle profile "{profile}": {path}; '
                    f'execute_actions={params["execute_actions"]}; native pull-over={native}'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'emergency_yield.launch.py')),
            launch_arguments=dict(
                params_file=path, use_sim_time='false',
                execute_actions='true' if params['execute_actions'] else 'false',
                vehicle_model=LaunchConfiguration('vehicle_model'),
                vehicle_info_file=LaunchConfiguration('vehicle_info_file'),
                planner_parameters_file=LaunchConfiguration('planner_parameters_file'),
                start_map_observer='true' if native else 'false').items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', description='in_lane_stop, native_pull_over or ev_classifier'),
        DeclareLaunchArgument('vehicle_model', default_value='',
                              description='Autoware vehicle model; reads <vehicle_model>_description vehicle_info'),
        DeclareLaunchArgument('vehicle_info_file', default_value=''),
        DeclareLaunchArgument('planner_parameters_file', default_value=''),
        OpaqueFunction(function=include),
    ])
