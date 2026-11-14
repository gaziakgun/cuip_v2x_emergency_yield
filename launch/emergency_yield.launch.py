from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import os
import yaml


def nodes(context):
    params_file = LaunchConfiguration('params_file').perform(context)
    with open(params_file) as stream:
        params = yaml.safe_load(stream)['/**']['ros__parameters']
    configured = params.get('pull_over', {}).get('enabled', params.get('pull_over.enabled', False))
    override = LaunchConfiguration('pull_over_enabled').perform(context)
    if override not in ('', 'true', 'false'):
        raise ValueError('pull_over_enabled must be true or false')
    enabled = override == 'true' if override else configured
    native_config=params.get('native_pull_over', {})
    native=LaunchConfiguration('native_pull_over_enabled').perform(context)
    dry_run=LaunchConfiguration('native_pull_over_dry_run').perform(context)
    if native not in ('','true','false') or dry_run not in ('','true','false'):
        raise ValueError('native pull-over overrides must be true or false')
    native = native=='true' if native else native_config.get('enabled',params.get('native_pull_over.enabled',False))
    dry_run = dry_run=='true' if dry_run else native_config.get('dry_run',params.get('native_pull_over.dry_run',True))
    observer = LaunchConfiguration('start_map_observer').perform(context)
    if any(type(v) is not bool for v in (enabled,native,dry_run)) or observer not in ('true', 'false'):
        raise ValueError('enabled and start_map_observer must be booleans')
    result = []
    if enabled or native or observer == 'true':
        result.append(Node(package='cuip_v2x_emergency_yield', executable='map_observer',
                           output='screen', parameters=[{'use_sim_time': ParameterValue(
                               LaunchConfiguration('use_sim_time'), value_type=bool)}]))
    result.append(Node(package='cuip_v2x_emergency_yield', executable='emergency_yield', output='screen',
        parameters=[params_file, {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                                  'execute_actions': ParameterValue(LaunchConfiguration('execute_actions'), value_type=bool),
                                  'pull_over.enabled': enabled,
                                  'native_pull_over.enabled': native,
                                  'native_pull_over.dry_run': dry_run}]))
    return result


def generate_launch_description():
    config = os.path.join(get_package_share_directory('cuip_v2x_emergency_yield'),
                          'config', 'emergency_yield.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=config),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('execute_actions', default_value='false'),
        DeclareLaunchArgument('pull_over_enabled', default_value='',
                             description='Override pull_over.enabled; empty uses params_file'),
        DeclareLaunchArgument('native_pull_over_enabled', default_value='',
                             description='Native lifecycle; empty respects default-disabled YAML'),
        DeclareLaunchArgument('native_pull_over_dry_run', default_value='',
                             description='No routing/stop/resume effects; empty respects default-true YAML'),
        DeclareLaunchArgument('start_map_observer', default_value='false',
                             description='Optional map diagnostics; not required by the distance policy'),
        OpaqueFunction(function=nodes),
    ])
