from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import os
import yaml


PLANNER_PARAMETERS = ('config/planning/scenario_planning/lane_driving/behavior_planning/'
                      'behavior_path_planner/goal_planner/goal_planner.param.yaml')


def limit_files(context):
    """Resolve the read-only vehicle/planner files from installed packages.

    Explicit arguments win. An unresolved file is left unset, so screening
    reports 'vehicle/planner limits unavailable' and stays disabled.
    """
    def share(package, relative):
        try:
            path = os.path.join(get_package_share_directory(package), relative)
        except PackageNotFoundError:
            return ''
        return path if os.path.isfile(path) else ''
    vehicle = LaunchConfiguration('vehicle_info_file').perform(context)
    model = LaunchConfiguration('vehicle_model').perform(context)
    if not vehicle and model:
        vehicle = share(model + '_description', 'config/vehicle_info.param.yaml')
    planner = (LaunchConfiguration('planner_parameters_file').perform(context)
               or share('autoware_launch', PLANNER_PARAMETERS))
    result = {}
    if vehicle:
        result['pull_over.vehicle_info_file'] = vehicle
    if planner:
        result['pull_over.planner_parameters_file'] = planner
    return result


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
    route_actions=LaunchConfiguration('native_pull_over_route_actions').perform(context)
    if native not in ('','true','false') or dry_run not in ('','true','false') or route_actions not in ('','true','false'):
        raise ValueError('native pull-over overrides must be true or false')
    native = native=='true' if native else native_config.get('enabled',params.get('native_pull_over.enabled',False))
    dry_run = dry_run=='true' if dry_run else native_config.get('dry_run',params.get('native_pull_over.dry_run',True))
    route_actions = (route_actions=='true' if route_actions else
                     native_config.get('route_actions_enabled',params.get('native_pull_over.route_actions_enabled',False)))
    observer = LaunchConfiguration('start_map_observer').perform(context)
    if any(type(v) is not bool for v in (enabled,native,dry_run,route_actions)) or observer not in ('true', 'false'):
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
                                  'native_pull_over.dry_run': dry_run,
                                  'native_pull_over.route_actions_enabled': route_actions, **limit_files(context)}]))
    return result


def generate_launch_description():
    config = os.path.join(get_package_share_directory('cuip_v2x_emergency_yield'),
                          'config', 'emergency_yield.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=config),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('vehicle_model', default_value='',
                             description='Autoware vehicle model; reads <vehicle_model>_description vehicle_info'),
        DeclareLaunchArgument('vehicle_info_file', default_value='',
                             description='Explicit vehicle_info.param.yaml; overrides vehicle_model'),
        DeclareLaunchArgument('planner_parameters_file', default_value='',
                             description='Explicit goal_planner.param.yaml; empty uses autoware_launch'),
        DeclareLaunchArgument('execute_actions', default_value='false'),
        DeclareLaunchArgument('pull_over_enabled', default_value='',
                             description='Override pull_over.enabled; empty uses params_file'),
        DeclareLaunchArgument('native_pull_over_enabled', default_value='',
                             description='Native lifecycle; empty respects default-disabled YAML'),
        DeclareLaunchArgument('native_pull_over_route_actions', default_value='',
                             description='Native routing requests; empty respects default-false YAML'),
        DeclareLaunchArgument('native_pull_over_dry_run', default_value='',
                             description='No routing/stop/resume effects; empty respects default-true YAML'),
        DeclareLaunchArgument('start_map_observer', default_value='false',
                             description='Optional map diagnostics; not required by the distance policy'),
        OpaqueFunction(function=nodes),
    ])
