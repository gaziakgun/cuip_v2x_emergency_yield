from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessStart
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
    watchdog = watchdog_settings(params)
    profile = active_authorization(context, params)
    common = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
              'execute_actions': ParameterValue(LaunchConfiguration('execute_actions'), value_type=bool),
              'deployment_profile': profile}
    # Watchdog: the yield node is respawned after a crash; the supervisor starts first
    # (the yield node is started once, when the supervisor process has started) and is
    # independent of the yield node's restarts (yield_supervisor.py, README "Yield node
    # watchdog"). Both respawn only after watchdog.respawn_delay_s, which must exceed the
    # DDS participant lease: a SIGKILLed process stays in the other nodes' graph until
    # its lease expires, and a new node with the same name inside that window makes
    # Autoware's duplicated_node_checker report ERROR -> MRM (seen in sim with 2 s).
    yield_node = Node(package='cuip_v2x_emergency_yield', executable='emergency_yield', output='screen',
        respawn=watchdog['enabled'], respawn_delay=watchdog['respawn_delay_s'],
        parameters=[params_file, dict(common, **{'pull_over.enabled': enabled,
                                  'native_pull_over.enabled': native,
                                  'native_pull_over.dry_run': dry_run,
                                  'native_pull_over.route_actions_enabled': route_actions, **limit_files(context)})])
    if not watchdog['enabled']:
        result.append(yield_node)
        return result
    supervisor = Node(package='cuip_v2x_emergency_yield', executable='yield_supervisor', output='screen',
                      respawn=True, respawn_delay=watchdog['respawn_delay_s'],
                      parameters=[params_file, common])
    result.append(supervisor)
    result.append(RegisterEventHandler(OnProcessStart(target_action=supervisor, on_start=[yield_node],
                                                      handle_once=True)))
    return result


def active_authorization(context, params):
    """Effective deployment profile. A named vehicle profile becomes active only with
    authorize_active equal to it (vehicle.launch.py passes it): a params-file path typed into
    this development launch cannot activate a vehicle profile by accident."""
    override = LaunchConfiguration('deployment_profile').perform(context)
    profile = override or params.get('deployment_profile', '')
    if type(profile) is not str:
        raise ValueError('deployment_profile must be a string')
    execute = LaunchConfiguration('execute_actions').perform(context)
    if execute not in ('true', 'false'):
        raise ValueError('execute_actions must be true or false')
    authorized = LaunchConfiguration('authorize_active').perform(context)
    if profile and execute == 'true' and authorized != profile:
        raise ValueError(f'deployment profile {profile!r} would command the vehicle: start it with '
                         f'vehicle.launch.py mode:={profile} authorize_active:={profile}. Nothing was started.')
    return profile


def watchdog_settings(params):
    """watchdog.enabled (default true) and watchdog.respawn_delay_s (default 12 s) from the
    parameter file (nested or dotted keys)."""
    nested = params.get('watchdog', {}) or {}
    enabled = nested.get('enabled', params.get('watchdog.enabled', True))
    delay = nested.get('respawn_delay_s', params.get('watchdog.respawn_delay_s', 12.))
    if type(enabled) is not bool:
        raise ValueError('watchdog.enabled must be a boolean')
    if type(delay) not in (int, float) or not 0. <= delay <= 30.:
        raise ValueError('watchdog.respawn_delay_s must be in [0, 30] s')
    return dict(enabled=enabled, respawn_delay_s=float(delay))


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
        DeclareLaunchArgument('deployment_profile', default_value='',
                             description='Override the params file deployment_profile (vehicle.launch.py)'),
        DeclareLaunchArgument('authorize_active', default_value='',
                             description='Required, equal to the deployment profile, to activate a '
                                         'vehicle profile (use vehicle.launch.py)'),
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
