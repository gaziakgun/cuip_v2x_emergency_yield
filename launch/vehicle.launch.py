"""Vehicle deployment entry point (DEPLOYMENT.md). Three separated modes; SHADOW is the default.

  # Passive observation (default): nothing is ever sent to the vehicle.
  ros2 launch cuip_v2x_emergency_yield vehicle.launch.py vehicle_model:=<model>
  # Passive native pull-over feasibility (dry-run, read-only):
  ros2 launch cuip_v2x_emergency_yield vehicle.launch.py shadow_of:=native_pull_over vehicle_model:=<model>
  # ACTIVE longitudinal in-lane stop: explicit mode AND matching authorization.
  ros2 launch cuip_v2x_emergency_yield vehicle.launch.py mode:=in_lane_stop \\
      authorize_active:=in_lane_stop vehicle_model:=<model>

mode:=shadow            config/vehicle_shadow.yaml; execute_actions false; no control interface
mode:=in_lane_stop      config/vehicle_in_lane_stop.yaml; stop + velocity limit only, no lateral,
                        lane-change or route command
mode:=native_pull_over  config/vehicle_native_pull_over.yaml; the node refuses to start on a
                        vehicle clock while a capability in deployment.py is unverified

Any missing, unknown or contradictory argument refuses the launch; it never selects an active
mode. There is no parameter-file, execute_actions or use_sim_time argument here, and the
simulation profiles cannot be selected. The development launch emergency_yield.launch.py
refuses to activate a vehicle profile without the same authorization.
"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import os
import yaml

MODES = {'shadow': 'vehicle_shadow.yaml',
         'in_lane_stop': 'vehicle_in_lane_stop.yaml',
         'native_pull_over': 'vehicle_native_pull_over.yaml'}
# shadow_of target -> (file, the deployment_profile that file declares)
SHADOW_OF = {'in_lane_stop': ('vehicle_shadow.yaml', 'shadow'),
             # The reviewed native file, run passive: execute_actions false, dry-run, no route
             # actions, deployment profile shadow (no interface granted to the process).
             'native_pull_over': ('vehicle_native_pull_over.yaml', 'native_pull_over')}


def config_path(name):
    return os.path.join(get_package_share_directory('cuip_v2x_emergency_yield'), 'config', name)


def read_profile(path):
    with open(path) as stream:
        return yaml.safe_load(stream)['/**']['ros__parameters']


def resolve(mode, authorize_active, shadow_of, legacy_profile):
    """(file, overrides for emergency_yield.launch.py, profile the file must declare) or
    ValueError. Pure: tested offline. Never returns an active result by default."""
    if legacy_profile:
        raise ValueError('profile:= is no longer accepted (it started an active profile by name '
                         'alone). Use mode:=shadow (default), or mode:=in_lane_stop '
                         'authorize_active:=in_lane_stop. See DEPLOYMENT.md. Nothing was started.')
    if mode not in MODES:
        raise ValueError('mode must be one of: ' + ', '.join(MODES) + '. Nothing was started.')
    if mode == 'shadow':
        if authorize_active:
            raise ValueError('contradictory arguments: authorize_active given with mode:=shadow. '
                             'Nothing was started.')
        target = shadow_of or 'in_lane_stop'
        if target not in SHADOW_OF:
            raise ValueError('shadow_of must be one of: ' + ', '.join(SHADOW_OF) + '. Nothing was started.')
        name, declared = SHADOW_OF[target]
        overrides = dict(execute_actions='false', deployment_profile='shadow', authorize_active='')
        if target == 'native_pull_over':
            overrides.update(native_pull_over_dry_run='true', native_pull_over_route_actions='false')
        return name, overrides, declared
    if shadow_of:
        raise ValueError(f'contradictory arguments: shadow_of given with active mode:={mode}. '
                         'Nothing was started.')
    if authorize_active != mode:
        raise ValueError(f'mode:={mode} COMMANDS the vehicle and needs explicit authorization: add '
                         f'authorize_active:={mode} (got {authorize_active!r}). Nothing was started.')
    return MODES[mode], dict(execute_actions='true', deployment_profile=mode, authorize_active=mode), mode


def check_profile(params, name, declared, active):
    """The reviewed file must be the one the mode expects, unmodified in its key switches."""
    if params.get('use_sim_time') is not False:
        raise ValueError(f'{name}: a vehicle profile must set use_sim_time: false')
    if type(params.get('execute_actions')) is not bool:
        raise ValueError(f'{name}: a vehicle profile must state execute_actions explicitly')
    if params.get('deployment_profile') != declared:
        raise ValueError(f'{name}: deployment_profile {params.get("deployment_profile")!r}, '
                         f'expected {declared!r}')
    if active and params['execute_actions'] is not True:
        raise ValueError(f'{name}: an active mode needs execute_actions: true in its reviewed file')
    if declared == 'shadow' and params['execute_actions'] is not False:
        raise ValueError(f'{name}: the shadow profile must set execute_actions: false')
    if 'simulator' in params or (params.get('pullover') or {}).get('enabled', False) is not False:
        raise ValueError(f'{name}: simulator-only or classifier pull-over settings in a vehicle profile')


def include(context):
    get = lambda name: LaunchConfiguration(name).perform(context)
    name, overrides, declared = resolve(get('mode'), get('authorize_active'), get('shadow_of'), get('profile'))
    active = overrides['execute_actions'] == 'true'
    path = config_path(name)
    check_profile(read_profile(path), name, declared, active)
    native = read_profile(path).get('native_pull_over', {}).get('enabled') is True
    share = get_package_share_directory('cuip_v2x_emergency_yield')
    return [
        LogInfo(msg=('ACTIVE: commands the vehicle' if active else
                     'SHADOW: passive, nothing is sent to the vehicle') +
                    f'; mode {get("mode")}, deployment profile {overrides["deployment_profile"]}, {path}'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'emergency_yield.launch.py')),
            launch_arguments=dict(
                params_file=path, use_sim_time='false',
                vehicle_model=LaunchConfiguration('vehicle_model'),
                vehicle_info_file=LaunchConfiguration('vehicle_info_file'),
                planner_parameters_file=LaunchConfiguration('planner_parameters_file'),
                start_map_observer='true' if native else 'false', **overrides).items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='shadow',
                              description='shadow (default, passive), in_lane_stop or native_pull_over'),
        DeclareLaunchArgument('authorize_active', default_value='',
                              description='must equal mode for an active mode; empty for shadow'),
        DeclareLaunchArgument('shadow_of', default_value='',
                              description='shadow only: in_lane_stop (default) or native_pull_over'),
        DeclareLaunchArgument('profile', default_value='',
                              description='REMOVED (use mode); any value refuses the launch'),
        DeclareLaunchArgument('vehicle_model', default_value='',
                              description='Autoware vehicle model; reads <vehicle_model>_description vehicle_info'),
        DeclareLaunchArgument('vehicle_info_file', default_value=''),
        DeclareLaunchArgument('planner_parameters_file', default_value=''),
        OpaqueFunction(function=include),
    ])
