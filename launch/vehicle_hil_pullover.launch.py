"""Architecture C PULLOVER entry point: native pull-over to a mapped shoulder and automatic return, DBW ENABLED. EXPERIMENTAL.

REQUIRES VEHICLE TEAM REVIEW — not deployable until approved ('PULLOVER' in APPROVED_STAGE).

  ros2 launch cuip_v2x_emergency_yield vehicle_hil_pullover.launch.py \\
      authorize_hil:=vehicle_hil_pullover vehicle_model:=<model>

Mirrors vehicle_hil_h2b.launch.py with config/vehicle_hil_pullover.yaml: the coordinator and its supervisor (two
processes); the operator/injector (hil_test_station) is started separately. Refuses before starting
anything unless authorize_hil equals vehicle_hil_pullover and the profile's invariants hold
(deployment.vehicle_hil_refusal, PULLOVER rules); the node and the supervisor check them again.
Native pull-over: the map observer is started too (emergency_yield.launch.py, native enabled). Commandable
interfaces STOP, ROUTE, ENGAGE (action_authority.py).
simulation:=true (NOT approved only): the planning-simulator mode (simulation.planning_simulator true; the
planning simulator runs on wall time), any DDS domain but 5, not localhost-only
(deployment.simulation_isolation_refusal), through a temporary copy of the profile. Route / engage requests
also need the planning simulator in the graph (pullover_node.simulation_attested).
Refused in approved mode. bench_status_detail:=true (isolated bench or that simulation only) also publishes
the detailed coordinator status.
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml

PROFILE = 'vehicle_hil_pullover'
CONFIG = 'vehicle_hil_pullover.yaml'
GROUPS = ('watchdog', 'native_pull_over', 'pull_over', 'move_over', 'multilane', 'oncoming', 'pullover',
          'arming', 'h2', 'context_alarm', 'status', 'dbw_interlock', 'simulation', 'ev_classifier')


def flatten(params):
    flat = dict(params)
    for group in GROUPS:
        for key, value in (params.get(group) or {}).items():
            flat[f'{group}.{key}'] = value
    return flat


def refusal(authorize_hil, environ, params, simulation=False):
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
    simulation = LaunchConfiguration('simulation').perform(context).strip().lower() in ('1', 'true', 'yes')
    if simulation:
        params.setdefault('simulation', {}).update(planning_simulator=True)
        notes.append('PLANNING-SIMULATOR MODE (not approved; simulation.planning_simulator true)')
    if detail:
        params.setdefault('status', {}).update(detail_enabled=True)
        notes.append('BENCH DETAILED STATUS on (isolated bench only)')
    text = refusal(LaunchConfiguration('authorize_hil').perform(context), os.environ, params, simulation)
    if text:
        raise ValueError(text)
    if detail or simulation:
        handle = tempfile.NamedTemporaryFile('w', prefix=PROFILE + '_bench_', suffix='.yaml', delete=False)
        with handle:
            yaml.safe_dump(doc, handle)
        path = handle.name
    return [
        LogInfo(msg=f'VEHICLE HIL PULLOVER — DBW ENABLED — vehicle moving (REQUIRES VEHICLE TEAM REVIEW): vehicle_hil_pullover, domain '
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
        DeclareLaunchArgument('simulation', default_value='false',
                              description='NOT approved only: planning-simulator mode (simulation.planning_simulator)'),
        OpaqueFunction(function=include),
    ])
