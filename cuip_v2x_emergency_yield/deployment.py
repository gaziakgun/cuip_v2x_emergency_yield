"""Which runtime capabilities native pull-over EXECUTION depends on, and their state.

This is not a configuration surface. An entry becomes True only by a reviewed
source change after the named evidence exists. While any entry is False, a node
that is asked to execute native pull-over on a vehicle clock refuses to start.
The controlled in-lane stop does not depend on any of these.
"""
import os

# (name, satisfied, evidence or the reason it is not satisfied)
NATIVE_EXECUTION_REQUIREMENTS = (
    ('request_scope_verification', True,
     'NativeBridge.request_scope_verified() binds each request to the encounter; offline regression tests'),
    ('direction_independent_passage', True,
     'passage_evidence() recognises same-direction and head-on passage; offline regression tests'),
    ('sparse_path_validation', True,
     'resample_for_validation() validates native paths up to the source gap limit; offline regression tests'),
    ('goal_planner_refuge_entry', False,
     'Autoware Goal Planner has not yet produced a path that ends inside the selected refuge and passes '
     'the 0.30 m full-footprint check on this stack (last result: refined goal left the refuge)'),
    ('start_planner_forward_return', False,
     'Autoware Start Planner has not yet produced a forward-only return path from the refuge; a reverse '
     'path is rejected by the path validator and is not accepted'),
    ('route_restoration_before_arrived', False,
     'restoring the original route requires the route state to stay SET; the pre-arrival stop that '
     'prevents ARRIVED has not been demonstrated with the real stop gate'),
)


def native_execution_blockers():
    """Unsatisfied requirements as (name, reason) pairs."""
    return [(name, reason) for name, satisfied, reason in NATIVE_EXECUTION_REQUIREMENTS if not satisfied]


def native_execution_requested(parameters):
    """True when the configuration asks for real native routing effects."""
    return bool(parameters['native_pull_over.enabled'] and parameters['execute_actions']
                and not parameters['native_pull_over.dry_run']
                and parameters['native_pull_over.route_actions_enabled'])


def startup_refusal(parameters, simulation_clock):
    """Diagnostic text if this configuration must not start, else ''.

    A simulation clock is allowed to execute so that the missing capabilities
    can be validated in simulation; a vehicle clock is not.
    """
    blockers = native_execution_blockers()
    if not native_execution_requested(parameters) or not blockers or simulation_clock:
        return ''
    return ('native pull-over execution is not available on a vehicle: ' +
            '; '.join(f'[{name}] {reason}' for name, reason in blockers) +
            '. Use the in-lane stop profile (native_pull_over.enabled=false), or keep '
            'native_pull_over.dry_run=true / route_actions_enabled=false for observation.')


# Vehicle deployment profiles (2026-12-10 hardening). Each named profile fixes features that
# must be off whatever its YAML says; the node refuses to start otherwise. The authority over
# vehicle interfaces is separate (action_authority.py) and does not depend on these flags.
SIMULATOR_ONLY_FLAGS = ('simulator.rear_yield.enabled',)
# Classifier pull-over mode authorizes route actions per cycle by simulator attestation
# instead of the startup refusal above, so no vehicle profile may enable it.
NO_VEHICLE_PROFILE_FLAGS = ('pullover.enabled',) + SIMULATOR_ONLY_FLAGS
# The first active physical stage is longitudinal only: stop, hold, verified resume.
LONGITUDINAL_ONLY_OFF = ('native_pull_over.enabled', 'pull_over.enabled', 'move_over.enabled',
                         'move_over.lane_change_enabled', 'multilane.enabled',
                         'oncoming.right_bias_enabled')


# HIL stop-only profile (HIL_VALIDATION.md, "Stop-only validation profile"). It may run only
# in an isolated development DDS environment, never in the operational domain, and it
# consumes only synthetic HIL observation topics from the reserved test station.
HIL_PROFILE = 'hil_stop_only'
HIL_TOPIC_PREFIX = '/v2x_hil/'
HIL_STATION_ID = 0xF0000001          # reserved synthetic test station (4026531841)
HIL_DOMAIN_RANGE = (128, 232)        # operational vehicle domain 5 is outside it
OPERATIONAL_DOMAIN = 5


def hil_isolation_refusal(environ=None):
    """Diagnostic text unless the process runs in an isolated HIL DDS environment, else ''."""
    env = os.environ if environ is None else environ
    bad = []
    if env.get('ROS_LOCALHOST_ONLY') != '1':
        bad.append('ROS_LOCALHOST_ONLY must be 1')
    if env.get('CYCLONEDDS_URI', '').strip():
        bad.append('CYCLONEDDS_URI must be unset (the vehicle configuration joins the vehicle network)')
    if env.get('FASTRTPS_DEFAULT_PROFILES_FILE', '').strip():
        bad.append('FASTRTPS_DEFAULT_PROFILES_FILE must be unset')
    domain = env.get('ROS_DOMAIN_ID', '')
    try:
        number = int(domain)
    except ValueError:
        number = None
    if number is None or number == OPERATIONAL_DOMAIN or not HIL_DOMAIN_RANGE[0] <= number <= HIL_DOMAIN_RANGE[1]:
        bad.append(f'ROS_DOMAIN_ID must be set in [{HIL_DOMAIN_RANGE[0]}, {HIL_DOMAIN_RANGE[1]}] '
                   f'(got {domain!r}; operational domain {OPERATIONAL_DOMAIN} is refused)')
    if not bad:
        return ''
    return (f'deployment profile {HIL_PROFILE!r} refuses to start outside an isolated HIL environment: '
            + '; '.join(bad) + '. See HIL_VALIDATION.md.')


def hil_domain_refusal(domain_id):
    """The DDS domain the process ACTUALLY joined (rclpy context; rclpy.init can override
    ROS_DOMAIN_ID). Text if it is not an isolated HIL domain, else ''."""
    if isinstance(domain_id, bool) or not isinstance(domain_id, int) or domain_id == OPERATIONAL_DOMAIN \
            or not HIL_DOMAIN_RANGE[0] <= domain_id <= HIL_DOMAIN_RANGE[1]:
        return (f'deployment profile {HIL_PROFILE!r} refuses to start: the process joined DDS domain '
                f'{domain_id!r}, not an isolated HIL domain in [{HIL_DOMAIN_RANGE[0]}, {HIL_DOMAIN_RANGE[1]}].')
    return ''


# Architecture C stop-only profile for the vehicle's own DDS domain (ARCH_C.md). EXPERIMENTAL.
VEHICLE_HIL_PROFILE = 'vehicle_hil_stop_only'
VEHICLE_HIL_REVIEW_NOTE = 'REQUIRES VEHICLE TEAM REVIEW — not deployable until approved'
VEHICLE_HIL_STOP_SERVICE = '/control/vehicle_cmd_gate/set_stop'
VEHICLE_HIL_SOURCE = 'cuip_v2x_emergency_yield'
VEHICLE_HIL_WATCHDOG_SOURCE = 'cuip_v2x_emergency_yield_watchdog'
SUPERVISOR_HEARTBEAT_MAX_WINDOW_S = .5
ROS_DOMAIN_ID_MAX = 232
APPROVAL_MODULE = 'cuip_v2x_emergency_yield.vehicle_hil_approval'


def vehicle_hil_approval():
    """The vehicle approval as (approved, domain_id, problem).

    The values live in vehicle_hil_approval.py (data only), which only the separate, reviewed approval
    commit changes (A2_DEPLOYMENT_PLAN.md §1a). Fails closed: a missing or unloadable module, or a value of
    the wrong type, is NOT approved, and ``problem`` says why. ``approved`` True with ``domain_id`` None is
    returned as is: the refusals below refuse every domain for it."""
    import importlib
    try:
        module = importlib.import_module(APPROVAL_MODULE)
    except Exception as exc:     # noqa: BLE001 - any failure to load is not approved
        return False, None, f'approval module {APPROVAL_MODULE} unavailable ({type(exc).__name__}); not approved'
    approved = getattr(module, 'VEHICLE_HIL_APPROVED', None)
    domain = getattr(module, 'APPROVED_DOMAIN_ID', 'missing')
    if type(approved) is not bool:
        return False, None, f'VEHICLE_HIL_APPROVED must be True or False (got {approved!r}); not approved'
    if domain is not None and (type(domain) is not int or not 0 <= domain <= ROS_DOMAIN_ID_MAX):
        return False, None, (f'APPROVED_DOMAIN_ID must be None or an int in [0, {ROS_DOMAIN_ID_MAX}] '
                             f'(got {domain!r}); not approved')
    return approved, domain, ''


def _approved_domain_refusal(domain_id, approved_domain, what):
    if approved_domain is None:
        return (f'deployment profile {VEHICLE_HIL_PROFILE!r} refuses to start: approved without '
                f'APPROVED_DOMAIN_ID (vehicle_hil_approval.py); every domain is refused.')
    if isinstance(domain_id, bool) or not isinstance(domain_id, int) or domain_id != approved_domain:
        return (f'deployment profile {VEHICLE_HIL_PROFILE!r} refuses to start: {what} {domain_id!r} is not the '
                f'approved domain {approved_domain} (vehicle_hil_approval.py).')
    return ''


def _not_approved(text, problem):
    if not text:
        return ''
    text = text.replace(repr(HIL_PROFILE), repr(VEHICLE_HIL_PROFILE)) + f' {VEHICLE_HIL_REVIEW_NOTE}.'
    return text + (f' ({problem})' if problem else '')


def vehicle_hil_isolation_refusal(environ=None):
    """Not approved: the same isolation as hil_stop_only. Approved: ROS_DOMAIN_ID must equal
    APPROVED_DOMAIN_ID (domain match only; any further isolation policy is an open question for the
    vehicle team, H2_REVIEW_PACKAGE.md item 1). Text, else ''."""
    approved, approved_domain, problem = vehicle_hil_approval()
    if approved:
        env = os.environ if environ is None else environ
        raw = env.get('ROS_DOMAIN_ID', '')
        try:
            number = int(raw)
        except ValueError:
            number = None
        return _approved_domain_refusal(number, approved_domain, f'ROS_DOMAIN_ID {raw!r} ->')
    return _not_approved(hil_isolation_refusal(environ), problem)


def vehicle_hil_domain_refusal(domain_id):
    """The DDS domain the process actually joined, by the same rule as vehicle_hil_isolation_refusal."""
    approved, approved_domain, problem = vehicle_hil_approval()
    if approved:
        return _approved_domain_refusal(domain_id, approved_domain, 'the process joined DDS domain')
    return _not_approved(hil_domain_refusal(domain_id), problem)


def vehicle_hil_refusal(parameters, environ=None):
    """Invariants of vehicle_hil_stop_only (ARCH_C.md), else ''. ``parameters``: flat dotted keys."""
    from .hil_safety import ARMING_MAX_WINDOW_S, H2_MAX_SPEED_LIMIT_MPS, DBW_REPORT_MAX_AGE_S, DBW_REPORT_MAX_AGE_LIMIT_S
    isolation = vehicle_hil_isolation_refusal(environ)
    if isolation:
        return isolation
    get = parameters.get
    wrong = [k for k in ('srm_topic', 'bsm_topic') if not str(get(k, '')).startswith(HIL_TOPIC_PREFIX)]
    if list(get('monitored_station_ids', [])) != [HIL_STATION_ID]:
        wrong.append(f'monitored_station_ids (must be [{HIL_STATION_ID}])')
    if get('station_id') != HIL_STATION_ID:
        wrong.append(f'station_id (must be {HIL_STATION_ID})')
    if get('stop_service') != VEHICLE_HIL_STOP_SERVICE:
        wrong.append(f'stop_service (must be {VEHICLE_HIL_STOP_SERVICE})')
    if get('request_source') != VEHICLE_HIL_SOURCE:
        wrong.append(f'request_source (must be {VEHICLE_HIL_SOURCE})')
    if get('watchdog.source', VEHICLE_HIL_WATCHDOG_SOURCE) != VEHICLE_HIL_WATCHDOG_SOURCE:
        wrong.append(f'watchdog.source (must be {VEHICLE_HIL_WATCHDOG_SOURCE})')
    if get('watchdog.enabled') is not True:
        wrong.append('watchdog.enabled (must be true)')
    if get('arming.enabled') is not True:
        wrong.append('arming.enabled (must be true)')
    window = get('arming.window_s')
    if isinstance(window, bool) or not isinstance(window, (int, float)) or not 0 < window <= ARMING_MAX_WINDOW_S:
        wrong.append(f'arming.window_s (must be in (0, {ARMING_MAX_WINDOW_S:g}] s)')
    speed = get('h2.max_speed_mps')
    if isinstance(speed, bool) or not isinstance(speed, (int, float)) or not speed > 0:
        wrong.append('h2.max_speed_mps (must be positive)')
    elif speed > H2_MAX_SPEED_LIMIT_MPS and not (get('h2.bench_override') is True and not hil_isolation_refusal(environ)):
        wrong.append(f'h2.max_speed_mps (must be <= {H2_MAX_SPEED_LIMIT_MPS:g}; a higher value only with '
                     'h2.bench_override in an isolated bench domain)')
    if get('h2.bench_override') is True and hil_isolation_refusal(environ):
        wrong.append('h2.bench_override (isolated bench domains only)')
    if get('watchdog.alarm_on_stop_faults') is not True:
        wrong.append('watchdog.alarm_on_stop_faults (Y1, must be true)')
    hb_window = get('watchdog.supervisor_heartbeat_window_s')
    hb_period = get('watchdog.supervisor_heartbeat_period_s')
    if not all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in (hb_window, hb_period)) \
            or not 0 < hb_period < hb_window <= SUPERVISOR_HEARTBEAT_MAX_WINDOW_S:
        wrong.append('watchdog.supervisor_heartbeat_period_s / _window_s (Y2: 0 < period < window <= '
                     f'{SUPERVISOR_HEARTBEAT_MAX_WINDOW_S:g} s)')
    if get('context_alarm.enabled') is not True:
        wrong.append('context_alarm.enabled (Y6, must be true)')
    if get('status.compact') is not True:
        wrong.append('status.compact (must be true: domain-5 bandwidth budget, PARTICIPANTS_DOMAIN5.md)')
    if get('dbw_interlock.enabled') is not True:
        wrong.append('dbw_interlock.enabled (must be true: H2_TEST_CARD.md P4/A11)')
    age = get(DBW_REPORT_MAX_AGE_S)
    if isinstance(age, bool) or not isinstance(age, (int, float)) or not 0 < age <= DBW_REPORT_MAX_AGE_LIMIT_S:
        wrong.append(f'{DBW_REPORT_MAX_AGE_S} (must be in (0, {DBW_REPORT_MAX_AGE_LIMIT_S:g}] s)')
    ns = get('dbw_interlock.namespace')
    if not isinstance(ns, str) or not ns.startswith('/') or len(ns) < 2:
        wrong.append('dbw_interlock.namespace (an absolute ROS namespace)')
    if get('status.detail_enabled') is True and hil_isolation_refusal(environ):
        wrong.append('status.detail_enabled (isolated bench domains only)')
    if wrong:
        return (f'deployment profile {VEHICLE_HIL_PROFILE!r} refuses to start: ' + ', '.join(wrong)
                + f'. {VEHICLE_HIL_REVIEW_NOTE}. Vehicle profiles are reviewed files; do not override them.')
    return ''


def supervisor_vehicle_hil_refusal(parameters, environ=None):
    """The supervisor's share of the vehicle_hil_stop_only invariants (it does not declare the
    coordinator's input parameters), else ''."""
    from .hil_safety import ARMING_MAX_WINDOW_S, H2_MAX_SPEED_LIMIT_MPS
    isolation = vehicle_hil_isolation_refusal(environ)
    if isolation:
        return isolation
    get = parameters.get
    wrong = []
    if get('watchdog.stop_service') != VEHICLE_HIL_STOP_SERVICE:
        wrong.append(f'watchdog.stop_service (must be {VEHICLE_HIL_STOP_SERVICE})')
    if get('watchdog.source') != VEHICLE_HIL_WATCHDOG_SOURCE:
        wrong.append(f'watchdog.source (must be {VEHICLE_HIL_WATCHDOG_SOURCE})')
    if get('watchdog.alarm_on_stop_faults') is not True:
        wrong.append('watchdog.alarm_on_stop_faults (Y1)')
    period, window = get('watchdog.supervisor_heartbeat_period_s'), get('watchdog.supervisor_heartbeat_window_s')
    if not all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in (period, window)) \
            or not 0 < period < window <= SUPERVISOR_HEARTBEAT_MAX_WINDOW_S:
        wrong.append('watchdog.supervisor_heartbeat_period_s / _window_s (Y2)')
    if get('arming.enabled') is not True or not 0 < get('arming.window_s', 0) <= ARMING_MAX_WINDOW_S:
        wrong.append('arming.enabled / arming.window_s')
    speed = get('h2.max_speed_mps')
    if isinstance(speed, bool) or not isinstance(speed, (int, float)) or not speed > 0 or (
            speed > H2_MAX_SPEED_LIMIT_MPS and not (get('h2.bench_override') is True and not hil_isolation_refusal(environ))):
        wrong.append(f'h2.max_speed_mps (positive, <= {H2_MAX_SPEED_LIMIT_MPS:g} outside an isolated bench)')
    if wrong:
        return (f'deployment profile {VEHICLE_HIL_PROFILE!r} (supervisor) refuses to start: ' + ', '.join(wrong)
                + f'. {VEHICLE_HIL_REVIEW_NOTE}.')
    return ''


def deployment_profile_refusal(parameters, environ=None):
    """Diagnostic text if the named deployment profile's invariants are violated, else ''."""
    profile = parameters.get('deployment_profile', '')
    if parameters.get('hil_trigger_without_autonomous', False) is not False and profile != VEHICLE_HIL_PROFILE:
        return (f'hil_trigger_without_autonomous is allowed only in the {VEHICLE_HIL_PROFILE!r} profile '
                f'(deployment_profile {profile!r}); refusing to start')
    if profile == '':
        return ''
    on = lambda key: parameters.get(key, False) is not False
    bad = [k for k in NO_VEHICLE_PROFILE_FLAGS if on(k)]
    if profile in ('in_lane_stop', HIL_PROFILE, VEHICLE_HIL_PROFILE):
        bad += [k for k in LONGITUDINAL_ONLY_OFF if on(k)]
    if profile == VEHICLE_HIL_PROFILE:
        text = vehicle_hil_refusal(parameters, environ)
        if text:
            return text
    if profile == HIL_PROFILE:
        isolation = hil_isolation_refusal(environ)
        if isolation:
            return isolation
        wrong = [k for k in ('srm_topic', 'bsm_topic')
                 if not str(parameters.get(k, '')).startswith(HIL_TOPIC_PREFIX)]
        if list(parameters.get('monitored_station_ids', [])) != [HIL_STATION_ID]:
            wrong.append(f'monitored_station_ids (must be [{HIL_STATION_ID}])')
        if parameters.get('watchdog.enabled') is not True:
            wrong.append('watchdog.enabled (must be true)')
        if wrong:
            return (f'deployment profile {HIL_PROFILE!r} refuses to start: ' + ', '.join(wrong)
                    + f' (inputs must be synthetic {HIL_TOPIC_PREFIX}* topics from the reserved station). '
                    'Vehicle profiles are reviewed files; do not override them.')
    if profile == 'shadow':
        if parameters['execute_actions'] is not False:
            bad.append('execute_actions')
        if on('native_pull_over.enabled') and (not parameters['native_pull_over.dry_run']
                                               or on('native_pull_over.route_actions_enabled')):
            bad += ['native_pull_over.dry_run (must be true)', 'native_pull_over.route_actions_enabled']
    if not bad:
        return ''
    return (f'deployment profile {profile!r} refuses to start: these must be false here: '
            + ', '.join(sorted(set(bad))) + '. Vehicle profiles are reviewed files; do not override them.')
