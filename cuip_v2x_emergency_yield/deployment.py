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
# The stage this profile is approved for. A future H2b or H3 profile must require its OWN stage value
# ('H2b', 'H3'), so that an H2 approval can never start it, and vice versa.
VEHICLE_HIL_STAGE = 'H2'
# H2b (creep-speed braking test, DBW ENABLED, Autoware-driven; H2B_SESSION_COMMANDS.md): its own profile and its
# own stage. Each approved-mode profile accepts exactly its stage (no cross-use): an H2 approval never starts
# vehicle_hil_h2b and an H2b approval never starts vehicle_hil_stop_only.
VEHICLE_HIL_H2B_PROFILE = 'vehicle_hil_h2b'
VEHICLE_HIL_H2B_STAGE = 'H2b'
VEHICLE_HIL_STAGES = {VEHICLE_HIL_PROFILE: VEHICLE_HIL_STAGE, VEHICLE_HIL_H2B_PROFILE: VEHICLE_HIL_H2B_STAGE}
VEHICLE_HIL_PROFILES = tuple(VEHICLE_HIL_STAGES)
# The approval file's fields, in order, and the type each must have when set (vehicle_hil_approval.py).
APPROVAL_FIELDS = ('VEHICLE_HIL_APPROVED', 'APPROVED_DOMAIN_ID', 'APPROVED_STAGE', 'APPROVED_UNTIL',
                   'APPROVED_HOSTNAME', 'APPROVED_MACHINE_ID_SHA256', 'APPROVED_CYCLONEDDS_SHA256')
# Clock plausibility. The approval commit cannot be older than this reviewed code, so a UTC date before
# CLOCK_NOT_BEFORE means the clock is wrong. A date more than CLOCK_MAX_DAYS_AFTER_UNTIL after
# APPROVED_UNTIL is also treated as a wrong clock, not as a mere expiry.
CLOCK_NOT_BEFORE = '2026-12-19'
CLOCK_MAX_DAYS_AFTER_UNTIL = 365
REQUIRED_RMW = 'rmw_cyclonedds_cpp'
MACHINE_ID_PATH = '/etc/machine-id'
# XM1's CycloneDDS configuration as reported by the vehicle team (read-only, 2026-12-19). It is used only
# for a readable hint when the found configuration does not match an approval whose hash equals this
# reference's hash. The approval itself is the hash, never this text.
XM1_CYCLONEDDS_REFERENCE = (
    '<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="enp3s0f3"/></Interfaces>'
    '<FragmentSize>1400B</FragmentSize></General><Internal><SocketSendBufferSize min="64MB" max="64MB"/>'
    '<SocketReceiveBufferSize min="64MB" max="64MB"/></Internal></Domain></CycloneDDS>')


def normalize_cyclonedds_xml(text):
    """The normalization the approval hash is computed on (H2_REVIEW_PACKAGE.md item 1):
    1. every run of whitespace (spaces, tabs, line breaks) becomes one space, and leading and trailing
       whitespace is removed;
    2. then every '> <' (one space between two tags) becomes '><'.
    Nothing else changes: no reordering, no case change, attribute values kept as written."""
    return ' '.join(text.split()).replace('> <', '><')


def cyclonedds_sha256(text):
    """SHA-256 (hex) of the normalized CYCLONEDDS_URI text, UTF-8 encoded."""
    import hashlib
    return hashlib.sha256(normalize_cyclonedds_xml(text).encode('utf-8')).hexdigest()


def machine_id_sha256(content):
    """SHA-256 (hex) of /etc/machine-id's content with ALL whitespace removed, ASCII. On the shell:
    tr -d '[:space:]' < /etc/machine-id | sha256sum"""
    import hashlib
    return hashlib.sha256(''.join(content.split()).encode('ascii')).hexdigest()


def _read_hostname():
    import socket
    return socket.gethostname()


def _read_machine_id():
    with open(MACHINE_ID_PATH) as handle:
        return handle.read()


def _utc_today():
    import datetime
    return datetime.datetime.now(datetime.timezone.utc).date()


def _sha256_hex(value):
    import re
    return isinstance(value, str) and re.fullmatch('[0-9a-f]{64}', value) is not None


def _iso_date(value):
    import datetime
    import re
    if not isinstance(value, str) or not re.fullmatch(r'\d{4}-\d{2}-\d{2}', value):
        return None
    try:
        return datetime.date.fromisoformat(value)
    except ValueError:
        return None


def _field_problem(name, value):
    """Text if ``value`` (not None) has the wrong type for field ``name``, else ''."""
    if name == 'APPROVED_DOMAIN_ID':
        ok = type(value) is int and 0 <= value <= ROS_DOMAIN_ID_MAX
        want = f'an int in [0, {ROS_DOMAIN_ID_MAX}]'
    elif name == 'APPROVED_UNTIL':
        ok, want = _iso_date(value) is not None, 'an ISO date string YYYY-MM-DD (UTC)'
    elif name in ('APPROVED_STAGE', 'APPROVED_HOSTNAME'):
        ok, want = isinstance(value, str) and value.strip() == value and value != '', 'a non-empty string'
    else:
        ok, want = _sha256_hex(value), '64 lowercase hex digits (a SHA-256)'
    return '' if ok else f'{name} must be None or {want} (got {value!r})'


def vehicle_hil_approval():
    """The vehicle approval as (approved, values, problem).

    The values live in vehicle_hil_approval.py (data only), which only the separate, reviewed approval
    commit changes (A2_DEPLOYMENT_PLAN.md §1a). Fails closed: a missing or unloadable module, a missing
    field, or a value of the wrong type is NOT approved: (False, {}, problem). Otherwise ``values`` maps
    every field after VEHICLE_HIL_APPROVED to its value (None where unset). ``approved`` True with a None
    value is returned as is: vehicle_hil_approved_refusal refuses every start for it."""
    import importlib
    try:
        module = importlib.import_module(APPROVAL_MODULE)
    except Exception as exc:     # noqa: BLE001 - any failure to load is not approved
        return False, {}, f'approval module {APPROVAL_MODULE} unavailable ({type(exc).__name__}); not approved'
    missing = [name for name in APPROVAL_FIELDS if not hasattr(module, name)]
    if missing:
        return False, {}, f'approval file lacks {", ".join(missing)}; not approved'
    approved = module.VEHICLE_HIL_APPROVED
    if type(approved) is not bool:
        return False, {}, f'VEHICLE_HIL_APPROVED must be True or False (got {approved!r}); not approved'
    values = {name: getattr(module, name) for name in APPROVAL_FIELDS[1:]}
    wrong = [_field_problem(n, v) for n, v in values.items() if v is not None and _field_problem(n, v)]
    if wrong:
        return False, {}, '; '.join(wrong) + '; not approved'
    return approved, values, ''


def _cyclonedds_hint(found_text, approved_hash):
    """Readable difference for a CYCLONEDDS_URI hash mismatch."""
    import re

    def summary(text):
        pick = {'NetworkInterface': re.findall(r'<NetworkInterface\b[^>]*\bname="([^"]*)"', text),
                'FragmentSize': re.findall(r'<FragmentSize>([^<]*)</FragmentSize>', text),
                'SocketSendBufferSize': re.findall(r'<SocketSendBufferSize\b([^>]*)/?>', text),
                'SocketReceiveBufferSize': re.findall(r'<SocketReceiveBufferSize\b([^>]*)/?>', text)}
        return {k: [' '.join(x.split()).rstrip('/').strip() for x in v] for k, v in pick.items()}
    found = summary(normalize_cyclonedds_xml(found_text))
    if approved_hash == cyclonedds_sha256(XM1_CYCLONEDDS_REFERENCE):
        expected = summary(normalize_cyclonedds_xml(XM1_CYCLONEDDS_REFERENCE))
        diffs = [f'{k} expected {expected[k]} found {found[k]}' for k in expected if expected[k] != found[k]]
        return ('differences from the approved XM1 configuration: ' + ('; '.join(diffs) if diffs else
                'none in NetworkInterface, FragmentSize or socket buffers (another element or attribute differs)'))
    return 'found ' + ', '.join(f'{k} {v}' for k, v in found.items())


_DOMAIN_FROM_ENVIRONMENT = object()


def _vehicle_profile(profile):
    if profile not in VEHICLE_HIL_STAGES:
        raise ValueError(f'not a vehicle HIL profile: {profile!r} (one of {", ".join(VEHICLE_HIL_PROFILES)})')
    return profile


def vehicle_hil_approved_refusal(environ=None, domain_id=_DOMAIN_FROM_ENVIRONMENT, profile=VEHICLE_HIL_PROFILE):
    """Approved mode: every rule (H2_REVIEW_PACKAGE.md item 1), each failure with its own text, joined by ' | ';
    '' if all pass. ``domain_id``: the DDS domain actually joined (None when it could not be read: refused);
    left out, ROS_DOMAIN_ID is checked instead. Callers use it only when vehicle_hil_approval() says approved."""
    profile = _vehicle_profile(profile)
    stage = VEHICLE_HIL_STAGES[profile]
    approved, values, problem = vehicle_hil_approval()
    head = f'deployment profile {profile!r} refuses to start (approved mode): '
    if not approved:
        return head + (problem or 'not approved')
    unset = [name for name, value in values.items() if value is None]
    if unset:
        return head + (f'approved with unset {", ".join(unset)} (vehicle_hil_approval.py); every start is '
                       'refused')
    env = os.environ if environ is None else environ
    bad = []
    # Stage.
    if values['APPROVED_STAGE'] != stage:
        bad.append(f'this profile accepts only APPROVED_STAGE {stage!r} '
                   f'(the approval is for {values["APPROVED_STAGE"]!r})')
    # Clock, then expiry.
    import datetime
    until = _iso_date(values['APPROVED_UNTIL'])
    try:
        today = _utc_today()
    except Exception:     # noqa: BLE001 - no date: not trustworthy
        today = None
    floor = _iso_date(CLOCK_NOT_BEFORE)
    if not isinstance(today, datetime.date):
        bad.append('clock not trustworthy: the UTC date could not be read')
    elif today < floor:
        bad.append(f'clock not trustworthy: UTC date {today} is before {CLOCK_NOT_BEFORE}, the date of the '
                   'reviewed code (the approval cannot be older)')
    elif today > until + datetime.timedelta(days=CLOCK_MAX_DAYS_AFTER_UNTIL):
        bad.append(f'clock not trustworthy: UTC date {today} is more than {CLOCK_MAX_DAYS_AFTER_UNTIL} days '
                   f'after APPROVED_UNTIL {until}')
    elif today > until:
        bad.append(f'approval expired: APPROVED_UNTIL {until}, today (UTC) {today}')
    # Host binding.
    try:
        host = _read_hostname()
    except Exception as exc:     # noqa: BLE001
        host = f'<unreadable: {type(exc).__name__}>'
    if host != values['APPROVED_HOSTNAME']:
        bad.append(f'this approval is for {values["APPROVED_HOSTNAME"]}, running on {host}')
    try:
        machine = machine_id_sha256(_read_machine_id())
    except Exception as exc:     # noqa: BLE001
        machine = None
        bad.append(f'{MACHINE_ID_PATH} unreadable ({type(exc).__name__}); the host cannot be verified')
    if machine is not None and machine != values['APPROVED_MACHINE_ID_SHA256']:
        bad.append(f'this approval is for the machine of {values["APPROVED_HOSTNAME"]} (machine-id sha256 '
                   f'{values["APPROVED_MACHINE_ID_SHA256"][:12]}…), running on {host} (machine-id sha256 '
                   f'{machine[:12]}…)')
    # DDS environment.
    if env.get('ROS_LOCALHOST_ONLY', '').strip() == '1':
        bad.append(f'ROS_LOCALHOST_ONLY=1 refused: domain {values["APPROVED_DOMAIN_ID"]} spans '
                   f'{values["APPROVED_HOSTNAME"]} and the control computer; localhost-only would hide the '
                   'Raptor reports')
    rmw = env.get('RMW_IMPLEMENTATION', '')
    if rmw != REQUIRED_RMW:
        bad.append(f'RMW_IMPLEMENTATION must be exactly {REQUIRED_RMW} (got {rmw!r}'
                   + ('; unset defaults to Fast DDS, which silently ignores CYCLONEDDS_URI)' if not rmw else ')'))
    uri = env.get('CYCLONEDDS_URI', '')
    stripped = uri.strip()
    if not stripped:
        bad.append('CYCLONEDDS_URI is unset or empty; the approval needs the inline CycloneDDS XML')
    elif not stripped.startswith('<'):
        kind = 'a file path or URI' if (stripped.startswith(('/', '.', '~', 'file:')) or '://' in stripped) \
            else 'not inline XML'
        bad.append(f'CYCLONEDDS_URI is {kind} ({stripped[:60]!r}); the approval needs the inline CycloneDDS XML')
    else:
        found = cyclonedds_sha256(uri)
        if found != values['APPROVED_CYCLONEDDS_SHA256']:
            bad.append(f'CYCLONEDDS_URI does not match the approved configuration (normalized sha256 found '
                       f'{found[:12]}…, approved {values["APPROVED_CYCLONEDDS_SHA256"][:12]}…); '
                       + _cyclonedds_hint(uri, values['APPROVED_CYCLONEDDS_SHA256']))
    # Domain.
    want = values['APPROVED_DOMAIN_ID']
    if domain_id is _DOMAIN_FROM_ENVIRONMENT:
        raw = env.get('ROS_DOMAIN_ID', '')
        try:
            number = int(raw)
        except ValueError:
            number = None
        if number != want:
            bad.append(f'ROS_DOMAIN_ID {raw!r} is not the approved domain {want}')
    elif isinstance(domain_id, bool) or not isinstance(domain_id, int) or domain_id != want:
        bad.append(f'the process joined DDS domain {domain_id!r}, not the approved domain {want}')
    return (head + ' | '.join(bad) + ' (vehicle_hil_approval.py; H2_TEST_CARD.md §4a)') if bad else ''


def vehicle_hil_approval_warnings(environ=None):
    """Approved mode only: conditions that are reported but do not refuse a start."""
    approved, _, _ = vehicle_hil_approval()
    env = os.environ if environ is None else environ
    if approved and env.get('FASTRTPS_DEFAULT_PROFILES_FILE', '').strip():
        return ['FASTRTPS_DEFAULT_PROFILES_FILE is set; it has no effect with rmw_cyclonedds_cpp, but check '
                'why it is set on this host']
    return []


def _not_approved(text, problem, profile=VEHICLE_HIL_PROFILE):
    if not text:
        return ''
    text = text.replace(repr(HIL_PROFILE), repr(profile)) + f' {VEHICLE_HIL_REVIEW_NOTE}.'
    return text + (f' ({problem})' if problem else '')


def vehicle_hil_isolation_refusal(environ=None, profile=VEHICLE_HIL_PROFILE):
    """Not approved: the same isolation as hil_stop_only. Approved: every approved-mode rule
    (vehicle_hil_approved_refusal), with ROS_DOMAIN_ID as the domain. Text, else ''."""
    approved, _, problem = vehicle_hil_approval()
    if approved:
        return vehicle_hil_approved_refusal(environ, profile=profile)
    return _not_approved(hil_isolation_refusal(environ), problem, _vehicle_profile(profile))


def vehicle_hil_domain_refusal(domain_id, environ=None, profile=VEHICLE_HIL_PROFILE):
    """The DDS domain the process actually joined, by the same rules as vehicle_hil_isolation_refusal."""
    approved, _, problem = vehicle_hil_approval()
    if approved:
        return vehicle_hil_approved_refusal(environ, domain_id=domain_id, profile=profile)
    return _not_approved(hil_domain_refusal(domain_id), problem, _vehicle_profile(profile))


def _parameters_profile(parameters):
    """The vehicle HIL profile a parameter set names (vehicle_hil_stop_only when it names none)."""
    profile = parameters.get('deployment_profile') or VEHICLE_HIL_PROFILE
    return profile if profile in VEHICLE_HIL_STAGES else VEHICLE_HIL_PROFILE


def vehicle_speed_limit(profile):
    """The highest h2.max_speed_mps a vehicle HIL profile may set outside a bench override."""
    from .hil_safety import H2_MAX_SPEED_LIMIT_MPS, H2B_MAX_SPEED_LIMIT_MPS
    return H2B_MAX_SPEED_LIMIT_MPS if profile == VEHICLE_HIL_H2B_PROFILE else H2_MAX_SPEED_LIMIT_MPS


def _stage_mode_problems(profile, get):
    """The H2 / H2b mode keys each vehicle HIL profile must carry (no cross-use)."""
    from .hil_safety import DBW_REQUIRE, DBW_REQUIRE_DISABLED, DBW_REQUIRE_ENABLED, ARMING_REQUIRE_AUTONOMOUS
    wrong = []
    require = get(DBW_REQUIRE, DBW_REQUIRE_DISABLED)
    if profile == VEHICLE_HIL_H2B_PROFILE:
        if require != DBW_REQUIRE_ENABLED:
            wrong.append(f'{DBW_REQUIRE} (must be {DBW_REQUIRE_ENABLED!r} in H2b)')
        if get(ARMING_REQUIRE_AUTONOMOUS) is not True:
            wrong.append(f'{ARMING_REQUIRE_AUTONOMOUS} (must be true in H2b)')
        if get('hil_trigger_without_autonomous', False) is not False:
            wrong.append('hil_trigger_without_autonomous (must be false in H2b)')
    else:
        if require != DBW_REQUIRE_DISABLED:
            wrong.append(f'{DBW_REQUIRE} (must be {DBW_REQUIRE_DISABLED!r} in H2)')
        if get(ARMING_REQUIRE_AUTONOMOUS, False) is not False:
            wrong.append(f'{ARMING_REQUIRE_AUTONOMOUS} (must be false in H2)')
    return wrong


def vehicle_hil_refusal(parameters, environ=None):
    """Invariants of vehicle_hil_stop_only and vehicle_hil_h2b (ARCH_C.md), else ''. ``parameters``: flat
    dotted keys."""
    from .hil_safety import ARMING_MAX_WINDOW_S, DBW_REPORT_MAX_AGE_S, DBW_REPORT_MAX_AGE_LIMIT_S
    profile = _parameters_profile(parameters)
    limit = vehicle_speed_limit(profile)
    isolation = vehicle_hil_isolation_refusal(environ, profile=profile)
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
    elif speed > limit and not (get('h2.bench_override') is True and not hil_isolation_refusal(environ)):
        wrong.append(f'h2.max_speed_mps (must be <= {limit:g}; a higher value only with '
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
    wrong += _stage_mode_problems(profile, get)
    if wrong:
        return (f'deployment profile {profile!r} refuses to start: ' + ', '.join(wrong)
                + f'. {VEHICLE_HIL_REVIEW_NOTE}. Vehicle profiles are reviewed files; do not override them.')
    return ''


def supervisor_vehicle_hil_refusal(parameters, environ=None):
    """The supervisor's share of the vehicle_hil_stop_only invariants (it does not declare the
    coordinator's input parameters), else ''. Also for vehicle_hil_h2b."""
    from .hil_safety import ARMING_MAX_WINDOW_S
    profile = _parameters_profile(parameters)
    limit = vehicle_speed_limit(profile)
    isolation = vehicle_hil_isolation_refusal(environ, profile=profile)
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
            speed > limit and not (get('h2.bench_override') is True and not hil_isolation_refusal(environ))):
        wrong.append(f'h2.max_speed_mps (positive, <= {limit:g} outside an isolated bench)')
    if wrong:
        return (f'deployment profile {profile!r} (supervisor) refuses to start: ' + ', '.join(wrong)
                + f'. {VEHICLE_HIL_REVIEW_NOTE}.')
    return ''


def deployment_profile_refusal(parameters, environ=None):
    """Diagnostic text if the named deployment profile's invariants are violated, else ''."""
    profile = parameters.get('deployment_profile', '')
    if parameters.get('hil_trigger_without_autonomous', False) is not False and profile != VEHICLE_HIL_PROFILE:
        return (f'hil_trigger_without_autonomous is allowed only in the {VEHICLE_HIL_PROFILE!r} profile '
                f'(deployment_profile {profile!r}); refusing to start')
    from .hil_safety import DBW_REQUIRE, DBW_REQUIRE_DISABLED, ARMING_REQUIRE_AUTONOMOUS
    if profile not in VEHICLE_HIL_PROFILES and (
            parameters.get(DBW_REQUIRE, DBW_REQUIRE_DISABLED) != DBW_REQUIRE_DISABLED
            or parameters.get(ARMING_REQUIRE_AUTONOMOUS, False) is not False):
        return (f'{DBW_REQUIRE} / {ARMING_REQUIRE_AUTONOMOUS} may differ from their defaults only in the '
                f'{VEHICLE_HIL_H2B_PROFILE!r} profile (deployment_profile {profile!r}); refusing to start')
    if profile == '':
        return ''
    on = lambda key: parameters.get(key, False) is not False
    bad = [k for k in NO_VEHICLE_PROFILE_FLAGS if on(k)]
    if profile in ('in_lane_stop', HIL_PROFILE) + VEHICLE_HIL_PROFILES:
        bad += [k for k in LONGITUDINAL_ONLY_OFF if on(k)]
    if profile in VEHICLE_HIL_PROFILES:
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
