"""Process-wide, fail-closed authority over every vehicle-affecting interface.

Vehicle deployment hardening (2026-12-10). One decision, made once at process start
from ``deployment_profile`` and ``execute_actions``, fixes which interfaces this
process may command. It never changes while the process runs: the nodes reject
runtime parameter updates (``reject_parameter_updates``).

For an interface that is not granted, the real ROS client or publisher is never
created. An inert stand-in takes its place. It reports the service's presence from a
read-only graph query, so readiness diagnostics stay meaningful. Any attempt to call
or publish through it is refused, logged and counted as a violation, and DDS is never
touched. Passive behaviour therefore does not depend on the individual feature flags or
call-site checks. Those checks remain in place as a second layer.
"""
from collections import deque
import time

STOP = 'stop'                  # /control/vehicle_cmd_gate/set_stop (set and release)
VELOCITY_LIMIT = 'velocity_limit'  # max_velocity_candidates / clear_velocity_limit
LATERAL = 'lateral'            # behavior_path_planner input/lateral_offset
LANE_CHANGE = 'lane_change'    # manual_lane_change_handler/set_preferred_lane
ROUTE = 'route'                # /api/routing/change_route(_points), set_route, clear_route
ENGAGE = 'engage'              # /api/operation_mode/change_to_autonomous
INTERFACES = frozenset((STOP, VELOCITY_LIMIT, LATERAL, LANE_CHANGE, ROUTE, ENGAGE))

# '' is the development/simulation configuration (cf15811 behaviour: execute_actions
# alone decides). The vehicle profiles are named and grant at most the listed interfaces.
PROFILE_INTERFACES = {
    '': INTERFACES,
    'shadow': frozenset(),
    'in_lane_stop': frozenset((STOP, VELOCITY_LIMIT)),
    # Isolated hardware-in-the-loop validation of the stop mechanism only (HIL_VALIDATION.md):
    # no velocity limit, lateral, routing, pull-over or lane change. deployment.py refuses
    # it outside an isolated HIL DDS environment.
    'hil_stop_only': frozenset((STOP,)),
    # Architecture C (EXPERIMENTAL; REQUIRES VEHICLE TEAM REVIEW, vehicle_hil_approval.py):
    # the coordinator's own moderate-stop source only; no velocity limit, routing or operation mode.
    'vehicle_hil_stop_only': frozenset((STOP,)),
    # H2b (creep-speed braking test, DBW enabled): the same single grant; nothing more.
    'vehicle_hil_h2b': frozenset((STOP,)),
    # H3 (in-lane yield at 6 m/s, automatic release): still the single stop grant.
    'vehicle_hil_h3': frozenset((STOP,)),
    # PULLOVER (native pull-over to a mapped shoulder and automatic return, PULLOVER_SESSION_COMMANDS.md):
    # STOP (own moderate stop: in-lane fallback, hold in the refuge, protective stops), ROUTE (change_route_points
    # to the refuge goal, change_route / clear_route / set_route to restore the original mission) and ENGAGE
    # (change_to_autonomous after the route is restored in the refuge). No VELOCITY_LIMIT (the session map's
    # speed_limit caps the approach), no LATERAL, no LANE_CHANGE. Every ROUTE / ENGAGE request also passes the
    # Arch C gate (arch_c_node.arch_c_route_block).
    'vehicle_hil_pullover': frozenset((STOP, ROUTE, ENGAGE)),
    'native_pull_over': INTERFACES,
}
PROFILES = tuple(PROFILE_INTERFACES)
SHADOW_FACTOR_TOPIC = '/v2x/emergency_yield/shadow/planning_factors'
SHADOW_WALL_TOPIC = '/v2x/emergency_yield/shadow/virtual_wall'


class ActionAuthority:
    def __init__(self, deployment_profile, execute_actions):
        if deployment_profile not in PROFILE_INTERFACES:
            raise ValueError('deployment_profile must be one of: ' +
                             ', '.join(repr(p) for p in PROFILES))
        if type(execute_actions) is not bool:
            raise ValueError('execute_actions must be a boolean')
        if deployment_profile == 'shadow' and execute_actions:
            raise ValueError('contradictory configuration: deployment_profile shadow with '
                             'execute_actions true; refusing to start')
        self.profile = deployment_profile
        self.execute_actions = execute_actions
        self.granted = PROFILE_INTERFACES[deployment_profile] if execute_actions else frozenset()
        self.violations = deque(maxlen=20)
        self.violation_count = 0
        self.logger = None

    @property
    def active(self):
        return bool(self.granted)

    @property
    def execution_mode(self):
        return 'active' if self.granted else 'shadow'

    def permits(self, interface):
        if interface not in INTERFACES:
            raise ValueError('unknown interface '+repr(interface))
        return interface in self.granted

    def denial_reason(self, interface):
        if interface in self.granted:
            return ''
        if not self.execute_actions:
            return 'execute_actions false (passive/shadow)'
        return f'deployment profile {self.profile!r} does not grant {interface}'

    def violation(self, interface, name, detail):
        self.violation_count += 1
        entry = dict(interface=interface, name=name, detail=detail, wall_time=round(time.time(), 3))
        self.violations.append(entry)
        if self.logger is not None:
            self.logger.error(f'REFUSED {interface} command on {name}: {self.denial_reason(interface)} '
                              f'({detail}); nothing was sent')

    def as_dict(self):
        return dict(deployment_profile=self.profile or None, execution_mode=self.execution_mode,
                    execute_actions=self.execute_actions, granted=sorted(self.granted),
                    violation_count=self.violation_count, violations=list(self.violations))


class NeverFuture:
    """Returned for a refused call: never completes, so no response is ever trusted."""
    refused = True

    def done(self):
        return False

    def cancelled(self):
        return False

    def result(self):
        return None

    def exception(self):
        return None

    def add_done_callback(self, callback):
        pass

    def cancel(self):
        return True


class ShadowClient:
    """Stand-in for a service client of an interface this process may not command."""
    GRAPH_PERIOD_S = 1.

    def __init__(self, node, authority, interface, srv_type, name):
        self.node, self.authority, self.interface = node, authority, interface
        self.srv_type, self.srv_name = srv_type, name
        self._checked, self._present = -float('inf'), False

    def service_is_ready(self):
        """Read-only: whether a server for this name is in the graph."""
        now = time.monotonic()
        if now-self._checked >= self.GRAPH_PERIOD_S:
            self._checked = now
            try:
                self._present = any(n == self.srv_name for n, _ in self.node.get_service_names_and_types())
            except Exception:  # noqa: BLE001 - observation only; unknown counts as absent
                self._present = False
        return self._present

    def wait_for_service(self, timeout_sec=None):
        return False

    def call_async(self, request):
        self.authority.violation(self.interface, self.srv_name, 'call_async '+type(request).__name__)
        return NeverFuture()

    def call(self, request, timeout_sec=None):
        self.authority.violation(self.interface, self.srv_name, 'call '+type(request).__name__)
        return None


class ShadowPublisher:
    """Stand-in for a publisher on an interface this process may not command."""

    def __init__(self, authority, interface, topic):
        self.authority, self.interface, self.topic_name = authority, interface, topic

    def publish(self, msg):
        self.authority.violation(self.interface, self.topic_name, 'publish '+type(msg).__name__)

    def get_subscription_count(self):
        return 0


def create_client(node, authority, interface, srv_type, name):
    if authority.permits(interface):
        return node.create_client(srv_type, name)
    return ShadowClient(node, authority, interface, srv_type, name)


def create_publisher(node, authority, interface, msg_type, topic, qos):
    if authority.permits(interface):
        return node.create_publisher(msg_type, topic, qos)
    return ShadowPublisher(authority, interface, topic)


def is_real(endpoint):
    return not isinstance(endpoint, (ShadowClient, ShadowPublisher))


def reject_parameter_updates(node, what):
    """Parameters are read once at start. Refuse every later change, so a process
    cannot be turned into a different controller (or appear to be) by `ros2 param set`."""
    from rcl_interfaces.msg import SetParametersResult

    def refuse(params):
        names = ', '.join(p.name for p in params)
        node.get_logger().error(f'runtime parameter change refused ({names}): {what} reads its '
                                'parameters once at start; restart with a reviewed profile')
        return SetParametersResult(successful=False, reason='parameters are fixed after start; restart '
                                   'the node with a reviewed profile')
    node.add_on_set_parameters_callback(refuse)
    return refuse
