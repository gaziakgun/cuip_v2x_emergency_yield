"""SHADOW-only hypothetical decision evaluation (2026-12-11).

Purpose: with the physical vehicle parked in MANUAL, the real coordinator stays IDLE
("autonomous control not active"), so its recommendation logic past that gate cannot be
observed. This module runs a SECOND, isolated instance of the coordinator's own decision
logic beside the real one and reports its result separately, under
``status['hypothetical_evaluation']``. Nothing here is a new algorithm:

* the in-lane decision is a pristine deep copy of the node's own policy object (same
  class, same configuration), stepped with the same ``Observation`` type;
* the classifier focus/trigger/clear come from the same pure ``arbitrate`` over the
  same per-tick classifier entries the real coordinator computed;
* the SRM-timeout hold is a second ``SrmHoldPolicy`` with the node's configuration,
  fed by the same ``classify``.

What is ASSUMED (``ASSUMED``, reported in every status) and nothing else: autonomous
control is active; a hypothetical own stop is accepted and held, so the measured
standstill of the parked vehicle counts as standstill under that stop; the resume
preconditions that need an engaged vehicle hold. A hypothetical ``release_stop`` is
therefore never evidence that a physical release would be safe
(``release_verified`` is always false).

Read-only towards the real coordinator: the node is reached only through ``ReadOnlyNode``
(any attribute assignment raises); the real observation is copied; the real tracker is
estimated on a private copy; only side-effect-free node methods and read-only graph
queries are called. The observed operation mode is never changed, spoofed or republished.

No path to any vehicle interface: this module holds no publisher, client, service or
adapter reference and only returns a dict. It is allowed only in the dedicated test
profile of the isolated vehicle-shadow replica (``startup_refusal``): passive shadow
profile, dedicated synthetic observation topics, localhost only without a custom DDS
configuration, and ROS_DOMAIN_ID equal to the declared replica domain (192 on XM1) in
the reserved test range. While running, it is available only while every vehicle-context
input comes from the single declared replica mirror node and no vehicle-control service
exists in the graph (``isolation_error``). Anything else fails closed: the evaluation
reports unavailable, resets, and recommends nothing.
"""
from collections import deque
import copy
import math
import os
import re
import time

from .response_arbiter import arbitrate
from .srm_hold import SrmHoldPolicy, classify as classify_ambulance

ENABLE = 'shadow_evaluation.hypothetical_autonomy'
SOURCE_NODE = 'shadow_evaluation.context_source_node'
REPLICA_DOMAIN = 'shadow_evaluation.replica_domain'
DEFAULTS = {ENABLE: False, SOURCE_NODE: '', REPLICA_DOMAIN: -1}
RESERVED_DOMAINS = (128, 232)
OPERATIONAL_OBSERVATIONS = ('/v2x/srm', '/v2x/bsm')
NODE_NAME = re.compile(r'[A-Za-z][A-Za-z0-9_]*')
SCOPE = 'SHADOW replica-domain hypothetical evaluation; never executed'
ASSUMED = dict(
    autonomous_control='ASSUMED: autonomous control active (decision input only; the observed operation mode '
                       'is reported unchanged in actual_operation_mode)',
    stop_acceptance='ASSUMED: a hypothetical own moderate stop is accepted and held by the vehicle command gate '
                    '(no stop was requested; the real gate was not involved)',
    standstill='ASSUMED: the measured standstill of the parked vehicle counts as standstill under that stop',
    resume_readiness='ASSUMED: autonomous trajectory and operator resume confirmation; only the real route and '
                     'localization are checked',
)
ASSUMPTIONS = tuple(ASSUMED.values())
RELEASE_MEANING = ('HYPOTHETICAL ONLY: a release_stop here is the decision logic, not verified physical release '
                   'safety (trajectory, operator confirmation and the real stop gate were not checked)')
# Their presence means the graph contains a real vehicle (or something posing as one).
CONTROL_SERVICES = (
    '/control/vehicle_cmd_gate/set_stop', '/api/routing/change_route_points', '/api/routing/change_route',
    '/api/routing/set_route', '/api/routing/set_route_points', '/api/routing/clear_route',
    '/api/operation_mode/change_to_autonomous', '/api/operation_mode/change_to_stop',
    '/planning/mission_planning/manual_lane_change_handler/set_preferred_lane',
)
MODE_NAMES = {0: 'UNKNOWN', 1: 'STOP', 2: 'AUTONOMOUS', 3: 'LOCAL', 4: 'REMOTE'}
STATUS_TOPIC = '/v2x/emergency_yield/status'
GRAPH_PERIOD_S = 1.


def startup_refusal(parameters, environ=None):
    """Diagnostic text if hypothetical evaluation is requested where it is not allowed, else ''."""
    env = os.environ if environ is None else environ
    enabled = parameters.get(ENABLE, False)
    if type(enabled) is not bool:
        return f'{ENABLE} must be a boolean'
    if not enabled:
        return ''
    bad = []
    if parameters.get('deployment_profile') != 'shadow':
        bad.append('deployment_profile must be shadow (active and development profiles cannot use it)')
    if parameters.get('execute_actions') is not False:
        bad.append('execute_actions must be false')
    for key in ('srm_topic', 'bsm_topic'):
        if parameters.get(key, OPERATIONAL_OBSERVATIONS[0]) in OPERATIONAL_OBSERVATIONS:
            bad.append(f'{key} must be a dedicated synthetic test topic, never {"/".join(OPERATIONAL_OBSERVATIONS)}')
    if env.get('ROS_LOCALHOST_ONLY') != '1':
        bad.append('ROS_LOCALHOST_ONLY must be 1')
    if env.get('CYCLONEDDS_URI'):
        bad.append('CYCLONEDDS_URI must be unset (the vehicle DDS configuration is not allowed)')
    replica = parameters.get(REPLICA_DOMAIN, -1)
    if type(replica) is not int or not RESERVED_DOMAINS[0] <= replica <= RESERVED_DOMAINS[1]:
        bad.append(f'{REPLICA_DOMAIN} must be the reserved replica test domain (XM1: 192)')
    domain = env.get('ROS_DOMAIN_ID', '')
    if not (domain.isdigit() and int(domain) == replica):
        bad.append(f'ROS_DOMAIN_ID must equal {REPLICA_DOMAIN} {replica} (found {domain or "unset"}); '
                   'never an operational domain')
    source = parameters.get(SOURCE_NODE, '')
    if type(source) is not str or not NODE_NAME.fullmatch(source):
        bad.append(f'{SOURCE_NODE} must name the replica context mirror node')
    if not bad:
        return ''
    return ('hypothetical shadow evaluation refuses to start: ' + '; '.join(bad) +
            '. It exists only for the dedicated test profile in the isolated vehicle-shadow replica domain.')


def mode_name(mode):
    return MODE_NAMES.get(getattr(mode, 'mode', None), 'UNAVAILABLE') if mode is not None else 'UNAVAILABLE'


class ReadOnlyNode:
    """Attribute reads pass through to the coordinator; any assignment raises."""
    __slots__ = ('_node',)

    def __init__(self, node):
        object.__setattr__(self, '_node', node)

    def __getattr__(self, name):
        return getattr(object.__getattribute__(self, '_node'), name)

    def __setattr__(self, name, value):
        raise AttributeError(f'hypothetical evaluation must not modify the coordinator ({name})')

    def __delattr__(self, name):
        raise AttributeError(f'hypothetical evaluation must not modify the coordinator ({name})')


class HypotheticalEvaluation:
    """Second, isolated decision instance. Reads the node; never writes to it."""

    def __init__(self, node):
        self.node = ReadOnlyNode(node)
        self.source = node.p[SOURCE_NODE]
        # Pristine copy of the node's own policy, taken before its first step.
        self.template = copy.deepcopy(node.policy)
        self.hold_config = node.srm_hold.c
        self.checked = -math.inf
        self.isolation = 'isolation not yet verified'
        self.transitions = deque(maxlen=24)
        self.recommendations = 0
        self.completed = 0
        self.reset('initial')

    # ------------------------------------------------------------ state
    def reset(self, cause):
        self.policy = copy.deepcopy(self.template)
        self.hold = SrmHoldPolicy(self.hold_config)
        self.gate_held = False      # assumed stop acceptance: held once requested
        self.station = None
        self.prev_focus = None
        self.saved_route_id = None
        self.reset_cause = cause
        self.last = dict(state=self.policy.state, action='none')

    def context_topics(self):
        n = self.node
        topics = set(n.state_topics.values()) | {n.p['ego_topic'], n.p['trajectory_topic']}
        if getattr(n, 'ev_enabled', False):
            topics.add('/map/vector_map')
        return sorted(topics)

    def isolation_error(self):
        """Graph and authority checks; rate limited. Read-only graph queries."""
        now = time.monotonic()
        if now-self.checked < GRAPH_PERIOD_S:
            return self.isolation
        self.checked = now
        n, error = self.node, ''
        a = n.action_authority
        if a.granted or a.execute_actions or a.profile != 'shadow':
            error = 'action authority is not passive shadow'
        elif a.violation_count:
            error = 'refused command attempts recorded (violation_count > 0)'
        if not error:
            services = {name for name, _ in n.get_service_names_and_types()}
            present = sorted(services & set(CONTROL_SERVICES))
            if present:
                error = 'vehicle-control services present in this domain: ' + ', '.join(present)
        if not error:
            for topic in self.context_topics():
                pubs = n.get_publishers_info_by_topic(topic)
                if len(pubs) != 1 or pubs[0].node_name != self.source:
                    names = ', '.join(p.node_name for p in pubs) or 'none'
                    error = f'context {topic} must come only from {self.source} (publishers: {names})'
                    break
        if not error and len(n.get_publishers_info_by_topic(STATUS_TOPIC)) != 1:
            error = 'more than one coordinator status publisher in this domain'
        self.isolation = error
        return error

    def mode_context_error(self):
        """The observed operation mode must be known and current: received from the single
        context publisher of the current session (observe() invalidates it on any publisher
        change or loss) and not in transition. Read-only."""
        n = self.node
        if n.mode is None or n.state_gids.get('mode') is None:
            return 'operation-mode context unavailable or invalidated'
        if n.mode.is_in_transition:
            return 'operation mode in transition'
        return ''

    # ------------------------------------------------------------- step
    def step(self, now, observation):
        """Hypothetical decision for this tick. Never raises; returns the status block."""
        try:
            return self._step(now, observation)
        except Exception as exc:  # noqa: BLE001 - must never affect the real coordinator tick
            self.reset('evaluation error: ' + str(exc))
            return self.status(observation, None, available=False,
                               unavailable='hypothetical evaluation error: ' + str(exc))

    def _step(self, now, real):
        n = self.node
        error = self.isolation_error()
        if error:
            if self.policy.active or self.station is not None:
                self.reset('isolation lost: ' + error)
            return self.status(real, None, available=False, unavailable=error)
        o = copy.copy(real)
        o.autonomous = True                                   # ASSUMED autonomous control
        o.hold_observed = o.stop_accepted = self.gate_held    # ASSUMED stop acceptance
        o.released = not self.gate_held
        o.release_grant = ''
        o.trigger = o.clear = None
        mode_error = self.mode_context_error()
        if mode_error:
            o.valid, o.distance, o.reason = False, math.inf, mode_error
        route_changed = bool(self.policy.active and self.saved_route_id is not None
                             and n.route_id != self.saved_route_id)
        o.context_changed = route_changed
        mono = time.monotonic()
        ev_enabled = bool(getattr(n, 'ev_enabled', False))
        ev = bool(ev_enabled and n.ev_available())
        focus = n.focus_station if ev_enabled else n.p['station_id']
        decision = None
        if ev:
            decision = arbitrate(n.ev.entries, self.policy.active, self.station, n.ev.trigger_config,
                                 self.prev_focus)
            focus = self.station if self.policy.active else decision.focus
            self.prev_focus = decision.focus
        if focus is not None and ev_enabled and focus != n.focus_station:
            # The real observation measures the coordinator's focus station only.
            o.valid, o.distance = False, math.inf
            o.reason = (f'hypothetical focus station {focus} differs from the coordinator focus '
                        f'{n.focus_station}; multi-vehicle hypothetical evaluation is not supported')
        if ev and o.valid:
            o.trigger = bool(decision.trigger) if not self.policy.active else None
            o.clear = bool(decision.clear) if self.policy.active else None
        # SRM-timeout hold, same policy class and configuration, this instance's encounter.
        # The real tracker is estimated on a private copy (estimate() updates diagnostics).
        track = copy.deepcopy(n.tracker).estimate(now)
        srm_fresh = bool(math.isfinite(n.srm_receipt) and mono-n.srm_receipt <= n.p['srm_timeout_s']
                         and track is not None and (not ev_enabled or focus == n.focus_station))
        # observe() sets a finite ego speed only for fresh, finite, base_link localization.
        ego_ok = math.isfinite(real.ego_speed)
        encounter = ('station', self.station if self.station is not None else focus)
        if srm_fresh and ego_ok and not mode_error:
            p, q = n.ego.pose.pose.position, n.ego.pose.pose.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            self.hold.observe(*classify_ambulance(track, p.x, p.y, yaw, n.ego.twist.twist.linear.x,
                                                  self.hold.c.min_opening_mps), now=mono, encounter=encounter)
        hold = self.hold.step(mono, self.policy.active, srm_fresh, encounter=encounter)
        if hold.release and hold.case == 'passed_grace' and not self.release_block() and not mode_error:
            o.release_grant = 'srm_timeout_grace'
        if hold.active and not o.release_grant and not o.valid and not mode_error:
            o.reason = hold.reason
        # ASSUMED resume readiness: only the real route and localization are checked.
        o.resume_ready = bool(o.route_ready and ego_ok and not route_changed and not mode_error)
        was_active = self.policy.active
        action = self.policy.step(now, o)
        if not was_active and self.policy.active:
            self.station = focus
            self.saved_route_id = n.route_id
        if action == 'request_stop':
            self.gate_held = True
        elif action == 'release_stop':
            self.gate_held = False
        if was_active and not self.policy.active:
            self.completed += int(bool(self.policy.resumed))
            self.station = None
            self.saved_route_id = None
            self.gate_held = False
        if action == 'request_stop' and self.last['action'] != 'request_stop':
            self.recommendations += 1
        if (self.policy.state, action) != (self.last['state'], self.last['action']):
            self.transitions.append(dict(ros_time_s=round(now, 3), state=self.policy.state, action=action,
                                         reason=self.policy.reason))
        self.last = dict(state=self.policy.state, action=action)
        return self.status(real, o, available=True, action=action, decision=decision, hold=hold, focus=focus)

    def release_block(self):
        n = self.node
        if not getattr(n, 'ev_enabled', False) or self.station is None:
            return None
        st = n.ev.station(self.station)
        return st.inputs.unreliable if st is not None else None

    # ----------------------------------------------------------- status
    def status(self, real, o, available, unavailable='', action='none', decision=None, hold=None, focus=None):
        n = self.node
        entry = None
        if focus is not None and getattr(n, 'ev_enabled', False):
            entry = next((e for e in n.ev.entries if e.station == focus), None)
        eligible = bool(available and o is not None and o.valid and o.route_ready)
        blockers = [unavailable] if not available else []
        if available and not o.valid:
            blockers.append(o.reason)
        # observe() evaluates the route only with fresh localization.
        if available and not o.route_ready and not o.reason.startswith('localization'):
            blockers.append('mission route not ready')
        why = ('; '.join(blockers) if blockers else
               'eligible: fresh localization, valid route, current operation-mode context and a fresh '
               'emergency-vehicle observation')
        return dict(
            enabled=True, scope=SCOPE, available=available, unavailable_reason=unavailable or None,
            actual_operation_mode=mode_name(n.mode), actual_autonomous_ready=bool(real.autonomous),
            hypothetical_decision_eligible=eligible, eligibility_reason=why,
            assumed=dict(ASSUMED), assumptions=list(ASSUMPTIONS), context_source_node=self.source,
            state=self.policy.state, reason=self.policy.reason,
            recommended_action=action if available else 'none', executed_action='none',
            release_verified=False, release_meaning=RELEASE_MEANING,
            yield_active=self.policy.active, yield_station=self.station, focus_station=focus,
            focus_class=getattr(entry, 'cls', None),
            classifier_trigger=bool(decision.trigger) if decision is not None else None,
            classifier_clear=bool(decision.clear) if decision is not None else None,
            assumed_stop_held=self.gate_held, radius_clearance_confirmed=self.policy.passed,
            normal_driving_resumed_hypothetically=self.policy.resumed,
            release_grant=(o.release_grant or None) if o is not None else None,
            srm_hold=dict(active=hold.active, case=hold.case or None, release=hold.release,
                          reason=hold.reason or None) if hold is not None else None,
            stop_recommendations=self.recommendations, completed_yields=self.completed,
            last_reset=self.reset_cause, transitions=list(self.transitions))
