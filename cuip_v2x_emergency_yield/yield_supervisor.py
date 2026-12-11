"""Watchdog for the yield node (fail-safe if it dies). Minimal on purpose: no classifier,
map or planning logic; it needs only the heartbeat, the moderate-stop interface,
std_srvs and diagnostic_msgs.

- The yield node publishes a heartbeat every control tick (``heartbeat.py``) with its
  mode.
- Heartbeat missing for more than ``watchdog.timeout_s`` (0.5 s) while the last mode
  was protective (every mode except idle / monitoring / inhibited; heartbeat.py):
  request a moderate stop
  under the supervisor's own source (``watchdog.source``), raise the operator alarm
  (latched status topic + ERROR log) and report ERROR on /diagnostics. Missing while
  idle / monitoring / inhibited: no stop, WARN on /diagnostics.
- The supervisor's stop stays until the yield node is back and has adopted the
  situation (its heartbeat is fresh, reports its OWN stop confirmed, and the command
  gate shows the yield node's source, for ``watchdog.adopt_hold_s``), or the operator
  runs ``reset_stop`` (which calls ``~/reset`` here). No timeout.
- Pull-over phases (pulling_over / on_shoulder / returning): the same stop and hold
  in place; the supervisor never drives the ego back to the lane (the Autoware route
  is the temporary refuge route then). The alarm names the operator recovery.
- ``execute_actions`` false: alarm and diagnostics only, never a stop request.
- A supervisor restart finds its own source in the command gate and keeps holding.

Not wired into Autoware's MRM (no Autoware config change); see README "Yield node
watchdog" for a later integration.
"""
from dataclasses import dataclass
import json
import math
import time

from .action_authority import STOP, ActionAuthority, create_client, reject_parameter_updates
from .heartbeat import PROTECTIVE, PULLOVER_MODES, WATCHDOG_DEFAULTS, WATCHDOG_SOURCE, YIELD_SOURCE, decode

OK, WARN, ERROR = 0, 1, 2
LEVEL_NAMES = {OK: 'OK', WARN: 'WARN', ERROR: 'ERROR'}
DIAG_NAME = 'cuip_v2x_emergency_yield: yield node watchdog'


@dataclass(frozen=True)
class WatchdogConfig:
    timeout_s: float = .5
    adopt_hold_s: float = 1.
    execute_actions: bool = True

    def __post_init__(self):
        for name in ('timeout_s', 'adopt_hold_s'):
            v = getattr(self, name)
            if not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0:
                raise ValueError(f'watchdog.{name} must be finite and positive')


class Watchdog:
    """Pure decision logic. Times are monotonic seconds. Feed heartbeats with
    ``heartbeat()``, the command-gate state with ``gate()``, then call ``step()``."""

    def __init__(self, config=WatchdogConfig()):
        self.c = config
        self.last_rx = None             # receipt time of the last valid heartbeat
        self.last = None                # last valid heartbeat (dict)
        self.malformed = 0
        self.pullover_interrupted = False
        self.latched = False            # the supervisor's stop is wanted
        self.latch_reason = ''
        self.latched_at = None
        self.loss_handled = False       # this loss episode was handled (latched / warned / reset)
        self.adopt_since = None
        self.gate_seen = False
        self.gate_own = False           # the watchdog source is in the command gate
        self.gate_yield = False         # the yield node's source is in the command gate
        self.gate_checked = False       # first gate observation evaluated (restart restore)
        self.events = []                # (level, text)
        self.restarts = 0

    # ---- inputs
    def heartbeat(self, now, text):
        d = decode(text)
        if d is None:
            self.malformed += 1
            return
        prev = self.last
        if prev is not None and d.get('pid') != prev.get('pid'):
            self.restarts += 1
            # A new process without a detected gap (faster than the timeout): the
            # old one died in this mode.
            if not self.latched and not self.loss_handled and prev['mode'] in PROTECTIVE:
                self.pullover_interrupted |= prev['mode'] in PULLOVER_MODES
                self._latch(now, f'yield node restarted (pid {prev.get("pid")} -> {d.get("pid")}) '
                                 f'while {prev["mode"]}')
            self.events.append((WARN, f'yield node is back (pid {d.get("pid")}, mode {d["mode"]})'))
        elif prev is not None and self.last_rx is not None and now-self.last_rx > self.c.timeout_s:
            self.events.append((WARN, f'yield node heartbeat back after {now-self.last_rx:.2f} s '
                                      f'(mode {d["mode"]})'))
        self.last, self.last_rx = d, now
        self.loss_handled = False

    def gate(self, requested_sources, source=WATCHDOG_SOURCE, yield_source=YIELD_SOURCE):
        sources = list(requested_sources)
        self.gate_seen = True
        self.gate_own = source in sources
        self.gate_yield = yield_source in sources

    def reset(self, now):
        """Operator reset (``reset_stop``): drop the stop and the alarm; the current loss
        episode does not latch again."""
        was = self.latched
        self.pullover_interrupted = False
        self.latched = False
        self.latch_reason = ''
        self.adopt_since = None
        self.loss_handled = True
        self.events.append((WARN, 'operator reset: watchdog stop released' if was else
                            'operator reset: no watchdog stop was held'))
        return was

    # ---- decision
    def age(self, now):
        return None if self.last_rx is None else now-self.last_rx

    def fresh(self, now):
        return self.last_rx is not None and now-self.last_rx <= self.c.timeout_s

    def _latch(self, now, reason):
        self.latched, self.latch_reason, self.latched_at = True, reason, now
        self.loss_handled = True
        self.adopt_since = None
        self.events.append((ERROR, 'ALARM: '+reason+('; requesting a moderate stop (source '
                                                      f'{WATCHDOG_SOURCE})' if self.c.execute_actions
                                                      else '; execute_actions false: no stop requested')))

    def step(self, now):
        """Returns True (stop wanted), False (release a leftover own stop) or None."""
        if self.gate_seen and not self.gate_checked:
            self.gate_checked = True
            if self.gate_own and not self.latched:
                # Restart of the supervisor while its stop was held: keep holding.
                self._latch(now, 'watchdog stop found in the command gate at supervisor start')
        fresh = self.fresh(now)
        if not fresh and self.last is not None and not self.loss_handled:
            mode = self.last['mode']
            if mode in PROTECTIVE:
                self.pullover_interrupted |= mode in PULLOVER_MODES
                self._latch(now, f'yield node heartbeat missing for {now-self.last_rx:.2f} s; last mode {mode}'
                            + ('; pull-over interrupted: holding in place, no automatic return to the lane; '
                               'operator recovery: README "Watchdog: pull-over"' if mode in PULLOVER_MODES else ''))
            else:
                self.loss_handled = True
                self.events.append((WARN, f'yield node heartbeat missing for {now-self.last_rx:.2f} s; last mode '
                                          f'{mode}: no stop'))
        if self.latched:
            adopted = (fresh and self.last['own_stop'] and self.gate_yield
                       and not self.pullover_interrupted)
            if adopted:
                self.adopt_since = self.adopt_since if self.adopt_since is not None else now
                if now-self.adopt_since >= self.c.adopt_hold_s:
                    self.latched = False
                    self.events.append((WARN, 'yield node is back and holds its own stop (adopted): watchdog '
                                              'stop released; operator recovery: check the scene, then reset_stop'))
            else:
                self.adopt_since = None
        if not self.c.execute_actions:
            return None
        if self.latched:
            return True
        return False if self.gate_own else None

    def level(self, now):
        if self.latched:
            return ERROR, ('stop held: '+self.latch_reason if self.c.execute_actions
                           else 'ALARM (no stop, execute_actions false): '+self.latch_reason)
        if self.last is None:
            return WARN, 'no heartbeat from the yield node yet'
        if not self.fresh(now):
            return WARN, f'yield node heartbeat missing ({self.age(now):.1f} s); last mode {self.last["mode"]}: no stop needed'
        return OK, f'yield node alive, mode {self.last["mode"]}'

    def status(self, now):
        level, message = self.level(now)
        age = self.age(now)
        return dict(level=LEVEL_NAMES[level], message=message, alarm=self.latched,
                    pullover_interrupted=self.pullover_interrupted,
                    stop_wanted=bool(self.latched and self.c.execute_actions), latch_reason=self.latch_reason or None,
                    heartbeat_age_s=round(age, 3) if age is not None else None,
                    last_mode=self.last['mode'] if self.last else None,
                    last_tracks=self.last.get('tracks') if self.last else None,
                    node_pid=self.last.get('pid') if self.last else None,
                    node_own_stop=self.last['own_stop'] if self.last else None,
                    gate_watchdog_source=self.gate_own if self.gate_seen else None,
                    gate_yield_source=self.gate_yield if self.gate_seen else None,
                    restarts_seen=self.restarts, malformed_heartbeats=self.malformed,
                    execute_actions=self.c.execute_actions)


# ------------------------------------------------------------------ ROS node
def terminate(signum, frame):
    """SIGINT/SIGTERM handler: ignore further signals, then leave spin. ros2 launch
    sends SIGINT to the child while a signal to the process group already reached it
    (sim: the second one interrupted destroy_node with a traceback, exit code -2).
    Installed explicitly because a background start may inherit SIGINT as ignored."""
    import signal
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    raise KeyboardInterrupt


def main(args=None):
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from tier4_control_msgs.msg import IsStopped
    from tier4_control_msgs.srv import SetStop

    class YieldSupervisor(Node):
        def __init__(self):
            super().__init__('emergency_yield_supervisor')
            p = {k: self.declare_parameter(k, v).value for k, v in dict(
                execute_actions=False, deployment_profile='',
                **WATCHDOG_DEFAULTS,
                **{'watchdog.yield_source': YIELD_SOURCE,
                   'watchdog.stop_service': '/control/vehicle_cmd_gate/set_stop',
                   'watchdog.stop_status_topic': '/control/vehicle_cmd_gate/is_stopped',
                   'watchdog.status_topic': '/v2x/emergency_yield/supervisor/status',
                   'watchdog.diagnostics_rate_hz': 2.}).items()}
            self.p = p
            # Same fixed, fail-closed authority as the yield node (action_authority.py):
            # without the stop grant the watchdog raises alarms only and has no stop client.
            self.authority = ActionAuthority(p['deployment_profile'], p['execute_actions'])
            self.authority.logger = self.get_logger()
            self.logic = Watchdog(WatchdogConfig(p['watchdog.timeout_s'], p['watchdog.adopt_hold_s'],
                                                 self.authority.permits(STOP)))
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(String, p['watchdog.heartbeat_topic'],
                                     lambda m: self.logic.heartbeat(time.monotonic(), m.data), 10)
            self.create_subscription(IsStopped, p['watchdog.stop_status_topic'], self.on_gate, latched)
            self.status_pub = self.create_publisher(String, p['watchdog.status_topic'], latched)
            self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
            self.client = create_client(self, self.authority, STOP, SetStop, p['watchdog.stop_service'])
            self.create_service(Trigger, '~/reset', self.on_reset)
            self.future = None
            self.last_attempt = -math.inf
            self.request_error = ''
            self.last_status = None
            self.last_status_pub = -math.inf
            self.last_diag = -math.inf
            self.steady = Clock(clock_type=ClockType.STEADY_TIME)
            self.create_timer(.05, self.tick, clock=self.steady)
            self.Msgs = (String, DiagnosticArray, DiagnosticStatus, KeyValue, SetStop)
            self.get_logger().info(
                f'yield node watchdog: heartbeat {p["watchdog.heartbeat_topic"]}, timeout '
                f'{p["watchdog.timeout_s"]:g} s, stop source {p["watchdog.source"]}, execute_actions '
                f'{p["execute_actions"]}, execution mode {self.authority.execution_mode}')
            reject_parameter_updates(self, 'the watchdog supervisor')

        def on_gate(self, msg):
            self.logic.gate(msg.requested_sources, self.p['watchdog.source'], self.p['watchdog.yield_source'])

        def on_reset(self, request, response):
            was = self.logic.reset(time.monotonic())
            response.success = True
            response.message = 'watchdog stop released' if was else 'no watchdog stop held'
            self.tick()
            return response

        def request(self, stop):
            now = time.monotonic()
            if self.future is not None or now-self.last_attempt < 1.:
                return
            if not self.client.service_is_ready():
                self.request_error = 'moderate-stop service unavailable'
                return
            self.last_attempt = now
            req = self.Msgs[4].Request()
            req.stop, req.request_source = stop, self.p['watchdog.source']
            self.future = self.client.call_async(req)
            self.future.add_done_callback(lambda f: self.done(f, stop))

        def done(self, future, stop):
            self.future = None
            try:
                result = future.result()
                self.request_error = '' if result.status.success else \
                    'Autoware rejected the watchdog stop request: '+result.status.message
            except Exception as exc:      # noqa: BLE001 (transport errors are reported, then retried)
                self.request_error = 'watchdog stop request failed: '+str(exc)
            if self.request_error:
                self.get_logger().error(self.request_error)
            else:
                self.get_logger().info(f'watchdog stop {"requested" if stop else "released"} (source '
                                       f'{self.p["watchdog.source"]})')

        def tick(self):
            now = time.monotonic()
            want = self.logic.step(now)
            if want is True and not self.logic.gate_own:
                self.request(True)
            elif want is False and self.logic.gate_own:
                self.request(False)
            for level, text in self.logic.events:
                # Separate call sites: an rclpy logger call site keeps its first severity.
                if level == ERROR:
                    self.get_logger().error(text)
                else:
                    self.get_logger().warn(text)
            self.logic.events.clear()
            status = self.logic.status(now)
            status['stop_request_error'] = self.request_error or None
            status['stop_held_in_gate'] = self.logic.gate_own if self.logic.gate_seen else None
            status['execution_mode'] = self.authority.execution_mode
            status['deployment_profile'] = self.authority.profile or None
            status['action_violations'] = self.authority.violation_count
            key = {k: v for k, v in status.items() if k not in ('heartbeat_age_s',)}
            changed = key != self.last_status
            if changed or now-self.last_status_pub >= 1.:
                self.status_pub.publish(self.Msgs[0](data=json.dumps(status)))
                self.last_status, self.last_status_pub = key, now
            if changed or now-self.last_diag >= 1./max(.1, self.p['watchdog.diagnostics_rate_hz']):
                self.publish_diag(status)
                self.last_diag = now

        def publish_diag(self, status):
            _, DiagnosticArray, DiagnosticStatus, KeyValue, _ = self.Msgs
            level = {'OK': DiagnosticStatus.OK, 'WARN': DiagnosticStatus.WARN,
                     'ERROR': DiagnosticStatus.ERROR}[status['level']]
            if self.request_error and self.logic.latched:
                level = DiagnosticStatus.ERROR
            msg = DiagnosticArray()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.status = [DiagnosticStatus(
                level=level, name=DIAG_NAME, hardware_id='cuip_v2x_emergency_yield',
                message=status['message'] + (('; '+self.request_error) if self.request_error else ''),
                values=[KeyValue(key=k, value=json.dumps(v)) for k, v in status.items()
                        if k not in ('message', 'level', 'last_tracks')])]
            self.diag_pub.publish(msg)

    import signal
    from rclpy.executors import ExternalShutdownException
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, terminate)
    signal.signal(signal.SIGTERM, terminate)
    node = YieldSupervisor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass        # SIGINT / SIGTERM: a clean exit (exit code 0)
    finally:
        # Never release the watchdog stop because this process exits: a restarted
        # supervisor finds it in the command gate and keeps holding.
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
