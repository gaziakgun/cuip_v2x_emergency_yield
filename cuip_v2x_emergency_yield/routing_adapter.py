"""Serialized native ADAPI routing writer with fail-closed, default dry-run gating."""
import copy
from dataclasses import dataclass

from autoware_adapi_v1_msgs.srv import SetRoute, SetRoutePoints, ClearRoute, ChangeOperationMode
from autoware_adapi_v1_msgs.msg import RouteSegment, RoutePrimitive
from geometry_msgs.msg import Pose


SERVICES = {
    'pull_over': ('/api/routing/change_route_points', SetRoutePoints),
    'return': ('/api/routing/change_route', SetRoute),
    'set_return': ('/api/routing/set_route', SetRoute),
    # Automatic resume after an arrival in the refuge (ARRIVED rejects change APIs).
    'clear': ('/api/routing/clear_route', ClearRoute),
    'engage': ('/api/operation_mode/change_to_autonomous', ChangeOperationMode),
}
EMPTY_REQUESTS = ('clear', 'engage')


def pose_message(data):
    msg = Pose()
    for k in ('x', 'y', 'z'):setattr(msg.position, k, float(data['position'][k]))
    for k in ('x', 'y', 'z', 'w'):setattr(msg.orientation, k, float(data['orientation'][k]))
    return msg


def request_message(kind, data, stamp):
    _, service = SERVICES[kind]
    if kind in EMPTY_REQUESTS:
        return service.Request()
    msg = service.Request();msg.header.frame_id = 'map';msg.header.stamp = stamp
    msg.option.allow_goal_modification = data['allow_goal_modification']
    msg.goal = pose_message(data['goal'])
    if kind == 'pull_over':
        msg.waypoints = [pose_message(p) for p in data.get('waypoints', [])]
    else:
        for source in data['segments']:
            segment = RouteSegment()
            # ADAPI has preferred + alternatives; planning has a preferred object
            # plus a primitives list containing that preferred object.
            # Match the preferred primitive by lanelet ID: the planning route
            # leaves its primitive_type empty while primitives carries the type.
            preferred_id = source['preferred_primitive']['id']
            if sum(p['id'] == preferred_id for p in source['primitives']) != 1:
                raise ValueError('preferred route primitive is not exactly one of the segment primitives')
            for p in source['primitives']:
                primitive = RoutePrimitive();primitive.id = p['id'];primitive.type = p['primitive_type']
                if p['id'] == preferred_id:segment.preferred = primitive
                else:segment.alternatives.append(primitive)
            msg.segments.append(segment)
    return msg


@dataclass
class Outcome:
    key: str
    kind: str
    state: str
    started: float
    message: str = ''


class RoutingAdapter:
    def __init__(self, node, enabled=False, dry_run=True, timeout_s=5.):
        self.node, self.enabled, self.dry_run, self.timeout = node, enabled, dry_run, timeout_s
        self.clients = {kind: node.create_client(service, name) for kind, (name, service) in SERVICES.items()}
        self.future = None
        self.outcome = None
        self.ledger = {}
        self.last_intent = None

    def ready(self):
        # set_route cannot replace an existing/arrived route; it is exposed for
        # schema completeness only and is never used by the coordinator.
        return all(self.clients[k].service_is_ready() for k in ('pull_over', 'return'))

    def poll(self, now):
        if self.future is not None and now-self.outcome.started > self.timeout:
            self.outcome.state = 'unknown'
            self.outcome.message = 'routing outcome unknown; original future retained, no retry'
        return self.outcome

    def submit(self, key, kind, data, now, authorized=False, stop_pending=False):
        if key in self.ledger:
            return self.ledger[key]
        if self.future is not None or stop_pending or any(v.state == 'unknown' for v in self.ledger.values()):
            return None
        # Snapshot intent before any client activity; DRY-RUN never synthesizes
        # a successful service response or a matching published route.
        self.last_intent = dict(key=key, kind=kind, request=copy.deepcopy(data))
        if not self.enabled or self.dry_run or not authorized:
            outcome = Outcome(key, kind, 'suppressed', now, 'route actuation disabled/dry-run/unverified')
            self.ledger[key] = outcome;self.outcome = outcome
            return outcome
        if not self.clients[kind].service_is_ready():
            outcome = Outcome(key, kind, 'rejected', now, 'routing service unavailable')
            self.ledger[key] = outcome;self.outcome = outcome
            return outcome
        outcome = Outcome(key, kind, 'pending', now)
        self.ledger[key] = outcome;self.outcome = outcome
        try:
            request = request_message(kind, data, self.node.get_clock().now().to_msg())
            self.future = self.clients[kind].call_async(request)
            self.future.add_done_callback(lambda f: self._done(f, outcome))
        except Exception as exc:
            # A transport exception may have occurred after delivery. It cannot
            # authorize retry, another route or release of a protective stop.
            outcome.state = 'unknown';outcome.message = str(exc)
        return outcome

    def _done(self, future, outcome):
        try:
            result = future.result()
            if outcome.state != 'unknown':
                outcome.state = 'accepted' if result.status.success else 'rejected'
                outcome.message = result.status.message
        except Exception as exc:
            outcome.state = 'unknown';outcome.message = str(exc)
        finally:
            self.future = None
