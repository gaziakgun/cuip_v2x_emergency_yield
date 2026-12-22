"""Serialized native ADAPI routing writer with fail-closed, default dry-run gating."""
import copy
import time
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


# Why an outcome is what it is. ``state`` keeps its historical values (pending,
# accepted, rejected, unknown, suppressed); ``cause`` tells the rejections apart:
#   service_unavailable - refused locally, the request was never dispatched;
#   explicit_rejection  - dispatched, and the service answered success=false;
#   timeout             - dispatched, no answer within the timeout (state unknown);
#   transport_error     - dispatched or partly dispatched, exception (state unknown).
# Only the first two prove that this request changed nothing in Autoware.
DEFINITIVE_REJECTIONS = ('service_unavailable', 'explicit_rejection')


@dataclass
class Outcome:
    key: str
    kind: str
    state: str
    started: float
    message: str = ''
    cause: str = ''
    dispatched: bool = False
    code: object = None          # ResponseStatus.code of an answered request
    finished: object = None      # monotonic time of the answer / local refusal

    @property
    def definitive_rejection(self):
        return self.state == 'rejected' and self.cause in DEFINITIVE_REJECTIONS

    def as_dict(self):
        return dict(key=self.key, kind=self.kind, state=self.state, cause=self.cause or None,
                    message=self.message, code=self.code, dispatched=self.dispatched)


class RoutingAdapter:
    def __init__(self, node, enabled=False, dry_run=True, timeout_s=5., authority=None):
        self.node, self.enabled, self.dry_run, self.timeout = node, enabled, dry_run, timeout_s
        if authority is None:   # direct construction in unit tests
            self.clients = {kind: node.create_client(service, name) for kind, (name, service) in SERVICES.items()}
        else:
            # Without the route / engage grant every client is an inert stand-in
            # (action_authority.py), whatever enabled and dry_run say.
            from .action_authority import ENGAGE, ROUTE, create_client
            self.clients = {kind: create_client(node, authority, ENGAGE if kind == 'engage' else ROUTE, service, name)
                            for kind, (name, service) in SERVICES.items()}
        self.future = None
        self.outcome = None
        self.ledger = {}
        self.last_intent = None

    def ready(self):
        # set_route cannot replace an existing/arrived route; it is exposed for
        # schema completeness only and is never used by the coordinator.
        return all(self.clients[k].service_is_ready() for k in ('pull_over', 'return'))

    def poll(self, now):
        if self.future is not None and now-self.outcome.started > self.timeout and self.outcome.state == 'pending':
            self.outcome.state = 'unknown'
            self.outcome.cause = 'timeout'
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
            outcome = Outcome(key, kind, 'rejected', now, 'routing service unavailable',
                              cause='service_unavailable', dispatched=False, finished=now)
            self.ledger[key] = outcome;self.outcome = outcome
            return outcome
        outcome = Outcome(key, kind, 'pending', now)
        self.ledger[key] = outcome;self.outcome = outcome
        try:
            request = request_message(kind, data, self.node.get_clock().now().to_msg())
            outcome.dispatched = True
            self.future = self.clients[kind].call_async(request)
            self.future.add_done_callback(lambda f: self._done(f, outcome))
        except Exception as exc:
            # A transport exception may have occurred after delivery. It cannot
            # authorize retry, another route or release of a protective stop.
            # A request that failed to build was never sent, but the historical
            # (conservative) state is kept: unknown, never a definitive rejection.
            outcome.state = 'unknown';outcome.message = str(exc)
            outcome.cause = 'transport_error' if outcome.dispatched else 'request_build_error'
        return outcome

    def _done(self, future, outcome):
        try:
            result = future.result()
            if outcome.state != 'unknown':
                outcome.state = 'accepted' if result.status.success else 'rejected'
                outcome.cause = 'accepted' if result.status.success else 'explicit_rejection'
                outcome.message = result.status.message
                code = getattr(result.status, 'code', None)
                outcome.code = int(code) if isinstance(code, int) else None
                outcome.finished = time.monotonic()
        except Exception as exc:
            outcome.state = 'unknown';outcome.cause = 'transport_error';outcome.message = str(exc)
        finally:
            self.future = None
