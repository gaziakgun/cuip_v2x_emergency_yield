"""Single asynchronous writer to Autoware's per-source moderate-stop service."""
import threading
import time
from tier4_control_msgs.srv import SetStop


class AutowareAdapter:
    def __init__(self, node, service, source, authority=None):
        # The node passes its ActionAuthority: without the stop grant the client is an
        # inert stand-in (action_authority.py). None: direct construction in unit tests.
        if authority is None:
            self.client = node.create_client(SetStop, service)
        else:
            from .action_authority import STOP, create_client
            self.client = create_client(node, authority, STOP, SetStop, service)
        self.dispatch_count = 0
        self.last_dispatch = None
        self.source = source
        self.future = None
        self.command_state = None
        self.own_hold = False
        self.other_sources = []
        self.seen_status = False
        self.last_attempt = -float('inf')
        self.error = ''
        self.last_request = None
        self.last_response = None
        self.outcome_unknown = False
        self.status_version = 0
        self.request_status_version = 0
        self._lock = threading.RLock()

    @property
    def hold_confirmed(self):
        return (self.seen_status and self.own_hold and self.command_state is True
                and self.future is None and not self.outcome_unknown)

    @property
    def released(self):
        return (self.seen_status and not self.own_hold and self.command_state is False
                and self.future is None and not self.outcome_unknown
                and self.status_version > self.request_status_version)

    @property
    def release_path_ready(self):
        # Keep readiness while the one authorized release is pending/being observed.
        return (self.seen_status and not self.outcome_unknown and
                (self.hold_confirmed or self.last_request is not None
                 and self.last_request['stop'] is False
                 and (self.future is not None or self.command_state is False)))

    def invalidate_status(self):
        with self._lock:
            self.seen_status = False
            self.command_state = None

    def observe(self, msg):
        with self._lock:
            sources = list(msg.requested_sources)
            if bool(sources) != msg.data or len(sources) != len(set(sources)):
                self.invalidate_status()
                self.error = 'inconsistent stop ownership status'
                return
            self.seen_status = True
            self.status_version += 1
            self.own_hold = self.source in sources
            self.other_sources = [s for s in sources if s != self.source]

    def request(self, stop):
        with self._lock:
            now = time.monotonic()
            if self.future is not None:
                if now-self.last_attempt > 3:
                    self.error = 'stop service outcome unknown; awaiting original response'
                return
            if self.outcome_unknown:
                self.error = 'untrusted stop service outcome; operator recovery required'
                return
            if not stop and (not self.hold_confirmed or self.other_sources):
                return
            if self.command_state is stop and self.seen_status and self.own_hold is stop:
                return
            if now-self.last_attempt < 1:
                return
            if not self.client.service_is_ready():
                self.error = 'moderate-stop service unavailable'
                return
            req = SetStop.Request()
            req.stop, req.request_source = stop, self.source
            self.last_attempt = now
            self.last_request = dict(stop=stop, request_source=self.source)
            self.last_response = None
            self.command_state = None
            self.request_status_version = self.status_version
            try:
                self.future = self.client.call_async(req)
                self.future.add_done_callback(lambda future: self._done(future, stop))
                if not getattr(self.future, 'refused', False):
                    self.dispatch_count += 1
                    self.last_dispatch = 'request_stop' if stop else 'release_stop'
            except Exception as exc:
                # A transport exception does not establish whether the server applied it.
                self.outcome_unknown = True
                self.error = 'stop service outcome unknown: '+str(exc)

    def _done(self, future, stop):
        with self._lock:
            if future is not self.future:
                return
            try:
                result = future.result()
                if type(result.status.success) is not bool:
                    raise ValueError('invalid stop response success flag')
                self.last_response = dict(success=result.status.success,
                                          message=result.status.message, stop=stop)
                if result.status.success:
                    self.command_state = stop
                    self.error = ''
                else:
                    self.command_state = None
                    self.error = 'Autoware rejected stop request: '+result.status.message
            except Exception as exc:
                self.error = 'stop service outcome unknown: '+str(exc)
                self.command_state = None
                self.outcome_unknown = True
            finally:
                self.future = None
