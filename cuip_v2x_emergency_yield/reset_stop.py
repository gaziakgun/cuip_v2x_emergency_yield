"""Explicit own-source STOP recovery; needs only the Autoware stop interface."""
import argparse
import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_srvs.srv import Trigger
from tier4_control_msgs.msg import IsStopped
from tier4_control_msgs.srv import SetStop

SOURCE = 'cuip_v2x_emergency_yield'
# The watchdog's own source (heartbeat.WATCHDOG_SOURCE; kept literal: this tool needs only the
# Autoware stop interface).
WATCHDOG_SOURCE = 'cuip_v2x_emergency_yield_watchdog'


class StopReset(Node):
    def __init__(self, name='cuip_emergency_yield_stop_reset'):
        super().__init__(name)
        self.state = None
        self.sub = self.create_subscription(IsStopped, '/control/vehicle_cmd_gate/is_stopped',
            self.observe, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def observe(self, message):
        self.state = message

    def wait(self, predicate, timeout, description):
        end = time.monotonic()+timeout
        while time.monotonic()<end:
            rclpy.spin_once(self, timeout_sec=.05)
            if predicate():return
        raise RuntimeError('timeout: '+description)

    def call(self, kind, name, request):
        client = self.create_client(kind, name)
        try:
            if not client.wait_for_service(timeout_sec=3):
                raise RuntimeError(name+' unavailable; stop/inhibit the coordinator before releasing')
            actual = dict(self.get_service_names_and_types()).get(name, [])
            expected = kind.__module__.split('.')[0]+'/srv/'+kind.__name__
            if actual != [expected]:
                raise RuntimeError('unexpected service type: '+str(actual))
            future = client.call_async(request)
            self.wait(future.done, 6, name+' response')
            return future.result()
        finally:
            self.destroy_client(client)

    def present(self, service, node_name, timeout=3.):
        """Whether the node runs. A fresh process discovers the graph only after a
        while: a one-shot get_node_names_and_namespaces() right after start can miss
        a running coordinator, and the stop would then be released without
        inhibiting it. Wait for its service (bounded) before deciding."""
        client = self.create_client(Trigger, service)
        try:
            if client.wait_for_service(timeout_sec=timeout):
                return True
        finally:
            self.destroy_client(client)
        return any(n == node_name and ns == '/' for n, ns in self.get_node_names_and_namespaces())

    def run(self):
        self.wait(lambda:self.state is not None, 5, 'command-gate stop ownership')
        running = self.present('/v2x/emergency_yield/prepare_reset', 'emergency_yield')
        nodes = [(name, ns) for name,ns in self.get_node_names_and_namespaces() if name=='emergency_yield' and ns=='/']
        if running and not nodes:
            nodes = [('emergency_yield', '/')]
        if len(nodes)>1:raise RuntimeError('duplicate emergency_yield nodes; reset refused')
        if nodes:
            deadline=time.monotonic()+10
            while True:
                response=self.call(Trigger, '/v2x/emergency_yield/prepare_reset', Trigger.Request())
                if response.success:break
                if time.monotonic()>deadline:raise RuntimeError(response.message)
        before = list(self.state.requested_sources)
        # Watchdog (yield_supervisor): its reset drops its stop and alarm; without a
        # running supervisor its leftover source is removed here directly.
        supervisors = self.present('/emergency_yield_supervisor/reset', 'emergency_yield_supervisor')
        watchdog = 'not running'
        if supervisors:
            reply = self.call(Trigger, '/emergency_yield_supervisor/reset', Trigger.Request())
            if not reply.success:raise RuntimeError('watchdog reset failed: '+reply.message)
            watchdog = reply.message
            self.wait(lambda:WATCHDOG_SOURCE not in self.state.requested_sources,5,'observed watchdog-source removal')
        elif WATCHDOG_SOURCE in self.state.requested_sources:
            reply = self.call(SetStop, '/control/vehicle_cmd_gate/set_stop',
                              SetStop.Request(stop=False, request_source=WATCHDOG_SOURCE))
            if not reply.status.success:raise RuntimeError(reply.status.message)
            self.wait(lambda:WATCHDOG_SOURCE not in self.state.requested_sources,5,'observed watchdog-source removal')
            watchdog = 'leftover watchdog stop released (supervisor not running)'
        response = self.call(SetStop, '/control/vehicle_cmd_gate/set_stop',
                            SetStop.Request(stop=False, request_source=SOURCE))
        if not response.status.success:raise RuntimeError(response.status.message)
        self.wait(lambda:SOURCE not in self.state.requested_sources,5,'observed own-source removal')
        # Leave the coordinator inhibited until it is deliberately restarted.
        print(json.dumps(dict(success=True, source=SOURCE, service_success=response.status.success,
                              sources_before=before, sources_after=list(self.state.requested_sources),
                              coordinator_inhibited=bool(nodes), watchdog=watchdog)),flush=True)


def main(args=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--confirm-scene-clear',action='store_true',required=True,
                        help='Operator confirms the ambulance conflict has ended or been removed.')
    parser.parse_args(args)
    rclpy.init();node=StopReset()
    try:node.run()
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
