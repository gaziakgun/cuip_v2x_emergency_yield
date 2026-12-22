"""Fake Raptor DBW reports for the Arch C bench. BENCH ONLY: NO PHYSICAL VEHICLE, NO RAPTOR, NO CAN.

It publishes /raptor_dbw_interface/{brake,accelerator_pedal,steering}_report (raptor_dbw_msgs, reliable, depth 20,
the same as raptor_dbw_can) at --rate Hz. It starts with all three reports present, `enabled: false`, no fault.
The coordinator's DBW interlock then lets the bench arm.

It reads one JSON object per line on stdin and applies it at once:
  {"set": {"brake": {"enabled": true}}}             set fields of one or more reports
  {"set": {"steering": {"fault_steering_system": true}}}
  {"silence": ["accelerator_pedal"]}                 stop publishing these reports (a missing or stale report)
  {"reset": true}                                     every report present, enabled false, no fault

It refuses to start unless ROS_LOCALHOST_ONLY=1 and ROS_DOMAIN_ID is a bench domain in [128, 232].

--emulate-cmd (H2b bench): also stands in for raptor_dbw_interface's velocity path (D1, read from its source
2026-12-22): it subscribes to the gate's /control/command/control_cmd and publishes, at the same rate,
{ns}/accelerator_pedal_cmd (speed_cmd = |longitudinal.velocity|, accel_limit 2.0, jerk 1.0, CLOSED_LOOP_VEHICLE)
and {ns}/brake_cmd (pedal_cmd 0, decel_limit 0 = unset, CLOSED_LOOP_VEHICLE), so the analysis can show the DBW
command values. It does not move the plant (the plant integrates the gate output itself). It also publishes the two
command frames raptor_dbw_can would send for them on {ns}/can_rx (can_msgs/msg/Frame, extended ids 0x2F02
AKit_AccelPdlRequest / 0x2F04 AKit_BrakeRequest, packed with tools/h2b_run_analysis.py encode_akit = the DBC 3.4
layout); with the brake report not enabled the signals are 0, as raptor_dbw_can sends them when not enabled().

  python3 fake_raptor.py [--rate 50] [--namespace /raptor_dbw_interface] [--emulate-cmd]
"""
import argparse
import json
import os
import queue
import sys
import threading

REPORTS = dict(brake=('BrakeReport', ('fault_brake_system',)),
               accelerator_pedal=('AcceleratorPedalReport', ('fault_accel_pedal_system', 'fault_ch1', 'fault_ch2')),
               steering=('SteeringReport', ('fault_steering_system',)))


def isolation_refusal(environ):
    try:
        domain = int(environ.get('ROS_DOMAIN_ID', ''))
    except ValueError:
        domain = None
    if environ.get('ROS_LOCALHOST_ONLY') != '1' or domain is None or not 128 <= domain <= 232:
        return 'fake_raptor: bench only (ROS_LOCALHOST_ONLY=1 and ROS_DOMAIN_ID in [128, 232]); refused'
    return ''


def default_state():
    return {k: dict(enabled=False, **{f: False for f in faults}) for k, (_, faults) in REPORTS.items()}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--rate', type=float, default=50.)
    p.add_argument('--namespace', default='/raptor_dbw_interface')
    p.add_argument('--emulate-cmd', action='store_true')
    o = p.parse_args()
    refusal = isolation_refusal(os.environ)
    if refusal:
        raise SystemExit(refusal)
    import rclpy
    from raptor_dbw_msgs import msg as raptor
    rclpy.init()
    node = rclpy.create_node('bench_fake_raptor_dbw')
    base = o.namespace.rstrip('/')
    pubs = {k: node.create_publisher(getattr(raptor, name), f'{base}/{k}_report', 20) for k, (name, _) in REPORTS.items()}
    state, silent = default_state(), set()
    gate = dict(msg=None)
    if o.emulate_cmd:
        from autoware_control_msgs.msg import Control
        cmd_pubs = dict(accel=node.create_publisher(raptor.AcceleratorPedalCmd, f'{base}/accelerator_pedal_cmd', 10),
                        brake=node.create_publisher(raptor.BrakeCmd, f'{base}/brake_cmd', 10))
        node.create_subscription(Control, '/control/command/control_cmd', lambda m: gate.update(msg=m), 1)
        from can_msgs.msg import Frame
        from std_msgs.msg import Header
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
        from h2b_run_analysis import encode_akit
        cmd_pubs['can'] = node.create_publisher(Frame, f'{base}/can_rx', 20)
        counter = [0]

        def frame(name, values, enabled):
            values = values if enabled else {}
            can_id, data = encode_akit(name, dict(values, **{
                'AKit_AccelPdlRollingCntr' if name == 'AKit_AccelPdlRequest' else 'AKit_BrakeRollingCntr': counter[0]}))
            return Frame(header=Header(stamp=node.get_clock().now().to_msg()), id=can_id, is_extended=True, dlc=8,
                         data=data)
    commands = queue.Queue()

    def reader():
        for line in sys.stdin:
            commands.put(line)
    threading.Thread(target=reader, daemon=True).start()

    def tick():
        while not commands.empty():
            line = commands.get_nowait().strip()
            if not line:
                continue
            try:
                cmd = json.loads(line)
            except ValueError:
                print(json.dumps(dict(ok=False, error='not JSON', line=line)), flush=True)
                continue
            if cmd.get('reset'):
                state.clear()
                state.update(default_state())
                silent.clear()
            for key, fields in (cmd.get('set') or {}).items():
                state[key].update(fields)
            silent.update(cmd.get('silence') or [])
            print(json.dumps(dict(ok=True, state=state, silent=sorted(silent))), flush=True)
        stamp = node.get_clock().now().to_msg()
        for key, pub in pubs.items():
            if key in silent:
                continue
            msg = pub.msg_type()
            msg.header.stamp = stamp
            for field, value in state[key].items():
                setattr(msg, field, bool(value))
            pub.publish(msg)
        if o.emulate_cmd and gate['msg'] is not None:
            closed_loop_vehicle = raptor.ActuatorControlMode.CLOSED_LOOP_VEHICLE
            a = raptor.AcceleratorPedalCmd(speed_cmd=abs(float(gate['msg'].longitudinal.velocity)), enable=True,
                                           accel_limit=2., accel_positive_jerk_limit=1.)
            a.control_type.value = closed_loop_vehicle
            b = raptor.BrakeCmd(pedal_cmd=0., enable=True)
            b.control_type.value = closed_loop_vehicle
            cmd_pubs['accel'].publish(a)
            cmd_pubs['brake'].publish(b)
            on = bool(state['brake'].get('enabled'))
            cmd_pubs['can'].publish(frame('AKit_AccelPdlRequest', dict(
                AKit_AccelReqType=2, AKit_SpeedReq=a.speed_cmd, AKit_SpeedModeAccelLim=a.accel_limit,
                AKit_SpeedModePosJerkLim=a.accel_positive_jerk_limit, AKit_AccelPdlEnblReq=1), on))
            cmd_pubs['can'].publish(frame('AKit_BrakeRequest', dict(
                AKit_BrakeCtrlReqType=2, AKit_SpeedModeDecelLim=b.decel_limit,
                AKit_SpeedModeNegJerkLim=b.decel_negative_jerk_limit, AKit_BrakeCtrlEnblReq=1), on))
            counter[0] = (counter[0] + 1) % 16
    node.create_timer(1. / o.rate, tick)
    print(json.dumps(dict(ok=True, message=f'fake raptor reports on {base} at {o.rate:g} Hz (bench only)')), flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
