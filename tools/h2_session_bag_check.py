#!/usr/bin/env python3
"""Evidence for H2 pass criterion 6 ("DBW never enabled"): check the session rosbag recorded on XM1.

Read-only. Opens a rosbag2 directory (sqlite3 or mcap) and checks the three Raptor reports:

  1. no `enabled: true` in any message of brake_report, accelerator_pedal_report or steering_report;
  2. no report gap > --max-gap-s (default 0.5 s, the interlock's dbw_report_max_age_s), measured on the bag's
     receive timestamps, between consecutive messages and from the bag's first to its last message time;
  3. no DBW fault: no report fault flag (brake fault_brake_system; accelerator_pedal fault_accel_pedal_system,
     fault_ch1, fault_ch2; steering fault_steering_system), the same flags as the coordinator's interlock;
  4. if recorded: `dbw_enabled` (std_msgs/Bool) never true.

`fault_actions_report`, if recorded, is summarized for the vehicle team (every flag that was ever true) but does
not decide the result: its normal values on XM1 are not documented here.

Exit status: 0 PASS, 1 FAIL, 2 the bag cannot be evaluated (missing, unreadable, or a report topic absent).

  python3 h2_session_bag_check.py <bag_dir> [--namespace /raptor_dbw_interface] [--max-gap-s 0.5] [--json out.json]
"""
import argparse
import json
import os
import sys

REPORTS = {
    'brake_report': ('fault_brake_system',),
    'accelerator_pedal_report': ('fault_accel_pedal_system', 'fault_ch1', 'fault_ch2'),
    'steering_report': ('fault_steering_system',),
}
FAULT_ACTIONS_FLAGS = ('autonomous_disabled_no_brakes', 'autonomous_disabled_apply_brakes', 'can_gateway_disabled',
                       'inverter_contactor_disabled', 'prevent_enter_autonomous_mode', 'warn_driver_only',
                       'chime_fcw_beeps', 'estop_btn_pressed')


def _storage_id(bag_dir):
    meta = os.path.join(bag_dir, 'metadata.yaml')
    if os.path.isfile(meta):
        for line in open(meta):
            if 'storage_identifier:' in line:
                return line.split(':', 1)[1].strip()
    return 'sqlite3'


def read_bag(bag_dir, topics):
    """Yield (topic, receive_time_ns, message) for the given topics."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id=_storage_id(bag_dir)),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = [t for t in topics if t in types]
    if wanted:
        reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    classes = {t: get_message(types[t]) for t in wanted}
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic in classes:
            yield topic, stamp, deserialize_message(data, classes[topic])


def bag_time_range(bag_dir):
    import rosbag2_py
    info = rosbag2_py.Info().read_metadata(bag_dir, _storage_id(bag_dir))
    start = info.starting_time.nanoseconds if hasattr(info.starting_time, 'nanoseconds') else None
    return start, start + info.duration.nanoseconds if start is not None else None


def evaluate(bag_dir, namespace='/raptor_dbw_interface', max_gap_s=0.5):
    ns = namespace.rstrip('/')
    report_topics = {f'{ns}/{name}': name for name in REPORTS}
    enabled_topic, actions_topic = f'{ns}/dbw_enabled', f'{ns}/fault_actions_report'
    per = {name: dict(messages=0, enabled_true=0, faults={f: 0 for f in flags}, max_gap_s=None, gaps_over=[],
                      first_ns=None, last_ns=None) for name, flags in REPORTS.items()}
    dbw_enabled = dict(recorded=False, messages=0, true=0)
    actions = dict(recorded=False, messages=0, ever_true={})
    for topic, t, msg in read_bag(bag_dir, list(report_topics) + [enabled_topic, actions_topic]):
        if topic in report_topics:
            r = per[report_topics[topic]]
            r['messages'] += 1
            if msg.enabled:
                r['enabled_true'] += 1
            for flag in REPORTS[report_topics[topic]]:
                if getattr(msg, flag):
                    r['faults'][flag] += 1
            if r['last_ns'] is not None:
                gap = (t - r['last_ns']) / 1e9
                r['max_gap_s'] = gap if r['max_gap_s'] is None else max(r['max_gap_s'], gap)
                if gap > max_gap_s and len(r['gaps_over']) < 20:
                    r['gaps_over'].append(dict(after_s=round((r['last_ns'] - (r['first_ns'] or t)) / 1e9, 3),
                                               gap_s=round(gap, 3)))
                if gap > max_gap_s:
                    r['gaps_over_count'] = r.get('gaps_over_count', 0) + 1
            r['first_ns'] = r['first_ns'] if r['first_ns'] is not None else t
            r['last_ns'] = t
        elif topic == enabled_topic:
            dbw_enabled['recorded'] = True
            dbw_enabled['messages'] += 1
            dbw_enabled['true'] += bool(msg.data)
        elif topic == actions_topic:
            actions['recorded'] = True
            actions['messages'] += 1
            for flag in FAULT_ACTIONS_FLAGS:
                value = getattr(msg, flag, None)
                if value is True:
                    actions['ever_true'][flag] = actions['ever_true'].get(flag, 0) + 1
    start, end = bag_time_range(bag_dir)
    problems, unusable = [], []
    for name, r in per.items():
        if not r['messages']:
            unusable.append(f'{ns}/{name}: not recorded or no messages')
            continue
        # The bag's own start and end count as edges: a report that starts late or stops early is a gap.
        for edge, gap in (('start', (r['first_ns'] - start) / 1e9 if start else None),
                          ('end', (end - r['last_ns']) / 1e9 if end else None)):
            if gap is not None and gap > max_gap_s:
                problems.append(f'{name}: {gap:.3f} s without a report at the bag {edge} (> {max_gap_s} s)')
        if r['enabled_true']:
            problems.append(f'{name}: enabled true in {r["enabled_true"]} message(s)')
        for flag, n in r['faults'].items():
            if n:
                problems.append(f'{name}: {flag} true in {n} message(s)')
        if r.get('gaps_over_count'):
            problems.append(f'{name}: {r["gaps_over_count"]} gap(s) > {max_gap_s} s (max {r["max_gap_s"]:.3f} s)')
    if dbw_enabled['true']:
        problems.append(f'dbw_enabled true in {dbw_enabled["true"]} message(s)')
    verdict = 'UNUSABLE' if unusable else ('FAIL' if problems else 'PASS')
    for r in per.values():
        r.pop('first_ns'), r.pop('last_ns')
        r['max_gap_s'] = None if r['max_gap_s'] is None else round(r['max_gap_s'], 4)
    return dict(verdict=verdict, bag=os.path.abspath(bag_dir), namespace=ns, max_gap_s=max_gap_s,
                duration_s=round((end - start) / 1e9, 3) if start is not None else None,
                problems=problems, unusable=unusable, reports=per, dbw_enabled=dbw_enabled,
                fault_actions_report=actions)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('bag_dir')
    p.add_argument('--namespace', default='/raptor_dbw_interface')
    p.add_argument('--max-gap-s', type=float, default=0.5)
    p.add_argument('--json', default='')
    o = p.parse_args(argv)
    if not os.path.isdir(o.bag_dir):
        print(f'UNUSABLE: {o.bag_dir} is not a rosbag2 directory')
        return 2
    try:
        result = evaluate(o.bag_dir, o.namespace, o.max_gap_s)
    except Exception as exc:     # noqa: BLE001 - an unreadable bag is not a pass
        print(f'UNUSABLE: {type(exc).__name__}: {exc}')
        return 2
    print(f'H2 session bag {result["bag"]} ({result["duration_s"]} s): {result["verdict"]}')
    for name, r in result['reports'].items():
        print(f'  {name}: {r["messages"]} messages, enabled true {r["enabled_true"]}, '
              f'faults {sum(r["faults"].values())}, max gap {r["max_gap_s"]} s')
    print(f'  dbw_enabled: ' + (f'{result["dbw_enabled"]["messages"]} messages, true {result["dbw_enabled"]["true"]}'
                                if result['dbw_enabled']['recorded'] else 'not recorded'))
    fa = result['fault_actions_report']
    print('  fault_actions_report (for review, not decisive): ' + (
        (f'{fa["messages"]} messages, flags ever true: {fa["ever_true"] or "none"}') if fa['recorded'] else 'not recorded'))
    for line in result['unusable'] + result['problems']:
        print('  - ' + line)
    if o.json:
        with open(o.json, 'w') as handle:
            json.dump(result, handle, indent=1)
    return {'PASS': 0, 'FAIL': 1}.get(result['verdict'], 2)


if __name__ == '__main__':
    sys.exit(main())
