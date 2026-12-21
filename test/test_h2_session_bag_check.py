"""tools/h2_session_bag_check.py on synthetic rosbag2 bags (H2 pass criterion 6). Needs raptor_dbw_msgs
(skipped without it, like the bench)."""
import importlib.util
import os

import pytest

raptor = pytest.importorskip('raptor_dbw_msgs.msg')
rosbag2_py = pytest.importorskip('rosbag2_py')
from rclpy.serialization import serialize_message  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402

PACKAGE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
spec = importlib.util.spec_from_file_location('h2_session_bag_check',
                                              os.path.join(PACKAGE, 'tools', 'h2_session_bag_check.py'))
check = importlib.util.module_from_spec(spec)
spec.loader.exec_module(check)

NS = '/raptor_dbw_interface'
TYPES = {'brake_report': ('raptor_dbw_msgs/msg/BrakeReport', raptor.BrakeReport),
         'accelerator_pedal_report': ('raptor_dbw_msgs/msg/AcceleratorPedalReport', raptor.AcceleratorPedalReport),
         'steering_report': ('raptor_dbw_msgs/msg/SteeringReport', raptor.SteeringReport)}


def write_bag(path, seconds=5.0, period=0.01, skip=(), mutate=None, gap=None, dbw_enabled=None, storage='sqlite3'):
    """100 Hz reports, all disabled and fault-free, unless ``mutate(name, i, msg)`` / ``gap=(name, t0, t1)``."""
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=storage), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for name, (type_name, _) in TYPES.items():
        if name not in skip:
            writer.create_topic(rosbag2_py.TopicMetadata(name=f'{NS}/{name}', type=type_name, serialization_format='cdr'))
    if dbw_enabled is not None:
        writer.create_topic(rosbag2_py.TopicMetadata(name=f'{NS}/dbw_enabled', type='std_msgs/msg/Bool',
                                                     serialization_format='cdr'))
    t0 = 1_800_000_000_000_000_000
    for i in range(int(seconds / period)):
        t = i * period
        for name, (_, cls) in TYPES.items():
            if name in skip or (gap and gap[0] == name and gap[1] <= t < gap[2]):
                continue
            msg = cls()
            if mutate:
                mutate(name, i, msg)
            writer.write(f'{NS}/{name}', serialize_message(msg), t0 + int(t * 1e9))
        if dbw_enabled is not None and i % 10 == 0:
            writer.write(f'{NS}/dbw_enabled', serialize_message(Bool(data=dbw_enabled(i))), t0 + int(t * 1e9))
    del writer
    return str(path)


def run(path, **kw):
    return check.evaluate(path, NS, kw.get('max_gap_s', 0.5))


def test_clean_session_passes(tmp_path):
    r = run(write_bag(tmp_path / 'clean', dbw_enabled=lambda i: False))
    assert r['verdict'] == 'PASS', r['problems']
    assert all(v['messages'] == 500 and v['max_gap_s'] <= 0.011 for v in r['reports'].values())
    assert r['dbw_enabled'] == dict(recorded=True, messages=50, true=0)
    assert check.main([str(tmp_path / 'clean')]) == 0


@pytest.mark.parametrize('name,field', [('brake_report', 'enabled'), ('accelerator_pedal_report', 'enabled'),
                                        ('steering_report', 'enabled'), ('brake_report', 'fault_brake_system'),
                                        ('accelerator_pedal_report', 'fault_accel_pedal_system'),
                                        ('accelerator_pedal_report', 'fault_ch1'),
                                        ('accelerator_pedal_report', 'fault_ch2'),
                                        ('steering_report', 'fault_steering_system')])
def test_one_enabled_or_fault_message_fails(tmp_path, name, field):
    def mutate(n, i, msg):
        if n == name and i == 250:
            setattr(msg, field, True)
    r = run(write_bag(tmp_path / 'bad', mutate=mutate))
    assert r['verdict'] == 'FAIL'
    assert any(name in p and field.replace('enabled', 'enabled true') in p for p in r['problems']), r['problems']
    assert check.main([str(tmp_path / 'bad')]) == 1


def test_gap_over_half_a_second_fails_and_just_under_passes(tmp_path):
    r = run(write_bag(tmp_path / 'gap', gap=('steering_report', 2.0, 2.6)))
    assert r['verdict'] == 'FAIL' and any('steering_report: 1 gap(s) > 0.5 s' in p for p in r['problems'])
    r = run(write_bag(tmp_path / 'small', gap=('steering_report', 2.0, 2.45)))
    assert r['verdict'] == 'PASS', r['problems']


def test_report_missing_at_the_bag_edges_fails(tmp_path):
    r = run(write_bag(tmp_path / 'late', gap=('brake_report', 0.0, 0.8)))
    assert r['verdict'] == 'FAIL' and any('brake_report' in p and 'bag start' in p for p in r['problems'])
    r = run(write_bag(tmp_path / 'early', gap=('brake_report', 4.0, 9.9)))
    assert r['verdict'] == 'FAIL' and any('brake_report' in p and 'bag end' in p for p in r['problems'])


def test_dbw_enabled_true_fails(tmp_path):
    r = run(write_bag(tmp_path / 'en', dbw_enabled=lambda i: i == 300))
    assert r['verdict'] == 'FAIL' and 'dbw_enabled true in 1 message(s)' in r['problems']


def test_missing_report_topic_is_unusable(tmp_path):
    r = run(write_bag(tmp_path / 'missing', skip=('accelerator_pedal_report',)))
    assert r['verdict'] == 'UNUSABLE'
    assert check.main([str(tmp_path / 'missing')]) == 2
    assert check.main([str(tmp_path / 'no_such_bag')]) == 2


def test_mcap_bags_are_read_too(tmp_path):
    try:
        path = write_bag(tmp_path / 'mcap', storage='mcap')
    except Exception as exc:     # noqa: BLE001 - the mcap plugin is optional
        pytest.skip(f'mcap storage not available: {exc}')
    assert run(path)['verdict'] == 'PASS'
