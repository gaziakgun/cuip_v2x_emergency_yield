"""tools/h2b_run_analysis.py on synthetic rosbags generated from the H2b bench runs (BENCH ONLY data).

test/data/h2b_bench_{B2,B3}_series.json.gz are the series load_series read from the h2b_bench B2 (nominal) and B3
(D1 fault plant) bags of 2026-12-22. Each test writes them back into a real rosbag2 (sqlite3) with the vehicle's
message types, then runs the tool on that bag: the bag round trip, the run segmentation, the measures and the
PASS/FAIL rules. Variants change one thing (motion while held, a late onset, a long stop) to exercise each rule.
"""
import copy
import gzip
import json
import math
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'tools'))
import h2b_run_analysis as RA  # noqa: E402

TYPES = dict(status='std_msgs/msg/String', bsm='std_msgs/msg/String', control='autoware_control_msgs/msg/Control',
             is_stopped='tier4_control_msgs/msg/IsStopped', velocity='autoware_vehicle_msgs/msg/VelocityReport',
             odom='nav_msgs/msg/Odometry', mode='autoware_adapi_v1_msgs/msg/OperationModeState',
             imu='sensor_msgs/msg/Imu', accel_cmd='raptor_dbw_msgs/msg/AcceleratorPedalCmd',
             brake_cmd='raptor_dbw_msgs/msg/BrakeCmd', brake_report='raptor_dbw_msgs/msg/BrakeReport',
             accelerator_pedal_report='raptor_dbw_msgs/msg/AcceleratorPedalReport',
             steering_report='raptor_dbw_msgs/msg/SteeringReport', wheel='raptor_dbw_msgs/msg/WheelSpeedReport',
             imu_dbw='sensor_msgs/msg/Imu', imu_novatel='sensor_msgs/msg/Imu',
             limit_default='autoware_internal_planning_msgs/msg/VelocityLimit',
             limit='autoware_internal_planning_msgs/msg/VelocityLimit',
             limit_current='autoware_internal_planning_msgs/msg/VelocityLimit')


def series(name):
    with gzip.open(os.path.join(HERE, 'data', f'h2b_bench_{name}_series.json.gz'), 'rt') as f:
        return {k: [tuple(row) for row in v] for k, v in json.load(f)['series'].items()}


def _time(t):
    from builtin_interfaces.msg import Time
    sec = int(math.floor(t))
    return Time(sec=sec, nanosec=int(round((t - sec) * 1e9)) % 1000000000)


def message(key, row):
    from rosidl_runtime_py.utilities import get_message
    m = get_message(TYPES[key])()
    t = row[0]
    if key == 'status':
        m.data = json.dumps(row[1])
    elif key == 'bsm':
        m.data = '{}'
    elif key == 'control':
        m.longitudinal.velocity, m.longitudinal.acceleration = row[1], row[2]
    elif key == 'is_stopped':
        m.requested_sources = list(row[1])
    elif key == 'velocity':
        m.header.stamp, m.longitudinal_velocity = _time(t), row[1]
    elif key == 'odom':
        m.header.stamp = _time(t)
        m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x = row[1], row[2], row[3]
    elif key == 'mode':
        m.mode, m.is_autoware_control_enabled = row[1], row[2]
    elif key in ('imu', 'imu_dbw', 'imu_novatel'):
        m.linear_acceleration.x = row[1]
    elif key == 'wheel':                                  # row (t, m/s) -> four wheels in rad/s
        m.header.stamp = _time(t)
        m.front_left = m.front_right = m.rear_left = m.rear_right = row[1] / RA.WHEEL_RADIUS_M
    elif key.startswith('limit'):
        m.max_velocity, m.sender = row[1], row[2]
    elif key == 'accel_cmd':
        m.speed_cmd, m.pedal_cmd, m.accel_limit, m.enable = row[1], row[2], row[3], row[4]
    elif key == 'brake_cmd':
        m.pedal_cmd, m.decel_limit, m.enable = row[1], row[2], row[3]
        m.decel_negative_jerk_limit = 2.5
    else:
        m.enabled = row[1]
    return m


def write_bag(path, s):
    import rosbag2_py
    from rclpy.serialization import serialize_message
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    rows = []
    for key, data in s.items():
        if not data or key not in TYPES:
            continue
        writer.create_topic(rosbag2_py.TopicMetadata(name=RA.TOPICS[key], type=TYPES[key], serialization_format='cdr'))
        rows += [(row[0], key, row) for row in data]
    for t, key, row in sorted(rows, key=lambda r: r[0]):
        writer.write(RA.TOPICS[key], serialize_message(message(key, row)), int(round(t * 1e9)))
    del writer
    return str(path)


def run(tmp_path, s, name='bag'):
    bag = write_bag(tmp_path / name, s)
    loaded = RA.load_series(bag)
    return RA.public(RA.analyze(loaded)), loaded, bag


def test_bag_round_trip_reads_back_the_bench_series(tmp_path):
    s = series('B2')
    _, loaded, _ = run(tmp_path, s)
    for key in ('status', 'control', 'odom', 'accel_cmd', 'brake_cmd', 'brake_report', 'mode', 'is_stopped'):
        assert len(loaded[key]) == len(s[key]), key
    assert loaded['odom'][10][0] == pytest.approx(s['odom'][10][0], abs=1e-6)


def test_b2_nominal_run_passes_with_the_measured_values(tmp_path):
    out, _, _ = run(tmp_path, series('B2'))
    assert out['result'] == 'PASS' and len(out['runs']) == 1
    r = out['runs'][0]
    assert r['verdict'] == 'PASS' and r['failures'] == []
    assert 0. < r['latency_s'] < 1.
    assert r['decel_onset_s'] == pytest.approx(.3, abs=.1)          # the bench plant's 0.3 s onset
    assert 2. < r['stop_time_s'] < 4. and 3. < r['stop_distance_m'] < 7.
    assert r['peak_decel_mps2'] == pytest.approx(1.5, abs=.3)       # the bench plant's 1.5 m/s^2
    assert r['hold_motion_m'] < .05 and r['stopped_before_takeover'] is True
    assert r['takeover_s'] is not None and r['takeover_s'] > r['stop_time_s']
    assert r['dbw_cmd']['speed_cmd']['max'] == 0. and r['dbw_cmd']['brake_pedal_cmd_max'] == 0.
    assert r['dbw_cmd']['brake_decel_limit_values'] == [0.] and r['dbw_cmd']['accel_limit_values'] == [2.]
    assert r['speed_topic'] == RA.TOPICS['odom']                    # the bench has no wheel speed report
    assert r['inject_to_request_ok'] is True and out['criteria']['inject_to_request_max_s'] == 1.5


def test_b3_d1_fault_run_fails_with_no_decel_onset(tmp_path):
    out, _, _ = run(tmp_path, series('B3'))
    r = out['runs'][0]
    assert out['result'] == 'FAIL' and r['verdict'] == 'FAIL'
    assert any(f.startswith('no decel onset') for f in r['failures']), r['failures']
    assert r['decel_onset_s'] is None and r['latency_s'] is not None
    assert 'never a safety acceptance' in out['note']


def test_motion_while_held_fails(tmp_path):
    s = copy.deepcopy(series('B2'))
    base = RA.analyze(s)['runs'][0]['_t']
    t_stop, t_take = base['stop'], base['takeover']
    # 0.4 m/s creep for 1 s in the middle of the hold
    s['odom'] = [(t, x, y, .4 if t_stop + .5 <= t <= t_stop + 1.5 else v) for t, x, y, v in s['odom']]
    assert t_take > t_stop + 1.5
    out, _, _ = run(tmp_path, s)
    r = out['runs'][0]
    assert r['verdict'] == 'FAIL' and any('while held' in f for f in r['failures']) and r['hold_motion_m'] > .2


def test_late_onset_and_long_stop_fail(tmp_path):
    s = copy.deepcopy(series('B2'))
    t = RA.analyze(s)['runs'][0]['_t']
    gate0 = t['gate0']
    # The vehicle holds 2.55 m/s for 2.5 s more after gate 0 + 0.2 s, then the recorded deceleration follows
    # (re-timed by 2.5 s): the onset comes > 2 s after gate 0.
    hold_from, delay = gate0 + .2, 2.5
    before = [row for row in s['odom'] if row[0] < hold_from]
    held = [(tt, x, y, 2.55) for tt, x, y, _ in s['odom'] if hold_from <= tt < hold_from + delay]
    after = [(tt + delay, x, y, v) for tt, x, y, v in s['odom'] if tt >= hold_from]
    s['odom'] = before + held + after
    out, _, _ = run(tmp_path, s)
    r = out['runs'][0]
    assert r['decel_onset_s'] > 2.
    assert any('decel onset' in f and '> 2 s' in f for f in r['failures']), r['failures']


def test_no_arming_means_no_run(tmp_path):
    s = copy.deepcopy(series('B2'))
    s['status'] = [(t, dict(d, hil_safety=dict(arming=dict(armed=False)))) for t, d in s['status']]
    out, _, _ = run(tmp_path, s)
    assert out['runs'] == [] and out['result'] == 'FAIL'


def test_cli_json_and_plot(tmp_path):
    bag = write_bag(tmp_path / 'b2', series('B2'))
    code = RA.main([bag, '--json', str(tmp_path / 'out.json'), '--plot', str(tmp_path / 'plots')])
    out = json.loads((tmp_path / 'out.json').read_text())
    assert code == 0 and out['result'] == 'PASS'
    assert os.path.getsize(out['plots'][0]) > 10000
    assert RA.main([str(tmp_path / 'missing')]) == 2


def with_wheel(s, scale=1., stop_shift_s=0.):
    """The bench series plus a wheel_speed_report series derived from the localization speed (x ``scale``,
    re-timed by ``stop_shift_s``), the XM1 velocity-limit topics and the two extra IMUs."""
    s = copy.deepcopy(s)
    s['wheel'] = [(t + stop_shift_s, v * scale) for t, _, _, v in s['odom']]
    t0 = s['odom'][0][0]
    s['limit_default'] = [(t0, 3., 'api')]
    s['limit'] = [(t0 + .01, 3., 'api')]
    s['limit_current'] = [(t0 + .02, 3., 'api')]
    # The bench has no IMU: -1 m/s^2 on the primary, the sign flipped on the Raptor IMU, -1.2 on the NovAtel.
    s['imu'] = [(t, -1.) for t, _, _, _ in s['odom']]
    s['imu_dbw'] = [(t, 1.) for t, _, _, _ in s['odom']]
    s['imu_novatel'] = [(t, -1.2) for t, _, _, _ in s['odom']]
    return s


def test_wheel_speed_is_the_primary_speed_and_all_sources_are_reported(tmp_path):
    out, loaded, _ = run(tmp_path, with_wheel(series('B2'), scale=1.02))
    r = out['runs'][0]
    assert r['verdict'] == 'PASS' and r['speed_topic'] == RA.TOPICS['wheel']
    src = r['speed_sources']
    assert set(src) == {RA.TOPICS['wheel'], RA.TOPICS['odom']}
    assert src[RA.TOPICS['wheel']]['primary'] is True and src[RA.TOPICS['odom']]['primary'] is False
    # rad/s x 0.365 m round trip: the wheel speed reads 2 % above localization, the stops agree
    assert src[RA.TOPICS['wheel']]['speed_at_request_mps'] == pytest.approx(
        1.02 * src[RA.TOPICS['odom']]['speed_at_request_mps'], rel=.01)
    assert src[RA.TOPICS['wheel']]['stop_time_s'] == pytest.approx(src[RA.TOPICS['odom']]['stop_time_s'], abs=.1)
    assert loaded['wheel'][5][1] == pytest.approx(1.02 * series('B2')['odom'][5][3], abs=1e-4)


def test_stop_and_onset_come_from_the_wheel_speed_when_recorded(tmp_path):
    # Localization unchanged (PASS on its own); the wheel speed alone holds 2.55 m/s for 2.5 s more after gate 0
    # + 0.2 s (as in test_late_onset_and_long_stop_fail): the verdict follows the wheel speed.
    s = with_wheel(series('B2'))
    gate0 = RA.analyze(series('B2'))['runs'][0]['_t']['gate0']
    hold_from, delay = gate0 + .2, 2.5
    s['wheel'] = [row for row in s['wheel'] if row[0] < hold_from] + \
        [(t, 2.55) for t, _ in s['wheel'] if hold_from <= t < hold_from + delay] + \
        [(t + delay, v) for t, v in s['wheel'] if t >= hold_from]
    out, _, _ = run(tmp_path, s)
    r = out['runs'][0]
    odom = r['speed_sources'][RA.TOPICS['odom']]
    assert r['speed_topic'] == RA.TOPICS['wheel'] and r['decel_onset_s'] > 2.
    assert any('decel onset' in f for f in r['failures']), r['failures']
    assert r['stop_time_s'] == pytest.approx(odom['stop_time_s'] + delay, abs=.1)


def test_velocity_limit_imus_and_dbw_command_fields_are_reported(tmp_path):
    out, _, _ = run(tmp_path, with_wheel(series('B2')))
    r = out['runs'][0]
    lim = r['velocity_limit']
    for key in ('limit_default', 'limit', 'limit_current'):
        assert lim[RA.TOPICS[key]]['max_velocity'] == 3. and lim[RA.TOPICS[key]]['sender'] == 'api'
    imu = r['imu_peaks']
    assert imu[RA.TOPICS['imu']]['min_x'] == -1. and imu[RA.TOPICS['imu_dbw']]['max_x'] == 1.
    assert imu[RA.TOPICS['imu_novatel']]['min_x'] == -1.2 and r['imu_peak_decel_mps2'] == 1.
    f = r['dbw_cmd']['fields']
    assert f['accelerator_pedal_cmd']['speed_cmd']['max'] == 0. and 'accel_positive_jerk_limit' in \
        f['accelerator_pedal_cmd'] and 'control_type.value' in f['accelerator_pedal_cmd']
    assert f['brake_cmd']['decel_limit']['max'] == 0. and f['brake_cmd']['decel_negative_jerk_limit']['last'] == 2.5
    assert f['brake_cmd']['pedal_cmd']['max'] == 0. and 'enable' in f['brake_cmd']
    assert out['speed_source_order'][0] == RA.TOPICS['wheel']
