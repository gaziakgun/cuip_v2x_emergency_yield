#!/usr/bin/env python3
"""H2b run analysis: stopping through gate -> Raptor speed mode, measured from the session rosbag (read-only).

  python3 h2b_run_analysis.py <bag_dir> [--json out.json] [--plot out_dir] [--source cuip_v2x_emergency_yield]

Runs: one per coordinator arming (compact status hil_safety.arming.armed false -> true), ending at R1 (our gate
source removed after it was placed) or at the next arm / the end of the bag. Per run:

  latency_s           stop request (first coordinator status with executed_action request_stop) -> first gate
                      /control/command/control_cmd longitudinal.velocity == 0 (gate_target_drop_s: -> the gate's
                      target first falls, the start of its stop ramp)
  decel_onset_s       gate 0 -> first sustained deceleration (a < -0.3 m/s^2 for >= 0.2 s; a from the vehicle speed)
  stop_time_s, stop_distance_m
                      stop request -> v < 0.1 m/s (distance integrated from the speed)
  peak_decel_mps2, peak_jerk_mps3
                      from the stop request to the stop (0.2 s smoothing)
  hold_motion_m       distance travelled from the stop until the takeover, R1 or the run end (whichever first)
  dbw_cmd             Raptor commands from gate 0 to the stop: accelerator_pedal_cmd speed_cmd (min/max/last),
                      brake_cmd pedal_cmd (max), brake_cmd decel_limit and accelerator accel_limit (values seen);
                      dbw_cmd.fields: every numeric/bool field actually present in those two messages (min/max/last)
  speed_sources       the same stop measures from each speed source recorded (wheel speed, localization,
                      velocity_status), side by side
  imu_peaks           linear_acceleration.x min/max from the stop request to the stop, per IMU recorded (each in its
                      own sensor frame: compare signs with care)
  velocity_limit      max_velocity_default / max_velocity / current_max_velocity: the last value at or before the stop
                      request (else the first in the run), with its sender
  takeover_s          stop request -> first Raptor report enabled false (B), and the operation mode leaving AUTONOMOUS

PASS per run (H2B_SESSION_COMMANDS.md): decel onset <= 2.0 s after gate 0; stop within 15 m of the stop request;
no motion > 0.2 m while held. inject_to_request_ok (first BSM -> stop request <= 1.5 s) is reported beside the
verdict, not part of it. A run without a stop request is reported, never PASS. A run that reproduces a missing
deceleration (D1) is reported FAIL with "no decel onset": the analysis is a measurement, not a safety acceptance.

Speed (decel onset, stop, hold): /raptor_dbw_interface/wheel_speed_report when recorded (mean of the four wheels,
rad/s x --wheel-radius, 0.365 m = the Pacifica vehicle_info / raptor_dbw_interface value), else
/localization/kinematic_state, else /vehicle/status/velocity_status. velocity_status is computed by
raptor_dbw_interface from the same wheel speeds, so it is not independent of them; localization is.
Exit status: 0 every run PASS, 1 any run FAIL or no run, 2 the bag cannot be evaluated.
"""
import argparse
import json
import math
import os
import sys

SOURCE = 'cuip_v2x_emergency_yield'
DBW_NS = '/raptor_dbw_interface'
TOPICS = dict(
    status='/v2x/emergency_yield/status', bsm='/v2x_hil/observations/bsm', control='/control/command/control_cmd',
    is_stopped='/control/vehicle_cmd_gate/is_stopped', velocity='/vehicle/status/velocity_status',
    odom='/localization/kinematic_state', mode='/api/operation_mode/state', imu='/sensing/imu/imu_data',
    accel_cmd=DBW_NS + '/accelerator_pedal_cmd', brake_cmd=DBW_NS + '/brake_cmd',
    brake_report=DBW_NS + '/brake_report', accelerator_pedal_report=DBW_NS + '/accelerator_pedal_report',
    steering_report=DBW_NS + '/steering_report', wheel=DBW_NS + '/wheel_speed_report',
    imu_dbw=DBW_NS + '/imu/data_raw', imu_novatel='/sensing/novatel/oem7/imu/data',
    limit_default='/planning/scenario_planning/max_velocity_default',
    limit='/planning/scenario_planning/max_velocity',
    limit_current='/planning/scenario_planning/current_max_velocity')
DBW_REPORTS = ('brake_report', 'accelerator_pedal_report', 'steering_report')
SPEED_KEYS = ('wheel', 'odom', 'velocity')            # primary first (decel onset, stop, hold)
IMU_KEYS = ('imu', 'imu_dbw', 'imu_novatel')          # 'imu' (/sensing/imu/imu_data) is the primary for accel
LIMIT_KEYS = ('limit_default', 'limit', 'limit_current')
CMD_FIELD_KEYS = dict(accel_cmd='accelerator_pedal_cmd', brake_cmd='brake_cmd')
WHEEL_RADIUS_M = .365
AUTONOMOUS = 2

ONSET_ACCEL_MPS2 = -.3
ONSET_SUSTAIN_S = .2
STOPPED_MPS = .1
SMOOTH_S = .2
PASS_ONSET_S = 2.
PASS_STOP_M = 15.
PASS_HOLD_M = .2
INJECT_TO_REQUEST_MAX_S = 1.5   # reported (inject_to_request_ok), not part of the verdict


# ---------------------------------------------------------------- bag input
def _storage_id(bag_dir):
    meta = os.path.join(bag_dir, 'metadata.yaml')
    if os.path.isfile(meta):
        for line in open(meta):
            if 'storage_identifier:' in line:
                return line.split(':', 1)[1].strip()
    return 'sqlite3'


def _stamp(stamp, receive_t, max_offset_s=1.):
    """The message's header stamp (s) when it is set and within ``max_offset_s`` of the bag receive time (the
    speed series then has no receive jitter); else the receive time."""
    t = stamp.sec + stamp.nanosec / 1e9
    return t if t > 0 and abs(t - receive_t) <= max_offset_s else receive_t


def scalar_fields(m, prefix=''):
    """{field: value} for every bool/int/float field of a message, nested messages flattened one level deep
    (e.g. control_type.value): whatever the message version on the vehicle actually carries."""
    out = {}
    for name in m.get_fields_and_field_types():
        v = getattr(m, name)
        if isinstance(v, (bool, int, float)):
            out[prefix + name] = v
        elif not prefix and hasattr(v, 'get_fields_and_field_types'):
            out.update(scalar_fields(v, name + '.'))
    return out


def load_series(bag_dir, imu_topic=TOPICS['imu'], wheel_radius=WHEEL_RADIUS_M):
    """Every series the analysis uses, keyed by TOPICS name; times in seconds (bag receive time)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    topics = dict(TOPICS, imu=imu_topic)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id=_storage_id(bag_dir)),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    by_topic = {v: k for k, v in topics.items() if v in types}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(by_topic)))
    classes = {t: get_message(types[t]) for t in by_topic}
    s = {k: [] for k in topics}
    s.update({k + '_fields': [] for k in CMD_FIELD_KEYS})
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic not in classes:
            continue
        key, t, m = by_topic[topic], stamp / 1e9, deserialize_message(data, classes[topic])
        if key == 'status':
            try:
                s[key].append((t, json.loads(m.data)))
            except ValueError:
                pass
        elif key == 'bsm':
            s[key].append((t,))
        elif key == 'control':
            s[key].append((t, float(m.longitudinal.velocity), float(m.longitudinal.acceleration)))
        elif key == 'is_stopped':
            s[key].append((t, tuple(m.requested_sources)))
        elif key == 'velocity':
            s[key].append((_stamp(m.header.stamp, t), float(m.longitudinal_velocity)))
        elif key == 'odom':
            v = m.twist.twist.linear
            s[key].append((_stamp(m.header.stamp, t), m.pose.pose.position.x, m.pose.pose.position.y,
                           math.hypot(v.x, v.y)))
        elif key == 'mode':
            s[key].append((t, int(m.mode), bool(m.is_autoware_control_enabled)))
        elif key in IMU_KEYS:
            s[key].append((t, float(m.linear_acceleration.x)))
        elif key == 'wheel':
            mean = (m.front_left + m.front_right + m.rear_left + m.rear_right) / 4.
            s[key].append((_stamp(m.header.stamp, t), float(mean) * wheel_radius))
        elif key in LIMIT_KEYS:
            s[key].append((t, float(m.max_velocity), str(m.sender)))
        elif key == 'accel_cmd':
            s[key].append((t, float(m.speed_cmd), float(m.pedal_cmd), float(m.accel_limit), bool(m.enable)))
            s[key + '_fields'].append((t, scalar_fields(m)))
        elif key == 'brake_cmd':
            s[key].append((t, float(m.pedal_cmd), float(m.decel_limit), bool(m.enable)))
            s[key + '_fields'].append((t, scalar_fields(m)))
        elif key in DBW_REPORTS:
            s[key].append((t, bool(m.enabled)))
    s['_topics'] = sorted(by_topic)
    return s


# ---------------------------------------------------------------- signal helpers
def speed_sources(s):
    """[(key, [(t, |v|)], topic)] for every speed source recorded, the primary first (SPEED_KEYS order)."""
    out = []
    for key in SPEED_KEYS:
        rows = s.get(key) or []
        if rows:
            series = [(row[0], row[3]) for row in rows] if key == 'odom' else [(row[0], abs(row[1])) for row in rows]
            out.append((key, series, TOPICS[key]))
    return out


def speed_series(s):
    """The primary speed: wheel speed if recorded, else localization, else velocity_status."""
    src = speed_sources(s)
    return (src[0][1], src[0][2]) if src else ([], TOPICS['odom'])


def field_summary(rows):
    """{field: {min, max, last}} over [(t, {field: value})]."""
    out = {}
    for _, fields in rows:
        for k, v in fields.items():
            v = float(v)
            e = out.setdefault(k, dict(min=v, max=v, last=v))
            e['min'], e['max'], e['last'] = min(e['min'], v), max(e['max'], v), v
    return {k: {kk: round(vv, 3) for kk, vv in e.items()} for k, e in sorted(out.items())}


def smooth(series, window_s=SMOOTH_S):
    """Centered moving average over ``window_s`` (time-based; uneven sampling is fine)."""
    out, n, j0, j1, acc = [], len(series), 0, 0, 0.
    for i in range(n):
        t = series[i][0]
        while j1 < n and series[j1][0] <= t + window_s / 2:
            acc += series[j1][1]
            j1 += 1
        while series[j0][0] < t - window_s / 2:
            acc -= series[j0][1]
            j0 += 1
        out.append((t, acc / (j1 - j0)))
    return out


def derivative(series, half_window_s=.1):
    """Windowed central difference of a (t, value) series: (v(t+h) - v(t-h)) / 2h with the nearest samples at
    least h away on each side (h = ``half_window_s``); robust to uneven sampling."""
    out, n, lo, hi = [], len(series), 0, 0
    for i in range(n):
        t = series[i][0]
        while lo + 1 < i and series[lo + 1][0] <= t - half_window_s:
            lo += 1
        hi = max(hi, i)
        while hi < n - 1 and series[hi][0] < t + half_window_s:
            hi += 1
        a, b = series[lo], series[hi]
        if a[0] <= t - half_window_s * .5 and b[0] >= t + half_window_s * .5 and b[0] > a[0]:
            out.append((t, (b[1] - a[1]) / (b[0] - a[0])))
    return out


def integrate(series, t0, t1):
    """Integral of |value| dt over [t0, t1] (trapezoid on the samples inside)."""
    pts = [(t, abs(v)) for t, v in series if t0 <= t <= t1]
    return sum((b[0] - a[0]) * (a[1] + b[1]) / 2 for a, b in zip(pts, pts[1:]))


def first(series, t0, pred, t1=math.inf):
    for row in series:
        if t0 <= row[0] <= t1 and pred(row):
            return row[0]
    return None


def sustained_below(series, t0, threshold, sustain_s, t1=math.inf):
    """Start time of the first stretch after t0 with value < threshold for >= sustain_s."""
    start = None
    for t, v in series:
        if t < t0 or t > t1:
            continue
        if v < threshold:
            start = t if start is None else start
            if t - start >= sustain_s:
                return start
        else:
            start = None
    return None


def disengaged(reports, t_arm, t_req, t_end):
    """First report with enabled false after t_req, once the report was enabled in this run (a transition)."""
    was = False
    for t, enabled in reports:
        if t < t_arm or t > t_end:
            continue
        if enabled:
            was = True
        elif was and t >= t_req:
            return t
    return None


def _armed(status):
    return bool(((status.get('hil_safety') or {}).get('arming') or {}).get('armed'))


# ---------------------------------------------------------------- analysis
def segment_runs(s, source=SOURCE):
    """[(t_arm, t_end, t_r1)] from the coordinator status and the gate's requested sources."""
    arms, prev = [], False
    for t, st in s.get('status') or []:
        armed = _armed(st)
        if armed and not prev:
            arms.append(t)
        prev = armed
    if not arms:
        return []
    end_of_bag = max([row[0] for k in ('status', 'control', 'velocity', 'odom', 'wheel', 'is_stopped')
                      for row in s.get(k) or []])
    runs = []
    for i, t_arm in enumerate(arms):
        t_next = arms[i + 1] if i + 1 < len(arms) else end_of_bag
        placed, t_r1 = None, None
        for t, sources in s.get('is_stopped') or []:
            if not t_arm <= t <= t_next:
                continue
            if source in sources and placed is None:
                placed = t
            elif placed is not None and source not in sources:
                t_r1 = t
                break
        runs.append((t_arm, t_r1 if t_r1 is not None else t_next, t_r1))
    return runs


def analyze_run(s, t_arm, t_end, t_r1, source=SOURCE):
    speed, speed_topic = speed_series(s)
    accel = derivative(smooth(speed))
    jerk = derivative(smooth(accel))
    r = dict(t_arm=round(t_arm, 3), t_end=round(t_end, 3), r1=t_r1 is not None, speed_topic=speed_topic)
    inject = first(s.get('bsm') or [], t_arm, lambda row: True, t_end)
    t_req = first(s.get('status') or [], t_arm, lambda row: row[1].get('executed_action') == 'request_stop', t_end)
    r['inject_to_request_s'] = None if inject is None or t_req is None else round(t_req - inject, 3)
    r['inject_to_request_ok'] = None if r['inject_to_request_s'] is None else \
        r['inject_to_request_s'] <= INJECT_TO_REQUEST_MAX_S
    if t_req is None:
        r.update(verdict='NO STOP REQUEST', failures=['no stop request in this run'])
        return r
    v_req = next((v for t, v in speed if t >= t_req), None)
    r['speed_at_request_mps'] = None if v_req is None else round(v_req, 3)
    t_gate0 = first(s.get('control') or [], t_req, lambda row: abs(row[1]) < 1e-3, t_end)
    v_gate = next((row[1] for row in s.get('control') or [] if row[0] >= t_req), None)
    t_drop = None if v_gate is None else first(s.get('control') or [], t_req, lambda row: row[1] < v_gate - .05, t_end)
    r['gate_target_drop_s'] = None if t_drop is None else round(t_drop - t_req, 3)
    t_in_gate = first(s.get('is_stopped') or [], t_req, lambda row: source in row[1], t_end)
    r['latency_s'] = None if t_gate0 is None else round(t_gate0 - t_req, 3)
    r['own_source_in_gate_s'] = None if t_in_gate is None else round(t_in_gate - t_req, 3)
    # Takeover: the first Raptor report enabled false after the request (once enabled in this run); the operation
    # mode leaving AUTONOMOUS. What happens after the takeover is the safety driver's, not the system's.
    takeovers = [disengaged(s.get(k) or [], t_arm, t_req, t_end) for k in DBW_REPORTS]
    takeovers = [t for t in takeovers if t is not None]
    t_takeover = min(takeovers) if takeovers else None
    t_mode = first(s.get('mode') or [], t_req, lambda row: row[1] != AUTONOMOUS, t_end)
    t_system_end = min([t for t in (t_takeover, t_mode, t_end) if t is not None])
    t_stop = first(speed, t_req, lambda row: row[1] < STOPPED_MPS, t_end)
    system_stop = t_stop is not None and t_stop <= t_system_end
    onset = None if t_gate0 is None else sustained_below(accel, t_gate0, ONSET_ACCEL_MPS2, ONSET_SUSTAIN_S,
                                                          min(t_stop if t_stop is not None else t_end, t_system_end))
    r['decel_onset_s'] = None if onset is None else round(onset - t_gate0, 3)
    r['stop_time_s'] = None if t_stop is None else round(t_stop - t_req, 3)
    r['stop_distance_m'] = round(integrate(speed, t_req, t_stop if t_stop is not None else t_end), 3)
    window = (t_req, t_stop if t_stop is not None else t_end)
    r['peak_decel_mps2'] = round(-min([a for t, a in accel if window[0] <= t <= window[1]] or [0.]), 3)
    r['peak_jerk_mps3'] = round(max([abs(j) for t, j in jerk if window[0] <= t <= window[1]] or [0.]), 3)
    imu = [a for t, a in s.get('imu') or [] if window[0] <= t <= window[1]]
    r['imu_peak_decel_mps2'] = round(-min(imu), 3) if imu else None
    r['imu_peaks'] = {}
    for key in IMU_KEYS:
        xs = [a for t, a in s.get(key) or [] if window[0] <= t <= window[1]]
        if xs:
            r['imu_peaks'][TOPICS[key]] = dict(min_x=round(min(xs), 3), max_x=round(max(xs), 3), samples=len(xs))
    r['stopped_before_takeover'] = system_stop
    r['takeover_s'] = None if t_takeover is None else round(t_takeover - t_req, 3)
    r['mode_left_autonomous_s'] = None if t_mode is None else round(t_mode - t_req, 3)
    hold_end = min([t for t in (t_takeover, t_r1, t_end) if t is not None])
    r['hold_window_s'] = None if t_stop is None else round(max(0., hold_end - t_stop), 3)
    r['hold_motion_m'] = None if t_stop is None else round(integrate(speed, t_stop, hold_end), 3)
    # Every speed source side by side (each with its own stop time; the hold ends at the same moment).
    r['speed_sources'] = {}
    for _, series, topic in speed_sources(s):
        ts = first(series, t_req, lambda row: row[1] < STOPPED_MPS, t_end)
        vr = next((v for t, v in series if t >= t_req), None)
        acc_s = derivative(smooth(series))
        win = (t_req, ts if ts is not None else t_end)
        r['speed_sources'][topic] = dict(
            primary=topic == speed_topic, samples=len(series),
            speed_at_request_mps=None if vr is None else round(vr, 3),
            stop_time_s=None if ts is None else round(ts - t_req, 3),
            stop_distance_m=round(integrate(series, t_req, ts if ts is not None else t_end), 3),
            peak_decel_mps2=round(-min([a for t, a in acc_s if win[0] <= t <= win[1]] or [0.]), 3),
            hold_motion_m=None if ts is None else round(integrate(series, ts, max(ts, hold_end)), 3))
    # The velocity limit in force: the last value at or before the stop request, else the first in the run.
    r['velocity_limit'] = {}
    for key in LIMIT_KEYS:
        rows = [row for row in s.get(key) or [] if row[0] <= t_end]
        row = next((x for x in reversed(rows) if x[0] <= t_req), None) or \
            next((x for x in rows if x[0] >= t_arm), None)
        if row is not None:
            r['velocity_limit'][TOPICS[key]] = dict(max_velocity=round(row[1], 3), sender=row[2],
                                                    at_s=round(row[0] - t_req, 3))
    # Raptor commands from gate 0 to the stop (D1: speed_cmd only; pedal 0; decel limit 0 in the CAN frame).
    lo = t_gate0 if t_gate0 is not None else t_req
    hi = t_stop if t_stop is not None else t_end
    acc = [row for row in s.get('accel_cmd') or [] if lo <= row[0] <= hi]
    brk = [row for row in s.get('brake_cmd') or [] if lo <= row[0] <= hi]
    r['dbw_cmd'] = dict(
        samples=dict(accelerator_pedal_cmd=len(acc), brake_cmd=len(brk)),
        speed_cmd=None if not acc else dict(min=round(min(x[1] for x in acc), 3), max=round(max(x[1] for x in acc), 3),
                                            last=round(acc[-1][1], 3)),
        accel_pedal_cmd_max=None if not acc else round(max(x[2] for x in acc), 3),
        accel_limit_values=sorted({round(x[3], 3) for x in acc}) or None,
        brake_pedal_cmd_max=None if not brk else round(max(x[1] for x in brk), 3),
        brake_decel_limit_values=sorted({round(x[2], 3) for x in brk}) or None,
        fields={name: field_summary([row for row in s.get(key + '_fields') or [] if lo <= row[0] <= hi])
                for key, name in CMD_FIELD_KEYS.items()})
    failures = []
    if t_gate0 is None:
        failures.append('gate control_cmd never reached velocity 0')
    if onset is None:
        failures.append('no decel onset (a < -0.3 m/s^2 for >= 0.2 s) after gate 0')
    elif onset - t_gate0 > PASS_ONSET_S:
        failures.append(f'decel onset {onset - t_gate0:.2f} s after gate 0 > {PASS_ONSET_S:g} s')
    if t_stop is None:
        failures.append('never stopped (v < 0.1 m/s) in the run')
    elif not system_stop:
        failures.append('not stopped before the takeover / disengagement (the safety driver stopped it)')
    elif r['stop_distance_m'] > PASS_STOP_M:
        failures.append(f'stopped {r["stop_distance_m"]:.1f} m after the stop request > {PASS_STOP_M:g} m')
    if r['hold_motion_m'] is not None and r['hold_motion_m'] > PASS_HOLD_M:
        failures.append(f'moved {r["hold_motion_m"]:.2f} m while held > {PASS_HOLD_M:g} m')
    r['failures'] = failures
    r['verdict'] = 'PASS' if not failures else 'FAIL'
    r['_t'] = dict(req=t_req, gate0=t_gate0, onset=onset, stop=t_stop, takeover=t_takeover, r1=t_r1, inject=inject)
    return r


def analyze(s, source=SOURCE):
    runs = [analyze_run(s, *seg, source=source) for seg in segment_runs(s, source)]
    ok = bool(runs) and all(r['verdict'] == 'PASS' for r in runs)
    return dict(result='PASS' if ok else 'FAIL', runs=runs, topics=s.get('_topics'),
                criteria=dict(decel_onset_max_s=PASS_ONSET_S, stop_distance_max_m=PASS_STOP_M,
                              hold_motion_max_m=PASS_HOLD_M, onset_accel_mps2=ONSET_ACCEL_MPS2,
                              onset_sustain_s=ONSET_SUSTAIN_S, stopped_mps=STOPPED_MPS,
                              inject_to_request_max_s=INJECT_TO_REQUEST_MAX_S),
                speed_source_order=[TOPICS[k] for k in SPEED_KEYS],
                note='measurement only; a reproduced hazard is a FAIL, never a safety acceptance')


# ---------------------------------------------------------------- plot
def plot(s, result, out_dir):
    """One PNG per run: speed (ego, gate target, Raptor speed_cmd; same unit), acceleration, brake pedal_cmd,
    and the mode lane (AUTONOMOUS, DBW enabled), sharing the time axis. Returns the file paths."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    os.makedirs(out_dir, exist_ok=True)
    speed, speed_topic = speed_series(s)
    others = [(series, topic) for _, series, topic in speed_sources(s) if topic != speed_topic]
    accel = derivative(smooth(speed))
    ink, grid = '#1f2328', '#d0d7de'
    blue, orange, green, red, grey = '#0072B2', '#E69F00', '#009E73', '#D55E00', '#6e7781'
    other_colors = ('#56B4E9', '#CC79A7')
    paths = []
    for i, r in enumerate(result['runs']):
        t0 = r['t_arm']
        tr = r.get('_t') or {}
        lo = (tr.get('req') or t0) - 3.
        hi = min(r['t_end'], (tr.get('stop') or r['t_end']) + 8.)
        sel = lambda series: [row for row in series if lo <= row[0] <= hi]
        fig, ax = plt.subplots(4, 1, sharex=True, figsize=(10, 9), gridspec_kw=dict(height_ratios=[3, 2, 1.3, 1.1]))
        x = lambda rows: [row[0] - lo for row in rows]
        a0 = ax[0]
        a0.plot(x(sel(speed)), [v for _, v in sel(speed)], color=blue, lw=2,
                label=f'ego speed ({speed_topic.rsplit("/", 1)[-1]})')
        for (series, topic), color in zip(others, other_colors):
            a0.plot(x(sel(series)), [v for _, v in sel(series)], color=color, lw=1.2,
                    label=topic.rsplit('/', 1)[-1])
        ctl = sel(s.get('control') or [])
        a0.step(x(ctl), [v for _, v, _ in ctl], where='post', color=orange, lw=2, label='gate target velocity')
        acc = sel(s.get('accel_cmd') or [])
        if acc:
            a0.step(x(acc), [row[1] for row in acc], where='post', color=green, lw=2, ls='--', label='Raptor speed_cmd')
        a0.set_ylabel('m/s')
        a0.legend(loc='upper right', frameon=False)
        a1 = ax[1]
        a1.plot(x(sel(accel)), [a for _, a in sel(accel)], color=blue, lw=2, label='ego acceleration (from speed)')
        imu = sel(s.get('imu') or [])
        if imu:
            a1.plot(x(imu), [a for _, a in imu], color=grey, lw=1, label='IMU linear_acceleration.x')
        a1.axhline(ONSET_ACCEL_MPS2, color=grey, lw=1, ls=':')
        a1.set_ylabel('m/s²')
        a1.legend(loc='lower right', frameon=False)
        brk = sel(s.get('brake_cmd') or [])
        ax[2].step(x(brk), [row[1] for row in brk], where='post', color=red, lw=2)
        ax[2].set_ylabel('brake\npedal_cmd')
        mode = sel(s.get('mode') or [])
        ax[3].step(x(mode), [1. if m == AUTONOMOUS else 0. for _, m, _ in mode], where='post', color=blue, lw=2,
                   label='AUTONOMOUS')
        rep = sel(s.get('brake_report') or [])
        ax[3].step(x(rep), [.5 if e else -.5 for _, e in rep], where='post', color=green, lw=2,
                   label='DBW enabled (brake report)')
        ax[3].set_yticks([])
        ax[3].legend(loc='right', frameon=False, ncol=2)
        ax[3].set_xlabel(f's (from {lo:.1f})')
        for name, key in (('stop request', 'req'), ('gate 0', 'gate0'), ('decel onset', 'onset'), ('stopped', 'stop'),
                          ('takeover', 'takeover')):
            t = tr.get(key)
            if t is not None and lo <= t <= hi:
                for a in ax:
                    a.axvline(t - lo, color=grey, lw=1, ls='--')
                ax[0].annotate(name, (t - lo, ax[0].get_ylim()[1]), rotation=90, va='top', ha='right', fontsize=8,
                               color=ink)
        for a in ax:
            a.grid(True, color=grid, lw=.6)
            for side in ('top', 'right'):
                a.spines[side].set_visible(False)
        fig.suptitle(f'H2b run {i + 1}: {r["verdict"]}' + (' — ' + '; '.join(r['failures']) if r.get('failures') else ''),
                     fontsize=10, color=ink)
        fig.tight_layout()
        path = os.path.join(out_dir, f'h2b_run_{i + 1}.png')
        fig.savefig(path, dpi=110)
        plt.close(fig)
        paths.append(path)
    return paths


def public(result):
    out = dict(result)
    out['runs'] = [{k: v for k, v in r.items() if not k.startswith('_')} for r in result['runs']]
    return out


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('bag')
    p.add_argument('--json', default='', help='write the result here ("-" = stdout)')
    p.add_argument('--plot', default='', help='write one PNG per run into this directory')
    p.add_argument('--source', default=SOURCE)
    p.add_argument('--imu-topic', default=TOPICS['imu'])
    p.add_argument('--wheel-radius', type=float, default=WHEEL_RADIUS_M,
                   help='m; wheel_speed_report is rad/s per wheel (default %(default)s, Pacifica)')
    o = p.parse_args(argv)
    try:
        s = load_series(o.bag, o.imu_topic, o.wheel_radius)
    except Exception as exc:     # noqa: BLE001 - unreadable bag
        print(f'cannot evaluate {o.bag}: {type(exc).__name__}: {exc}', file=sys.stderr)
        return 2
    result = analyze(s, o.source)
    if o.plot:
        result['plots'] = plot(s, result, o.plot)
    out = public(result)
    text = json.dumps(out, indent=2, default=str)
    if o.json == '-':
        print(text)
    elif o.json:
        with open(o.json, 'w') as f:
            f.write(text + '\n')
    for i, r in enumerate(out['runs']):
        print(f'run {i + 1}: {r["verdict"]}; latency {r.get("latency_s")} s, onset {r.get("decel_onset_s")} s, '
              f'stop {r.get("stop_time_s")} s / {r.get("stop_distance_m")} m, hold motion {r.get("hold_motion_m")} m'
              + ('; ' + '; '.join(r['failures']) if r.get('failures') else ''), file=sys.stderr)
    if not out['runs']:
        print('no run (no arming in the coordinator status)', file=sys.stderr)
    return 0 if out['result'] == 'PASS' else 1


if __name__ == '__main__':
    sys.exit(main())
