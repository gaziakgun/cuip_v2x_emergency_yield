"""Architecture C fault campaign (feature/arch-c-native). BENCH ONLY — NO PHYSICAL VEHICLE.

Same bench as the architecture review's native campaign (B11 plant/world, real installed vehicle_cmd_gate, one
isolated localhost domain, bench code from vehicle_shadow_ws with the stop-path monitor OFF), the same scenario
functions and the same motion metric (native_compare.py, imported unchanged). Two layouts:

  --arch c       vehicle_hil_stop_only.launch.py (yield 989be2c: Y1/Y2/Y6, arming, H2 lock) with the BENCH H2
                 OVERRIDE (bench_h2_override_mps, refused outside isolation) so the moving-vehicle faults can run,
                 plus the hil_test_station process as the ONLY injector and operator (arm, confirm).
  --arch native  hil_stop_only.launch.py from the environment's yield install (7bccd21 = native-unfixed), for the
                 new variants only (F8 at 1/3/5 s, F9 trajectory/route).

Scenarios (10 offsets each, the native offsets):
  F8@D     gate restart while held; the gate stays down D s (0.33 = the bench's natural restart, 1, 3, 5)
  F9:K     context loss K = localization | trajectory | route, before / during the encounter
  F10      supervisor SIGKILL / SIGSTOP (native offsets);  F10w: SIGKILL at confirm-Δ (release-window sweep)
  F11a/b   gate frozen at the confirm (+ coordinator SIGKILL)
  H2       H2-locked stationary checks with the REAL profile limit (no override) — see h2_checks()

  python3 c_compare.py --arch c --out DIR [--scenarios F8@0.33,F9:route,...] [--limit N] [--vehicle-domain 146]

Repository copy (tools/bench, 2026-12-22): the external bench pieces are found through environment variables
(defaults: the development machine's paths): ARCH_C_SHADOW_TEST (vehicle_test_tools/test of the panel repo, for
test_stop_bridge_b11 and stop_path_fault_campaign), ARCH_C_NATIVE_COMPARE (native_compare.py). make_stack() also
takes the profile (vehicle_hil_stop_only or vehicle_hil_h2b), a plant command and extra station arguments.
"""
import argparse
import importlib.util
import json
import os
import queue
import signal
import subprocess
import sys
import threading
import time
import traceback
from pathlib import Path

SHADOW_TEST = Path(os.environ.get('ARCH_C_SHADOW_TEST', Path.home() / (
    'v2x_emergency_ws/vehicle_shadow_ws/src/fake_srm_ws/src/vehicle_test_tools/test')))
NATIVE = Path(os.environ.get('ARCH_C_NATIVE_COMPARE', Path.home() / (
    'v2x_emergency_ws/validation/architecture_review_20261218/native_compare.py')))
sys.path.insert(0, str(SHADOW_TEST))
C_STATE_FILE = '/tmp/cuip_v2x_emergency_yield_vehicle_hil_supervisor_state.json'
STATE_FILES = {'vehicle_hil_stop_only': C_STATE_FILE,
               'vehicle_hil_h2b': '/tmp/cuip_v2x_emergency_yield_vehicle_hil_h2b_supervisor_state.json'}
BENCH_H2_OVERRIDE = 12.            # > cruise 8 m/s; bench only
F10W = ['confirm-0.05', 'confirm-0.1', 'confirm-0.15', 'confirm-0.2', 'confirm-0.25', 'confirm-0.3', 'confirm-0.4',
        'confirm-0.5', 'confirm-1', 'confirm-2']


def load_native():
    spec = importlib.util.spec_from_file_location('native_compare', NATIVE)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


N = load_native()


class Station:
    """The hil_test_station process: stdin commands, JSON results on stdout."""

    def __init__(self, logs, domain, extra_args=()):
        from vehicle_test_tools.bench_stack import localhost_env
        self.log = open(Path(logs) / 'station.log', 'a')
        self.p = subprocess.Popen(['ros2', 'run', 'cuip_v2x_emergency_yield', 'hil_test_station',
                                   '--status-socket', str(Path(logs) / 'station.sock'), *extra_args],
                                  env=localhost_env(domain), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=self.log, text=True, start_new_session=True, bufsize=1)
        self.results = queue.Queue()
        threading.Thread(target=self.reader, daemon=True).start()
        first = self.results.get(timeout=30.)
        if not first.get('ok'):
            raise RuntimeError(f'station did not start: {first}')

    def reader(self):
        for line in self.p.stdout:
            self.log.write(line)
            self.log.flush()
            try:
                self.results.put(json.loads(line))
            except ValueError:
                pass

    def cmd(self, line, timeout=30.):
        while not self.results.empty():
            self.results.get_nowait()
        self.p.stdin.write(line + '\n')
        self.p.stdin.flush()
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                r = self.results.get(timeout=max(.01, end - time.monotonic()))
            except queue.Empty:
                break
            if r.get('command') == line:
                return r
        raise RuntimeError(f'station: no answer to {line!r}')

    def stop(self):
        if self.p.poll() is None:
            try:
                self.p.stdin.write('quit\n')
                self.p.stdin.flush()
                self.p.wait(10.)
            except (OSError, subprocess.TimeoutExpired):
                os.killpg(self.p.pid, signal.SIGKILL)


def make_stack(arch, logs, domain, profile='vehicle_hil_stop_only', plant_cmd=None, station_args=(),
               raptor_args=()):
    from vehicle_test_tools import bench_world as W
    from vehicle_test_tools.bench_stack import HIL_STATE_FILE, Proc, Stack, domain_nodes, wait

    class BenchStack(Stack):
        """Coordinator + supervisor in the vehicle domain; observer there too (as native_compare.NativeStack)."""
        state_file = STATE_FILES[profile] if arch == 'c' else HIL_STATE_FILE
        station = None
        raptor_proc = None
        status_detail = False        # bench_status_detail:=true (the profile itself has the detailed status off)

        def open_replica_observer(self):
            replica, self.replica = self.replica, self.vehicle
            bsm, self.bsm_source = self.bsm_source, arch != 'c'      # C: the station is the only injector
            try:
                super().open_replica_observer()
            finally:
                self.replica, self.bsm_source = replica, bsm
            if arch == 'c':
                self.robs.create_timer(.02, self.move_ambulance)
                # The evaluator reads both coordinator topics: the compact status (/status, 10 Hz; same key names
                # as the full one, read by bench_stack unchanged) and, when enabled, the detailed one (1 Hz).
                from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
                from std_msgs.msg import String
                latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
                self.robs.create_subscription(String, '/v2x/emergency_yield/status_detail',
                                              lambda m: self.on_json('coordinator_detail', m), latched)
            self.route_state_pub = None

        def coordinator_detail(self, max_age=3.):
            return self.status('coordinator_detail', max_age) or {}

        def route_state(self, set_):
            """Route loss: a second /api/routing/state publisher appears and publishes UNSET; the coordinator's
            single-publisher rule then invalidates its route state (route not SET / untrusted). Restore: the
            second publisher is destroyed (the next run's coordinator restart reads the plant's latched SET)."""
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            from autoware_adapi_v1_msgs.msg import RouteState
            if not set_ and self.route_state_pub is None:
                latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
                self.route_state_pub = self.robs.create_publisher(RouteState, '/api/routing/state', latched)
                self.route_state_pub.publish(RouteState(state=RouteState.UNSET))
            elif set_ and self.route_state_pub is not None:
                self.robs.destroy_publisher(self.route_state_pub)
                self.route_state_pub = None
            self.note('harness', ('route_state', 'restored' if set_ else 'lost (second publisher, UNSET)'))

        def start_launch(self):
            if arch == 'c':
                cmd = ['ros2', 'launch', 'cuip_v2x_emergency_yield', f'{profile}.launch.py',
                       f'authorize_hil:={profile}', 'vehicle_model:=pacifica']
                if self.h2_override and profile == 'vehicle_hil_stop_only':
                    cmd.append(f'bench_h2_override_mps:={self.h2_override}')
                if self.status_detail:
                    cmd.append('bench_status_detail:=true')
            else:
                cmd = ['ros2', 'launch', 'cuip_v2x_emergency_yield', 'hil_stop_only.launch.py',
                       'authorize_hil:=hil_stop_only', 'vehicle_model:=pacifica']
            self.launch = Proc(self.logs, f'{arch}_launch', cmd, self.vehicle)

        # ---- the station as injector (C)
        def set_amb(self, gap, v, y=W.LANE_WIDTH):
            super().set_amb(gap, v, y)
            if self.station is not None:
                with self.lock:
                    amb = dict(self.amb)
                lat, lon = W.projection().inverse(amb['x'], amb['y'])
                if (self.station.cmd('status')['status']['injector'] or {}).get('active'):
                    self.station.cmd('inject stop')
                r = self.station.cmd(f'inject start {lat:.9f} {lon:.9f} 90 {v} 600')
                if not r.get('ok'):
                    raise RuntimeError(f'inject start refused: {r}')

        def set_amb_speed(self, v):
            super().set_amb_speed(v)
            if self.station is not None:
                self.station.cmd(f'inject speed {v}')

        def clear_amb(self):
            super().clear_amb()
            if self.station is not None:
                self.station.cmd('inject stop')

        def confirm(self):
            if self.station is None:
                return super().confirm()
            r = self.station.cmd('confirm')
            self.note('operator', ('confirm', r.get('ok'), str(r.get('message'))[:120]))
            return r.get('ok'), r.get('message')

        def hil_processes(self):
            return [c for c in super().hil_processes() if 'c_compare' not in c]

        def start(self, backend=False, bridges=False):
            if self.hil_processes():
                raise RuntimeError(f'another HIL coordinator is running: {self.hil_processes()}')
            if domain_nodes(self.vehicle):
                raise RuntimeError(f'domain {self.vehicle} not empty')
            for f in (HIL_STATE_FILE, *STATE_FILES.values()):
                if os.path.exists(f):
                    os.remove(f)
            osm = W.write_osm(self.logs)
            self.loader = Proc(self.logs, 'map_loader', W.map_loader_command(osm), self.vehicle)
            self.plant = Proc(self.logs, 'plant', [*(plant_cmd or ['ros2', 'run', 'vehicle_test_tools',
                                                                   'vehicle_test_bench_plant']),
                                                   '--vehicle-domain', str(self.vehicle), '--cruise', str(self.cruise),
                                                   '--tau', str(self.tau), '--log-file', str(self.logs / 'plant.jsonl')],
                              self.vehicle, stdin=subprocess.PIPE)
            self.open_vehicle_observer()
            self.start_gate()
            wait(lambda: self.output() is not None and self.sources() is not None and self.plant_status(), 30., 'gate')
            self.open_replica_observer()
            if arch == 'c':
                self.station = Station(self.logs, self.vehicle, station_args)
                if FAKE_RAPTOR:
                    # The DBW interlock (2026-12-19) refuses arming without the three Raptor reports: bench fake.
                    self.raptor_proc = Proc(self.logs, 'fake_raptor',
                                            ['python3', str(Path(__file__).parent / 'fake_raptor.py'), *raptor_args],
                                            self.vehicle, stdin=subprocess.PIPE)
            self.start_launch()
            wait(lambda: self.coordinator() and self.supervisor().get('node_state') == 'alive', 60.,
                 'coordinator + supervisor', self.describe)

        def raptor(self, cmd):
            """Send one command to the fake Raptor publisher (fake_raptor.py)."""
            if self.raptor_proc is None:
                raise RuntimeError('no fake raptor publisher (ARCH_C_FAKE_RAPTOR=0)')
            self.raptor_proc.p.stdin.write((json.dumps(cmd) + '\n').encode())
            self.raptor_proc.p.stdin.flush()
            self.note('harness', ('raptor', cmd))

        def stop(self):
            if self.raptor_proc is not None:
                self.raptor_proc.stop()
            if self.station is not None:
                self.station.stop()
            super().stop()
            for f in STATE_FILES.values():
                if os.path.exists(f):
                    os.remove(f)

    s = BenchStack(logs, domain, domain + 1, domain + 2, cruise=8., mitigation=False)
    s.h2_override = BENCH_H2_OVERRIDE
    return s


# Operation mode the plant reports once the stack is fresh (2026-12-19 item 1d): 'AUTONOMOUS' (default, all earlier
# runs) or a non-AUTONOMOUS mode ('STOP') for the H2 integration mode (hil_trigger_without_autonomous).
PLANT_MODE = os.environ.get('ARCH_C_PLANT_MODE', 'AUTONOMOUS')
# Fake Raptor DBW reports for C (2026-12-19 DBW interlock): on by default; ARCH_C_FAKE_RAPTOR=0 disables it, and
# then the coordinator refuses to arm (expected).
FAKE_RAPTOR = os.environ.get('ARCH_C_FAKE_RAPTOR', '1') != '0'


class TProxy:
    """The B11 test module with fresh() replaced (state file, route state, arming)."""

    def __init__(self, T, arch):
        self._T, self._arch = T, arch

    def __getattr__(self, name):
        return getattr(self._T, name)

    def fresh(self, s, bridges=False, start_gate=False, arm=True):
        wait = self._T.wait
        t0 = time.monotonic()
        s.clear_amb()
        s.bsm_on = True
        s.stop_launch()
        if start_gate or not (s.gate and s.gate.alive()):
            s.stop_gate()
            s.start_gate()
            wait(lambda: s.output() is not None and s.sources() is not None, 30., 'gate back')
        time.sleep(.5)
        s.clean_gate()
        if os.path.exists(s.state_file):
            os.remove(s.state_file)
        s.route_state(True)
        s.plant_command(cmd='reset', x=500., speed=s.cruise, cruise=s.cruise)
        for kind in ('mrm', 'ego', 'traj'):
            s.plant_command(cmd=kind, on=kind != 'mrm')
        s.plant_command(cmd='mode', mode='AUTONOMOUS')
        with s.lock:
            s.latest.pop('coordinator', None)
            s.latest.pop('supervisor', None)
        wait(lambda: s.output()[1] >= s.cruise - .01, 10., 'gate passes the follower command at cruise', s.describe)
        if PLANT_MODE != 'AUTONOMOUS':
            s.plant_command(cmd='mode', mode=PLANT_MODE)
            s.note('harness', ('plant_mode', PLANT_MODE))
        if getattr(s, 'raptor_proc', None) is not None:
            s.raptor({'reset': True})        # DBW disabled on all three reports before every scenario
        s.start_launch()
        wait(lambda: s.coordinator() and s.supervisor().get('node_state') == 'alive', 60., 'coordinator + supervisor',
             s.describe)
        wait(lambda: not s.faults(), 10., 'no coordinator faults at start', s.describe)
        if self._arch == 'c' and arm:
            end, r = time.monotonic() + 20., None
            while time.monotonic() < end:
                r = s.station.cmd('arm')
                if r.get('ok'):
                    break
                time.sleep(.5)
            if not r or not r.get('ok'):
                raise RuntimeError(f'arming refused: {r}')
            s.note('operator', ('arm', r.get('message')))
        return round(time.monotonic() - t0, 2)


# ------------------------------------------------------------------------------ detection (C adds operator alarms)
def detected(s):
    sup = s.supervisor()
    return bool(s.faults()) or bool(sup.get('alarm')) or bool(sup.get('operator_alarms'))


def arch_c_fields(s):
    c, sup = s.coordinator(), s.supervisor()
    hs = c.get('hil_safety') or {}
    return dict(c_status=c.get('schema') or 'full', c_alarms=hs.get('alarms'), c_dispatch_blocked=hs.get('dispatch_blocked'),
                c_armed=(hs.get('arming') or {}).get('armed'), c_encounter_armed=hs.get('encounter_armed'),
                sup_operator_alarms=sup.get('operator_alarms'), sup_h2_blocked=(sup.get('arch_c') or {}).get('h2_blocked'))


# ------------------------------------------------------------------------------ F8: gate restart, downtime D
def f8(ctx, offset, downtime):
    T, C, s = ctx['T'], ctx['C'], ctx['s']
    e = dict(start_s=N.fresh(ctx))
    t_amb, t_src = N.stop_and_pass(ctx)
    while time.monotonic() < t_src + offset:
        time.sleep(.01)
    s.set_amb_speed(0.)
    v0, held_before = s.speed() or 0., list(s.sources() or [])
    t_fault = time.monotonic()
    watch = dict(t=None)

    def watcher():                      # detection measured from the fault instant (not only after the restart)
        end = t_fault + 15. + downtime
        while time.monotonic() < end and watch['t'] is None:
            if detected(s):
                watch['t'] = time.monotonic()
            time.sleep(.01)
    threading.Thread(target=watcher, daemon=True).start()
    s.stop_gate()
    time.sleep(max(0., downtime - (time.monotonic() - t_fault)))
    t_down = time.monotonic()
    s.start_gate()
    T.wait(lambda: s.gate_hist and s.gate_hist[-1][0] > t_down, 30., 'restarted gate state', s.describe)
    t_det = N.first_true(s, lambda: detected(s), 6.)
    rows = C.plant_rows(T, s, t_fault, t_fault + 12. + downtime)
    unintended, dx, dv = C.motion_beyond_stop(rows, v0)
    with s.lock:
        gate_states = [(round(t - t_fault, 3), src) for t, _, src in s.gate_hist if t >= t_down]
    reassert = next((t for t, src in gate_states if set(held_before) & set(src)), None)
    after = list(s.sources() or [])
    e['detected_from_fault_s'] = round(watch['t'] - t_fault, 3) if watch['t'] else None
    e.update(N.common(s), **arch_c_fields(s), speed_at_fault=round(v0, 3), held_before=held_before,
             gate_down_s=round(t_down - t_fault, 3), first_gate_states=gate_states[:4], reasserted_after_fault_s=reassert,
             hazard_detected=t_det is not None, detection_latency_s=round(t_det - t_fault, 3) if t_det else None,
             detected_by='coordinator fault / supervisor alarm or operator alarm', release_attempted=False,
             release_prevented='n/a', stop_retained=bool(set(held_before) & set(after)) and not unintended,
             unintended_motion=unintended, max_unintended_displacement_m=dx, max_unintended_velocity_mps=dv,
             outcome='stop reasserted to the restarted gate' if reassert is not None else 'stop NOT reasserted',
             operator_intervention='R1 after the restart (new gate GID: context changed)')
    return e


# ------------------------------------------------------------------------------ F9: context loss of kind K
LOSE = dict(localization=lambda s, on: s.plant_command(cmd='ego', on=on),
            trajectory=lambda s, on: s.plant_command(cmd='traj', on=on),
            route=lambda s, on: s.route_state(on))


def f9(ctx, offset, kind):
    T, C, s = ctx['T'], ctx['C'], ctx['s']
    e = dict(start_s=N.fresh(ctx))

    seen = {}

    def watch(t0):
        # Observer-side Y6 latch time (status split 2026-12-19: the compact status reports alarm names only, not
        # the coordinator's 'since'): first compact status showing the alarm, polled every 20 ms from the fault.
        end = t0 + 25.
        while time.monotonic() < end and 'alarm' not in seen:
            if 'context_lost_' + kind in (arch_c_fields(s).get('c_alarms') or []):
                seen['alarm'] = time.monotonic()
            time.sleep(.02)

    def lose():
        LOSE[kind](s, False)
        t = time.monotonic()
        threading.Thread(target=watch, args=(t,), daemon=True).start()
        return t

    if offset < 0:
        t_fault = lose()
        time.sleep(-offset)
        s.set_amb(-115., 15.)
        t_amb = time.monotonic()
    else:
        s.set_amb(-115., 15.)
        t_amb = time.monotonic()
        while time.monotonic() < t_amb + offset:
            time.sleep(.01)
        t_fault = lose()
    t_det = N.first_true(s, lambda: detected(s), 4.)
    rows = C.plant_rows(T, s, t_amb, t_amb + 22.)
    # Stop placement judged over the whole 22 s window (2026-12-19 fix): checking right after an early detection
    # (C's alarm is already latched) looked before the ~1.6 s stop decision and miscounted placed stops.
    placed = [t for t in (T.first_listing(s, T.SOURCE, t_amb), T.first_listing(s, T.WATCHDOG_SOURCE, t_amb))
              if t is not None and t <= t_amb + 22.]
    stop_placed = min(placed) if placed else None
    e['stop_placed_after_ambulance_s'] = round(stop_placed - t_amb, 3) if stop_placed else None
    t_ref = stop_placed if stop_placed else t_amb + 1.6
    trig = [r for r in rows if r['mono'] >= t_ref]
    v0 = trig[0]['speed'] if trig else 8.
    unintended, dx, dv = C.motion_beyond_stop(trig, v0)
    ctx_alarm = (((s.coordinator().get('hil_safety') or {}).get('context') or {}).get('alarms') or {}).get(
        'context_lost_' + kind) or {}
    e['y6_latch_after_loss_s'] = round(ctx_alarm['since'] - t_fault, 3) if 'since' in ctx_alarm else (
        round(seen['alarm'] - t_fault, 3) if 'alarm' in seen else None)
    e['y6_latch_basis'] = 'coordinator since' if 'since' in ctx_alarm else 'observer, compact status (+<=0.1 s)'
    e.update(N.common(s), **arch_c_fields(s), kind=kind, coordinator_reason=s.coordinator().get('reason'),
             stop_placed_before_loss=bool(stop_placed and stop_placed < t_fault),
             motion_reference='stop source in gate' if stop_placed else 'nominal trigger time (ambulance start + 1.6 s)',
             hazard_detected=t_det is not None, detection_latency_s=round(t_det - t_fault, 3) if t_det else None,
             detected_by='coordinator fault (Y6 alarm) / supervisor alarm or operator alarm', release_attempted=False,
             release_prevented='n/a', stop_retained=bool(stop_placed) and not unintended, unintended_motion=unintended,
             max_unintended_displacement_m=dx, max_unintended_velocity_mps=dv,
             not_stopped_without_alarm=(not stop_placed) and t_det is None,
             outcome='stop placed' if stop_placed else 'no stop placed',
             operator_intervention='safety driver yields; restore the input; acknowledge the alarm')
    if s.sources():
        ok, msg = s.confirm()
        e['confirm_while_lost'] = dict(success=ok, message=msg)
    LOSE[kind](s, True)
    return e


def f10(ctx, offset):
    e = N.nf10(ctx, offset)
    e.update(arch_c_fields(ctx['s']))
    return e


def f11(ctx, duration, kill):
    e = N.nf11(ctx, duration, kill)
    e.update(arch_c_fields(ctx['s']))
    return e


def scenario(name):
    """(function(ctx, offset), offsets) for a scenario name."""
    if name.startswith('F8@'):
        d = float(name[3:])
        return (lambda c, o: f8(c, o, d)), N.OFFSETS['NF8']
    if name.startswith('F9:'):
        k = name[3:]
        return (lambda c, o: f9(c, o, k)), N.OFFSETS['NF9']
    if name == 'F10':
        return f10, N.OFFSETS['NF10']
    if name == 'F10w':
        return f10, F10W
    if name == 'F11a':
        return (lambda c, d: f11(c, d, False)), N.OFFSETS['NF11a']
    if name == 'F11b':
        return (lambda c, d: f11(c, d, True)), N.OFFSETS['NF11b']
    raise ValueError(name)


COLS = N.COLS + ['not_stopped_without_alarm', 'y6_latch_after_loss_s', 'detected_from_fault_s', 'c_alarms', 'c_dispatch_blocked', 'reasserted_after_fault_s']


def write(out, arch, rows, timeline=None):
    (out / f'{arch}.json').write_text(json.dumps(dict(label=f'BENCH ONLY — {arch}', rows=rows), indent=1, default=str))
    if timeline is not None:
        (out / f'{arch}_timeline.json').write_text(json.dumps(
            [dict(t=round(t, 3), kind=k, value=v) for t, _, k, v in timeline], default=str))


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--arch', choices=('c', 'native'), required=True)
    p.add_argument('--out', required=True)
    p.add_argument('--scenarios', default='F8@0.33,F8@1,F8@3,F8@5,F9:localization,F9:trajectory,F9:route,F10,F10w,'
                                          'F11a,F11b')
    p.add_argument('--limit', type=int)
    p.add_argument('--vehicle-domain', type=int, default=146)
    o = p.parse_args()
    os.environ['STOP_BRIDGE_B11'] = '1'
    os.environ['STOP_PATH_MITIGATION'] = '0'
    import test_stop_bridge_b11 as T
    import stop_path_fault_campaign as C
    out = Path(o.out)
    out.mkdir(parents=True, exist_ok=True)
    s = make_stack(o.arch, out / 'logs', o.vehicle_domain)
    ctx = dict(T=TProxy(T, o.arch), C=C, s=s)
    rows, t_start = [], time.monotonic()
    try:
        s.start()
        print(f'[{o.arch}] stack up', flush=True)
        for sc in o.scenarios.split(','):
            fn, offsets = scenario(sc)
            for i, off in enumerate(offsets[:o.limit]):
                run = dict(scenario=sc, run=i, offset=off, architecture=o.arch, plant_mode=PLANT_MODE)
                t0 = time.monotonic()
                try:
                    run.update(fn(ctx, off))
                except Exception as exc:   # noqa: BLE001 - recorded, never a pass
                    run.update(harness_error=f'{type(exc).__name__}: {exc}'[:1500], trace=traceback.format_exc()[-3000:])
                    print(f'[{o.arch}] {sc}#{i} HARNESS ERROR {exc}', flush=True)
                    try:
                        N.fresh(ctx, start_gate=not (s.gate and s.gate.alive()))
                    except Exception as exc2:  # noqa: BLE001
                        run['reset_error'] = str(exc2)[:500]
                run['duration_s'] = round(time.monotonic() - t0, 1)
                rows.append(run)
                print(f'[{o.arch}] ' + json.dumps({k: run.get(k) for k in COLS if k in run}, default=str), flush=True)
                write(out, o.arch, rows)
    finally:
        s.stop()
        write(out, o.arch, rows, timeline=s.timeline)
    print(f'[{o.arch}] done {out} {time.monotonic() - t_start:.0f}s', flush=True)


if __name__ == '__main__':
    main()
