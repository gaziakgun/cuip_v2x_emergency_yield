#!/usr/bin/env python3
"""H2b bench plant. BENCH ONLY — NO PHYSICAL VEHICLE, NO RAPTOR, NO CAN.

The panel repo's bench plant (vehicle_test_tools.bench_vehicle_plant, unchanged, run through its own main()) with
its longitudinal model replaced by one that emulates a MOVING, DBW-enabled vehicle in Raptor speed mode:

* while the gate's target velocity is > 0, the plant behaves as before (it follows the gate output; the trajectory
  follower stand-in drives it to the cruise speed, 3 m/s in the H2b bench);
* when the gate's target velocity becomes 0 (our set_stop), the plant decelerates at --decel m/s^2 (default 1.5)
  after an onset delay of --onset s (default 0.3), down to 0, and holds 0 while the target stays 0;
* --d1 (fault option, "D1 fault plant"): the gate's 0 target produces NO deceleration (the speed is held);
* force_speed (fault option, control file only): the plant runs at that speed whatever the gate says (B6).

Runtime changes (the plant's stdin accepts only its own commands) go through a JSON control file, polled every step:
  {"decel": 1.5, "onset": 0.3, "d1": false, "force_speed": null}       (path: --control-file or H2B_PLANT_CONTROL)

  python3 h2b_plant.py --vehicle-domain 146 --log-file plant.jsonl --cruise 3 [--decel 1.5] [--onset 0.3] [--d1]
                       [--control-file /tmp/h2b_plant_control.json]
Every other argument is the panel plant's own (it refuses anything but an isolated bench domain in [128, 232]).
"""
import argparse
import json
import os
import sys


def h2b_plant_class(base, config):
    """A subclass of the panel plant's Plant with the H2b gate-zero response. ``config``: dict(decel, onset, d1,
    force_speed, control_file), changed at run time through the control file."""

    class H2bPlant(base):
        def reset(self, x=500., speed=8., cruise=8.):
            super().reset(x, speed, cruise)
            self.zero_since = None
            self.control_mtime = None

        def poll_control(self):
            path = config.get('control_file')
            if not path:
                return
            try:
                mtime = os.stat(path).st_mtime
            except OSError:
                return
            if mtime == self.control_mtime:
                return
            self.control_mtime = mtime
            try:
                with open(path) as f:
                    update = json.load(f)
            except (OSError, ValueError):
                return
            for key in ('decel', 'onset', 'd1', 'force_speed'):
                if key in update:
                    config[key] = update[key]

        def step(self, dt, command, now):
            self.poll_control()
            force = config.get('force_speed')
            zero = command is not None and abs(command[0]) < 1e-6
            if force is not None:
                before = self.speed
                self.speed = float(force)
                self.a_cmd = self.a_lag = 0.
                self.a_actual = (self.speed - before) / dt
                self.x += self.speed * dt
                self.zero_since = None if not zero else (self.zero_since or now)
                return self._standstill_update(now)
            if not zero:
                self.zero_since = None
                return super().step(dt, command, now)
            if self.zero_since is None:
                self.zero_since = now
            before = self.speed
            if config.get('d1') or now - self.zero_since < float(config.get('onset', .3)):
                a = 0.                                           # onset delay, or D1: no deceleration at all
            else:
                a = -abs(float(config.get('decel', 1.5)))
            self.a_cmd = self.a_lag = a
            self.speed = max(0., self.speed + a * dt)
            self.a_actual = (self.speed - before) / dt
            self.x += self.speed * dt
            return self._standstill_update(now)

        def _standstill_update(self, now):
            from vehicle_test_tools.bench_vehicle_plant import STANDSTILL_MPS
            if self.speed < STANDSTILL_MPS:
                self.below_since = now if self.below_since is None else self.below_since
            else:
                self.below_since = None
            return self.standstill(now)

    return H2bPlant


def main(argv=None):
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('--decel', type=float, default=1.5)
    parser.add_argument('--onset', type=float, default=.3)
    parser.add_argument('--d1', action='store_true')
    parser.add_argument('--control-file', default=os.environ.get('H2B_PLANT_CONTROL', ''))
    own, rest = parser.parse_known_args(argv)
    if not (0. < own.decel <= 5. and 0. <= own.onset <= 3.):
        raise SystemExit('h2b plant: decel in (0, 5] m/s^2 and onset in [0, 3] s. Nothing was started.')
    from vehicle_test_tools import bench_vehicle_plant as BP
    config = dict(decel=own.decel, onset=own.onset, d1=own.d1, force_speed=None, control_file=own.control_file)
    BP.Plant = h2b_plant_class(BP.Plant, config)
    print(f'[h2b plant] BENCH ONLY: gate 0 -> decel {own.decel:g} m/s^2 after {own.onset:g} s'
          + (' (D1 FAULT: no deceleration)' if own.d1 else '') + (f'; control file {own.control_file}'
                                                                   if own.control_file else ''), flush=True)
    BP.main(rest)


if __name__ == '__main__':
    main(sys.argv[1:])
