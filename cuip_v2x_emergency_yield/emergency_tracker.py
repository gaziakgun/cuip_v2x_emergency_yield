"""Receipt-time velocity regression. String SRMs have no source timestamp."""
from collections import deque
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Track:
    x: float
    y: float
    vx: float
    vy: float
    time: float
    speed: float
    reliable: bool
    generation: int


class EmergencyTracker:
    def __init__(self, timeout=1.0, window=1.5, max_speed=55.0, noise=1.0):
        self.timeout, self.window, self.max_speed, self.noise = timeout, window, max_speed, noise
        self.samples = deque()
        self.generation = 0
        self.reason = 'awaiting SRM samples'
        self.duplicate_timestamps = 0
        self.last_reset_reason = ''
        self.residual = None

    def reset(self, reason):
        self.samples.clear()
        self.generation += 1
        self.reason = reason
        self.last_reset_reason = reason
        self.residual = None

    def update(self, now, x, y):
        if not all(math.isfinite(v) for v in (now, x, y)):
            self.reset('nonfinite track input')
            return
        if self.samples:
            t, px, py = self.samples[-1]
            dt = now-t
            if dt == 0:
                # /clock may advance more slowly than the wall-timed SRM stream.
                # A duplicate time cannot add velocity evidence, but must not
                # discard the previous valid regression window.
                self.duplicate_timestamps += 1
                return
            if dt < 0 or dt > self.timeout:
                self.reset('track time discontinuity/SRM gap')
            elif math.hypot(x-px, y-py) > self.max_speed*dt + self.noise:
                self.reset('GNSS jump; reacquiring track')
                # Do not retain the outlier as a valid new track.
                return
        self.samples.append((now, x, y))
        while len(self.samples) > 2 and now-self.samples[0][0] > self.window:
            self.samples.popleft()

    def diagnostics(self):
        return dict(sample_count=len(self.samples),
                    span_s=self.samples[-1][0]-self.samples[0][0] if self.samples else 0.,
                    residual_m=self.residual, duplicate_timestamps=self.duplicate_timestamps,
                    reason=self.reason, last_reset_reason=self.last_reset_reason)

    def estimate(self, now):
        if not self.samples or not -1e-6 <= now-self.samples[-1][0] <= self.timeout:
            self.reason = 'SRM timeout/unknown position'
            return None
        t, x, y = self.samples[-1]
        span = t-self.samples[0][0]
        if len(self.samples) < 4 or span < .5:
            self.reason = 'insufficient distinct-time GNSS samples'
            self.residual = None
            return Track(x, y, 0., 0., t, 0., False, self.generation)
        mt = sum(s[0]-t for s in self.samples)/len(self.samples)
        mx = sum(s[1] for s in self.samples)/len(self.samples)
        my = sum(s[2] for s in self.samples)/len(self.samples)
        denominator = sum((s[0]-t-mt)**2 for s in self.samples)
        vx = sum((s[0]-t-mt)*(s[1]-mx) for s in self.samples)/denominator
        vy = sum((s[0]-t-mt)*(s[2]-my) for s in self.samples)/denominator
        residual = math.sqrt(sum((s[1]-mx-vx*(s[0]-t-mt))**2
                                 +(s[2]-my-vy*(s[0]-t-mt))**2
                                 for s in self.samples)/len(self.samples))
        speed = math.hypot(vx, vy)
        self.residual = residual
        reliable = speed <= self.max_speed and residual <= self.noise
        self.reason = 'tracking' if reliable else 'noisy/inconsistent GNSS velocity'
        return Track(x, y, vx, vy, t, speed, reliable, self.generation)
