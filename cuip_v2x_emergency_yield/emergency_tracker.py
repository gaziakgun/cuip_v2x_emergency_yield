"""Velocity regression over SRM sample times, one tracker per station.

Sample times are the receipt time on the ROS clock, corrected by ev_time.py
when the SRM carries a source time (source-time spacing, measured latency).
"""
from collections import deque
from dataclasses import dataclass
import itertools
import math

# Inherited velocity prior (a track opened by an ambiguous id change starts from its
# predecessor's velocity): its 1-sigma uncertainty grows by PRIOR_ACCEL_SIGMA_MPS2 per
# second of age and it expires after PRIOR_MAX_AGE_S. A measured (message) speed is
# taken as MEASURED_SPEED_SIGMA_MPS.
PRIOR_ACCEL_SIGMA_MPS2 = 1.
PRIOR_MAX_AGE_S = 3.
MEASURED_SPEED_SIGMA_MPS = .5
PRIOR_CONSISTENT_K = 3.

# Generations are unique across all trackers of the process, so a change of the
# focus station is always seen as a new acquisition.
_GENERATIONS = itertools.count(1)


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
    # Requestor heading/speed from the SRM (map-frame velocity), when sent.
    reported_vx: object = None
    reported_vy: object = None
    # Seconds the position was extrapolated to the query time (latency compensation).
    extrapolated_s: float = 0.
    # Measured (message) heading as a map-frame yaw (rad) and speed (m/s) of the
    # latest sample, each None when the message did not carry it.
    measured_yaw: object = None
    measured_speed: object = None
    # Inherited prior (map-frame velocity) while it is valid, the velocity of the track's
    # own samples alone (regression, None with too few samples), and what (vx, vy) is:
    # regression | prior | regression+prior | regression (prior inconsistent).
    prior_vx: object = None
    prior_vy: object = None
    own_vx: object = None
    own_vy: object = None
    velocity_basis: str = 'regression'


class EmergencyTracker:
    def __init__(self, timeout=1.0, window=1.5, max_speed=55.0, noise=1.0, coast_max_s=0.):
        self.timeout, self.window, self.max_speed, self.noise = timeout, window, max_speed, noise
        # > 0: an outlier (GNSS jump) does not reset the track; it coasts on its
        # prediction for up to this long (0: legacy, reset at once).
        self.coast_max_s = coast_max_s
        self.coast_since = None        # time of the first rejected sample while coasting
        self.last_seen = None          # time of the latest sample, accepted or rejected
        self.coasts = 0                # coasting episodes (status)
        self.coast_resumed = 0         # episodes that ended with consistent samples
        self.samples = deque()
        self.generation = next(_GENERATIONS)
        self.reported = None      # (time, vx, vy) of the latest SRM heading/speed
        self.measured = None      # (time, yaw or None, speed or None) of the latest sample
        self.reason = 'awaiting SRM samples'
        self.duplicate_timestamps = 0
        self.last_reset_reason = ''
        self.residual = None
        self.started = None            # first sample time of this generation
        self.count = 0                 # samples accepted in this generation
        self.before_jump = None        # (time, predict) at the last sample before a GNSS-jump reset
        self.prior = None              # (time, vx, vy, sigma_mps, source) inherited velocity
        self.velocity_sigma = None     # 1-sigma of the latest estimate's velocity (m/s)

    def reset(self, reason):
        self.samples.clear()
        self.generation = next(_GENERATIONS)
        self.reported = None
        self.measured = None
        self.reason = reason
        self.last_reset_reason = reason
        self.residual = None
        self.started = None
        self.count = 0
        self.before_jump = None
        self.coast_since = None
        self.velocity_sigma = None

    def set_prior(self, t, vx, vy, sigma, source=''):
        """Initial velocity inherited from a predecessor track (ambiguous id change):
        used until PRIOR_MAX_AGE_S, its uncertainty growing with age; the track's own
        samples take over as they accumulate (inverse-variance fusion)."""
        if all(math.isfinite(v) for v in (t, vx, vy, sigma)):
            self.prior = (float(t), float(vx), float(vy), max(float(sigma), 1e-3), source)

    def prior_velocity(self, now):
        """(vx, vy, sigma) of the inherited prior at ``now``; None when absent or expired."""
        if self.prior is None:
            return None
        t, vx, vy, sig, _ = self.prior
        age = now-t
        if age < -1e-6 or age > PRIOR_MAX_AGE_S:
            return None
        return vx, vy, math.hypot(sig, PRIOR_ACCEL_SIGMA_MPS2*max(age, 0.))

    def velocity_state(self):
        """(time, vx, vy, sigma_mps, basis) of the best velocity at the latest sample
        (for a successor's prior): the measured speed and heading, else the regression
        (or its prior fusion); None without a usable velocity."""
        if not self.samples:
            return None
        t = self.samples[-1][0]
        if self.measured is not None and self.measured[0] == t and None not in self.measured[1:]:
            _, yaw, spd = self.measured
            return t, spd*math.cos(yaw), spd*math.sin(yaw), MEASURED_SPEED_SIGMA_MPS, 'measured'
        tr = self.estimate(t)
        if tr is None or not tr.reliable:
            return None
        sig = self.velocity_sigma if self.velocity_sigma is not None else 2.
        return t, tr.vx, tr.vy, sig, tr.velocity_basis

    @property
    def coasting(self):
        return self.coast_since is not None

    def update(self, now, x, y, reported=None, measured=None):
        """Add a sample. ``reported``: optional map-frame (vx, vy) from the message.
        ``measured``: optional (heading_deg clockwise from north or None, speed_mps or None)."""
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
            elif self.coast_since is not None:
                # Coasting: a sample consistent with the prediction (one-step tolerance)
                # resumes the track; none within coast_max_s: reset, this sample starts
                # the new track (no empty tick).
                pred = self.predict(now, self.coast_max_s+self.timeout)
                step = now-(self.last_seen if self.last_seen is not None else t)
                if pred is not None and math.hypot(x-pred[0], y-pred[1]) <= self.max_speed*max(step, 0.)+self.noise:
                    self.coast_since = None
                    self.coast_resumed += 1
                elif now-self.coast_since >= self.coast_max_s:
                    self._jump_reset(t)
                else:
                    self.last_seen = now
                    return
            elif math.hypot(x-px, y-py) > self.max_speed*dt + self.noise:
                if self.coast_max_s > 0:
                    self.coast_since = now
                    self.coasts += 1
                    self.last_seen = now
                    return                 # rejected outlier: coast on the prediction
                self._jump_reset(t)
                # Do not retain the outlier as a valid new track.
                return
        self.last_seen = now
        self.samples.append((now, x, y))
        if self.started is None:
            self.started = now
        self.count += 1
        if reported is not None and all(math.isfinite(v) for v in reported):
            self.reported = (now, float(reported[0]), float(reported[1]))
        if measured is not None and any(v is not None for v in measured):
            heading, speed = measured
            yaw = math.radians(90.-heading) if heading is not None and math.isfinite(heading) else None
            spd = float(speed) if speed is not None and math.isfinite(speed) else None
            self.measured = (now, yaw, spd)
        while len(self.samples) > 2 and now-self.samples[0][0] > self.window:
            self.samples.popleft()

    def _jump_reset(self, t):
        snap = self.predict(t)
        self.reset('GNSS jump; reacquiring track')
        # Association only (``predict``): a single noise outlier must not erase
        # where the vehicle was going (an id rotation right after it).
        self.before_jump = (t, snap) if snap is not None else None

    def shift(self, dt):
        """Shift every stored sample time by ``dt`` (time-base change)."""
        if dt and math.isfinite(dt):
            self.samples = type(self.samples)(((t+dt, x, y) for t, x, y in self.samples), self.samples.maxlen)
            if self.started is not None:
                self.started += dt
            if self.reported is not None:
                self.reported = (self.reported[0]+dt,)+self.reported[1:]
            if self.measured is not None:
                self.measured = (self.measured[0]+dt,)+self.measured[1:]
            if self.coast_since is not None:
                self.coast_since += dt
            if self.last_seen is not None:
                self.last_seen += dt
            if self.prior is not None:
                self.prior = (self.prior[0]+dt,)+self.prior[1:]

    def diagnostics(self):
        return dict(sample_count=len(self.samples),
                    span_s=self.samples[-1][0]-self.samples[0][0] if self.samples else 0.,
                    residual_m=self.residual, duplicate_timestamps=self.duplicate_timestamps,
                    reason=self.reason, last_reset_reason=self.last_reset_reason,
                    coasting=self.coasting, coasts=self.coasts, coast_resumed=self.coast_resumed,
                    prior=None if self.prior is None else dict(
                        time=round(self.prior[0], 3), speed_mps=round(math.hypot(self.prior[1], self.prior[2]), 2),
                        sigma_mps=round(self.prior[3], 2), source=self.prior[4]))

    def predict(self, now, max_ahead_s=1.):
        """Smoothed (x, y, vx, vy) at ``now`` for association: the mean of the sample
        window moved along the velocity (the measured one when the last sample carries
        it, else the regression). Averages per-sample GNSS noise, unlike ``estimate``
        (anchored on the last sample). None with < 2 samples or a last sample older than
        ``max_ahead_s``; right after a GNSS-jump reset (< 2 new samples): the prediction
        from before the jump, moved along its velocity."""
        if len(self.samples) < 2 and self.before_jump is not None:
            t0, (px, py, pvx, pvy) = self.before_jump
            if -1e-6 <= now-t0 <= max_ahead_s:
                return px+pvx*(now-t0), py+pvy*(now-t0), pvx, pvy
            return None
        if len(self.samples) < 2 or not -1e-6 <= now-self.samples[-1][0] <= max_ahead_s:
            return None
        n = len(self.samples)
        t = self.samples[-1][0]
        mt = sum(s[0] for s in self.samples)/n
        mx = sum(s[1] for s in self.samples)/n
        my = sum(s[2] for s in self.samples)/n
        vx = vy = None
        if self.measured is not None and self.measured[0] == t and None not in self.measured[1:]:
            vx, vy = self.measured[2]*math.cos(self.measured[1]), self.measured[2]*math.sin(self.measured[1])
        else:
            den = sum((s[0]-mt)**2 for s in self.samples)
            if den <= 0:
                return None
            vx = sum((s[0]-mt)*(s[1]-mx) for s in self.samples)/den
            vy = sum((s[0]-mt)*(s[2]-my) for s in self.samples)/den
        return mx+vx*(now-mt), my+vy*(now-mt), vx, vy

    def estimate(self, now, max_extrapolation_s=0., latency_s=0.):
        """Track at ``now``. With ``max_extrapolation_s`` > 0 a reliable track's
        position is extrapolated by its velocity over (now - sample time +
        ``latency_s``), at most ``max_extrapolation_s``."""
        if not self.samples or not -1e-6 <= now-self.samples[-1][0] <= self.timeout:
            self.reason = 'SRM timeout/unknown position'
            return None
        t, x, y = self.samples[-1]
        span = t-self.samples[0][0]
        rvx = rvy = None
        if self.reported is not None and self.reported[0] == t:
            rvx, rvy = self.reported[1], self.reported[2]
        myaw = mspd = None
        if self.measured is not None and self.measured[0] == t:
            myaw, mspd = self.measured[1], self.measured[2]
        prior = self.prior_velocity(t)
        if len(self.samples) < 4 or span < .5:
            self.residual = None
            if prior is None:
                self.reason = 'insufficient distinct-time GNSS samples'
                self.velocity_sigma = None
                return Track(x, y, 0., 0., t, 0., False, self.generation, rvx, rvy, 0., myaw, mspd)
            # Too few own samples: the inherited prior is the velocity (no waiting).
            pvx, pvy, psig = prior
            self.reason = 'tracking (inherited prior)'
            self.velocity_sigma = psig
            dt = min(max(0., now-t+latency_s), max_extrapolation_s) if max_extrapolation_s > 0 else 0.
            ex, ey = ((mspd*math.cos(myaw), mspd*math.sin(myaw)) if dt > 0 and myaw is not None and mspd is not None
                      else (pvx, pvy))
            return Track(x+ex*dt, y+ey*dt, pvx, pvy, t, math.hypot(pvx, pvy), math.hypot(pvx, pvy) <= self.max_speed,
                         self.generation, rvx, rvy, dt, myaw, mspd, pvx, pvy, None, None, 'prior')
        mt = sum(s[0]-t for s in self.samples)/len(self.samples)
        mx = sum(s[1] for s in self.samples)/len(self.samples)
        my = sum(s[2] for s in self.samples)/len(self.samples)
        denominator = sum((s[0]-t-mt)**2 for s in self.samples)
        vx = sum((s[0]-t-mt)*(s[1]-mx) for s in self.samples)/denominator
        vy = sum((s[0]-t-mt)*(s[2]-my) for s in self.samples)/denominator
        residual = math.sqrt(sum((s[1]-mx-vx*(s[0]-t-mt))**2
                                 +(s[2]-my-vy*(s[0]-t-mt))**2
                                 for s in self.samples)/len(self.samples))
        # 1-sigma of the regression slope per axis (position noise from the residual).
        sv = math.sqrt(max(residual, 1e-3)**2/2./denominator)
        own_vx, own_vy, basis, pvx, pvy = vx, vy, 'regression', None, None
        self.velocity_sigma = sv*math.sqrt(2.)
        if prior is not None:
            pvx, pvy, psig = prior
            sp = psig/math.sqrt(2.)
            if math.hypot(vx-pvx, vy-pvy) <= PRIOR_CONSISTENT_K*math.sqrt(2.*(sv*sv+sp*sp)):
                w = sv*sv/(sv*sv+sp*sp)          # weight of the prior
                vx, vy = vx+w*(pvx-vx), vy+w*(pvy-vy)
                basis = 'regression+prior'
                self.velocity_sigma = math.sqrt(2.)/math.sqrt(1./(sv*sv)+1./(sp*sp))
            else:
                basis = 'regression (prior inconsistent)'
        speed = math.hypot(vx, vy)
        self.residual = residual
        reliable = speed <= self.max_speed and residual <= self.noise
        self.reason = 'tracking' if reliable else 'noisy/inconsistent GNSS velocity'
        dt = 0.
        if reliable and max_extrapolation_s > 0:
            dt = min(max(0., now-t+latency_s), max_extrapolation_s)
        if dt > 0 and myaw is not None and mspd is not None:
            # Extrapolate along the measured velocity when the message carries it.
            ex, ey = mspd*math.cos(myaw), mspd*math.sin(myaw)
        else:
            ex, ey = vx, vy
        return Track(x+ex*dt, y+ey*dt, vx, vy, t, speed, reliable, self.generation, rvx, rvy, dt, myaw, mspd,
                     pvx, pvy, own_vx, own_vy, basis)
