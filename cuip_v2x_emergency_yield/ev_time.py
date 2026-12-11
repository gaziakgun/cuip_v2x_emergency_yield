"""SRM source time, latency and clock-skew handling (pure; design doc section 3).

Time base: system UTC (wall) time, never ROS sim time. Per station:

- the J2735 source time is decoded from ``second`` (DSecond, ms in the minute)
  and, when present, ``timeStamp`` (MinuteOfTheYear); without the minute it is
  taken from the receipt time (unambiguous while the latency is below 30 s);
- duplicate or decreasing source times and repeated/backward ``sequenceNumber``
  values are rejected (replay or reorder; reordered messages are dropped);
- with a synced host clock a message older than ``max_srm_age_s`` is rejected
  (stale data and a sender clock running behind cannot be told apart);
- offset ``o = t_receipt_utc - t_src`` (latency + skew). ``o_min`` is the minimum
  over the last ``delay_window_s`` (60 s): it follows a permanent delay rise
  (network path change) after at most that long, and drops at once on a
  decrease. The jitter (95th percentile - minimum) is taken over the shorter
  ``clock_window_s``. The station clock is *validated* when the host clock is
  synced, ``-max_future_skew_s <= o_min <= max_clock_offset_s`` and the jitter is
  at most ``max_latency_jitter_s``. Stale rejection uses the raw age, never
  ``o_min``.

The verdict gives the correction to subtract from the receipt time, the same
for every message with a source time so the sample spacing always follows the
source clock (a mode change must not shift the time base):

- source time present: ``o - o_min`` (removes the network jitter);
- ``receipt``: 0 (no source time, or ``srm_time_source: receipt``).

``rebase_s``: change of ``o_min`` since the previous accepted message. The
samples already stored were timed against the old ``o_min``; shifting them by
``rebase_s`` keeps one time base (while a track is new, ``o_min`` drops as
lower-latency messages arrive; without the shift the sample spacing shrinks
and the speed is overestimated).

``latency_s``: the constant part ``o_min``, only when the station clock is
validated (``source_validated``); the track is then extrapolated by it in
addition. Not validated (``source_relative``): the absolute age is unknown, no
extra extrapolation, flagged.

A skew is never subtracted to make data look fresher than its receipt time.

``LatencyMonitor``: arrival-delay statistics (receipt - source time, i.e. latency
plus sender clock offset) over ``latency_window_s``, per station and over all
stations, including messages later rejected as stale (so p99 is not biased low),
and the stale-rejection counts. For sizing ``max_srm_age_s`` from real feed data:
about p99 + 0.3 s.
"""
from collections import deque
from dataclasses import dataclass, field
import calendar
import math
import subprocess
import time

TIME_SOURCES = ('receipt', 'source', 'auto')
MSG_COUNT_MODULO = 128


@dataclass(frozen=True)
class TimeConfig:
    source: str = 'auto'
    max_srm_age_s: float = 1.
    max_future_skew_s: float = .2
    max_clock_offset_s: float = .5
    max_latency_jitter_s: float = .3
    clock_window_s: float = 10.
    min_validation_samples: int = 5
    delay_window_s: float = 60.
    latency_window_s: float = 300.

    def __post_init__(self):
        if self.source not in TIME_SOURCES:
            raise ValueError(f'srm_time_source must be one of {TIME_SOURCES}')
        for name in ('max_srm_age_s', 'max_future_skew_s', 'max_clock_offset_s',
                     'max_latency_jitter_s', 'clock_window_s', 'delay_window_s', 'latency_window_s'):
            value = getattr(self, name)
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be finite and positive')
        if type(self.min_validation_samples) is not int or self.min_validation_samples < 1:
            raise ValueError('min_validation_samples must be a positive integer')


def year_start_utc(year):
    return float(calendar.timegm((year, 1, 1, 0, 0, 0)))


def source_time_utc(minute_of_year, second_ms, receipt_utc):
    """UTC seconds of the J2735 source time, or None when ``second`` is absent.

    The year (with MinuteOfTheYear) or the minute (without it) is the one that
    puts the source time nearest to the receipt time."""
    if second_ms is None or not math.isfinite(receipt_utc):
        return None
    seconds = second_ms/1000.
    if minute_of_year is not None:
        year = time.gmtime(receipt_utc).tm_year
        candidates = [year_start_utc(y)+minute_of_year*60.+seconds for y in (year-1, year, year+1)]
    else:
        minute = math.floor(receipt_utc/60.)
        candidates = [(minute+k)*60.+seconds for k in (-1, 0, 1)]
    return min(candidates, key=lambda t: abs(t-receipt_utc))


def _rank(values, q):
    """Nearest-rank percentile of sorted ``values``."""
    return values[min(len(values)-1, max(0, int(math.ceil(q*len(values)))-1))]


class LatencyMonitor:
    """Arrival delay (receipt - source time) statistics over a sliding window."""
    MIN_SAMPLES_FOR_SUGGESTION = 100
    SUGGESTION_MARGIN_S = .3

    def __init__(self, window_s=300.):
        self.window_s = window_s
        self.ages = deque()          # (receipt_utc, age)
        self.stale = deque()         # receipt_utc of stale rejections
        self.total = self.stale_total = 0
        self._cache = None

    def _purge(self, now):
        while self.ages and now-self.ages[0][0] > self.window_s:
            self.ages.popleft()
        while self.stale and now-self.stale[0] > self.window_s:
            self.stale.popleft()

    def add(self, receipt_utc, age, stale=False):
        self.ages.append((receipt_utc, age))
        self.total += 1
        if stale:
            self.stale.append(receipt_utc)
            self.stale_total += 1
        self._purge(receipt_utc)
        self._cache = None

    def stats(self):
        if self._cache is None:
            values = sorted(a for _, a in self.ages)
            r = (lambda v: round(v, 3))
            n = len(values)
            self._cache = dict(
                window_s=self.window_s, samples=n,
                p50_s=r(_rank(values, .5)) if n else None, p95_s=r(_rank(values, .95)) if n else None,
                p99_s=r(_rank(values, .99)) if n else None, max_s=r(values[-1]) if n else None,
                min_s=r(values[0]) if n else None,
                stale_rejected_window=len(self.stale), stale_rejected_total=self.stale_total,
                samples_total=self.total,
                suggested_max_srm_age_s=(round(_rank(values, .99)+self.SUGGESTION_MARGIN_S, 2)
                                         if n >= self.MIN_SAMPLES_FOR_SUGGESTION else None))
        return dict(self._cache)


@dataclass
class TimeVerdict:
    accepted: bool
    reason: str
    mode: str = 'receipt'          # receipt | source_validated | source_relative
    correction_s: float = 0.       # subtract from the receipt time for the sample time
    age_s: object = None           # receipt - source (latency + skew), None without source time
    flags: list = field(default_factory=list)
    latency_s: float = 0.          # validated constant latency (extrapolation only)
    rebase_s: float = 0.           # shift for samples timed with the previous o_min


class StationClock:
    """Per-station source-time validation."""

    def __init__(self, config=TimeConfig(), shared_monitor=None):
        self.c = config
        self.latency = LatencyMonitor(config.latency_window_s)
        self.shared_monitor = shared_monitor     # all-stations monitor (optional)
        self.offsets = deque()      # (receipt_utc, offset)
        self.last_src = None
        self.last_count = None
        self.accepted = self.rejected = 0
        self.last_verdict = None       # last accepted message
        self.last_reject = None
        self.reject_counts = {}
        self.ref_o_min = None          # o_min the stored samples are timed against

    def _reject(self, reason):
        self.rejected += 1
        key = reason.split(':')[0]
        self.reject_counts[key] = self.reject_counts.get(key, 0)+1
        self.last_reject = reason
        return TimeVerdict(False, reason)

    def new_sender(self):
        """The station's message id changed (ID rotation / association): its
        sequenceNumber / msgCnt restarts, so the replay check starts over. Source time
        must still increase (one vehicle, one clock)."""
        self.last_count = None

    def _count_ok(self, count):
        if count is None or self.last_count is None:
            return True
        step = (count-self.last_count) % MSG_COUNT_MODULO
        return 0 < step <= MSG_COUNT_MODULO//2

    def _recent(self):
        if not self.offsets:
            return []
        newest = self.offsets[-1][0]
        return [o for t, o in self.offsets if newest-t <= self.c.clock_window_s]

    def offset_stats(self):
        """(o_min over delay_window_s, jitter over clock_window_s)."""
        if not self.offsets:
            return None, None
        o_min = min(o for _, o in self.offsets)
        values = sorted(self._recent())
        p95 = values[min(len(values)-1, int(math.ceil(.95*len(values)))-1)]
        return o_min, p95-values[0]

    def update(self, receipt_utc, src_utc, count, host_synced):
        """Verdict for one message. ``src_utc`` None: no source time."""
        c = self.c
        if not math.isfinite(receipt_utc):
            return self._reject('invalid receipt time')
        if src_utc is None or c.source == 'receipt':
            if c.source == 'source':
                return self._reject('source time required (srm_time_source: source)')
            if not self._count_ok(count):
                return self._reject('replayed/reordered sequenceNumber')
            if count is not None:
                self.last_count = count
            self.accepted += 1
            flags = ['no_source_time'] if src_utc is None and c.source == 'auto' else []
            self.last_verdict = TimeVerdict(True, 'receipt time', 'receipt', 0., None, flags)
            return self.last_verdict
        age = receipt_utc-src_utc
        stale = bool(host_synced and age > c.max_srm_age_s)
        if self.last_src is None or src_utc != self.last_src:      # exact duplicates carry no delay
            for monitor in (self.latency, self.shared_monitor):
                if monitor is not None:
                    monitor.add(receipt_utc, age, stale)
        if self.last_src is not None and src_utc <= self.last_src:
            return self._reject('duplicate/reordered source time')
        if not self._count_ok(count):
            return self._reject('replayed/reordered sequenceNumber')
        flags = []
        if host_synced:
            if age > c.max_srm_age_s:
                return self._reject(f'too old: age {age:.2f} s > max_srm_age_s {c.max_srm_age_s:g} s')
            if age < -c.max_future_skew_s:
                if c.source == 'source':
                    return self._reject(f'source time in the future: {-age:.2f} s ahead')
                flags.append('source_clock_ahead')
        else:
            flags.append('host_clock_unsynced')
        self.last_src = src_utc
        if count is not None:
            self.last_count = count
        self.offsets.append((receipt_utc, age))
        while self.offsets and receipt_utc-self.offsets[0][0] > max(c.delay_window_s, c.clock_window_s):
            self.offsets.popleft()
        o_min, jitter = self.offset_stats()
        rebase = 0. if self.ref_o_min is None else o_min-self.ref_o_min
        self.ref_o_min = o_min
        recent = len(self._recent())
        validated = bool(host_synced and recent >= c.min_validation_samples
                         and -c.max_future_skew_s <= o_min <= c.max_clock_offset_s
                         and jitter <= c.max_latency_jitter_s)
        self.accepted += 1
        if validated:
            verdict = TimeVerdict(True, 'validated source time', 'source_validated', max(0., age-o_min), age, flags,
                                  latency_s=max(0., o_min))
        else:
            if recent < c.min_validation_samples:
                flags.append('clock_validation_pending')
            elif o_min < -c.max_future_skew_s:
                flags.append('clock_skew_detected')
            elif o_min > c.max_clock_offset_s:
                flags.append('large_offset_or_latency')
            if jitter is not None and jitter > c.max_latency_jitter_s:
                flags.append('latency_jitter_high')
            verdict = TimeVerdict(True, 'source time not validated; relative spacing only',
                                  'source_relative', max(0., age-o_min), age, flags)
        verdict.rebase_s = rebase
        self.last_verdict = verdict
        return verdict

    def status(self):
        o_min, jitter = self.offset_stats()
        v = self.last_verdict
        return dict(mode=v.mode if v else None, last_reason=v.reason if v else None,
                    flags=list(v.flags) if v else [],
                    age_s=None if v is None or v.age_s is None else round(v.age_s, 3),
                    offset_min_s=None if o_min is None else round(o_min, 3),
                    jitter_s=None if jitter is None else round(jitter, 3),
                    samples=len(self._recent()), delay_window_samples=len(self.offsets), accepted=self.accepted, rejected=self.rejected,
                    last_reject=self.last_reject, latency_s=round(v.latency_s, 3) if v else None,
                    reject_counts=dict(self.reject_counts), latency_monitor=self.latency.stats())


def chrony_offset(run=subprocess.run, timeout=1.):
    """(synced, |offset| s or None, source) from chronyc, else timedatectl."""
    try:
        out = run(['chronyc', '-c', 'tracking'], capture_output=True, text=True, timeout=timeout)
        if out.returncode == 0 and out.stdout.strip():
            fields = out.stdout.strip().splitlines()[0].split(',')
            leap = fields[-1].strip()
            return leap != 'Not synchronised', abs(float(fields[4])), 'chrony'
    except (OSError, subprocess.SubprocessError, ValueError, IndexError):
        pass
    try:
        out = run(['timedatectl', 'show', '-p', 'NTPSynchronized', '--value'],
                  capture_output=True, text=True, timeout=timeout)
        if out.returncode == 0:
            return out.stdout.strip() == 'yes', None, 'timedatectl'
    except (OSError, subprocess.SubprocessError):
        pass
    return False, None, 'unavailable'


def host_synced(check, max_offset, run=subprocess.run):
    """Host clock state for ``host_clock_check``: auto | assume_synced | unsynced."""
    if check == 'assume_synced':
        return dict(synced=True, offset_s=None, source='assumed (host_clock_check: assume_synced)')
    if check == 'unsynced':
        return dict(synced=False, offset_s=None, source='forced (host_clock_check: unsynced)')
    synced, offset, source = chrony_offset(run)
    if offset is not None and offset > max_offset:
        synced = False
    return dict(synced=bool(synced), offset_s=offset, source=source)
