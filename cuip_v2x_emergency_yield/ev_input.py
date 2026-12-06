"""Common emergency-vehicle observation layer (design doc section 13; EV_CLASSIFIER.md "Inputs").

The input adapters (``srm_adapter.py``, ``bsm_adapter.py``) are the only code that
reads raw V2X messages. Each turns one message into an
``EmergencyVehicleObservation``; the tracker, classifier, triggers, follow,
oncoming and crossing logic consume nothing else (``input_fusion.py`` combines the
observations of one station).

Field quality (``EmergencyVehicleObservation.quality``):

- ``measured``: the value is carried in the message;
- ``derived``: the message does not carry it; the node computes it: heading and
  speed from consecutive positions (velocity regression), time = arrival time;
- ``missing``: not carried and not derived (lightbar, siren, response type, intent).

Pure: no ROS imports.
"""
from dataclasses import dataclass, field
import math

SOURCES = ('bsm', 'srm')
MEASURED, DERIVED, MISSING = 'measured', 'derived', 'missing'
QUALITIES = (MEASURED, DERIVED, MISSING)
QUALITY_FIELDS = ('position', 'elevation', 'heading', 'speed', 'time', 'lightbar', 'siren',
                  'response_type', 'intent')
# Fields the node derives when the message does not carry them.
DERIVABLE = ('heading', 'speed', 'time')


@dataclass(frozen=True)
class EmergencyVehicleObservation:
    """One decoded V2X message of one emergency vehicle.

    ``lat``/``lon``: WGS84 degrees (the node projects them to map XY with the map
    projector). ``arrival_time``: host UTC seconds at receipt. ``source_timestamp``:
    UTC seconds decoded from the message (SRM timeStamp/second, BSM secMark resolved
    with the receipt minute), or None. ``heading_deg``: clockwise from north.
    ``intent``: SRM signal-request data (intersection, inBound/outBound lanes), kept
    as data only."""
    station_id: int
    source: str
    lat: float
    lon: float
    arrival_time: float
    source_timestamp: object = None
    heading_deg: object = None
    speed_mps: object = None
    elevation_m: object = None
    msg_count: object = None
    lightbar_active: object = None
    siren_active: object = None
    lightbar_raw: object = None
    siren_raw: object = None
    response_type: object = None
    intent: object = None
    quality: dict = field(default_factory=dict)
    flags: tuple = ()
    # Which message field gave lat/lon (SRM: 'requestor.position' or 'lat/lon'), and the
    # other SRM position (wrapper lat/lon while the J2735 one is used) for the cross-check.
    position_field: str = ''
    alt_lat: object = None
    alt_lon: object = None
    # BSM coreData.accuracy (J2735 PositionalAccuracy, one standard deviation):
    # dict(semi_major_m, semi_minor_m, orientation_deg) or None (absent / unavailable).
    accuracy: object = None
    # BSM coreData.size (J2735 VehicleSize), metres; None: not sent / unavailable.
    vehicle_width_m: object = None
    vehicle_length_m: object = None

    def __post_init__(self):
        if self.source not in SOURCES:
            raise ValueError(f'source must be one of {SOURCES}')
        bad = {k: v for k, v in self.quality.items() if k not in QUALITY_FIELDS or v not in QUALITIES}
        if bad:
            raise ValueError(f'invalid quality flags {bad}')

    def q(self, name):
        return self.quality.get(name, MISSING)


def quality_flags(*, position=True, elevation=False, heading=False, speed=False, time=False,
                  lightbar=False, siren=False, response_type=False, intent=False):
    """Quality dict from 'carried in the message' booleans. Heading, speed and time
    that are not carried are ``derived`` (the node computes them); the rest
    ``missing``."""
    present = dict(position=position, elevation=elevation, heading=heading, speed=speed, time=time,
                   lightbar=lightbar, siren=siren, response_type=response_type, intent=intent)
    return {k: MEASURED if v else (DERIVED if k in DERIVABLE else MISSING) for k, v in present.items()}


def distance_m(lat1, lon1, lat2, lon2):
    """Great-circle distance (equirectangular; metres, adequate below ~10 km)."""
    r = 6371008.8
    x = math.radians(lon2-lon1)*math.cos(math.radians((lat1+lat2)/2))
    y = math.radians(lat2-lat1)
    return r*math.hypot(x, y)


class InputStats:
    """Per-source accept/reject counters for the status (adapter rejections included)."""

    def __init__(self):
        self.s = {src: dict(accepted=0, rejected=0, reject_counts={}, last_reject=None,
                            last_reject_utc=None, last_accept_utc=None, ignored=0, ignored_reasons={},
                            ignored_stations={}) for src in SOURCES}

    def accept(self, source, utc):
        d = self.s[source]
        d['accepted'] += 1
        d['last_accept_utc'] = round(utc, 3)

    def reject(self, source, reason, utc):
        d = self.s[source]
        d['rejected'] += 1
        key = str(reason).split(':')[0]
        d['reject_counts'][key] = d['reject_counts'].get(key, 0)+1
        d['last_reject'] = str(reason)
        d['last_reject_utc'] = round(utc, 3)

    def ignore(self, source, reason='input disabled', station=None, utc=None):
        """Message not used: input disabled, or a BSM of a vehicle that is not an
        active emergency vehicle ("ignored: not active")."""
        d = self.s[source]
        d['ignored'] += 1
        d['ignored_reasons'][reason] = d['ignored_reasons'].get(reason, 0)+1
        if station is not None:
            d['ignored_stations'][str(station)] = dict(reason='ignored: '+reason,
                                                       last_utc=None if utc is None else round(utc, 3))
            if len(d['ignored_stations']) > 16:
                d['ignored_stations'].pop(next(iter(d['ignored_stations'])))

    def status(self):
        return {src: dict(d, reject_counts=dict(d['reject_counts']), ignored_reasons=dict(d['ignored_reasons']),
                          ignored_stations={k: dict(v) for k, v in d['ignored_stations'].items()})
                for src, d in self.s.items()}
