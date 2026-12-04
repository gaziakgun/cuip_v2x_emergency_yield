"""Strict decoding of the existing String SRM; application lane IDs stay metadata.

Optional J2735 fields (all inside ``srm.value[1]``, JER-style as the rest of the
message; absent or "unavailable" values decode to None):

- ``timeStamp``: MinuteOfTheYear 0..527040 (527040 = unavailable);
- ``second``: DSecond, milliseconds within the minute, 0..65535 (60000..60999
  leap second; 61000..65535 reserved/unavailable);
- ``sequenceNumber``: MsgCount 0..127;
- ``requestor.position.heading``: Angle 0..28800, units 0.0125 deg clockwise
  from north (28800 = unavailable);
- ``requestor.position.speed``: TransmissionAndSpeed ``{"transmisson": ...,
  "speed": 0..8191}`` (0.02 m/s units, 8191 = unavailable) or a bare Speed integer.

A present field with a wrong type or range rejects the whole message, as for
the mandatory fields.
"""
from dataclasses import dataclass
import json
import math


@dataclass(frozen=True)
class Srm:
    station_id: int
    lat: float
    lon: float
    intersection: str
    requests: tuple
    minute_of_year: object = None   # int or None
    second_ms: object = None        # int or None
    msg_count: object = None        # int or None
    heading_deg: object = None      # float, clockwise from north, or None
    speed_mps: object = None        # float or None


def integer(value, low, high):
    return type(value) is int and low <= value <= high


def optional_int(container, key, low, high, unavailable=None):
    if key not in container:
        return None
    value = container[key]
    if not integer(value, low, high):
        raise ValueError(f'invalid {key}')
    return None if unavailable is not None and value >= unavailable else value


def parse_srm(payload, station_id=19, monitored=None):
    """Decode one SRM. ``monitored`` None: only ``station_id`` is accepted (legacy).
    Otherwise a collection of station ids; empty accepts every station."""
    def reject_constant(value):
        raise ValueError('nonfinite JSON constant')
    def unique_object(items):
        out = {}
        for key, value in items:
            if key in out:
                raise ValueError('duplicate JSON key')
            out[key] = value
        return out
    try:
        if not isinstance(payload, str) or len(payload) > 65536:
            raise ValueError('SRM size/type')
        data = json.loads(payload, parse_constant=reject_constant, object_pairs_hook=unique_object)
        if data['vehicle_type'] != 'emergency' or data['request_type'] != 'preemptionRequest':
            raise ValueError('unrelated SRM')
        lat, lon = data['lat'], data['lon']
        if any(type(v) not in (float, int) or not math.isfinite(v) for v in (lat, lon)):
            raise ValueError('invalid GNSS number')
        if not (-90 < lat < 90 and -180 <= lon <= 180):
            raise ValueError('GNSS out of range')
        if not isinstance(data['intersection'], str) or not data['intersection']:
            raise ValueError('missing intersection')
        value = data['srm']['value']
        if not isinstance(value, list) or len(value) != 2 or value[0] != 'SignalRequestMessage':
            raise ValueError('invalid SignalRequestMessage')
        ident = value[1]['requestor']['id']
        if (not isinstance(ident, list) or len(ident) != 2 or ident[0] != 'stationID'
                or not integer(ident[1], 0, 4294967295)):
            raise ValueError('invalid stationID')
        if (ident[1] != station_id if monitored is None else bool(monitored) and ident[1] not in monitored):
            raise ValueError('unmonitored stationID')
        requests = value[1]['requests']
        if not isinstance(requests, list) or not requests:
            raise ValueError('missing requests')
        for item in requests:
            req = item['request']
            lane = req['inBoundLane']
            if (not isinstance(lane, list) or len(lane) != 2 or lane[0] != 'lane'
                    or not integer(lane[1], 0, 65535)
                    or not integer(req['signalGroup'], 0, 255)):
                raise ValueError('invalid application lane/signalGroup')
        body = value[1]
        if not isinstance(body, dict):
            raise ValueError('invalid SignalRequestMessage')
        minute = optional_int(body, 'timeStamp', 0, 527040, unavailable=527040)
        second = optional_int(body, 'second', 0, 65535, unavailable=61000)
        count = optional_int(body, 'sequenceNumber', 0, 127)
        heading = speed = None
        position = body['requestor'].get('position')
        if position is not None:
            if not isinstance(position, dict):
                raise ValueError('invalid requestor position')
            raw = optional_int(position, 'heading', 0, 28800, unavailable=28800)
            heading = None if raw is None else raw*.0125
            if 'speed' in position:
                field = position['speed']
                if isinstance(field, dict):
                    raw = optional_int(field, 'speed', 0, 8191, unavailable=8191)
                elif integer(field, 0, 8191):
                    raw = None if field == 8191 else field
                else:
                    raise ValueError('invalid speed')
                speed = None if raw is None else raw*.02
        return Srm(ident[1], float(lat), float(lon), data['intersection'], tuple(requests),
                   minute, second, count, heading, speed)
    except (KeyError, TypeError, IndexError, AttributeError, OverflowError, RecursionError) as exc:
        raise ValueError('malformed SRM structure') from exc
