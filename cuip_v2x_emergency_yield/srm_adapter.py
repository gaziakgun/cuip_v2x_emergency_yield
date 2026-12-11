"""SRM input adapter: strict decoding of the String SRM into an observation.

Required (unchanged; any missing or wrong value rejects the message):
``vehicle_type`` "emergency", ``request_type`` "preemptionRequest", ``lat``/``lon``
(decimal degrees, the position used), non-empty ``intersection``,
``srm.value = ["SignalRequestMessage", body]`` with ``requestor.id =
["stationID", 0..4294967295]`` and a non-empty ``requests`` list whose items carry
``request.inBoundLane = ["lane", 0..65535]`` and ``request.signalGroup`` 0..255.

Optional J2735 fields, read when present (all inside ``body``, JER-style as the rest
of the message; absent or "unavailable" values decode to None):

- ``timeStamp``: MinuteOfTheYear 0..527040 (527040 = unavailable);
- ``second``: DSecond, milliseconds within the minute, 0..65535 (60000..60999
  leap second; 61000..65535 reserved/unavailable);
- ``sequenceNumber``: MsgCount 0..127;
- ``requestor.position.position``: Position3D ``{"lat": 1e-7 deg, "long": 1e-7 deg,
  "elevation": 0.1 m}`` (lat 900000001 / long 1800000001 / elevation -4096 =
  unavailable). Classifier mode (``prefer_j2735``): this is the position used when
  present, the wrapper ``lat``/``lon`` otherwise; legacy mode always uses the wrapper.
  Cross-checked against ``lat``/``lon``: more than ``POSITION_MISMATCH_M`` apart flags
  ``srm_position_mismatch`` (the classifier marks the track unreliable);
- ``requestor.position.heading``: Angle 0..28800, units 0.0125 deg clockwise
  from north (28800 = unavailable);
- ``requestor.position.speed``: TransmissionAndSpeed ``{"transmisson": ...,
  "speed": 0..8191}`` (0.02 m/s units, 8191 = unavailable) or a bare Speed integer;
- ``requests[].request.outBoundLane``: IntersectionAccessPoint
  ``["lane" | "approach" | "connection", 0..65535]``;
- ``requests[].request.id``: IntersectionReferenceID ``{"region": 0..65535, "id":
  0..65535}``; ``requests[].request.requestID`` 0..255; ``requests[].request.requestType``
  string.

A present field with a wrong type or range rejects the whole message, as for the
mandatory fields. Without the optional fields the behaviour is the legacy one:
heading and speed are derived from consecutive positions and the time is the
arrival time; the observation marks them ``derived``.
"""
from dataclasses import dataclass
import json
import math

from .ev_input import EmergencyVehicleObservation, distance_m, quality_flags
from .ev_time import source_time_utc

POSITION_MISMATCH_M = 5.
ACCESS_POINTS = ('lane', 'approach', 'connection')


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
    j2735_lat: object = None        # requestor.position.position (deg) or None
    j2735_lon: object = None
    elevation_m: object = None
    lanes: tuple = ()               # per request: dict(in_lane, out_lane, signal_group, ...)


def integer(value, low, high):
    return type(value) is int and low <= value <= high


def optional_int(container, key, low, high, unavailable=None):
    if key not in container:
        return None
    value = container[key]
    if not integer(value, low, high):
        raise ValueError(f'invalid {key}')
    return None if unavailable is not None and value >= unavailable else value


def strict_json(payload, kind):
    def reject_constant(value):
        raise ValueError('nonfinite JSON constant')

    def unique_object(items):
        out = {}
        for key, value in items:
            if key in out:
                raise ValueError('duplicate JSON key')
            out[key] = value
        return out
    if not isinstance(payload, str) or len(payload) > 65536:
        raise ValueError(f'{kind} size/type')
    return json.loads(payload, parse_constant=reject_constant, object_pairs_hook=unique_object)


def position3d(container, key='position'):
    """(lat, lon, elevation_m) of a J2735 Position3D / coreData-style dict, or None."""
    if key not in container:
        return None
    p = container[key]
    if not isinstance(p, dict):
        raise ValueError(f'invalid {key}')
    lat = optional_int(p, 'lat', -900000000, 900000001, unavailable=900000001)
    lon = optional_int(p, 'long', -1799999999, 1800000001, unavailable=1800000001)
    if 'lat' not in p or 'long' not in p:
        raise ValueError(f'invalid {key}: lat/long required')
    elev = optional_int(p, 'elevation', -4096, 61439)
    elev = None if elev is None or elev == -4096 else elev*.1
    if lat is None or lon is None:
        return None
    return lat*1e-7, lon*1e-7, elev


def access_point(value, name):
    if (not isinstance(value, list) or len(value) != 2 or value[0] not in ACCESS_POINTS
            or not integer(value[1], 0, 65535)):
        raise ValueError(f'invalid {name}')
    return value[0], value[1]


def parse_srm(payload, station_id=19, monitored=None):
    """Decode one SRM. ``monitored`` None: only ``station_id`` is accepted (legacy).
    Otherwise a collection of station ids; empty accepts every station."""
    try:
        data = strict_json(payload, 'SRM')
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
        lanes = []
        for item in requests:
            req = item['request']
            lane = req['inBoundLane']
            if (not isinstance(lane, list) or len(lane) != 2 or lane[0] != 'lane'
                    or not integer(lane[1], 0, 65535)
                    or not integer(req['signalGroup'], 0, 255)):
                raise ValueError('invalid application lane/signalGroup')
            entry = dict(in_lane=lane[1], signal_group=req['signalGroup'], out=None,
                         intersection_id=None, request_id=None, request_type=None)
            if 'outBoundLane' in req:
                entry['out'] = access_point(req['outBoundLane'], 'outBoundLane')
            if 'id' in req:
                rid = req['id']
                if not isinstance(rid, dict) or 'id' not in rid:
                    raise ValueError('invalid request id')
                entry['intersection_id'] = dict(region=optional_int(rid, 'region', 0, 65535),
                                                id=optional_int(rid, 'id', 0, 65535))
            entry['request_id'] = optional_int(req, 'requestID', 0, 255)
            if 'requestType' in req:
                if not isinstance(req['requestType'], str) or not req['requestType']:
                    raise ValueError('invalid requestType')
                entry['request_type'] = req['requestType']
            lanes.append(entry)
        body = value[1]
        if not isinstance(body, dict):
            raise ValueError('invalid SignalRequestMessage')
        minute = optional_int(body, 'timeStamp', 0, 527040, unavailable=527040)
        second = optional_int(body, 'second', 0, 65535, unavailable=61000)
        count = optional_int(body, 'sequenceNumber', 0, 127)
        heading = speed = None
        j2735 = None
        position = body['requestor'].get('position')
        if position is not None:
            if not isinstance(position, dict):
                raise ValueError('invalid requestor position')
            j2735 = position3d(position, 'position')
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
                   minute, second, count, heading, speed,
                   *(j2735 if j2735 else (None, None, None)), tuple(lanes))
    except (KeyError, TypeError, IndexError, AttributeError, OverflowError, RecursionError) as exc:
        raise ValueError('malformed SRM structure') from exc


def srm_intent(srm):
    """Signal-request intent (data only; future crossing / turn prediction)."""
    return dict(intersection=srm.intersection,
                requests=[dict(in_bound_lane=['lane', e['in_lane']],
                               out_bound=list(e['out']) if e['out'] else None,
                               signal_group=e['signal_group'], intersection_id=e['intersection_id'],
                               request_id=e['request_id'], request_type=e['request_type'])
                          for e in srm.lanes],
                raw_requests=list(srm.requests))


def observation(srm, arrival_utc, prefer_j2735=False):
    """``EmergencyVehicleObservation`` of a decoded SRM received at ``arrival_utc``.
    ``prefer_j2735`` (classifier mode): position from requestor.position when present."""
    flags = []
    if srm.j2735_lat is not None and \
            distance_m(srm.lat, srm.lon, srm.j2735_lat, srm.j2735_lon) > POSITION_MISMATCH_M:
        flags.append('srm_position_mismatch')
    lat, lon, field, alt = srm.lat, srm.lon, 'lat/lon', (None, None)
    if prefer_j2735 and srm.j2735_lat is not None:
        lat, lon, field, alt = srm.j2735_lat, srm.j2735_lon, 'requestor.position', (srm.lat, srm.lon)
    src = source_time_utc(srm.minute_of_year, srm.second_ms, arrival_utc)
    return EmergencyVehicleObservation(
        station_id=srm.station_id, source='srm', lat=lat, lon=lon, arrival_time=arrival_utc,
        source_timestamp=src, heading_deg=srm.heading_deg, speed_mps=srm.speed_mps,
        elevation_m=srm.elevation_m, msg_count=srm.msg_count, intent=srm_intent(srm),
        quality=quality_flags(elevation=srm.elevation_m is not None, heading=srm.heading_deg is not None,
                              speed=srm.speed_mps is not None, time=src is not None, intent=True),
        flags=tuple(flags), position_field=field, alt_lat=alt[0], alt_lon=alt[1])


def read_srm(payload, arrival_utc, station_id=19, monitored=None, prefer_j2735=False):
    """Decode + observe (raises ValueError with the rejection reason)."""
    return observation(parse_srm(payload, station_id, monitored), arrival_utc, prefer_j2735)
