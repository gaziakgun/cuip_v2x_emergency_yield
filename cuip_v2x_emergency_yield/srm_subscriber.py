"""Strict decoding of the existing String SRM; application lane IDs stay metadata."""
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


def integer(value, low, high):
    return type(value) is int and low <= value <= high


def parse_srm(payload, station_id=19):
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
                or not integer(ident[1], 0, 4294967295) or ident[1] != station_id):
            raise ValueError('unmonitored/invalid stationID')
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
        return Srm(ident[1], float(lat), float(lon), data['intersection'], tuple(requests))
    except (KeyError, TypeError, IndexError, OverflowError, RecursionError) as exc:
        raise ValueError('malformed SRM structure') from exc
