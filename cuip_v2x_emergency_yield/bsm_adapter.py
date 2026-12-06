"""BSM input adapter (primary source): strict decoding of a J2735-style
BasicSafetyMessage carried as JSON in std_msgs/String (default topic /v2x/bsm).

Accepted forms (JER-style, as the SRM): a MessageFrame
``{"messageId": 20, "value": ["BasicSafetyMessage", bsm]}`` or the bare ``bsm``
object. ``bsm``:

``coreData`` (required; every listed key must be present, values may be the J2735
"unavailable" code):

- ``id``: TemporaryID, 4 octets as 8 hex digits ("0000000A") or an integer
  0..4294967295; it is the station id used to match the vehicle's SRMs
  (``requestor.id.stationID``), so the sender must use the same value for both;
- ``secMark``: DSecond 0..65535 ms in the minute (60000..60999 leap second;
  61000..65535 unavailable). The full time is resolved with the receipt UTC minute
  (the nearest of the previous / same / next minute: handles the minute rollover);
- ``lat`` -900000000..900000001, ``long`` -1799999999..1800000001 (1e-7 deg;
  unavailable rejects the message: no position);
- ``elev`` -4096..61439 (0.1 m; -4096 unavailable);
- ``speed`` 0..8191 (0.02 m/s; 8191 unavailable);
- ``heading`` 0..28800 (0.0125 deg clockwise from north; 28800 unavailable);
- ``msgCnt`` 0..127, optional (replay / reorder check);
- ``size`` (VehicleSize), optional: ``width`` 0..1023 and ``length`` 0..4095 (cm; 0 =
  unavailable): the vehicle footprint for the Move Over clearance (else the defaults);
- ``accuracy`` (PositionalAccuracy), optional: ``semiMajor`` and ``semiMinor`` 0..255
  (0.05 m, one standard deviation; 254 means >= 12.7 m, 255 unavailable) and
  ``orientation`` 0..65535 (0.0054932479 deg from north; 65535 unavailable). A
  semi-major axis that is unavailable makes the whole accuracy unavailable; a valid
  one scales the association gate (``input_fusion``).

``partII`` (optional): a list of ``{"partII-Id": 0..63, "partII-Value": value}``.
For ``partII-Id`` 1 (SpecialVehicleExtensions) the value is
``["SpecialVehicleExtensions", ext]`` or ``ext``; ``ext.vehicleAlerts`` (optional)
has ``lightsUse`` (LightbarInUse) and ``sirenUse`` (SirenInUse) required, and
``responseType`` (ResponseType), ``sspRights`` 0..31, ``multi`` optional.
Enumerations are the J2735 names (e.g. "inUse") or their integer codes. Other
partII entries are skipped.

Any wrong type or range rejects the whole message. A non-empty ``monitored`` list
(station allowlist, used in tests; empty in real use) also rejects other stations.

Emergency activity (``emergency_active``, applied by the node to every BSM that
decoded): it counts only with ``vehicleAlerts.responseType`` = emergency or
stationary (an emergency vehicle working on scene, Phase 3 Move Over) AND the
lightbar OR the siren in use (either is enough: a vehicle on scene typically has
the lights on and the siren off). Otherwise the BSM is ignored ("ignored: not
active"; no track, no yield).
"""
from dataclasses import dataclass
import re

from .ev_input import EmergencyVehicleObservation, quality_flags
from .ev_time import source_time_utc
from .srm_adapter import integer, optional_int, strict_json

LIGHTBAR = ('unavailable', 'notInUse', 'inUse', 'yellowCautionLights', 'schooldBusLights',
            'arrowSignsActive', 'slowMovingVehicle', 'freqStops')
SIREN = ('unavailable', 'notInUse', 'inUse', 'reserved')
RESPONSE_TYPE = ('notInUseOrNotEquipped', 'emergency', 'nonEmergency', 'pursuit', 'stationary',
                 'slowMoving', 'stopAndGoMovement')
ACTIVE_RESPONSE_TYPES = ('emergency', 'stationary')
CORE_KEYS = ('id', 'secMark', 'lat', 'long', 'elev', 'speed', 'heading')
HEX_ID = re.compile(r'^[0-9A-Fa-f]{8}$')


@dataclass(frozen=True)
class Bsm:
    station_id: int
    lat: float
    lon: float
    second_ms: object = None
    msg_count: object = None
    elevation_m: object = None
    speed_mps: object = None
    heading_deg: object = None
    lightbar: object = None          # LightbarInUse name, None: not sent
    siren: object = None             # SirenInUse name
    response_type: object = None     # ResponseType name
    has_alerts: bool = False
    accuracy: object = None          # dict(semi_major_m, semi_minor_m, orientation_deg) or None
    width_m: object = None           # coreData.size, None: not sent / unavailable
    length_m: object = None


def enum(value, names, name):
    if integer(value, 0, len(names)-1):
        return names[value]
    if isinstance(value, str) and value in names:
        return value
    raise ValueError(f'invalid {name}')


def temporary_id(value):
    if integer(value, 0, 4294967295):
        return value
    if isinstance(value, str) and HEX_ID.match(value):
        return int(value, 16)
    raise ValueError('invalid id')


def vehicle_alerts(part2):
    """(lightbar, siren, response_type) names from partII, or None without vehicleAlerts."""
    if not isinstance(part2, list):
        raise ValueError('invalid partII')
    found = None
    for item in part2:
        if not isinstance(item, dict) or not integer(item.get('partII-Id'), 0, 63) or 'partII-Value' not in item:
            raise ValueError('invalid partII entry')
        if item['partII-Id'] != 1:
            continue
        ext = item['partII-Value']
        if isinstance(ext, list):
            if len(ext) != 2 or ext[0] != 'SpecialVehicleExtensions':
                raise ValueError('invalid SpecialVehicleExtensions')
            ext = ext[1]
        if not isinstance(ext, dict):
            raise ValueError('invalid SpecialVehicleExtensions')
        if 'vehicleAlerts' not in ext:
            continue
        alerts = ext['vehicleAlerts']
        if not isinstance(alerts, dict) or found is not None:
            raise ValueError('invalid vehicleAlerts')
        lights = enum(alerts['lightsUse'], LIGHTBAR, 'lightsUse')
        siren = enum(alerts['sirenUse'], SIREN, 'sirenUse')
        response = enum(alerts['responseType'], RESPONSE_TYPE, 'responseType') if 'responseType' in alerts else None
        optional_int(alerts, 'sspRights', 0, 31)
        if 'multi' in alerts and not isinstance(alerts['multi'], (str, int)):
            raise ValueError('invalid multi')
        found = (lights, siren, response)
    return found


def positional_accuracy(value):
    """J2735 PositionalAccuracy -> dict or None (unavailable). Raises on a wrong type/range."""
    if not isinstance(value, dict):
        raise ValueError('invalid coreData accuracy')
    major = optional_int(value, 'semiMajor', 0, 255)
    minor = optional_int(value, 'semiMinor', 0, 255)
    orient = optional_int(value, 'orientation', 0, 65535)
    if major is None or minor is None or orient is None:
        raise ValueError('coreData accuracy needs semiMajor/semiMinor/orientation')
    if major == 255:
        return None
    major_m = major*.05
    minor_m = None if minor == 255 else min(minor*.05, major_m)
    return dict(semi_major_m=round(major_m, 2), semi_minor_m=None if minor_m is None else round(minor_m, 2),
                orientation_deg=None if orient == 65535 else round(orient*.0054932479, 2))


def vehicle_size(value):
    """J2735 VehicleSize -> (width_m, length_m), each None when 0 (unavailable)."""
    if not isinstance(value, dict):
        raise ValueError('invalid coreData size')
    width = optional_int(value, 'width', 0, 1023)
    length = optional_int(value, 'length', 0, 4095)
    if width is None or length is None:
        raise ValueError('coreData size needs width/length')
    return (width/100. if width else None), (length/100. if length else None)


def parse_bsm(payload, monitored=()):
    """Decode one BSM. ``monitored``: station allowlist; empty: every station."""
    try:
        data = strict_json(payload, 'BSM')
        if not isinstance(data, dict):
            raise ValueError('invalid BSM')
        if 'messageId' in data or 'value' in data:
            value = data['value']
            if (data['messageId'] != 20 or not isinstance(value, list) or len(value) != 2
                    or value[0] != 'BasicSafetyMessage'):
                raise ValueError('not a BasicSafetyMessage')
            data = value[1]
            if not isinstance(data, dict):
                raise ValueError('invalid BSM')
        core = data['coreData']
        if not isinstance(core, dict):
            raise ValueError('invalid coreData')
        missing = [k for k in CORE_KEYS if k not in core]
        if missing:
            raise ValueError('missing coreData '+'/'.join(missing))
        sid = temporary_id(core['id'])
        second = optional_int(core, 'secMark', 0, 65535, unavailable=61000)
        lat = optional_int(core, 'lat', -900000000, 900000001, unavailable=900000001)
        lon = optional_int(core, 'long', -1799999999, 1800000001, unavailable=1800000001)
        if lat is None or lon is None:
            raise ValueError('position unavailable')
        elev = optional_int(core, 'elev', -4096, 61439)
        speed = optional_int(core, 'speed', 0, 8191, unavailable=8191)
        heading = optional_int(core, 'heading', 0, 28800, unavailable=28800)
        count = optional_int(core, 'msgCnt', 0, 127)
        accuracy = positional_accuracy(core['accuracy']) if 'accuracy' in core else None
        width, length = vehicle_size(core['size']) if 'size' in core else (None, None)
        alerts = vehicle_alerts(data['partII']) if 'partII' in data else None
        if monitored and sid not in monitored:
            raise ValueError('unmonitored stationID')
        lights, siren, response = alerts or (None, None, None)
        return Bsm(sid, lat*1e-7, lon*1e-7, second, count,
                   None if elev in (None, -4096) else elev*.1,
                   None if speed is None else speed*.02, None if heading is None else heading*.0125,
                   lights, siren, response, alerts is not None, accuracy, width, length)
    except (KeyError, TypeError, IndexError, AttributeError, OverflowError, RecursionError) as exc:
        raise ValueError('malformed BSM structure') from exc


def active(name, on='inUse', unavailable=('unavailable', 'reserved')):
    """True / False / None (not sent or unavailable)."""
    if name is None or name in unavailable:
        return None
    return name == on


def observation(bsm, arrival_utc):
    src = source_time_utc(None, bsm.second_ms, arrival_utc)
    lights, siren = active(bsm.lightbar), active(bsm.siren)
    response = None if bsm.response_type in (None, 'notInUseOrNotEquipped') else bsm.response_type
    return EmergencyVehicleObservation(
        station_id=bsm.station_id, source='bsm', lat=bsm.lat, lon=bsm.lon, arrival_time=arrival_utc,
        source_timestamp=src, heading_deg=bsm.heading_deg, speed_mps=bsm.speed_mps,
        elevation_m=bsm.elevation_m, msg_count=bsm.msg_count, lightbar_active=lights, siren_active=siren,
        lightbar_raw=bsm.lightbar, siren_raw=bsm.siren, response_type=response, accuracy=bsm.accuracy,
        vehicle_width_m=bsm.width_m, vehicle_length_m=bsm.length_m,
        quality=quality_flags(elevation=bsm.elevation_m is not None, heading=bsm.heading_deg is not None,
                              speed=bsm.speed_mps is not None, time=src is not None,
                              lightbar=lights is not None, siren=siren is not None,
                              response_type=response is not None))


def emergency_active(obs):
    """(counts, reason): responseType emergency or stationary (on scene) AND (lightbar
    OR siren in use)."""
    if obs.response_type is None and obs.lightbar_raw is None and obs.siren_raw is None:
        return False, 'not active: no vehicleAlerts'
    if obs.response_type not in ACTIVE_RESPONSE_TYPES:
        return False, f'not active: responseType {obs.response_type or "unavailable"}'
    if not (obs.lightbar_active or obs.siren_active):
        return False, 'not active: lights and siren off'
    return True, 'active'


def read_bsm(payload, arrival_utc, monitored=()):
    """Decode + observe (raises ValueError with the rejection reason)."""
    return observation(parse_bsm(payload, monitored), arrival_utc)
