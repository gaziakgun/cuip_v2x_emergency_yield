"""Inverse of CARLA 0.9.15 GeoLocation::Transform, validated on the live map.

CARLA's GeoLocation.cpp uses anchored spherical Mercator even for +proj=tmerc.
The installed bridge carla_location_to_ros_point uses (x, -y, z). Applying
Autoware's TM projector directly to this simulated GNSS would introduce error.
No actor state is used for tracking, and no CARLA mutation is performed.
"""
import math
import re
import xml.etree.ElementTree as ET


class CarlaProjection:
    def __init__(self, cmap, location_factory):
        root = ET.fromstring(cmap.to_opendrive())
        ref = root.find('./header/geoReference')
        if ref is None or not ref.text:
            raise ValueError('missing OpenDRIVE georeference')
        tokens = dict(re.findall(r'\+(\w+)=([^\s]+)', ref.text))
        allowed = {'proj', 'lat_0', 'lon_0', 'datum', 'ellps', 'units', 'k', 'k_0', 'x_0', 'y_0', 'type'}
        if (set(tokens) - allowed or tokens.get('proj') not in ('merc', 'tmerc')
                or tokens.get('datum') != 'WGS84' or tokens.get('ellps', 'WGS84') != 'WGS84'
                or tokens.get('units', 'm') != 'm'):
            raise ValueError('unsupported CARLA georeference')
        if any(float(tokens.get(k, v)) != float(v)
               for k, v in (('x_0', '0'), ('y_0', '0'), ('k', '1'), ('k_0', '1'))):
            raise ValueError('unsupported georeference scale/offset')
        self.lat0, self.lon0 = float(tokens['lat_0']), float(tokens['lon_0'])
        if not (-85 < self.lat0 < 85 and -180 <= self.lon0 <= 180):
            raise ValueError('invalid map anchor')
        self.radius_scale = 6378137.0 * math.cos(math.radians(self.lat0))
        self.y0 = self._northing(self.lat0)
        self.map_name = cmap.name
        for x, y in ((0., 0.), (100., 0.), (0., 100.), (-500., 300.)):
            geo = cmap.transform_to_geolocation(location_factory(x=x, y=y))
            px, py = self.forward(geo.latitude, geo.longitude)
            if math.hypot(px-x, py+y) > .02:
                raise ValueError('CARLA GNSS inverse probe mismatch')

    def _northing(self, lat):
        return self.radius_scale * math.log(math.tan(math.radians(90.0+lat)/2))

    def forward(self, lat, lon):
        if not (-85 < lat < 85 and -180 <= lon <= 180):
            raise ValueError('GNSS outside supported CARLA region')
        x = self.radius_scale * math.radians(lon-self.lon0)
        y = self._northing(lat) - self.y0
        if not all(math.isfinite(v) for v in (x, y)) or math.hypot(x, y) > 50000:
            raise ValueError('GNSS outside local map region')
        return x, y

    def verify_autoware_info(self, info):
        origin = info.map_origin
        if (info.projector_type != 'TransverseMercator' or info.vertical_datum != 'WGS84'
                or abs(info.scale_factor-1) > 1e-6
                or abs(origin.latitude-self.lat0) > 1e-8
                or abs(origin.longitude-self.lon0) > 1e-8):
            raise ValueError('Autoware/CARLA map anchor or projection mismatch')
