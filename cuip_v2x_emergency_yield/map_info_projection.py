"""WGS84 latitude/longitude -> Autoware map XY.

Matches Autoware's TransverseMercatorProjector: WGS84 ellipsoid, central
meridian at the map origin longitude, scaled northing minus origin northing.
Other projector types and datums are rejected; no map conversion is performed.
"""

import math

from pyproj import CRS, Transformer


class MapInfoProjection:
    MODE = 'autoware_map'

    def __init__(self, info):
        self.mode = self.MODE
        self.lat0 = float(info.map_origin.latitude)
        self.lon0 = float(info.map_origin.longitude)
        self.scale = float(info.scale_factor)
        self.verify_autoware_info(info)

        local_crs = CRS.from_proj4(
            f'+proj=tmerc +lat_0={self.lat0:.15g} '
            f'+lon_0={self.lon0:.15g} '
            f'+k={self.scale:.12g} '
            '+x_0=0 +y_0=0 +datum=WGS84 +units=m +no_defs'
        )
        self.transformer = Transformer.from_crs(
            CRS.from_epsg(4326),
            local_crs,
            always_xy=True
        )

    def verify_autoware_info(self, info):
        try:
            lat = float(info.map_origin.latitude)
            lon = float(info.map_origin.longitude)
            scale = float(info.scale_factor)

            valid = (
                info.projector_type == 'TransverseMercator'
                and info.vertical_datum == 'WGS84'
                and math.isfinite(lat)
                and -85 < lat < 85
                and math.isfinite(lon)
                and -180 <= lon <= 180
                and math.isfinite(scale)
                and scale > 0
                and abs(lat - self.lat0) <= 1e-8
                and abs(lon - self.lon0) <= 1e-8
                and abs(scale - self.scale) <= 1e-6
            )
        except (AttributeError, TypeError, ValueError, OverflowError):
            valid = False

        if not valid:
            raise ValueError('Autoware map projection mismatch')

    def forward(self, lat, lon):
        lat, lon = float(lat), float(lon)

        if (
            not math.isfinite(lat)
            or not math.isfinite(lon)
            or not -85 < lat < 85
            or not -180 <= lon <= 180
        ):
            raise ValueError('Invalid GNSS coordinates')

        x, y = self.transformer.transform(lon, lat)

        if (
            not math.isfinite(x)
            or not math.isfinite(y)
            or math.hypot(x, y) > 50000
        ):
            raise ValueError('GNSS outside local map region')

        return x, y
