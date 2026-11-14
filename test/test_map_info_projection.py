from types import SimpleNamespace as NS

import pytest

from cuip_v2x_emergency_yield.map_info_projection import (
    MapInfoProjection,
)


def info(lat=35.0422327201, lon=-85.2983169612, scale=1.0):
    return NS(
        projector_type='TransverseMercator',
        vertical_datum='WGS84',
        map_origin=NS(latitude=lat, longitude=lon),
        scale_factor=scale,
    )


def test_origin_is_zero_in_both_modes():
    src = info()

    for mode in MapInfoProjection.MODES:
        projection = MapInfoProjection(src, mode)
        assert projection.forward(
            src.map_origin.latitude,
            src.map_origin.longitude,
        ) == pytest.approx((0, 0), abs=0.00001)

        projection.verify_autoware_info(src)


def test_carla_gnss_reference():
    projection = MapInfoProjection(info(), 'carla_gnss')

    assert projection.forward(
        35.0452327201, -85.2933169612
    ) == pytest.approx(
        (455.7024983707, 333.9646042148),
        abs=0.002,
    )


def test_autoware_tm_reference():
    projection = MapInfoProjection(info(), 'autoware_map')

    assert projection.forward(
        35.0452327201, -85.2933169612
    ) == pytest.approx(
        (456.1895278096, 332.8355564923),
        abs=0.002,
    )


def test_invalid_inputs_rejected():
    with pytest.raises(ValueError):
        MapInfoProjection(info(), 'invalid_mode')

    projection = MapInfoProjection(info(), 'carla_gnss')

    with pytest.raises(ValueError):
        projection.verify_autoware_info(info(lat=36))

    with pytest.raises(ValueError):
        MapInfoProjection(info(scale=0.9996), 'carla_gnss')

    with pytest.raises(ValueError):
        projection.forward(float('nan'), -85)


def test_autoware_tm_matches_installed_projector_and_wire_scale():
    """Compare with the deployed C++ projector, including float32 wire scale."""
    pytest.importorskip('lanelet2')
    binding = pytest.importorskip(
        'autoware_lanelet2_extension_python._autoware_lanelet2_extension_python_boost_python_projection')
    from lanelet2.io import Origin
    from lanelet2.core import GPSPoint
    from autoware_map_msgs.msg import MapProjectorInfo
    from rclpy.serialization import serialize_message, deserialize_message
    for lat0, lon0 in [(35., -85.), (-33., 151.), (50., 8.)]:
        src = MapProjectorInfo(projector_type='TransverseMercator',
                               vertical_datum='WGS84', scale_factor=.9996)
        src.map_origin.latitude, src.map_origin.longitude = lat0, lon0
        src = deserialize_message(serialize_message(src), MapProjectorInfo)
        actual = binding.TransverseMercatorProjector(Origin(lat0, lon0))
        projection = MapInfoProjection(src, 'autoware_map')
        for dlat, dlon in [(0., 0.), (.003, .005), (-.1, -.1), (.2, .2)]:
            lat, lon = lat0+dlat, lon0+dlon
            point = actual.forward(GPSPoint(lat, lon, 0.))
            # The binding's constructor uses double .9996; MapProjectorInfo is float32.
            assert projection.forward(lat, lon) == pytest.approx((point.x, point.y), abs=.002)
