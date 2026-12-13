"""Distance calculations used by flight-log expressions."""

from math import hypot, radians
from types import SimpleNamespace

import pytest

from pymavlink import mavexpression, mavextra
from pymavlink.dialects.v10 import common as mavlink1
from pymavlink.dialects.v20 import common as mavlink2


@pytest.mark.parametrize("fields, altitude_field, scale", [
    ({"Lat": 37.0, "Lng": -122.0}, "Alt", 1),
    ({"Lat": 37.0, "Lon": -122.0}, "Alt", 1),
    ({"lat": 370000000, "lon": -1220000000, "cog": 0}, "alt", 1000),
], ids=["dataflash-lng", "dataflash-lon", "gps-raw"])
def test_distance_two_vertical_separation(fields, altitude_field, scale):
    lower = SimpleNamespace(**fields, **{altitude_field: -25 * scale})
    upper = SimpleNamespace(**fields, **{altitude_field: 75 * scale})

    assert mavextra.distance_two(lower, upper) == 0.0
    assert mavextra.distance_two(lower, upper, horizontal=True) == 0.0
    assert mavextra.distance_two(lower, upper, horizontal=False) == 100.0
    assert mavextra.distance_two(lower, upper, False) == 100.0
    assert mavextra.distance_two(upper, lower, False) == 100.0


def test_distance_two_combines_ground_and_vertical_separation():
    start = SimpleNamespace(Lat=0.0, Lng=0.0, Alt=0.0)
    end = SimpleNamespace(Lat=0.0, Lng=0.001, Alt=100.0)
    ground_distance = 6371000 * radians(0.001)

    assert mavextra.distance_two(start, end) == pytest.approx(ground_distance)
    assert mavextra.distance_two(start, end, False) == pytest.approx(
        hypot(ground_distance, 100.0))


def test_distance_two_in_flight_log_expression():
    positions = {
        "GPS1": SimpleNamespace(Lat=37.0, Lng=-122.0, Alt=0.0),
        "GPS2": SimpleNamespace(Lat=37.0, Lng=-122.0, Alt=100.0),
    }

    assert mavexpression.evaluate_expression(
        "distance_two(GPS1, GPS2)", positions) == 0.0
    assert mavexpression.evaluate_expression(
        "distance_two(GPS1, GPS2, horizontal=False)", positions) == 100.0


def test_distance_two_invalid_positions(capsys):
    assert mavextra.distance_two(SimpleNamespace(), SimpleNamespace(), False) is None
    assert capsys.readouterr().out


@pytest.fixture(params=[mavlink1, mavlink2], ids=["mavlink1", "mavlink2"])
def global_position(request):
    def make_position(lat, lon, alt):
        return request.param.MAVLink_global_position_int_message(
            time_boot_ms=0, lat=lat, lon=lon, alt=alt, relative_alt=0,
            vx=0, vy=0, vz=0, hdg=0)
    return make_position


@pytest.mark.parametrize("lat, lon", [
    (371234567, -1221234567), (-371234567, 1221234567),
])
def test_global_position_int_matches_dataflash(global_position, lat, lon):
    position = global_position(lat, lon, -25000)
    dataflash = SimpleNamespace(Lat=lat * 1e-7, Lng=lon * 1e-7, Alt=-25.0)

    assert mavextra.get_lat_lon_alt(position) == pytest.approx(
        (radians(dataflash.Lat), radians(dataflash.Lng), -25.0))
    assert mavextra.distance_two(position, dataflash, False) == pytest.approx(
        0.0, abs=1e-6)


@pytest.mark.parametrize("lat, lon", [(100, 0), (0, 100)])
def test_global_position_int_distances(global_position, lat, lon):
    start = global_position(0, 0, -25000)
    end = global_position(lat, lon, 75000)
    ground_distance = 6371000 * radians(1e-5)
    slant_distance = hypot(ground_distance, 100.0)

    assert mavextra.distance_two(start, end) == pytest.approx(ground_distance)
    assert mavextra.distance_two(start, end, False) == pytest.approx(slant_distance)
    assert mavextra.distance_two(end, start, False) == pytest.approx(slant_distance)
    assert mavexpression.evaluate_expression(
        "distance_two(A, B, horizontal=False)",
        {"A": start, "B": end}) == pytest.approx(slant_distance)


@pytest.mark.parametrize("typed", [False, True])
def test_floating_coordinate_units_unchanged(typed):
    position = SimpleNamespace(lat=37.0, lon=-122.0, alt=25000)
    if typed:
        position.get_type = lambda: "OTHER_POSITION"

    assert mavextra.get_lat_lon_alt(position) == pytest.approx(
        (radians(37.0), radians(-122.0), 25.0))
