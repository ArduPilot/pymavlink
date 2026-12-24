"""Distance calculations used by flight-log expressions."""

from math import hypot, radians
from types import SimpleNamespace

import pytest

from pymavlink import mavexpression, mavextra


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


def test_airspeed_ratio_rescales_to_new_ratio(monkeypatch):
    from pymavlink import mavutil
    monkeypatch.setattr(mavutil, "mavfile_global",
                        SimpleNamespace(params={"ARSPD_RATIO": 2.0}))
    vfr_hud = SimpleNamespace(airspeed=20.0)

    assert mavextra.airspeed_ratio(vfr_hud, ratio=2.0) == pytest.approx(20.0)
    assert mavextra.airspeed_ratio(vfr_hud, ratio=8.0) == pytest.approx(40.0)
    assert mavexpression.evaluate_expression(
        "airspeed_ratio(VFR_HUD, 8.0)", {"VFR_HUD": vfr_hud}) == pytest.approx(40.0)
