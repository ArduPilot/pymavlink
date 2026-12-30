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


def test_distance_home_df_uses_gps_and_origin():
    positions = {
        "GPS": SimpleNamespace(Lat=0.0, Lng=0.001, Alt=600.0),
        "ORGN": SimpleNamespace(Lat=0.0, Lng=0.0, Alt=580.0),
    }
    ground_distance = 6371000 * radians(0.001)

    assert mavextra.distance_home_df(
        positions["GPS"], positions["ORGN"]) == pytest.approx(ground_distance)
    assert mavexpression.evaluate_expression(
        "distance_home_df(GPS, ORGN)", positions) == pytest.approx(ground_distance)


def test_distance_home_df_before_origin_is_known():
    # before the first ORGN message the expression is skipped, not an error
    gps = SimpleNamespace(Lat=0.0, Lng=0.001, Alt=600.0)

    assert mavexpression.evaluate_expression(
        "distance_home_df(GPS, ORGN) > 1", {"GPS": gps}) is None


def test_dcm_update_integrates_gyro(monkeypatch):
    monkeypatch.setattr(mavextra, "dcm_state", None)
    att = SimpleNamespace(Roll=0.0, Pitch=0.0, Yaw=90.0)
    imu = SimpleNamespace(GyrX=0.01, GyrY=0.0, GyrZ=0.0, AccX=0.0, AccY=0.0, AccZ=-9.8)
    mag = SimpleNamespace(MagX=200.0, MagY=0.0, MagZ=-400.0)

    state = mavextra.DCM_update(imu, att, mag, None)

    # one step at the default 50 Hz rate
    assert state.roll == pytest.approx(0.01 / 50)
    assert state.pitch == pytest.approx(0.0)
    assert state.yaw == pytest.approx(radians(90))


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


def test_mag_field_df_offsets_and_soft_iron():
    mag = SimpleNamespace(MagX=3.0, MagY=4.0, MagZ=0.0, OfsX=1.0, OfsY=1.0, OfsZ=0.0)

    assert mavextra.mag_field_df(mag) == pytest.approx(5.0)
    assert mavextra.mag_field_df(mag, ofs=(1.0, 2.0, 0.0)) == pytest.approx(hypot(3.0, 5.0))
    assert mavextra.mag_field_df(
        mag,
        ofs=(1.0, 1.0, 0.0),
        diagonals=(2.0, 2.0, 2.0),
        offdiagonals=(0.0, 0.0, 0.0),
    ) == pytest.approx(10.0)
    assert mavextra.mag_field_df(
        mag,
        ofs=(1.0, 1.0, 0.0),
        diagonals=(1.0, 1.0, 1.0),
        offdiagonals=(0.5, 0.0, 0.0),
    ) == pytest.approx(hypot(3.0 + 2.0, 1.5 + 4.0))


def test_terrain_margin_lat_lon_same_position(monkeypatch):
    monkeypatch.setattr(mavextra, "terrain_height", lambda lat, lon: 100.0)
    # vehicle straight above the antenna: start and end positions are equal
    assert mavextra.terrain_margin_lat_lon(-35.0, 149.0, 150.0, -35.0, 149.0, 120.0) == pytest.approx(50.0)


def test_terrain_margin_lat_lon_nan_end_position(monkeypatch):
    monkeypatch.setattr(mavextra, "terrain_height", lambda lat, lon: 100.0)
    # a NaN end position still raises, as it did before equal points were handled
    with pytest.raises(ValueError):
        mavextra.terrain_margin_lat_lon(-35.0, 149.0, 150.0, float("nan"), 149.0, 120.0)


def test_sawtooth_uses_time_since_boot():
    # ATTITUDE has time_boot_ms; one period is 5 minutes, so 2.5 minutes is halfway up
    attitude = SimpleNamespace(time_boot_ms=150000)
    assert mavextra.sawtooth(attitude) == pytest.approx(1.0)
    attitude.time_boot_ms = 450000  # 7.5 minutes: halfway back down
    assert mavextra.sawtooth(attitude) == pytest.approx(1.0)
    attitude.time_boot_ms = 300000  # 5 minutes: the top
    assert mavextra.sawtooth(attitude) == pytest.approx(2.0)
