"""Elapsed-time checks must survive wall-clock corrections on a live connection."""
from unittest.mock import Mock

import pytest

from pymavlink import mavparm, mavutil


class Clock:
    def __init__(self, jump=0):
        self.elapsed = 0.0
        self.jump = jump
        self.wall = 10000.0

    def time(self):
        return self.wall + self.elapsed + (self.jump if self.elapsed else 0)

    def monotonic(self):
        return 0.25 + self.elapsed

    def sleep(self, seconds):
        self.elapsed += seconds
        assert self.elapsed < 10, "elapsed-time operation failed to stop"


@pytest.fixture
def clock(monkeypatch):
    value = Clock()
    monkeypatch.setattr(mavutil, 'time', value)
    monkeypatch.setattr(mavparm, 'time', value)
    return value


@pytest.mark.parametrize('jump', [-3600, 0, 3600])
def test_recv_match_timeout(clock, jump):
    clock.jump = jump
    port = mavutil.mavfile(None, 'test', input=False)
    port.recv_msg = Mock(return_value=None)
    port.select = clock.sleep
    assert port.recv_match(blocking=True, timeout=1) is None
    assert 1 <= clock.elapsed <= 1.5


@pytest.mark.parametrize('jump', [-3600, 0, 3600])
def test_parameter_retry_timeout(clock, jump):
    clock.jump = jump
    port = mavutil.mavfile(None, 'test', input=False)
    port.write = Mock()
    port.recv_match = Mock(return_value=None)
    params = mavparm.MAVParmDict()
    assert params.mavset(port, 'TEST', 3, retries=2) is False
    assert 2 <= clock.elapsed <= 2.3
    assert port.write.call_count == 2
    assert 'TEST' not in params


@pytest.mark.parametrize('jump', [-3600, 0, 3600])
def test_message_age_and_wall_timestamp(clock, jump):
    port = mavutil.mavfile(None, 'test', input=False)
    message = mavutil.mavlink.MAVLink_attitude_message(100, 0, 0, 0, 0, 0, 0)
    port.post_message(message)
    assert message._timestamp == 10000.0
    clock.jump = jump
    clock.sleep(0.5)
    assert port.time_since('ATTITUDE') == pytest.approx(0.5)
    assert port.time_since('NOT_RECEIVED') == pytest.approx(0.5)
    assert message._timestamp == 10000.0


def test_playback_keeps_recorded_timestamp(clock):
    port = mavutil.mavfile(None, 'test', input=False)
    port._timestamp = 9900.0
    message = mavutil.mavlink.MAVLink_attitude_message(100, 0, 0, 0, 0, 0, 0)
    port.post_message(message)
    assert message._timestamp == 9900.0
    assert not hasattr(message, '_timestamp_monotonic')
    assert port.time_since('ATTITUDE') == 100.0


@pytest.mark.parametrize('jump', [-3600, 0, 3600])
def test_periodic_event(clock, jump):
    event = mavutil.periodic_event(1)
    clock.jump = jump
    clock.sleep(0.5)
    assert event.trigger() is False
    clock.sleep(0.5)
    assert event.trigger() is True
    assert event.trigger() is False


def test_force_and_first_parameter_fetch_at_low_uptime(clock):
    event = mavutil.periodic_event(1)
    event.force()
    assert event.trigger() is True
    assert event.trigger() is False
    port = mavutil.mavfile(None, 'test', input=False)
    port.write = Mock()
    port.param_fetch_all()
    port.param_fetch_all()
    assert port.write.call_count == 1
    clock.sleep(2)
    port.param_fetch_all()
    assert port.write.call_count == 2
