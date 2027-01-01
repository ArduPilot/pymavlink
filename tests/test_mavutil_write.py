'''writes on serial and TCP links must not fail without a trace'''
import errno
import socket
import sys
import threading
import time
import types
from unittest.mock import Mock

import pytest

from pymavlink import mavutil


class FakeSerialPort:
    '''stands in for serial.Serial, so pyserial is not needed'''
    def __init__(self, *args, **kwargs):
        self.kwargs = kwargs
        self.write = Mock(side_effect=len)
        self.close = Mock()

    def fileno(self):
        raise OSError("no file descriptor")


@pytest.fixture
def serial_module(monkeypatch):
    module = types.ModuleType('serial')
    module.Serial = FakeSerialPort
    module.SerialException = type('SerialException', (OSError,), {})
    module.SerialTimeoutException = type('SerialTimeoutException', (module.SerialException,), {})
    monkeypatch.setitem(sys.modules, 'serial', module)
    return module


@pytest.fixture
def tcp_link():
    server = socket.socket()
    server.bind(('127.0.0.1', 0))
    server.listen(1)
    link = mavutil.mavtcp('127.0.0.1:%d' % server.getsockname()[1])
    peer = server.accept()[0]
    yield link
    link.close()
    peer.close()
    server.close()


def test_serial_complete_write_is_not_an_error(serial_module):
    link = mavutil.mavserial('fake')
    assert link.write(b'abcd') == 4
    assert link.write_errors == 0
    assert link.last_write_error is None


def test_serial_short_write_is_recorded(serial_module):
    link = mavutil.mavserial('fake')
    link.port.write = Mock(return_value=1)
    assert link.write(b'abcd') == 1
    assert link.write_errors == 1
    assert "1 of 4" in str(link.last_write_error)
    assert not link.portdead


def test_serial_failed_write_keeps_the_error(serial_module):
    link = mavutil.mavserial('fake')
    error = serial_module.SerialException("unplugged")
    link.port.write = Mock(side_effect=error)
    assert link.write(b'abcd') == -1
    assert link.write(b'abcd') == -1
    assert link.write_errors == 2
    assert link.last_write_error is error
    assert link.portdead


@pytest.mark.parametrize('options, timeout', [({}, None), ({'write_timeout': 0.5}, 0.5)])
def test_serial_write_timeout_reaches_the_port(serial_module, options, timeout):
    link = mavutil.mavlink_connection('fake', **options)
    assert link.port.kwargs['write_timeout'] == timeout
    assert link.reset()
    assert link.port.kwargs['write_timeout'] == timeout


def test_serial_timed_out_write_leaves_the_port_open(serial_module):
    link = mavutil.mavserial('fake', autoreconnect=True, write_timeout=0.5)
    port = link.port
    port.write = Mock(side_effect=serial_module.SerialTimeoutException("slow"))
    assert link.write(b'abcd') == -1
    assert link.write_errors == 1
    assert not link.portdead
    assert link.port is port


@pytest.mark.parametrize('result, returned', [
    (1, 1),
    (BlockingIOError(errno.EAGAIN, "buffer full"), -1),
])
def test_tcp_incomplete_send_is_recorded(tcp_link, result, returned):
    real = tcp_link.port
    tcp_link.port = Mock()
    tcp_link.port.send.side_effect = [result]
    assert tcp_link.write(b'abcd') == returned
    assert tcp_link.write_errors == 1
    tcp_link.port = real


def test_tcp_complete_send_returns_length(tcp_link):
    assert tcp_link.write(b'abcd') == 4
    assert tcp_link.write_errors == 0


def test_tcp_write_without_a_connection_is_recorded(tcp_link):
    tcp_link.close()
    tcp_link.port = None
    assert tcp_link.write(b'abcd') == -1
    assert tcp_link.last_write_error.errno == errno.ENOTCONN
    tcp_link.port = Mock()


def small_buffers(link_socket, peer):
    link_socket.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4096)
    peer.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4096)
    peer.settimeout(5)


@pytest.fixture
def tcp_pair():
    server = socket.socket()
    server.bind(('127.0.0.1', 0))
    server.listen(1)
    link = mavutil.mavlink_connection('tcp:127.0.0.1:%d' % server.getsockname()[1],
                                      write_timeout=5)
    peer = server.accept()[0]
    small_buffers(link.port, peer)
    yield link, peer
    link.close()
    peer.close()
    server.close()


def test_tcp_write_timeout_sends_the_whole_message(tcp_pair):
    link, peer = tcp_pair
    data = bytes(range(256)) * 256
    received = bytearray()

    def read_all():
        while len(received) < len(data):
            chunk = peer.recv(65536)
            if not chunk:
                return
            received.extend(chunk)

    reader = threading.Thread(target=read_all, daemon=True)
    reader.start()
    assert link.write(data) == len(data)
    reader.join(10)
    assert bytes(received) == data
    assert link.write_errors == 0


def test_tcp_write_timeout_limits_the_wait(tcp_pair):
    link, peer = tcp_pair
    link.write_timeout = 0.2
    size = 16 * 1024 * 1024
    start = time.monotonic()
    assert link.write(b'x' * size) < size
    assert 0.2 <= time.monotonic() - start < 5
    assert link.write_errors == 1


@pytest.mark.skipif(not hasattr(socket, 'AF_UNIX'), reason="needs Unix domain sockets")
@pytest.mark.parametrize('prefix', ['uds:', 'unix:'])
def test_unix_socket_takes_write_timeout(tmp_path, prefix):
    server = socket.socket(socket.AF_UNIX)
    server.bind(str(tmp_path / 's'))
    server.listen(1)
    link = mavutil.mavlink_connection(prefix + str(tmp_path / 's'), write_timeout=0.5)
    assert link.write_timeout == 0.5
    link.close()
    server.close()
