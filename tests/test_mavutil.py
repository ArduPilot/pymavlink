#!/usr/bin/env python3
# AP_FLAKE8_CLEAN

import errno
import os
import socket
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock

from pymavlink import mavutil
from pymavlink.dialects.v10 import ardupilotmega as mavlink1
from pymavlink.dialects.v20 import ardupilotmega as mavlink2


class TestUnixDomainSocket(unittest.TestCase):
    def test_stream_transport(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            socket_path = os.path.join(temporary_directory, "mavlink.sock")
            listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            listener.bind(socket_path)
            listener.listen(1)

            received = []

            def exchange_data():
                connection, _ = listener.accept()
                try:
                    received.append(connection.recv(7))
                    connection.sendall(b"response")
                finally:
                    connection.close()

            server = threading.Thread(target=exchange_data, daemon=True)
            server.start()
            mav = mavutil.mavlink_connection("uds:" + socket_path)
            try:
                mav.write(b"request")
                self.assertTrue(mav.select(1))
                self.assertEqual(mav.recv(8), b"response")
            finally:
                mav.close()
                server.join(1)
                listener.close()

            self.assertFalse(server.is_alive())
            self.assertEqual(received, [b"request"])

    def test_unix_alias(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            socket_path = os.path.join(temporary_directory, "mavlink.sock")
            listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            listener.bind(socket_path)
            listener.listen(1)

            mav = mavutil.mavlink_connection("unix:" + socket_path)
            connection, _ = listener.accept()
            try:
                self.assertIsInstance(mav, mavutil.mavuds)
            finally:
                mav.close()
                connection.close()
                listener.close()

    def test_reconnect(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            socket_path = os.path.join(temporary_directory, "mavlink.sock")
            listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            listener.bind(socket_path)
            listener.listen(1)
            replacement_ready = threading.Event()

            def replace_server():
                connection, _ = listener.accept()
                connection.close()
                listener.close()
                os.unlink(socket_path)

                replacement = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
                replacement.bind(socket_path)
                replacement.listen(1)
                replacement_ready.set()
                connection, _ = replacement.accept()
                try:
                    connection.sendall(b"reconnected")
                finally:
                    connection.close()
                    replacement.close()

            server = threading.Thread(target=replace_server, daemon=True)
            server.start()
            mav = mavutil.mavlink_connection("uds:" + socket_path, autoreconnect=True)
            try:
                self.assertTrue(replacement_ready.wait(1))
                self.assertTrue(mav.select(1))
                self.assertEqual(mav.recv(1), b"")
                self.assertTrue(mav.select(1))
                self.assertEqual(mav.recv(11), b"reconnected")
            finally:
                mav.close()
                server.join(1)
            self.assertFalse(server.is_alive())


class TestMulticast(unittest.TestCase):
    # a port of our own, so as not to talk to a SITL on the usual one
    DEVICE = 'mcast:239.255.145.50:14659:127.0.0.1'

    def test_interface(self):
        a = mavutil.mavlink_connection(self.DEVICE, source_system=1)
        b = mavutil.mavlink_connection(self.DEVICE, source_system=2)
        try:
            # both directions stay on loopback: the sender's address is ours
            self.assertEqual(a.port_out.getsockname()[0], '127.0.0.1')
            if sys.platform.startswith('linux'):
                # and receive only what arrives on loopback (IP_MULTICAST_ALL)
                self.assertEqual(a.port.getsockopt(socket.IPPROTO_IP, 49), 0)
            a.mav.heartbeat_send(0, 0, 0, 0, 0)
            b.mav.heartbeat_send(0, 0, 0, 0, 0)
            got_a = a.recv_match(type='HEARTBEAT', blocking=True, timeout=2)
            got_b = b.recv_match(type='HEARTBEAT', blocking=True, timeout=2)
            # and each one ignores what it sent itself
            self.assertIsNotNone(got_a)
            self.assertEqual(got_a.get_srcSystem(), 2)
            self.assertIsNotNone(got_b)
            self.assertEqual(got_b.get_srcSystem(), 1)
        finally:
            a.close()
            b.close()


class TestTCPInput(unittest.TestCase):
    def test_eof_returns_to_listener_and_accepts_next_client(self):
        mav = mavutil.mavtcpin("127.0.0.1:0")
        address = mav.listen.getsockname()
        first_client = socket.create_connection(address)
        second_client = None
        try:
            # Accept a client that does not send any MAVLink data.  It remains
            # connected until it closes; mavtcpin must not impose a protocol
            # timeout on an otherwise idle stream.
            mav.recv()
            self.assertIsNotNone(mav.port)

            # A zero-length read returns no data without signalling EOF.
            self.assertEqual(mav.recv(0), b"")
            self.assertIsNotNone(mav.port)

            first_client.close()
            first_client = None
            self.assertTrue(mav.select(1))
            self.assertEqual(mav.recv(), b"")
            self.assertIsNone(mav.port)
            self.assertEqual(mav.fd, mav.listen.fileno())

            second_client = socket.create_connection(address)
            self.assertTrue(mav.select(1))
            mav.recv()
            self.assertIsNotNone(mav.port)
        finally:
            if first_client is not None:
                first_client.close()
            if second_client is not None:
                second_client.close()
            mav.close()


    def test_truncated_frame_does_not_contaminate_next_client(self):
        for dialect in (mavlink1, mavlink2):
            encoder = dialect.MAVLink(None, srcSystem=42, srcComponent=1)
            frame = encoder.heartbeat_encode(2, 3, 0, 17, 4).pack(encoder)
            for length in range(1, len(frame)):
                with self.subTest(version=dialect.WIRE_PROTOCOL_VERSION, length=length):
                    with mock.patch.object(mavutil, "mavlink", dialect):
                        mav = mavutil.mavtcpin("127.0.0.1:0")
                    try:
                        with socket.create_connection(mav.listen.getsockname()) as client:
                            client.sendall(frame[:length])
                            self.assertTrue(mav.select(1))
                            deadline = time.monotonic() + 1
                            while mav.mav.buf_len() < length and time.monotonic() < deadline:
                                self.assertIsNone(mav.recv_msg())
                                if mav.mav.buf_len() < length:
                                    mav.select(0.01)
                            self.assertEqual(mav.mav.buf_len(), length)
                        self.assertTrue(mav.select(1))
                        self.assertIsNone(mav.recv_msg())
                        self.assertIsNone(mav.port)
                        with socket.create_connection(mav.listen.getsockname()) as client:
                            client.sendall(frame)
                            self.assertTrue(mav.select(1))
                            msg = mav.recv_match(blocking=True, timeout=1)
                            self.assertIsNotNone(msg)
                            self.assertEqual(msg.get_type(), "HEARTBEAT")
                            self.assertEqual(msg.custom_mode, 17)
                    finally:
                        mav.close()

    def test_protocol_detection_and_configuration_across_reconnects(self):
        with mock.patch.dict(os.environ), \
                mock.patch.object(mavutil, "mavlink", mavlink1), \
                mock.patch.object(mavutil, "current_dialect", "ardupilotmega"):
            mav = mavutil.mavtcpin("127.0.0.1:0", source_system=71, source_component=72)
            callback = mock.Mock()
            send_callback = mock.Mock()
            mav.mav.set_callback(callback, "received", marker=1)
            mav.mav.set_send_callback(send_callback, "sent", marker=2)
            mav.setup_signing(bytes(range(32)), allow_unsigned_callback=lambda *_: True,
                              initial_timestamp=123456, link_id=3)
            signing = mav.mav.signing
            mav.mav.seq = 23
            mav.target_system = 11
            mav.target_component = 12
            try:
                for dialect in (mavlink1, mavlink2, mavlink1, mavlink2):
                    with self.subTest(version=dialect.WIRE_PROTOCOL_VERSION):
                        encoder = dialect.MAVLink(None, srcSystem=42, srcComponent=1)
                        if dialect is mavlink2:
                            frame = encoder.statustext_encode(6, b"replacement", 513, 7).pack(encoder)
                        else:
                            frame = encoder.statustext_encode(6, b"replacement").pack(encoder)
                        with socket.create_connection(mav.listen.getsockname()) as client:
                            client.sendall(frame)
                            self.assertTrue(mav.select(1))
                            msg = mav.recv_match(blocking=True, timeout=1)
                            self.assertIsNotNone(msg)
                            self.assertEqual(msg.get_type(), "STATUSTEXT")
                            self.assertEqual(msg.text, "replacement")
                            if dialect is mavlink2:
                                self.assertEqual(msg.id, 513)
                                self.assertEqual(msg.chunk_seq, 7)
                            parser = mav.mav
                            self.assertIs(mav.mav.signing, signing)
                            self.assertEqual(mav.mav.seq, 23)
                            self.assertEqual((mav.target_system, mav.target_component), (11, 12))
                            self.assertEqual((mav.mav.srcSystem, mav.mav.srcComponent), (71, 72))
                            self.assertEqual(mav.mav.__class__.__module__.rsplit(".", 1)[-1], "ardupilotmega")
                            self.assertIs(mav.mav.callback, callback)
                            self.assertEqual(mav.mav.callback_args, ("received",))
                            self.assertEqual(mav.mav.callback_kwargs, {"marker": 1})
                            self.assertIs(mav.mav.send_callback, send_callback)
                            self.assertEqual(mav.mav.send_callback_args, ("sent",))
                            self.assertEqual(mav.mav.send_callback_kwargs, {"marker": 2})
                        self.assertTrue(mav.select(1))
                        self.assertIsNone(mav.recv_msg())
                        # Dropping a client clears only framing/detection state.
                        self.assertIs(mav.mav, parser)
                self.assertEqual(callback.call_count, 4)
                self.assertEqual(signing.secret_key, bytes(range(32)))
                self.assertTrue(signing.sign_outgoing)
                self.assertEqual(signing.link_id, 3)
                self.assertEqual(signing.timestamp, 123456)
                signed = mav.mav.statustext_encode(6, b"signed").pack(mav.mav)
                verifier = mavlink2.MAVLink(None)
                verifier.signing.secret_key = bytes(range(32))
                self.assertEqual(verifier.parse_char(signed).text, "signed")
                self.assertEqual(verifier.signing.goodsig_count, 1)
            finally:
                mav.close()

    def test_socket_error_paths_clear_partial_frame(self):
        for operation, error in (("recv", errno.ECONNRESET), ("write", errno.EPIPE)):
            with self.subTest(operation=operation):
                mav = mavutil.mavtcpin("127.0.0.1:0")
                try:
                    mav.mav.parse_char(b"\xfd\x09\x00")
                    mav.first_byte = False
                    port = mock.Mock()
                    getattr(port, "send" if operation == "write" else "recv").side_effect = OSError(error, "disconnected")
                    mav.port = port
                    if operation == "write":
                        mav.write(b"data")
                    else:
                        mav.recv()
                    port.close.assert_called_once()
                    self.assertIsNone(mav.port)
                    self.assertEqual(mav.fd, mav.listen.fileno())
                    # Complete old-client packets must remain drainable until
                    # the next accept, where framing is reset.
                    with socket.create_connection(mav.listen.getsockname()):
                        self.assertTrue(mav.select(1))
                        mav.recv()
                        self.assertEqual(mav.mav.buf_len(), 0)
                        self.assertEqual(mav.mav.bytes_needed(), 8)
                        self.assertTrue(mav.first_byte)
                finally:
                    mav.close()


    def test_complete_buffered_frame_is_drained_at_eof(self):
        with mock.patch.object(mavutil, "mavlink", mavlink2):
            mav = mavutil.mavtcpin("127.0.0.1:0")
        try:
            encoder = mavlink2.MAVLink(None)
            with socket.create_connection(mav.listen.getsockname()) as client:
                client.sendall(encoder.heartbeat_encode(2, 3, 0, 0, 4).pack(encoder))
                self.assertEqual(mav.recv_match(blocking=True, timeout=1).get_type(), "HEARTBEAT")
                encoder = mavlink1.MAVLink(None)
                client.sendall(b"x" + encoder.mission_current_encode(17).pack(encoder))
                client.shutdown(socket.SHUT_WR)
                msg = mav.recv_match(blocking=True, timeout=1)
                self.assertIsNotNone(msg)
                self.assertEqual(msg.get_type(), "BAD_DATA")
                msg = mav.recv_match(blocking=True, timeout=1)
                self.assertIsNotNone(msg)
                self.assertEqual(msg.get_type(), "MISSION_CURRENT")
                self.assertEqual(msg.seq, 17)
        finally:
            mav.close()

    def test_replacement_uses_listener_dialect(self):
        with mock.patch.dict(os.environ), \
                mock.patch.object(mavutil, "mavlink", mavlink1), \
                mock.patch.object(mavutil, "current_dialect", "ardupilotmega"):
            mav = mavutil.mavtcpin("127.0.0.1:0")
            try:
                for dialect in (mavlink1, mavlink2):
                    encoder = dialect.MAVLink(None)
                    with socket.create_connection(mav.listen.getsockname()) as client:
                        client.sendall(encoder.ahrs2_encode(0.1, 0.2, 0.3, 4, 5, 6).pack(encoder))
                        msg = mav.recv_match(blocking=True, timeout=1)
                        self.assertIsNotNone(msg)
                        self.assertEqual(msg.get_type(), "AHRS2")
                        self.assertEqual((msg.lat, msg.lng), (5, 6))
                    self.assertTrue(mav.select(1))
                    self.assertIsNone(mav.recv_msg())
                    # Opening another dialect must not change this listener.
                    mavutil.set_dialect("minimal")
            finally:
                mav.close()

    def test_replacement_starts_a_new_receive_sequence(self):
        mav = mavutil.mavtcpin("127.0.0.1:0")
        try:
            for _ in range(3):
                encoder = mavlink2.MAVLink(None, srcSystem=42, srcComponent=1)
                with socket.create_connection(mav.listen.getsockname()) as client:
                    client.sendall(encoder.heartbeat_encode(2, 3, 0, 0, 4).pack(encoder))
                    msg = mav.recv_match(blocking=True, timeout=1)
                    self.assertIsNotNone(msg)
                    self.assertEqual(msg.get_type(), "HEARTBEAT")
                self.assertTrue(mav.select(1))
                self.assertIsNone(mav.recv_msg())
            self.assertEqual(mav.mav_count, 3)
            self.assertEqual(mav.mav_loss, 0)
        finally:
            mav.close()


if __name__ == '__main__':
    unittest.main()
