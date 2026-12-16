#!/usr/bin/env python3
# AP_FLAKE8_CLEAN

import errno
import io
import struct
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
from pymavlink.dialects.v10 import common as common1
from pymavlink.dialects.v10 import minimal as minimal1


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


class TestDialectIsolation(unittest.TestCase):
    def test_upgrade_promotes_current_global_dialect_and_preserves_other_link(self):
        for global_module, flag in ((common1, None), (mavlink2, "1")):
            with self.subTest(default=global_module.__name__), \
                    mock.patch.dict(os.environ), \
                    mock.patch.object(mavutil, "mavlink", global_module), \
                    mock.patch.object(mavutil, "current_dialect", global_module.__name__.rsplit(".", 1)[-1]):
                if flag is None:
                    os.environ.pop("MAVLINK20", None)
                else:
                    os.environ["MAVLINK20"] = flag
                with mock.patch.object(mavutil, "mavlink", minimal1):
                    upgrading = mavutil.mavfile(None, "minimal")
                other = mavutil.mavfile(None, "other")
                default_dialect = mavutil.current_dialect
                upgrading.auto_mavlink_version(b"\xfd")
                self.assertEqual(upgrading.mav.__class__.__module__, "pymavlink.dialects.v20.minimal")
                self.assertTrue(mavutil.mavlink20())
                self.assertEqual(mavutil.current_dialect, default_dialect)
                self.assertEqual(mavutil.mavlink.__name__, "pymavlink.dialects.v20." + default_dialect)
                self.assertIs(other.mav.__class__, global_module.MAVLink)
                default = mavutil.mavfile(None, "new default")
                self.assertIs(default.mav.__class__, mavutil.mavlink.MAVLink)

    def test_other_link_gps_home_survives_minimal_upgrade(self):
        with mock.patch.dict(os.environ), \
                mock.patch.object(mavutil, "mavlink", common1), \
                mock.patch.object(mavutil, "current_dialect", "common"):
            os.environ.pop("MAVLINK20", None)
            common = mavutil.mavfile(None, "common")
            with mock.patch.object(mavutil, "mavlink", minimal1):
                minimal = mavutil.mavfile(None, "minimal")
            minimal.auto_mavlink_version(b"\xfd")
            encoder = common1.MAVLink(None, srcSystem=42, srcComponent=1)
            frame = encoder.gps_raw_int_encode(0, 3, 100, 200, 300, 1, 2, 3, 4, 5).pack(encoder)
            msg = common.mav.parse_char(frame)
            common.post_message(msg)
            self.assertEqual(common.sysid_state[42].messages["HOME"].lat, 100)

    def test_buffered_messages_log_and_callback_once_without_reading(self):
        mav = mavutil.mavtcpin("127.0.0.1:0")
        self.addCleanup(mav.close)
        encoder = mavlink1.MAVLink(None)
        frames = [encoder.mission_current_encode(seq).pack(encoder) for seq in (11, 12, 13)]
        self.assertEqual(mav.mav.parse_char(b"x" + b"".join(frames)).get_type(), "BAD_DATA")
        callback = mock.Mock()
        hook = mock.Mock()
        mav.mav.set_callback(callback)
        mav.message_hooks.append(hook)
        mav.logfile = io.BytesIO()
        mav.logfile_raw = io.BytesIO()
        mav.recv = mock.Mock(side_effect=AssertionError("must drain before reading"))
        self.assertEqual([mav.recv_msg().seq for _ in frames], [11, 12, 13])
        self.assertEqual(callback.call_count, 3)
        self.assertEqual(hook.call_count, 3)
        self.assertEqual(mav.mav_count, 3)
        self.assertEqual(mav.logfile_raw.getvalue(), b"")
        self.assertEqual(len(mav.logfile.getvalue()), sum(len(f) + 8 for f in frames))
        mav.recv.assert_not_called()

    def test_buffered_signed_messages_are_verified_once(self):
        with mock.patch.object(mavutil, "mavlink", mavlink2):
            mav = mavutil.mavtcpin("127.0.0.1:0")
        self.addCleanup(mav.close)
        key = bytes(range(32))
        encoder = mavlink2.MAVLink(None)
        encoder.signing.secret_key = key
        encoder.signing.sign_outgoing = True
        encoder.signing.link_id = 3
        encoder.signing.timestamp = 123456
        mav.mav.signing.secret_key = key
        frames = b"".join(encoder.mission_current_encode(seq).pack(encoder) for seq in (11, 12, 13))
        self.assertEqual(mav.mav.parse_char(b"x" + frames).get_type(), "BAD_DATA")
        callback = mock.Mock()
        mav.mav.set_callback(callback)
        mav.recv = mock.Mock(side_effect=AssertionError("must drain signed data first"))
        self.assertEqual([mav.recv_msg().seq for _ in range(3)], [11, 12, 13])
        self.assertEqual(mav.mav.signing.goodsig_count, 3)
        self.assertEqual(mav.mav.signing.reject_count, 0)
        self.assertEqual(callback.call_count, 3)
        self.assertEqual(mav.mav.total_bytes_received, len(frames) + 1)

    def test_timestamped_log_keeps_record_boundaries(self):
        encoder = mavlink1.MAVLink(None)
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "records.tlog")
            with open(path, "wb") as out:
                for seq in (11, 12, 13):
                    out.write(struct.pack(">Q", seq * 1000000))
                    out.write(encoder.mission_current_encode(seq).pack(encoder))
            mav = mavutil.mavlogfile(path)
            try:
                for seq in (11, 12, 13):
                    msg = mav.recv_msg()
                    self.assertEqual(msg.seq, seq)
                    self.assertEqual(msg._timestamp, seq)
                self.assertIsNone(mav.recv_msg())
            finally:
                mav.close()


class TestTCPInput(unittest.TestCase):
    def setUp(self):
        environment = mock.patch.dict(os.environ)
        environment.start()
        self.addCleanup(environment.stop)
        for attribute in ("mavlink", "current_dialect", "mavfile_global"):
            patch = mock.patch.object(mavutil, attribute, getattr(mavutil, attribute))
            patch.start()
            self.addCleanup(patch.stop)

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
            mav.mav.srcSystem = 91
            mav.mav.srcComponent = 92
            mav.mav.robust_parsing = False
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
                            self.assertEqual((mav.mav.srcSystem, mav.mav.srcComponent), (91, 92))
                            self.assertEqual(mav.mav.__class__.__module__.rsplit(".", 1)[-1], "ardupilotmega")
                            self.assertFalse(mav.mav.robust_parsing)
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

    def test_parser_counters_are_cumulative_across_client_protocol_upgrade(self):
        with mock.patch.dict(os.environ), \
                mock.patch.object(mavutil, "mavlink", mavlink1), \
                mock.patch.object(mavutil, "current_dialect", "ardupilotmega"):
            os.environ.pop("MAVLINK20", None)
            mav = mavutil.mavtcpin("127.0.0.1:0")
            self.addCleanup(mav.close)
            received_bytes = sent_bytes = 0
            # The first client contributes a receive error and two packets
            # (BAD_DATA and MISSION_CURRENT) before the replacement upgrades.
            for index, dialect in enumerate((mavlink1, mavlink2, mavlink1, mavlink2), 1):
                with self.subTest(client=index), socket.create_connection(mav.listen.getsockname()) as client:
                    encoder = dialect.MAVLink(None, srcSystem=42, srcComponent=1)
                    frame = encoder.mission_current_encode(index).pack(encoder)
                    wire = (b"x" if index == 1 else b"") + frame
                    client.sendall(wire)
                    received_bytes += len(wire)
                    if index == 1:
                        self.assertEqual(mav.recv_match(blocking=True, timeout=1).get_type(), "BAD_DATA")
                    message = mav.recv_match(blocking=True, timeout=1)
                    self.assertIsNotNone(message)
                    self.assertEqual((message.get_type(), message.seq), ("MISSION_CURRENT", index))
                    self.assertEqual(mav.mav.total_bytes_received, received_bytes)
                    self.assertEqual(mav.mav.total_packets_received, index + 1)
                    self.assertEqual(mav.mav.total_receive_errors, 1)
                    mav.mav.mission_current_send(index)
                    packet = bytearray()
                    deadline = time.monotonic() + 1
                    client.settimeout(1)
                    verifier = mavlink2.MAVLink(None)
                    response = None
                    while response is None and time.monotonic() < deadline:
                        chunk = client.recv(1024)
                        self.assertTrue(chunk)
                        packet.extend(chunk)
                        response = verifier.parse_char(chunk)
                    self.assertIsNotNone(response)
                    self.assertEqual(response.seq, index)
                    sent_bytes += len(packet)
                    self.assertEqual(mav.mav.total_bytes_sent, sent_bytes)
                    self.assertEqual(mav.mav.total_packets_sent, index)
                self.assertTrue(mav.select(1))
                self.assertIsNone(mav.recv_msg())
                self.assertIsNone(mav.port)

    def test_junk_prefix_does_not_detect_v1_statustext_id_as_v2(self):
        for read_limit in (1, 8, 32):
            with self.subTest(read_limit=read_limit), mock.patch.dict(os.environ), \
                    mock.patch.object(mavutil, "mavlink", mavlink1), \
                    mock.patch.object(mavutil, "current_dialect", "ardupilotmega"):
                os.environ.pop("MAVLINK20", None)
                mav = mavutil.mavtcpin("127.0.0.1:0")
                original_recv = mav.recv
                mav.recv = lambda n=None: original_recv(min(n, read_limit) if n is not None else read_limit)
                try:
                    for index, dialect in enumerate((mavlink1, mavlink1, mavlink2, mavlink1)):
                        encoder = dialect.MAVLink(None, srcSystem=42, srcComponent=1)
                        message = (encoder.statustext_encode(6, b"replacement", 513, 7) if dialect is mavlink2 else
                                   encoder.statustext_encode(6, b"replacement"))
                        with socket.create_connection(mav.listen.getsockname()) as client:
                            client.sendall((b"xxx" if index else b"") + message.pack(encoder))
                            received = mav.recv_match(type="STATUSTEXT", blocking=True, timeout=1)
                            self.assertIsNotNone(received)
                            self.assertEqual(received.text, "replacement")
                            if dialect is mavlink2:
                                self.assertEqual((received.id, received.chunk_seq), (513, 7))
                            self.assertEqual(mav.WIRE_PROTOCOL_VERSION, "1.0" if index < 2 else "2.0")
                        self.assertTrue(mav.select(1))
                        self.assertIsNone(mav.recv_msg())
                        self.assertIsNone(mav.port)
                finally:
                    mav.close()

    def test_protocol_detection_does_not_scan_pending_frame_payload(self):
        for dialect, header_len in ((mavlink1, 6), (mavlink2, 10)):
            with self.subTest(wire=dialect.WIRE_PROTOCOL_VERSION), mock.patch.dict(os.environ), \
                    mock.patch.object(mavutil, "mavlink", mavlink1), \
                    mock.patch.object(mavutil, "current_dialect", "ardupilotmega"):
                os.environ.pop("MAVLINK20", None)
                mav = mavutil.mavtcpin("127.0.0.1:0")
                try:
                    with socket.create_connection(mav.listen.getsockname()) as client:
                        self.assertTrue(mav.select(1))
                        self.assertEqual(mav.recv(0), b"")
                        encoder = dialect.MAVLink(None, srcSystem=42, srcComponent=1)
                        frame = encoder.ping_encode(1, 253, 1, 1).pack(encoder)
                        self.assertIsNone(mav.mav.parse_char(frame[:header_len]))
                        self.assertEqual(mav.mav.buf_len(), header_len)
                        self.assertTrue(mav.first_byte)
                        self.assertIn(253, frame[header_len:])
                        self.assertNotIn(frame[header_len], (253, 254))
                        client.sendall(frame[header_len:])
                        message = mav.recv_match(type="PING", blocking=True, timeout=1)
                        self.assertIsNotNone(message)
                        self.assertEqual((message.time_usec, message.seq), (1, 253))
                        self.assertEqual(mav.WIRE_PROTOCOL_VERSION, "1.0")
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

    def test_truncated_burst_then_queued_third_client(self):
        for dialect, prefix in ((mavlink1, 8), (mavlink2, 3)):
            with self.subTest(version=dialect.WIRE_PROTOCOL_VERSION), \
                    mock.patch.object(mavutil, "mavlink", dialect):
                mav = mavutil.mavtcpin("127.0.0.1:0")
                clients = []
                encoder = dialect.MAVLink(None, srcSystem=42, srcComponent=1)
                try:
                    first = socket.create_connection(mav.listen.getsockname())
                    clients.append(first)
                    frame = (encoder.statustext_encode(6, b"x" * 50, 513, 7) if dialect is mavlink2
                             else encoder.statustext_encode(6, b"x" * 50)).pack(encoder)
                    first.sendall(frame[:prefix])
                    deadline = time.monotonic() + 1
                    while mav.mav.buf_len() < prefix and time.monotonic() < deadline:
                        self.assertIsNone(mav.recv_msg())
                        mav.select(0.01)
                    self.assertEqual(mav.mav.buf_len(), prefix)
                    first.close()
                    self.assertTrue(mav.select(1))
                    self.assertIsNone(mav.recv_msg())
                    second = socket.create_connection(mav.listen.getsockname())
                    clients.append(second)
                    second.sendall(b"".join(encoder.heartbeat_encode(2, 3, 0, seq, 4).pack(encoder)
                                            for seq in (11, 12, 13)))
                    second.shutdown(socket.SHUT_WR)
                    msg = mav.recv_match(blocking=True, timeout=1)
                    self.assertEqual(msg.custom_mode, 11)
                    self.assertEqual(mav.mav.buf_len(), 0)
                    third = socket.create_connection(mav.listen.getsockname())
                    clients.append(third)
                    third.sendall(encoder.heartbeat_encode(2, 3, 0, 14, 4).pack(encoder))
                    self.assertEqual([mav.recv_match(blocking=True, timeout=1).custom_mode
                                      for _ in range(3)], [12, 13, 14])
                finally:
                    for client in clients:
                        client.close()
                    mav.close()

    def test_raw_buffer_is_drained_before_queued_replacement(self):
        mav = mavutil.mavtcpin("127.0.0.1:0")
        clients = []
        try:
            first = socket.create_connection(mav.listen.getsockname())
            clients.append(first)
            mav.recv(0)
            encoder = mavlink1.MAVLink(None)
            frames = b"".join(encoder.mission_current_encode(seq).pack(encoder) for seq in (11, 12, 13))
            first.sendall(b"x" + frames)
            data = bytearray()
            deadline = time.monotonic() + 1
            while len(data) < len(frames) + 1 and time.monotonic() < deadline:
                self.assertTrue(mav.select(max(0, deadline - time.monotonic())))
                data.extend(mav.recv(4096))
            self.assertEqual(data, b"x" + frames)
            self.assertEqual(mav.mav.parse_char(data).get_type(), "BAD_DATA")
            self.assertEqual(mav.mav.buf_len(), len(frames))
            first.close()
            second = socket.create_connection(mav.listen.getsockname())
            clients.append(second)
            second.sendall(encoder.mission_current_encode(14).pack(encoder))
            self.assertEqual([mav.recv_match(blocking=True, timeout=1).seq for _ in range(4)], [11, 12, 13, 14])
        finally:
            for client in clients:
                client.close()
            mav.close()

    def test_recv_argument_contract_on_accept(self):
        class Index:
            def __index__(self):
                return 3

        for n, error in ((None, None), (0, None), (1, None), (1024, None), (Index(), None),
                         (512.0, TypeError), (-1, ValueError), (sys.maxsize + 1, OverflowError)):
            with self.subTest(n=n):
                mav = mavutil.mavtcpin("127.0.0.1:0")
                try:
                    with socket.create_connection(mav.listen.getsockname()) as client:
                        client.sendall(b"x" * 32)
                        self.assertTrue(mav.select(1))
                        if error:
                            with self.assertRaises(error):
                                mav.recv(n)
                        else:
                            data = mav.recv(n)
                            if n == 0:
                                self.assertEqual(data, b"")
                            else:
                                deadline = time.monotonic() + 1
                                while not data and time.monotonic() < deadline:
                                    mav.select(max(0, deadline - time.monotonic()))
                                    data = mav.recv(n)
                                self.assertGreater(len(data), 0)
                                self.assertLessEqual(len(data), 8 if n is None else n.__index__())
                            self.assertIsNotNone(mav.port)
                finally:
                    mav.close()

    def test_delayed_old_epipe_does_not_close_replacement(self):
        for reset in (False, True):
            with self.subTest(reset=reset):
                mav = mavutil.mavtcpin("127.0.0.1:0")
                clients = []
                entered = threading.Event()
                resume = threading.Event()
                errors = []
                writer = None
                try:
                    first = socket.create_connection(mav.listen.getsockname())
                    clients.append(first)
                    mav.recv(0)
                    old_port = mav.port
                    wrapped = mock.Mock(wraps=old_port)

                    def delayed_send(_):
                        entered.set()
                        if not resume.wait(2):
                            raise AssertionError("writer not resumed")
                        raise OSError(errno.EPIPE, "old client")

                    wrapped.send.side_effect = delayed_send
                    if reset:
                        wrapped.recv.side_effect = OSError(errno.ECONNRESET, "old client")
                    mav.port = wrapped

                    def write():
                        try:
                            mav.write(b"old")
                        except Exception as error:
                            errors.append(error)

                    writer = threading.Thread(target=write)
                    writer.start()
                    self.assertTrue(entered.wait(1))
                    first.shutdown(socket.SHUT_WR)
                    self.assertTrue(mav.select(1))
                    mav.recv()
                    self.assertIsNone(mav.port)
                    second = socket.create_connection(mav.listen.getsockname())
                    clients.append(second)
                    mav.recv(0)
                    replacement = mav.port
                    self.assertIsNotNone(replacement)
                    resume.set()
                    writer.join(2)
                    self.assertFalse(writer.is_alive())
                    self.assertEqual(errors, [])
                    self.assertIs(mav.port, replacement)
                    self.assertGreaterEqual(replacement.fileno(), 0)
                    encoder = mavlink2.MAVLink(None)
                    second.sendall(encoder.heartbeat_encode(2, 3, 0, 17, 4).pack(encoder))
                    self.assertEqual(mav.recv_match(blocking=True, timeout=1).custom_mode, 17)
                finally:
                    resume.set()
                    if writer:
                        writer.join(2)
                    for client in clients:
                        client.close()
                    mav.close()


if __name__ == '__main__':
    unittest.main()
