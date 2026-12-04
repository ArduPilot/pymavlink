#!/usr/bin/env python3
# AP_FLAKE8_CLEAN

import importlib.util
import os
import select
import socket
import tempfile
import threading
import unittest
from unittest import mock

from pymavlink import mavutil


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


class TestConnectionDevicePaths(unittest.TestCase):
    def test_missing_serial_device_paths(self):
        devices = [
            "/dev/serial/by-id/usb-DroneScout_00:11:22:33:44:55-if00",
            "./devices/tty:receiver",
            r"C:\devices\radio",
            "COM3",
            r"\\.\COM10",
        ]
        for device in devices:
            with (
                self.subTest(device=device),
                mock.patch.object(mavutil.os.path, "isfile", return_value=False),
                mock.patch.object(mavutil, "mavserial") as serial,
            ):
                connection = mavutil.mavlink_connection(device, baud=57600, force_connected=True)
                self.assertIs(connection, serial.return_value)
                serial.assert_called_once_with(
                    device, baud=57600, source_system=255, source_component=0,
                    autoreconnect=True, use_native=mavutil.default_native, force_connected=True,
                )

    @unittest.skipUnless(hasattr(os, "openpty"), "requires a POSIX pseudoterminal")
    def test_serial_symlink_containing_colons(self):
        if importlib.util.find_spec("serial") is None:
            self.skipTest("requires the optional pyserial dependency")
        master, slave = os.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        with tempfile.TemporaryDirectory() as temporary_directory:
            device = os.path.join(temporary_directory, "usb-DroneScout_00:11:22:33:44:55-if00")
            os.symlink(os.ttyname(slave), device)
            with mavutil.mavlink_connection(device) as connection:
                self.assertIsInstance(connection, mavutil.mavserial)
                os.write(master, b"request")
                self.assertTrue(connection.select(1))
                self.assertEqual(connection.recv(7), b"request")
                connection.write(b"response")
                self.assertTrue(select.select([master], [], [], 1)[0])
                self.assertEqual(os.read(master, 8), b"response")

    def test_legacy_and_explicit_network_addresses(self):
        for device in ["127.0.0.1:14550", "localhost:14550", "udp:127.0.0.1:14550", "udpout:127.0.0.1:14550"]:
            with self.subTest(device=device), mavutil.mavlink_connection(device, input=False) as connection:
                self.assertIsInstance(connection, mavutil.mavudp)
                self.assertEqual(connection.destination_addr[1], 14550)
        with mock.patch.object(mavutil, "mavtcp") as tcp:
            self.assertIs(mavutil.mavlink_connection("tcp:localhost:5760"), tcp.return_value)
            self.assertEqual(tcp.call_args.args[0], "localhost:5760")

    def test_log_paths_containing_colons(self):
        for device in ["/logs/flight:001.tlog", r"C:\logs\flight.tlog"]:
            with self.subTest(device=device), mock.patch.object(mavutil.os.path, "isfile", return_value=True):
                with mock.patch.object(mavutil, "mavmmaplog") as log:
                    self.assertIs(mavutil.mavlink_connection(device), log.return_value)
                    log.assert_called_once_with(device, progress_callback=None)


if __name__ == '__main__':
    unittest.main()
