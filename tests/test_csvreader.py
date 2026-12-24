#!/usr/bin/env python3

"""Unit tests for the CSV log reader."""

import os
import tempfile
import unittest
from unittest import mock

from pymavlink import CSVReader


class CSVReaderTest(unittest.TestCase):
    def make_reader(self, contents):
        fd, filename = tempfile.mkstemp(suffix=".csv")
        with os.fdopen(fd, "w") as f:
            f.write(contents)
        # CSV_SEPARATOR in the environment would override the
        # reader's separator and break these tests
        with mock.patch.dict(os.environ, {"CSV_SEPARATOR": ";"}):
            reader = CSVReader.CSVReader(filename)
        self.addCleanup(os.unlink, filename)
        self.addCleanup(lambda: reader.f.close())
        return reader

    def read_all(self, contents):
        reader = self.make_reader(contents)
        messages = []
        while True:
            msg = reader.recv_msg()
            if msg is None:
                break
            messages.append(msg)
        return messages

    def test_fields_and_timestamp(self):
        messages = self.read_all("TimeUS;Alt\n1000;10\n2000;20\n")
        self.assertEqual(len(messages), 2)
        self.assertEqual(messages[0].Alt, 10.0)
        self.assertEqual(messages[0]._timestamp, 1000)
        self.assertEqual(messages[1].Alt, 20.0)
        self.assertEqual(messages[1]._timestamp, 2000)

    def test_missing_field_raises_attribute_error(self):
        (msg,) = self.read_all("TimeUS;Alt\n1000;10\n")
        # hasattr()/getattr() with a default must not raise for
        # attributes the message does not have, including the
        # optional ones generic log code probes for.
        self.assertFalse(hasattr(msg, "NoSuchField"))
        self.assertIsNone(getattr(msg, "_timestamp_monotonic", None))
        with self.assertRaises(AttributeError):
            msg.NoSuchField

    def test_blank_lines_are_skipped(self):
        messages = self.read_all("TimeUS;Alt\n1000;10\n\n2000;20\n\n")
        self.assertEqual([msg._timestamp for msg in messages], [1000, 2000])

    def test_short_row_missing_field(self):
        messages = self.read_all("TimeUS;Alt\n1000;10\n2000\n")
        self.assertEqual(messages[1]._timestamp, 2000)
        self.assertFalse(hasattr(messages[1], "Alt"))
        self.assertIsNone(getattr(messages[1], "Alt", None))
        # also an IndexError, so condition evaluation skips the row
        with self.assertRaises(IndexError):
            messages[1].Alt

    def test_recv_match_skips_short_row(self):
        reader = self.make_reader("TimeUS;Alt\n1000\n2000;20\n")
        msg = reader.recv_match(condition="CSV.Alt>5")
        self.assertIsNotNone(msg)
        self.assertEqual(msg.Alt, 20.0)
        self.assertEqual(msg._timestamp, 2000)

    def test_blank_lines_are_not_counted(self):
        reader = self.make_reader("TimeUS;Alt\n1000;10\n\n2000;20\n\n")
        self.assertEqual(reader._count, 2)


if __name__ == "__main__":
    unittest.main()
