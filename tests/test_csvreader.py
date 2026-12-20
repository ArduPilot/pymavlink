#!/usr/bin/env python3

"""Unit tests for the CSV log reader."""

import os
import tempfile
import unittest

from pymavlink import CSVReader


class CSVReaderTest(unittest.TestCase):
    def read_all(self, contents):
        fd, filename = tempfile.mkstemp(suffix=".csv")
        try:
            with os.fdopen(fd, "w") as f:
                f.write(contents)
            reader = CSVReader.CSVReader(filename)
            messages = []
            while True:
                msg = reader.recv_msg()
                if msg is None:
                    break
                messages.append(msg)
            return messages
        finally:
            os.unlink(filename)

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


if __name__ == "__main__":
    unittest.main()
