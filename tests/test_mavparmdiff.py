#!/usr/bin/env python3
"""Unit tests for tools/mavparmdiff.py"""

import importlib.util
import io
import json
import os
import tempfile
import unittest
from contextlib import redirect_stdout


def _load_mavparmdiff():
    repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    path = os.path.join(repo_root, "tools", "mavparmdiff.py")
    spec = importlib.util.spec_from_file_location("mavparmdiff", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class MavParmDiffTest(unittest.TestCase):
    def setUp(self):
        self.mod = _load_mavparmdiff()
        self.tmpdir = tempfile.TemporaryDirectory()
        self.file1 = os.path.join(self.tmpdir.name, "a.parm")
        self.file2 = os.path.join(self.tmpdir.name, "b.parm")

    def tearDown(self):
        self.tmpdir.cleanup()

    def test_json_output_and_exit_code_with_diffs(self):
        with open(self.file1, "w", encoding="utf-8") as f:
            f.write("PARAM_A 1.0\nONLY_ONE 2.0\nSAME 5.0\n")
        with open(self.file2, "w", encoding="utf-8") as f:
            f.write("PARAM_A 3.0\nONLY_TWO 4.0\nSAME 5.0\n")

        buf = io.StringIO()
        with redirect_stdout(buf):
            rc = self.mod.main([self.file1, self.file2, "--json", "--exit-code"])
        self.assertEqual(rc, 1)

        payload = json.loads(buf.getvalue())
        self.assertEqual(payload["file1"], self.file1)
        self.assertEqual(payload["file2"], self.file2)
        by_name = {d["name"]: d for d in payload["differences"]}
        self.assertEqual(by_name["PARAM_A"]["status"], "changed")
        self.assertEqual(by_name["ONLY_ONE"]["status"], "only_in_file1")
        self.assertEqual(by_name["ONLY_TWO"]["status"], "only_in_file2")
        self.assertNotIn("SAME", by_name)

    def test_exit_code_zero_when_equal_and_hide_only(self):
        with open(self.file1, "w", encoding="utf-8") as f:
            f.write("SAME 5.0\nONLY_ONE 2.0\n")
        with open(self.file2, "w", encoding="utf-8") as f:
            f.write("SAME 5.0\n")

        buf = io.StringIO()
        with redirect_stdout(buf):
            rc = self.mod.main([self.file1, self.file2, "--json", "--hide-only1", "--exit-code"])
        self.assertEqual(rc, 0)
        payload = json.loads(buf.getvalue())
        self.assertEqual(payload["differences"], [])


if __name__ == "__main__":
    unittest.main()
