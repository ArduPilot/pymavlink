"""tools/mavextract.py must not prepend tlog timestamps when extracting .log files to .bin."""
import os
import subprocess
import sys

from pymavlink import DFReader

MAVEXTRACT = os.path.join(os.path.dirname(os.path.dirname(__file__)), "tools", "mavextract.py")

SAMPLE_LOG = "\n".join([
    "FMT, 128, 89, FMT, BBnNZ, Type,Length,Name,Format,Columns",
    "FMT, 129, 13, MODE, QMB, TimeUS,Mode,ModeNum",
    "FMT, 130, 15, TEST, Qf, TimeUS,Val",
    "FMT, 131, 75, MSG, QZ, TimeUS,Message",
    "MSG, 100000, ArduCopter V4.5.0",
    "MODE, 1000000, AUTO, 3",
    "TEST, 1100000, 1.5",
    "",
])

EXPECTED_BIN_SIZE = 4 * 89 + 75 + 13 + 15


def _assert_clean_bin(bin_path):
    assert bin_path.exists()
    assert bin_path.stat().st_size == EXPECTED_BIN_SIZE

    parse = subprocess.run(
        [
            sys.executable,
            "-c",
            (
                "import sys\n"
                "from pymavlink import DFReader\n"
                "b = DFReader.DFReader_binary(sys.argv[1])\n"
                "types = []\n"
                "while True:\n"
                "    m = b.recv_msg()\n"
                "    if m is None:\n"
                "        break\n"
                "    types.append(m.get_type())\n"
                "    if m.get_type() == 'TEST':\n"
                "        assert abs(m.Val - 1.5) < 1e-6, m.Val\n"
                "assert types == ['FMT', 'FMT', 'FMT', 'FMT', 'MSG', 'MODE', 'TEST'], types\n"
            ),
            str(bin_path),
        ],
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert parse.returncode == 0, parse.stderr
    assert "bad header" not in (parse.stdout + parse.stderr)
    assert DFReader.DFReader_binary(str(bin_path)).recv_msg().get_type() == "FMT"


def test_extract_text_log_writes_clean_bin(tmp_path):
    log_path = tmp_path / "sample.log"
    log_path.write_text(SAMPLE_LOG, encoding="ascii")

    res = subprocess.run(
        [sys.executable, MAVEXTRACT, "--mode=AUTO", str(log_path)],
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert res.returncode == 0, res.stderr

    extracted_bin = tmp_path / "AUTO1.bin"
    _assert_clean_bin(extracted_bin)

    # Re-extracting from the produced .bin should also stay clean.
    bin_dir = tmp_path / "from_bin"
    bin_dir.mkdir()
    input_bin = bin_dir / "sample.bin"
    input_bin.write_bytes(extracted_bin.read_bytes())

    res2 = subprocess.run(
        [sys.executable, MAVEXTRACT, "--mode=AUTO", str(input_bin)],
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert res2.returncode == 0, res2.stderr
    _assert_clean_bin(bin_dir / "AUTO1.bin")
