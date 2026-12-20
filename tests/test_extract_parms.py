import subprocess
import sys
from pathlib import Path


def test_extract_parms_preserves_non_decimal_trailing_zeros(tmp_path):
    '''vstring() must only strip trailing zeros after a decimal point, not
    from integers (hex params) or scientific-notation exponents.'''
    defaults = tmp_path / "defaults.parm"
    params = tmp_path / "params.parm"
    defaults.write_text(
        "FOO_HEX_ZERO 0x1\n"
        "FOO_HEX_TEN 0x1\n"
        "FOO_HEX_HUNDRED 0x1\n"
        "FOO_FLT_ZERO 1.0\n"
        "FOO_FLT_HUNDRED 1.0\n"
        "FOO_FLT_FRAC 1.0\n"
        "FOO_SCI_SMALL 1.0\n"
        "FOO_SCI_LARGE 1.0\n"
        "FOO_SCI_MANTISSA 1.0\n",
        encoding="utf-8",
    )
    params.write_text(
        "FOO_HEX_ZERO 0x0\n"
        "FOO_HEX_TEN 0x0A\n"
        "FOO_HEX_HUNDRED 0x64\n"
        "FOO_FLT_ZERO 0.0\n"
        "FOO_FLT_HUNDRED 100.0\n"
        "FOO_FLT_FRAC 1.2500\n"
        "FOO_SCI_SMALL 1e-10\n"
        "FOO_SCI_LARGE 1e+20\n"
        "FOO_SCI_MANTISSA 1.5e-10\n",
        encoding="utf-8",
    )

    tool = Path(__file__).resolve().parents[1] / "tools" / "extract_parms.py"
    result = subprocess.run(
        [sys.executable, str(tool), str(defaults), str(params)],
        check=True,
        capture_output=True,
        text=True,
    )

    extracted = dict(
        line.split()
        for line in result.stdout.splitlines()
        if not line.startswith("Loaded ")
    )
    assert extracted == {
        "FOO_HEX_ZERO": "0",
        "FOO_HEX_TEN": "10",
        "FOO_HEX_HUNDRED": "100",
        "FOO_FLT_ZERO": "0",
        "FOO_FLT_HUNDRED": "100",
        "FOO_FLT_FRAC": "1.25",
        "FOO_SCI_SMALL": "1e-10",
        "FOO_SCI_LARGE": "1e+20",
        "FOO_SCI_MANTISSA": "1.5e-10",
    }
