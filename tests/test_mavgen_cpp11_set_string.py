"""Compile and run the C++11 set_string / set_string_z unit tests against
generated common.xml headers."""
from pathlib import Path
import shutil
import subprocess

import pytest

from pymavlink.generator import mavgen

ROOT = Path(__file__).resolve().parents[1]
XML = Path(__file__).parent / 'snapshottests/resources/common.xml'
TEST_SRC = ROOT / 'generator/CPP11/test/posix/test_set_string.cpp'


@pytest.fixture(scope='module')
def cpp11_headers(tmp_path_factory):
    directory = tmp_path_factory.mktemp('cpp11-set-string')
    assert mavgen.mavgen(
        mavgen.Opts(output=str(directory), language='C++11',
                    wire_protocol='2.0', validate=False),
        [str(XML)],
    )
    return directory


@pytest.mark.parametrize('opt_flag', ['-O0', '-O2'])
def test_cpp11_set_string(tmp_path, cpp11_headers, opt_flag):
    compiler = shutil.which('g++')
    if compiler is None:
        pytest.skip('g++ is not installed')
    binary = tmp_path / 'test_set_string'
    build = subprocess.run(
        [compiler, '-std=c++11', opt_flag, '-Wall', '-Wextra', '-Werror',
         '-I' + str(cpp11_headers / 'common'), str(TEST_SRC),
         '-o', str(binary)],
        text=True, capture_output=True, timeout=60,
    )
    assert build.returncode == 0, build.stdout + build.stderr
    run = subprocess.run([str(binary)], text=True, capture_output=True,
                         timeout=10)
    assert run.returncode == 0, run.stdout + run.stderr


@pytest.mark.parametrize('elem_type', ['char', 'uint8_t'])
def test_cpp11_set_string_z_rejects_empty_array(
    tmp_path, cpp11_headers, elem_type
):
    compiler = shutil.which('g++')
    if compiler is None:
        pytest.skip('g++ is not installed')
    source = tmp_path / 'zero_len.cpp'
    source.write_text(
        '#include <array>\n'
        '#include <cstdint>\n'
        '#include "common.hpp"\n'
        'int main() {\n'
        '    std::array<%s, 0> empty{};\n'
        '    mavlink::set_string_z(empty, "abc");\n'
        '    return 0;\n'
        '}\n' % elem_type
    )
    build = subprocess.run(
        [compiler, '-std=c++11', '-fsyntax-only',
         '-I' + str(cpp11_headers / 'common'), str(source)],
        text=True, capture_output=True, timeout=60,
    )
    assert build.returncode != 0
    assert 'non-empty array' in build.stderr
