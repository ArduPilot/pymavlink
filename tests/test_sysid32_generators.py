"""Execute generated parsers against extended frames and embedded valid packets.

Optional language tools are detected at runtime. See tests/sysid32/README.md.
"""
import ctypes
import ctypes.util
import hashlib
import os
from pathlib import Path
import shutil
import struct
import subprocess

import pytest

from pymavlink.generator import mavgen
from pymavlink.generator.mavcrc import x25crc

ROOT = Path(__file__).resolve().parents[1]
RESOURCES = Path(__file__).parent / 'sysid32'
XML = Path(__file__).parent / 'snapshottests/resources/common.xml'


def run(args, **kwargs):
    result = subprocess.run([str(a) for a in args], text=True, capture_output=True, **kwargs)
    if result.returncode != 0:
        pytest.fail(result.stdout + result.stderr, pytrace=False)
    return result.stdout


def tool(name):
    path = shutil.which(name)
    if path is None:
        pytest.skip('%s is not installed' % name)
    return path


def generate(directory, language, protocol='2.0', xml=XML):
    assert mavgen.mavgen(mavgen.Opts(output=str(directory), language=language,
                                  wire_protocol=protocol, validate=False), [str(xml)])
    return directory


def frame(flags=0, payload=None, source=42, target=7, msgid=0, extra=50, v1=False, seq=0, compat=0, compid=11):
    if payload is None:
        payload = struct.pack('<IBBBBB', 0, 2, 3, 81, 4, 3)
    if v1:
        header = struct.pack('<BBBBBB', 254, len(payload), seq, source, compid, msgid)
    else:
        header = struct.pack('<BBBBB', 253, len(payload), flags, compat, seq)
        header += struct.pack('<I' if flags & 2 else '<B', source)
        header += bytes([compid]) + msgid.to_bytes(3, 'little')
        if flags & 4:
            header += struct.pack('<I', target)
    packet = header + payload
    crc = x25crc(packet[1:])
    crc.accumulate(bytes([extra]))
    packet += struct.pack('<H', crc.crc)
    if flags & 1:
        packet += struct.pack('<BQ', 3, 1000)[:7]
        packet += hashlib.sha256(bytes([42] * 32) + packet).digest()[:6]
    return packet


def command_frames(signed_values=(0, 1)):
    for source in (42, 0xABCDEF12):
        for target in (0, 7, 255, 256, 0xFFFFFFFF):
            for signed in signed_values:
                flags = (2 if source > 255 else 0) | (4 if target > 255 else 0) | signed
                payload = struct.pack('<7fHBBB', 1, 2, 3, 4, 5, 6, 7, 300, min(target, 255), 250, 1)
                yield frame(flags, payload, source=source, target=target, msgid=76, extra=152)


@pytest.fixture(scope='module')
def streams(tmp_path_factory):
    directory = tmp_path_factory.mktemp('sysid32-streams')
    legacy = frame()
    legacy1 = frame(v1=True)
    # A rejected payload contains CRC-valid v1 and v2 packets. Neither may leak
    # out of a parser as a received message, even with fragmented input.
    for flags in [2, 3, 4, 5, 6, 7, *range(128, 136)]:
        for length in [0, 80, 255]:
            payload = (legacy + legacy1).ljust(length, b'\xfd')[:length]
            unsupported = frame(flags, payload, source=0xFEDCBA98 if flags & 2 else 42,
                                target=0xABCDEF12, msgid=76, extra=152)
            name = '%d-%d' % (flags, length)
            (directory / (name + '.frame')).write_bytes(unsupported)
            (directory / (name + '.v2')).write_bytes(unsupported + legacy)
            (directory / (name + '.v1')).write_bytes(unsupported + legacy1)
    (directory / 'legacy').write_bytes(legacy)
    return directory


def test_c_field_target(tmp_path):
    headers = generate(tmp_path / 'c', 'C')
    exe = tmp_path / 'check'
    run([tool('gcc'), '-std=c99', '-Wall', '-Werror', '-Wno-address-of-packed-member',
         '-I' + str(headers), RESOURCES / 'target.c', '-o', exe])
    actual = run([exe]).splitlines()
    expected = []
    for source in [42, 0xABCDEF12]:
        for target in [0, 7, 255, 256, 0xFFFFFFFF]:
            for signed in [0, 1]:
                flags = (4 if target > 255 else 0) | (2 if source > 255 else 0) | signed
                payload = struct.pack('<7fHBBB', 1, 2, 3, 4, 5, 6, 7, 300, target if target <= 255 else 255, 250, 1)
                expected.append(frame(flags, payload, source=source, target=target, msgid=76, extra=152).hex())
    assert actual == expected


@pytest.mark.parametrize('separate_helpers', [False, True])
@pytest.mark.parametrize('aligned_fields', [False, True])
def test_c_generic_target_getter(tmp_path, separate_helpers, aligned_fields):
    headers = generate(tmp_path / 'c', 'C')
    exe = tmp_path / 'get-target'
    flags = ['-DMAVLINK_ALIGNED_FIELDS=%d' % aligned_fields,
             '-fsanitize=undefined', '-fno-sanitize-recover=all']
    sources = [RESOURCES / 'get-target.c']
    if separate_helpers:
        flags.append('-DMAVLINK_SEPARATE_HELPERS')
        implementation = tmp_path / 'helpers.c'
        implementation.write_text('#include "common/mavlink.h"\n#include "mavlink_helpers.h"\n')
        sources.append(implementation)
    run([tool('gcc'), '-std=c99', '-Wall', '-Werror', '-Wno-address-of-packed-member',
         *flags, '-I' + str(headers), *sources, '-lm', '-o', exe])
    run([exe])


@pytest.mark.parametrize('protocol', ['1.0', '2.0'])
def test_c_no_per_message_target_system_getters(tmp_path, protocol):
    headers = generate(tmp_path / 'c', 'C', protocol=protocol)
    for header in (headers / 'common').glob('mavlink_msg_*.h'):
        assert '_get_target_system(' not in header.read_text()
    # MANUAL_CONTROL names its system target "target", so name matching alone
    # would leave this unsafe getter behind. Both removed APIs must fail to compile.
    for getter in ['mavlink_msg_command_int_get_target_system',
                   'mavlink_msg_manual_control_get_target']:
        source = tmp_path / 'removed-getter.c'
        source.write_text('#include "common/mavlink.h"\n'
                          'uint32_t get(const mavlink_message_t *msg) { return %s(msg); }\n' % getter)
        result = subprocess.run([tool('gcc'), '-std=c99', '-Werror=implicit-function-declaration',
                                 '-Wno-address-of-packed-member', '-I' + str(headers),
                                 '-fsyntax-only', str(source)], text=True, capture_output=True)
        assert result.returncode != 0
        assert getter in result.stderr
        # Apple Clang reports "call to undeclared function" with the same warning option.
        assert 'implicit-function-declaration' in result.stderr or 'implicit declaration' in result.stderr


def test_java_rejects_unknown_flags_and_unverified_signatures(tmp_path, streams):
    java = generate(tmp_path / 'java', 'Java')
    sources = list(java.rglob('*.java'))
    run([tool('javac'), '-d', tmp_path / 'classes', *sources, RESOURCES / 'Reject.java'])
    # Only the fixture's extension may change; a parent directory can contain .v2.
    java_streams = tmp_path / 'parent.v2' / 'frames'
    shutil.copytree(streams, java_streams)
    run([tool('java'), '-cp', tmp_path / 'classes', 'Reject', java_streams])


def test_java_stats_bounded(tmp_path):
    java = generate(tmp_path / 'java', 'Java')
    run([tool('javac'), '-d', tmp_path / 'classes', *java.rglob('*.java'), RESOURCES / 'Stats.java'])
    run([tool('java'), '-Xmx32m', '-cp', tmp_path / 'classes', 'Stats'])


def test_java_field_target(tmp_path):
    java = generate(tmp_path / 'java', 'Java')
    run([tool('javac'), '-d', tmp_path / 'classes', *java.rglob('*.java'), RESOURCES / 'Target.java'])
    expected = []
    for source in (42, 0xABCDEF12):
        for target in (0, 7, 255, 256, 0xFFFFFFFF):
            for signed in (0, 1):
                flags = (2 if source > 255 else 0) | (4 if target > 255 else 0) | signed
                payload = struct.pack('<7fHBBB', 1, 2, 3, 4, 5, 6, 7, 300, min(target, 255), 250, 1)
                expected.append(frame(flags, payload, source=source, target=target, msgid=76, extra=152).hex())
    assert run([tool('java'), '-cp', tmp_path / 'classes', 'Target']).splitlines() == expected


@pytest.mark.parametrize('dialect', ['common', 'minimal'])
def test_cs_rejects_unknown_flags(tmp_path, streams, dialect):
    cs = generate(tmp_path / 'cs', 'CS', xml=XML.with_name(dialect + '.xml'))
    exe = tmp_path / 'reject.exe'
    run([tool('mcs'), '-unsafe', '-out:' + str(exe), *cs.glob('*.cs'), RESOURCES / 'Reject.cs'])
    run([tool('mono'), exe, streams])


@pytest.mark.parametrize('protocol', ['1.0', '2.0'])
def test_cs_field_target(tmp_path, protocol):
    cs = generate(tmp_path / 'cs', 'CS', protocol)
    exe = tmp_path / 'target.exe'
    run([tool('mcs'), '-unsafe', '-out:' + str(exe), *cs.glob('*.cs'), RESOURCES / 'Target.cs'])
    actual = [bytes.fromhex(line) for line in run([tool('mono'), exe]).splitlines()]
    expected = list(command_frames())
    assert len(actual) == len(expected)
    for packet, reference in zip(actual, expected):
        if packet[2] & 1:
            # C# signing supplies its own wall-clock timestamp and link ID.
            assert packet[:-13] == reference[:-13]
            assert packet[-6:] == hashlib.sha256(bytes([42] * 32) + packet[:-6]).digest()[:6]
        else:
            assert packet == reference


def node_environment():
    env = os.environ.copy()
    modules = ROOT / 'generator/javascript/node_modules'
    missing = [name for name in ('jspack', 'long', 'underscore')
               if not (modules / name / 'package.json').is_file()]
    if missing:
        pytest.skip('Missing JavaScript dependencies: %s (npm install in generator/javascript)' % ', '.join(missing))
    env['NODE_PATH'] = str(modules) + os.pathsep + env.get('NODE_PATH', '')
    return env


@pytest.mark.parametrize('missing', ['jspack', 'long', 'underscore'])
def test_node_environment_missing_dependencies(tmp_path, monkeypatch, missing):
    # A clean checkout has vendored jspack/long symlinks, but no underscore.
    modules = tmp_path / 'generator/javascript/node_modules'
    modules.mkdir(parents=True)
    for name in ('jspack', 'long', 'underscore'):
        if name != missing:
            (modules / name).symlink_to(ROOT / 'generator/javascript/node_modules' / name)
    monkeypatch.setitem(node_environment.__globals__, 'ROOT', tmp_path)
    with pytest.raises(pytest.skip.Exception, match='Missing JavaScript dependencies: .*' + missing):
        node_environment()


@pytest.mark.parametrize('language', ['JavaScript', 'JavaScript_Stable'])
def test_stable_javascript_rejects_unknown_flags_and_unverified_signatures(tmp_path, streams, language):
    generated = generate(tmp_path / 'mavlink.js', language)
    run([tool('node'), RESOURCES / 'reject-stable.js', generated, streams], env=node_environment())


@pytest.mark.parametrize('language', ['JavaScript', 'JavaScript_Stable'])
def test_stable_field_target(tmp_path, language):
    generated = generate(tmp_path / 'mavlink.js', language)
    actual = run([tool('node'), RESOURCES / 'target-stable.js', generated], env=node_environment()).splitlines()
    expected = []
    for source in (42, 0xABCDEF12):
        for target in (0, 7, 255, 256, 0xFFFFFFFF):
            for signed in (0, 1):
                flags = (2 if source > 255 else 0) | (4 if target > 255 else 0) | signed
                payload = struct.pack('<7fHBBB', 1, 2, 3, 4, 5, 6, 7, 300, min(target, 255), 250, 1)
                expected.append(frame(flags, payload, source=source, target=target, msgid=76, extra=152).hex())
    assert actual == expected


def test_nextgen_rejects_unknown_incompat_flags(tmp_path, streams):
    generated = generate(tmp_path / 'mavlink.js', 'JavaScript_NextGen')
    run([tool('node'), RESOURCES / 'reject-nextgen.js', generated, streams], env=node_environment())


@pytest.mark.parametrize('protocol,mask', [('1.0', 0), ('2.0', 7)])
def test_nextgen_protocol_mask(tmp_path, protocol, mask):
    generated = generate(tmp_path / 'mavlink.js', 'JavaScript_NextGen', protocol)
    version = '10' if protocol == '1.0' else '20'
    script = ("const m = require(process.argv[1]).mavlink%s; "
              "require('assert').strictEqual(m.MAVLINK_IFLAG_MASK, %u);" % (version, mask))
    run([tool('node'), '-e', script, generated], env=node_environment())


def test_nextgen_field_target(tmp_path):
    generated = generate(tmp_path / 'mavlink.js', 'JavaScript_NextGen')
    actual = run([tool('node'), RESOURCES / 'target.js', generated], env=node_environment()).splitlines()
    expected = []
    for source in [42, 0xABCDEF12]:
        for target in [0, 7, 255, 256, 0xFFFFFFFF]:
            for signed in [0, 1]:
                flags = (4 if target > 255 else 0) | (2 if source > 255 else 0) | signed
                payload = struct.pack('<7fHBBB', 1, 2, 3, 4, 5, 6, 7, 300, target if target <= 255 else 255, 250, 1)
                expected.append(frame(flags, payload, source=source, target=target, msgid=76, extra=152).hex())
    assert actual == expected


def test_cpp_field_target(tmp_path):
    headers = generate(tmp_path / 'cpp', 'C++11')
    exe = tmp_path / 'target'
    run([tool('g++'), '-std=c++11', '-I' + str(headers), RESOURCES / 'target.cpp', '-o', exe])
    expected = []
    for source in (42, 0xABCDEF12):
        for target in (0, 7, 255, 256, 0xFFFFFFFF):
            for signed in (0, 1):
                flags = (2 if source > 255 else 0) | (4 if target > 255 else 0) | signed
                payload = struct.pack('<7fHBBB', 1, 2, 3, 4, 5, 6, 7, 300, min(target, 255), 250, 1)
                expected.append(frame(flags, payload, source=source, target=target, msgid=76, extra=152).hex())
    assert run([exe]).splitlines() == expected


def lua_run(script):
    """Use the shared library where only a Lua 5.1 executable is installed."""
    path = ctypes.util.find_library('lua5.4') or ctypes.util.find_library('lua5.3')
    if not path:
        pytest.skip('Lua 5.3 or newer is required')
    lua = ctypes.CDLL(path)
    lua.luaL_newstate.restype = ctypes.c_void_p
    lua.luaL_openlibs.argtypes = [ctypes.c_void_p]
    lua.luaL_loadstring.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
    lua.lua_pcallk.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_ssize_t, ctypes.c_void_p]
    lua.lua_tolstring.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p]
    lua.lua_tolstring.restype = ctypes.c_char_p
    lua.lua_close.argtypes = [ctypes.c_void_p]
    state = lua.luaL_newstate()
    try:
        lua.luaL_openlibs(state)
        result = lua.luaL_loadstring(state, script.encode())
        if result == 0:
            result = lua.lua_pcallk(state, 0, 0, 0, 0, None)
        assert result == 0, lua.lua_tolstring(state, -1, None)
    finally:
        lua.lua_close(state)


def test_lua_layout_and_flags(tmp_path):
    modules = generate(tmp_path / 'modules', 'Lua')
    for flags in range(8):
        source = 0xABCDEF12 if flags & 2 else 42
        target = 0xFEDCBA98 if flags & 2 else 7
        wire = frame(flags, source=source, target=target)
        header_len = 10 + (3 if flags & 2 else 0) + (4 if flags & 4 else 0)
        crc = wire[header_len + 9:header_len + 11]
        for storage in [16, 256, 264]:
            data = crc + struct.pack('<BBBBBIB', 253, 9, flags, 0, 0, source, 11) + bytes(3)
            data += wire[header_len:header_len + 9].ljust(storage, b'\0') + bytes(15) + struct.pack('<I', target)
            (tmp_path / ('%d-%d.bin' % (flags, storage))).write_bytes(data)
    lua_run("package.path = %r .. '/?.lua;' .. package.path\nROOT = %r\n" % (str(modules), str(tmp_path)) + (RESOURCES / 'layout.lua').read_text())


def wlua_capture(tmp_path, packets, *options):
    lua = generate(tmp_path / 'mavlink.lua', 'WLua')
    # PCAP DLT_USER0 is registered by the generated dissector.
    pcap = struct.pack('<IHHIIII', 0xa1b2c3d4, 2, 4, 0, 0, 65535, 147)
    for data in packets:
        pcap += struct.pack('<IIII', 0, 0, len(data), len(data)) + data
    capture = tmp_path / 'frames.pcap'
    capture.write_bytes(pcap)
    return run([tool('tshark'), '-n', '-r', capture, '-X', 'lua_script:' + str(lua), *options])


def test_wlua_rejects_unknown_flags(tmp_path):
    legacy = frame()
    legacy1 = frame(v1=True)
    packets = []
    for flags in range(128, 136):
        for length in (0, 80, 255):
            payload = (legacy + legacy1).ljust(length, b'\xfd')[:length]
            packets.append(frame(flags, payload, source=0xFEDCBA98 if flags & 2 else 42,
                                 target=0xABCDEF12, msgid=76, extra=152) + legacy)
    output = wlua_capture(tmp_path, packets, '-V')
    assert 'Lua Error' not in output
    assert output.count('[Expert Info (Warning/Undecoded): Unsupported MAVLink incompatibility flags]') == len(packets)
    assert output.count('Message id: HEARTBEAT') == len(packets)


def test_wlua_extended_headers(tmp_path):
    packets = []
    expected = []
    for source in (42, 255, 256, 70000, 0x80000000, 0xFFFFFFFF):
        for target in (0, 7, 255, 256, 100000, 0x80000000, 0xFFFFFFFF):
            for signed in (0, 1):
                flags = (2 if source > 255 else 0) | (4 if target > 255 else 0) | signed
                payload_target = min(target, 255)
                payload = struct.pack('<7fHBBB', 1, 2, 3, 4, 5, 6, 7, 300, payload_target, 250, 1)
                packet = frame(flags, payload, source=source, target=target, msgid=76, extra=152)
                crc = int.from_bytes(packet[-15:-13] if signed else packet[-2:], 'little')
                legacy_crc = int.from_bytes(frame(v1=True)[-2:], 'little')
                packets.append(packet + frame(v1=True))
                expected.append([f'{source},42', '11,11', '76,0', str(target) if target > 255 else '',
                                 str(payload_target), '300', f'0x{crc:04x},0x{legacy_crc:04x}',
                                 '3' if signed else '', packet[-6:].hex() if signed else '', ''])
    fields = ('sysid', 'compid', 'msgid', 'target_system', 'COMMAND_LONG_target_system',
              'COMMAND_LONG_command', 'crc', 'signature_link', 'signature_signature')
    options = ['-T', 'fields', '-E', 'separator=|']
    for field in fields:
        options.extend(['-e', 'mavlink_proto.' + field])
    options.extend(['-e', '_ws.expert.message'])
    output = wlua_capture(tmp_path, packets, *options)
    assert [line.split('|') for line in output.splitlines()] == expected


def test_wlua_empty_payload(tmp_path):
    packets = [frame(flags, payload=b'', source=0xFFFFFFFF if flags & 2 else 255, target=0)
               + frame(v1=True) for flags in range(8)]
    output = wlua_capture(tmp_path, packets, '-T', 'fields', '-E', 'separator=|',
                          '-e', 'mavlink_proto.sysid', '-e', 'mavlink_proto.msgid',
                          '-e', 'mavlink_proto.target_system', '-e', '_ws.expert.message')
    assert output.splitlines() == [
        '%u,42|0,0|%s|' % (0xFFFFFFFF if flags & 2 else 255, '0' if flags & 4 else '')
        for flags in range(8)]


def test_wlua_truncated_frames(tmp_path):
    packets = []
    frames = [frame(v1=True)]
    frames.extend(frame(flags, source=0xFEDCBA98 if flags & 2 else 42, target=0xABCDEF12)
                  for flags in (*range(8), *range(128, 136)))
    for packet in frames:
        packets.extend(packet[:length] for length in range(1, len(packet)))
    output = wlua_capture(tmp_path, packets, '-V')
    assert 'Lua Error' not in output
    assert output.count('[Expert Info (Warning/Malformed): Truncated MAVLink') == len(packets)


def test_wlua_unknown_message_boundary(tmp_path):
    packet = frame(7, payload=b'\xfd' * 8, source=0xFFFFFFFF, target=0x80000000, msgid=0xFFFFFF, extra=0)
    output = wlua_capture(tmp_path, [packet + frame()], '-V')
    assert 'Lua Error' not in output
    assert output.count('[Expert Info (Error/Malformed): Unknown message type]') == 1
    assert output.count('Message id: HEARTBEAT') == 1


@pytest.mark.parametrize('protocol', ['1.0', '2.0'])
def test_ada_rejects_unknown_flags(tmp_path, streams, protocol):
    compiler = tool('gnatmake')
    generated = generate(tmp_path / 'ada', 'Ada', protocol)
    version = 'V1' if protocol == '1.0' else 'V2'
    source = (RESOURCES / 'reject_ada.adb').read_text().replace('@VERSION@', version)
    source = source.replace('@MESSAGE_ID@', 'Get_Msg_Id' if version == 'V1' else 'Get_Message_Id')
    source = source.replace('@SYSTEM_ID@', 'Get_Target_System_Id' if version == 'V1' else 'Get_Message_System_Id')
    (generated / 'reject_ada.adb').write_text(source)
    run([compiler, '-gnat2022', '-gnata', '-q', 'reject_ada.adb'], cwd=generated)
    for stream in sorted(streams.glob('*.' + version.lower())):
        if version == 'V2' and int(stream.name.split('-')[0]) < 128:
            continue
        run([generated / 'reject_ada', stream])


def test_ada_field_target(tmp_path):
    generated = generate(tmp_path / 'ada', 'Ada')
    shutil.copyfile(RESOURCES / 'target_ada.adb', generated / 'target_ada.adb')
    run([tool('gnatmake'), '-gnat2022', '-gnata', '-q', 'target_ada.adb'], cwd=generated)
    assert run([generated / 'target_ada']).splitlines() == [p.hex() for p in command_frames()]


def test_typescript_rejects_unknown_flags_and_unverified_signatures(tmp_path, streams):
    modules = Path(os.environ.get('MAVLINK_TYPESCRIPT_NODE_MODULES', RESOURCES / 'node_modules'))
    compiler = modules / 'typescript/bin/tsc'
    if not compiler.exists():
        pytest.skip('npm install in tests/sysid32 to enable TypeScript runtime tests')
    generated = generate(tmp_path / 'typescript', 'TypeScript')
    (generated / 'node_modules').symlink_to(modules, target_is_directory=True)
    run([tool('node'), compiler, '--skipLibCheck', '--target', 'es2017', '--module', 'commonjs',
         '--strict', '--outDir', generated / 'compiled', generated / 'message-registry.ts'], cwd=tmp_path)
    run([tool('node'), RESOURCES / 'reject-typescript.js', generated / 'compiled/message-registry.js', streams])


@pytest.mark.parametrize('target', ['es5', 'es2017', 'es2022'])
def test_typescript_field_target(tmp_path, target):
    modules = Path(os.environ.get('MAVLINK_TYPESCRIPT_NODE_MODULES', RESOURCES / 'node_modules'))
    compiler = modules / 'typescript/bin/tsc'
    if not compiler.exists():
        pytest.skip('npm install in tests/sysid32 to enable TypeScript runtime tests')
    generated = generate(tmp_path / 'typescript', 'TypeScript')
    (generated / 'node_modules').symlink_to(modules, target_is_directory=True)
    if target == 'es5':
        # Exercise the generated project's defaults, including its ES5 target.
        run([tool('node'), compiler, '--project', generated], cwd=tmp_path)
        registry = generated / 'message-registry.js'
    else:
        run([tool('node'), compiler, '--skipLibCheck', '--target', target, '--module', 'commonjs',
             '--strict', '--outDir', generated / 'compiled', generated / 'message-registry.ts'], cwd=tmp_path)
        registry = generated / 'compiled/message-registry.js'
    actual = run([tool('node'), RESOURCES / 'target-typescript.js', registry])
    assert [line for line in actual.splitlines() if line.startswith('fd')] == [p.hex() for p in command_frames()]


def test_swift_discards_unknown_messages_and_unverified_signatures(tmp_path, streams):
    compiler = tool('swiftc')
    generated = tmp_path / 'swift'
    assert mavgen.mavgen(mavgen.Opts(output=str(generated), language='Swift', wire_protocol='1.0', validate=False),
                         [str(XML.with_name('minimal.xml'))])
    (generated / 'main.swift').write_text((RESOURCES / 'reject.swift').read_text())
    exe = tmp_path / 'reject'
    run([compiler, '-module-cache-path', tmp_path / 'swift-cache', *generated.glob('*.swift'), '-o', exe])
    run([exe, streams])


def test_swift_field_target(tmp_path):
    generated = generate(tmp_path / 'swift', 'Swift')
    (generated / 'main.swift').write_text((RESOURCES / 'target.swift').read_text())
    exe = tmp_path / 'target'
    run([tool('swiftc'), '-module-cache-path', tmp_path / 'swift-cache', *generated.glob('*.swift'), '-o', exe])
    assert run([exe]).splitlines() == [p.hex() for p in command_frames()]


def objc_sources(tmp_path):
    generated = generate(tmp_path / 'objc', 'ObjC', xml=XML.with_name('minimal.xml'))
    headers = generate(tmp_path / 'c', 'C', xml=XML.with_name('minimal.xml'))
    # The minimal dialect does not define the MAV_BOOL enum used by this API.
    includes = ['-DMAV_BOOL=BOOL'] + ['-I' + str(p) for p in [generated, headers / 'minimal',
                generated / 'minimal']]
    return generated, includes


def test_objc_header_flags(tmp_path, streams):
    import sys
    if sys.platform != 'darwin':
        pytest.skip('Objective-C runtime test requires Apple Foundation and ARC')
    generated, includes = objc_sources(tmp_path)
    exe = tmp_path / 'reject'
    run([tool('clang'), '-fobjc-arc', '-framework', 'Foundation', '-include', 'Foundation/Foundation.h',
         *includes, *generated.rglob('*.m'), RESOURCES / 'reject.m', '-o', exe])
    run([exe, streams])


def test_objc_compiles_with_gnustep(tmp_path):
    root = os.environ.get('MAVLINK_GNUSTEP_ROOT')
    objc_include = os.environ.get('MAVLINK_OBJC_INCLUDE')
    if not root or not objc_include:
        pytest.skip('Set MAVLINK_GNUSTEP_ROOT and MAVLINK_OBJC_INCLUDE for GNUstep syntax check')
    generated, includes = objc_sources(tmp_path)
    run([tool('clang'), '-fsyntax-only', '-fobjc-runtime=gnustep-2.0', '-fobjc-weak',
         '-DGNUSTEP', '-DGNUSTEP_BASE_LIBRARY=1', '-I' + root, '-I' + objc_include,
         '-include', 'Foundation/Foundation.h', *includes, *generated.rglob('*.m'), RESOURCES / 'reject.m'])


@pytest.mark.parametrize('protocol', ['1.0', '2.0'])
def test_objc_common_target(tmp_path, protocol):
    import sys
    root = os.environ.get('MAVLINK_GNUSTEP_ROOT')
    objc_include = os.environ.get('MAVLINK_OBJC_INCLUDE')
    native = sys.platform == 'darwin'
    if not native and (not root or not objc_include):
        pytest.skip('Apple Foundation or GNUstep headers required')
    generated = generate(tmp_path / 'objc', 'ObjC', protocol)
    headers = generate(tmp_path / 'c', 'C', protocol)
    includes = ['-I' + str(p) for p in [generated, headers / 'common',
                generated / 'common', generated / 'minimal', generated / 'standard']]
    if native:
        flags = ['-fobjc-arc', '-framework', 'Foundation', '-o', tmp_path / 'target']
    else:
        flags = ['-fsyntax-only', '-fobjc-runtime=gnustep-2.0', '-fobjc-weak',
                 '-DGNUSTEP', '-DGNUSTEP_BASE_LIBRARY=1', '-I' + root, '-I' + objc_include]
    run([tool('clang'), *flags, '-include', 'Foundation/Foundation.h',
         *includes, *generated.rglob('*.m'), RESOURCES / 'target.m'])
    if native:
        run([tmp_path / 'target'])


@pytest.fixture
def spin2_harness(tmp_path, streams):
    compiler = tool('flexspin')
    assert mavgen.mavgen(mavgen.Opts(output=str(tmp_path / 'mavlink'), language='Spin2',
                                  wire_protocol='2.0', validate=False), [str(XML.with_name('minimal.xml'))])
    data = bytearray()
    rejected = [stream for stream in sorted(streams.glob('*.v2'))
                if int(stream.name.split('-')[0]) not in (2, 4, 6)]
    data += struct.pack('<H', len(rejected))
    for stream in rejected:
        packet = stream.read_bytes()
        data += struct.pack('<H', len(packet)) + packet
    (tmp_path / 'streams.bin').write_bytes(data)
    (tmp_path / 'reject.spin2').write_text((RESOURCES / 'reject.spin2').read_text())
    binary = tmp_path / 'reject.binary'
    # Disable cached-code calls for simulator compatibility.
    run([compiler, '-2', '--fcache=0', '-O1', '-o', binary, 'reject.spin2'], cwd=tmp_path)
    return binary


def test_spin2_compiles(spin2_harness):
    assert spin2_harness.stat().st_size > 0


def test_spin2_rejects_extensions(spin2_harness):
    simulator = os.environ.get('MAVLINK_SPINSIM')
    if not simulator:
        pytest.skip('Set MAVLINK_SPINSIM to a simulator supporting FlexSpin 7.7 Spin2 structures')
    binary = spin2_harness
    output = run([simulator, '-t', '-b115200', '-q', '-10000000', binary], timeout=30)
    assert output == 'OK'  # simulator instruction limit alone is not success


def test_spin2_target_compiles(tmp_path):
    generate(tmp_path / 'mavlink', 'Spin2')
    shutil.copyfile(RESOURCES / 'target.spin2', tmp_path / 'target.spin2')
    run([tool('flexspin'), '-2', '--fcache=0', '-O1', '-o', tmp_path / 'target.binary',
         'target.spin2'], cwd=tmp_path)

def test_nextgen_signing_replay_state(tmp_path):
    """Invalid signatures must not poison replay state; valid ones advance it."""
    xml = Path(__file__).parent / 'snapshottests/resources/minimal.xml'
    generated = generate(tmp_path / 'mavlink.js', 'JavaScript_NextGen', xml=xml)
    run([tool('node'), RESOURCES / 'signing-state.js', generated], env=node_environment())
