#!/usr/bin/env python3
'''
Compares the C++26 library with pymavlink, in both directions, for every message of a dialect.

  1. The C++ side encodes random messages. pymavlink must decode each frame to the same field
     values, and must encode those values to the same bytes.
  2. pymavlink encodes random messages of its own. The C++ side must decode each frame to the
     same field values.
  3. The C++ side writes the messages of step 2 as JSON and as YAML (mav/text.hpp). The JSON
     must hold the values pymavlink sent; the YAML must read back as the same data as the JSON.
     The YAML part needs PyYAML and is skipped without it.

Usage: interop_py.py <interop_py program> <generated Python dialect module> [count per message]

The text form of a message is described in interop_py.cpp.
'''
import importlib.util
import json
import math
import random
import struct
import subprocess
import sys

try:
    import yaml
    YamlLoader = getattr(yaml, 'CSafeLoader', yaml.SafeLoader)
except ImportError:
    yaml = None

# Values a float field can hold that are easy to write wrongly: not a number, infinite, and
# ones written with an exponent.
SPECIAL_FLOATS = [math.nan, math.inf, -math.inf, 1e10, -2.5e-7, 16777216.0, 3.4028234663852886e+38]
SPECIAL_DOUBLES = SPECIAL_FLOATS + [1e300, -4.9e-324, 0.1]

INT_RANGE = {
    'int8_t': (-2**7, 2**7 - 1), 'uint8_t': (0, 2**8 - 1), 'int16_t': (-2**15, 2**15 - 1), 'uint16_t': (0, 2**16 - 1),
    'int32_t': (-2**31, 2**31 - 1), 'uint32_t': (0, 2**32 - 1), 'int64_t': (-2**63, 2**63 - 1), 'uint64_t': (0, 2**64 - 1),
}


def load_dialect(path):
    spec = importlib.util.spec_from_file_location('dialect_under_test', path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def text_of_value(ctype, length, value):
    '''one field in the text form'''
    if ctype == 'char':
        raw = value if isinstance(value, bytes) else value.encode('ascii')
        return 's' + raw.ljust(length, b'\0').hex()
    if length:
        return ','.join(text_of_value(ctype, 0, v) for v in value)
    if ctype == 'float':
        return 'f%08x' % struct.unpack('<I', struct.pack('<f', value))[0]
    if ctype == 'double':
        return 'd%016x' % struct.unpack('<Q', struct.pack('<d', value))[0]
    return '%d' % value


def text_of(cls, values):
    '''a message in the text form; `values` in the order of cls.fieldnames'''
    parts = [cls.msgname]
    for name, ctype, length, value in zip(cls.fieldnames, cls.fieldtypes, array_lengths_by_name(cls), values):
        parts.append('%s=%s' % (name, text_of_value(ctype, length, value)))
    return ' '.join(parts)


def array_lengths_by_name(cls):
    '''array lengths in the order of fieldnames (the class keeps them in wire order)'''
    by_name = dict(zip(cls.ordered_fieldnames, cls.array_lengths))
    return [by_name[name] for name in cls.fieldnames]


def random_scalar(rng, ctype):
    if rng.randrange(4) == 0:
        return 0
    if ctype in ('float', 'double'):
        if rng.randrange(8) == 0:
            return rng.choice(SPECIAL_FLOATS if ctype == 'float' else SPECIAL_DOUBLES)
        return rng.randrange(-100000, 100000) / 8
    low, high = INT_RANGE[ctype]
    return rng.randint(low, high) if rng.randrange(3) else rng.randint(max(low, -50), min(high, 50))


def random_values(rng, cls):
    values = []
    for name, ctype, length in zip(cls.fieldnames, cls.fieldtypes, array_lengths_by_name(cls)):
        if name == cls.target_system_fieldname:
            values.append(rng.choice([0, rng.randint(1, 255), rng.randint(1, 255), rng.randint(256, 2**32 - 1)]))
        elif ctype == 'char':
            values.append(bytes(rng.randint(32, 126) for _ in range(rng.randint(0, length))))
        elif length:
            filled = rng.randint(0, length)
            values.append([random_scalar(rng, ctype) for _ in range(filled)] + [0] * (length - filled))
        else:
            values.append(random_scalar(rng, ctype))
    return values


def as_float32(value):
    return struct.unpack('<f', struct.pack('<f', value))[0]


def json_of_value(ctype, length, value):
    '''what a field must read back as from the JSON written by the C++ side'''
    if ctype == 'char':
        return value.decode('ascii')
    if length:
        return [json_of_value(ctype, 0, v) for v in value]
    if ctype in ('float', 'double'):
        return value if math.isfinite(value) else None
    return value


def round_floats(ctype, value):
    '''a float field is written with the digits a 32-bit float needs; compare it as one'''
    if isinstance(value, list):
        return [round_floats(ctype, v) for v in value]
    if ctype == 'float' and isinstance(value, (int, float)):
        return as_float32(value)
    return value


def without_nan(value):
    '''YAML can write "not a number" and infinity, JSON writes null for them'''
    if isinstance(value, dict):
        return {key: without_nan(v) for key, v in value.items()}
    if isinstance(value, list):
        return [without_nan(v) for v in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def check_text(cls, values, block, fail):
    '''one message in the three text forms, against the values that were sent'''
    parts = block.split('\n', 2)
    if len(parts) != 3:
        return fail(cls.msgname, 'no text for the message')
    numbers_line, names_line, yaml_text = parts
    lengths = array_lengths_by_name(cls)
    expected = {name: round_floats(ctype, json_of_value(ctype, length, value))
                for name, ctype, length, value in zip(cls.fieldnames, cls.fieldtypes, lengths, values)}
    try:
        numbers = json.loads(numbers_line)
        names = json.loads(names_line)
    except ValueError as error:
        return fail(cls.msgname, 'not valid JSON: %s\n  %s' % (error, numbers_line))
    if list(numbers) != [cls.msgname] or list(numbers[cls.msgname]) != list(cls.fieldnames):
        return fail(cls.msgname, 'JSON has other names, or another order, than the message\n  %s' % numbers_line)
    seen = {name: round_floats(ctype, numbers[cls.msgname][name]) for name, ctype in zip(cls.fieldnames, cls.fieldtypes)}
    if seen != expected:
        return fail(cls.msgname, 'JSON holds other values\n  sent: %s\n  JSON: %s' % (expected, numbers_line))
    if list(names) != [cls.msgname] or list(names[cls.msgname]) != list(cls.fieldnames):
        return fail(cls.msgname, 'JSON with names has other fields\n  %s' % names_line)
    for name, value in names[cls.msgname].items():
        # only a field that is one integer can change: to a name, or to a list of the names of bits
        number = numbers[cls.msgname][name]
        if value != number and not (isinstance(number, int) and isinstance(value, (str, list))):
            return fail(cls.msgname, 'field %s differs between the two JSON forms\n  %s\n  %s' % (
                name, numbers_line, names_line))
    if yaml is not None:
        try:
            loaded = yaml.load(yaml_text, Loader=YamlLoader)
        except yaml.YAMLError as error:
            return fail(cls.msgname, 'not valid YAML: %s\n%s' % (error, yaml_text))
        if without_nan(loaded) != [names]:
            return fail(cls.msgname, 'YAML reads as other data than the JSON\n  JSON: %s\n  YAML: %s' % (names, loaded))
    return None


def main():
    tool, dialect_path = sys.argv[1], sys.argv[2]
    count = int(sys.argv[3]) if len(sys.argv) > 3 else 50
    dialect = load_dialect(dialect_path)
    failures = 0

    def fail(what, detail):
        nonlocal failures
        failures += 1
        if failures <= 10:
            print('FAIL %s: %s' % (what, detail))

    # 1. C++ encodes, pymavlink decodes and encodes again.
    emitted = subprocess.run([tool, 'emit', str(count)], check=True, capture_output=True, text=True).stdout.splitlines()
    for line in emitted:
        frame_hex, sequence, system, component, text = line.split(' ', 4)
        frame = bytes.fromhex(frame_hex)
        name = text.split(' ', 1)[0]
        receiver = dialect.MAVLink(None)
        try:
            msg = receiver.parse_char(frame)
        except dialect.MAVError as error:
            fail(name, 'pymavlink refused the frame: %s' % error)
            continue
        if msg is None or msg.get_type() != name:
            fail(name, 'pymavlink did not find the message in %s' % frame_hex)
            continue
        if (msg.get_seq(), msg.get_srcSystem(), msg.get_srcComponent()) != (int(sequence), int(system), int(component)):
            fail(name, 'pymavlink read another header')
        seen = text_of(type(msg), [getattr(msg, field) for field in msg.fieldnames])
        if seen != text:
            fail(name, 'pymavlink decoded other values\n  C++:    %s\n  Python: %s' % (text, seen))
            continue
        sender = dialect.MAVLink(None, srcSystem=int(system), srcComponent=int(component))
        sender.seq = int(sequence)
        again = msg.pack(sender)
        if again != frame:
            fail(name, 'pymavlink encodes the same values differently\n  C++:    %s\n  Python: %s' % (frame_hex, again.hex()))

    # 2. pymavlink encodes, C++ decodes.
    rng = random.Random(20261211)
    sent = []
    for cls in dialect.mavlink_map.values():
        for _ in range(count):
            values = random_values(rng, cls)
            sender = dialect.MAVLink(None, srcSystem=rng.choice([rng.randint(1, 255), rng.randint(256, 2**32 - 1)]),
                                     srcComponent=rng.randint(0, 255))
            sender.seq = rng.randint(0, 255)
            frame = cls(*values).pack(sender)
            sent.append((frame.hex(), '%d %d %d %s' % (sender.seq, sender.srcSystem, sender.srcComponent,
                                                      text_of(cls, values)), cls, values))
    frames = ''.join(frame_hex + '\n' for frame_hex, _, _, _ in sent)
    echoed = subprocess.run([tool, 'echo'], check=True, capture_output=True, text=True, input=frames).stdout.splitlines()
    if len(echoed) != len(sent):
        fail('echo', '%d frames sent, %d lines back' % (len(sent), len(echoed)))
    for (frame_hex, expected, _, _), seen in zip(sent, echoed):
        if seen != expected:
            fail(expected.split(' ')[3], 'C++ decoded other values from %s\n  Python: %s\n  C++:    %s' % (
                frame_hex, expected, seen))

    # 3. The same messages as text. Read as bytes: the output must be valid UTF-8 as it is.
    written = subprocess.run([tool, 'text'], check=True, capture_output=True, input=frames.encode('ascii')).stdout
    blocks = written.decode('utf-8').split('\n\n')[:-1]
    if len(blocks) != len(sent):
        fail('text', '%d frames sent, %d messages back' % (len(sent), len(blocks)))
    for (_, _, cls, values), block in zip(sent, blocks):
        check_text(cls, values, block, fail)

    print('pymavlink: %d message types; %d frames C++ to Python and back, %d frames Python to C++; %d failures' % (
        len(dialect.mavlink_map), len(emitted), len(sent), failures))
    print('text: %d messages as JSON against the values sent, %s; %d failures in all' % (
        len(blocks), 'as YAML against the JSON' if yaml is not None else 'YAML not checked (no PyYAML)', failures))
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
