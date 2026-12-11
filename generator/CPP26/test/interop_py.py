#!/usr/bin/env python3
'''
Compares the C++26 library with pymavlink, in both directions, for every message of a dialect.

  1. The C++ side encodes random messages. pymavlink must decode each frame to the same field
     values, and must encode those values to the same bytes.
  2. pymavlink encodes random messages of its own. The C++ side must decode each frame to the
     same field values.

Usage: interop_py.py <interop_py program> <generated Python dialect module> [count per message]

The text form of a message is described in interop_py.cpp.
'''
import importlib.util
import random
import struct
import subprocess
import sys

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
                                                      text_of(cls, values))))
    echoed = subprocess.run([tool, 'echo'], check=True, capture_output=True, text=True,
                            input=''.join(frame_hex + '\n' for frame_hex, _ in sent)).stdout.splitlines()
    if len(echoed) != len(sent):
        fail('echo', '%d frames sent, %d lines back' % (len(sent), len(echoed)))
    for (frame_hex, expected), seen in zip(sent, echoed):
        if seen != expected:
            fail(expected.split(' ')[3], 'C++ decoded other values from %s\n  Python: %s\n  C++:    %s' % (
                frame_hex, expected, seen))

    print('pymavlink: %d message types; %d frames C++ to Python and back, %d frames Python to C++; %d failures' % (
        len(dialect.mavlink_map), len(emitted), len(sent), failures))
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
