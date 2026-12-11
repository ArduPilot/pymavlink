#!/usr/bin/env python3
'''
parse a MAVLink protocol XML file and generate annotated C++26 message structs

The output holds data only: enums and message structs with annotations that
carry the wire layout. Encoding, decoding and the entry table are generic code
in CPP26/include_v2.0/mav, which reads the annotations by reflection.

Released under GNU GPL version 3 or later
'''
import os

from . import mavparse
from .mavgen_cpp11 import MACROS, enum_remove_prefix

CXX_TYPE = {
    'char': 'char',
    'float': 'float',
    'double': 'double',
    'int8_t': 'std::int8_t',
    'uint8_t': 'std::uint8_t',
    'int16_t': 'std::int16_t',
    'uint16_t': 'std::uint16_t',
    'int32_t': 'std::int32_t',
    'uint32_t': 'std::uint32_t',
    'int64_t': 'std::int64_t',
    'uint64_t': 'std::uint64_t',
}

UNSIGNED_BY_SIZE = {1: 'uint8_t', 2: 'uint16_t', 4: 'uint32_t', 8: 'uint64_t'}

FIXED_HEADERS = ['address.hpp', 'annotations.hpp', 'check.hpp', 'codec.hpp', 'crc.hpp', 'entry.hpp', 'features.hpp', 'frame.hpp',
                 'parser.hpp', 'reflect.hpp', 'router.hpp', 'sha256.hpp', 'signing.hpp', 'types.hpp']


def one_line(text):
    '''a description as a single comment line'''
    return ' '.join((text or '').split())


def enum_underlying_types(xml_list):
    '''choose the underlying type of every enum.

    An enum gets the type of the fields that use it, if they all agree. A
    field then holds the enum itself and has the right size on the wire.
    If the fields disagree, or none uses the enum, it gets the smallest
    unsigned type that holds its values, and fields of another type stay
    plain integers.'''
    used_as = {}
    for xml in xml_list:
        for m in xml.message:
            for f in m.fields:
                if f.enum and f.type in UNSIGNED_BY_SIZE.values():
                    used_as.setdefault(f.enum, set()).add(f.type)
    result = {}
    for xml in xml_list:
        for e in xml.enum:
            types = used_as.get(e.name, set())
            if len(types) == 1:
                result[e.name] = next(iter(types))
                continue
            highest = max([entry.value for entry in e.entry if not entry.end_marker] or [0])
            size = next(s for s in (1, 2, 4, 8) if highest < (1 << (8 * s)))
            result[e.name] = UNSIGNED_BY_SIZE[size]
    return result


def field_type(f, enum_types):
    '''the C++ type of a field in the generated struct'''
    if f.is_target_system:
        return 'mav::SystemId'
    if f.is_target_component:
        return 'mav::ComponentId'
    if f.array_length:
        if f.type == 'char':
            return 'mav::chars<%u>' % f.array_length
        return 'std::array<%s, %u>' % (CXX_TYPE[f.type], f.array_length)
    if f.enum and enum_types.get(f.enum) == f.type:
        return f.enum
    return CXX_TYPE[f.type]


def field_annotations(m, f, index):
    '''the annotation list of a field'''
    notes = ['=mav::wire{%u}' % f.wire_offset]
    if m.extensions_start is not None and index >= m.extensions_start:
        notes.append('=mav::extension')
    if f.is_target_system:
        notes.append('=mav::target_system')
    if f.is_target_component:
        notes.append('=mav::target_component')
    return '[[%s]]' % ', '.join(notes)


def included_dialects(xml, by_name):
    '''all dialects `xml` includes, directly or not, nearest first'''
    result = []
    queue = [os.path.basename(i)[:-4] for i in xml.include]
    while queue:
        name = queue.pop(0)
        if name in result or name not in by_name:
            continue
        result.append(name)
        queue.extend(os.path.basename(i)[:-4] for i in by_name[name].include)
    return result


def generate_dialect(directory, xml, by_name, enum_types):
    '''write <directory>/<dialect>.hpp'''
    includes = included_dialects(xml, by_name)
    direct = [os.path.basename(i)[:-4] for i in xml.include]
    out = []
    w = out.append

    w('// MAVLink dialect %s. Generated from %s.xml, do not edit.' % (xml.basename, xml.basename))
    w('#pragma once')
    w('')
    w('#include <array>')
    w('#include <cstdint>')
    w('#include <span>')
    w('')
    w('#include "mav/annotations.hpp"')
    w('#include "mav/entry.hpp"')
    w('#include "mav/types.hpp"')
    w('#include "%s_features.hpp"' % xml.basename)
    for name in direct:
        w('#include "%s.hpp"' % name)
    w('')
    w('namespace mavlink::%s {' % xml.basename)
    w('')

    # Everything an included dialect defines is also reachable through this one,
    # so user code does not depend on which dialect a definition lives in.
    for name in includes:
        inc = by_name[name]
        names = [e.name for e in inc.enum] + [m.name for m in inc.message]
        if names:
            w('// From %s.' % name)
            for n in names:
                w('using mavlink::%s::%s;' % (name, n))
            w('')

    for e in xml.enum:
        if e.description:
            w('// %s' % one_line(e.description))
        w('enum class %s%s : %s {' % ('[[=mav::bitmask]] ' if e.bitmask else '', e.name,
                                      CXX_TYPE[enum_types[e.name]]))
        for entry in e.entry:
            if entry.end_marker:
                continue
            comment = '  // %s' % one_line(entry.description) if entry.description else ''
            w('  %s = %u,%s' % (enum_remove_prefix(e.name, entry.name), entry.value, comment))
        w('};')
        w('')

    for m in xml.message:
        if m.description:
            w('// %s' % one_line(m.description))
        w('struct [[=mav::message{.id = %u, .crc_extra = %u, .min_len = %u, .max_len = %u}]] %s {' % (
            m.id, m.crc_extra, m.wire_min_length, m.wire_length, m.name))
        for index, f in enumerate(m.fields):
            if f.description:
                w('  // %s' % one_line(f.description))
            default = ' = %u' % f.const_value if f.omit_arg else ''
            w('  %s %s %s%s;' % (field_annotations(m, f, index), field_type(f, enum_types), f.name, default))
        w('};')
        w('')

    w('// This dialect and every dialect it includes, for look-ups by name (mav/features.hpp).')
    w('inline constexpr std::array dialects{%s};' % ', '.join(
        '^^mavlink::%s' % n for n in [xml.basename] + includes))
    w('')
    w('// The entries of every message this dialect knows: its own and those of the dialects it')
    w('// includes. Evaluated only where it is called.')
    w('consteval std::span<const mav::Entry> entries() {')
    parts = ['mav::dialect_entries<^^mavlink::%s>' % xml.basename] + ['mavlink::%s::entries()' % n for n in direct]
    w('  return mav::merge_entries({%s});' % ', '.join(parts))
    w('}')
    w('')
    w('}  // namespace mavlink::%s' % xml.basename)

    with open(os.path.join(directory, xml.basename + '.hpp'), mode='w', encoding='utf-8') as f:
        f.write('\n'.join(out) + '\n')


def generate_features(directory, xml):
    '''write <directory>/<dialect>_features.hpp: a macro for each message and each field'''
    out = []
    w = out.append
    w('// What MAVLink dialect %s defines, as macros for #if. Generated from %s.xml, do not edit.' % (
        xml.basename, xml.basename))
    w('//')
    w('//   #if defined(MAVLINK_HAS_<MESSAGE>)')
    w('//   #if defined(MAVLINK_HAS_<MESSAGE>_<field>)')
    w('//')
    w('// Included by %s.hpp. Messages of included dialects are in their own files.' % xml.basename)
    w('#pragma once')
    w('')
    for m in xml.message:
        w('#define MAVLINK_HAS_%s 1' % m.name)
        for f in m.fields:
            w('#define MAVLINK_HAS_%s_%s 1' % (m.name, f.name))
    with open(os.path.join(directory, xml.basename + '_features.hpp'), mode='w', encoding='utf-8') as f:
        f.write('\n'.join(out) + '\n')


def copy_fixed_headers(directory):
    '''copy the library headers next to the generated ones'''
    import filecmp
    import shutil
    srcpath = os.path.join(os.path.dirname(os.path.realpath(__file__)), 'CPP26', 'include_v2.0', 'mav')
    destpath = os.path.join(directory, 'mav')
    mavparse.mkdir_p(destpath)
    for h in FIXED_HEADERS:
        src = os.path.realpath(os.path.join(srcpath, h))
        dest = os.path.realpath(os.path.join(destpath, h))
        if src == dest or (os.path.exists(dest) and filecmp.cmp(src, dest)):
            continue
        shutil.copy(src, dest)


def generate(basename, xml_list):
    '''generate annotated C++26 headers, one per dialect'''
    for xml in xml_list:
        if xml.wire_protocol_version != mavparse.PROTOCOL_2_0:
            raise ValueError("C++26 implementation only supports --wire-protocol=2.0")
    print("Generating C++26 headers in directory %s" % basename)
    mavparse.mkdir_p(basename)
    by_name = {xml.basename: xml for xml in xml_list}
    enum_types = enum_underlying_types(xml_list)
    for xml in xml_list:
        generate_dialect(basename, xml, by_name, enum_types)
        generate_features(basename, xml)
    copy_fixed_headers(basename)
