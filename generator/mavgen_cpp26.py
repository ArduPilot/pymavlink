#!/usr/bin/env python3
'''
parse a MAVLink protocol XML file and generate annotated C++26 message structs

The output holds data only: enums and message structs with annotations that
carry the wire layout. Encoding, decoding and the entry table are generic code
in CPP26/include_v2.0/mav, which reads the annotations by reflection.

Released under GNU GPL version 3 or later
'''
import os

from . import mavparse, mavtemplate
from .mavgen_cpp11 import enum_remove_prefix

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


DIALECT_START = '''
// MAVLink dialect ${basename}. Generated from ${basename}.xml, do not edit.
#pragma once

#include <array>
#include <cstdint>
#include <span>

#include "mav/annotations.hpp"
#include "mav/entry.hpp"
#include "mav/types.hpp"
#include "${basename}_features.hpp"${{direct_includes:
#include "${name}.hpp"}}

namespace mavlink::${basename} {

'''

# Everything an included dialect defines is also reachable through this one,
# so user code does not depend on which dialect a definition lives in.
DIALECT_USING = '''
// From ${dialect}.
${{names:using mavlink::${dialect}::${name};
}}

'''

DIALECT_ENUM = '''
${comment}enum class ${bitmask}${name} : ${type} {
${{entries:  ${name} = ${value},${comment}
}}
};

'''

DIALECT_MESSAGE = '''
${comment}struct ${annotation} ${name} {
${{fields:${comment}  ${annotations} ${type} ${name}${default};
}}
};

'''

DIALECT_END = '''
// This dialect and every dialect it includes, for look-ups by name (mav/features.hpp).
inline constexpr std::array dialects{${dialect_list}};

// The entries of every message this dialect knows: its own and those of the dialects it
// includes. Evaluated only where it is called.
consteval std::span<const mav::Entry> entries() {
  return mav::merge_entries({${entry_list}});
}

}  // namespace mavlink::${basename}
'''

FEATURES = '''
// What MAVLink dialect ${basename} defines, as macros for #if. Generated from ${basename}.xml, do not edit.
//
//   #if defined(MAVLINK_HAS_<MESSAGE>)
//   #if defined(MAVLINK_HAS_<MESSAGE>_<field>)
//
// Included by ${basename}.hpp. Messages of included dialects are in their own files.
#pragma once

${{messages:#define MAVLINK_HAS_${name} 1
${{fields:#define MAVLINK_HAS_${message}_${name} 1
}}
}}
'''


def comment(description, indent=''):
    '''a description as a comment line of its own, or nothing'''
    text = one_line(description)
    return '%s// %s\n' % (indent, text) if text else ''


def enum_vars(e, enum_types):
    '''template variables of an enum'''
    return {
        'comment': comment(e.description),
        'bitmask': '[[=mav::bitmask]] ' if e.bitmask else '',
        'name': e.name,
        'type': CXX_TYPE[enum_types[e.name]],
        'entries': [{
            'name': enum_remove_prefix(e.name, entry.name),
            'value': entry.value,
            'comment': '  // %s' % one_line(entry.description) if entry.description else '',
        } for entry in e.entry if not entry.end_marker],
    }


def message_vars(m, enum_types):
    '''template variables of a message'''
    return {
        'comment': comment(m.description),
        'annotation': '[[=mav::message{.id = %u, .crc_extra = %u, .min_len = %u, .max_len = %u}]]' % (
            m.id, m.crc_extra, m.wire_min_length, m.wire_length),
        'name': m.name,
        'fields': [{
            'comment': comment(f.description, indent='  '),
            'annotations': field_annotations(m, f, index),
            'type': field_type(f, enum_types),
            'name': f.name,
            'default': ' = %u' % f.const_value if f.omit_arg else '',
        } for index, f in enumerate(m.fields)],
    }


def generate_dialect(directory, xml, by_name, enum_types):
    '''write <directory>/<dialect>.hpp'''
    t = mavtemplate.MAVTemplate()
    includes = included_dialects(xml, by_name)
    direct = [os.path.basename(i)[:-4] for i in xml.include]
    dialect = {
        'basename': xml.basename,
        'direct_includes': [{'name': name} for name in direct],
        'dialect_list': ', '.join('^^mavlink::%s' % n for n in [xml.basename] + includes),
        'entry_list': ', '.join(['mav::dialect_entries<^^mavlink::%s>' % xml.basename] +
                                ['mavlink::%s::entries()' % n for n in direct]),
    }
    with open(os.path.join(directory, xml.basename + '.hpp'), mode='w', encoding='utf-8') as f:
        t.write(f, DIALECT_START, dialect)
        for name in includes:
            inc = by_name[name]
            names = [e.name for e in inc.enum] + [m.name for m in inc.message]
            if names:
                t.write(f, DIALECT_USING, {'dialect': name, 'names': [{'dialect': name, 'name': n} for n in names]})
        for e in xml.enum:
            t.write(f, DIALECT_ENUM, enum_vars(e, enum_types))
        for m in xml.message:
            t.write(f, DIALECT_MESSAGE, message_vars(m, enum_types))
        t.write(f, DIALECT_END, dialect)


def generate_features(directory, xml):
    '''write <directory>/<dialect>_features.hpp: a macro for each message and each field'''
    t = mavtemplate.MAVTemplate()
    features = {
        'basename': xml.basename,
        'messages': [{
            'name': m.name,
            'fields': [{'message': m.name, 'name': f.name} for f in m.fields],
        } for m in xml.message],
    }
    with open(os.path.join(directory, xml.basename + '_features.hpp'), mode='w', encoding='utf-8') as f:
        t.write(f, FEATURES, features)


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
