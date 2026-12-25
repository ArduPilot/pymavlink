#!/usr/bin/env python3
'''
parse a MAVLink protocol XML file and generate annotated C++26 message structs

The output holds data only: enums and message structs with annotations that
carry the wire layout. Encoding, decoding and the entry table are generic code
in CPP26/include_v2.0/mav, which reads the annotations by reflection.

Released under GNU GPL version 3 or later
'''
import os
import re
import textwrap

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
                 'param.hpp', 'parser.hpp', 'raw.hpp', 'reflect.hpp', 'router.hpp', 'sequence.hpp', 'sha256.hpp', 'signing.hpp',
                 'text.hpp', 'types.hpp', 'visit.hpp']


# Generated lines are kept within this width; .clang-format allows 120.
DOC_WIDTH = 100


def doc(paragraphs, indent=''):
    '''a documentation comment of `///` lines, wrapped, or nothing.

    Each paragraph is re-wrapped: the XML breaks and indents descriptions
    for its own layout. A paragraph that starts with '- ' is a list item;
    the list is set off by an empty comment line.'''
    lines = []
    in_list = False
    for paragraph in paragraphs:
        text = ' '.join((paragraph or '').split())
        if not text:
            continue
        is_item = text.startswith('- ')
        if is_item and not in_list and lines:
            lines.append('')
        in_list = is_item
        wrapped = textwrap.wrap(text, DOC_WIDTH - len(indent) - 4, break_long_words=False, break_on_hyphens=False,
                                subsequent_indent='  ' if is_item else '')
        # A backslash at the end of a line would join the next line to the comment.
        lines.extend(line.rstrip('\\') for line in wrapped)
    return ''.join(('%s/// %s' % (indent, line)).rstrip() + '\n' for line in lines)


def status_notes(item):
    '''documentation paragraphs for the deprecated, superseded and work-in-progress marks'''
    notes = []
    for mark, word in ((getattr(item, 'deprecated', None), 'Since'),
                       (getattr(item, 'superseded', None), 'Superseded since')):
        if mark is not None:
            note = '@deprecated %s %s' % (word, mark.since)
            if mark.replaced_by:
                note += ', replaced by %s' % mark.replaced_by
            notes.append(note + '. ' + (mark.explanation or ''))
    if getattr(item, 'wip', False):
        notes.append('Work in progress: this may change or go away.')
    return notes


def cxx_string(text):
    '''text as a C++ string literal'''
    return '"%s"' % text.replace('\\', '\\\\').replace('"', '\\"')


# Of the members of mav::deprecated and mav::superseded, with the final zero.
SINCE_SIZE = 8
REPLACED_BY_SIZE = 64


def cut_to(text, size):
    '''text cut to what fits into an array of `size` chars with its final zero. The array
    holds UTF-8, in which a character may take several chars; none is cut in the middle.'''
    return text.encode('utf-8')[:size - 1].decode('utf-8', errors='ignore')


def entry_name(e, entry):
    '''the name of an entry in the generated enum: without the words it starts with that the
    name of its enum starts with too'''
    words = entry.name.split('_')
    if e.name.split('_')[:len(words)] == words:
        return entry.name   # nothing would be left of it
    return enum_remove_prefix(e.name, entry.name)


def marks(deprecated, superseded, wip, annotations=(), indent=''):
    '''what goes between the keyword (or an entry's name) and what follows, for a message, an
    enum or an entry with these marks: the macros that can make the compiler warn, and one
    list of annotations, which starts with those given. Ends with a space unless empty.'''
    macros = []
    annotations = list(annotations)
    for mark, macro, words, annotation in ((deprecated, 'MAV_DEPRECATED', ('since %s', ', replaced by %s'), 'deprecated'),
                                           (superseded, 'MAV_SUPERSEDED', ('superseded since %s', ' by %s'), 'superseded')):
        if mark is None:
            continue
        since = ' '.join(mark.since.split())
        replaced_by = ' '.join((mark.replaced_by or '').split())
        macros.append('%s(%s)' % (macro, cxx_string(words[0] % since + (words[1] % replaced_by if replaced_by else ''))))
        annotations.append('=mav::%s{%s, %s}' % (annotation, cxx_string(cut_to(since, SINCE_SIZE)),
                                                 cxx_string(cut_to(replaced_by, REPLACED_BY_SIZE))))
    if wip:
        macros.append('MAV_WIP')
        annotations.append('=mav::wip')
    if not annotations:
        return ''
    if macros in ([], ['MAV_WIP']):
        return '%s[[%s]] ' % (''.join(macro + ' ' for macro in macros), ', '.join(annotations))
    # A macro with its text is long: the annotations go on lines of their own.
    return '%s\n%s    [[%s]] ' % (' '.join(macros), indent, (',\n%s      ' % indent).join(annotations))


def enum_marks(e):
    '''the marks of an enum: those every declaration of it has. An enum can be declared in
    several files, and a mark on the whole enum would also fall on the entries of a
    declaration that does not have it.'''
    entries = [entry for entry in e.entry if not entry.end_marker]
    return (e.deprecated if all(entry.enum_deprecated for entry in entries) else None,
            e.superseded if all(entry.enum_superseded for entry in entries) else None,
            e.wip and all(entry.enum_wip for entry in entries))


def entry_marks(e, entry):
    '''the marks of an entry: its own, and those of its declaration of the enum where the
    enum as a whole does not carry them'''
    deprecated, superseded, wip = enum_marks(e)
    return (entry.deprecated or (None if deprecated else entry.enum_deprecated),
            entry.superseded or (None if superseded else entry.enum_superseded),
            entry.wip or (not wip and entry.enum_wip))


def param_notes(entry):
    '''documentation paragraphs for the parameters of a command (an entry of MAV_CMD)'''
    notes = []
    for param in getattr(entry, 'param', []):
        note = '- Param %s' % param.index
        if param.label:
            note += ' (%s)' % param.label
        note += ': %s' % (' '.join((param.description or '').split()) or ('reserved' if param.reserved else 'not used'))
        if not note.endswith('.'):
            note += '.'
        if param.units:
            note += ' Units: %s.' % param.units
        if param.enum:
            note += ' Values: %s.' % param.enum
        notes.append(note)
    return notes


def field_notes(f, enum_types, visible_enums):
    '''documentation paragraph for what the XML says about a field besides its description'''
    notes = []
    if f.units:
        notes.append('Units: %s.' % f.units.strip('[]'))
    if f.invalid:
        notes.append('Invalid: %s.' % f.invalid)
    if f.enum and not field_enum(f, enum_types, visible_enums):
        notes.append('Values: %s.' % f.enum)
    return ' '.join(notes)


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


class EnumPlaces(object):
    '''where the enums of one generator run are defined.

    mavparse merges all declarations of an enum into the first file that has
    one. That file may be a dialect which only adds entries, and the others
    need not include it or each other (ardupilotmega and loweheiser both add
    to MAV_CMD of common). A C++ enum cannot be extended later, so an enum
    declared in several dialects is defined once, with all merged entries, in
    namespace mavlink::shared (shared_enums.hpp), and each dialect that
    declares it names it with a using-declaration.'''

    def __init__(self, xml_list):
        self.own = {xml.basename: [] for xml in xml_list}     # dialect: enums defined in it
        self.shared = []                                      # enums defined in mavlink::shared
        self.declares = {xml.basename: [] for xml in xml_list}  # dialect: names of shared enums it adds to
        for xml in xml_list:
            for e in xml.enum:
                declared_in = []
                for entry in e.entry:
                    name = os.path.basename(entry.origin_file)[:-4]
                    if not entry.end_marker and name in self.own and name not in declared_in:
                        declared_in.append(name)
                if len(declared_in) < 2:
                    self.own[xml.basename].append(e)
                    continue
                self.shared.append(e)
                for name in declared_in:
                    self.declares[name].append(e.name)

    def names(self, dialect):
        '''the names of all enums a dialect defines or adds to'''
        return [e.name for e in self.own[dialect]] + self.declares[dialect]


def field_enum(f, enum_types, visible_enums):
    '''the enum a field is typed as, or None if it is a plain integer'''
    if f.enum and f.enum in visible_enums and enum_types.get(f.enum) == f.type and not f.array_length:
        return f.enum
    return None


def field_type(f, enum_types, visible_enums, messages=frozenset(), dialect=None):
    '''the C++ type of a field in the generated struct.

    `messages` are the names of the messages that namespace msg of `dialect` has: an enum
    with the name of one of them is hidden there and has to be named in full.'''
    # A target is one byte on the wire in every definition there is, and the library reads
    # and writes it as that. Nothing here checks that the XML says uint8_t.
    if f.is_target_system:
        return 'mav::SystemId'
    if f.is_target_component:
        return 'mav::ComponentId'
    if f.array_length:
        if f.type == 'char':
            return 'mav::chars<%u>' % f.array_length
        return 'std::array<%s, %u>' % (CXX_TYPE[f.type], f.array_length)
    enum = field_enum(f, enum_types, visible_enums)
    if enum in messages:
        return 'mavlink::%s::%s' % (dialect, enum)
    return enum or CXX_TYPE[f.type]


# Fields that hold a key, a password or a PIN, by name in any message: SETUP_SIGNING.secret_key,
# AUTH_KEY.key, CHANGE_OPERATOR_CONTROL.passkey, WIFI_CONFIG_AP.password, AIRLINK_AUTH.password,
# CELLULAR_CONFIG.pin, new_pin, puk and new_puk.
# The XML does not mark them, so a new one has to be added here. CPP26/test/generator_checks.py
# fails on an array field with a telling name that is neither here nor in its own list of
# fields looked at and found harmless.
SECRET_FIELDS = ('key', 'passkey', 'password', 'secret_key', 'pin', 'new_pin', 'puk', 'new_puk')


def field_annotations(m, f, index):
    '''the annotation list of a field'''
    notes = ['=mav::wire{%u}' % f.wire_offset]
    if m.extensions_start is not None and index >= m.extensions_start:
        notes.append('=mav::extension')
    if f.is_target_system:
        notes.append('=mav::target_system')
    if f.is_target_component:
        notes.append('=mav::target_component')
    if f.name in SECRET_FIELDS:
        notes.append('=mav::secret')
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
//
// clang-format does not know C++26 annotations yet and would pull them apart:
// clang-format off
#pragma once

#include <array>
#include <cstdint>
#include <span>

#include "mav/annotations.hpp"
#include "mav/entry.hpp"
#include "mav/types.hpp"

#include "${basename}_features.hpp"${{direct_includes:
#include "${name}.hpp"}}${{shared_include:
#include "shared_enums.hpp"}}

// What is marked deprecated here is also named here, as the type of a field for one. That is
// not a use to warn about (see MAV_WARN_DEPRECATED in mav/annotations.hpp).
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"

namespace mavlink::${basename} {

'''

# Everything an included dialect defines is also reachable through this one,
# so user code does not depend on which dialect a definition lives in.
DIALECT_USING = '''
// ${title}
${{names:using mavlink::${dialect}::${name};
}}

'''

SHARED_START = '''
// MAVLink enums that several dialects add entries to, each defined once with all its entries.
// Generated, do not edit. The dialects name them with using-declarations.
//
// clang-format does not know C++26 annotations yet and would pull them apart:
// clang-format off
#pragma once

#include <cstdint>

#include "mav/annotations.hpp"

namespace mavlink::shared {

'''

SHARED_END = '''
}  // namespace mavlink::shared
'''

DIALECT_ENUM = '''
${doc}enum class ${marks}${name} : ${type} {
${{entries:${gap}${doc}  ${name}${marks} = ${value},
}}
};

'''

# The messages are in a namespace of their own, as in the C++11 generator: mavlink::common::msg::HEARTBEAT.
# So a message and an enum may have the same name.
DIALECT_MESSAGES_START = '''
// The messages.
namespace msg {

'''

DIALECT_MESSAGES_END = '''
}  // namespace msg

'''

DIALECT_MESSAGE = '''
${doc}struct ${annotation} ${name} {
${{fields:${gap}${doc}  ${annotations} ${type} ${name}${default};
}}
};

'''

DIALECT_END = '''
// This dialect and every dialect it includes, for look-ups by name (mav/features.hpp).
inline constexpr std::array dialects{
${{dialects:    ^^mavlink::${name},
}}
};

// The entries of every message this dialect knows: its own and those of the dialects it
// includes. Evaluated only where it is called.
consteval std::span<const mav::Entry> entries() {
  return mav::merge_entries({
${{entry_parts:      ${part},
}}
  });
}

}  // namespace mavlink::${basename}

#pragma GCC diagnostic pop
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


def enum_vars(e, enum_types):
    '''template variables of an enum'''
    return {
        'doc': doc([e.description] + status_notes(e)),
        'marks': marks(*enum_marks(e), annotations=['=mav::bitmask'] if e.bitmask else []),
        'name': e.name,
        'type': CXX_TYPE[enum_types[e.name]],
        # An empty line between documented entries, not before the first.
        'entries': [{
            'gap': '\n' if index else '',
            'name': entry_name(e, entry),
            # After the name here, so the space goes in front.
            'marks': (' ' + marks(*entry_marks(e, entry), indent='  ')).rstrip(),
            'value': entry.value,
            'doc': doc([entry.description] + status_notes(entry) + param_notes(entry), indent='  '),
        } for index, entry in enumerate(entry for entry in e.entry if not entry.end_marker)],
    }


def message_vars(m, enum_types, visible_enums, messages, dialect):
    '''template variables of a message'''
    return {
        'doc': doc([m.description] + status_notes(m)),
        'annotation': marks(m.deprecated, m.superseded, m.wip, annotations=[
            '=mav::message{.id = %u, .crc_extra = %u, .min_len = %u, .max_len = %u}' % (
                m.id, m.crc_extra, m.wire_min_length, m.wire_length)]).rstrip(),
        'name': m.name,
        'fields': [{
            'gap': '\n' if index else '',
            'doc': doc([f.description, field_notes(f, enum_types, visible_enums)], indent='  '),
            'annotations': field_annotations(m, f, index),
            'type': field_type(f, enum_types, visible_enums, messages, dialect),
            'name': f.name,
            'default': ' = %u' % f.const_value if f.omit_arg else '',
        } for index, f in enumerate(m.fields)],
    }


def generate_dialect(directory, xml, by_name, enum_types, places):
    '''write <directory>/<dialect>.hpp'''
    t = mavtemplate.MAVTemplate()
    includes = included_dialects(xml, by_name)
    direct = [os.path.basename(i)[:-4] for i in xml.include]
    dialect = {
        'basename': xml.basename,
        'direct_includes': [{'name': name} for name in direct],
        'shared_include': [{}] if places.shared else [],
        'dialects': [{'name': name} for name in [xml.basename] + includes + (['shared'] if places.shared else [])],
        'entry_parts': [{'part': part} for part in ['mav::dialect_entries<^^mavlink::%s>' % xml.basename] +
                        ['mavlink::%s::entries()' % n for n in direct]],
    }
    with open(os.path.join(directory, xml.basename + '.hpp'), mode='w', encoding='utf-8') as f:
        t.write(f, DIALECT_START, dialect)
        # Each name once: a shared enum can come from several included dialects.
        visible_enums = set(places.names(xml.basename))
        for title, origin, names in (
                [('Defined once for all dialects that add to them.', 'shared', places.declares[xml.basename])] +
                [('From %s.' % name, name, places.names(name)) for name in includes]):
            names = [n for n in names if origin == 'shared' or n not in visible_enums]
            visible_enums.update(names)
            if names:
                t.write(f, DIALECT_USING, {'title': title, 'names': [{'dialect': origin, 'name': n} for n in names]})
        for e in places.own[xml.basename]:
            t.write(f, DIALECT_ENUM, enum_vars(e, enum_types))

        t.write(f, DIALECT_MESSAGES_START, dialect)
        messages = {m.name for name in [xml.basename] + includes for m in by_name[name].message}
        for name in includes:
            if by_name[name].message:
                t.write(f, DIALECT_USING, {'title': 'From %s.' % name, 'names': [
                    {'dialect': name + '::msg', 'name': m.name} for m in by_name[name].message]})
        for m in xml.message:
            t.write(f, DIALECT_MESSAGE, message_vars(m, enum_types, visible_enums, messages, xml.basename))
        t.write(f, DIALECT_MESSAGES_END, dialect)
        t.write(f, DIALECT_END, dialect)


def generate_shared_enums(directory, enum_types, places):
    '''write <directory>/shared_enums.hpp'''
    t = mavtemplate.MAVTemplate()
    with open(os.path.join(directory, 'shared_enums.hpp'), mode='w', encoding='utf-8') as f:
        t.write(f, SHARED_START)
        for e in places.shared:
            t.write(f, DIALECT_ENUM, enum_vars(e, enum_types))
        t.write(f, SHARED_END)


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


CXX_KEYWORDS = frozenset('''
    alignas alignof and and_eq asm auto bitand bitor bool break case catch char char8_t char16_t char32_t class compl
    concept const consteval constexpr constinit const_cast continue contract_assert co_await co_return co_yield decltype
    default delete do double dynamic_cast else enum explicit export extern false float for friend goto if inline int
    long mutable namespace new noexcept not not_eq nullptr operator or or_eq private protected public register
    reinterpret_cast requires return short signed sizeof static static_assert static_cast struct switch template this
    thread_local throw true try typedef typeid typename union unsigned using virtual void volatile wchar_t while xor
    xor_eq'''.split())


def check_dialect_names(xml_list):
    '''a dialect becomes the namespace mavlink::<file name>, so the name must be fit for one'''
    for xml in xml_list:
        name = xml.basename
        if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', name) or name in CXX_KEYWORDS:
            raise ValueError("C++26: the dialect file name '%s' cannot be a C++ namespace; rename the file" % name)
        if name == 'shared':
            raise ValueError("C++26: a dialect cannot be called 'shared': mavlink::shared holds the enums that "
                             "several dialects add to")
        if name in ('std', 'mav', 'mavlink'):
            raise ValueError("C++26: a dialect cannot be called '%s': inside the namespace mavlink::%s that name "
                             "would no longer mean the namespace %s the generated code uses; rename the file"
                             % (name, name, name))


def generate(basename, xml_list):
    '''generate annotated C++26 headers, one per dialect'''
    for xml in xml_list:
        if xml.wire_protocol_version != mavparse.PROTOCOL_2_0:
            raise ValueError("C++26 implementation only supports --wire-protocol=2.0")
    check_dialect_names(xml_list)
    print("Generating C++26 headers in directory %s" % basename)
    mavparse.mkdir_p(basename)
    by_name = {xml.basename: xml for xml in xml_list}
    enum_types = enum_underlying_types(xml_list)
    places = EnumPlaces(xml_list)
    if places.shared:
        generate_shared_enums(basename, enum_types, places)
    for xml in xml_list:
        generate_dialect(basename, xml, by_name, enum_types, places)
        generate_features(basename, xml)
    copy_fixed_headers(basename)
