/// @file
/// Messages as text, for logs: JSON and YAML.
///
/// Optional: nothing else in the library includes this header, and a program that does not
/// use it pays nothing. The text is written from the struct by reflection, so there is no
/// generated code per message and no table of field names unless a message is written.
///
///     HEARTBEAT beat = ...;
///     std::string line;
///     mav::to_json(beat, [&](std::string_view piece) { line += piece; });
///     // {"HEARTBEAT":{"type":"QUADROTOR","autopilot":"FLIX","base_mode":["SAFETY_ARMED"],...}}
///
///     mav::to_yaml(beat, [&](std::string_view piece) { line += piece; });
///     // - HEARTBEAT:
///     //     type: QUADROTOR
///     //     autopilot: FLIX
///     //     base_mode: [SAFETY_ARMED]
///
/// Both forms can be appended to a log one after another: JSON as one message per line
/// (the caller adds the line end), YAML as one list item per message.
///
/// How values are written:
/// - an enum by the name of its entry, or as a number if no entry has the value;
/// - a set of flags as a list of the names of the bits that are set, and any other bits
///   that are set as one number at the end of the list;
/// - `char[N]` as a string up to the first NUL. Bytes that are not valid UTF-8, and control
///   characters, are written as `\u00XX` escapes, so the output is always valid text;
/// - a float that is not a number, or is infinite: `null` in JSON, which has no way to write
///   them, and `.nan`, `.inf`, `-.inf` in YAML;
/// - a key or a password (a field with the mav::secret annotation, `SETUP_SIGNING.secret_key`
///   for one) as the string `<secret>`, unless TextOptions::secrets asks for the value.
///
/// For a frame whose message type is known only at run time, see mav/visit.hpp.
#pragma once

#include <array>
#include <bit>
#include <charconv>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <meta>
#include <span>
#include <string_view>
#include <type_traits>
#include <utility>

#include "annotations.hpp"
#include "reflect.hpp"
#include "types.hpp"

namespace mav {

/// Choices for to_json() and to_yaml().
struct TextOptions {
  /// Write enums and flags by name. If false, as numbers: smaller, and the same as what
  /// other MAVLink tools write.
  bool enum_names = true;
  /// Write the value of fields that hold a key or a password (mav::secret). If false, the
  /// string "<secret>" stands for it, so that a log does not give keys away.
  bool secrets = false;
};

namespace detail {

struct EnumeratorName {
  std::uint64_t value;
  std::string_view name;
};

// The entries of an enum, in declaration order. Constant data, present only for the enums
// whose names a program asks for.
template <class E>
inline constexpr auto enumerator_names = [] {
  std::array<EnumeratorName, std::meta::enumerators_of(^^E).size()> table{};
  std::size_t i = 0;
  for (std::meta::info enumerator : std::meta::enumerators_of(^^E)) {
    const E value = std::meta::extract<E>(std::meta::constant_of(enumerator));
    table[i++] = {static_cast<std::uint64_t>(std::to_underlying(value)),
                  std::define_static_string(std::meta::identifier_of(enumerator))};
  }
  return table;
}();

}  // namespace detail

/// The name of the enum entry that has this value, or an empty string if none has.
/// If several entries share the value, the first one.
template <class E>
  requires std::is_enum_v<E>
constexpr std::string_view enumerator_name(E value) {
  for (const detail::EnumeratorName& item : detail::enumerator_names<E>) {
    if (item.value == static_cast<std::uint64_t>(std::to_underlying(value))) {
      return item.name;
    }
  }
  return {};
}

/// The name of message M, as in the XML.
template <Message M>
inline constexpr std::string_view message_name = std::define_static_string(std::meta::identifier_of(^^M));

namespace detail {

enum class TextStyle : std::uint8_t { json, yaml };

// The number of bytes of the UTF-8 character at the start of `text`, or 0 if the first byte
// does not start a valid one (a stray continuation byte, an overlong form, a surrogate, a
// value above U+10FFFF, or a character cut by the end of the text).
constexpr std::size_t utf8_length(std::string_view text) {
  const auto byte = [&](std::size_t i) { return static_cast<std::uint8_t>(text[i]); };
  const std::uint8_t lead = byte(0);
  if (lead < 0x80) {
    return 1;
  }
  const std::size_t length = lead >= 0xf0 ? 4 : lead >= 0xe0 ? 3 : lead >= 0xc2 ? 2 : 0;
  if (length == 0 || lead > 0xf4 || text.size() < length) {
    return 0;
  }
  for (std::size_t i = 1; i < length; ++i) {
    if ((byte(i) & 0xc0) != 0x80) {
      return 0;
    }
  }
  const bool overlong = (lead == 0xe0 && byte(1) < 0xa0) || (lead == 0xf0 && byte(1) < 0x90);
  const bool surrogate = lead == 0xed && byte(1) > 0x9f;
  const bool too_large = lead == 0xf4 && byte(1) > 0x8f;
  return (overlong || surrogate || too_large) ? 0 : length;
}

// Can this name stand in YAML without quotes and still be read as a string? Names here are
// identifiers, so the only danger is the words YAML 1.1 reads as true, false or null: a
// field called `y` would otherwise become the key `true`.
constexpr bool yaml_plain(std::string_view name) {
  if (name.empty() || name.size() > 64 || (name[0] >= '0' && name[0] <= '9')) {
    return false;
  }
  for (const char c : name) {
    if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_')) {
      return false;
    }
  }
  if (name.size() > 5) {
    return true;
  }
  std::array<char, 5> lower{};
  for (std::size_t i = 0; i < name.size(); ++i) {
    lower[i] = (name[i] >= 'A' && name[i] <= 'Z') ? static_cast<char>(name[i] - 'A' + 'a') : name[i];
  }
  const std::string_view word{lower.data(), name.size()};
  for (const std::string_view reserved : {"y", "n", "yes", "no", "on", "off", "true", "false", "null"}) {
    if (word == reserved) {
      return false;
    }
  }
  return true;
}

// A reference to a caller's sink that does not carry its type. Without it every sink type
// would get its own copy of the whole writer, and a lambda written inside a generic lambda
// is a new type for every message.
class TextOut {
 public:
  template <class Sink>
  constexpr explicit TextOut(Sink& sink)
      : object_(const_cast<void*>(static_cast<const void*>(&sink))),
        call_([](void* object, std::string_view text) { (*static_cast<Sink*>(object))(text); }) {}

  constexpr void operator()(std::string_view text) const { call_(object_, text); }

 private:
  void* object_;
  void (*call_)(void*, std::string_view);
};

// What TextOut points to for a caller's sink: the sink itself, or, for a plain function, which
// is not an object, a pointer to it.
template <class Sink>
constexpr decltype(auto) sink_object(Sink& sink) {
  if constexpr (std::is_function_v<Sink>) {
    return &sink;
  } else {
    return (sink);
  }
}

// Writes one message through a sink. The style is fixed at compile time, so a program that
// writes JSON carries no code for YAML.
template <TextStyle Style>
struct TextWriter {
  static constexpr bool json = Style == TextStyle::json;

  TextOut sink;
  TextOptions options;

  constexpr void put(std::string_view text) { sink(text); }
  constexpr void put(char c) { sink(std::string_view{&c, 1}); }

  // A string in double quotes, with the escapes JSON and YAML share.
  constexpr void quoted(std::string_view text) {
    constexpr std::string_view hex = "0123456789abcdef";
    put('"');
    for (std::size_t i = 0; i < text.size();) {
      const auto c = static_cast<std::uint8_t>(text[i]);
      const std::size_t length = utf8_length(text.substr(i));
      const std::string_view character = text.substr(i, length);
      if (c == '"' || c == '\\') {
        put('\\');
        put(text[i]);
      } else if (c < 0x20 || c == 0x7f || length == 0) {
        put("\\u00");
        put(hex[c >> 4]);
        put(hex[c & 0xf]);
      } else if (c == 0xc2 && static_cast<std::uint8_t>(text[i + 1]) < 0xa0) {
        // U+0080 to U+009F, control characters too. Valid in JSON as they are, but not in
        // YAML: a reader refuses them, or takes U+0085 for the end of a line.
        put("\\u00");
        put(hex[static_cast<std::uint8_t>(text[i + 1]) >> 4]);
        put(hex[static_cast<std::uint8_t>(text[i + 1]) & 0xf]);
      } else if (character == "\xef\xbf\xbe" || character == "\xef\xbf\xbf") {
        // U+FFFE and U+FFFF are no characters, and YAML does not allow them either.
        put(character[2] == '\xbe' ? std::string_view{"\\ufffe"} : std::string_view{"\\uffff"});
      } else {
        put(character);
      }
      i += length ? length : 1;
    }
    put('"');
  }

  // A field name, a message name or the name of an enum entry.
  constexpr void name(std::string_view text) {
    if (!json && yaml_plain(text)) {
      put(text);
    } else {
      quoted(text);
    }
  }

  constexpr void separator(bool& first) {
    if (!first) {
      put(json ? std::string_view{","} : std::string_view{", "});
    }
    first = false;
  }

  template <std::integral T>
  constexpr void number(T value) {
    char text[24];
    put(std::string_view{text, std::to_chars(text, text + sizeof text, value).ptr});
  }

  // The shortest text that reads back as the same value.
  template <std::floating_point T>
  constexpr void real(T value) {
    if (value != value) {
      put(json ? std::string_view{"null"} : std::string_view{".nan"});
    } else if (value > std::numeric_limits<T>::max()) {
      put(json ? std::string_view{"null"} : std::string_view{".inf"});
    } else if (value < std::numeric_limits<T>::lowest()) {
      put(json ? std::string_view{"null"} : std::string_view{"-.inf"});
    } else {
      char text[40];
      const std::string_view written{text, std::to_chars(text, text + sizeof text, value).ptr};
      // "1e+10" is a number in JSON but a string to a YAML 1.1 reader; "1.0e+10" is a
      // number to both.
      const std::size_t exponent = written.find('e');
      if (exponent != std::string_view::npos && written.find('.') == std::string_view::npos) {
        put(written.substr(0, exponent));
        put(".0");
        put(written.substr(exponent));
      } else {
        put(written);
      }
    }
  }

  template <class E>
  constexpr void enumeration(E value) {
    using Raw = std::make_unsigned_t<std::underlying_type_t<E>>;
    if (!options.enum_names) {
      number(std::to_underlying(value));
    } else if constexpr (has_annotation<bitmask_t>(^^E)) {
      std::uint64_t rest = static_cast<Raw>(std::to_underlying(value));
      bool first = true;
      put('[');
      for (const EnumeratorName& item : enumerator_names<E>) {
        if (std::has_single_bit(item.value) && (rest & item.value) != 0) {
          separator(first);
          name(item.name);
          rest &= ~item.value;
        }
      }
      if (rest != 0) {
        separator(first);
        number(rest);
      }
      put(']');
    } else if (const std::string_view known = enumerator_name(value); !known.empty()) {
      name(known);
    } else {
      number(std::to_underlying(value));
    }
  }

  template <class T>
  constexpr void value(const T& field) {
    if constexpr (std::is_enum_v<T>) {
      enumeration(field);
    } else if constexpr (std::same_as<T, char>) {
      quoted(std::string_view{&field, field != '\0'});
    } else if constexpr (std::floating_point<T>) {
      real(field);
    } else {
      number(field);
    }
  }

  template <std::size_t N>
  constexpr void value(const chars<N>& field) {
    quoted(field.view());
  }

  template <class T, std::size_t N>
  constexpr void value(const std::array<T, N>& field) {
    bool first = true;
    put('[');
    for (const T& element : field) {
      separator(first);
      value(element);
    }
    put(']');
  }

  template <Message M>
  constexpr void message(const M& msg) {
    bool first = true;
    put(json ? std::string_view{"{"} : std::string_view{"- "});
    name(message_name<M>);
    put(json ? std::string_view{":{"} : std::string_view{":\n"});
    template for (constexpr std::meta::info field : fields(^^M)) {
      constexpr std::string_view field_name = std::define_static_string(std::meta::identifier_of(field));
      if constexpr (json) {
        separator(first);
        name(field_name);
        put(':');
      } else {
        put("    ");
        name(field_name);
        put(": ");
      }
      if (has_annotation<secret_t>(field) && !options.secrets) {
        quoted("<secret>");
      } else {
        value(msg.[:field:]);
      }
      if constexpr (!json) {
        put('\n');
      }
    }
    if (json) {
      put("}}");
    }
  }
};

// A sink that fills a buffer and notes how much there was to write.
struct SpanSink {
  std::span<char> out;
  std::size_t size = 0;

  constexpr void operator()(std::string_view text) {
    if (size + text.size() <= out.size()) {
      for (std::size_t i = 0; i < text.size(); ++i) {
        out[size + i] = text[i];
      }
    }
    size += text.size();
  }
};

template <TextStyle Style, Message M>
constexpr std::size_t write_to_span(const M& msg, std::span<char> out, TextOptions options) {
  SpanSink sink{out};
  TextWriter<Style>{TextOut{sink}, options}.message(msg);
  return sink.size <= out.size() ? sink.size : 0;
}

}  // namespace detail

/// A function that takes the text piece by piece: `sink(std::string_view)`, a lambda, a
/// function object or a plain function. It is called many times per message, with pieces as
/// small as one character.
template <class Sink>
concept TextSink = std::invocable<Sink&, std::string_view>;

/// Writes `msg` as one JSON object on one line, without a line end:
/// `{"NAME":{"field":value,...}}`.
template <Message M, TextSink Sink>
constexpr void to_json(const M& msg, Sink&& sink, TextOptions options = {}) {
  auto&& object = detail::sink_object(sink);
  detail::TextWriter<detail::TextStyle::json>{detail::TextOut{object}, options}.message(msg);
}

/// The same into a buffer. Returns the number of characters written, or 0 if `out` is too
/// small; there is no terminating NUL.
template <Message M>
constexpr std::size_t to_json(const M& msg, std::span<char> out, TextOptions options = {}) {
  return detail::write_to_span<detail::TextStyle::json>(msg, out, options);
}

/// Writes `msg` as one item of a YAML list, one field per line, ending with a line end:
///
///     - NAME:
///         field: value
template <Message M, TextSink Sink>
constexpr void to_yaml(const M& msg, Sink&& sink, TextOptions options = {}) {
  auto&& object = detail::sink_object(sink);
  detail::TextWriter<detail::TextStyle::yaml>{detail::TextOut{object}, options}.message(msg);
}

/// The same into a buffer. Returns the number of characters written, or 0 if `out` is too
/// small; there is no terminating NUL.
template <Message M>
constexpr std::size_t to_yaml(const M& msg, std::span<char> out, TextOptions options = {}) {
  return detail::write_to_span<detail::TextStyle::yaml>(msg, out, options);
}

}  // namespace mav
