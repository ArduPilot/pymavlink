// The C++ half of the comparison with pymavlink (see interop_py.py).
//
//   interop_py emit <count>   random messages of every type in the dialect, `count` of each:
//                             one line "<frame hex> <sequence> <system> <component> <text>"
//   interop_py echo           reads frames as hex lines, prints "<sequence> <system> <component> <text>"
//   interop_py text           reads frames as hex lines, prints each message as JSON with numbers
//                             for enums, as JSON with names, as YAML, and then an empty line
//   interop_py sign <count> <key> <link id> <timestamp>
//                             as emit, with every frame signed; the timestamp grows by one a frame
//   interop_py sign-lines     reads lines "<key> <link id> <timestamp> <system> <component> <sequence>
//                             <seed>" and prints for each the frame of a random message, as hex,
//                             signed as the line says; the key "-" asks for an unsigned frame
//   interop_py verify <key> <link id> <timestamp>
//                             reads frames as hex lines and passes them through one receiver that
//                             has this signing state; prints "<signature status> <timestamp of the
//                             receiver afterwards>" for each
//
// <key> is the 32 bytes of the signing key in hex.
//
// <text> is the message spelt out field by field in XML order, "NAME field=value ...":
// integers and enums in decimal, float as f + its 32 bits in hex, double as d + 64 bits,
// char[N] as s + its N bytes in hex, arrays joined with commas.
#include <array>
#include <bit>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <meta>
#include <span>
#include <string>
#include <type_traits>
#include <utility>

#include "common.hpp"
#include "mav/codec.hpp"
#include "mav/entry.hpp"
#include "mav/parser.hpp"
#include "mav/signing.hpp"
#include "mav/text.hpp"
#include "mav/visit.hpp"

namespace {

struct Random {
  std::uint64_t state = 0x2545f4914f6cdd1d;

  std::uint64_t next() {
    state ^= state << 13;
    state ^= state >> 7;
    state ^= state << 17;
    return state;
  }
  std::uint32_t below(std::uint32_t n) { return static_cast<std::uint32_t>((next() >> 20) % n); }
};

// --- text form -------------------------------------------------------------------------

void append(std::string& out, const char* format, auto value) {
  char text[32];
  std::snprintf(text, sizeof text, format, value);
  out += text;
}

template <class T>
void print(std::string& out, const T& value) {
  if constexpr (std::is_enum_v<T>) {
    append(out, "%llu", static_cast<unsigned long long>(std::to_underlying(value)));
  } else if constexpr (std::is_same_v<T, float>) {
    append(out, "f%08x", std::bit_cast<std::uint32_t>(value));
  } else if constexpr (std::is_same_v<T, double>) {
    append(out, "d%016llx", static_cast<unsigned long long>(std::bit_cast<std::uint64_t>(value)));
  } else if constexpr (std::is_signed_v<T>) {
    append(out, "%lld", static_cast<long long>(value));
  } else {
    append(out, "%llu", static_cast<unsigned long long>(value));
  }
}

template <std::size_t N>
void print(std::string& out, const mav::chars<N>& value) {
  out += 's';
  for (char c : value.data) {
    append(out, "%02x", static_cast<unsigned>(static_cast<unsigned char>(c)));
  }
}

template <class T, std::size_t N>
void print(std::string& out, const std::array<T, N>& value) {
  for (std::size_t i = 0; i < N; ++i) {
    if (i != 0) {
      out += ',';
    }
    print(out, value[i]);
  }
}

template <class M>
std::string text_of(const M& msg) {
  std::string out{std::meta::identifier_of(^^M)};
  template for (constexpr std::meta::info field : mav::detail::fields(^^M)) {
    out += ' ';
    out += std::meta::identifier_of(field);
    out += '=';
    print(out, msg.[:field:]);
  }
  return out;
}

// --- random messages -------------------------------------------------------------------

// Zero now and then, so that payloads end in zeros and get trimmed.
template <class T>
void fill(Random& r, T& value) {
  if (r.below(4) == 0) {
    value = T{};
  } else if constexpr (std::is_enum_v<T>) {
    value = static_cast<T>(r.next());  // any value of the underlying type, named or not
  } else if constexpr (std::is_floating_point_v<T>) {
    value = static_cast<T>(static_cast<std::int32_t>(r.next()) % 100000) / 8;
  } else {
    value = static_cast<T>(r.below(3) == 0 ? r.next() % 100 : r.next());
  }
}

template <std::size_t N>
void fill(Random& r, mav::chars<N>& value) {
  value = {};
  const std::size_t length = r.below(N + 1);  // sometimes all N, without a terminator
  for (std::size_t i = 0; i < length; ++i) {
    value.data[i] = static_cast<char>(' ' + r.below(95));
  }
}

template <class T, std::size_t N>
void fill(Random& r, std::array<T, N>& value) {
  value = {};
  const std::size_t length = r.below(N + 1);
  for (std::size_t i = 0; i < length; ++i) {
    fill(r, value[i]);
  }
}

std::uint32_t random_system(Random& r) {
  switch (r.below(4)) {
    case 0:
      return 0;
    case 1:
      return static_cast<std::uint32_t>(r.next());  // wide
    default:
      return 1 + r.below(255);
  }
}

std::string hex(std::span<const std::byte> bytes) {
  std::string out;
  for (std::byte b : bytes) {
    append(out, "%02x", static_cast<unsigned>(b));
  }
  return out;
}

template <class M>
M random_message(Random& r) {
  M msg{};
  template for (constexpr std::meta::info field : mav::detail::fields(^^M)) {
    if constexpr (mav::detail::has_annotation<mav::target_system_t>(field)) {
      msg.[:field:] = random_system(r);
    } else {
      fill(r, msg.[:field:]);
    }
  }
  return msg;
}

template <std::meta::info Dialect>
void emit(Random& r, int count, mav::SigningLink* signing = nullptr) {
  template for (constexpr std::meta::info type : mav::dialect_messages<Dialect>) {
    using M = typename[:type:];
    for (int i = 0; i < count; ++i) {
      const M msg = random_message<M>(r);
      const mav::Address from{1 + (r.below(2) ? r.below(255) : static_cast<std::uint32_t>(r.next() >> 8)),
                              static_cast<std::uint8_t>(r.next())};
      const std::uint8_t sequence = static_cast<std::uint8_t>(r.next());
      std::array<std::byte, mav::max_frame_size> frame{};
      const std::size_t size = mav::encode(msg, from, sequence, frame, signing);
      std::printf("%s %u %u %u %s\n", hex(std::span(frame).first(size)).c_str(), sequence, from.system, from.component,
                  text_of(msg).c_str());
    }
  }
}

// The same as MAVLink 1 frames, for the messages that MAVLink 1 can carry. The text is that of
// the message as it is sent: without its extension fields.
template <std::meta::info Dialect>
void emit_v1(Random& r, int count) {
  template for (constexpr std::meta::info type : mav::dialect_messages<Dialect>) {
    using M = typename[:type:];
    if constexpr (mav::message_info<M>.id <= 255) {
      for (int i = 0; i < count; ++i) {
        M msg = random_message<M>(r);
        template for (constexpr std::meta::info field : mav::detail::fields(^^M)) {
          if constexpr (mav::detail::has_annotation<mav::extension_t>(field)) {
            msg.[:field:] = {};
          } else if constexpr (mav::detail::has_annotation<mav::target_system_t>(field)) {
            msg.[:field:] %= 256;
          }
        }
        const mav::Address from{1 + r.below(255), static_cast<std::uint8_t>(r.next())};
        const std::uint8_t sequence = static_cast<std::uint8_t>(r.next());
        std::array<std::byte, mav::max_frame_size> frame{};
        const std::size_t size = mav::encode_v1(msg, from, sequence, frame);
        std::printf("%s %u %u %u %s\n", hex(std::span(frame).first(size)).c_str(), sequence, from.system,
                    from.component, text_of(msg).c_str());
      }
    }
  }
}

// --- decoding frames from the other side -----------------------------------------------

template <std::meta::info Dialect>
bool print_decoded(mav::FrameView frame, std::string& out) {
  template for (constexpr std::meta::info type : mav::dialect_messages<Dialect>) {
    using M = typename[:type:];
    if (frame.message_id() == mav::id_of<M>) {
      M msg{};
      if (!mav::decode(frame, msg)) {
        return false;
      }
      out = text_of(msg);
      return true;
    }
  }
  return false;
}

struct Frame {
  std::array<std::byte, mav::max_frame_size> bytes{};
  std::size_t size = 0;
};

Frame from_hex(const std::string& line) {
  Frame frame;
  for (; 2 * frame.size + 1 < line.size() && frame.size < frame.bytes.size(); ++frame.size) {
    frame.bytes[frame.size] = static_cast<std::byte>(std::stoi(line.substr(2 * frame.size, 2), nullptr, 16));
  }
  return frame;
}

int echo() {
  constexpr mav::Table table{mavlink::common::entries()};
  std::string line;
  while (std::getline(std::cin, line)) {
    const auto [bytes, size] = from_hex(line);
    // Through the parser, as bytes from a link would go.
    mav::Parser parser{table};
    std::string text = "NOTHING";
    parser.feed(std::span<const std::byte>(bytes).first(size), [&](const mav::Received& received) {
      std::string fields;
      if (received.crc == mav::CrcStatus::good && (print_decoded<^^mavlink::minimal>(received.frame, fields) ||
                                                   print_decoded<^^mavlink::standard>(received.frame, fields) ||
                                                   print_decoded<^^mavlink::common>(received.frame, fields))) {
        text = std::to_string(received.frame.sequence()) + ' ' + std::to_string(received.frame.system_id()) + ' ' +
               std::to_string(received.frame.component_id()) + ' ' + fields;
      }
    });
    std::printf("%s\n", text.c_str());
  }
  return 0;
}

mav::SigningLink signing_link(const char* key_hex, const char* link_id, const char* timestamp) {
  mav::SigningLink link{};
  const std::string hex = key_hex;
  for (std::size_t i = 0; i < link.key.size() && 2 * i + 1 < hex.size(); ++i) {
    link.key[i] = static_cast<std::byte>(std::stoi(hex.substr(2 * i, 2), nullptr, 16));
  }
  link.link_id = static_cast<std::uint8_t>(std::atoi(link_id));
  link.timestamp = std::strtoull(timestamp, nullptr, 10);
  return link;
}

// Signature checks, by one receiver for the whole input: what it saw before decides whether
// a frame is new or replayed.
// Signs what each input line asks for; answers line by line, so that the caller can choose
// the next frame by what happened to the last one.
int sign_lines() {
  std::string key;
  std::string link_id;
  std::string timestamp;
  std::uint32_t system = 0;
  unsigned component = 0;
  unsigned sequence = 0;
  std::uint64_t seed = 0;
  while (std::cin >> key >> link_id >> timestamp >> system >> component >> sequence >> seed) {
    Random r{seed | 1};  // never zero
    mav::SigningLink link = signing_link(key.c_str(), link_id.c_str(), timestamp.c_str());
    mav::SigningLink* const signing = key == "-" ? nullptr : &link;
    const mav::Address from{system, static_cast<std::uint8_t>(component)};
    const std::uint8_t seq = static_cast<std::uint8_t>(sequence);
    std::array<std::byte, mav::max_frame_size> frame{};
    std::size_t size = 0;
    switch (r.below(4)) {  // short and long, with a target and without
      case 0:
        size = mav::encode(random_message<mavlink::common::msg::HEARTBEAT>(r), from, seq, frame, signing);
        break;
      case 1:
        size = mav::encode(random_message<mavlink::common::msg::TIMESYNC>(r), from, seq, frame, signing);
        break;
      case 2:
        size = mav::encode(random_message<mavlink::common::msg::STATUSTEXT>(r), from, seq, frame, signing);
        break;
      default:
        size = mav::encode(random_message<mavlink::common::msg::PARAM_SET>(r), from, seq, frame, signing);
        break;
    }
    std::printf("%s\n", hex(std::span(frame).first(size)).c_str());
    std::fflush(stdout);
  }
  return 0;
}

int verify(mav::SigningLink link) {
  constexpr mav::Table table{mavlink::common::entries()};
  mav::Receiver<64> receiver{table, &link};
  std::string line;
  while (std::getline(std::cin, line)) {
    const auto [bytes, size] = from_hex(line);
    std::string status = "NOTHING";
    const auto on_frame = [&](const mav::Received& received) { status = mav::enumerator_name(received.signature); };
    receiver.feed(std::span<const std::byte>(bytes).first(size), on_frame);
    receiver.flush(on_frame);
    std::printf("%s %llu\n", status.c_str(), static_cast<unsigned long long>(link.timestamp));
  }
  return 0;
}

// The text forms (mav/text.hpp), by way of the run-time dispatch (mav/visit.hpp).
int text() {
  std::string line;
  while (std::getline(std::cin, line)) {
    const auto [bytes, size] = from_hex(line);
    std::string out;
    const auto sink = [&](std::string_view piece) { out += piece; };
    const auto frame = mav::FrameView::from(std::span<const std::byte>(bytes).first(size));
    if (!frame || !mav::visit<^^mavlink::common>(*frame, [&](const auto& msg) {
          mav::to_json(msg, sink, {.enum_names = false, .secrets = true});
          out += '\n';
          mav::to_json(msg, sink);
          out += '\n';
          mav::to_yaml(msg, sink);
        })) {
      out = "NOTHING\n\n";
    }
    std::printf("%s\n", out.c_str());
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc == 3 && std::strcmp(argv[1], "emit") == 0) {
    Random r;
    const int count = std::atoi(argv[2]);
    emit<^^mavlink::minimal>(r, count);
    emit<^^mavlink::standard>(r, count);
    emit<^^mavlink::common>(r, count);
    return 0;
  }
  if (argc == 3 && std::strcmp(argv[1], "emit-v1") == 0) {
    Random r;
    const int count = std::atoi(argv[2]);
    emit_v1<^^mavlink::minimal>(r, count);
    emit_v1<^^mavlink::standard>(r, count);
    emit_v1<^^mavlink::common>(r, count);
    return 0;
  }
  if (argc == 2 && std::strcmp(argv[1], "echo") == 0) {
    return echo();
  }
  if (argc == 2 && std::strcmp(argv[1], "text") == 0) {
    return text();
  }
  if (argc == 6 && std::strcmp(argv[1], "sign") == 0) {
    Random r;
    mav::SigningLink link = signing_link(argv[3], argv[4], argv[5]);
    emit<^^mavlink::minimal>(r, std::atoi(argv[2]), &link);
    emit<^^mavlink::standard>(r, std::atoi(argv[2]), &link);
    emit<^^mavlink::common>(r, std::atoi(argv[2]), &link);
    return 0;
  }
  if (argc == 2 && std::strcmp(argv[1], "sign-lines") == 0) {
    return sign_lines();
  }
  if (argc == 5 && std::strcmp(argv[1], "verify") == 0) {
    return verify(signing_link(argv[2], argv[3], argv[4]));
  }
  std::fprintf(stderr,
               "usage: interop_py emit <count> | echo | text | sign <count> <key> <link id> <timestamp> | "
               "sign-lines | "
               "verify <key> <link id> <timestamp>\n");
  return 2;
}
