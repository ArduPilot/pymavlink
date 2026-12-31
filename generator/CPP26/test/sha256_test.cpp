// SHA-256 tests.
//  1. The portable code, evaluated by the compiler, against a digest computed with another
//     implementation (Python's hashlib, which is OpenSSL) over every length from 0 to 300.
//  2. The code that runs (which may use CPU instructions, see sha256.hpp) against the same
//     digest, with the input fed in pieces of several sizes.
//  3. Two more vectors from the standard's examples (FIPS 180-4 / NIST): one million 'a',
//     and the 896-bit message.
#include "mav/sha256.hpp"

#include <array>
#include <cstddef>
#include <cstdio>
#include <span>
#include <string>
#include <string_view>

namespace {

// The digest of `length` patterned bytes, given to the hash in pieces of `piece` bytes.
constexpr mav::Sha256::Digest digest(std::size_t length, std::size_t piece) {
  std::array<std::byte, 300> data{};
  for (std::size_t i = 0; i < length; ++i) {
    data[i] = static_cast<std::byte>(i * 131 + length);
  }
  mav::Sha256 hash;
  for (std::size_t at = 0; at < length; at += piece) {
    hash.update(std::span<const std::byte>(data).subspan(at, piece < length - at ? piece : length - at));
  }
  return hash.finish();
}

// All digests for lengths 0..300 folded into one, so that one comparison covers them.
constexpr mav::Sha256::Digest all_lengths(std::size_t piece) {
  mav::Sha256 combined;
  for (std::size_t length = 0; length <= 300; ++length) {
    combined.update(digest(length, piece));
  }
  return combined.finish();
}

constexpr mav::Sha256::Digest from_hex(std::string_view hex) {
  constexpr auto digit = [](char c) { return c <= '9' ? c - '0' : c - 'a' + 10; };
  mav::Sha256::Digest digest{};
  for (std::size_t i = 0; i < digest.size(); ++i) {
    digest[i] = static_cast<std::byte>(digit(hex[2 * i]) * 16 + digit(hex[2 * i + 1]));
  }
  return digest;
}

// From Python:
//   sha256(b''.join(sha256(bytes((i * 131 + n) & 255 for i in range(n))).digest() for n in range(301)))
constexpr mav::Sha256::Digest expected = from_hex("03b92e21c6feaddd5442a6a5b61be4911b8ae553ad50e890f317c3ae324a0278");
static_assert(all_lengths(300) == expected);  // the portable code, computed by the compiler

mav::Sha256::Digest digest_of(std::string_view text) {
  mav::Sha256 hash;
  hash.update(std::as_bytes(std::span(text)));
  return hash.finish();
}

}  // namespace

int main() {
#if defined(MAV_SHA256_X86)
  const char* const kind = "x86 SHA instructions";
#elif defined(MAV_SHA256_ARM)
  const char* const kind = "ARMv8 SHA2 instructions";
#else
  const char* const kind = "portable code";
#endif
  int failures = 0;
  for (std::size_t piece : {1, 7, 64, 300}) {
    failures += all_lengths(piece) != expected;
  }
  failures += digest_of(std::string(1'000'000, 'a')) !=
              from_hex("cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
  failures += digest_of(
                  "abcdefghbcdefghicdefghijdefghijkefghijklfghijklmghijklmnhijklmnoijklmnopjklmnopqklmnopqrlmnopqrsmnop"
                  "qrstnopqrstu") != from_hex("cf5b16a778af8380036ce59e7b0492370b249b11e8f07a51afac45037afee9d1");
  std::printf(
      "sha256 (%s): lengths 0 to 300 in pieces of 1, 7, 64 and 300 bytes, and two standard vectors; %d failures\n",
      kind, failures);
  return failures != 0;
}
