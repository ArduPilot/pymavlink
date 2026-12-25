/// @file
/// SHA-256 (FIPS 180-4), with a streaming update so that a key and a frame can be hashed as
/// separate pieces without copying them together. Usable in constant expressions.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>

// The compression function has two faster forms that use the SHA instructions of the CPU.
// They are compiled in when the build enables those instructions (x86: -msha -msse4.1, or a
// -march that has them; AArch64: -march=armv8-a+sha2 or +crypto) and can be kept out with
// -DMAV_SHA256_PORTABLE. There is no run-time detection: a binary built this way needs such
// a CPU. Constant evaluation always uses the portable code.
#if !defined(MAV_SHA256_PORTABLE) && defined(__SHA__) && defined(__SSE4_1__)
#define MAV_SHA256_X86 1
#include <immintrin.h>
#elif !defined(MAV_SHA256_PORTABLE) && defined(__ARM_FEATURE_SHA2) && defined(__AARCH64EL__)
#define MAV_SHA256_ARM 1
#include <arm_neon.h>
#endif

namespace mav {

/// One SHA-256 computation: update() with the data, in as many pieces as is convenient, then
/// finish() once.
class Sha256 {
 public:
  /// The 256 bits of the result, first byte first.
  using Digest = std::array<std::byte, 32>;

  /// Adds data to the hash.
  constexpr void update(std::span<const std::byte> data) {
    total_ += data.size();
    while (!data.empty()) {
      const std::size_t n = std::min(data.size(), block_.size() - used_);
      std::copy_n(data.begin(), n, block_.begin() + used_);
      used_ += n;
      data = data.subspan(n);
      if (used_ == block_.size()) {
        compress();
        used_ = 0;
      }
    }
  }

  /// Finishes the hash. The object must not be used afterwards.
  constexpr Digest finish() {
    const std::uint64_t bits = total_ * 8;
    // Padding: a one bit, zeros up to 8 bytes short of a block, then the length in bits.
    block_[used_++] = std::byte{0x80};
    if (used_ > block_.size() - 8) {
      while (used_ < block_.size()) {
        block_[used_++] = std::byte{0};
      }
      compress();
      used_ = 0;
    }
    while (used_ < block_.size() - 8) {
      block_[used_++] = std::byte{0};
    }
    for (int i = 7; i >= 0; --i) {
      block_[used_++] = static_cast<std::byte>(bits >> (8 * i));
    }
    compress();

    Digest digest{};
    for (std::size_t i = 0; i < state_.size(); ++i) {
      for (std::size_t k = 0; k < 4; ++k) {
        digest[4 * i + k] = static_cast<std::byte>(state_[i] >> (24 - 8 * k));
      }
    }
    return digest;
  }

 private:
  static constexpr std::array<std::uint32_t, 64> round_constants{
      0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
      0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
      0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
      0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
      0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
      0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
      0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
      0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};

#if defined(MAV_SHA256_X86)
  void compress_fast() {
    const auto* k = reinterpret_cast<const __m128i*>(round_constants.data());
    // The instructions keep the state as two halves, ABEF and CDGH.
    __m128i low = _mm_loadu_si128(reinterpret_cast<const __m128i*>(&state_[0]));   // DCBA
    __m128i high = _mm_loadu_si128(reinterpret_cast<const __m128i*>(&state_[4]));  // HGFE
    __m128i swapped = _mm_shuffle_epi32(low, 0xb1);
    high = _mm_shuffle_epi32(high, 0x1b);
    __m128i abef = _mm_alignr_epi8(swapped, high, 8);
    __m128i cdgh = _mm_blend_epi16(high, swapped, 0xf0);
    const __m128i abef_start = abef;
    const __m128i cdgh_start = cdgh;

    // The 16 message words, big-endian in the block; m[] then slides along the schedule.
    const __m128i big_endian = _mm_set_epi64x(0x0c0d0e0f08090a0bLL, 0x0405060700010203LL);
    __m128i m[4];
    for (int i = 0; i < 4; ++i) {
      m[i] = _mm_shuffle_epi8(_mm_loadu_si128(reinterpret_cast<const __m128i*>(&block_[16 * i])), big_endian);
    }
    for (int i = 0; i < 16; ++i) {  // four rounds each
      const __m128i current = m[i & 3];
      __m128i words = _mm_add_epi32(current, _mm_loadu_si128(k + i));
      cdgh = _mm_sha256rnds2_epu32(cdgh, abef, words);
      if (i >= 3 && i <= 14) {  // finish the four words the next step needs
        const __m128i next = _mm_add_epi32(m[(i + 1) & 3], _mm_alignr_epi8(current, m[(i + 3) & 3], 4));
        m[(i + 1) & 3] = _mm_sha256msg2_epu32(next, current);
      }
      words = _mm_shuffle_epi32(words, 0x0e);
      abef = _mm_sha256rnds2_epu32(abef, cdgh, words);
      if (i >= 1 && i <= 12) {  // begin the four words needed three steps on
        m[(i + 3) & 3] = _mm_sha256msg1_epu32(m[(i + 3) & 3], current);
      }
    }
    abef = _mm_add_epi32(abef, abef_start);
    cdgh = _mm_add_epi32(cdgh, cdgh_start);

    swapped = _mm_shuffle_epi32(abef, 0x1b);
    cdgh = _mm_shuffle_epi32(cdgh, 0xb1);
    _mm_storeu_si128(reinterpret_cast<__m128i*>(&state_[0]), _mm_blend_epi16(swapped, cdgh, 0xf0));
    _mm_storeu_si128(reinterpret_cast<__m128i*>(&state_[4]), _mm_alignr_epi8(cdgh, swapped, 8));
  }
#elif defined(MAV_SHA256_ARM)
  void compress_fast() {
    uint32x4_t abcd = vld1q_u32(&state_[0]);
    uint32x4_t efgh = vld1q_u32(&state_[4]);
    const uint32x4_t abcd_start = abcd;
    const uint32x4_t efgh_start = efgh;

    // The 16 message words, big-endian in the block; m[] then slides along the schedule.
    uint32x4_t m[4];
    for (int i = 0; i < 4; ++i) {
      m[i] = vreinterpretq_u32_u8(vrev32q_u8(vld1q_u8(reinterpret_cast<const std::uint8_t*>(&block_[16 * i]))));
    }
    for (int i = 0; i < 16; ++i) {  // four rounds each
      const uint32x4_t words = vaddq_u32(m[i & 3], vld1q_u32(&round_constants[4 * i]));
      if (i < 12) {  // the four words needed four steps on
        m[i & 3] = vsha256su1q_u32(vsha256su0q_u32(m[i & 3], m[(i + 1) & 3]), m[(i + 2) & 3], m[(i + 3) & 3]);
      }
      const uint32x4_t abcd_before = abcd;
      abcd = vsha256hq_u32(abcd, efgh, words);
      efgh = vsha256h2q_u32(efgh, abcd_before, words);
    }
    vst1q_u32(&state_[0], vaddq_u32(abcd, abcd_start));
    vst1q_u32(&state_[4], vaddq_u32(efgh, efgh_start));
  }
#endif

  // Mixes the full block_ into state_.
  constexpr void compress() {
#if defined(MAV_SHA256_X86) || defined(MAV_SHA256_ARM)
    if !consteval {
      compress_fast();
      return;
    }
#endif
    std::array<std::uint32_t, 64> w{};
    for (std::size_t i = 0; i < 16; ++i) {
      w[i] = (static_cast<std::uint32_t>(block_[4 * i]) << 24) | (static_cast<std::uint32_t>(block_[4 * i + 1]) << 16) |
             (static_cast<std::uint32_t>(block_[4 * i + 2]) << 8) | static_cast<std::uint32_t>(block_[4 * i + 3]);
    }
    for (std::size_t i = 16; i < 64; ++i) {
      const std::uint32_t s0 = std::rotr(w[i - 15], 7) ^ std::rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
      const std::uint32_t s1 = std::rotr(w[i - 2], 17) ^ std::rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
      w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }

    std::uint32_t a = state_[0], b = state_[1], c = state_[2], d = state_[3];
    std::uint32_t e = state_[4], f = state_[5], g = state_[6], h = state_[7];
    for (std::size_t i = 0; i < 64; ++i) {
      const std::uint32_t s1 = std::rotr(e, 6) ^ std::rotr(e, 11) ^ std::rotr(e, 25);
      const std::uint32_t choice = (e & f) ^ (~e & g);
      const std::uint32_t t1 = h + s1 + choice + round_constants[i] + w[i];
      const std::uint32_t s0 = std::rotr(a, 2) ^ std::rotr(a, 13) ^ std::rotr(a, 22);
      const std::uint32_t majority = (a & b) ^ (a & c) ^ (b & c);
      const std::uint32_t t2 = s0 + majority;
      h = g;
      g = f;
      f = e;
      e = d + t1;
      d = c;
      c = b;
      b = a;
      a = t1 + t2;
    }
    state_[0] += a;
    state_[1] += b;
    state_[2] += c;
    state_[3] += d;
    state_[4] += e;
    state_[5] += f;
    state_[6] += g;
    state_[7] += h;
  }

  std::array<std::uint32_t, 8> state_{0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
                                      0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
  std::array<std::byte, 64> block_{};
  std::size_t used_ = 0;
  std::uint64_t total_ = 0;
};

}  // namespace mav
