// SPDX-License-Identifier: Apache-2.0
// Internal helpers shared by the core's .cpp files (pseudocode functions of [ARM A2]).
#pragma once
#include <cstdint>

namespace dt::cpu::cortex_m4f::detail {

inline uint32_t bits(uint32_t v, unsigned hi, unsigned lo) { return (v >> lo) & ((hi - lo == 31) ? 0xFFFFFFFFu : ((1u << (hi - lo + 1)) - 1)); }
inline uint32_t bit(uint32_t v, unsigned b) { return (v >> b) & 1u; }
inline int32_t sext(uint32_t v, unsigned nbits) { const uint32_t m = 1u << (nbits - 1); v &= (nbits == 32) ? ~0u : ((1u << nbits) - 1); return static_cast<int32_t>((v ^ m) - m); }
inline uint32_t ror(uint32_t v, unsigned n) { n &= 31; return n ? (v >> n) | (v << (32 - n)) : v; }

struct AddResult { uint32_t r; bool c; bool v; };
// AddWithCarry [ARM A2.2.1]
inline AddResult add_with_carry(uint32_t x, uint32_t y, bool cin) {
  const uint64_t us = static_cast<uint64_t>(x) + y + cin;
  const int64_t ss = static_cast<int64_t>(static_cast<int32_t>(x)) + static_cast<int32_t>(y) + cin;
  const uint32_t r = static_cast<uint32_t>(us);
  return {r, (us >> 32) != 0, static_cast<int64_t>(static_cast<int32_t>(r)) != ss};
}

enum SRType { LSL = 0, LSR = 1, ASR = 2, ROR = 3, RRX = 4 };

struct ShiftResult { uint32_t r; bool c; };
// Shift_C [ARM A2.2.1]
inline ShiftResult shift_c(uint32_t v, unsigned type, unsigned amount, bool cin) {
  if (amount == 0 && type != RRX) return {v, cin};
  switch (type) {
    case LSL:
      if (amount >= 33) return {0, false};
      if (amount == 32) return {0, (v & 1) != 0};
      return {v << amount, ((v >> (32 - amount)) & 1) != 0};
    case LSR:
      if (amount >= 33) return {0, false};
      if (amount == 32) return {0, (v >> 31) != 0};
      return {v >> amount, ((v >> (amount - 1)) & 1) != 0};
    case ASR:
      if (amount >= 32) { const bool s = (v >> 31) != 0; return {s ? 0xFFFFFFFFu : 0u, s}; }
      return {static_cast<uint32_t>(static_cast<int32_t>(v) >> amount), ((v >> (amount - 1)) & 1) != 0};
    case ROR: {
      const unsigned n = amount & 31;
      const uint32_t r = ror(v, n);
      return {r, (r >> 31) != 0};
    }
    case RRX:
    default:
      return {(static_cast<uint32_t>(cin) << 31) | (v >> 1), (v & 1) != 0};
  }
}

// DecodeImmShift [ARM A7.4.2]
inline void decode_imm_shift(unsigned type, unsigned imm5, unsigned& t, unsigned& n) {
  switch (type) {
    case 0: t = LSL; n = imm5; break;
    case 1: t = LSR; n = imm5 ? imm5 : 32; break;
    case 2: t = ASR; n = imm5 ? imm5 : 32; break;
    default: if (imm5 == 0) { t = RRX; n = 1; } else { t = ROR; n = imm5; } break;
  }
}

// ThumbExpandImm_C [ARM A5.3.2]; returns false for UNPREDICTABLE encodings.
inline bool thumb_expand_imm_c(uint32_t imm12, bool cin, uint32_t& out, bool& cout) {
  if (bits(imm12, 11, 10) == 0) {
    const uint32_t b = imm12 & 0xFF;
    switch (bits(imm12, 9, 8)) {
      case 0: out = b; break;
      case 1: if (b == 0) return false; out = (b << 16) | b; break;
      case 2: if (b == 0) return false; out = (b << 24) | (b << 8); break;
      default: if (b == 0) return false; out = (b << 24) | (b << 16) | (b << 8) | b; break;
    }
    cout = cin;
  } else {
    const uint32_t unrot = 0x80 | (imm12 & 0x7F);
    out = ror(unrot, bits(imm12, 11, 7));
    cout = (out >> 31) != 0;
  }
  return true;
}

inline uint32_t clz32(uint32_t v) { return v ? static_cast<uint32_t>(__builtin_clz(v)) : 32u; }

// SignedSatQ / UnsignedSatQ [ARM A2.2.3]
inline int64_t ssat_q(int64_t i, unsigned n, bool& sat) {
  const int64_t hi = (int64_t{1} << (n - 1)) - 1, lo = -(int64_t{1} << (n - 1));
  if (i > hi) { sat = true; return hi; }
  if (i < lo) { sat = true; return lo; }
  sat = false; return i;
}
inline int64_t usat_q(int64_t i, unsigned n, bool& sat) {
  const int64_t hi = (n == 32) ? 0xFFFFFFFFll : ((int64_t{1} << n) - 1);
  if (i > hi) { sat = true; return hi; }
  if (i < 0) { sat = true; return 0; }
  sat = false; return i;
}

}  // namespace dt::cpu::cortex_m4f::detail
