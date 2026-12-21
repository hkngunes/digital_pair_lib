// SPDX-License-Identifier: Apache-2.0
// FPv4-SP-D16 floating-point extension [ARM A6, A2.5]. Single precision only;
// double-precision data processing is UNDEFINED on Cortex-M4F (UsageFault UNDEFINSTR).
//
// Arithmetic uses the host's IEEE-754 binary32 operations with the host rounding
// mode set from FPSCR.RMode; ARM-specific behaviour (NaN selection, default NaN,
// flush-to-zero, flag mapping, saturating conversions) is done here explicitly.
// This file must be compiled with -frounding-math and without -ffast-math.
#include <cfenv>
#include <cmath>
#include <cstring>
#include <limits>

#include "dt/cpu/cortex_m4f/core.hpp"
#include "core_internal.hpp"

namespace dt::cpu::cortex_m4f {
using namespace detail;

namespace {
constexpr uint32_t IOC = 1, DZC = 2, OFC = 4, UFC = 8, IXC = 16, IDC = 128;
constexpr uint32_t kDefaultNaN = 0x7FC00000u;

inline float f(uint32_t b) { float x; std::memcpy(&x, &b, 4); return x; }
inline uint32_t u(float x) { uint32_t b; std::memcpy(&b, &x, 4); return b; }
inline bool is_nan(uint32_t b) { return (b & 0x7F800000u) == 0x7F800000u && (b & 0x7FFFFF); }
inline bool is_snan(uint32_t b) { return is_nan(b) && !(b & 0x400000u); }
inline bool is_inf(uint32_t b) { return (b & 0x7FFFFFFFu) == 0x7F800000u; }
inline bool is_zero(uint32_t b) { return (b & 0x7FFFFFFFu) == 0; }
inline bool is_denorm(uint32_t b) { return (b & 0x7F800000u) == 0 && (b & 0x7FFFFF); }
inline uint32_t neg(uint32_t b) { return b ^ 0x80000000u; }

// Floating-point context for one instruction.
struct Fp {
  uint32_t& fpscr;
  bool fz() const { return fpscr & (1u << 24); }
  bool dn() const { return fpscr & (1u << 25); }
  unsigned rmode() const { return (fpscr >> 22) & 3; }

  uint32_t in(uint32_t b) {               // input flush-to-zero
    if (fz() && is_denorm(b)) { fpscr |= IDC; return b & 0x80000000u; }
    return b;
  }
  uint32_t quiet(uint32_t b) { return dn() ? kDefaultNaN : (b | 0x400000u); }
  // FPProcessNaNs / FPProcessNaNs3 [ARM A2.5.x]
  bool nans(uint32_t a, uint32_t b, uint32_t& r) {
    if (is_snan(a)) { fpscr |= IOC; r = quiet(a); return true; }
    if (is_snan(b)) { fpscr |= IOC; r = quiet(b); return true; }
    if (is_nan(a)) { r = quiet(a); return true; }
    if (is_nan(b)) { r = quiet(b); return true; }
    return false;
  }
  bool nans3(uint32_t a, uint32_t b, uint32_t c, uint32_t& r) {
    if (is_snan(a)) { fpscr |= IOC; r = quiet(a); return true; }
    if (is_snan(b)) { fpscr |= IOC; r = quiet(b); return true; }
    if (is_snan(c)) { fpscr |= IOC; r = quiet(c); return true; }
    if (is_nan(a)) { r = quiet(a); return true; }
    if (is_nan(b)) { r = quiet(b); return true; }
    if (is_nan(c)) { r = quiet(c); return true; }
    return false;
  }
  void set_round() {
    static const int m[4] = {FE_TONEAREST, FE_UPWARD, FE_DOWNWARD, FE_TOWARDZERO};
    std::fesetround(m[rmode()]);
    std::feclearexcept(FE_ALL_EXCEPT);
  }
  // Collect host flags; 'exact' is a higher-precision value used for the ARM
  // tininess-before-rounding rule (NaN when unknown).
  uint32_t finish(float res, double exact) {   // callers store res to a volatile first, so the op runs before fetestexcept
    const int fe = std::fetestexcept(FE_ALL_EXCEPT);
    std::fesetround(FE_TONEAREST);
    uint32_t r = u(res);
    if (fe & FE_INVALID) fpscr |= IOC;
    if (fe & FE_DIVBYZERO) fpscr |= DZC;
    if (fe & FE_OVERFLOW) fpscr |= OFC;
    const bool inexact = (fe & FE_INEXACT) != 0;
    if (is_nan(r)) return kDefaultNaN;                 // invalid operation -> default NaN
    // ARM detects tininess before rounding [ARM FPRound]; 'exact' gives the unrounded value.
    const bool tiny = !std::isnan(exact) ? (exact != 0.0 && std::fabs(exact) < 1.1754943508222875e-38)
                                         : (((fe & FE_UNDERFLOW) != 0) || is_denorm(r));
    if (fz() && tiny) { fpscr |= UFC; return r & 0x80000000u; }   // flush: UFC, no IXC
    if (inexact) fpscr |= IXC;
    if (tiny && inexact) fpscr |= UFC;
    return r;
  }

  uint32_t add(uint32_t a, uint32_t b) {
    a = in(a); b = in(b);
    uint32_t r;
    if (nans(a, b, r)) return r;
    if (is_inf(a) && is_inf(b) && ((a ^ b) >> 31)) { fpscr |= IOC; return kDefaultNaN; }
    const double ex = static_cast<double>(f(a)) + static_cast<double>(f(b));       // computed before the host flags are cleared
    set_round();
    volatile float x = f(a), y = f(b);
    volatile float res = x + y;
    return finish(res, ex);
  }
  uint32_t sub(uint32_t a, uint32_t b) { uint32_t r; if (nans(in(a), in(b), r)) return r; return add(a, neg(b)); }
  uint32_t mul(uint32_t a, uint32_t b) {
    a = in(a); b = in(b);
    uint32_t r;
    if (nans(a, b, r)) return r;
    if ((is_inf(a) && is_zero(b)) || (is_zero(a) && is_inf(b))) { fpscr |= IOC; return kDefaultNaN; }
    const double ex = static_cast<double>(f(a)) * static_cast<double>(f(b));       // computed before the host flags are cleared
    set_round();
    volatile float x = f(a), y = f(b);
    volatile float res = x * y;
    return finish(res, ex);
  }
  uint32_t div(uint32_t a, uint32_t b) {
    a = in(a); b = in(b);
    uint32_t r;
    if (nans(a, b, r)) return r;
    if ((is_inf(a) && is_inf(b)) || (is_zero(a) && is_zero(b))) { fpscr |= IOC; return kDefaultNaN; }
    const double ex = static_cast<double>(f(a)) / static_cast<double>(f(b));       // computed before the host flags are cleared
    set_round();
    volatile float x = f(a), y = f(b);
    volatile float res = x / y;
    return finish(res, ex);
  }
  uint32_t sqrt(uint32_t a) {
    a = in(a);
    if (is_snan(a)) { fpscr |= IOC; return quiet(a); }
    if (is_nan(a)) return quiet(a);
    if (is_zero(a)) return a;
    if (a >> 31) { fpscr |= IOC; return kDefaultNaN; }
    const double ex = std::sqrt(static_cast<double>(f(a)));
    set_round();
    volatile float x = f(a);
    volatile float res = std::sqrt(static_cast<float>(x));
    return finish(res, ex);
  }
  // FPMulAdd(addend, op1, op2): fused [ARM A2.5.x]
  uint32_t muladd(uint32_t c, uint32_t a, uint32_t b) {
    c = in(c); a = in(a); b = in(b);
    const bool inf_zero = (is_inf(a) && is_zero(b)) || (is_zero(a) && is_inf(b));
    if (is_nan(c) && !is_snan(c) && inf_zero) { fpscr |= IOC; return kDefaultNaN; }
    uint32_t r;
    if (nans3(c, a, b, r)) return r;
    if (inf_zero) { fpscr |= IOC; return kDefaultNaN; }
    const bool prod_inf = is_inf(a) || is_inf(b);
    const bool prod_neg = ((a ^ b) >> 31) != 0;
    if (prod_inf && is_inf(c) && (prod_neg != ((c >> 31) != 0))) { fpscr |= IOC; return kDefaultNaN; }
    set_round();
    volatile float x = f(a), y = f(b), z = f(c);
    volatile float res = std::fma(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
    return finish(res, std::numeric_limits<double>::quiet_NaN());
  }
  // FPCompare -> NZCV
  uint32_t compare(uint32_t a, uint32_t b, bool quiet_nan_signals) {
    a = in(a); b = in(b);
    if (is_nan(a) || is_nan(b)) {
      if (is_snan(a) || is_snan(b) || quiet_nan_signals) fpscr |= IOC;
      return 0x3;                                      // 0011 unordered
    }
    const float x = f(a), y = f(b);
    if (x == y) return 0x6;
    if (x < y) return 0x8;
    return 0x2;
  }
  // Float -> integer (signed/unsigned), round_zero or FPSCR mode, saturating.
  uint32_t to_int(uint32_t a, bool is_signed, bool round_zero, unsigned frac_bits = 0, unsigned size = 32) {
    a = in(a);
    if (is_nan(a)) { fpscr |= IOC; return 0; }
    const double v = std::ldexp(static_cast<double>(f(a)), static_cast<int>(frac_bits));
    double rnd;
    const unsigned mode = round_zero ? 3 : rmode();
    switch (mode) {
      case 0: rnd = std::nearbyint(v); break;          // host default is ties-to-even
      case 1: rnd = std::ceil(v); break;
      case 2: rnd = std::floor(v); break;
      default: rnd = std::trunc(v); break;
    }
    const double lo = is_signed ? -std::ldexp(1.0, static_cast<int>(size) - 1) : 0.0;
    const double hi = is_signed ? std::ldexp(1.0, static_cast<int>(size) - 1) - 1 : std::ldexp(1.0, static_cast<int>(size)) - 1;
    if (rnd < lo) { fpscr |= IOC; rnd = lo; }
    else if (rnd > hi) { fpscr |= IOC; rnd = hi; }
    else if (rnd != v) fpscr |= IXC;
    if (is_signed) return static_cast<uint32_t>(static_cast<int64_t>(rnd)) & (size == 32 ? 0xFFFFFFFFu : 0xFFFFu);
    return static_cast<uint32_t>(static_cast<uint64_t>(rnd));
  }
  // force_nearest: fixed-point -> float always rounds to nearest [ARM A7.7.226 VCVT (fixed): FixedToFP(..., round_to_nearest=TRUE)]
  uint32_t from_int(uint32_t v, bool is_signed, unsigned frac_bits = 0, unsigned size = 32, bool force_nearest = false) {
    double x = is_signed ? static_cast<double>(size == 32 ? static_cast<int32_t>(v) : sext(v, size))
                         : static_cast<double>(size == 32 ? v : (v & ((1u << size) - 1)));
    x = std::ldexp(x, -static_cast<int>(frac_bits));
    set_round();
    if (force_nearest) std::fesetround(FE_TONEAREST);
    volatile double xv = x;
    volatile float res = static_cast<float>(xv);
    return finish(res, x);
  }
};

uint32_t vfp_expand_imm(uint32_t imm8) {
  const uint32_t b6 = (imm8 >> 6) & 1;
  return ((imm8 >> 7) << 31) | ((b6 ^ 1) << 30) | ((b6 ? 0x1Fu : 0u) << 25) | ((imm8 & 0x3F) << 19);
}

// Half precision conversions [ARM A2.5.x FPHalfToSingle / FPSingleToHalf]
uint32_t half_to_single(uint16_t h, Fp& fp, bool ahp) {
  const uint32_t s = static_cast<uint32_t>(h >> 15) << 31;
  const unsigned e = (h >> 10) & 0x1F;
  uint32_t m = h & 0x3FF;
  if (e == 0x1F && !ahp) {
    if (m == 0) return s | 0x7F800000u;
    if (!(m & 0x200)) { fp.fpscr |= IOC; }             // signalling NaN
    if (fp.dn()) return kDefaultNaN;
    return s | 0x7FC00000u | (m << 13);
  }
  if (e == 0) {
    if (m == 0) return s;
    int ex = -14;
    while (!(m & 0x400)) { m <<= 1; --ex; }
    m &= 0x3FF;
    return s | (static_cast<uint32_t>(ex + 127) << 23) | (m << 13);
  }
  return s | (static_cast<uint32_t>(e - 15 + 127) << 23) | (m << 13);
}

uint16_t single_to_half(uint32_t a, Fp& fp, bool ahp) {
  a = fp.in(a);
  const uint16_t s = static_cast<uint16_t>((a >> 31) << 15);
  if (is_nan(a)) {
    if (ahp) { fp.fpscr |= IOC; return s; }
    if (is_snan(a)) fp.fpscr |= IOC;
    if (fp.dn()) return 0x7E00;
    return static_cast<uint16_t>(s | 0x7E00 | ((a >> 13) & 0x3FF));
  }
  if (is_inf(a)) {
    if (ahp) { fp.fpscr |= IOC; return static_cast<uint16_t>(s | 0x7FFF); }
    return static_cast<uint16_t>(s | 0x7C00);
  }
  if (is_zero(a)) return s;
  // Generic rounding via double arithmetic.
  const double v = std::fabs(static_cast<double>(f(a)));
  const int maxexp = ahp ? 16 : 15;
  int ex;
  std::frexp(v, &ex);               // v = m * 2^ex, m in [0.5,1)
  int e = ex - 1;                   // v = 1.x * 2^e
  if (e < -14) e = -14;             // subnormal range
  double scaled = std::ldexp(v, 10 - e);   // integer part has 11 bits (normal) or fewer
  double r;
  switch (fp.rmode()) {
    case 0: r = std::nearbyint(scaled); break;
    case 1: r = (a >> 31) ? std::trunc(scaled) : std::ceil(scaled); break;
    case 2: r = (a >> 31) ? std::ceil(scaled) : std::trunc(scaled); break;
    default: r = std::trunc(scaled); break;
  }
  const bool inexact = r != scaled;
  if (r >= 2048.0) { r /= 2.0; ++e; }
  const bool tiny = v < std::ldexp(1.0, -14);
  if (e > maxexp) {
    fp.fpscr |= ahp ? IOC : (OFC | IXC);
    if (ahp) return static_cast<uint16_t>(s | 0x7FFF);
    const bool to_inf = fp.rmode() == 0 || (fp.rmode() == 1 && !(a >> 31)) || (fp.rmode() == 2 && (a >> 31));
    return static_cast<uint16_t>(s | (to_inf ? 0x7C00 : 0x7BFF));
  }
  if (inexact) fp.fpscr |= IXC;                        // only when not overflowed (AHP overflow: IOC only)
  if (tiny && inexact) fp.fpscr |= UFC;
  const uint32_t ir = static_cast<uint32_t>(r);
  if (ir < 1024) return static_cast<uint16_t>(s | ir);                 // subnormal
  return static_cast<uint16_t>(s | ((e + 15) << 10) | (ir & 0x3FF));
}
}  // namespace

// ExecuteFPCheck() [ARM B1.5.x]
void Core::fp_check_enabled() {
  // No FPU (e.g. the F2838x CM): CP10/CP11 are not implemented -> UsageFault NOCP [ARM B1.5.x]
  // (changed 2026-12-21 for the F28388D CM; was UNDEFINSTR).
  if (!cfg_.fpu) usage_fault(1u << 19);
  const unsigned cp10 = (cpacr_ >> 20) & 3;
  if (cp10 == 0 || cp10 == 2 || (cp10 == 1 && !privileged())) usage_fault(1u << 19);   // NOCP
  if (fpccr_ & 1) fp_preserve_lazy();
  if ((fpccr_ & (1u << 31)) && !(control_ & 4)) {
    fpscr_ = (fpscr_ & ~0x07C00000u) | (fpdscr_ & 0x07C00000u);
    control_ |= 4;
  }
}

// PreserveFPState(): lazy save into the frame reserved at exception entry.
void Core::fp_preserve_lazy() {
  MemAttrs a; a.privileged = !(fpccr_ & 2);
  bool ok = true;
  for (unsigned i = 0; i < 16 && ok; ++i) ok = raw_write(fpcar_ + 4 * i, 4, sreg_[i], a);
  if (ok) ok = raw_write(fpcar_ + 0x40, 4, fpscr_, a);
  if (!ok) {
    cfsr_ |= 1u << 13;                                  // LSPERR
    if (exc_enabled(kBusFault)) set_pending(kBusFault, true); else { hfsr_ |= 1u << 30; set_pending(kHardFault, true); }
  }
  fpccr_ &= ~1u;                                        // LSPACT = 0
}

void Core::exec32_coproc(uint16_t hw1, uint16_t hw2) {
  const unsigned coproc = bits(hw2, 11, 8);
  if ((coproc & 0xE) != 0xA || bit(hw1, 12)) usage_fault(1u << 19);   // NOCP: only CP10/CP11 exist
  fp_check_enabled();
  if (bits(hw1, 11, 9) == 0x6) { fp_ldst(hw1, hw2); return; }          // 110x: load/store, 64-bit moves
  if (bits(hw1, 11, 8) == 0xE) {
    if (bit(hw2, 4)) fp_xfer(hw1, hw2); else fp_data_processing(hw1, hw2);
    return;
  }
  undefined();
}

void Core::fp_ldst(uint16_t hw1, uint16_t hw2) {
  const unsigned opc = bits(hw1, 8, 4);
  const bool dbl = bit(hw2, 8);
  const unsigned rn = hw1 & 0xF;
  if ((opc & 0x1E) == 0x04) {                           // VMOV two core <-> two S / one D
    const bool to_arm = bit(hw1, 4);
    const unsigned rt = bits(hw2, 15, 12), rt2 = hw1 & 0xF;
    unsigned s0;
    if (dbl) s0 = 2 * ((bit(hw2, 5) << 4) | (hw2 & 0xF));
    else s0 = ((hw2 & 0xF) << 1) | bit(hw2, 5);
    if (s0 + 1 > 31) undefined();
    if (to_arm) { set_reg(rt, sreg_[s0]); set_reg(rt2, sreg_[s0 + 1]); }
    else { sreg_[s0] = reg(rt); sreg_[s0 + 1] = reg(rt2); }
    ++icycles_;
    return;
  }
  const bool P = bit(hw1, 8), U = bit(hw1, 7), W = bit(hw1, 5), L = bit(hw1, 4);
  const unsigned D = bit(hw1, 6), vd = bits(hw2, 15, 12);
  const uint32_t imm8 = hw2 & 0xFF;
  if (P && !W) {                                        // VLDR / VSTR
    const uint32_t base = rn == 15 ? (reg(15) & ~3u) : reg(rn);
    const uint32_t addr = U ? base + imm8 * 4 : base - imm8 * 4;
    if (!dbl) {
      const unsigned sd = (vd << 1) | D;
      if (L) sreg_[sd] = mem_read_a(addr, 4); else mem_write_a(addr, 4, sreg_[sd]);
      ++icycles_;
    } else {
      const unsigned d = (D << 4) | vd;
      if (d > 15) undefined();
      if (L) { const uint32_t lo = mem_read_a(addr, 4), hi = mem_read_a(addr + 4, 4); sreg_[2 * d] = lo; sreg_[2 * d + 1] = hi; }
      else { mem_write_a(addr, 4, sreg_[2 * d]); mem_write_a(addr + 4, 4, sreg_[2 * d + 1]); }
      icycles_ += 2;
    }
    return;
  }
  // VLDM / VSTM (IA or DB!)
  if (P == U && W) undefined();
  if (!P && !U) undefined();
  unsigned first, count;
  if (!dbl) { first = (vd << 1) | D; count = imm8; }
  else { first = 2 * ((D << 4) | vd); count = imm8 & ~1u; }   // FLDMX/FSTMX (odd imm8) treated as VLDM.64
  if (count == 0 || first + count > 32) undefined();
  const uint32_t base = reg(rn);
  uint32_t addr = U ? base : base - imm8 * 4;
  const uint32_t new_base = U ? base + imm8 * 4 : base - imm8 * 4;
  if (L) {
    uint32_t vals[32];
    for (unsigned i = 0; i < count; ++i) vals[i] = mem_read_a(addr + 4 * i, 4);
    for (unsigned i = 0; i < count; ++i) sreg_[first + i] = vals[i];
  } else {
    for (unsigned i = 0; i < count; ++i) mem_write_a(addr + 4 * i, 4, sreg_[first + i]);
  }
  if (W) set_reg(rn, new_base);
  icycles_ += count;
}

void Core::fp_xfer(uint16_t hw1, uint16_t hw2) {
  const unsigned A = bits(hw1, 7, 5), L = bit(hw1, 4), C = bit(hw2, 8);
  const unsigned rt = bits(hw2, 15, 12);
  if (!C && A == 0) {                                   // VMOV S <-> core
    const unsigned sn = ((hw1 & 0xF) << 1) | bit(hw2, 7);
    if (L) set_reg(rt, sreg_[sn]); else sreg_[sn] = reg(rt);
    return;
  }
  if (!C && A == 7) {                                   // VMRS / VMSR
    if ((hw1 & 0xF) != 1) undefined();                  // only FPSCR on M profile
    if (L) {
      if (rt == 15) { apsr_n_ = fpscr_ >> 31; apsr_z_ = (fpscr_ >> 30) & 1; apsr_c_ = (fpscr_ >> 29) & 1; apsr_v_ = (fpscr_ >> 28) & 1; }
      else set_reg(rt, fpscr_);
    } else {
      fpscr_ = reg(rt) & 0xF7C0009Fu;
    }
    return;
  }
  if (C) {                                              // VMOV scalar (32-bit) <-> core
    const unsigned d = (bit(hw2, 7) << 4) | (hw1 & 0xF);
    if (bits(hw2, 6, 5) != 0 || bit(hw1, 6) || d > 15) undefined();   // only .32 scalars exist
    const unsigned idx = 2 * d + bit(hw1, 5);
    if (L) { if (bit(hw1, 7)) undefined(); set_reg(rt, sreg_[idx]); }
    else sreg_[idx] = reg(rt);
    return;
  }
  undefined();
}

void Core::fp_data_processing(uint16_t hw1, uint16_t hw2) {
  if (bit(hw2, 8)) undefined();                         // sz=1: double precision not implemented in FPv4-SP
  const unsigned opc = (bit(hw1, 7) << 2) | bits(hw1, 5, 4);
  const unsigned d = (bits(hw2, 15, 12) << 1) | bit(hw1, 6);
  const unsigned n = ((hw1 & 0xF) << 1) | bit(hw2, 7);
  const unsigned m = ((hw2 & 0xF) << 1) | bit(hw2, 5);
  const bool op = bit(hw2, 6);
  Fp fp{fpscr_};
  uint32_t& D = sreg_[d];
  const uint32_t N = sreg_[n], M = sreg_[m];
  switch (opc) {
    case 0: { const uint32_t p = fp.mul(N, M); D = fp.add(D, op ? neg(p) : p); icycles_ += 2; return; }          // VMLA/VMLS
    case 1: { const uint32_t p = fp.mul(N, M); D = fp.add(neg(D), op ? neg(p) : p); icycles_ += 2; return; }     // VNMLS(op=0)/VNMLA(op=1)
    case 2: { const uint32_t p = fp.mul(N, M); D = op ? neg(p) : p; return; }                                   // VMUL/VNMUL
    case 3: D = op ? fp.sub(N, M) : fp.add(N, M); return;                                                       // VADD/VSUB
    case 4: if (op) undefined(); D = fp.div(N, M); icycles_ += 13; return;                                       // VDIV
    case 5: D = fp.muladd(neg(D), op ? neg(N) : N, M); icycles_ += 2; return;                                  // VFNMS(op=0)/VFNMA(op=1)
    case 6: D = fp.muladd(D, op ? neg(N) : N, M); icycles_ += 2; return;                                       // VFMA/VFMS
    default: break;
  }
  // opc == 7: other data processing
  if (!op) { D = vfp_expand_imm((bits(hw1, 3, 0) << 4) | (hw2 & 0xF)); return; }   // VMOV immediate
  const unsigned opc2 = hw1 & 0xF;
  const bool t7 = bit(hw2, 7);
  switch (opc2) {
    case 0x0: D = t7 ? (M & 0x7FFFFFFFu) : M; return;                    // VABS / VMOV reg
    case 0x1: if (t7) { D = fp.sqrt(M); icycles_ += 13; } else D = neg(M); return;   // VSQRT / VNEG
    case 0x2: {                                                           // VCVTB/VCVTT half -> single
      const uint16_t h = static_cast<uint16_t>(t7 ? (M >> 16) : M);
      D = half_to_single(h, fp, fpscr_ & (1u << 26));
      return;
    }
    case 0x3: {                                                           // VCVTB/VCVTT single -> half
      const uint16_t h = single_to_half(M, fp, fpscr_ & (1u << 26));
      D = t7 ? ((D & 0xFFFFu) | (static_cast<uint32_t>(h) << 16)) : ((D & 0xFFFF0000u) | h);
      return;
    }
    case 0x4: case 0x5: {                                                 // VCMP / VCMPE
      const uint32_t b = opc2 == 0x5 ? 0u : M;
      const uint32_t nzcv = fp.compare(D, b, t7);
      fpscr_ = (fpscr_ & 0x0FFFFFFFu) | (nzcv << 28);
      return;
    }
    case 0x8: D = fp.from_int(M, t7); return;                            // VCVT.F32.S32/U32
    case 0xC: case 0xD: D = fp.to_int(M, opc2 == 0xD, t7); return;       // VCVT{R}.S32/U32.F32
    case 0xA: case 0xB: case 0xE: case 0xF: {                             // VCVT fixed point (Sd in place)
      const bool to_fixed = bit(hw1, 2), unsigned_ = bit(hw1, 0);
      const unsigned size = t7 ? 32 : 16;
      const unsigned imm = ((hw2 & 0xF) << 1) | bit(hw2, 5);
      if (imm > size) undefined();
      const unsigned frac = size - imm;
      if (to_fixed) {
        uint32_t r = fp.to_int(D, !unsigned_, true, frac, size);
        if (size == 16) r = unsigned_ ? (r & 0xFFFF) : static_cast<uint32_t>(sext(r, 16));
        D = r;
      } else {
        D = fp.from_int(D, !unsigned_, frac, size, true);
      }
      return;
    }
    default: undefined();
  }
}

}  // namespace dt::cpu::cortex_m4f
