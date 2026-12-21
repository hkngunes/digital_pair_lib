// SPDX-License-Identifier: Apache-2.0
// FPU32 / TMU0 arithmetic helpers and disassembly fields. The instruction semantics
// are in fpu_exec.inc (included by exec.cpp, uses the same operand resolver).
// Compiled with -frounding-math so that STF.RND32 (round to zero / to nearest) is honoured.
#include <cfenv>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "core_internal.hpp"

namespace dt::cpu::c28x {
namespace fpu {

float f(uint32_t u) { float x; std::memcpy(&x, &u, 4); return x; }
uint32_t u(float x) { uint32_t v; std::memcpy(&v, &x, 4); return v; }

// The C28x FPU treats denormal inputs as zero (keeps the sign) [A-F1].
uint32_t ftz(uint32_t a) { return (a & 0x7F800000u) == 0 ? (a & 0x80000000u) : a; }

static Res finish(float r, bool inputs_finite) {
  Res o;
  uint32_t v = u(r);
  const uint32_t ex = v & 0x7F800000u;
  if (ex == 0 && (v & 0x007FFFFFu)) { v &= 0x80000000u; o.luf = true; }   // denormal result -> 0, LUF
  if (ex == 0x7F800000u && !(v & 0x007FFFFFu) && inputs_finite) o.lvf = true;   // overflow -> inf, LVF
  o.v = v;
  return o;
}

static bool finite(uint32_t a) { return (a & 0x7F800000u) != 0x7F800000u; }

Res arith(Op2 op, uint32_t a, uint32_t b, bool nearest) {
  a = ftz(a);
  b = ftz(b);
  const int old = std::fegetround();
  std::fesetround(nearest ? FE_TONEAREST : FE_TOWARDZERO);
  volatile float x = f(a), y = f(b);
  float r = 0.0f;
  switch (op) {
    case Op2::Mpy: r = x * y; break;
    case Op2::Add: r = x + y; break;
    case Op2::Sub: r = x - y; break;
    case Op2::Div: r = x / y; break;
  }
  std::fesetround(old);
  Res o = finish(r, finite(a) && finite(b) && !(op == Op2::Div && (b & 0x7FFFFFFFu) == 0));
  if (op == Op2::Div && (b & 0x7FFFFFFFu) == 0) o.lvf = true;   // DIVF32 by zero sets LVF [A-F4]
  return o;
}

Res unary(Op1 op, uint32_t a, bool nearest) {
  a = ftz(a);
  const int old = std::fegetround();
  std::fesetround(nearest ? FE_TONEAREST : FE_TOWARDZERO);
  const double x = f(a);
  constexpr double kTwoPi = 6.283185307179586476925286766559;
  double r = 0.0;
  bool lvf = false, luf = false;
  switch (op) {
    case Op1::Inv: r = 1.0 / x; if (x == 0.0) lvf = true; break;            // EINVF32 (exact here) [A-F3]
    case Op1::InvSqrt: r = 1.0 / std::sqrt(x); if (x == 0.0) lvf = true; break;
    case Op1::Sqrt: r = std::sqrt(x); break;
    case Op1::Mpy2Pi: r = x * kTwoPi; break;
    case Op1::Div2Pi: r = x / kTwoPi; break;
    case Op1::SinPu: r = std::sin(kTwoPi * (x - std::floor(x))); break;      // sin(2*pi*x), per unit
    case Op1::CosPu: r = std::cos(kTwoPi * (x - std::floor(x))); break;
    case Op1::AtanPu: r = std::atan(x) / kTwoPi; break;
  }
  if (op == Op1::Sqrt && x < 0.0) { r = 0.0; lvf = true; }   // [A-F4]
  if (op == Op1::InvSqrt && x < 0.0) { r = HUGE_VAL; lvf = true; }
  volatile float rf = float(r);
  std::fesetround(old);
  Res o = finish(rf, finite(a));
  o.lvf = o.lvf || lvf;
  o.luf = o.luf || luf;
  return o;
}

uint32_t to_float(int64_t v, bool nearest) {
  const int old = std::fegetround();
  std::fesetround(nearest ? FE_TONEAREST : FE_TOWARDZERO);
  volatile float r = float(v);
  std::fesetround(old);
  return u(r);
}

// Float -> integer with saturation (round_even: F32TOx16R) [A-F5].
int64_t to_int(uint32_t a, bool round_even, int64_t lo, int64_t hi) {
  a = ftz(a);
  const float x = f(a);
  if (std::isnan(x)) return 0;
  double t = round_even ? std::nearbyint(double(x)) : std::trunc(double(x));   // default env: nearest-even
  if (t < double(lo)) return lo;
  if (t > double(hi)) return hi;
  return int64_t(t);
}

uint32_t frac(uint32_t a) {
  a = ftz(a);
  const float x = f(a);
  if (!std::isfinite(x)) return 0;
  const float m = std::fabs(x);
  float r = m - std::floor(m);
  return u(r) | (a & 0x80000000u);
}

// Comparison operand conditioning: denormal/-0 -> +0, NaN -> +inf (SLEIGH model, SPRUEO2).
static float cmp_operand(uint32_t a) {
  if ((a & 0x7F800000u) == 0) return 0.0f;
  if ((a & 0x7F800000u) == 0x7F800000u && (a & 0x007FFFFFu)) return INFINITY;
  return f(a);
}

void compare(uint32_t a, uint32_t b, bool& zf, bool& nf) {
  const float x = cmp_operand(a), y = cmp_operand(b);
  zf = x == y;
  nf = x < y;
}

uint32_t minmax_out(uint32_t v) {
  if ((v & 0x7F800000u) == 0 && (v & 0x007FFFFFu)) return v & 0x80000000u;
  if ((v & 0x7F800000u) == 0x7F800000u && (v & 0x007FFFFFu)) return 0x7F800000u;
  return v;
}

// ------------------------------------------------------------------ FPU64 (double precision)
// Same model as FPU32 (A-F1, A-F2, A-F3): denormal inputs are zero, a denormal result
// becomes signed zero with LUF, an overflow to infinity sets LVF. STF.RND64 selects
// round-to-nearest-even or round-to-zero for MPYF64/ADDF64/SUBF64 [A-F8].

double d(uint64_t u) { double x; std::memcpy(&x, &u, 8); return x; }
uint64_t ud(double x) { uint64_t v; std::memcpy(&v, &x, 8); return v; }

uint64_t ftz64(uint64_t a) { return exp_zero64(a) ? (a & 0x8000000000000000ull) : a; }

static bool finite64(uint64_t a) { return ((a >> 52) & 0x7FF) != 0x7FF; }

static Res64 finish64(double r, bool inputs_finite) {
  Res64 o;
  uint64_t v = ud(r);
  if (exp_zero64(v) && (v & 0x000FFFFFFFFFFFFFull)) { v &= 0x8000000000000000ull; o.luf = true; }
  if (((v >> 52) & 0x7FF) == 0x7FF && !(v & 0x000FFFFFFFFFFFFFull) && inputs_finite) o.lvf = true;
  o.v = v;
  return o;
}

Res64 arith64(Op2 op, uint64_t a, uint64_t b, bool nearest) {
  a = ftz64(a);
  b = ftz64(b);
  const int old = std::fegetround();
  std::fesetround(nearest ? FE_TONEAREST : FE_TOWARDZERO);
  volatile double x = d(a), y = d(b);
  volatile double r = 0.0;
  switch (op) {
    case Op2::Mpy: r = x * y; break;
    case Op2::Add: r = x + y; break;
    case Op2::Sub: r = x - y; break;
    case Op2::Div: r = x / y; break;
  }
  const double rr = r;
  std::fesetround(old);
  return finish64(rr, finite64(a) && finite64(b));
}

// EINVF64 / EISQRTF64: the hardware gives an estimate for Newton-Raphson steps; the model
// gives the correctly rounded value (like A-F3 for the single-precision forms).
Res64 unary64(Op1 op, uint64_t a, bool nearest) {
  a = ftz64(a);
  const int old = std::fegetround();
  std::fesetround(nearest ? FE_TONEAREST : FE_TOWARDZERO);
  volatile double x = d(a);
  volatile double r = 0.0;
  bool lvf = false;
  if (op == Op1::Inv) {
    r = 1.0 / x;
    if (x == 0.0) lvf = true;
  } else {
    r = 1.0 / std::sqrt(double(x));
    if (x == 0.0) lvf = true;
    if (x < 0.0) { r = HUGE_VAL; lvf = true; }
  }
  const double rr = r;
  std::fesetround(old);
  Res64 o = finish64(rr, finite64(a));
  o.lvf = o.lvf || lvf;
  return o;
}

uint64_t i_to_f64(int64_t v, bool nearest) {
  const int old = std::fegetround();
  std::fesetround(nearest ? FE_TONEAREST : FE_TOWARDZERO);
  volatile int64_t vv = v;
  volatile double r = double(vv);
  const double rr = r;
  std::fesetround(old);
  return ud(rr);
}

uint64_t u_to_f64(uint64_t v, bool nearest) {
  const int old = std::fegetround();
  std::fesetround(nearest ? FE_TONEAREST : FE_TOWARDZERO);
  volatile uint64_t vv = v;
  volatile double r = double(vv);
  const double rr = r;
  std::fesetround(old);
  return ud(rr);
}

// Double -> integer: truncate toward zero, saturate out-of-range values, NaN -> 0 [A-F5].
int64_t f64_to_int(uint64_t a, int64_t lo, int64_t hi) {
  const double x = d(ftz64(a));
  if (std::isnan(x)) return 0;
  const long double t = std::trunc((long double)x);
  if (t < (long double)lo) return lo;
  if (t > (long double)hi) return hi;
  return int64_t(t);
}

uint64_t f64_to_u64(uint64_t a, uint64_t hi) {
  const double x = d(ftz64(a));
  if (std::isnan(x) || x <= 0.0) return 0;
  const long double t = std::trunc((long double)x);
  if (t > (long double)hi) return hi;
  return uint64_t(t);
}

uint64_t f32_to_f64(uint32_t a) { return ud(double(f(ftz(a)))); }   // exact

uint32_t f64_to_f32(uint64_t a, bool nearest) {
  a = ftz64(a);
  const int old = std::fegetround();
  std::fesetround(nearest ? FE_TONEAREST : FE_TOWARDZERO);
  volatile double x = d(a);
  volatile float r = float(x);
  const float rr = r;
  std::fesetround(old);
  return ftz(u(rr));   // a denormal single result becomes signed zero [A-F8]
}

uint64_t imm_to_f64(uint32_t imm16) { return f32_to_f64((imm16 & 0xFFFFu) << 16); }

uint64_t frac64(uint64_t a) {
  a = ftz64(a);
  const double x = d(a);
  if (!std::isfinite(x)) return 0;
  const double m = std::fabs(x);
  const double r = m - std::floor(m);   // exact
  return ud(r) | (a & 0x8000000000000000ull);
}

static double cmp_operand64(uint64_t a) {
  if (exp_zero64(a)) return 0.0;
  if (!finite64(a) && (a & 0x000FFFFFFFFFFFFFull)) return INFINITY;
  return d(a);
}

void compare64(uint64_t a, uint64_t b, bool& zf, bool& nf) {
  const double x = cmp_operand64(a), y = cmp_operand64(b);
  zf = x == y;
  nf = x < y;
}

uint64_t minmax_out64(uint64_t v) {
  if (exp_zero64(v) && (v & 0x000FFFFFFFFFFFFFull)) return v & 0x8000000000000000ull;
  if (!finite64(v) && (v & 0x000FFFFFFFFFFFFFull)) return 0x7FF0000000000000ull;
  return v;
}

}  // namespace fpu

static const char* kCndf[16] = {"NEQ", "EQ", "GT", "GEQ", "LT", "LEQ", "?6", "?7",
                                "?8", "?9", "TF", "NTF", "LU", "LV", "UNC", "UNCF"};

std::string fpu_format_field(const std::string& key, const Decoded& d) {
  char b[64];
  if (key.size() == 1 && key[0] >= 'a' && key[0] <= 'f') {
    const uint8_t v[6] = {d.fa, d.fb, d.fc, d.fd, d.fe, d.ff};
    return std::to_string(v[key[0] - 'a'] & 7);
  }
  if (key == "a4") return std::to_string((d.fa - 4) & 7);
  if (key == "CNDF") return (d.cond & 15) == 15 ? std::string() : std::string(",") + kCndf[d.cond & 15];
  if (key == "CNDF0") return kCndf[d.cond & 15];
  if (key == "I16") { std::snprintf(b, sizeof b, "0x%x", d.imm & 0xFFFF); return b; }
  if (key == "F16") {
    const float x = fpu::f((d.imm & 0xFFFF) << 16);
    std::snprintf(b, sizeof b, "%.9g", double(x));
    std::string s = b;
    if (s.find_first_of(".einf") == std::string::npos) s += ".0";
    return s;
  }
  if (key == "STF0") {
    static const char* n[8] = {"LVF", "LUF", "NF", "NI", "ZF", "ZI", "CI", "TF"};
    std::string s;
    for (int i = 0; i < 8; ++i)
      if (d.imm & (1u << i)) { if (!s.empty()) s += ","; s += n[i]; }
    return s.empty() ? "#0" : s;
  }
  if (key == "FLG") {
    static const char* n[11] = {"LVF", "LUF", "NF", "ZF", "NI", "ZI", "TF", "?7", "?8", "RNDF32", "RNDF64"};
    const uint32_t flag = (((d.imm >> 16) & 0x3F) << 5) | ((d.imm >> 11) & 0x1F), val = d.imm & 0x7FF;
    std::string s;
    for (int i = 0; i < 11; ++i)
      if (flag & (1u << i)) { if (!s.empty()) s += ","; s += std::string(n[i]) + "=" + ((val >> i) & 1 ? "1" : "0"); }
    return s;
  }
  if (key == "RPTB") {
    const bool imm = d.w1 & 0x80;
    const unsigned size = imm ? (d.imm >> 16) & 0x7F : d.imm & 0x7F;
    if (imm) std::snprintf(b, sizeof b, "#%u words,#%u", size, d.imm & 0xFFFF);
    else std::snprintf(b, sizeof b, "#%u words", size);
    return b;
  }
  return "{" + key + "}";
}

}  // namespace dt::cpu::c28x
