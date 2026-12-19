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
    static const char* n[11] = {"LVF", "LUF", "NF", "ZF", "NI", "ZI", "TF", "?7", "?8", "RNDF32", "?10"};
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
