// SPDX-License-Identifier: Apache-2.0
// FPU64 (double precision, TMS320F2838x) tests:
//  - decoder against the opcode lines of TI SPRUHS1C chapter 2 (FPU32 + FPU64 pages,
//    vectors/spruhs1c_fpu.txt, generated from the PDF text by gen_spruhs1c_vectors.py)
//  - every arithmetic/conversion/compare instruction against an exact rational IEEE 754
//    reference (vectors/fpu64_golden.txt, gen_fpu64_golden.py): RND64 nearest and zero
//  - small programs (fpu64_progs.inc): MACF64 || MOV32 dot product, EINVF64 + Newton-Raphson
//    division in a RPTB block, MOVIX/MOVXI, MOVDD32 delay line, F32DTOF64, conditional
//    MOV64/NEGF64/MOV32 RaL, MAXF64 || MOV64, SAVE/RESTORE; results compared with the host
//    computing the same double operations in the same order (IEEE 754, round to nearest)
//  - with Config::fpu64 = false (F2837xD) the FPU64 opcodes stay undefined (ITRAP).
#include <cfenv>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "dt/cpu/c28x/core.hpp"

using namespace dt::cpu::c28x;

static int g_fail = 0, g_pass = 0;
#define CHECK(c)                                                                  \
  do {                                                                            \
    if (c) ++g_pass;                                                              \
    else { ++g_fail; std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } \
  } while (0)
#define CHECK_EQ(a, b)                                                                                      \
  do {                                                                                                      \
    unsigned long long va = (a), vb = (b);                                                                  \
    if (va == vb) ++g_pass;                                                                                 \
    else { ++g_fail; std::printf("  FAIL %s:%d: %s == %s (0x%llx != 0x%llx)\n", __FILE__, __LINE__, #a, #b, va, vb); } \
  } while (0)

#include "fpu64_progs.inc"

struct FlatMem : MemoryPort {
  std::vector<uint16_t> m = std::vector<uint16_t>(0x400000, 0);
  bool read16(uint32_t a, uint16_t& v, Access) override { if (a >= m.size()) return false; v = m[a]; return true; }
  bool write16(uint32_t a, uint16_t v, Access) override { if (a >= m.size()) return false; m[a] = v; return true; }
  void load(uint32_t a, const std::vector<uint16_t>& w) { for (size_t i = 0; i < w.size(); ++i) m[a + i] = w[i]; }
  void put32(uint32_t a, uint32_t v) { m[a] = uint16_t(v); m[a + 1] = uint16_t(v >> 16); }
  uint32_t get32(uint32_t a) const { return m[a] | (uint32_t(m[a + 1]) << 16); }
  void put64(uint32_t a, uint64_t v) { put32(a, uint32_t(v)); put32(a + 2, uint32_t(v >> 32)); }
  uint64_t get64(uint32_t a) const { return get32(a) | (uint64_t(get32(a + 2)) << 32); }
};

static Config cfg64(bool on = true) {
  Config c;
  c.fpu64 = on;
  return c;
}

struct Rig {
  FlatMem mem;
  Core cpu;
  explicit Rig(const std::vector<uint16_t>& p, bool fpu64 = true) : cpu(mem, cfg64(fpu64)) {
    mem.load(0x8000, p);
    cpu.set_estop_handler([](Core& c) { c.halt(); });
    cpu.reset_to(0x8000);
    cpu.regs().st1 |= st1::OBJMODE;
  }
  void run(unsigned max = 2000) { for (unsigned i = 0; i < max && cpu.stop_reason() == StopReason::None; ++i) cpu.step(); }
  uint64_t R(unsigned i) const { return (uint64_t(cpu.regs().rh[i]) << 32) | cpu.regs().rl[i]; }
  void setR(unsigned i, uint64_t v) { cpu.regs().rh[i] = uint32_t(v >> 32); cpu.regs().rl[i] = uint32_t(v); }
};

static uint64_t db(double x) { uint64_t u; std::memcpy(&u, &x, 8); return u; }
static double bd(uint64_t u) { double x; std::memcpy(&x, &u, 8); return x; }
static uint32_t fb(float x) { uint32_t u; std::memcpy(&u, &x, 4); return u; }

static std::string norm(const std::string& t) {
  std::string o;
  for (size_t i = 0; i < t.size(); ++i) {
    if (t[i] == ' ') continue;
    if (t[i] == '0' && i + 1 < t.size() && (t[i + 1] == 'x' || t[i + 1] == 'X')) {
      size_t j = i + 2;
      unsigned long v = 0;
      while (j < t.size() && isxdigit((unsigned char)t[j])) { v = v * 16 + (isdigit((unsigned char)t[j]) ? t[j] - '0' : (toupper(t[j]) - 'A' + 10)); ++j; }
      o += std::to_string(v);
      i = j - 1;
      continue;
    }
    o += char(toupper((unsigned char)t[i]));
  }
  return o;
}

static std::vector<std::string> split(const std::string& s, char c) {
  std::vector<std::string> out;
  std::string cur;
  for (char ch : s) {
    if (ch == c) { out.push_back(cur); cur.clear(); } else cur += ch;
  }
  out.push_back(cur);
  return out;
}

static std::vector<uint64_t> hexes(const std::string& s) {
  std::istringstream is(s);
  std::vector<uint64_t> v;
  std::string h;
  while (is >> h) v.push_back(std::stoull(h, nullptr, 16));
  return v;
}

static void test_spruhs1c_vectors() {
  std::printf("decoder vs TI SPRUHS1C chapter 2 opcode lines (FPU32 + FPU64)\n");
  std::ifstream f("vectors/spruhs1c_fpu.txt");
  std::string line;
  int n = 0, n64 = 0, bad = 0;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') continue;
    const size_t a = line.find('|'), b = line.rfind('|');   // the text itself may hold "||"
    const auto w = hexes(line.substr(0, a));
    const std::string want = norm(line.substr(a + 1, b - a - 1));
    const bool only64 = std::stoi(line.substr(b + 1)) != 0;
    const Decoded d = decode(uint16_t(w[0]), uint16_t(w.size() > 1 ? w[1] : 0), true, true);
    const std::string got = d.len ? norm(format(d, 0)) : "UNDEFINED";
    const Decoded d32 = decode(uint16_t(w[0]), uint16_t(w.size() > 1 ? w[1] : 0), true, false);
    bool ok = got == want && d.len == w.size();
    if (only64) ok = ok && d32.len == 0;                       // F2837xD: not an instruction
    else ok = ok && d32.len == w.size() && norm(format(d32, 0)) == want;
    ++n;
    n64 += only64;
    if (!ok && ++bad <= 12) std::printf("  %s -> %s\n", line.c_str(), got.c_str());
  }
  std::printf("  %d vectors (%d FPU64), %d mismatches\n", n, n64, bad);
  CHECK(n >= 120);
  CHECK(n64 >= 60);
  CHECK_EQ(bad, 0);
}

static void test_golden() {
  std::printf("FPU64 arithmetic/conversions vs exact rational IEEE 754 reference\n");
  std::ifstream f("vectors/fpu64_golden.txt");
  std::string line;
  int n = 0, bad = 0;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') continue;
    const auto p = split(line, '|');
    std::vector<uint16_t> words;
    for (uint64_t w : hexes(p[0])) words.push_back(uint16_t(w));
    words.push_back(0x7625);   // ESTOP0
    const uint32_t stf_in = uint32_t(std::stoul(p[1], nullptr, 16));
    const auto r = hexes(p[2]);
    const uint64_t want = std::stoull(p[3], nullptr, 16);
    const auto m = hexes(p[4]);
    Rig g(words);
    g.cpu.regs().stf = stf_in;
    for (unsigned i = 0; i < 3; ++i) g.setR(i, r[i]);
    g.run(4);
    const uint64_t got = g.R(0);
    const uint32_t fl = g.cpu.regs().stf & uint32_t(m[0]);
    ++n;
    if (got != want || fl != m[1]) {
      if (++bad <= 12)
        std::printf("  %s\n    -> R0 %016llx stf %03x\n", line.c_str(), (unsigned long long)got, fl);
    }
  }
  std::printf("  %d vectors, %d mismatches\n", n, bad);
  CHECK(n >= 1000);
  CHECK_EQ(bad, 0);
}

static void test_dot() {
  std::printf("MACF64 R3,R2,.. || MOV32 RaL/RaH dot product\n");
  Rig r(F_dot);
  const double x[4] = {1.5, -0.1, 3.0e10, 7.25e-3}, y[4] = {2.0 / 3.0, 1e-17, -4.4, 1234.5678};
  for (int i = 0; i < 4; ++i) { r.mem.put64(0x9000 + 4 * i, db(x[i])); r.mem.put64(0x9100 + 4 * i, db(y[i])); }
  r.run();
  volatile double s = 0, p = 0;   // same order as the program: s += p; p = x*y
  for (int i = 0; i < 4; ++i) { s = s + p; p = x[i] * y[i]; }
  s = s + p;
  CHECK_EQ(r.mem.get64(0x9200), db(s));
  CHECK_EQ(r.cpu.regs().stf & 0x400, 0x400u);   // SETFLG RNDF64=1
  CHECK_EQ(r.cpu.regs().xar[4], 0x9000u + 16);
}

static void test_newton_div() {
  std::printf("EINVF64 + Newton-Raphson in RPTB: x/y\n");
  const double cases[][2] = {{1.0, 3.0}, {-7.5, 0.1}, {1e300, 7e-5}, {2.0, 2.0}};
  for (const auto& c : cases) {
    Rig r(F_newton_div);
    r.mem.put64(0x9000, db(c[0]));
    r.mem.put64(0x9100, db(c[1]));
    r.run();
    volatile double ye = 1.0 / c[1];   // model: EINVF64 gives the correctly rounded 1/x (A-F8)
    for (int i = 0; i < 3; ++i) { volatile double t = ye * c[1]; t = 2.0 - t; ye = ye * t; }
    volatile double q = c[0] * ye;
    CHECK_EQ(r.mem.get64(0x9200), db(q));
    CHECK(std::fabs(bd(r.mem.get64(0x9200)) - c[0] / c[1]) <= std::fabs(c[0] / c[1]) * 4e-16);
  }
}

static void test_moves() {
  std::printf("MOVIX/MOVXI RaL, MOVDD32 (+4 words), F32DTOF64 (+2 words), F64TOF32, F32TOF64\n");
  Rig r(F_moves);
  const double x0 = -1.0 / 7.0;
  r.mem.put64(0x9000, db(x0));
  r.mem.put32(0x9100, fb(0.15625f));
  r.run();
  CHECK_EQ(r.mem.get64(0x9200), 0x4004000012345678ull);
  CHECK_EQ(r.mem.get64(0x9204), db(x0));      // R1 = x0
  CHECK_EQ(r.mem.get64(0x9004), db(x0));      // delay line: x[1] = x[0]
  CHECK_EQ(r.mem.get64(0x9208), db(0.15625));
  CHECK_EQ(r.mem.get32(0x9102), fb(0.15625f));
  std::fesetround(FE_TOWARDZERO);
  volatile double xd = x0;
  volatile float tz = float(xd);
  std::fesetround(FE_TONEAREST);
  CHECK_EQ(r.mem.get32(0x920C), fb(tz));
  CHECK_EQ(r.mem.get64(0x920E), db(double(tz)));
  const uint32_t stf = r.cpu.regs().stf;
  CHECK((stf & 0x04) && !(stf & 0x08));       // F32TOF64 of a negative value: NF=1, ZF=0
}

static void test_cond() {
  std::printf("CMPF64, MOVST0, MOV64/NEGF64 with CNDF, MAXF64 || MOV64, MOV32 RaL,mem32,EQ\n");
  Rig r(F_cond);
  r.mem.put64(0x9000, db(-2.5));     // x0
  r.mem.put64(0x9004, db(4.0));      // x1
  r.mem.put64(0x9008, db(99.0));     // x2 -> R6
  r.setR(2, db(11.0));
  r.setR(5, db(55.0));
  r.setR(7, 0x7777777777777777ull);
  r.run();
  CHECK(r.cpu.regs().st0 & st0::N);                  // -2.5 < 4.0
  CHECK(!(r.cpu.regs().st0 & st0::Z));
  CHECK_EQ(r.mem.get64(0x9200), db(11.0));           // MOV64 ...,GT not taken
  CHECK_EQ(r.mem.get64(0x9204), db(2.5));            // NEGF64 ...,LT taken
  CHECK_EQ(r.mem.get64(0x9208), db(4.0));            // MAXF64: R4 = max(-2.5, 4.0)
  CHECK_EQ(r.mem.get64(0x920C), db(99.0));           // parallel MOV64 R5 = R6
  CHECK_EQ(r.mem.get64(0x9210), 0x7777777777777777ull);   // MOV32 R7L,...,EQ not taken (NF=1)
}

static void test_save_restore() {
  std::printf("SAVE/RESTORE (R0H..R7H + STF shadowed; RnL not)\n");
  Rig r(F_save_restore);
  r.run();
  CHECK_EQ(r.mem.get32(0x9200) & 0x400, 0x400u);
  CHECK_EQ(r.mem.get64(0x9202), 0x3F80000000002222ull);
  CHECK_EQ(r.mem.get32(0x9206) & 0x80000400u, 0u);
}

static void test_fpu64_off() {
  std::printf("Config::fpu64 = false: FPU64 opcode -> ITRAP; FPU32 unchanged\n");
  Rig r(F_fpu64_word, false);
  r.mem.put32(0x3FFFE6, 0x8100);   // vector 19 ILLEGAL
  r.cpu.step();
  CHECK_EQ(r.cpu.regs().pc, 0x8100u);
  Rig on(F_fpu64_word, true);
  on.setR(1, db(1.25));
  on.setR(2, db(2.5));
  on.cpu.regs().stf = 0x400;
  on.run();
  CHECK_EQ(on.R(0), db(3.75));
  CHECK(std::string(mnemonic_key(decode(0xE790, 0x0088, true, false))) == "UNDEFINED");
  CHECK(std::string(mnemonic_key(decode(0xE790, 0x0088, true, true))) == "D_ADDF64");
}

int main() {
  test_spruhs1c_vectors();
  test_golden();
  test_dot();
  test_newton_div();
  test_moves();
  test_cond();
  test_save_restore();
  test_fpu64_off();
  std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
