// SPDX-License-Identifier: Apache-2.0
// C28x core tests: decoder against reference disassembly, instruction semantics
// (flags, overflow/saturation, shifts, multiply, RPT, SUBCU division, calls, branches,
// interrupts with automatic context save, ITRAP).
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

#include "core_progs.inc"

struct FlatMem : MemoryPort {
  std::vector<uint16_t> m = std::vector<uint16_t>(0x400000, 0);
  bool read16(uint32_t a, uint16_t& v, Access) override { if (a >= m.size()) return false; v = m[a]; return true; }
  bool write16(uint32_t a, uint16_t v, Access) override { if (a >= m.size()) return false; m[a] = v; return true; }
  void load(uint32_t a, const std::vector<uint16_t>& w) { for (size_t i = 0; i < w.size(); ++i) m[a + i] = w[i]; }
  void put32(uint32_t a, uint32_t v) { m[a] = uint16_t(v); m[a + 1] = uint16_t(v >> 16); }
};

struct Rig {
  FlatMem mem;
  Core cpu{mem};
  explicit Rig(const std::vector<uint16_t>& p) {
    mem.load(0x8000, p);
    cpu.set_estop_handler([](Core& c) { c.halt(); });
    cpu.reset_to(0x8000);
    cpu.regs().st1 |= st1::OBJMODE;
  }
  void run(unsigned max = 1000) { for (unsigned i = 0; i < max && cpu.stop_reason() == StopReason::None; ++i) cpu.step(); }
};

static bool flag(const Core& c, uint16_t f) { return c.regs().st0 & f; }

static std::string norm(std::string t) {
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

static void test_decode_vectors() {
  std::printf("decoder vs reference disassembly\n");
  std::ifstream f("vectors/decode_vectors.txt");
  std::string line;
  int n = 0, bad = 0;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') continue;
    const auto tab = line.find('\t');
    std::istringstream ws(line.substr(0, tab));
    std::vector<uint16_t> w;
    std::string h;
    while (ws >> h) w.push_back(uint16_t(std::stoul(h, nullptr, 16)));
    FlatMem m;
    m.load(0, w);
    unsigned len = 0;
    const std::string got = disassemble(m, 0, &len);
    ++n;
    if (norm(got) != norm(line.substr(tab + 1)) || len != w.size()) {
      if (++bad <= 10) std::printf("  %s -> %s\n", line.c_str(), got.c_str());
    }
  }
  std::printf("  %d vectors, %d mismatches\n", n, bad);
  CHECK(n >= 200);
  CHECK_EQ(bad, 0);
}

static void test_add_overflow() {
  std::printf("ADD overflow, OVC, saturation\n");
  Rig r(P_add_ovf);
  r.mem.put32(0x9000, 0x7FFFFFFF);
  r.run();
  CHECK_EQ(r.cpu.regs().acc, 0x80000000u);
  CHECK(flag(r.cpu, st0::V) && flag(r.cpu, st0::N) && !flag(r.cpu, st0::C) && !flag(r.cpu, st0::Z));
  CHECK_EQ(r.cpu.ovc(), 1);
  Rig s(P_add_sat);
  s.mem.put32(0x9000, 0x7FFFFFFF);
  s.run();
  CHECK_EQ(s.cpu.regs().acc, 0x7FFFFFFFu);
  CHECK(flag(s.cpu, st0::V));
}

static void test_sub_borrow() {
  std::printf("SUB borrow / carry\n");
  Rig r(P_sub_borrow);
  r.run();
  CHECK_EQ(r.mem.m[0x9200] | (uint32_t(r.mem.m[0x9201]) << 16), 0xFFFFFFFFu);
  CHECK_EQ(r.cpu.regs().acc, 0u);           // 0xFFFFFFFF + 1
  CHECK(flag(r.cpu, st0::C) && flag(r.cpu, st0::Z) && !flag(r.cpu, st0::N));
}

static void test_shift() {
  std::printf("shifts with SXM\n");
  Rig r(P_shift);
  r.run();
  auto at = [&](uint32_t a) { return r.mem.m[a] | (uint32_t(r.mem.m[a + 1]) << 16); };
  CHECK_EQ(at(0x9200), 0xFFF80000u);       // MOV ACC,#0x8000<<4 sign-extended (SXM=1)
  CHECK_EQ(at(0x9202), 0xFFFF8000u);       // SFR ACC,#4 arithmetic
  CHECK_EQ(r.cpu.regs().acc, 0xFF800000u); // LSL ACC,#8
  CHECK(flag(r.cpu, st0::C));              // last bit shifted out was 1
}

static void test_mpy() {
  std::printf("MPY signed\n");
  Rig r(P_mpy);
  r.mem.m[0x9000] = uint16_t(-3);
  r.mem.m[0x9001] = 1000;
  r.run();
  CHECK_EQ(r.cpu.regs().acc, uint32_t(-3000));
  CHECK_EQ(r.cpu.regs().t(), 0xFFFDu);
}

static void test_rpt_subcu() {
  std::printf("RPT store, RPT SUBCU division\n");
  Rig r(P_rpt_fill);
  r.run();
  for (unsigned i = 0; i < 5; ++i) CHECK_EQ(r.mem.m[0x9100 + i], 0x55u);
  CHECK_EQ(r.mem.m[0x9105], 0u);
  CHECK_EQ(r.cpu.regs().xar[3], 0x9105u);
  Rig d(P_subcu);
  d.mem.m[0x9002] = 7;
  d.run();
  CHECK_EQ(d.cpu.regs().al(), 142u);   // 1000 / 7
  CHECK_EQ(d.cpu.regs().ah(), 6u);     // 1000 % 7
}

static void test_call_banz() {
  std::printf("BANZ loop, LCR/LRETR\n");
  Rig r(P_call_banz);
  r.run();
  CHECK_EQ(r.cpu.regs().acc, 115u);   // 5 x 3 + 100
  CHECK_EQ(r.cpu.regs().sp, 0x400u);
  CHECK_EQ(r.cpu.regs().pc, 0x8009u); // halted after the ESTOP0 at 0x8008
}

static void test_cmp_branch() {
  std::printf("CMP + signed/unsigned branches\n");
  Rig r(P_cmp_branch);
  r.mem.m[0x9000] = uint16_t(-3);
  r.run();
  CHECK_EQ(r.cpu.regs().ah(), 0x11u);   // GT taken, then LO taken
}

static void test_interrupt() {
  std::printf("INT1 with automatic context save, IRET\n");
  Rig r(P_irq);
  r.mem.put32(0x3FFFC2, 0x8005);   // INT1 vector (VMAP=1)
  for (int i = 0; i < 10; ++i) r.cpu.step();
  const uint16_t st0_before = r.cpu.regs().st0;
  r.cpu.raise_int(1);
  CHECK_EQ(r.cpu.regs().ifr, 1u);
  r.cpu.step();   // takes the interrupt
  CHECK_EQ(r.cpu.regs().pc, 0x8005u);
  CHECK_EQ(r.cpu.regs().ifr, 0u);
  CHECK_EQ(r.cpu.regs().ier, 0u);                   // INT1 disabled while in the ISR
  CHECK(r.cpu.regs().st1 & st1::INTM);
  CHECK_EQ(r.cpu.regs().sp, 0x40Fu);                // SP+1, 7 x 32-bit pushes
  CHECK_EQ(r.mem.m[0x40C] | (uint32_t(r.mem.m[0x40D]) << 16), 0x8004u);   // return PC
  CHECK_EQ(r.mem.m[0x402], 7u);                     // ACC (AL)
  for (int i = 0; i < 3; ++i) r.cpu.step();         // MOVB XAR6, MOVB ACC, IRET
  CHECK_EQ(r.cpu.regs().pc, 0x8004u);
  CHECK_EQ(r.cpu.regs().xar[6], 0x42u);
  CHECK_EQ(r.cpu.regs().acc, 7u);
  CHECK_EQ(r.cpu.regs().ier, 1u);
  CHECK_EQ(r.cpu.regs().sp, 0x400u);
  CHECK(!(r.cpu.regs().st1 & st1::INTM));
  CHECK_EQ(r.cpu.regs().st0, st0_before);
}

static void test_itrap() {
  std::printf("illegal instruction trap\n");
  Rig r({0xFFFF});
  r.mem.put32(0x3FFFE6, 0x8100);   // vector 19 ILLEGAL
  r.cpu.step();
  CHECK_EQ(r.cpu.regs().pc, 0x8100u);
  CHECK_EQ(r.mem.m[0x40C] | (uint32_t(r.mem.m[0x40D]) << 16), 0x8000u);   // address of the bad opcode
}

static uint32_t fbits(float x) { uint32_t u; std::memcpy(&u, &x, 4); return u; }

static void test_fpu() {
  std::printf("FPU32: MPYF32/ADDF32/CMPF32/MOVST0/conversions/NEGF32/SUBF32 #imm\n");
  Rig r(P_fpu_basic);
  r.run();
  const auto& g = r.cpu.regs();
  CHECK_EQ(g.rh[2], fbits(4.5f));
  CHECK_EQ(g.rh[3], fbits(7.5f));
  CHECK(!flag(r.cpu, st0::Z) && !flag(r.cpu, st0::N));
  CHECK_EQ(g.rh[4], 8u);
  CHECK_EQ(g.rh[5], 7u);
  CHECK_EQ(g.rh[6], fbits(-7.5f));
  CHECK(g.stf & 0x04);                     // NF from NEGF32 ...UNCF
  CHECK_EQ(g.rh[7], fbits(7.0f));
  CHECK_EQ(r.mem.m[0x9000] | (uint32_t(r.mem.m[0x9001]) << 16), fbits(7.5f));
  CHECK(g.stf & 0x200);                    // RNDF32 set by SETFLG
}

static void test_rptb() {
  std::printf("RPTB repeat block\n");
  Rig r(P_rptb);
  r.run();
  CHECK_EQ(r.cpu.regs().acc, 15u);         // (1 + 2) x 5
}

// ---- debugger (Core::debug_*, the same run control as cortex_m4f) ----
static void go(Rig& r) { r.cpu.run(100000); }   // Core::run returns at once when the debugger halts

static void test_debug() {
  std::printf("debugger: halt, step, breakpoints, step over / out, interrupts, IDLE, ESTOP0\n");
  using HR = Core::HaltReason;
  Rig r(P_dbg);
  r.mem.put32(0x3FFFC2, L_isr);   // INT1 vector (VMAP=1)
  Core& c = r.cpu;
  auto pc = [&] { return c.regs().pc; };
  CHECK(!c.debug_active());
  // a halt requested before reset holds at the entry point
  c.debug_halt();
  CHECK(!c.debug_halted());
  c.reset_to(0x8000);
  c.regs().st1 |= st1::OBJMODE;
  go(r);
  CHECK(c.debug_halted() && c.debug_reason() == HR::Request);
  CHECK_EQ(pc(), 0x8000u);
  CHECK_EQ(c.instructions(), 0u);
  CHECK_EQ(c.debug_halt_count(), 1u);
  CHECK_EQ(c.run(1000), 0u);                // halted: nothing runs, no time passes
  // single steps
  c.debug_step();
  go(r);
  CHECK(c.debug_halted() && c.debug_reason() == HR::Step);
  CHECK_EQ(c.instructions(), 1u);
  c.debug_step(3);
  go(r);
  CHECK_EQ(c.instructions(), 4u);
  CHECK_EQ(pc(), L_call_f);
  // step over a call: g and f run, stop behind the LCR
  c.debug_step_range(pc(), L_rpt, true);
  go(r);
  CHECK_EQ(pc(), L_rpt);
  CHECK_EQ(c.regs().acc, 6u);
  // RPT and its instruction are one step
  c.debug_step();
  go(r);
  CHECK_EQ(pc(), L_after_rpt);
  CHECK_EQ(c.regs().xar[3], 0x9105u);
  // recursion: step over the call inside the first level stops in that level, not a deeper one
  CHECK(c.debug_set_breakpoint(L_down, true));
  c.debug_continue();
  go(r);
  CHECK(c.debug_halted() && c.debug_reason() == HR::Breakpoint);
  CHECK_EQ(pc(), L_down);
  const uint16_t sp = c.regs().sp;
  CHECK(c.debug_set_breakpoint(L_down, false));
  CHECK(c.debug_breakpoints().empty());
  c.debug_step_range(L_down, L_down_ret, true);
  go(r);
  CHECK_EQ(pc(), L_down_ret);
  CHECK_EQ(c.regs().sp, sp);
  CHECK_EQ(c.regs().acc, 6u + 2u);          // the two deeper levels returned
  // step onto and out of IDLE; a halt request while in IDLE
  c.debug_set_breakpoint(L_idle, true);
  c.debug_continue();
  go(r);
  CHECK_EQ(pc(), L_idle);
  c.debug_step();
  go(r);
  CHECK(c.debug_halted() && c.idle());
  CHECK_EQ(pc(), L_after_idle);
  c.debug_step();
  go(r);
  CHECK_EQ(pc(), L_estop);
  CHECK_EQ(c.regs().acc, 0x19u);
  // ESTOP0 is a software breakpoint: continue goes on behind it
  c.debug_continue();
  go(r);
  CHECK(c.debug_halted() && c.debug_reason() == HR::Breakpoint);
  CHECK_EQ(pc(), L_after_estop);
  c.debug_clear_breakpoints();
  c.debug_continue();
  CHECK(!c.debug_active());
  c.run(100);
  CHECK_EQ(pc(), L_spin);
  CHECK_EQ(c.regs().acc, 0x39u);
}

static void test_debug_isr() {
  std::printf("debugger: interrupts during steps, breakpoint table, reset\n");
  using HR = Core::HaltReason;
  Rig r(P_dbg);
  r.mem.put32(0x3FFFC2, L_isr);
  Core& c = r.cpu;
  c.debug_set_breakpoint(L_call_f, true);
  go(r);
  CHECK_EQ(c.regs().pc, L_call_f);
  // step with a pending interrupt: the handler runs inside the step
  c.raise_int(1);
  c.debug_step();
  go(r);
  CHECK_EQ(c.regs().pc, L_f);
  CHECK_EQ(c.regs().xar[6], 0x42u);
  // ... or the step ends at the handler's first instruction, whose breakpoint then is passed once
  c.regs().xar[6] = 0;
  c.raise_int(1);
  c.debug_step(1, false);
  go(r);
  CHECK(c.debug_reason() == HR::Step);
  CHECK_EQ(c.regs().pc, L_isr);
  CHECK_EQ(c.regs().xar[6], 0u);
  c.debug_set_breakpoint(L_f_ret, true);
  c.debug_continue();
  go(r);
  CHECK_EQ(c.regs().pc, L_f_ret);
  // continue from a breakpoint with an interrupt pending: the handler's own breakpoint holds,
  // and the instruction we stood on is not reported twice
  c.debug_set_breakpoint(L_isr, true);
  c.raise_int(1);
  c.debug_continue();
  go(r);
  CHECK_EQ(c.regs().pc, L_isr);
  c.debug_continue();
  go(r);
  CHECK_EQ(c.regs().pc, L_f_ret);           // reached again: a new halt, after the handler
  // step out of f: range = the function, over
  c.debug_step_range(L_f, L_f_end, true);
  go(r);
  CHECK_EQ(c.regs().pc, L_rpt);
  // breakpoints and a running step across a reset
  c.debug_step_range(L_rpt, L_rpt + 1, true);
  c.reset_to(0x8000);
  c.regs().st1 |= st1::OBJMODE;
  go(r);
  CHECK(c.debug_halted() && c.debug_reason() == HR::Step);
  CHECK_EQ(c.regs().pc, 0x8000u);
  c.debug_continue();
  go(r);
  CHECK_EQ(c.regs().pc, L_call_f);
  // table
  c.debug_clear_breakpoints();
  for (unsigned i = 0; i < Core::kMaxBreakpoints; ++i) CHECK(c.debug_set_breakpoint(0x9001 + i, true));
  CHECK(!c.debug_set_breakpoint(0xA000, true));
  CHECK(c.debug_set_breakpoint(0x9001, true));   // already there
}

// The debug loop runs the same program with the same result and cycle count as the normal one.
static void test_debug_same() {
  std::printf("debugger: same result as without it\n");
  Rig a(P_dbg), b(P_dbg);
  b.cpu.debug_set_breakpoint(0x3000, true);     // never reached
  a.cpu.run(200);
  b.cpu.run(200);
  CHECK(a.cpu.idle() && b.cpu.idle());
  CHECK_EQ(a.cpu.cycles(), b.cpu.cycles());
  CHECK_EQ(a.cpu.instructions(), b.cpu.instructions());
  CHECK_EQ(a.cpu.regs().acc, b.cpu.regs().acc);
  CHECK_EQ(a.cpu.regs().pc, b.cpu.regs().pc);
}

int main() {
  test_debug();
  test_debug_isr();
  test_debug_same();
  test_fpu();
  test_rptb();
  test_decode_vectors();
  test_add_overflow();
  test_sub_borrow();
  test_shift();
  test_mpy();
  test_rpt_subcu();
  test_call_banz();
  test_cmp_branch();
  test_interrupt();
  test_itrap();
  std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
