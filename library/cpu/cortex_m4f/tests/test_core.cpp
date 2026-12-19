// Unit tests for the Cortex-M4F core (no SystemC).
//  1. Golden programs: ELFs whose expected console output was produced by the
//     reference (QEMU mps2-an386, Cortex-M4F). Covers: 60 random instruction
//     blocks (integer, DSP, FPU incl. flags and rounding modes), exception /
//     NVIC / SysTick / MPU / fault / lazy-FP scenarios, newlib C program.
//  2. Directed tests through the C++ API: reset, IRQ level semantics, WFI,
//     SysTick reference clock, lockup, BKPT without debugger, XN fetch, NOCP,
//     SYSRESETREQ, bit-band, debug access, debugger run control (halt/step/breakpoints).
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

#include "dt/cpu/cortex_m4f/core.hpp"
#include "flat_memory.hpp"
#include "mini_test.hpp"

using namespace dt::cpu::cortex_m4f;
using test::FlatMemory;

static std::string slurp(const std::string& p) {
  std::ifstream f(p); std::stringstream s; s << f.rdbuf(); return s.str();
}

// Runs an ELF with semihosting; returns console output.
static std::string run_elf(const std::string& path, int* exit_code = nullptr, uint64_t max_cycles = 50'000'000) {
  FlatMemory mem;
  mem.add(0x00000000, 1u << 20, true, "code");
  mem.add(0x20000000, 256u << 10, true, "sram");
  if (!mem.load_elf(path)) { std::printf("  cannot load %s\n", path.c_str()); ++mt::failures(); return {}; }
  Config cfg; cfg.semihosting = true;
  Core core(cfg, mem);
  std::string out;
  int code = -99;
  core.on_semihost_write = [&](const std::string& s) { out += s; };
  core.on_semihost_exit = [&](int c) { code = c; };
  core.reset();
  while ((core.state() == State::Running || core.state() == State::Sleeping) && core.cycle_count() < max_cycles) {
    if (core.state() == State::Sleeping) {
      const uint64_t c = core.cycles_until_timer_event();
      if (c == UINT64_MAX) break;
      core.advance_idle(c);
    } else {
      core.run(100000);
    }
  }
  if (exit_code) *exit_code = code;
  return out;
}

static void golden(const std::string& name) {
  int code = 0;
  const std::string got = run_elf("golden/" + name + ".elf", &code);
  const std::string want = slurp("golden/" + name + ".qemu.txt");
  if (got != want) {
    ++mt::failures();
    std::printf("  %s: output differs from reference\n--- reference\n%s--- model\n%s", name.c_str(), want.c_str(), got.c_str());
  }
  CHECK_EQ(code, 0);
}

TEST(golden_random_instruction_blocks) { for (int i = 0; i < 60; ++i) golden("rand" + std::to_string(i)); }
TEST(golden_exceptions_nvic_systick_mpu_fp) { golden("exc_test"); }
TEST(golden_vtor_priorities_nmi_wfi) { golden("exc_test2"); }
TEST(golden_newlib_c_program) { golden("newlib_test"); }

// ---- directed tests -------------------------------------------------------------
// Minimal image builder: vector table at 0, code at 0x100, stack top 0x20001000.
struct Img {
  FlatMemory mem;
  uint32_t pc = 0x100;
  Img() {
    mem.add(0x00000000, 0x10000, true, "code");
    mem.add(0x20000000, 0x10000, true, "sram");
    mem.poke32(0, 0x20001000);
    mem.poke32(4, 0x101);
    for (unsigned v = 2; v < 64; ++v) mem.poke32(4 * v, 0x801);   // default: handler at 0x800 (B .)
    mem.poke16(0x800, 0xE7FE);
  }
  Img& h(uint16_t x) { mem.poke16(pc, x); pc += 2; return *this; }
  Img& w(uint16_t a, uint16_t b) { return h(a).h(b); }
  void vec(unsigned n, uint32_t addr) { mem.poke32(4 * n, addr | 1); }
};

TEST(reset_loads_sp_pc_and_reset_values) {
  Img im; im.h(0xE7FE);
  Core c(Config{}, im.mem);
  CHECK(c.state() == State::Halted);
  c.reset();
  CHECK_EQ(c.r(13), 0x20001000u);
  CHECK_EQ(c.r(15), 0x100u);
  CHECK_EQ(c.xpsr(), 0x01000000u);              // T bit
  uint32_t v;
  CHECK(c.debug_read(0xE000ED00, 4, v)); CHECK_EQ(v, 0x410FC241u);   // CPUID
  CHECK(c.debug_read(0xE000E004, 4, v)); CHECK_EQ(v, 4u);            // ICTR: 139 IRQs -> 5 words
  CHECK(c.debug_read(0xE000ED14, 4, v)); CHECK_EQ(v, 0x200u);        // CCR STKALIGN
  CHECK(c.debug_read(0xE000EF34, 4, v)); CHECK_EQ(v, 0xC0000000u);   // FPCCR ASPEN|LSPEN
  CHECK(c.debug_read(0xE000ED90, 4, v)); CHECK_EQ(v, 0x800u);        // MPU 8 regions
}

TEST(level_irq_repends_after_return_and_icpr_ignored_while_asserted) {
  Img im;
  // main: enable IRQ0 via ISER (r0=0xE000E100, r1=1), then loop
  im.w(0xF24E, 0x1000);   // movw r0, #0xE100
  im.w(0xF2CE, 0x0000);   // movt r0, #0xE000
  im.h(0x2101);           // movs r1, #1
  im.h(0x6001);           // str r1, [r0]
  im.h(0xE7FE);           // b .
  im.vec(16, 0x200);
  im.pc = 0x200; im.h(0x4770);   // IRQ0 handler: bx lr
  Core c(Config{}, im.mem);
  c.reset();
  c.run(20);
  c.set_irq(0, true);
  int entries = 0;
  c.event_sink = [&](const dt::obs::Event& e) { if (e.type == "cpu_exception" && e.data.at("event") == "entry") ++entries; };
  c.run(200);
  CHECK(entries >= 3);                          // level held: taken again after each return
  c.set_irq(0, false);
  c.run(100);
  const int after = entries;
  c.run(200);
  CHECK_EQ(entries, after);                     // released: no more entries
  // ICPR while asserted and not active keeps it pending
  c.set_irq(0, true);
  uint32_t v;
  c.debug_write(0xE000E180, 4, 1);             // disable IRQ0 so it stays pending
  c.run(50);
  c.debug_write(0xE000E280, 4, 1);             // ICPR
  c.debug_read(0xE000E200, 4, v);
  CHECK_EQ(v & 1, 1u);
  c.set_irq(0, false);
  c.debug_write(0xE000E280, 4, 1);
  c.debug_read(0xE000E200, 4, v);
  CHECK_EQ(v & 1, 0u);
}

TEST(wfi_sleeps_until_irq) {
  Img im;
  im.w(0xF24E, 0x1000).w(0xF2CE, 0x0000).h(0x2101).h(0x6001);   // enable IRQ0
  im.h(0xBF30);           // wfi
  im.h(0x2205);           // movs r2, #5
  im.h(0xE7FE);
  im.vec(16, 0x200);
  im.pc = 0x200; im.h(0x2307).h(0x4770);   // movs r3,#7; bx lr
  Core c(Config{}, im.mem);
  c.reset();
  c.run(100);
  CHECK(c.state() == State::Sleeping);
  CHECK_EQ(c.r(2), 0u);
  CHECK_EQ(c.cycles_until_timer_event(), UINT64_MAX);
  int entries = 0;
  c.event_sink = [&](const dt::obs::Event& e) { if (e.type == "cpu_exception" && e.data.at("event") == "entry") ++entries; };
  c.set_irq(0, true);                           // pulse (rising edge latched, convention I2)
  c.set_irq(0, false);
  CHECK(c.state() == State::Running);
  c.run(100);
  CHECK_EQ(entries, 1);                         // handler ran once (r3 change is undone by unstacking)
  CHECK_EQ(c.r(2), 5u);                         // execution resumed after WFI
}

TEST(systick_reference_clock_and_countflag) {
  Img im; im.h(0xE7FE);
  Config cfg; cfg.systick_ref_hz = 4e6;
  Core c(cfg, im.mem);
  c.set_cpu_hz(16e6);                           // 16 MHz core, ref = PIOSC/4 = 4 MHz -> 1 tick per 4 cycles
  c.reset();
  c.debug_write(0xE000E014, 4, 99);             // RELOAD
  c.debug_write(0xE000E018, 4, 0);
  c.debug_write(0xE000E010, 4, 1);              // ENABLE, CLKSOURCE=0, no TICKINT
  c.run(4);                                     // first tick loads RELOAD
  uint32_t v;
  c.debug_read(0xE000E018, 4, v); CHECK_EQ(v, 99u);
  c.run(400);
  c.debug_read(0xE000E010, 4, v); CHECK_EQ(v & 0x10000, 0x10000u);   // COUNTFLAG (debug read: not cleared)
  // A normal (core) read clears COUNTFLAG
  c.debug_read(0xE000E010, 4, v); CHECK_EQ(v & 0x10000, 0x10000u);
  c.debug_write(0xE000E010, 4, 7);              // processor clock + interrupt
  c.debug_write(0xE000E018, 4, 0);
  CHECK(c.cycles_until_timer_event() == 100u);
}

TEST(fault_in_hardfault_locks_up) {
  Img im;
  im.h(0xDE00);                                 // udf -> HardFault (UsageFault disabled)
  im.vec(3, 0x200);
  im.pc = 0x200; im.h(0xDE01);                  // udf in HardFault -> lockup
  Core c(Config{}, im.mem);
  std::string last;
  c.event_sink = [&](const dt::obs::Event& e) { last = e.type; };
  c.reset();
  c.run(100);
  CHECK(c.state() == State::Lockup);
  CHECK(last == "cpu_lockup");
  uint32_t hfsr; c.debug_read(0xE000ED2C, 4, hfsr);
  CHECK_EQ(hfsr, 0x40000000u);                  // FORCED
}

TEST(bkpt_without_debugger_is_hardfault) {
  Img im; im.h(0xBE05).h(0xE7FE);
  im.vec(3, 0x200); im.pc = 0x200; im.h(0xE7FE);
  Core c(Config{}, im.mem);                     // semihosting off
  c.reset();
  c.run(30);
  CHECK_EQ(c.current_exception(), 3u);
  uint32_t hfsr; c.debug_read(0xE000ED2C, 4, hfsr);
  CHECK_EQ(hfsr & 0x80000000u, 0x80000000u);    // DEBUGEVT
}

TEST(execute_from_xn_region_is_memmanage) {
  Img im;
  im.mem.add(0x40000000, 0x100, true, "periph");
  im.w(0xF04F, 0x4080);                         // mov.w r0, #0x40000000
  im.h(0xF040).h(0x0001);                       // orr r0, r0, #1
  im.h(0x4700);                                 // bx r0
  im.vec(3, 0x200); im.pc = 0x200; im.h(0xE7FE);
  Core c(Config{}, im.mem);
  c.reset();
  c.run(50);
  CHECK_EQ(c.current_exception(), 3u);          // MemManage disabled -> HardFault
  uint32_t cfsr; c.debug_read(0xE000ED28, 4, cfsr);
  CHECK_EQ(cfsr & 1, 1u);                       // IACCVIOL
}

TEST(fpu_disabled_is_nocp) {
  Img im;
  im.w(0xEE30, 0x0A01);                         // vadd.f32 s0, s0, s2
  im.vec(3, 0x200); im.pc = 0x200; im.h(0xE7FE);
  Core c(Config{}, im.mem);
  c.reset();
  c.run(30);
  uint32_t cfsr; c.debug_read(0xE000ED28, 4, cfsr);
  CHECK_EQ(cfsr, 1u << 19);                     // NOCP (CPACR not set at reset)
}

TEST(sysresetreq_callback) {
  Img im;
  im.w(0xF64E, 0x500C);                         // movw r0, #0xED0C
  im.w(0xF2CE, 0x0000);                         // movt r0, #0xE000
  im.w(0xF240, 0x0104);                         // movw r1, #4
  im.w(0xF2C0, 0x51FA);                         // movt r1, #0x05FA
  im.h(0x6001).h(0xE7FE);                       // str r1,[r0]; b .
  Core c(Config{}, im.mem);
  int n = 0;
  c.on_sysresetreq = [&] { ++n; };
  c.reset();
  c.run(30);
  CHECK_EQ(n, 1);
}

TEST(bitband_peripheral_alias_and_debug_access) {
  Img im; im.h(0xE7FE);
  im.mem.add(0x40000000, 0x1000, true, "periph");
  Core c(Config{}, im.mem);
  c.reset();
  CHECK(c.debug_write(0x42000000 + 0x10 * 32 + 5 * 4, 4, 1));   // bit 5 of byte 0x40000010
  CHECK_EQ(im.mem.peek32(0x40000010), 0x20u);
  uint32_t v;
  CHECK(c.debug_read(0x42000000 + 0x10 * 32 + 5 * 4, 4, v)); CHECK_EQ(v, 1u);
  CHECK(!c.debug_read(0x30000000, 4, v));       // unmapped -> bus error
}

TEST(dsp_and_q_flag_examples) {
  Img im;
  // r0 = 0x7FFFFFFF, r1 = 1, qadd r2, r0, r1 -> 0x7FFFFFFF and Q set
  im.w(0xF06F, 0x4000);                         // mvn r0, #0x80000000
  im.h(0x2101);                                 // movs r1, #1
  im.w(0xFA81, 0xF280);                         // qadd r2, r0, r1
  im.h(0xE7FE);
  Core c(Config{}, im.mem);
  c.reset();
  c.run(10);
  CHECK_EQ(c.r(2), 0x7FFFFFFFu);
  CHECK_EQ(c.xpsr() & 0x08000000u, 0x08000000u);
}

// Debugger run control (core.hpp "debugger", added 2026-12-19).
TEST(debugger_halt_step_breakpoint_range) {
  Img im;
  im.h(0x2001);              // 0x100 movs r0,#1
  im.w(0xF000, 0xF87D);      // 0x102 bl 0x200
  im.h(0x2002);              // 0x106 movs r0,#2
  im.w(0xF000, 0xF87A);      // 0x108 bl 0x200
  im.h(0x2003);              // 0x10c movs r0,#3
  im.h(0xE7FE);              // 0x10e b .
  im.pc = 0x200; im.h(0x2109).h(0x3101).h(0x4770);   // movs r1,#9; adds r1,#1; bx lr
  Core c(Config{}, im.mem);
  c.debug_halt();            // requested before reset: stops at the reset vector
  c.reset();
  CHECK_EQ(c.run(1000), 0u);
  CHECK(c.debug_halted());
  CHECK_EQ(c.r(15), 0x100u);
  CHECK(c.debug_reason() == Core::HaltReason::Request);
  CHECK_EQ(c.debug_halt_count(), 1u);
  c.debug_step(1);           // one instruction
  c.run(1000);
  CHECK(c.debug_halted() && c.debug_reason() == Core::HaltReason::Step);
  CHECK_EQ(c.r(15), 0x102u);
  CHECK_EQ(c.r(0), 1u);
  c.debug_step_range(0x102, 0x106, true);   // step over the call
  c.run(1000);
  CHECK_EQ(c.r(15), 0x106u);
  CHECK_EQ(c.r(1), 10u);
  CHECK(c.debug_set_breakpoint(0x200, true));
  c.debug_continue();
  c.run(1000);
  CHECK(c.debug_halted() && c.debug_reason() == Core::HaltReason::Breakpoint);
  CHECK_EQ(c.r(15), 0x200u);
  CHECK_EQ(c.r(0), 2u);
  c.debug_clear_breakpoints();
  c.debug_step_range(0x200, 0x206, false);  // step out of the function (into = stop where it returns)
  c.run(1000);
  CHECK_EQ(c.r(15), 0x10Cu);
  c.set_r(15, 0x108);        // the same call again: LR already holds its return address
  c.debug_step_range(0x108, 0x10C, true);
  c.run(1000);
  CHECK_EQ(c.r(15), 0x10Cu);  // stepped over, not stopped inside the callee
  c.debug_continue();
  c.run(1000);
  CHECK(!c.debug_halted());
  CHECK_EQ(c.r(0), 3u);
  CHECK_EQ(c.debug_halt_count(), 6u);
}

int main() { return mt::run_all(); }
