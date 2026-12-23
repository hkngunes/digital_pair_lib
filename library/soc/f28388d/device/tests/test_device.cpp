// SPDX-License-Identifier: Apache-2.0
// F28388D tests for the three cores together (plan step M5): CPU1 boots CPU2 and the CM and
// talks to both over the two IPC channels at the same time (fw_m5.py: TI's SysCtl_setClock /
// SysCtl_setAuxClock / IPC_sendCommand / IPC_readCommand machine code on both C28x cores; the CM
// runs the M4 program fw_cm/main_cm.c, gcc + TI driverlib_cm, unchanged); each core reports on its
// own serial line (CPU1 SCI-A, CPU2 SCI-B by CPUSEL5, CM UART0). Then CPU1 stops CPU2 and runs
// into an IPC time-out. Also: SCI owner selection (CPUSEL5), GPIO core selection (GPxCSEL),
// device reset, flash folders and the sync slice.
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "dt/soc/c2000/loader.hpp"
#include "dt/soc/f28388d/device.hpp"

using namespace dt::soc::f28388d;
using dt::soc::c2000::Chunk;
using dt::soc::c2000::Image;
using dt::soc::c2000::ImageFormat;
using dt::soc::c2000::kPsPerS;
namespace fs = std::filesystem;

static int g_fail = 0, g_pass = 0;
#define CHECK(c)                                                              \
  do {                                                                        \
    if (c) ++g_pass;                                                          \
    else { ++g_fail; std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } \
  } while (0)
static std::string show(const std::string& s) { return "\"" + s + "\""; }
template <class T> static std::string show(const T& v) { char b[32]; std::snprintf(b, sizeof b, "0x%llx", (unsigned long long)v); return b; }
#define CHECK_EQ(a, b)                                                                          \
  do {                                                                                          \
    auto va = (a); auto vb = (b);                                                               \
    if (va == vb) ++g_pass;                                                                     \
    else { ++g_fail; std::printf("  FAIL %s:%d: %s == %s (%s != %s)\n", __FILE__, __LINE__, #a, #b, \
                                 show(va).c_str(), show(vb).c_str()); }                         \
  } while (0)

static const std::vector<uint16_t> kFw1 = {
#include "fw_m5_cpu1.inc"
};
static const std::vector<uint16_t> kFw2 = {
#include "fw_m5_cpu2.inc"
};
static const std::vector<uint8_t> kFwCm = {
#include "../../cpu1_cm/tests/fw_cm.inc"
};
#include "../../cpu1_cm/tests/fw_cm_syms.inc"
#include "../../cpu1/tests/ti_driverlib_code.inc"
#include "../../c28x_dual/tests/ti_ipc_code.inc"

constexpr uint64_t kMs = 1000000000ull;   // ps
constexpr uint32_t IPC = 0x5CE00, IPCCM = 0x5CE40;
constexpr uint32_t CPUSEL5 = 0x5D0E0, CPU2RESCTL = 0x5D122, CMRESCTL = 0x5DC00;
constexpr uint32_t SCIA = 0x7200, SCIB = 0x7210;
constexpr uint32_t GPADIR = 0x7C0A, GPACSEL2 = 0x7C2A, GPADAT = 0x7F00, GPASET = 0x7F02, GPACLEAR = 0x7F04,
                   GPATOGGLE = 0x7F06;
const std::string kSciA = "CPU1: CPU2 yanit verdi\r\nCPU1: CM yanit verdi\r\nCPU1: CPU2 durdu, IPC zaman asimi\r\n"
                          "CPU1: M5 bitti\r\n";
const std::string kSciB = "CPU2: hazir\r\nCPU2: CPU1 komutu dogru\r\n";
const std::string kUart = "CM: hazir\r\nCM: CPU1 komutu dogru\r\nCM: CPU1 yaniti 00007777 dogru\r\n";

static Image c28_image(const std::vector<uint16_t>& fw, bool with_setclock) {
  Image img;
  img.format = ImageFormat::Elf;
  img.chunks.push_back(Chunk{0x080000, fw, ".text"});
  if (with_setclock) img.chunks.push_back(Chunk{kTiCodeBase, kTiCode, ".text:driverlib"});
  img.chunks.push_back(Chunk{kTiIpcBase, kTiIpcCode, ".text:ipc"});
  img.entry = 0x080000;
  img.has_entry = true;
  return img;
}

struct Log {
  std::string sci[4], uart;
  std::vector<dt::obs::Event> ev;
  int count(const std::string& src, const std::string& t) const {
    int n = 0;
    for (auto& e : ev) n += e.source == src && e.type == t;
    return n;
  }
  int count_any(const std::string& t) const {
    int n = 0;
    for (auto& e : ev) n += e.type == t;
    return n;
  }
  int count_kv(const std::string& src, const std::string& t, const std::string& k, const std::string& v) const {
    int n = 0;
    for (auto& e : ev) {
      if (e.source != src || e.type != t) continue;
      auto it = e.data.find(k);
      n += it != e.data.end() && it->second == v;
    }
    return n;
  }
  const dt::obs::Event* find(const std::string& src, const std::string& t) const {
    for (auto& e : ev) if (e.source == src && e.type == t) return &e;
    return nullptr;
  }
};

static F28388dConfig quiet_cfg(uint64_t sync_ps = 1000000) {
  F28388dConfig c;
  c.cpu1.persist_flash = false;
  c.cpu2.persist_flash = false;
  c.sync_ps = sync_ps;
  return c;
}

static void attach(F28388d& d, Log& l) {
  d.cpu1().on_sci_tx = [&l](unsigned i, const dt::soc::c2000::SciFrame& f) { if (i < 4) l.sci[i] += char(f.data); };
  d.cm().on_uart_tx = [&l](const dt::serial::SerialFrame& f) { l.uart += char(f.data); };
  d.set_event_sink([&l](const dt::obs::Event& e) { l.ev.push_back(e); });
}

static void load_all(F28388d& d) {
  CHECK(d.cpu1().load_image(c28_image(kFw1, true)));
  CHECK(d.cpu2().load_image(c28_image(kFw2, false)));
  CHECK(d.cm().load_bytes(0x00200000, kFwCm));
  d.cpu2().reset("power-on");
  d.cpu1().reset("power-on");
}

template <class Dev> static bool wr(Dev& d, uint32_t a, uint16_t v, bool eallow = false) {
  dt::cpu::c28x::Access acc;
  acc.eallow = eallow;
  return d.write16(a, v, acc);
}
template <class Dev> static uint16_t rd(Dev& d, uint32_t a) {
  dt::cpu::c28x::Access acc;
  uint16_t v = 0;
  d.read16(a, v, acc);
  return v;
}
template <class Dev> static uint32_t rd32(Dev& d, uint32_t a) { return rd(d, a) | (uint32_t(rd(d, a + 1)) << 16); }

static bool all_done(F28388d& d) {
  return d.cpu1().peek(0x8000) == 0xC0DE && d.cpu2().peek(0x8000) == 0xC0DE && d.cm().peek32(kCm_res) == 0xC0DE;
}

// ------------------------------------------------------------------ the three cores together
static void check_flow(F28388d& d, const Log& l) {
  Cpu1& c1 = d.cpu1();
  Cpu2& c2 = d.cpu2();
  Cm& cm = d.cm();
  // serial reports, one line per core
  CHECK_EQ(l.sci[0], kSciA);
  CHECK_EQ(l.sci[1], kSciB);
  CHECK_EQ(l.uart, kUart);
  CHECK_EQ(l.sci[2] + l.sci[3], std::string(""));
  // CPU1
  CHECK_EQ(c1.peek(0x8001), uint16_t(1));                 // TI SysCtl_setClock
  CHECK_EQ(c1.peek(0x8002), uint16_t(1));                 // IPC_sendCommand to CPU2
  CHECK_EQ(c1.peek(0x8003), uint16_t(1));                 // IPC_sendCommand to the CM
  CHECK_EQ(c1.peek32(0x8004), 0x5555u);                   // CPU2's response
  CHECK_EQ(c1.peek32(0x8006), 0x5555u);                   // the CM's response
  CHECK_EQ(c1.peek(0x8008), uint16_t(0xC0DE));            // CPU2's end mark in GS0
  CHECK_EQ(c1.peek(0x800C), uint16_t(1));                 // IPC time-out
  const uint32_t waited = c1.peek32(0x800A);
  CHECK(waited >= 20000 && waited < 20200);              // the limit, a few loop rounds over it
  CHECK_EQ(c1.peek(0x800D), uint16_t(0));                 // flag 2 cleared again
  CHECK_EQ(c1.peek(0x800E), uint16_t(0));                 // SCI-B (CPU2's) read 0 on CPU1
  CHECK_EQ(c1.peek(0x8010), uint16_t(1));                 // CPU2's flag 1 interrupted CPU1 once
  CHECK_EQ(c1.peek(0x8030), uint16_t(0x3001));            // the CM's command
  CHECK_EQ(c1.peek32(0x8032), 0x38000u);
  CHECK_EQ(c1.peek(0x8034), uint16_t(4));
  CHECK_EQ(c1.peek(0x8036), uint16_t(1));
  CHECK_EQ(c1.peek(0x8038), uint16_t(0));
  CHECK_EQ(c1.peek(0x803A), uint16_t(1));
  // CPU2
  CHECK_EQ(c2.peek32(0x8010), 0x1001u);
  CHECK_EQ(c2.peek32(0x8012), 0x3A000u);
  CHECK_EQ(c2.peek32(0x8014), 10u);
  CHECK_EQ(c2.peek(0x8016), uint16_t(1));
  CHECK_EQ(c2.peek(0x8018), uint16_t(0));
  CHECK_EQ(c2.peek(0x801A), uint16_t(1));
  CHECK_EQ(c2.peek32(0x801C), 0x5555u);
  CHECK_EQ(c2.peek(0x801E), uint16_t(0));                 // SCI-A (CPU1's) read 0 on CPU2
  // CM (same results as in M4)
  CHECK_EQ(cm.peek32(kCm_res + 4), 0x1001u);
  CHECK_EQ(cm.peek32(kCm_res + 8), 0x20080000u);
  CHECK_EQ(cm.peek32(kCm_res + 12), 10u);
  CHECK_EQ(cm.peek32(kCm_res + 16), 0x5555u);
  CHECK_EQ(cm.peek32(kCm_res + 20), 1u);
  CHECK_EQ(cm.peek32(kCm_res + 24), 1u);
  CHECK_EQ(cm.peek32(kCm_res + 28), 0x7777u);
  CHECK(cm.running());
  // clocks
  CHECK_EQ(c1.clocks().clocks().sysclk_hz, 200e6);
  CHECK_EQ(c2.sysclk_hz(), 200e6);
  CHECK_EQ(cm.clock_hz(), 125e6);
  // CPU2 stopped by CPU1 for the time-out test; the flag towards it is gone again
  CHECK(!d.cpu2_running());
  CHECK(c1.cpu2_held());
  CHECK_EQ(d.shared().ipc.flags(0), 0u);
  CHECK_EQ(d.shared().cm_ipc.flags(0), 0u);
  // GPIO: CPU1's GPIO31 high (CPU2's CLEAR had no effect), CPU2's GPIO34 high (CPU1's CLEAR had none)
  CHECK(c1.gpio().level(31));
  CHECK(c1.gpio().level(34));
  CHECK_EQ(l.count("f28388d_cpu1", "gpio_csel_denied"), 1);
  CHECK_EQ(l.count("f28388d_cpu2", "gpio_csel_denied"), 1);
  CHECK_EQ(l.count_kv("f28388d_cpu1", "gpio_out", "pin", "31"), 1);
  CHECK_EQ(l.count_kv("f28388d_cpu1", "gpio_out", "pin", "34"), 1);
  // SCI owners: SCI-B characters come from CPU2, SCI-A from CPU1; the other core read 0 once each
  CHECK_EQ(l.count_kv("f28388d_cpu1", "sci_tx", "cpu", "cpu2"), int(kSciB.size()));
  CHECK_EQ(l.count_kv("f28388d_cpu1", "sci_tx", "cpu", "cpu1"), int(kSciA.size()));
  CHECK_EQ(l.count("f28388d_cpu1", "periph_owner_denied"), 1);
  CHECK_EQ(l.count("f28388d_cpu2", "periph_owner_denied"), 1);
  CHECK_EQ(l.count("f28388d_cpu1", "periph_owner"), 1);
  // boots and resets: CPU2 released once and held again, the CM released once
  CHECK_EQ(l.count("f28388d_cpu2", "cpu2_boot"), 1);
  CHECK_EQ(l.count("f28388d_cm", "cm_boot"), 1);
  CHECK_EQ(l.count_kv("f28388d_cpu1", "cpu2_reset", "state", "released"), 1);
  CHECK_EQ(l.count_kv("f28388d_cpu1", "cpu2_reset", "state", "held"), 1);
  CHECK_EQ(l.count_kv("f28388d_cpu1", "cm_reset", "state", "released"), 1);
  for (const char* t : {"cpu_illegal", "cpu_unsupported", "cpu_bus_error", "eallow_violation", "unhandled_interrupt",
                        "boot_mode_not_modelled", "ipc_write_denied", "bus_error", "cpu_fault", "ram_write_denied"})
    CHECK_EQ(l.count_any(t), 0);
}

static void test_three_cores() {
  std::printf("three cores: CPU1 boots CPU2 and the CM, both IPC channels at once, serial reports\n");
  // Several sync slices: 100 ns, 1 us (default), 10 us. Same results; the time may differ.
  for (uint64_t ps : {uint64_t(100000), uint64_t(1000000), uint64_t(10000000)}) {
    F28388d d(quiet_cfg(ps));
    Log l;
    attach(d, l);
    load_all(d);
    CHECK(d.cm().state() == Cm::State::Held);
    CHECK(!d.cpu2_running());
    const bool done = d.run_until([&] { return all_done(d); }, 60 * kMs);
    CHECK(done);
    const double t_done = d.now_s();
    d.run_for(3 * kMs);   // the last characters leave the three serial lines
    check_flow(d, l);
    std::printf("  sync %6.2f us: all three done at %.3f ms\n", double(ps) / 1e6, t_done * 1e3);
  }
}

// The two IPC channels are used at the same time: CPU1 sends the CM its command before CPU2
// answers. Watched from outside at 0.1 us slices: the order of the flags.
static void test_overlap() {
  std::printf("both commands are out before either answer\n");
  F28388d d(quiet_cfg(100000));
  Log l;
  attach(d, l);
  load_all(d);
  // wait until CPU1 has set flag 0 towards CPU2 (the command, after IPC_sync)
  CHECK(d.run_until([&] { return d.cpu1().peek(0x8002) == 1; }, 60 * kMs));
  bool both_out = false;
  // until CPU1 has the first response, look at both channels after every slice
  CHECK(d.run_until([&] {
    if ((d.shared().ipc.flags(0) & 1) && (d.shared().cm_ipc.flags(0) & 1)) both_out = true;
    return d.cpu1().peek(0x8004) == 0x5555;
  }, 60 * kMs));
  CHECK(both_out);
  CHECK(d.run_until([&] { return all_done(d); }, 60 * kMs));
}

// ------------------------------------------------------------------ debugger: one core halted
static void test_debug_halt() {
  std::printf("debugger halts one core, the others run on\n");
  F28388d d(quiet_cfg());
  Log l;
  attach(d, l);
  load_all(d);
  // CPU2 is booted and has set its IPC_sync flag 31, before CPU1's command: halt CPU2 there
  CHECK(d.run_until([&] { return (d.shared().ipc.flags(1) >> 31) & 1; }, 60 * kMs));
  d.debug_halt(CoreId::Cpu2);
  CHECK(d.debug_halted(CoreId::Cpu2));
  CHECK(!d.debug_halted(CoreId::Cpu1));
  const uint32_t pc2 = d.cpu2().cpu().regs().pc;
  d.run_for(30 * kMs);
  // the CM side finished on its own; CPU1 still waits for CPU2's answer; CPU2 did not move
  CHECK_EQ(l.uart, kUart);
  CHECK_EQ(d.cpu1().peek(0x803A), uint16_t(1));
  CHECK_EQ(d.cpu1().peek(0x8000), uint16_t(0));
  CHECK_EQ(d.cpu1().peek32(0x8004), 0u);
  CHECK_EQ(d.cpu2().cpu().regs().pc, pc2);
  CHECK_EQ(d.cpu2().peek(0x801A), uint16_t(0));
  // CPU2 runs on: the flow ends as without the halt
  d.debug_continue(CoreId::Cpu2);
  CHECK(!d.debug_halted(CoreId::Cpu2));
  CHECK(d.run_until([&] { return all_done(d); }, 60 * kMs));
  d.run_for(3 * kMs);
  CHECK_EQ(l.sci[0], kSciA);
  CHECK_EQ(l.sci[1], kSciB);
  // CPU1 halted in its IDLE loop: time passes, the CM keeps counting SysTick, CPU1 stays
  d.debug_halt(CoreId::Cpu1);
  CHECK(d.debug_halted(CoreId::Cpu1));
  const uint32_t pc1 = d.cpu1().cpu().regs().pc;
  const uint32_t t0 = d.cm().peek32(kCm_res + 32);
  d.run_for(5 * kMs);
  CHECK_EQ(d.cpu1().cpu().regs().pc, pc1);
  CHECK(d.cm().peek32(kCm_res + 32) - t0 >= 4);
  d.debug_continue(CoreId::Cpu1);
  d.run_for(1 * kMs);
  CHECK(!d.cpu1().stopped());
  // the CM halted: its SysTick count stops, CPU1 runs on
  d.debug_halt(CoreId::Cm);
  d.run_for(1 * kMs);
  CHECK(d.debug_halted(CoreId::Cm));
  const uint32_t t1 = d.cm().peek32(kCm_res + 32);
  d.run_for(5 * kMs);
  CHECK_EQ(d.cm().peek32(kCm_res + 32), t1);
  d.debug_continue(CoreId::Cm);
  d.run_for(5 * kMs);
  CHECK(d.cm().peek32(kCm_res + 32) - t1 >= 4);
  CHECK(!d.debug_halted(CoreId::Cm));
}

// ------------------------------------------------------------------ debugger: steps, breakpoints
static void test_debug_step() {
  std::printf("debugger: breakpoints and steps on each core, on_debug_halt\n");
  using HR = dt::cpu::c28x::Core::HaltReason;
  using HM = dt::cpu::cortex_m4f::Core::HaltReason;
  F28388d d(quiet_cfg());
  Log l;
  attach(d, l);
  d.debug_halt(CoreId::Cpu1);                               // before power on: stops at the entry point
  load_all(d);
  auto& k1 = d.cpu1().cpu();
  auto& k2 = d.cpu2().cpu();
  auto& km = d.cm().core();
  k2.debug_set_breakpoint(0x080000, true);                  // CPU2 still in reset
  // Every halt calls the hook at that instruction; the device stands still meanwhile, and a
  // core resumed inside goes on in the same slice.
  struct Halt { CoreId c; uint64_t t, t1; uint32_t pc; };
  std::vector<Halt> halts;
  unsigned steps2 = 0, stepsm = 0;
  uint64_t n1 = 0, n2 = 0, nm = 0;
  d.on_debug_halt = [&](CoreId c, uint64_t t) {
    halts.push_back({c, t, d.cpu1().now_ps(), c == CoreId::Cm ? km.r(15) : (c == CoreId::Cpu1 ? k1 : k2).regs().pc});
    if (c == CoreId::Cpu1) {
      CHECK_EQ(k1.instructions(), n1);
      ++n1;
      if (n1 <= 5) k1.debug_step();
      else k1.debug_continue();
    } else if (c == CoreId::Cpu2) {
      CHECK(k2.debug_reason() == (steps2 ? HR::Step : HR::Breakpoint));
      if (steps2) CHECK_EQ(k2.instructions(), n2 + 1);
      n2 = k2.instructions();
      if (++steps2 <= 20) k2.debug_step();
      else { k2.debug_clear_breakpoints(); k2.debug_continue(); }
    } else {
      CHECK(km.debug_reason() == (stepsm ? HM::Step : HM::Request));
      if (stepsm) CHECK_EQ(km.instruction_count(), nm + 1);
      nm = km.instruction_count();
      if (++stepsm <= 20) km.debug_step(1, false);
      else km.debug_continue();
    }
  };
  CHECK(d.run_until([&] { return steps2 > 20; }, 60 * kMs));
  CHECK_EQ(n1, uint64_t(6));
  CHECK_EQ(halts[0].pc, 0x080000u);
  size_t first2 = 0;
  while (first2 < halts.size() && halts[first2].c != CoreId::Cpu2) ++first2;
  CHECK_EQ(first2, size_t(6));
  CHECK_EQ(halts[first2].pc, 0x080000u);
  for (size_t i = first2 + 1; i < halts.size(); ++i) {
    CHECK(halts[i].t > halts[i - 1].t);                     // time passes by the instruction only
    CHECK(halts[i].t - halts[i - 1].t < 1000000ull);
    CHECK(halts[i].t1 >= halts[i].t && halts[i].t1 - halts[i].t <= d.sync_ps() + 100000);   // CPU1 at most a slice ahead
  }
  CHECK(!k1.debug_active() && !k2.debug_active());
  // the CM while it runs
  CHECK(d.run_until([&] { return d.cm().running(); }, 60 * kMs));
  d.run_for(kMs / 2);
  d.debug_halt(CoreId::Cm);
  d.run_for(5 * kMs);
  CHECK_EQ(stepsm, 21u);
  CHECK(!km.debug_active());
  // the whole flow ends as without the debugger
  CHECK(d.run_until([&] { return all_done(d); }, 60 * kMs));
  d.run_for(3 * kMs);
  CHECK_EQ(l.sci[0], kSciA);
  CHECK_EQ(l.sci[1], kSciB);
  CHECK_EQ(l.uart, kUart);
  // a halt nobody resumes: the hook is called once, time passes, the others run on
  const size_t n = halts.size();
  d.on_debug_halt = [&](CoreId, uint64_t) { halts.push_back({}); };
  d.debug_halt(CoreId::Cpu2);
  d.run_for(2 * kMs);
  CHECK_EQ(halts.size(), n + 1);
  d.debug_halt(CoreId::Cpu1, /*notify*/ false);
  d.run_for(2 * kMs);
  CHECK_EQ(halts.size(), n + 1);
  // a reset keeps the halt and the breakpoints: CPU1 stands at its entry point
  d.cpu1().reset("XRS");
  d.run_for(kMs);
  CHECK(d.debug_halted(CoreId::Cpu1));
  CHECK_EQ(k1.regs().pc, 0x080000u);
}

// ------------------------------------------------------------------ CPUSEL5: SCI owner
static void idle_cores(F28388d& d) {
  Image img;
  img.chunks.push_back(Chunk{0x080000, {0x6F00}, ".text"});   // SB $,UNC
  d.cpu1().load_image(img);
  d.cpu2().load_image(img);
  d.cpu1().reset("power-on");
  d.cpu1().poke(0x7029, 0x0068);
  wr(d.cpu1(), CPU2RESCTL, 0, true);                          // CPU2 out of reset (no boot mode: waits)
  wr(d.cpu1(), CPU2RESCTL + 1, 0xA5A5, true);
  d.run_for(10 * 1000000ull);
}

static void test_cpusel() {
  std::printf("CPUSEL5: SCI A-D owner, interrupts to the owner's PIE\n");
  F28388d d(quiet_cfg());
  Log l;
  attach(d, l);
  idle_cores(d);
  Cpu1& c1 = d.cpu1();
  Cpu2& c2 = d.cpu2();
  CHECK(d.cpu2_running());
  // after reset CPU1 owns every SCI
  CHECK_EQ(rd32(c1, CPUSEL5), 0u);
  CHECK(wr(c1, SCIB + 0, 0x0007));
  CHECK_EQ(rd(c1, SCIB + 0), uint16_t(0x0007));
  CHECK_EQ(rd(c2, SCIB + 0), uint16_t(0));                  // not CPU2's: reads 0
  CHECK(wr(c2, SCIB + 0, 0x0005));                          // ... and a write has no effect
  CHECK_EQ(rd(c1, SCIB + 0), uint16_t(0x0007));
  CHECK_EQ(l.count("f28388d_cpu2", "periph_owner_denied"), 1);
  // CPUSEL5 needs EALLOW
  CHECK(wr(c1, CPUSEL5, 0x0002));
  CHECK_EQ(rd32(c1, CPUSEL5), 0u);
  CHECK_EQ(l.count("f28388d_cpu1", "eallow_violation"), 1);
  // SCI-B to CPU2 (SysCtl_selectCPUForPeripheral(SYSCTL_CPUSEL5_SCI, 2, SYSCTL_CPUSEL_CPU2))
  CHECK(wr(c1, CPUSEL5, 0x0002, true));
  CHECK(wr(c1, CPUSEL5 + 1, 0x0000, true));
  CHECK_EQ(rd32(c1, CPUSEL5), 2u);
  CHECK_EQ(d.shared().sci_owner(1), 1u);
  CHECK_EQ(rd(c2, SCIB + 0), uint16_t(0x0007));             // the same SCI, now CPU2's
  CHECK_EQ(rd(c1, SCIB + 0), uint16_t(0));
  CHECK(wr(c2, SCIB + 0, 0x0005));
  CHECK_EQ(c1.peek(SCIB + 0), uint16_t(0x0005));            // debugger view: CPU2's write arrived
  CHECK_EQ(rd(c1, SCIA + 0), uint16_t(0));                  // SCI-A still CPU1's (reset value 0)
  CHECK(wr(c1, SCIA + 0, 0x0007));
  CHECK_EQ(rd(c1, SCIA + 0), uint16_t(0x0007));
  // SCI-B TX interrupt (SCICTL2.TXINTENA, buffer empty, out of reset) -> INT9.4 on CPU2 only
  CHECK(wr(c2, SCIB + 1, 0x0023));                          // SCICTL1: TXENA | RXENA | SWRESET
  CHECK(wr(c2, SCIB + 4, 0x0001));                          // SCICTL2: TXINTENA
  d.run_for(2 * 1000000ull);
  CHECK_EQ(rd(c2, 0x0CF3) & 0x8u, 0x8u);                    // CPU2 PIEIFR9.4
  CHECK_EQ(rd(c1, 0x0CF3) & 0x8u, 0u);                      // not on CPU1
  // SCI-A TX interrupt stays on CPU1 (INT9.2)
  CHECK(wr(c1, SCIA + 1, 0x0023));
  CHECK(wr(c1, SCIA + 4, 0x0001));
  d.run_for(2 * 1000000ull);
  CHECK_EQ(rd(c1, 0x0CF3) & 0x2u, 0x2u);
  CHECK_EQ(rd(c2, 0x0CF3) & 0x2u, 0u);
  // CPU2's DEVCFG CPUSEL5 write has no effect on the owner (DEVCFG belongs to CPU1)
  CHECK(wr(c2, CPUSEL5, 0x0000, true));
  CHECK_EQ(d.shared().sci_owner(1), 1u);
  // a character from outside on SCI-B is received by CPU2's view
  CHECK(wr(c2, SCIB + 0, 0x0007));                          // 8 data bits again
  dt::soc::c2000::SciFrame f;
  f.data = 'x';
  c1.sci_receive(1, f);
  CHECK_EQ(rd(c2, SCIB + 7) & 0xFFu, uint16_t('x'));        // SCIRXBUF
  // device reset: CPU1 owns every SCI again
  c1.reset("XRS");
  CHECK_EQ(d.shared().cpusel5, uint16_t(0));
  CHECK_EQ(rd32(c1, CPUSEL5), 0u);
  CHECK(!d.cpu2_running());
}

// ------------------------------------------------------------------ GPxCSEL: GPIO pin owner
static void test_gpxcsel() {
  std::printf("GPxCSEL: which core drives a GPIO pin\n");
  F28388d d(quiet_cfg());
  Log l;
  attach(d, l);
  idle_cores(d);
  Cpu1& c1 = d.cpu1();
  Cpu2& c2 = d.cpu2();
  Gpio& g = c1.gpio();
  CHECK(wr(c1, GPADIR, 0x7F00, true));                       // GPIO8..14 outputs
  // reset: every pin is CPU1's
  CHECK(wr(c1, GPASET, 0x0400));                             // GPIO10
  CHECK(g.level(10));
  CHECK(wr(c2, GPACLEAR, 0x0400));                           // CPU2: no effect
  CHECK(g.level(10));
  CHECK_EQ(l.count("f28388d_cpu2", "gpio_csel_denied"), 1);
  // GPIO10 -> CPU2 (GPACSEL2 = GPIO8..15, nibble 2), GPIO12 -> CPU1.CLA1, GPIO13 -> CM
  CHECK(wr(c1, GPACSEL2, 0x0200, true));
  CHECK(wr(c1, GPACSEL2 + 1, 0x0041, true));                 // GPIO12 = 1, GPIO13 = 4
  CHECK_EQ(gpio_csel(g, 10), 2u);
  CHECK_EQ(gpio_csel(g, 12), 1u);
  CHECK_EQ(gpio_csel(g, 13), 4u);
  CHECK_EQ(d.shared().gpio_core(10), 2u);
  CHECK(wr(c2, GPACLEAR, 0x0400));                           // now CPU2's
  CHECK(!g.level(10));
  CHECK(wr(c1, GPASET, 0x0500));                             // CPU1: GPIO8 yes, GPIO10 no
  CHECK(g.level(8));
  CHECK(!g.level(10));
  CHECK_EQ(l.count("f28388d_cpu1", "gpio_csel_denied"), 1);
  CHECK(wr(c2, GPATOGGLE, 0x0500));                          // CPU2: GPIO10 toggles, GPIO8 not
  CHECK(g.level(10));
  CHECK(g.level(8));
  // GPxDAT: each core changes only its own pins
  CHECK(wr(c2, GPADAT, 0x0000));                             // GPIO10 low, GPIO8 stays high
  CHECK(!g.level(10));
  CHECK(g.level(8));
  CHECK(wr(c1, GPADAT, 0x0400));                             // GPIO8 low (CPU1), GPIO10 stays low
  CHECK(!g.level(8));
  CHECK(!g.level(10));
  // CLA and CM pins: neither C28x core drives them (no CLA, no CM GPIO path in the model)
  CHECK(wr(c1, GPASET, 0x3000));
  CHECK(wr(c2, GPASET, 0x3000));
  CHECK(!g.level(12));
  CHECK(!g.level(13));
  // both cores read the same pin levels
  CHECK(wr(c2, GPASET, 0x0400));
  CHECK_EQ(rd(c1, GPADAT), rd(c2, GPADAT));
  CHECK_EQ(rd(c2, GPADAT) & 0x0400u, 0x0400u);
  CHECK_EQ(rd(c2, 0x7F80), rd(c1, 0x7F80));                 // GPADAT_R
  // CPU2's GPIO control frame keeps what is written, the pins do not change
  CHECK(wr(c2, GPADIR, 0x0000, true));
  CHECK(g.output_enabled(10));
  // device reset: every pin CPU1's again
  c1.reset("XRS");
  CHECK_EQ(gpio_csel(g, 10), 0u);
}

// ------------------------------------------------------------------ reset, flash folders, power_on
static void write_bytes(const fs::path& p, const std::vector<uint8_t>& b) {
  std::ofstream f(p, std::ios::binary);
  f.write(reinterpret_cast<const char*>(b.data()), std::streamsize(b.size()));
}

static void test_folders_and_reset() {
  std::printf("flash folders cpu1/ cpu2/ cm/, power_on, device reset holds CPU2 and the CM\n");
  const fs::path dir = fs::temp_directory_path() / "dt_f28388d_device_test";
  fs::remove_all(dir);
  for (const char* s : {"cpu1", "cpu2", "cm"}) fs::create_directories(dir / s);
  write_bytes(dir / "cpu1" / "fw.out", dt::soc::c2000::write_elf(c28_image(kFw1, true)));
  write_bytes(dir / "cpu2" / "fw.out", dt::soc::c2000::write_elf(c28_image(kFw2, false)));
  write_bytes(dir / "cm" / "fw_cm.bin", kFwCm);
  {
    // no folders: CPU1 has no firmware
    F28388d d(quiet_cfg());
    PowerOnReport r;
    CHECK(!d.power_on(&r));
    CHECK(!r.cpu1.empty());
  }
  F28388dConfig c = quiet_cfg();
  c.cpu1.flash_dir = (dir / "cpu1").string();
  c.cpu2.flash_dir = (dir / "cpu2").string();
  c.cm.flash_dir = (dir / "cm").string();
  F28388d d(c);
  Log l;
  attach(d, l);
  PowerOnReport r;
  CHECK(d.power_on(&r));
  CHECK_EQ(r.cpu1, std::string(""));
  CHECK_EQ(r.cpu2, std::string(""));
  CHECK_EQ(r.cm, std::string(""));
  CHECK(d.run_until([&] { return all_done(d); }, 60 * kMs));
  d.run_for(3 * kMs);
  CHECK_EQ(l.sci[0], kSciA);
  CHECK_EQ(l.sci[1], kSciB);
  CHECK_EQ(l.uart, kUart);
  // XRS of CPU1: CPU2 and the CM back in reset, IPC and owner selection cleared, the flow runs again
  d.cpu1().reset("XRS");
  CHECK(d.cm().state() == Cm::State::Held);
  CHECK(!d.cpu2_running());
  CHECK_EQ(rd(d.cpu1(), CMRESCTL) & 3u, 1u);
  CHECK_EQ(rd(d.cpu1(), CPU2RESCTL) & 1u, 1u);
  CHECK_EQ(rd32(d.cpu1(), IPC + 0x22), 0u);
  CHECK_EQ(rd32(d.cpu1(), IPCCM + 0x22), 0u);
  CHECK_EQ(d.shared().cpusel5, uint16_t(0));
  d.cpu1().poke(0x8000, 0);   // RAM keeps its contents over a reset: clear the end marks
  d.cpu2().poke(0x8000, 0);
  d.cm().poke32(kCm_res, 0);
  for (auto& s : l.sci) s.clear();
  l.uart.clear();
  CHECK(d.run_until([&] { return all_done(d); }, 60 * kMs));
  d.run_for(3 * kMs);
  CHECK_EQ(l.sci[0], kSciA);
  CHECK_EQ(l.sci[1], kSciB);
  CHECK_EQ(l.uart, kUart);
  fs::remove_all(dir);
}

int main() {
  test_three_cores();
  test_overlap();
  test_debug_halt();
  test_debug_step();
  test_cpusel();
  test_gpxcsel();
  test_folders_and_reset();
  std::printf("%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
