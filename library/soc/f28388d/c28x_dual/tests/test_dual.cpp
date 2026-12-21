// SPDX-License-Identifier: Apache-2.0
// F28388D CPU1 + CPU2 tests (plan step M3): IPC registers seen from both cores, IPC
// interrupts, GS RAM ownership, message RAM directions, CPU2 reset control and boot ROM
// modes, and the ipc_ex1_basic flow (fw_dual.py) with TI's own IPC_sendCommand /
// IPC_readCommand and SysCtl_setClock machine code: CPU1 boots CPU2 from its flash, they
// synchronise with IPC flag 31 and exchange a command and a reply. Same result for several
// sync slices; a device reset starts it all again.
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "dt/soc/f28388d/c28x_dual.hpp"

using namespace dt::soc::f28388d;
using dt::soc::c2000::Chunk;
using dt::soc::c2000::Image;
using dt::soc::c2000::ImageFormat;
using dt::soc::c2000::kPsPerS;
using dt::soc::c2000::write_elf;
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
#include "fw_dual_cpu1.inc"
};
static const std::vector<uint16_t> kFw2 = {
#include "fw_dual_cpu2.inc"
};
#include "../../cpu1/tests/ti_driverlib_code.inc"
#include "ti_ipc_code.inc"

static Image image(const std::vector<uint16_t>& fw, bool with_setclock) {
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
  std::string sci;
  std::vector<dt::obs::Event> ev;
  int count(const std::string& t) const { int n = 0; for (auto& e : ev) n += e.type == t; return n; }
  int count(const std::string& src, const std::string& t) const {
    int n = 0;
    for (auto& e : ev) n += e.source == src && e.type == t;
    return n;
  }
};

static C28xDualConfig quiet_cfg(uint64_t sync_ps = 1000000) {
  C28xDualConfig c;
  c.cpu1.persist_flash = false;
  c.cpu2.persist_flash = false;
  c.sync_ps = sync_ps;
  return c;
}

static void attach(C28xDual& d, Log& l) {
  d.cpu1().on_sci_tx = [&l](unsigned i, const dt::soc::c2000::SciFrame& f) { if (i == 0) l.sci += char(f.data); };
  d.set_event_sink([&l](const dt::obs::Event& e) { l.ev.push_back(e); });
}

template <class Dev> static bool wr(Dev& d, uint32_t a, uint16_t v, bool eallow = false) {
  dt::cpu::c28x::Access acc;
  acc.eallow = eallow;
  return d.write16(a, v, acc);
}
template <class Dev> static bool wr32(Dev& d, uint32_t a, uint32_t v, bool eallow = false) {
  return wr(d, a, uint16_t(v), eallow) && wr(d, a + 1, uint16_t(v >> 16), eallow);
}
template <class Dev> static uint16_t rd(Dev& d, uint32_t a) {
  dt::cpu::c28x::Access acc;
  uint16_t v = 0;
  d.read16(a, v, acc);
  return v;
}
template <class Dev> static uint32_t rd32(Dev& d, uint32_t a) { return rd(d, a) | (uint32_t(rd(d, a + 1)) << 16); }

// Both flashes hold "SB $,UNC" so that time passes; watchdogs off.
static void idle_both(C28xDual& d) {
  Image img;
  img.chunks.push_back(Chunk{0x080000, {0x6F00}, ".text"});
  d.cpu1().load_image(img);
  d.cpu2().load_image(img);
  d.cpu1().reset("power-on");
  d.cpu1().poke(0x7029, 0x0068);
}

constexpr uint32_t IPC = 0x5CE00;
constexpr uint32_t CPU2RESCTL = 0x5D122, RSTSTAT = 0x5D124;
constexpr uint32_t GSXMSEL = 0x5F444;

// ------------------------------------------------------------------ IPC registers
static void test_ipc_registers() {
  std::printf("IPC registers from both cores (hw_ipc.h, ipc.c IPC_Instance)\n");
  C28xDual d(quiet_cfg());
  Log l;
  attach(d, l);
  idle_both(d);
  Cpu1& c1 = d.cpu1();
  Cpu2& c2 = d.cpu2();
  c2.reset("test");   // CPU2 frames usable without releasing it
  // CPU1 SET flags 0 and 20 -> CPU1 FLG, CPU2 STS
  CHECK(wr32(c1, IPC + 0x04, 0x00100001));
  CHECK_EQ(rd32(c1, IPC + 0x08), 0x00100001u);
  CHECK_EQ(rd32(c2, IPC + 0x02), 0x00100001u);
  CHECK_EQ(rd32(c2, IPC + 0x08), 0u);
  CHECK_EQ(rd32(c1, IPC + 0x02), 0u);
  // CPU2 PIE: flag 0 -> INT1.13 pending (PIEIFR1 bit 12); flag 20 has no interrupt line
  CHECK_EQ(rd(c2, 0x0CE3), uint16_t(0x1000));
  CHECK_EQ(rd(c1, 0x0CE3), uint16_t(0));
  // CPU2 ACK flag 0 -> cleared on both sides; CPU1 CLR flag 20
  CHECK(wr32(c2, IPC + 0x00, 0x1));
  CHECK_EQ(rd32(c1, IPC + 0x08), 0x00100000u);
  CHECK(wr32(c1, IPC + 0x06, 0x00100000));
  CHECK_EQ(rd32(c2, IPC + 0x02), 0u);
  // CPU2 -> CPU1 flags 1 and 3 -> CPU1 INT1.14 and INT1.16
  CHECK(wr32(c2, IPC + 0x04, 0xA));
  CHECK_EQ(rd32(c1, IPC + 0x02), 0xAu);
  CHECK_EQ(rd(c1, 0x0CE3), uint16_t(0xA000));
  CHECK(wr32(c1, IPC + 0x00, 0xA));
  CHECK_EQ(rd32(c2, IPC + 0x08), 0u);
  // Setting a flag that is already set: no new interrupt edge
  wr(c1, 0x0CE3, 0, true);
  CHECK(wr32(c2, IPC + 0x04, 0x2));
  wr(c1, 0x0CE3, 0, true);
  CHECK(wr32(c2, IPC + 0x04, 0x2));
  CHECK_EQ(rd(c1, 0x0CE3) & 0x2000, 0);
  // Command words: CPU1 writes 0x10-0x14 and 0x1E, CPU2 writes 0x16-0x1C; the other core reads them
  CHECK(wr32(c1, IPC + 0x10, 0x1001));
  CHECK(wr32(c1, IPC + 0x12, 0x12345678));
  CHECK(wr32(c1, IPC + 0x14, 10));
  CHECK_EQ(rd32(c2, IPC + 0x10), 0x1001u);
  CHECK_EQ(rd32(c2, IPC + 0x12), 0x12345678u);
  CHECK_EQ(rd32(c2, IPC + 0x14), 10u);
  CHECK(wr32(c2, IPC + 0x10, 0xBAD));       // CPU2 may not write CPU1's command
  CHECK_EQ(rd32(c1, IPC + 0x10), 0x1001u);
  CHECK_EQ(l.count("f28388d_cpu2", "ipc_write_denied"), 1);
  CHECK(wr32(c2, IPC + 0x16, 0x5555));      // CPU2TOCPU1IPCREPLY
  CHECK_EQ(rd32(c1, IPC + 0x16), 0x5555u);
  CHECK(wr32(c2, IPC + 0x18, 0x2001));
  CHECK_EQ(rd32(c1, IPC + 0x18), 0x2001u);
  CHECK(wr32(c1, IPC + 0x1E, 0x7777));      // CPU1TOCPU2IPCREPLY
  CHECK_EQ(rd32(c2, IPC + 0x1E), 0x7777u);
  CHECK(wr32(c1, IPC + 0x18, 0xBAD));
  CHECK_EQ(rd32(c2, IPC + 0x18), 0x2001u);
  CHECK_EQ(l.count("f28388d_cpu1", "ipc_write_denied"), 1);
  // Boot registers: BOOTMODE by CPU1, BOOTSTS by CPU2
  CHECK(wr32(c1, IPC + 0x22, 0x5A00C803));
  CHECK_EQ(rd32(c2, IPC + 0x22), 0x5A00C803u);
  CHECK(wr32(c2, IPC + 0x20, 0x80000001));
  CHECK_EQ(rd32(c1, IPC + 0x20), 0x80000001u);
  // Flash pump semaphore: one register, both cores see it; KEY 0x5A5A qualifies the write
  CHECK(wr32(c2, IPC + 0x24, 0x12340002));
  CHECK_EQ(rd(c1, IPC + 0x24), uint16_t(0));
  CHECK(wr32(c2, IPC + 0x24, 0x5A5A0002));
  CHECK_EQ(rd(c1, IPC + 0x24), uint16_t(2));
  // IPC counter: counts SYSCLK (10 MHz INTOSC2 /4 = 2.5 MHz after reset [A-C2]) while CPU1 runs
  const uint32_t c0 = rd32(c1, IPC + 0x0C);
  d.run_for(kPsPerS / 1000);                 // 1 ms
  const uint32_t lo = rd32(c1, IPC + 0x0C);
  CHECK_EQ(rd32(c1, IPC + 0x0E), 0u);
  CHECK(lo - c0 >= 2499 && lo - c0 <= 2501);
  CHECK(rd32(c2, IPC + 0x0C) >= lo);         // same counter from CPU2
  // A device reset clears the IPC registers
  c1.reset("XRS");
  CHECK_EQ(rd32(c1, IPC + 0x10), 0u);
  CHECK_EQ(rd32(c2, IPC + 0x22), 0u);
  CHECK_EQ(rd(c2, IPC + 0x24), uint16_t(0));
}

// ------------------------------------------------------------------ GS RAM, message RAMs
static void test_shared_ram() {
  std::printf("GS RAM ownership (GSxMSEL) and message RAM directions\n");
  C28xDual d(quiet_cfg());
  Log l;
  attach(d, l);
  idle_both(d);
  Cpu1& c1 = d.cpu1();
  Cpu2& c2 = d.cpu2();
  c2.reset("test");
  // After reset CPU1 owns every GS block
  CHECK(wr(c1, 0xD000, 0x1111));
  CHECK(wr(c2, 0xD000, 0x2222));             // not owner: no effect
  CHECK_EQ(rd(c1, 0xD000), uint16_t(0x1111));
  CHECK_EQ(rd(c2, 0xD000), uint16_t(0x1111));   // CPU2 reads it [A-GS1]
  CHECK_EQ(l.count("f28388d_cpu2", "ram_write_denied"), 1);
  // GSxMSEL needs EALLOW; CPU2 cannot change it
  CHECK(wr32(c1, GSXMSEL, 0x8001));
  CHECK_EQ(d.shared().gs_msel, uint16_t(0));
  CHECK(wr32(c2, GSXMSEL, 0x8001, true));
  CHECK_EQ(d.shared().gs_msel, uint16_t(0));
  CHECK(wr32(c1, GSXMSEL, 0x8001, true));    // GS0 and GS15 -> CPU2
  CHECK_EQ(d.shared().gs_msel, uint16_t(0x8001));
  CHECK_EQ(rd(c1, GSXMSEL), uint16_t(0x8001));
  CHECK(wr(c2, 0xD000, 0x2222));
  CHECK(wr(c2, 0x1CFFF, 0x3333));
  CHECK(wr(c1, 0x1CFFF, 0x4444));            // CPU1 is no longer owner of GS15
  CHECK_EQ(rd(c1, 0xD000), uint16_t(0x2222));
  CHECK_EQ(rd(c1, 0x1CFFF), uint16_t(0x3333));
  CHECK(wr(c1, 0xE000, 0x5555));             // GS1 still CPU1's
  CHECK_EQ(rd(c2, 0xE000), uint16_t(0x5555));
  // GSxINIT from CPU2 clears only the blocks it owns; from CPU1 any block
  CHECK(wr(c2, 0x5F452, 0x0003, true));      // GS0 (CPU2) and GS1 (CPU1)
  CHECK_EQ(rd(c1, 0xD000), uint16_t(0));
  CHECK_EQ(rd(c1, 0xE000), uint16_t(0x5555));
  CHECK(wr(c1, 0x5F452, 0x0002, true));
  CHECK_EQ(rd(c2, 0xE000), uint16_t(0));
  // Message RAMs: 0x3A000 CPU1 -> CPU2, 0x3B000 CPU2 -> CPU1
  CHECK(wr(c1, 0x3A000, 0xA1A1));
  CHECK(wr(c2, 0x3A000, 0xBAD0));
  CHECK_EQ(rd(c2, 0x3A000), uint16_t(0xA1A1));
  CHECK(wr(c2, 0x3B7FF, 0xB2B2));
  CHECK(wr(c1, 0x3B7FF, 0xBAD0));
  CHECK_EQ(rd(c1, 0x3B7FF), uint16_t(0xB2B2));
  // Local RAMs are separate: M0, LS0, D0 of CPU1 and CPU2 do not overlap
  for (uint32_t a : {0x0000u, 0x8000u, 0xC000u}) {
    CHECK(wr(c1, a, 0x1010));
    CHECK(wr(c2, a, 0x2020));
    CHECK_EQ(rd(c1, a), uint16_t(0x1010));
    CHECK_EQ(rd(c2, a), uint16_t(0x2020));
  }
  // A device reset gives every GS block back to CPU1; RAM contents stay
  c1.reset("XRS");
  CHECK_EQ(d.shared().gs_msel, uint16_t(0));
  CHECK_EQ(rd(c2, 0x1CFFF), uint16_t(0x3333));
}

// ------------------------------------------------------------------ CPU2 reset control and boot ROM
static void test_cpu2_boot() {
  std::printf("CPU2 reset control (CPU2RESCTL, RSTSTAT) and boot ROM modes (device.h BOOTMODE_*)\n");
  struct Case { uint32_t mode; uint32_t entry; const char* kind; };
  const Case cases[] = {{0x03, 0x080000, "flash"}, {0x23, 0x088000, "flash"}, {0x43, 0x0A8000, "flash"},
                        {0x63, 0x0BE000, "flash"}, {0x0A, 0x080000, "flash"}, {0x05, 0x000000, "m0"}};
  for (const Case& k : cases) {
    C28xDual d(quiet_cfg());
    Log l;
    attach(d, l);
    idle_both(d);
    Cpu1& c1 = d.cpu1();
    CHECK(c1.cpu2_held());
    CHECK_EQ(rd(c1, RSTSTAT) & 1, 0);
    CHECK(!d.cpu2_running());
    CHECK(wr32(c1, IPC + 0x22, 0x5A00C800 | k.mode));
    CHECK(wr32(c1, IPC + 0x04, 1));
    CHECK(wr32(c1, CPU2RESCTL, 0xA5A50000));        // no EALLOW: ignored
    CHECK(c1.cpu2_held());
    CHECK(wr32(c1, CPU2RESCTL, 0x12340000, true));  // wrong key: ignored
    CHECK(c1.cpu2_held());
    CHECK(wr32(c1, CPU2RESCTL, 0xA5A50000, true));
    CHECK(!c1.cpu2_held());
    CHECK(d.cpu2_running());
    CHECK_EQ(rd(c1, RSTSTAT) & 1, 1);
    CHECK_EQ(d.cpu2().boot_kind(), std::string(k.kind));
    CHECK_EQ(d.cpu2().cpu().regs().pc, k.entry);
    CHECK_EQ(rd32(c1, IPC + 0x08) & 1, 0u);          // boot ROM acknowledged flag 0 [A-C2B2]
    CHECK_EQ(l.count("f28388d_cpu2", "cpu2_boot"), 1);
    // CPU1 puts CPU2 back into reset
    CHECK(wr32(c1, CPU2RESCTL, 0xA5A50001, true));
    CHECK(!d.cpu2_running());
  }
  // Released without a mode: the boot ROM waits until CPU1 writes it and flag 0
  {
    C28xDual d(quiet_cfg());
    Log l;
    attach(d, l);
    idle_both(d);
    Cpu1& c1 = d.cpu1();
    CHECK(wr32(c1, CPU2RESCTL, 0xA5A50000, true));
    CHECK(d.cpu2().boot_waiting());
    d.run_for(kPsPerS / 10000);
    CHECK(d.cpu2().boot_waiting());
    CHECK_EQ(d.cpu2().cpu().regs().pc, 0x3FF000u);
    CHECK(wr32(c1, IPC + 0x22, 0x5A00C823));
    d.run_for(kPsPerS / 10000);
    CHECK(d.cpu2().boot_waiting());                  // flag 0 still missing
    CHECK(wr32(c1, IPC + 0x04, 1));
    d.run_for(kPsPerS / 10000);
    CHECK(!d.cpu2().boot_waiting());
    CHECK_EQ(d.cpu2().boot_kind(), std::string("flash"));
    CHECK_EQ(l.count("f28388d_cpu2", "cpu2_boot"), 1);
  }
  // IPC message RAM copy to M1: N*100 words of 0x3A000, then CPU2 runs them
  {
    C28xDual d(quiet_cfg());
    Log l;
    attach(d, l);
    idle_both(d);
    Cpu1& c1 = d.cpu1();
    // CPU2 program: MOVW DP,#0xEC0 ; MOV @0x10,#0x4321 (0x3B010) ; SB $,UNC
    const uint16_t prog[] = {0x761F, 0x0EC0, 0x2810, 0x4321, 0x6F00};
    for (unsigned i = 0; i < 5; ++i) CHECK(wr(c1, 0x3A000 + i, prog[i]));
    CHECK(wr32(c1, IPC + 0x22, 0x5A01C80C));        // copy 100 words, M1 boot
    CHECK(wr32(c1, IPC + 0x04, 1));
    CHECK(wr32(c1, CPU2RESCTL, 0xA5A50000, true));
    CHECK_EQ(d.cpu2().boot_kind(), std::string("msgram_copy"));
    CHECK_EQ(d.cpu2().peek(0x0400), uint16_t(0x761F));
    CHECK_EQ(d.cpu2().peek(0x0463), uint16_t(0));
    d.run_for(kPsPerS / 100000);
    CHECK_EQ(rd(c1, 0x3B010), uint16_t(0x4321));
  }
}

// ------------------------------------------------------------------ ipc_ex1_basic flow
struct FlowResult {
  std::string sci;
  uint16_t done = 0, setclock = 0, send_ret = 0;
  uint32_t response = 0;
  uint16_t gs0 = 0, gs0_end = 0, msg0 = 0, msg1 = 0, gs2 = 0, isr1 = 0;
  uint32_t ctr_lo = 0, ctr_hi = 0;
  uint32_t cmd = 0, addr = 0, data = 0;
  uint16_t read_ret = 0, errors = 0, isr0 = 0, ticks = 0;
  double t_done = 0;
};

static FlowResult run_flow(C28xDual& d, Log& l, double ms) {
  FlowResult r;
  d.run_until([&] { return d.cpu1().peek(0x8000) == 0xC0DE; }, uint64_t(ms * kPsPerS / 1000));
  r.t_done = d.now_s();
  d.run_for(kPsPerS / 1000 * 3);   // 3 ms more: CPU2 timer ticks
  Cpu1& c1 = d.cpu1();
  Cpu2& c2 = d.cpu2();
  r.sci = l.sci;
  r.done = c1.peek(0x8000);
  r.setclock = c1.peek(0x8001);
  r.send_ret = c1.peek(0x8002);
  r.response = c1.peek32(0x8004);
  r.gs0 = c1.peek(0x8006);
  r.gs0_end = c1.peek(0x8007);
  r.msg0 = c1.peek(0x8008);
  r.msg1 = c1.peek(0x8009);
  r.gs2 = c1.peek(0x800A);
  r.ctr_lo = c1.peek32(0x800C);
  r.ctr_hi = c1.peek32(0x800E);
  r.isr1 = c1.peek(0x8010);
  r.cmd = c2.peek32(0x8010);
  r.addr = c2.peek32(0x8012);
  r.data = c2.peek32(0x8014);
  r.read_ret = c2.peek(0x8016);
  r.errors = c2.peek(0x8018);
  r.isr0 = c2.peek(0x801A);
  r.ticks = c2.peek(0x8000);
  return r;
}

static void check_flow(const FlowResult& r, const Log& l) {
  CHECK_EQ(r.sci, std::string("CPU1: CPU2 yanit verdi\r\n"));
  CHECK_EQ(r.done, uint16_t(0xC0DE));
  CHECK_EQ(r.setclock, uint16_t(1));         // TI SysCtl_setClock: PLL locked, DCC check passed
  CHECK_EQ(r.send_ret, uint16_t(1));         // TI IPC_sendCommand: flag 0 was free
  CHECK_EQ(r.response, 0x5555u);             // TEST_PASS from CPU2
  CHECK_EQ(r.cmd, 0x1001u);                  // TI IPC_readCommand on CPU2
  CHECK_EQ(r.addr, 0x3A000u);                // address corrected back to CPU2's view
  CHECK_EQ(r.data, 10u);
  CHECK_EQ(r.read_ret, uint16_t(1));
  CHECK_EQ(r.errors, uint16_t(0));
  CHECK_EQ(r.isr0, uint16_t(1));
  CHECK_EQ(r.isr1, uint16_t(1));             // CPU2's flag 1 interrupted CPU1 once
  CHECK_EQ(r.gs0, uint16_t(0xBEEF));         // CPU2 owns GS0, CPU1's 0xDEAD had no effect
  CHECK_EQ(r.gs0_end, uint16_t(0x1357));
  CHECK_EQ(r.msg0, uint16_t(0x2222));
  CHECK_EQ(r.msg1, uint16_t(0x1234));        // CPU2 read CPU1's GS2 and echoed it
  CHECK_EQ(r.gs2, uint16_t(0x1234));         // CPU2's write to GS2 had no effect
  // IPC counter at SYSCLK: ~4.5 ms at 2.5 MHz (until SysCtl_setClock) + a few us at 200 MHz
  CHECK(r.ctr_lo > 11000 && r.ctr_lo < 20000 && r.ctr_hi == 0);
  // CPU2's CPU timer 0: 199999+1 cycles of CPU1's 200 MHz SYSCLK = 1 ms
  CHECK(r.ticks >= 3 && r.ticks <= 5);
  for (const char* t : {"cpu_illegal", "cpu_unsupported", "cpu_bus_error", "eallow_violation", "unhandled_interrupt",
                        "boot_mode_not_modelled"})
    CHECK_EQ(l.count(t), 0);
  CHECK_EQ(l.count("f28388d_cpu2", "ram_write_denied"), 2);   // GS2 and 0x3A7FF
  CHECK_EQ(l.count("f28388d_cpu1", "ram_write_denied"), 1);   // GS0
  CHECK_EQ(l.count("f28388d_cpu2", "cpu2_boot"), 1);
  // Core events carry the CPU's name: CPU2 took isr0 and timer interrupts, CPU1 isr1
  CHECK(l.count("f28388d_cpu2_c28x", "cpu_exception") >= 4);
  CHECK_EQ(l.count("f28388d_cpu1_c28x", "cpu_exception"), 1);
}

static void test_ipc_example() {
  std::printf("ipc_ex1_basic flow: CPU1 boots CPU2, IPC sync, command and reply (TI IPC code)\n");
  // Several sync slices: 10 ns (2 cycles), 1 us (default), 20 us. Same result, time may differ.
  double t_default = 0;
  for (uint64_t ps : {uint64_t(10000), uint64_t(1000000), uint64_t(20000000)}) {
    std::printf("  sync slice %llu ps\n", (unsigned long long)ps);
    C28xDual d(quiet_cfg(ps));
    Log l;
    attach(d, l);
    CHECK(d.cpu1().load_image(image(kFw1, true)));
    CHECK(d.cpu2().load_image(image(kFw2, false)));
    d.cpu2().reset("power-on");
    d.cpu1().reset("power-on");
    const FlowResult r = run_flow(d, l, 20);
    check_flow(r, l);
    CHECK(r.t_done > 0 && r.t_done < 0.010);
    if (ps == 1000000) t_default = r.t_done;
    std::printf("    done at %.1f us, CPU2 ticks %u\n", r.t_done * 1e6, r.ticks);
  }
  CHECK(t_default > 0);
}

// From the flash folders, then a device reset runs it all again.
static fs::path tmpdir(const char* name) {
  fs::path p = fs::temp_directory_path() / (std::string("dt_f28388d_dual_") + name);
  fs::remove_all(p);
  fs::create_directories(p);
  return p;
}
static void write_file(const fs::path& p, const std::vector<uint8_t>& b) {
  std::ofstream f(p, std::ios::binary);
  f.write(reinterpret_cast<const char*>(b.data()), std::streamsize(b.size()));
}

static void test_flash_folders_and_reset() {
  std::printf("flash folders cpu1/ and cpu2/, persistent flash per core, device reset\n");
  const fs::path dir = tmpdir("folders");
  fs::create_directories(dir / "cpu1");
  fs::create_directories(dir / "cpu2");
  write_file(dir / "cpu1" / "ipc_ex1_cpu1.out", write_elf(image(kFw1, true)));
  write_file(dir / "cpu2" / "ipc_ex1_cpu2.out", write_elf(image(kFw2, false)));
  C28xDualConfig cfg;
  cfg.cpu1.flash_dir = (dir / "cpu1").string();
  cfg.cpu2.flash_dir = (dir / "cpu2").string();
  {
    C28xDual d(cfg);
    Log l;
    attach(d, l);
    std::string e1, e2;
    CHECK(d.power_on(&e1, &e2));
    CHECK(e2.empty());
    CHECK(!d.cpu2_running());
    const FlowResult r = run_flow(d, l, 20);
    check_flow(r, l);
    // CPU1 XRS: CPU2 back into reset, IPC cleared; CPU1 boots it again from the start
    l.sci.clear();
    l.ev.clear();
    d.cpu1().reset("XRS");
    CHECK(!d.cpu2_running());
    CHECK(d.cpu1().cpu2_held());
    d.cpu1().poke(0x8000, 0);
    const FlowResult r2 = run_flow(d, l, 20);
    CHECK_EQ(r2.sci, std::string("CPU1: CPU2 yanit verdi\r\n"));
    CHECK_EQ(r2.response, 0x5555u);
    CHECK_EQ(l.count("f28388d_cpu2", "cpu2_boot"), 1);
  }
  CHECK(fs::exists(dir / "cpu1" / ".dt_state" / "f28388d_cpu1_flash.bin"));
  CHECK(fs::exists(dir / "cpu2" / ".dt_state" / "f28388d_cpu2_flash.bin"));
  // CPU2 without firmware: CPU1 still starts; CPU2 boots into erased flash
  fs::remove(dir / "cpu2" / "ipc_ex1_cpu2.out");
  fs::remove_all(dir / "cpu2" / ".dt_state");
  {
    C28xDual d(cfg);
    std::string e1, e2;
    CHECK(d.power_on(&e1, &e2));
    CHECK(!e2.empty());
  }
  fs::remove_all(dir);
}

int main() {
  test_ipc_registers();
  test_shared_ram();
  test_cpu2_boot();
  test_ipc_example();
  test_flash_folders_and_reset();
  std::printf("%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
