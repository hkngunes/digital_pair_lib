// SPDX-License-Identifier: Apache-2.0
// F28388D CPU1 tests (plan step M1): memory map, flash folder boot of the test firmware
// (RAM check, TI SysCtl_setClock to 200 MHz through the DCC, SCI output, 1 ms timer
// interrupt), TI SysCtl_setAuxClock, DCC behaviour, X1 counter, watchdog, boot pins,
// persistence, pump semaphore, MEMCFG RAM init, GPIO data read registers.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "dt/soc/f28388d/cpu1.hpp"

using namespace dt::soc::f28388d;
using dt::soc::c2000::kPsPerS;
using dt::soc::c2000::load_image;
using dt::soc::c2000::write_elf;
using dt::soc::c2000::write_intel_hex;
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

static const std::vector<uint16_t> kFw = {
#include "fw_cpu1.inc"
};

#include "ti_driverlib_code.inc"

// Test firmware + TI driverlib code (flash sector E), as one image.
static Image fw_image() {
  Image img;
  img.format = ImageFormat::Elf;
  img.chunks.push_back(Chunk{0x080000, kFw, ".text"});
  img.chunks.push_back(Chunk{kTiCodeBase, kTiCode, ".text:driverlib"});
  img.entry = 0x080000;
  img.has_entry = true;
  img.symbols.push_back(Symbol{"code_start", 0x080000, 2, true});
  img.symbols.push_back(Symbol{"SysCtl_setClock", k_SysCtl_setClock, 0, true});
  img.symbols.push_back(Symbol{"SysCtl_isPLLValid", k_SysCtl_isPLLValid, 0, true});
  return img;
}

static fs::path tmpdir(const char* name) {
  fs::path d = fs::temp_directory_path() / (std::string("dt_f28388d_cpu1_") + name);
  fs::remove_all(d);
  fs::create_directories(d);
  return d;
}

static void write_file(const fs::path& p, const std::vector<uint8_t>& d) {
  std::ofstream f(p, std::ios::binary);
  f.write(reinterpret_cast<const char*>(d.data()), std::streamsize(d.size()));
}

struct Run {
  std::string sci;
  std::vector<dt::obs::Event> ev;
  int gpio31_edges = 0;
  int count(const std::string& t) const { int n = 0; for (auto& e : ev) n += e.type == t; return n; }
  int count(const std::string& t, const std::string& k, const std::string& v) const {
    int n = 0;
    for (auto& e : ev) n += e.type == t && e.data.count(k) && e.data.at(k) == v;
    return n;
  }
};

static void attach(Cpu1& d, Run& r) {
  d.on_sci_tx = [&r](unsigned i, const SciFrame& f) { if (i == 0) r.sci += char(f.data); };
  d.set_event_sink([&r](const dt::obs::Event& e) {
    r.ev.push_back(e);
    if (e.type == "gpio_out" && e.data.at("pin") == "31") ++r.gpio31_edges;
  });
}

static Cpu1Config quiet_cfg() {
  Cpu1Config cfg;
  cfg.persist_flash = false;
  return cfg;
}

// Flash holds "SB $,UNC" so that time passes (the CPU stops on erased flash).
static void power_on_idle(Cpu1& d) {
  Image img;
  img.chunks.push_back(Chunk{0x080000, {0x6F00}, ".text"});
  d.load_image(img);
  d.reset("power-on");
  d.poke(0x7029, 0x0068);   // watchdog off (debugger write)
}

// CPU-side accesses (what a program does), without running code.
static bool cpu_write(Cpu1& d, uint32_t a, uint16_t v, bool eallow = false) {
  dt::cpu::c28x::Access acc;
  acc.eallow = eallow;
  return d.write16(a, v, acc);
}
static uint16_t cpu_read(Cpu1& d, uint32_t a, bool* ok = nullptr) {
  dt::cpu::c28x::Access acc;
  uint16_t v = 0;
  const bool r = d.read16(a, v, acc);
  if (ok) *ok = r;
  return v;
}

// ------------------------------------------------------------------ memory map
static void test_memory_map() {
  std::printf("memory map (hw_memmap.h, 2838x_FLASH_lnk_cpu1.cmd)\n");
  Cpu1 d(quiet_cfg());
  Run r;
  attach(d, r);
  d.reset("power-on");
  // Every CPU1 RAM block: first and last word, written and read by the CPU.
  const uint32_t ram[][2] = {{0x0000, 0x07FF},  {0x1480, 0x157F},  {0x1680, 0x177F}, {0x8000, 0xBFFF},
                             {0xC000, 0xCFFF},  {0xD000, 0x1CFFF}, {0x39000, 0x397FF}, {0x3A000, 0x3A7FF}};
  for (auto& b : ram)
    for (uint32_t a : {b[0], b[1]}) {
      CHECK(cpu_write(d, a, uint16_t(a ^ 0x5A5A)));
      bool ok = false;
      CHECK_EQ(cpu_read(d, a, &ok), uint16_t(a ^ 0x5A5A));
      CHECK(ok);
    }
  // LS6/LS7 at 0xB000 (F2837xD had D0/D1 there), D0 at 0xC000, GS15 ends at 0x1CFFF.
  bool ok = true;
  cpu_read(d, 0x1D000, &ok);
  CHECK(!ok);                                     // nothing after GS15
  cpu_read(d, 0x3F800, &ok);
  CHECK(!ok);                                     // F2837xD IPC message RAM address: not on F2838x
  // Message RAMs written by CM / CPU2: CPU1 reads them, its writes have no effect.
  d.poke(0x38000, 0x1234);
  d.poke(0x3B7FF, 0x4321);
  CHECK(cpu_write(d, 0x38000, 0xFFFF));
  CHECK(cpu_write(d, 0x3B7FF, 0xFFFF));
  CHECK_EQ(d.peek(0x38000), uint16_t(0x1234));
  CHECK_EQ(d.peek(0x3B7FF), uint16_t(0x4321));
  // TI OTP: Device_cal = LRETR, UID at 0x070200; PARTIDL: production, 337 pins
  CHECK_EQ(d.peek(0x070260), uint16_t(0x0006));
  CHECK_EQ(d.peek(0x070200), uint16_t(0x3800));
  CHECK_EQ(cpu_read(d, 0x5D008), uint16_t(0x07C0));
  // CPU vectors -> boot ROM default ISR
  CHECK_EQ(d.peek32(0x3FFFC0 + 2), 0x3FF000u);
  // EMIF windows: nothing connected, open bus once reported
  CHECK_EQ(cpu_read(d, 0x100000, &ok), uint16_t(0xFFFF));
  CHECK(ok);
  CHECK_EQ(cpu_read(d, 0x100001, &ok), uint16_t(0xFFFF));
  CHECK_EQ(r.count("emif_open_bus"), 1);
  // Unmodelled frames keep what is written (MCAN, EtherCAT, CMCONF, ERAD ...)
  CHECK(cpu_write(d, 0x5C600, 0xBEEF));
  CHECK_EQ(cpu_read(d, 0x5C600), uint16_t(0xBEEF));
  CHECK_EQ(r.count("unmodelled_peripheral", "frame", "mcan"), 1);
  // Flash sectors as in the linker file
  CHECK_EQ(flash_sectors().size(), size_t(14));
  CHECK_EQ(flash_sectors()[4].addr, 0x088000u);
  CHECK_EQ(flash_sectors()[13].addr + flash_sectors()[13].size, 0x0C0000u);
}

// ------------------------------------------------------------------ the test firmware
static void test_firmware_boot(const char* fname, bool as_hex) {
  std::printf("flash folder boot of the CPU1 test firmware (%s)\n", fname);
  fs::path dir = tmpdir(as_hex ? "boot_hex" : "boot_elf");
  Image img = fw_image();
  if (as_hex) {
    std::string h = write_intel_hex(img, false, false);
    write_file(dir / fname, std::vector<uint8_t>(h.begin(), h.end()));
  } else {
    write_file(dir / fname, write_elf(img));
  }
  Cpu1Config cfg;
  cfg.flash_dir = dir.string();
  Cpu1 d(cfg);
  Run r;
  attach(d, r);
  std::string err;
  CHECK(d.power_on(&err));
  if (!err.empty()) std::printf("  %s\n", err.c_str());
  CHECK_EQ(d.cpu().regs().pc, 0x080000u);
  // Reset clocks: INTOSC2 10 MHz, /4 -> SYSCLK 2.5 MHz
  CHECK_EQ(d.clocks().clocks().sysclk_hz, 2.5e6);
  d.run_for(20 * kPsPerS / 1000);   // 20 ms
  CHECK_EQ(d.peek(0x8001), uint16_t(0));                  // RAM check: no mismatches
  CHECK_EQ(d.peek(0x8002), uint16_t(1));                  // SysCtl_setClock returned true
  CHECK_EQ(d.peek32(0x8004), 200000000u);                 // SysCtl_getClock(25 MHz)
  const ClockState& c = d.clocks().clocks();
  CHECK_EQ(c.sysclk_hz, 200e6);
  CHECK_EQ(c.lspclk_hz, 50e6);
  CHECK_EQ(c.pllraw_hz, 200e6);
  CHECK_EQ(d.clocks().get(0x32) & 3, 2u);                 // XTALCR: on, single-ended
  CHECK_EQ(d.clocks().get(0x15), uint16_t(0x0101));       // REFDIV 1, ODIV 1 (stored as value - 1)
  CHECK_EQ(r.count("dcc", "result", "done"), 1);          // DCC1 passed the PLL
  CHECK_EQ(r.count("dcc", "dcc", "1"), 1);
  CHECK_EQ(r.count("dcc", "result", "error"), 0);
  CHECK_EQ(r.sci, std::string("Merhaba F28388D CPU1\r\n"));
  CHECK(std::abs(d.sci(0).baud() - 50e6 / 432.0) < 1.0);
  const uint16_t ticks = d.peek(0x8000);
  std::printf("  timer0 interrupts in 20 ms: %u, GPIO31 edges: %d, instructions: %llu\n", ticks, r.gpio31_edges,
              (unsigned long long)d.cpu().instructions());
  CHECK(ticks >= 10 && ticks <= 16);
  CHECK_EQ(r.gpio31_edges, int(ticks));
  // 1 ms period: 10 more ms -> 10 more interrupts
  d.run_for(10 * kPsPerS / 1000);
  CHECK_EQ(d.peek(0x8000), uint16_t(ticks + 10));
  CHECK(d.cpu().idle());
  CHECK_EQ(r.count("cpu_exception", "vector", "1"), int(ticks) + 10);   // INT1 taken once per tick
  for (const char* t : {"unhandled_interrupt", "cpu_illegal", "cpu_unsupported", "eallow_violation"}) {
    if (r.count(t)) std::printf("  unexpected event: %s\n", t);
    CHECK_EQ(r.count(t), 0);
  }
  CHECK_EQ(r.count("reset"), 1);     // watchdog off
}

// ------------------------------------------------------------------ TI code called from the host
static void call(Cpu1& d, uint32_t fn, unsigned max_us = 20000) {
  d.poke(0x8F00, 0x7640 | uint16_t(fn >> 16));   // LCR fn
  d.poke(0x8F01, uint16_t(fn));
  d.poke(0x8F02, 0x7625);                         // ESTOP0 -> stop
  d.cpu().clear_stop();
  d.cpu().regs().pc = 0x8F00;
  d.run_for(uint64_t(max_us) * kPsPerS / 1000000);
}

static void c_env(Cpu1& d) {
  // C environment invariants set by TI's c_int00: SPM 0 (PM = 1), RNDF32 = 1.
  d.cpu().regs().st0 = uint16_t(1u << dt::cpu::c28x::st0::PM_SHIFT);
  d.cpu().regs().stf |= 0x200;
  d.cpu().regs().sp = 0x0400;
}

static void test_ti_aux_clock() {
  std::printf("TI driverlib: SysCtl_setAuxClock (AUXPLL 125 MHz, DCC0), SysCtl_getAuxClock, CM clock\n");
  Cpu1 d(quiet_cfg());
  Run r;
  attach(d, r);
  CHECK(d.load_image(fw_image()));
  d.reset("power-on");
  d.poke(0x7029, 0x0068);   // watchdog off (WDCR, debugger write)
  c_env(d);
  d.cpu().regs().acc = 0x81850028;   // DEVICE_AUXSETCLOCK_CFG (25 MHz XTAL): XTAL, IMULT 40, REFDIV 2, ODIV 4, /1, DCC0
  call(d, k_SysCtl_setAuxClock);
  CHECK(d.stopped());
  CHECK_EQ(d.cpu().regs().pc, 0x8F03u);   // returned to the trampoline (no ESTOP0 in TI code)
  CHECK_EQ(d.clocks().clocks().auxpllclk_hz, 125e6);
  CHECK_EQ(r.count("dcc", "dcc", "0"), 1);
  CHECK_EQ(r.count("dcc", "result", "done"), 1);
  c_env(d);
  d.cpu().regs().acc = 25000000;
  call(d, k_SysCtl_getAuxClock);
  CHECK_EQ(d.cpu().regs().acc, 125000000u);
  // SysCtl_setCMClk(DIV_1, AUXPLL) is inline: CMCLKCTL = 0 -> CMCLK = AUXPLLCLK
  CHECK_EQ(d.clocks().clocks().cmclk_hz, 125e6);
  // SysCtl_setClock with a plain crystal (not single-ended) and the INTOSC2 path back.
  c_env(d);
  d.cpu().regs().acc = 0x90850020u;   // XTAL (crystal mode), IMULT 32, REFDIV 2, ODIV 2, SYSDIV 1, DCC1
  call(d, k_SysCtl_setClock);
  CHECK_EQ(d.cpu().regs().pc, 0x8F03u);
  CHECK_EQ(d.cpu().regs().acc & 0xFFFF, 1u);
  CHECK_EQ(d.clocks().get(0x32) & 3, 0u);            // XTALCR: crystal mode
  CHECK_EQ(d.clocks().clocks().sysclk_hz, 200e6);
  for (const char* t : {"cpu_illegal", "cpu_unsupported", "cpu_exception", "eallow_violation"}) CHECK_EQ(r.count(t), 0);
}

// ------------------------------------------------------------------ DCC on its own
static void test_dcc() {
  std::printf("DCC: pass, error, single-shot modes, counters, EALLOW, clock source key\n");
  Cpu1 d(quiet_cfg());
  Run r;
  attach(d, r);
  power_on_idle(d);
  const uint32_t b = 0x5E700;   // DCC0
  auto w = [&](uint32_t off, uint16_t v) { CHECK(cpu_write(d, b + off, v, true)); };
  auto rd = [&](uint32_t off) { return cpu_read(d, b + off); };
  // Device_verifyXTAL-like check: counter 0 = XTAL (25 MHz), counter 1 = INTOSC2 (10 MHz).
  auto setup = [&](uint16_t seed0, uint16_t valid, uint16_t seed1, uint16_t mode) {
    w(0x14, 3);                         // clear ERR, DONE
    w(0x00, 0x5555);                    // off
    w(0x28, 0xA000 | 0x0);              // CLKSRC0 = XTAL
    w(0x24, 0xA000 | 0x3);              // CLKSRC1 = INTOSC2
    w(0x08, seed0); w(0x09, 0);
    w(0x0C, valid);
    w(0x10, seed1); w(0x11, 0);
    w(0x00, uint16_t(0x5055 | (mode << 8)));
    w(0x00, uint16_t((0x5055 | (mode << 8)) & ~0xF) | 0xA);   // DCCENA
  };
  // XTAL 25 MHz, window 1000 counts -> counter 1 expects 400 INTOSC2 counts
  setup(990, 20, 400, 0xA);
  CHECK(d.dcc(0).running());
  CHECK_EQ(rd(0x18), uint16_t(990));
  const double t0 = d.now_s();
  d.run_for(20 * kPsPerS / 1000000);    // ~20 us (whole instructions): counter 0 = 990 - t x 25 MHz
  const double c0 = 990 - std::floor((d.now_s() - t0) * 25e6 + 1e-6);
  CHECK_EQ(rd(0x18), uint16_t(c0));
  CHECK_EQ(rd(0x20), uint16_t(400 - std::floor((d.now_s() - t0) * 10e6 + 1e-6)));
  d.run_for(100 * kPsPerS / 1000000);
  CHECK_EQ(rd(0x14), uint16_t(2));      // DONE
  CHECK(!d.dcc(0).running());
  // A 20 MHz crystal where 25 MHz is expected: counter 1 runs out before counter 0 -> ERR
  setup(990, 20, 400, 0xA);
  CHECK_EQ(rd(0x14), uint16_t(0));
  Cpu1Config c20 = quiet_cfg();
  c20.xtal_hz = 20e6;
  Cpu1 d20(c20);
  Run r20;
  attach(d20, r20);
  power_on_idle(d20);
  auto w20 = [&](uint32_t off, uint16_t v) { CHECK(cpu_write(d20, b + off, v, true)); };
  w20(0x28, 0xA000); w20(0x24, 0xA003);
  w20(0x08, 990); w20(0x0C, 20); w20(0x10, 400);
  w20(0x00, 0x5A55); w20(0x00, 0x5A5A);
  d20.run_for(200 * kPsPerS / 1000000);
  CHECK_EQ(cpu_read(d20, b + 0x14), uint16_t(1));    // ERR
  CHECK_EQ(r20.count("dcc", "result", "error"), 1);
  // Counter 1 too slow (seed1 too big): the window ends first -> ERR
  d.run_for(200 * kPsPerS / 1000000);
  setup(990, 20, 500, 0xA);
  d.run_for(200 * kPsPerS / 1000000);
  CHECK_EQ(rd(0x14) & 3, uint16_t(1));
  // Counter 1 runs out at 40 us, the window ends at 47.6 us. Mode 0xB: DONE at 40 us;
  // mode 0xA: DONE only when the window has ended.
  setup(990, 200, 400, 0xB);
  d.run_for(44 * kPsPerS / 1000000);
  CHECK_EQ(rd(0x14) & 3, uint16_t(2));
  CHECK(!d.dcc(0).running());
  setup(990, 200, 400, 0xA);
  d.run_for(44 * kPsPerS / 1000000);
  CHECK_EQ(rd(0x14) & 3, uint16_t(0));
  CHECK(d.dcc(0).running());
  CHECK_EQ(rd(0x20), uint16_t(0));                     // counter 1 at 0
  CHECK_EQ(rd(0x18), uint16_t(0));                     // counter 0 at 0, the valid counter runs
  CHECK(rd(0x1C) > 0 && rd(0x1C) < 200);
  d.run_for(6 * kPsPerS / 1000000);
  CHECK_EQ(rd(0x14) & 3, uint16_t(2));
  // Continuous mode: passes reload the counters, no DONE
  setup(990, 20, 400, 0x5);
  d.run_for(200 * kPsPerS / 1000000);
  CHECK(d.dcc(0).running());
  CHECK_EQ(rd(0x14) & 3, uint16_t(0));
  // Status is write-1-to-clear; writes without EALLOW are refused
  setup(990, 20, 400, 0xA);
  d.run_for(100 * kPsPerS / 1000000);
  CHECK_EQ(rd(0x14) & 3, uint16_t(2));
  CHECK(cpu_write(d, b + 0x14, 3, false));
  CHECK(rd(0x14) != 0);
  CHECK_EQ(r.count("eallow_violation"), 1);
  w(0x14, 3);
  CHECK_EQ(rd(0x14), uint16_t(0));
  // CLKSRC0 changes only with KEY 0xA
  w(0x28, 0x0002);
  CHECK_EQ(rd(0x28) & 0xF, uint16_t(0));
  w(0x28, 0xA002);
  CHECK_EQ(rd(0x28) & 0xF, uint16_t(2));
}

// ------------------------------------------------------------------ X1 counter
static void test_x1cnt() {
  std::printf("X1 counter (crystal start check of SysCtl_pollX1Counter)\n");
  Cpu1 d(quiet_cfg());
  power_on_idle(d);
  CHECK_EQ(cpu_read(d, 0x5D230), uint16_t(0x3FF));   // crystal on since reset, saturated
  CHECK(cpu_write(d, 0x5D231, 1, false));             // CLR = 1: cleared, held
  CHECK_EQ(cpu_read(d, 0x5D230), uint16_t(0));
  CHECK(cpu_write(d, 0x5D231, 0, false));             // count again (no EALLOW needed for X1CNT)
  const double t0 = d.now_s();
  d.run_for(20 * kPsPerS / 1000000);                   // ~20 us x 25 MHz = ~500 edges
  const uint16_t n = cpu_read(d, 0x5D230);
  CHECK_EQ(n, uint16_t(std::floor((d.now_s() - t0) * 25e6 + 1e-6)));
  d.run_for(100 * kPsPerS / 1000000);
  CHECK_EQ(cpu_read(d, 0x5D230), uint16_t(0x3FF));
  CHECK(cpu_write(d, 0x5D232, 1, true));              // XTALCR.OSCOFF: crystal off
  CHECK_EQ(cpu_read(d, 0x5D230), uint16_t(0));
  CHECK_EQ(d.clocks().clocks().x_hz(), 0.0);
}

// ------------------------------------------------------------------ watchdog, boot pins, persistence
static void test_watchdog_reset() {
  std::printf("watchdog reset (firmware does not service it)\n");
  Image img;
  img.chunks.push_back(Chunk{0x080000, {0x6F00}, ".text"});   // SB $,UNC
  Cpu1 d(quiet_cfg());
  Run r;
  attach(d, r);
  CHECK(d.load_image(img));
  d.reset("power-on");
  d.run_for(30 * kPsPerS / 1000);
  // WDCLK = INTOSC1 10 MHz / 512 = 19.53 kHz, 256 counts -> 13.1 ms per reset
  CHECK_EQ(r.count("reset"), 3);
  CHECK_EQ(r.count("reset", "cause", "watchdog"), 2);
}

static void test_boot_pins() {
  std::printf("boot pins\n");
  Cpu1Config cfg = quiet_cfg();
  cfg.gpio84 = false;
  Cpu1 d(cfg);
  Run r;
  attach(d, r);
  CHECK(d.load_image(fw_image()));
  d.reset("power-on");
  CHECK_EQ(r.count("boot_mode_not_modelled"), 1);
  CHECK(d.cpu().regs().pc != 0x080000u);
  Cpu1 f(quiet_cfg());
  Run rf;
  attach(f, rf);
  f.reset("power-on");                  // nothing programmed
  CHECK_EQ(rf.count("flash_entry_erased"), 1);
}

static void test_persistence() {
  std::printf("flash persistence\n");
  fs::path dir = tmpdir("persist");
  write_file(dir / "app.out", write_elf(fw_image()));
  {
    Cpu1Config cfg;
    cfg.flash_dir = dir.string();
    Cpu1 d(cfg);
    CHECK(d.power_on());
    const uint16_t data[2] = {0x1234, 0xABCD};
    CHECK(d.flash_erase_sector(0x0BE000));
    d.flash_program(0x0BE000, data, 2);
    CHECK_EQ(d.peek(0x0BE001), uint16_t(0xABCD));
  }
  CHECK(fs::exists(dir / ".dt_state" / "f28388d_cpu1_flash.bin"));
  {
    Cpu1Config cfg;
    cfg.flash_dir = dir.string();
    Cpu1 d(cfg);
    CHECK(d.power_on());
    CHECK_EQ(d.peek(0x0BE000), uint16_t(0x1234));   // kept: same firmware
    CHECK_EQ(d.peek(0x088000), kTiCode[0]);
  }
}

// ------------------------------------------------------------------ smaller F2838x specifics
static void test_sci_rx_and_pie() {
  std::printf("SCI-B receive -> PIE 9.3\n");
  Cpu1 d(quiet_cfg());
  power_on_idle(d);
  d.poke(0x7210 + 0x0, 0x0007);   // SCI-B 8N1
  d.poke(0x7210 + 0x1, 0x0023);
  d.poke(0x7210 + 0x4, 0x0002);   // SCICTL2.RXBKINTENA
  d.poke(0x0CE0, 0x0001);         // ENPIE
  d.poke(0x0CE0 + 0x2 + 2 * 8, 0x0004);   // PIEIER9.3 (SCIB RX)
  SciFrame f;
  f.data = 'Z';
  d.sci_receive(1, f);
  CHECK_EQ(d.peek(0x7210 + 0x7) & 0xFF, unsigned('Z'));
  CHECK(d.cpu().regs().ifr & (1u << 8));
}

static void test_pump_semaphore() {
  std::printf("flash pump semaphore at 0x5CE24 (F2837xD: 0x50024)\n");
  Cpu1 d(quiet_cfg());
  d.reset("power-on");
  CHECK(cpu_write(d, 0x5CE24, 0x0002, true));
  CHECK(cpu_write(d, 0x5CE25, 0x1234, true));          // wrong key: ignored
  CHECK_EQ(cpu_read(d, 0x5CE24), uint16_t(0));
  CHECK(cpu_write(d, 0x5CE24, 0x0002, true));
  CHECK(cpu_write(d, 0x5CE25, 0x5A5A, true));
  CHECK_EQ(cpu_read(d, 0x5CE24), uint16_t(2));         // Flash_claimPumpSemaphore(CPU1) waits for this
  bool ok = true;
  cpu_read(d, 0x50024, &ok);
  CHECK(!ok);                                           // nothing at the old address
}

static void test_memcfg_init() {
  std::printf("MEMCFG RAM init (D0/D1 at 0xC000, LS6/LS7, CPU1->CM message RAM)\n");
  Cpu1 d(quiet_cfg());
  Run r;
  attach(d, r);
  d.reset("power-on");
  for (uint32_t a : {0xC000u, 0xCFFFu, 0xB000u, 0xBFFFu, 0x39000u, 0x397FFu, 0x1500u}) d.poke(a, 0x1111);
  CHECK(cpu_write(d, 0x5F412, 0x000C, true));   // DxINIT: D0, D1
  CHECK(cpu_write(d, 0x5F432, 0x00C0, true));   // LSxINIT: LS6, LS7
  CHECK(cpu_write(d, 0x5F472, 0x0302, true));   // MSGxINIT: CPUTOCLA1, CPUTOCM 0/1
  for (uint32_t a : {0xC000u, 0xCFFFu, 0xB000u, 0xBFFFu, 0x39000u, 0x397FFu, 0x1500u}) CHECK_EQ(d.peek(a), uint16_t(0));
  CHECK_EQ(cpu_read(d, 0x5F414), uint16_t(0x000C));   // DxINITDONE
  CHECK_EQ(cpu_read(d, 0x5F434), uint16_t(0x00C0));
  CHECK_EQ(cpu_read(d, 0x5F474), uint16_t(0x0302));
  CHECK(cpu_write(d, 0x5F412, 0x0001, false));        // without EALLOW: refused
  CHECK_EQ(r.count("eallow_violation"), 1);
}

static void test_gpio_data_read() {
  std::printf("GPIO: GPxDAT_R (0x7F80) and outputs\n");
  Cpu1 d(quiet_cfg());
  d.reset("power-on");
  d.gpio().set_input(5, true);
  d.gpio().set_input(40, true);
  CHECK_EQ(cpu_read(d, 0x7F80), uint16_t(1u << 5));          // GPADAT_R low
  CHECK_EQ(cpu_read(d, 0x7F82), uint16_t(1u << 8));          // GPBDAT_R low (pin 40)
  CHECK(cpu_write(d, 0x7C0A, 0x0001));                       // GPADIR: GPIO0 output
  CHECK(cpu_write(d, 0x7F02, 0x0001));                       // GPASET
  CHECK_EQ(cpu_read(d, 0x7F80), uint16_t((1u << 5) | 1u));   // the output latch reads back
  CHECK(cpu_write(d, 0x7F80, 0));                            // read-only: no effect
  CHECK_EQ(cpu_read(d, 0x7F80), uint16_t((1u << 5) | 1u));
}

// ------------------------------------------------------------------ FPU64 (M2)
static void test_fpu64() {
  std::printf("FPU64 on the F28388D C28x core (ADDF64 from flash)\n");
  Cpu1 d(quiet_cfg());
  CHECK(d.cpu().config().fpu64);
  Image img;
  img.chunks.push_back(Chunk{0x080000, {0xE790, 0x0088, 0x6F00}, ".text"});   // ADDF64 R0,R1,R2 ; SB $
  d.load_image(img);
  d.reset("power-on");
  d.poke(0x7029, 0x0068);
  auto& g = d.cpu().regs();
  auto setd = [&](unsigned i, double x) {
    uint64_t u;
    std::memcpy(&u, &x, 8);
    g.rh[i] = uint32_t(u >> 32);
    g.rl[i] = uint32_t(u);
  };
  setd(1, 0.1);
  setd(2, 0.2);
  g.stf = 0x400;                     // RND64: round to nearest
  for (int i = 0; i < 400 && g.pc != 0x080002; ++i) d.cpu().step();   // boot ROM model -> flash entry
  CHECK_EQ(g.pc, 0x080002u);
  CHECK_EQ((uint64_t(g.rh[0]) << 32) | g.rl[0], 0x3FD3333333333334ull);   // 0.1 + 0.2 in IEEE double
}

int main() {
  test_memory_map();
  test_fpu64();
  test_firmware_boot("cpu1.out", false);
  test_firmware_boot("cpu1.hex", true);
  test_ti_aux_clock();
  test_dcc();
  test_x1cnt();
  test_watchdog_reset();
  test_boot_pins();
  test_persistence();
  test_sci_rx_and_pie();
  test_pump_semaphore();
  test_memcfg_init();
  test_gpio_data_read();
  std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
