// SPDX-License-Identifier: Apache-2.0
// F28379D device tests: loader round trips, flash folder boot, PIE + CPU timer interrupt,
// SCI output, GPIO, watchdog reset, boot pins, flash persistence.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "dt/soc/f28379d/device.hpp"

using namespace dt::soc::f28379d;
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

static const std::vector<uint16_t> kHello = {
#include "fw_hello.inc"
};

#include "ti_driverlib_code.inc"

static Image hello_image() {
  Image img;
  img.format = ImageFormat::Elf;
  img.chunks.push_back(Chunk{0x080000, kHello, ".text"});
  img.entry = 0x080000;
  img.has_entry = true;
  img.symbols.push_back(Symbol{"code_start", 0x080000, 2, true});
  img.symbols.push_back(Symbol{"isr", 0x080038, 12, true});
  return img;
}

static fs::path tmpdir(const char* name) {
  fs::path d = fs::temp_directory_path() / (std::string("dt_f28379d_") + name);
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
  std::vector<std::string> events;
  int gpio31_edges = 0;
  int count(const std::string& t) const { int n = 0; for (auto& e : events) n += e == t; return n; }
};

static void attach(Device& d, Run& r) {
  d.on_sci_tx = [&r](unsigned i, const SciFrame& f) { if (i == 0) r.sci += char(f.data); };
  d.set_event_sink([&r](const dt::obs::Event& e) {
    r.events.push_back(e.type);
    if (e.type == "gpio_out" && e.data.at("pin") == "31") ++r.gpio31_edges;
  });
}

static void test_loader_roundtrip() {
  std::printf("loader round trip\n");
  Image img = hello_image();
  std::string err;
  // ELF
  Image e;
  CHECK(load_image(write_elf(img), e, err));
  CHECK(e.format == ImageFormat::Elf);
  CHECK_EQ(e.chunks.size(), size_t(1));
  if (!e.chunks.empty()) { CHECK_EQ(e.chunks[0].addr, 0x080000u); CHECK(e.chunks[0].words == kHello); }
  CHECK(e.find("isr") && e.find("isr")->addr == 0x080038);
  CHECK_EQ(e.symbolize(0x08003A), std::string("isr+0x2"));
  // Intel HEX, the four hex2000 variants, auto-detected
  for (int byte_addr = 0; byte_addr < 2; ++byte_addr)
    for (int ms = 0; ms < 2; ++ms) {
      std::string h = write_intel_hex(img, byte_addr, ms);
      Image x;
      CHECK(load_image(std::vector<uint8_t>(h.begin(), h.end()), x, err));
      CHECK(x.format == ImageFormat::IntelHex);
      bool same = !x.chunks.empty() && x.chunks[0].addr == 0x080000 && x.chunks[0].words == kHello;
      if (!same) std::printf("  hex byte_addr=%d ms_first=%d: %s\n", byte_addr, ms, x.note.c_str());
      CHECK(same);
    }
  // Garbage is refused
  Image g;
  std::vector<uint8_t> bad = write_elf(img);
  bad.resize(60);   // truncated ELF
  CHECK(!load_image(bad, g, err));
}

static void test_flash_folder_boot(const char* fname, bool as_hex) {
  std::printf("flash folder boot (%s)\n", fname);
  fs::path dir = tmpdir(as_hex ? "boot_hex" : "boot_elf");
  Image img = hello_image();
  if (as_hex) {
    std::string h = write_intel_hex(img, false, false);
    write_file(dir / fname, std::vector<uint8_t>(h.begin(), h.end()));
  } else {
    write_file(dir / fname, write_elf(img));
  }
  DeviceConfig cfg;
  cfg.flash_dir = dir.string();
  Device d(cfg);
  Run r;
  attach(d, r);
  std::string err;
  CHECK(d.power_on(&err));
  if (!err.empty()) std::printf("  %s\n", err.c_str());
  CHECK_EQ(d.cpu().regs().pc, 0x080000u);
  CHECK(d.cpu().regs().st1 & dt::cpu::c28x::st1::OBJMODE);
  d.run_for(40 * kPsPerS / 1000);   // 40 ms
  CHECK_EQ(r.sci, std::string("Merhaba F28379D\r\n"));
  // 17 chars x 10 bits at 625 kHz/(8*8) = 9765.6 baud -> 17.4 ms, then 1 kHz interrupts
  const uint16_t cnt = d.peek(0x8000);
  CHECK(cnt >= 23 && cnt <= 25);   // the loop ends when the last char is in TXBUF (~15.4 ms)
  std::printf("  timer0 interrupts in 40 ms: %u, GPIO31 edges: %d, instructions: %llu\n", cnt, r.gpio31_edges,
              (unsigned long long)d.cpu().instructions());
  CHECK_EQ(r.gpio31_edges, int(cnt));
  CHECK(d.cpu().idle());
  CHECK_EQ(r.count("unhandled_interrupt"), 0);
  CHECK_EQ(r.count("cpu_illegal"), 0);
  CHECK(std::abs(d.sci(0).baud() - 625e3 / 64.0) < 1.0);
  // Watchdog was disabled by the firmware: no reset after 40 ms
  CHECK_EQ(r.count("reset"), 1);
}

static void test_watchdog_reset() {
  std::printf("watchdog reset (firmware does not service it)\n");
  Image img;
  img.chunks.push_back(Chunk{0x080000, {0x6F00}, ".text"});   // SB $,UNC
  DeviceConfig cfg;
  cfg.persist_flash = false;
  Device d(cfg);
  Run r;
  attach(d, r);
  CHECK(d.load_image(img));
  d.reset("power-on");
  d.run_for(30 * kPsPerS / 1000);
  // WDCLK = 10 MHz / 512 = 19.53 kHz, 256 counts -> 13.1 ms per reset
  CHECK_EQ(r.count("reset"), 3);
}

static void test_boot_pins() {
  std::printf("boot pins\n");
  DeviceConfig cfg;
  cfg.gpio72 = false;
  cfg.persist_flash = false;
  Device d(cfg);
  Run r;
  attach(d, r);
  CHECK(d.load_image(hello_image()));
  d.reset("power-on");
  CHECK_EQ(r.count("boot_mode_not_modelled"), 1);
  CHECK(d.cpu().regs().pc != 0x080000u);
}

static void test_persistence() {
  std::printf("flash persistence\n");
  fs::path dir = tmpdir("persist");
  write_file(dir / "app.out", write_elf(hello_image()));
  {
    DeviceConfig cfg;
    cfg.flash_dir = dir.string();
    Device d(cfg);
    CHECK(d.power_on());
    const uint16_t data[2] = {0x1234, 0xABCD};
    CHECK(d.flash_erase_sector(0x0BE000));
    d.flash_program(0x0BE000, data, 2);
    CHECK_EQ(d.peek(0x0BE001), uint16_t(0xABCD));
    d.flash_program(0x0BE001, data, 1);   // NOR: 0xABCD & 0x1234
    CHECK_EQ(d.peek(0x0BE001), uint16_t(0xABCD & 0x1234));
  }   // destructor saves
  CHECK(fs::exists(dir / ".dt_state" / "f28379d_cpu1_flash.bin"));
  {
    DeviceConfig cfg;
    cfg.flash_dir = dir.string();
    Device d(cfg);
    Run r;
    attach(d, r);
    CHECK(d.power_on());
    CHECK_EQ(d.peek(0x0BE000), uint16_t(0x1234));   // kept: same firmware
    CHECK_EQ(d.peek(0x080000), uint16_t(0x0048));
  }
  // A new firmware file replaces the saved flash
  Image img2 = hello_image();
  img2.chunks[0].words.push_back(0x7700);
  write_file(dir / "app.out", write_elf(img2));
  {
    DeviceConfig cfg;
    cfg.flash_dir = dir.string();
    Device d(cfg);
    CHECK(d.power_on());
    CHECK_EQ(d.peek(0x0BE000), uint16_t(0xFFFF));
  }
  // Empty folder: clear error
  fs::path empty = tmpdir("empty");
  DeviceConfig cfg;
  cfg.flash_dir = empty.string();
  Device d(cfg);
  std::string err;
  CHECK(!d.power_on(&err));
  CHECK(err.find("no firmware") != std::string::npos);
}

static void test_sci_rx_and_pie() {
  std::printf("SCI receive -> PIE 9.1\n");
  DeviceConfig cfg;
  cfg.persist_flash = false;
  Device d(cfg);
  CHECK(d.load_image(hello_image()));
  d.reset("power-on");
  // Configure SCI-B through the debugger view: 8N1, RX enabled, RX interrupt
  d.poke(0x7210 + 0x0, 0x0007);
  d.poke(0x7210 + 0x1, 0x0023);
  d.poke(0x7210 + 0x4, 0x0002);   // SCICTL2.RXBKINTENA
  d.poke(0x0CE0, 0x0001);         // ENPIE
  d.poke(0x0CE0 + 0x2 + 2 * 8, 0x0004);   // PIEIER9.3 (SCIB RX)
  SciFrame f;
  f.data = 'Z';
  d.sci_receive(1, f);
  CHECK_EQ(d.peek(0x7210 + 0x7) & 0xFF, unsigned('Z'));   // SCIRXBUF
  CHECK(d.cpu().regs().ifr & (1u << 8));                   // INT9 pending in the CPU
}

// Run unchanged cl2000 output from TI's driverlib (integer and FPU32 code paths).
static void call(Device& d, uint32_t fn, unsigned max_us = 2000) {
  d.poke(0x8F00, 0x7640 | uint16_t(fn >> 16));   // LCR fn
  d.poke(0x8F01, uint16_t(fn));
  d.poke(0x8F02, 0x7625);                         // ESTOP0 -> stop
  d.cpu().clear_stop();
  d.cpu().regs().pc = 0x8F00;
  d.run_for(uint64_t(max_us) * kPsPerS / 1000000);
}

static void test_ti_driverlib_code() {
  std::printf("TI driverlib machine code: SysCtl_getClock, SCI_setBaud (FPU32)\n");
  DeviceConfig cfg;
  cfg.persist_flash = false;
  Device d(cfg);
  Run r;
  attach(d, r);
  d.reset("power-on");
  for (size_t i = 0; i < kSysCtlGetClock.size(); ++i) d.poke(0x9000 + uint32_t(i), kSysCtlGetClock[i]);
  // Clock tree as after SysCtl_setClock(XTAL 10 MHz, IMULT 20, /2): 100 MHz
  d.poke(0x5D208, 0x0001);   // CLKSRCCTL1: OSCCLKSRCSEL = XTAL
  d.poke(0x5D20E, 0x0003);   // SYSPLLCTL1: PLLEN | PLLCLKEN
  d.poke(0x5D214, 0x0014);   // SYSPLLMULT: IMULT = 20, FMULT = 0
  d.poke(0x5D222, 0x0001);   // SYSCLKDIVSEL = /2
  d.clocks().recompute();
  // C environment invariants set by the TI start-up code (c_int00): SPM 0 (PM = 1),
  // CLRC PAGE0/OVM, C28OBJ, C28ADDR.
  d.cpu().regs().st0 = uint16_t(1u << dt::cpu::c28x::st0::PM_SHIFT);
  d.cpu().regs().acc = 10000000;   // clockInSource
  call(d, 0x9000);
  CHECK(d.stopped());
  CHECK_EQ(d.cpu().regs().acc, 100000000u);
  CHECK_EQ(d.clocks().clocks().sysclk_hz, 100e6);   // the model's own clock tree agrees
  d.poke(0x5D214, 0x0114);   // FMULT = 1 (0.25): 10 MHz * 20.25 / 2
  d.cpu().regs().acc = 10000000;
  call(d, 0x9000);
  CHECK_EQ(d.cpu().regs().acc, 101250000u);

  // SCI_setBaud(SCIA_BASE, 25 MHz, 115200): float divide via __c28xabi_divf. The RTS
  // helper is not available here, so a 2-word stand-in using the TMU (DIVF32) is linked.
  for (size_t i = 0; i < kSciSetBaud.size(); ++i) d.poke(0x9100 + uint32_t(i), kSciSetBaud[i]);
  d.poke(0x9100 + 0x0C, 0x7640);   // relocation: LCR __c28xabi_divf -> 0x009200
  d.poke(0x9100 + 0x0D, 0x9200);
  d.poke(0x9200, 0xE274); d.poke(0x9201, 0x0040);   // DIVF32 R0H,R0H,R1H
  d.poke(0x9202, 0x0006);                            // LRETR
  d.cpu().regs().sp = 0x0500;
  auto put32 = [&](uint32_t a, uint32_t v) { d.poke(a, uint16_t(v)); d.poke(a + 1, uint16_t(v >> 16)); };
  put32(0x04FE, 25000000);   // 2nd argument (lspclkHz)
  put32(0x04FC, 115200);     // 3rd argument (baud)
  d.cpu().regs().acc = 0x7200;
  d.cpu().regs().stf |= 0x200;   // RNDF32 = 1, as the C start-up code sets it
  call(d, 0x9100);
  CHECK(d.stopped());
  CHECK_EQ(d.peek(0x7202), 0u);    // SCIHBAUD
  CHECK_EQ(d.peek(0x7203), 26u);   // SCILBAUD: 25e6/(115200*8) - 1 + 0.5 = 26.63 -> 26
  CHECK_EQ(d.cpu().regs().sp, 0x0500u);
  CHECK_EQ(r.count("cpu_unsupported"), 0);
}

// The debugger of the shared C28x core works on this device too (cpu().debug_*).
static void test_debug() {
  std::printf("debugger: breakpoint, step, continue\n");
  Device d;
  Run r;
  attach(d, r);
  CHECK(d.load_image(hello_image()));
  d.cpu().debug_halt();
  d.reset("power-on");
  CHECK_EQ(d.run_for(kPsPerS / 1000), uint64_t(0));          // halted at the entry point
  CHECK(d.stopped() && d.cpu().debug_halted());
  CHECK_EQ(d.cpu().regs().pc, 0x080000u);
  d.cpu().debug_step();
  d.run_for(kPsPerS / 1000);
  CHECK_EQ(d.cpu().instructions(), uint64_t(1));
  const uint32_t main_pc = d.cpu().regs().pc;
  d.cpu().debug_set_breakpoint(main_pc, true);
  d.reset("XRS");                                            // the breakpoint survives
  d.cpu().debug_continue();
  d.run_for(kPsPerS / 1000);
  CHECK(d.cpu().debug_reason() == dt::cpu::c28x::Core::HaltReason::Breakpoint);
  CHECK_EQ(d.cpu().regs().pc, main_pc);
  d.cpu().debug_clear_breakpoints();
  d.cpu().debug_continue();
  CHECK(!d.stopped() && !d.cpu().debug_active());
  d.run_for(40 * kPsPerS / 1000);
  CHECK_EQ(r.sci, std::string("Merhaba F28379D\r\n"));       // the same output as without it
}

int main() {
  test_debug();
  test_ti_driverlib_code();
  test_loader_roundtrip();
  test_flash_folder_boot("hello.out", false);
  test_flash_folder_boot("hello.hex", true);
  test_watchdog_reset();
  test_boot_pins();
  test_persistence();
  test_sci_rx_and_pie();
  std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
