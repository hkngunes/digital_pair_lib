// SPDX-License-Identifier: Apache-2.0
// The interrupt line from the FPGA to the F28388D's C28x cores (plain C++, no SystemC): GPIO pin ->
// input X-BAR (CPU1's) -> XINT1-5 of CPU1 and of CPU2 -> PIE -> ISR. fw_irq.py's programs run on
// both cores against a register file on EMIF1 CS2 with an interrupt output on GPIO60 (the same
// programs run on the board file with the Cyclone V in library/sim/tests/test_board_f28388d.cpp).
// Also: which input feeds which PIE line, registers per CPU, resets, and the debugger with an
// interrupt (breakpoint in an ISR, an edge while the core is halted).
//   test_f28388d_irq --write-flash DIR   writes the two programs as DIR/cpu1/irq_cpu1.out and
//   DIR/cpu2/irq_cpu2.out (this is how boards/f28388d_kart/flash_kesme was made)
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
using dt::soc::c2000::Xint;

static int g_fail = 0, g_pass = 0;
#define CHECK(c)                                                              \
  do {                                                                        \
    if (c) ++g_pass;                                                          \
    else { ++g_fail; std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } \
  } while (0)
#define CHECK_EQ(a, b)                                                                            \
  do {                                                                                            \
    const unsigned long long va = (unsigned long long)(a), vb = (unsigned long long)(b);          \
    if (va == vb) ++g_pass;                                                                       \
    else { ++g_fail; std::printf("  FAIL %s:%d: %s == %s (0x%llx != 0x%llx)\n", __FILE__, __LINE__, #a, #b, va, vb); } \
  } while (0)

static const std::vector<uint16_t> kFw1 = {
#include "fw_irq_cpu1.inc"
};
static const std::vector<uint16_t> kFw2 = {
#include "fw_irq_cpu2.inc"
};
#include "../../cpu1/tests/ti_driverlib_code.inc"

constexpr uint64_t kMs = 1000000000ull, kUs = 1000000ull;   // ps
constexpr uint32_t INPUTXBAR = 0x7900, XINTCR = 0x7070, XINTCTR = 0x7078, PIEIFR = 0x0CE3;
constexpr uint32_t kIsr2 = 0x080039;   // fw_irq_cpu2.inc
constexpr unsigned kPin = 60;

// What the firmware needs of the FPGA: ip_regbank's ID, IRQ_STATUS (w1c), IRQ_ENABLE and IRQ_SET,
// and its interrupt output. A bus write that moves the output asks for a sync, as the SystemC
// wrapper does; on_sync puts the level on the pin.
struct Fpga : emif::ExtDevice {
  explicit Fpga(F28388d& d) : d_(d) {}
  uint16_t status = 0, enable = 0;
  bool on_pin = false;
  bool line() const { return status & enable; }
  void drive() { on_pin = line(); d_.cpu1().gpio().set_input(kPin, on_pin); }
  bool read(uint32_t off, uint8_t* p, unsigned n, unsigned& wait) override { wait = 0; return debug(off, p, n, false); }
  bool write(uint32_t off, const uint8_t* p, unsigned n, unsigned& wait) override {
    wait = 0;
    if (n != 2) return false;
    const uint16_t v = uint16_t(p[0] | p[1] << 8);
    if (off == 0x06) status &= uint16_t(~v);
    if (off == 0x08) enable = v;
    if (off == 0x0A) status |= v;
    if (line() != on_pin) d_.request_sync();
    return true;
  }
  bool debug(uint32_t off, uint8_t* p, unsigned n, bool write) override {
    if (write || n != 2) return false;
    const uint16_t v = off == 0 ? 0xC5A7 : off == 0x06 ? status : off == 0x08 ? enable : 0;
    p[0] = uint8_t(v);
    p[1] = uint8_t(v >> 8);
    return true;
  }
 private:
  F28388d& d_;
};

static F28388dConfig cfg() {
  F28388dConfig c;
  c.cpu1.persist_flash = c.cpu2.persist_flash = false;
  return c;
}
static Image image(const std::vector<uint16_t>& fw, bool setclock) {
  Image img;
  img.chunks.push_back(Chunk{0x080000, fw, ".text"});
  if (setclock) img.chunks.push_back(Chunk{kTiCodeBase, kTiCode, ".text:driverlib"});
  img.entry = 0x080000;
  img.has_entry = true;
  return img;
}
template <class Dev> static bool wr(Dev& d, uint32_t a, uint16_t v, bool eallow = false) {
  dt::cpu::c28x::Access acc;
  acc.eallow = eallow;
  return d.write16(a, v, acc);
}
template <class Dev> static uint16_t rd(Dev& d, uint32_t a) {
  uint16_t v = 0;
  d.read16(a, v, dt::cpu::c28x::Access{});
  return v;
}

static void write_flash(const std::filesystem::path& dir) {
  int n = 0;
  for (const Image& img : {image(kFw1, true), image(kFw2, false)}) {
    const std::string cpu = "cpu" + std::to_string(++n);
    std::filesystem::create_directories(dir / cpu);
    const std::vector<uint8_t> elf = dt::soc::c2000::write_elf(img);
    std::ofstream(dir / cpu / ("irq_" + cpu + ".out"), std::ios::binary)
        .write(reinterpret_cast<const char*>(elf.data()), std::streamsize(elf.size()));
  }
}

static void test_firmware() {
  std::printf("the FPGA interrupts CPU1 and CPU2\n");
  F28388d d(cfg());
  Fpga fpga(d);
  std::string sci;
  int ev[2] = {0, 0}, bad = 0;
  d.on_sync = [&](uint64_t) { fpga.drive(); };
  d.cpu1().on_sci_tx = [&](unsigned i, const SciFrame& f) { if (i == 0) sci += char(f.data); };
  d.set_event_sink([&](const dt::obs::Event& e) {
    if (e.type == "xint") ++ev[e.source == "f28388d_cpu2"];
    bad += e.type == "unhandled_interrupt" || e.type == "eallow_violation" || e.type == "emif_access_violation" ||
           (e.type == "unmodelled_peripheral" && e.data.at("frame") == "xint");
  });
  d.cpu1().emif(1).attach(2, &fpga);
  CHECK(d.cpu1().load_image(image(kFw1, true)));
  CHECK(d.cpu2().load_image(image(kFw2, false)));
  d.cpu2().reset("power-on");
  d.cpu1().reset("power-on");
  auto& c1 = d.cpu1();
  auto& c2 = d.cpu2();
  CHECK(d.run_until([&] { return c1.peek(0x8000) == 0xC0DE; }, 40 * kMs));
  d.run_for(1 * kMs);                                        // the last characters leave SCI-A
  std::printf("%s", sci.c_str());
  CHECK(sci == "KESME: FPGA hazir\r\nKESME: CPU1 ISR calisti\r\nKESME: CPU2 ISR calisti\r\nKESME: bitti\r\n");
  CHECK_EQ(c1.peek(0x8009), 10);                             // alone: no edge lost back to back
  CHECK_EQ(c1.peek(0x8003), 21);                             // 10 + 10 + the one CPU2 clears
  CHECK_EQ(c2.peek(0x8003), 11);
  CHECK_EQ(c2.peek(0x3B002), 1);
  CHECK_EQ(c2.peek(0x8004), 2);                              // IRQ_STATUS as CPU2's ISR read it
  CHECK_EQ(c1.peek(0x8008), 0);                              // everything cleared
  CHECK_EQ(c1.peek(0x8007), 0);
  CHECK_EQ(ev[0], 21);
  CHECK_EQ(ev[1], 11);
  CHECK_EQ(bad, 0);
  CHECK(!fpga.line() && !c1.gpio().level(kPin));

  // the FPGA raises an interrupt by itself while both cores sleep in IDLE
  CHECK(c1.cpu().idle() && c2.cpu().idle());
  fpga.status = 4;
  fpga.drive();
  d.run_for(5 * kUs);
  CHECK_EQ(c1.peek(0x8007), 1);
  CHECK_EQ(c1.peek(0x8004), 4);
  CHECK_EQ(c1.peek(0x8003), 22);
  CHECK_EQ(c2.peek(0x8003), 12);
  CHECK(!fpga.line());                                       // CPU1's ISR cleared it
  // edge -> first instructions of the ISR: some tens of SYSCLK cycles
  std::printf("XINT1CTR in the ISR: CPU1 %u, CPU2 %u SYSCLK cycles\n", c1.peek(0x8005), c2.peek(0x8005));
  CHECK(c1.peek(0x8005) > 5 && c1.peek(0x8005) < 40);
  CHECK(c2.peek(0x8005) > 5 && c2.peek(0x8005) < 40);
  // a source that is not enabled in the FPGA stays away from the pin
  fpga.status = 8;
  fpga.drive();
  d.run_for(5 * kUs);
  CHECK_EQ(c1.peek(0x8003), 22);

  // ---- debugger: breakpoint at CPU2's ISR
  uint32_t at = 0;
  d.on_debug_halt = [&](CoreId c, uint64_t) { if (c == CoreId::Cpu2) at = c2.cpu().regs().pc; };
  c2.cpu().debug_set_breakpoint(kIsr2, true);
  fpga.status = 4;
  fpga.drive();
  d.run_for(5 * kUs);
  CHECK_EQ(at, kIsr2);
  CHECK(d.debug_halted(CoreId::Cpu2));
  CHECK_EQ(c2.peek(0x8003), 12);                             // stands before the ISR's first instruction
  CHECK_EQ(c1.peek(0x8007), 2);                              // CPU1 ran on
  c2.cpu().debug_set_breakpoint(kIsr2, false);
  // the next edge arrives while CPU2 is halted: remembered in the PIE, served afterwards
  fpga.status = 4;
  fpga.drive();
  d.run_for(5 * kUs);
  CHECK_EQ(c2.peek(0x8003), 12);
  d.debug_continue(CoreId::Cpu2);
  d.run_for(5 * kUs);
  CHECK_EQ(c2.peek(0x8003), 14);
  CHECK_EQ(c1.peek(0x8007), 3);
  // stepping CPU1 through its ISR: the status is cleared exactly by the store to IRQ_STATUS
  d.debug_halt(CoreId::Cpu1);
  fpga.status = 4;
  fpga.drive();
  int steps = 0;
  while (fpga.status && steps < 40) {
    c1.cpu().debug_step(1, false);                         // into the ISR
    d.run_for(1 * kUs);
    ++steps;
    CHECK_EQ(c1.gpio().level(kPin), fpga.line());             // the pin follows within the step
  }
  CHECK(steps > 5 && steps < 40);
  CHECK_EQ(c1.peek(0x8003), 24);                             // not counted yet
  d.debug_continue(CoreId::Cpu1);
  d.run_for(5 * kUs);
  CHECK_EQ(c1.peek(0x8003), 25);

  // device reset with the interrupt set up: everything off again, the program starts over
  c1.reset("XRS");
  CHECK_EQ(rd(c1, XINTCR), 0);
  CHECK_EQ(rd(c1, INPUTXBAR + 3), 0);
  c1.poke(0x8000, 0);
  CHECK(d.run_until([&] { return c1.peek(0x8000) == 0xC0DE; }, 40 * kMs));
  CHECK_EQ(c1.peek(0x8003), 21);
  CHECK_EQ(c2.peek(0x8003), 11);
}

static void test_wiring() {
  std::printf("input X-BAR -> XINT1-5 -> PIE of each CPU\n");
  F28388d d(cfg());
  Cpu1& c1 = d.cpu1();
  Cpu2& c2 = d.cpu2();
  c1.load_image(image({0x6F00}, false));
  c1.reset("power-on");
  auto ifr = [](auto& c, unsigned k) {   // PIEIFRx bit of XINTk
    const auto l = Xint::pie_line(k);
    return (rd(c, PIEIFR + 2 * (l.group - 1)) >> (l.index - 1)) & 1;
  };
  // the X-BAR is CPU1's and EALLOW protected; CPU2's write there changes nothing
  wr(c1, INPUTXBAR + 3, 60);
  CHECK_EQ(rd(c1, INPUTXBAR + 3), 0);
  wr(c2, INPUTXBAR + 3, 61, true);
  CHECK_EQ(rd(c1, INPUTXBAR + 3), 0);
  for (unsigned k = 1; k <= 5; ++k) wr(c1, INPUTXBAR + Xint::xbar_input(k) - 1, uint16_t(60 + k), true);
  // registers of one CPU do not show on the other
  wr(c1, XINTCR, 0x0005);
  CHECK_EQ(rd(c1, XINTCR), 0x0005);
  CHECK_EQ(rd(c2, XINTCR), 0);
  c1.gpio().set_input(61, true);
  CHECK_EQ(ifr(c1, 1), 1);
  CHECK_EQ(ifr(c2, 1), 0);
  c1.gpio().set_input(61, false);
  // XINT1 falling edge on CPU2 only, XINT2-5 rising on both
  wr(c2, XINTCR, 0x0001);
  c1.gpio().set_input(61, true);
  CHECK_EQ(ifr(c2, 1), 0);
  c1.gpio().set_input(61, false);
  CHECK_EQ(ifr(c2, 1), 1);
  for (unsigned k = 2; k <= 5; ++k) {
    wr(c1, XINTCR + k - 1, 0x0005);
    wr(c2, XINTCR + k - 1, 0x0005);
    CHECK_EQ(ifr(c1, k) | ifr(c2, k), 0);
    c1.gpio().set_input(60 + k, true);
    CHECK_EQ(ifr(c1, k), 1);
    CHECK_EQ(ifr(c2, k), 1);
  }
  // the counter runs with SYSCLK (10 MHz INTOSC2 / 2 after reset) from the last edge
  const double hz = c1.clocks().clocks().sysclk_hz;
  c1.skip_to(c1.now_ps() + 100 * kUs);
  CHECK_EQ(rd(c1, XINTCTR + 1), uint64_t(hz * 100e-6) & 0xFFFF);
  // the device's own output pin as the source: a software test of the interrupt
  wr(c1, 0x7C4B, 1u << 13, true);                            // GPBDIR: GPIO61 output, low
  wr(c2, XINTCR, 0x0005);
  c2.reset("test");                                          // CPU2 alone: its XINT off, CPU1's stays
  CHECK_EQ(rd(c2, XINTCR), 0);
  CHECK_EQ(rd(c1, XINTCR), 0x0005);
  wr(c2, XINTCR, 0x000D);                                    // both edges
  wr(c1, 0x7F0B, 1u << 13);                                  // GPBSET
  CHECK_EQ(ifr(c2, 1), 1);
  // device reset: both off, no interrupt from the X-BAR falling back to GPIO0
  c1.gpio().set_input(0, true);
  c1.reset("XRS");
  CHECK_EQ(rd(c1, XINTCR), 0);
  CHECK_EQ(ifr(c1, 1), 0);
  CHECK(c1.xint().line(1) && c2.xint().line(1));             // INPUT4 = GPIO0 now, high
}

int main(int argc, char** argv) {
  if (argc == 3 && std::string(argv[1]) == "--write-flash") return write_flash(argv[2]), 0;
  test_firmware();
  test_wiring();
  std::printf("%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
