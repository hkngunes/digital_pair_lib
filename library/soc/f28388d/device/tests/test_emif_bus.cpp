// SPDX-License-Identifier: Apache-2.0
// EMIF1 as the data bus of the F28388D's C28x cores (plain C++, no SystemC): CPU1 and CPU2 run
// fw_emif.py's programs against a register file on EMIF1 CS2 (the same programs run on the board
// file with the Cyclone V in library/sim/tests/test_board_f28388d.cpp). Also: time the CPU waits
// for a bus cycle, EMIF1 ownership per core, extended wait, debugger view, clock divider, reset.
//   test_f28388d_emif_bus --write-flash DIR   writes the two programs as DIR/cpu1/emif_cpu1.out and
//   DIR/cpu2/emif_cpu2.out (this is how boards/f28388d_kart/flash_emif was made)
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
#include "fw_emif_cpu1.inc"
};
static const std::vector<uint16_t> kFw2 = {
#include "fw_emif_cpu2.inc"
};
#include "../../cpu1/tests/ti_driverlib_code.inc"

constexpr uint64_t kMs = 1000000000ull, kUs = 1000000ull;   // ps
constexpr uint32_t CS2_CR = 0x47008, WCCR = 0x47002, INT_RAW = 0x47020, MSEL = 0x5F4C4;

// ID at byte 0 (read only), the rest memory: what the firmware needs of the FPGA.
struct RegFile : emif::SramDevice {
  RegFile() : SramDevice(0x4000) { mem()[0] = 0xA7; mem()[1] = 0xC5; mem()[3] = 0x01; }
  bool write(uint32_t off, const uint8_t* d, unsigned n, unsigned& w) override {
    ++writes;
    return off < 4 ? (w = 0, true) : SramDevice::write(off, d, n, w);
  }
  bool read(uint32_t off, uint8_t* d, unsigned n, unsigned& w) override { ++reads; return SramDevice::read(off, d, n, w); }
  unsigned reads = 0, writes = 0;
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
template <class Dev> static void wr32(Dev& d, uint32_t a, uint32_t v, bool eallow = false) {
  wr(d, a, uint16_t(v), eallow);
  wr(d, a + 1, uint16_t(v >> 16), eallow);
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
    std::ofstream(dir / cpu / ("emif_" + cpu + ".out"), std::ios::binary)
        .write(reinterpret_cast<const char*>(elf.data()), std::streamsize(elf.size()));
  }
}

static void test_firmware() {
  std::printf("CPU1 and CPU2 on EMIF1 CS2\n");
  F28388d d(cfg());
  std::string sci;
  int denied = 0, open_bus = 0;
  d.cpu1().on_sci_tx = [&](unsigned i, const SciFrame& f) { if (i == 0) sci += char(f.data); };
  d.set_event_sink([&](const dt::obs::Event& e) {
    denied += e.type == "emif_access_violation";
    open_bus += e.type == "emif_open_bus";
  });
  CHECK(d.cpu1().load_image(image(kFw1, true)));
  CHECK(d.cpu2().load_image(image(kFw2, false)));
  d.cpu2().reset("power-on");
  d.cpu1().reset("power-on");
  d.run_for(5 * kMs);                                        // nothing answers on CS2 yet
  CHECK_EQ(sci.size(), 0);
  CHECK_EQ(open_bus, 1);
  CHECK_EQ(d.cpu1().emif(1).msel(), emif::MSEL_CPU1_G);
  RegFile fpga;
  d.cpu1().emif(1).attach(2, &fpga);                         // "the FPGA is configured now"
  CHECK(d.run_until([&] { return d.cpu1().peek(0x8000) == 0xC0DE && d.cpu2().peek(0x8000) == 0xC0DE; }, 40 * kMs));
  d.run_for(1 * kMs);                                        // the last characters leave SCI-A
  std::printf("%s", sci.c_str());
  CHECK(sci == "EMIF: FPGA hazir\r\nEMIF: register ve RAM testi gecti\r\nEMIF: CPU2 FPGA'ya yazdi\r\nEMIF: bitti\r\n");
  auto& c1 = d.cpu1();
  CHECK_EQ(c1.peek(0x8002), 0xC5A7);
  CHECK_EQ(c1.peek(0x8003), 0x0100);
  CHECK_EQ(c1.peek(0x8005), 0);
  for (unsigned k = 0; k < 8; ++k) CHECK_EQ(c1.peek(0x8010 + k), 0x1111 * (k + 1));
  CHECK_EQ(c1.peek32(0x8018), 0xCAFE1234);
  CHECK_EQ(c1.peek(0x8006), 0xC5A7);                         // what CPU2 read, back through the FPGA
  CHECK_EQ(c1.peek(0x8007), 0x5555);                         // CPU2's write without EMIF1: no effect
  CHECK_EQ(denied, 1);
  CHECK_EQ(c1.emif(1).msel(), emif::MSEL_CPU1_NG);
  CHECK_EQ(fpga.mem()[0x1000] | fpga.mem()[0x1001] << 8, 0x2500);
  CHECK_EQ(fpga.mem()[0x11FE] | fpga.mem()[0x11FF] << 8, 0x2500 + 3 * 255);
  // debugger view of the window: the data, no bus cycle; a poke lands in the device
  const unsigned r0 = fpga.reads, w0 = fpga.writes;
  CHECK_EQ(c1.peek(0x100000), 0xC5A7);
  c1.poke(0x100009, 0xBEEF);
  CHECK_EQ(d.cpu2().peek(0x100009), 0xBEEF);
  CHECK_EQ(fpga.reads, r0);
  CHECK_EQ(fpga.writes, w0);
}

// MOVL XAR4,#0x100000; MOV *+XAR4[0],#0x1234; MOV AL,*+XAR4[0]; ADDB AL,#1 ... then ESTOP0
static uint64_t elapsed_ns(uint32_t cs_cr, uint16_t perclkdiv, emif::SramDevice& mem, uint32_t wccr = 0x80, uint64_t* cycles = nullptr) {
  Cpu1Config c;
  c.persist_flash = false;
  Cpu1 d(c);
  d.emif(1).attach(2, &mem);
  Image img;
  img.chunks.push_back(Chunk{0x080000, {0x8f10, 0x0000, 0x28c4, 0x1234, 0x92c4, 0x7625}, ".text"});
  img.entry = 0x080000;
  img.has_entry = true;
  d.load_image(img);
  d.reset("power-on");
  wr(d, 0x7029, 0x0068, true);
  wr(d, 0x5D222, 0x0000, true);                              // SYSCLK 10 MHz (INTOSC2)
  wr(d, 0x5D226, perclkdiv, true);
  wr32(d, CS2_CR, cs_cr);
  wr32(d, WCCR, wccr);
  const uint64_t t0 = d.now_ps(), k0 = d.cpu().cycles();
  d.run_for(10 * kMs);
  CHECK(d.stopped());
  CHECK_EQ(d.cpu().regs().al(), 0x1234);
  if (cycles) *cycles = d.cpu().cycles() - k0;
  if (rd(d, INT_RAW) & 1) return 0;                          // asynchronous timeout: flagged by 0
  return (d.now_ps() - t0) / 1000;
}

static void test_timing() {
  std::printf("the CPU waits for the EMIF cycles\n");
  emif::SramDevice mem(0x1000);
  uint64_t cyc = 0;
  // reset timings: write 16 + 64 + 8, read 88, turnaround 4 = 180 EMxCLK
  const uint64_t slow = elapsed_ns(0x3FFFFFFD, 0x51, mem, 0x80, &cyc);
  CHECK_EQ(slow, cyc * 100 + 180 * 200);                     // EMIF1CLK = SYSCLK / 2 = 5 MHz
  CHECK_EQ(elapsed_ns(0x3FFFFFFD, 0x41, mem), cyc * 100 + 180 * 100);   // EMIF1CLKDIV = 0: /1
  // fastest: 3 + 3 + 1
  CHECK_EQ(elapsed_ns(0x00000001, 0x51, mem), cyc * 100 + 7 * 200);
  // the device holds EMxWAIT 5 cycles: counted only with EW = 1
  mem.set_wait(5);
  CHECK_EQ(elapsed_ns(0x00000001, 0x51, mem), cyc * 100 + 7 * 200);
  CHECK_EQ(elapsed_ns(0x40000001, 0x51, mem), cyc * 100 + (7 + 10) * 200);
  mem.set_wait(17);
  CHECK_EQ(elapsed_ns(0x40000001, 0x51, mem, 0), 0);         // MAX_EXT_WAIT 0: 16 cycles -> INT_RAW.AT
}

static void test_owner() {
  std::printf("EMIF1MSEL: which core writes EMIF1\n");
  F28388d d(cfg());
  RegFile fpga;
  d.cpu1().emif(1).attach(2, &fpga);
  d.cpu1().load_image(image({0x6F00}, false));
  d.cpu1().reset("power-on");
  Cpu1& c1 = d.cpu1();
  Cpu2& c2 = d.cpu2();
  // registers: both read, only the holder writes
  wr32(c1, CS2_CR, 0x40000001);
  CHECK_EQ(rd(c2, CS2_CR), 0x0001);
  wr32(c2, CS2_CR, 0x3FFFFFFD);
  CHECK_EQ(rd(c1, CS2_CR), 0x0001);
  // CPU2 cannot be given EMIF1 by CPU1, it grabs it itself; EALLOW needed
  wr32(c1, MSEL, 0x93A5CE72, true);
  CHECK_EQ(rd(c1, MSEL), 0);
  wr32(c2, MSEL, 0x93A5CE72);
  CHECK_EQ(rd(c2, MSEL), 0);
  wr32(c2, MSEL, 0x93A5CE72, true);
  CHECK_EQ(rd(c1, MSEL), 2);
  wr(c2, 0x100010, 0x2222);
  wr(c1, 0x100010, 0x1111);                                  // ignored
  CHECK_EQ(rd(c1, 0x100010), 0x2222);                        // reading is allowed
  wr32(c1, MSEL, 0x93A5CE71, true);                          // not while CPU2 holds it
  CHECK_EQ(rd(c1, MSEL), 2);
  // MEMCFG around EMIFxCONFIG still works (GS0 RAM init, ACCESSPROTECTION storage)
  wr(c1, 0x5F452, 0x0001, true);
  CHECK_EQ(rd(c1, 0x5F454) & 1, 1);
  wr(c1, 0x5F500, 0x0003, true);
  CHECK_EQ(rd(c1, 0x5F500), 3);
  // device reset: CPU1 again, registers at reset values
  c1.reset("XRS");
  CHECK_EQ(rd(c1, MSEL), 0);
  CHECK_EQ(rd(c1, CS2_CR), 0xFFFD);
  // EMIF2 is CPU1's: registers and CS2 at 0x2000
  emif::SramDevice m2(0x2000);
  c1.emif(2).attach(2, &m2);
  wr(c1, 0x2005, 0x4321);
  CHECK_EQ(m2.mem()[10] | m2.mem()[11] << 8, 0x4321);
  CHECK_EQ(rd(c1, 0x47808), 0xFFFD);
}

int main(int argc, char** argv) {
  if (argc == 3 && std::string(argv[1]) == "--write-flash") return write_flash(argv[2]), 0;
  test_firmware();
  test_timing();
  test_owner();
  std::printf("%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
