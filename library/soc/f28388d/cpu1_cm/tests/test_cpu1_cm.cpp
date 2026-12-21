// SPDX-License-Identifier: Apache-2.0
// F28388D CPU1 + CM tests (plan step M4): CPU1's view of the CPU1<->CM IPC (0x5CE40) and of the
// CM's view (0x400FD000), IPC interrupts on both sides, message RAM directions and address
// translation, CMRESCTL and the CM boot ROM modes, and the ipc_ex1_basic (c28x_cm) flow:
// CPU1 (fw_cpu1_cm.py, TI's SysCtl_setClock / SysCtl_setAuxClock / IPC_sendCommand /
// IPC_readCommand machine code) sets CMCLK to 125 MHz and boots the CM from its flash; the CM
// program (fw_cm/main_cm.c, gcc + TI driverlib_cm) answers over IPC, prints on UART0, echoes
// what it receives and sends its own command back to CPU1.
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "dt/soc/f28388d/cpu1_cm.hpp"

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
#include "fw_cpu1_cm.inc"
};
static const std::vector<uint8_t> kFwCm = {
#include "fw_cm.inc"
};
#include "fw_cm_syms.inc"
#include "../../cpu1/tests/ti_driverlib_code.inc"
#include "../../c28x_dual/tests/ti_ipc_code.inc"

constexpr uint32_t kMs = 1000000000u;   // ps
constexpr uint32_t IPCCM = 0x5CE40, CMRESCTL = 0x5DC00;
constexpr uint32_t CM_IPC = 0x400FD000;

static Image cpu1_image(const std::vector<uint16_t>& fw) {
  Image img;
  img.format = ImageFormat::Elf;
  img.chunks.push_back(Chunk{0x080000, fw, ".text"});
  img.chunks.push_back(Chunk{kTiCodeBase, kTiCode, ".text:driverlib"});
  img.chunks.push_back(Chunk{kTiIpcBase, kTiIpcCode, ".text:ipc"});
  img.entry = 0x080000;
  img.has_entry = true;
  return img;
}

struct Log {
  std::string sci, uart;
  std::vector<dt::obs::Event> ev;
  int count(const std::string& src, const std::string& t) const {
    int n = 0;
    for (auto& e : ev) n += e.source == src && e.type == t;
    return n;
  }
  const dt::obs::Event* find(const std::string& src, const std::string& t) const {
    for (auto& e : ev) if (e.source == src && e.type == t) return &e;
    return nullptr;
  }
};

static Cpu1CmConfig quiet_cfg(uint64_t sync_ps = 1000000) {
  Cpu1CmConfig c;
  c.cpu1.persist_flash = false;
  c.sync_ps = sync_ps;
  return c;
}

static void attach(Cpu1Cm& d, Log& l) {
  d.cpu1().on_sci_tx = [&l](unsigned i, const dt::soc::c2000::SciFrame& f) { if (i == 0) l.sci += char(f.data); };
  d.cm().on_uart_tx = [&l](const dt::serial::SerialFrame& f) { l.uart += char(f.data); };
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

// CM bus access as the core does it (not debug: side effects and write rights apply)
static uint32_t cmr(Cm& cm, uint32_t a) {
  uint32_t v = 0;
  dt::cpu::cortex_m4f::MemAttrs at;
  cm.read(a, 4, v, at);
  return v;
}
static bool cmw(Cm& cm, uint32_t a, uint32_t v) {
  dt::cpu::cortex_m4f::MemAttrs at;
  return cm.write(a, 4, v, at);
}

// ------------------------------------------------------------------ the full flow
static void run_flow(uint64_t sync_ps) {
  std::printf("ipc_ex1_basic (c28x_cm) + UART0, sync %.3f us\n", double(sync_ps) / 1e6);
  Cpu1Cm d(quiet_cfg(sync_ps));
  Log l;
  attach(d, l);
  CHECK(d.cpu1().load_image(cpu1_image(kFw1)));
  CHECK(d.cm().load_bytes(0x00200000, kFwCm));
  d.cpu1().reset("power-on");
  CHECK(d.cm().state() == Cm::State::Held);
  // run until CPU1 has printed its line and the CM has finished
  const bool done = d.run_until([&] { return d.cpu1().peek(0x8000) == 0xC0DE && d.cm().peek32(kCm_res) == 0xC0DE; },
                                40 * uint64_t(kMs));
  CHECK(done);
  d.run_for(3 * uint64_t(kMs));   // the last characters leave SCI-A and UART0
  // CPU1 side
  CHECK_EQ(d.cpu1().clocks().clocks().cmclk_hz, 125e6);
  CHECK_EQ(d.cm().clock_hz(), 125e6);
  CHECK_EQ(d.cpu1().peek(0x8002), uint16_t(1));                   // IPC_sendCommand returned true
  CHECK_EQ(d.cpu1().peek(0x8004), uint16_t(0x5555));              // CM's response
  CHECK_EQ(d.cpu1().peek(0x8030), uint16_t(0x3001));              // CM's command
  CHECK_EQ(d.cpu1().peek(0x8032) | (uint32_t(d.cpu1().peek(0x8033)) << 16), 0x38000u);   // addr, corrected
  CHECK_EQ(d.cpu1().peek(0x8034), uint16_t(4));
  CHECK_EQ(d.cpu1().peek(0x8036), uint16_t(1));                   // IPC_readCommand returned true
  CHECK_EQ(d.cpu1().peek(0x8038), uint16_t(0));                   // data words 0x100.. as expected
  CHECK_EQ(d.cpu1().peek(0x803A), uint16_t(1));                   // isr_cm1 once
  CHECK_EQ(l.sci, std::string("CPU1: CM yanit verdi\r\n"));
  // CM side: TI's IPC_readCommand translated CPU1's 0x39000 to 0x20080000
  CHECK_EQ(d.cm().peek32(kCm_res + 4), 0x1001u);                  // command
  CHECK_EQ(d.cm().peek32(kCm_res + 8), 0x20080000u);              // addr
  CHECK_EQ(d.cm().peek32(kCm_res + 12), 10u);                     // data
  CHECK_EQ(d.cm().peek32(kCm_res + 16), 0x5555u);                 // status
  CHECK_EQ(d.cm().peek32(kCm_res + 20), 1u);                      // IPC_ISR0 once
  CHECK_EQ(d.cm().peek32(kCm_res + 24), 1u);                      // IPC_sendCommand true
  CHECK_EQ(d.cm().peek32(kCm_res + 28), 0x7777u);                 // CPU1's response
  CHECK_EQ(d.cm().peek32(kCm_res + 40), kCm_vectorTableFlash);    // VTOR after Interrupt_setVectorTableOffset
  CHECK_EQ(d.cm().peek32(0xE000ED08), kCm_vectorTableRAM);        // TI's Interrupt_registerHandler moved it
  CHECK_EQ(l.uart, std::string("CM: hazir\r\nCM: CPU1 komutu dogru\r\nCM: CPU1 yaniti 00007777 dogru\r\n"));
  CHECK_EQ(d.cm().uart().baud() > 115000 && d.cm().uart().baud() < 116000, true);
  CHECK(d.cm().running());
  CHECK_EQ(d.cm().boot_kind(), std::string("flash"));
  // events: CM released once, boot from sector 0
  CHECK_EQ(l.count("f28388d_cpu1", "cm_reset"), 1);
  const dt::obs::Event* b = l.find("f28388d_cm", "cm_boot");
  CHECK(b != nullptr);
  if (b) {
    CHECK_EQ(b->data.at("bootmode"), std::string("0x5a007d03"));
    CHECK_EQ(b->data.at("entry"), std::string("0x00200000"));
    CHECK_EQ(b->data.at("freq_mhz"), std::string("125"));
  }
  CHECK_EQ(l.count("f28388d_cm", "bus_error"), 0);
  CHECK_EQ(l.count("f28388d_cm_m4", "cpu_fault"), 0);
  CHECK_EQ(l.count("f28388d_cpu1", "ipc_write_denied"), 0);
  CHECK_EQ(l.count("f28388d_cm", "ipc_write_denied"), 0);
  // UART0 echo: three characters in, the same three out (UART_ISR, RX and RX time-out). First let
  // the last text leave the TX FIFO (UART_writeCharNonBlocking drops a character on a full FIFO).
  CHECK(d.run_until([&] { return d.cm().uart().tx_fifo_count() == 0 && !d.cm().uart().tx_shifting(); }, 10 * uint64_t(kMs)));
  l.uart.clear();
  const uint64_t bit = uint64_t(d.cm().uart().bit_time_s() * double(kPsPerS));
  for (char c : std::string("Ab7")) {
    d.cm().uart_receive_char(uint8_t(c));
    d.run_for(10 * bit + 1);
  }
  d.run_for(2 * uint64_t(kMs));
  CHECK_EQ(l.uart, std::string("Ab7"));
  CHECK_EQ(d.cm().peek32(kCm_res + 36), 3u);
  // SysTick 1 ms from CMCLK: ticks follow the time
  const uint32_t t0 = d.cm().peek32(kCm_res + 32);
  d.run_for(10 * uint64_t(kMs));
  const uint32_t t1 = d.cm().peek32(kCm_res + 32);
  CHECK_EQ(t1 - t0 >= 9 && t1 - t0 <= 11, true);
  // CM in WFI between interrupts
  CHECK(d.cm().core().state() == dt::cpu::cortex_m4f::State::Sleeping ||
        d.cm().core().state() == dt::cpu::cortex_m4f::State::Running);
}

// ------------------------------------------------------------------ device reset, flash folders
static void test_reset_and_folders() {
  std::printf("CPU1 device reset holds the CM; flash folders\n");
  const fs::path dir = fs::temp_directory_path() / "dt_f28388d_cpu1_cm_test";
  fs::remove_all(dir);
  fs::create_directories(dir / "cpu1");
  fs::create_directories(dir / "cm");
  {
    // CPU1: the C2000 loader's ELF writer; CM: raw binary (loaded at 0x00200000)
    const std::vector<uint8_t> elf = dt::soc::c2000::write_elf(cpu1_image(kFw1));
    std::ofstream e(dir / "cpu1" / "fw.out", std::ios::binary);
    e.write(reinterpret_cast<const char*>(elf.data()), std::streamsize(elf.size()));
    std::ofstream f(dir / "cm" / "fw_cm.bin", std::ios::binary);
    f.write(reinterpret_cast<const char*>(kFwCm.data()), std::streamsize(kFwCm.size()));
  }
  Cpu1CmConfig c = quiet_cfg();
  c.cpu1.flash_dir = (dir / "cpu1").string();
  c.cm.flash_dir = (dir / "cm").string();
  Cpu1Cm d(c);
  Log l;
  attach(d, l);
  std::string e1, e2;
  CHECK(d.power_on(&e1, &e2));
  CHECK_EQ(e2, std::string(""));
  CHECK(d.run_until([&] { return d.cm().peek32(kCm_res) == 0xC0DE && d.cpu1().peek(0x8000) == 0xC0DE; }, 40 * uint64_t(kMs)));
  d.run_for(3 * uint64_t(kMs));
  CHECK_EQ(l.uart, std::string("CM: hazir\r\nCM: CPU1 komutu dogru\r\nCM: CPU1 yaniti 00007777 dogru\r\n"));
  // XRS of CPU1: CM back in reset, IPC registers cleared, the flow runs again
  d.cpu1().reset("XRS");
  CHECK(d.cm().state() == Cm::State::Held);
  d.cpu1().poke(0x8000, 0);                 // RAM keeps its contents over a reset: clear the markers
  d.cm().poke32(kCm_res, 0);
  CHECK_EQ(rd32(d.cpu1(), IPCCM + 0x22), 0u);
  CHECK_EQ(rd(d.cpu1(), CMRESCTL) & 3u, 1u);
  l.uart.clear();
  l.sci.clear();
  CHECK(d.run_until([&] { return d.cm().peek32(kCm_res) == 0xC0DE && d.cpu1().peek(0x8000) == 0xC0DE; }, 40 * uint64_t(kMs)));
  d.run_for(3 * uint64_t(kMs));
  CHECK_EQ(l.uart, std::string("CM: hazir\r\nCM: CPU1 komutu dogru\r\nCM: CPU1 yaniti 00007777 dogru\r\n"));
  CHECK_EQ(l.sci, std::string("CPU1: CM yanit verdi\r\n"));
  fs::remove_all(dir);
}

// ------------------------------------------------------------------ IPC registers, both views
static void test_ipc_registers() {
  std::printf("CPU1<->CM IPC registers (hw_ipc.h C28x 0x5CE40 and CM 0x400FD000)\n");
  Cpu1Cm d(quiet_cfg());
  Log l;
  attach(d, l);
  Image img;
  img.chunks.push_back(Chunk{0x080000, {0x6F00}, ".text"});
  d.cpu1().load_image(img);
  d.cpu1().reset("power-on");
  Cpu1& c1 = d.cpu1();
  Cm& cm = d.cm();
  // CPU1 SET flags 0, 7, 8, 20 -> CPU1 FLG, CM STS; CM interrupt lines 0-7 follow the flags
  CHECK(wr32(c1, IPCCM + 0x04, 0x00100181));
  CHECK_EQ(rd32(c1, IPCCM + 0x08), 0x00100181u);
  CHECK_EQ(cmr(cm, CM_IPC + 0x04), 0x00100181u);
  CHECK_EQ(cmr(cm, CM_IPC + 0x10), 0u);
  CHECK(cm.core().exception_pending(16 + 29));      // INT_CPU1TOCMIPC0
  CHECK(cm.core().exception_pending(16 + 36));      // INT_CPU1TOCMIPC7
  CHECK(!cm.core().exception_pending(16 + 30));
  // CM ACK flag 0 -> cleared for CPU1 too; CPU1 CLR flag 20
  CHECK(cmw(cm, CM_IPC + 0x00, 0x1));
  CHECK_EQ(rd32(c1, IPCCM + 0x08), 0x00100180u);
  CHECK(wr32(c1, IPCCM + 0x06, 0x00100000));
  CHECK_EQ(cmr(cm, CM_IPC + 0x04), 0x180u);
  // CM -> CPU1 flags 1, 7 and 9 -> CPU1 STS; PIE INT11.10 and 11.16 (PIEIFR11 bits 9 and 15)
  CHECK(cmw(cm, CM_IPC + 0x08, 0x282));
  CHECK_EQ(rd32(c1, IPCCM + 0x02), 0x282u);
  CHECK_EQ(cmr(cm, CM_IPC + 0x10), 0x282u);
  CHECK_EQ(rd(c1, 0x0CE1 + 2 * 11), uint16_t(0x8200));   // PIEIFR11
  CHECK_EQ(rd(c1, 0x0CE1 + 2 * 1) & 0xF000u, 0u);        // no CPU1<->CPU2 interrupt
  CHECK(wr32(c1, IPCCM + 0x00, 0x282));                   // CPU1 ACK
  CHECK_EQ(cmr(cm, CM_IPC + 0x10), 0u);
  CHECK(cmw(cm, CM_IPC + 0x0C, 0x0));                     // CLR of nothing
  // command registers: CPU1 writes SENDCOM/ADDR/DATA and its REPLY, CM reads them as RECV
  CHECK(wr32(c1, IPCCM + 0x10, 0x1001));
  CHECK(wr32(c1, IPCCM + 0x12, 0x40));
  CHECK(wr32(c1, IPCCM + 0x14, 10));
  CHECK(wr32(c1, IPCCM + 0x1E, 0x7777));
  CHECK_EQ(cmr(cm, CM_IPC + 0x20), 0x1001u);
  CHECK_EQ(cmr(cm, CM_IPC + 0x24), 0x40u);
  CHECK_EQ(cmr(cm, CM_IPC + 0x28), 10u);
  CHECK_EQ(cmr(cm, CM_IPC + 0x3C), 0x7777u);
  CHECK(cmw(cm, CM_IPC + 0x30, 0x3001));
  CHECK(cmw(cm, CM_IPC + 0x34, 0x80));
  CHECK(cmw(cm, CM_IPC + 0x38, 4));
  CHECK(cmw(cm, CM_IPC + 0x2C, 0x5555));
  CHECK(cmw(cm, CM_IPC + 0x40, 0xB007));                  // BOOTSTS
  CHECK_EQ(rd32(c1, IPCCM + 0x18), 0x3001u);
  CHECK_EQ(rd32(c1, IPCCM + 0x1A), 0x80u);
  CHECK_EQ(rd32(c1, IPCCM + 0x1C), 4u);
  CHECK_EQ(rd32(c1, IPCCM + 0x16), 0x5555u);
  CHECK_EQ(rd32(c1, IPCCM + 0x20), 0xB007u);
  // write rights: the other side's registers do not change
  CHECK(cmw(cm, CM_IPC + 0x20, 0xDEAD));
  CHECK(cmw(cm, CM_IPC + 0x44, 0xDEAD));
  CHECK_EQ(rd32(c1, IPCCM + 0x10), 0x1001u);
  CHECK_EQ(l.count("f28388d_cm", "ipc_write_denied"), 2);
  CHECK(wr32(c1, IPCCM + 0x18, 0xDEAD));
  CHECK_EQ(cmr(cm, CM_IPC + 0x30), 0x3001u);
  CHECK_EQ(l.count("f28388d_cpu1", "ipc_write_denied"), 1);
  // BOOTMODE: CPU1 writes, CM reads
  CHECK(wr32(c1, IPCCM + 0x22, 0x5A007D05));
  CHECK_EQ(cmr(cm, CM_IPC + 0x44), 0x5A007D05u);
  // 0x5CE40 has no PUMPREQUEST; the CM's PUMPREQUEST is the device's one semaphore
  CHECK(wr32(c1, IPCCM + 0x24, 0x5A5A0002));
  CHECK_EQ(rd32(c1, 0x5CE24), 0u);
  CHECK(cmw(cm, CM_IPC + 0x48, 0x5A5A0003));
  CHECK_EQ(rd32(c1, 0x5CE24), 3u);
  CHECK(cmw(cm, CM_IPC + 0x48, 0x00000001));              // no key: no change
  CHECK_EQ(cmr(cm, CM_IPC + 0x48), 3u);
  // one IPC counter: CPU1's two blocks and the CM read the same count
  d.run_for(uint64_t(kMs));
  const uint32_t a = rd32(c1, 0x5CE0C);
  const uint32_t b = rd32(c1, IPCCM + 0x0C);
  const uint32_t c = cmr(cm, CM_IPC + 0x18);
  CHECK(a > 0);
  CHECK_EQ(a, b);
  CHECK_EQ(a, c);
  CHECK_EQ(cmr(cm, CM_IPC + 0x1C), 0u);
}

// ------------------------------------------------------------------ message RAMs
static void test_message_rams() {
  std::printf("CPU1<->CM message RAMs (0x39000 -> 0x20080000, 0x20082000 -> 0x38000)\n");
  Cpu1Cm d(quiet_cfg());
  Log l;
  attach(d, l);
  Image img;
  img.chunks.push_back(Chunk{0x080000, {0x6F00}, ".text"});
  d.cpu1().load_image(img);
  d.cpu1().reset("power-on");
  Cpu1& c1 = d.cpu1();
  Cm& cm = d.cm();
  CHECK(wr(c1, 0x39000, 0x5678));
  CHECK(wr(c1, 0x39001, 0x1234));
  CHECK(wr(c1, 0x397FF, 0xBEEF));
  CHECK_EQ(cmr(cm, 0x20080000), 0x12345678u);
  CHECK_EQ(cmr(cm, 0x20080FFC) >> 16, 0xBEEFu);
  CHECK(cmw(cm, 0x20080000, 0xDEAD));                     // read only for the CM
  CHECK_EQ(rd(c1, 0x39000), uint16_t(0x5678));
  CHECK_EQ(l.count("f28388d_cm", "ram_write_denied"), 1);
  CHECK(cmw(cm, 0x20082004, 0xCAFEF00D));
  CHECK_EQ(rd(c1, 0x38002), uint16_t(0xF00D));
  CHECK_EQ(rd(c1, 0x38003), uint16_t(0xCAFE));
  CHECK(wr(c1, 0x38002, 0x1111));                         // read only for CPU1
  CHECK_EQ(cmr(cm, 0x20082004), 0xCAFEF00Du);
  // MSGxINIT bit 8 (CPU1TOCMMSGRAM0) clears CPU1->CM RAM 0 for the CM too
  CHECK(wr32(c1, 0x5F472, 0x100, true));
  CHECK_EQ(cmr(cm, 0x20080000), 0u);
}

// ------------------------------------------------------------------ CMRESCTL and boot modes
static void test_boot_modes() {
  std::printf("CMRESCTL (key, EALLOW, RESETSTS) and CM boot ROM modes\n");
  struct M { uint32_t mode; uint32_t entry; const char* kind; };
  const M modes[] = {{0x03, 0x00200000, "flash"}, {0x23, 0x00210000, "flash"}, {0x43, 0x00250000, "flash"},
                     {0x63, 0x0027C000, "flash"}, {0x0A, 0x00200000, "flash"}, {0x05, 0x20000800, "s0ram"},
                     {0x2000C, 0x20000800, "msgram_copy"}};
  for (const M& m : modes) {
    Cpu1Cm d(quiet_cfg());
    Log l;
    attach(d, l);
    Image img;
    img.chunks.push_back(Chunk{0x080000, {0x6F00}, ".text"});
    d.cpu1().load_image(img);
    d.cpu1().reset("power-on");
    Cpu1& c1 = d.cpu1();
    Cm& cm = d.cm();
    // code at every entry: "b ." (0xE7FE)
    for (uint32_t a : {0x00200000u, 0x00210000u, 0x00250000u, 0x0027C000u, 0x20000800u})
      cm.load_bytes(a, {0xFE, 0xE7});
    if (m.kind == std::string("msgram_copy")) {   // CPU1 puts "movs r0,#7 ; b ." into its message RAM
      CHECK(wr(c1, 0x39000, 0x2007));
      CHECK(wr(c1, 0x39001, 0xE7FE));
      cm.poke32(0x20000800, 0);
    }
    CHECK_EQ(rd(c1, CMRESCTL) & 3u, 1u);                  // held: RESET = 1, RESETSTS = 0
    CHECK(wr32(c1, CMRESCTL, 0xA5A50000));                 // no EALLOW: no effect
    CHECK(cm.state() == Cm::State::Held);
    CHECK(wr32(c1, CMRESCTL, 0x00000000, true));            // no key: no effect
    CHECK(cm.state() == Cm::State::Held);
    CHECK(wr32(c1, CMRESCTL, 0xA5A50000, true));            // release before the boot mode: boot ROM waits
    CHECK_EQ(rd(c1, CMRESCTL) & 3u, 2u);
    CHECK(cm.state() == Cm::State::BootWait);
    d.run_for(5 * 1000000ull);
    CHECK(cm.state() == Cm::State::BootWait);
    CHECK(wr32(c1, IPCCM + 0x22, 0x5A007D00 | m.mode));    // Device_bootCM order reversed: still boots
    CHECK(wr32(c1, IPCCM + 0x04, 1));
    d.run_for(5 * 1000000ull);
    CHECK(cm.running());
    CHECK_EQ(cm.boot_kind(), std::string(m.kind));
    CHECK_EQ(rd32(c1, IPCCM + 0x08) & 1u, 0u);             // boot ROM acknowledged flag 0
    const bool copy = m.kind == std::string("msgram_copy");
    CHECK_EQ(cm.core().r(15), m.entry + (copy ? 2u : 0u));   // copied code: "movs r0,#7" ran, then "b ."
    CHECK_EQ(cm.core().r(13), 0x20000800u);
    if (m.kind == std::string("msgram_copy")) CHECK_EQ(cm.core().r(0), 7u);
    // hold again with RESET = 1
    CHECK(wr32(c1, CMRESCTL, 0xA5A50001, true));
    CHECK(cm.state() == Cm::State::Held);
    CHECK_EQ(rd(c1, CMRESCTL) & 3u, 1u);
  }
  {
    // unknown mode: boot ROM waits, reported once
    Cpu1Cm d(quiet_cfg());
    Log l;
    attach(d, l);
    Image img;
    img.chunks.push_back(Chunk{0x080000, {0x6F00}, ".text"});
    d.cpu1().load_image(img);
    d.cpu1().reset("power-on");
    CHECK(wr32(d.cpu1(), IPCCM + 0x22, 0x5A007D0B));        // user OTP: not modelled
    CHECK(wr32(d.cpu1(), IPCCM + 0x04, 1));
    CHECK(wr32(d.cpu1(), CMRESCTL, 0xA5A50000, true));
    d.run_for(5 * 1000000ull);
    CHECK(d.cm().state() == Cm::State::BootWait);
    CHECK_EQ(l.count("f28388d_cm", "boot_mode_not_modelled"), 1);
    // wrong key in 31:24: no boot
    CHECK(wr32(d.cpu1(), IPCCM + 0x22, 0x00007D03));
    d.run_for(5 * 1000000ull);
    CHECK(d.cm().state() == Cm::State::BootWait);
    CHECK(wr32(d.cpu1(), IPCCM + 0x22, 0x5A007D03));
    d.run_for(5 * 1000000ull);
    CHECK(d.cm().running());
  }
}

int main() {
  test_ipc_registers();
  test_message_rams();
  test_boot_modes();
  for (uint64_t s : {10000ull, 1000000ull, 20000000ull}) run_flow(s);
  test_reset_and_folders();
  std::printf("%d checks passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
