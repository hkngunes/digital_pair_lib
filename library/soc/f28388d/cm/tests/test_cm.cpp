// SPDX-License-Identifier: Apache-2.0
// F28388D CM subsystem tests (plan step M4), CM alone (own SharedC28x): memory map and write
// rights, bus errors, unmodelled peripheral windows, the Cortex-M4 as configured for the CM
// (no FPU -> NOCP, 64 interrupts, 3 priority bits, CPUID, bit-band), UART0 at CMCLK, boot ROM
// vector table, debugger boot, SYSRESETREQ, clock and time, flash folder loading.
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "dt/soc/f28388d/cm.hpp"

using namespace dt::soc::f28388d;
namespace fs = std::filesystem;
namespace m4 = dt::cpu::cortex_m4f;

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

constexpr uint64_t kUs = 1000000, kMs = 1000000000;
struct Log {
  std::vector<dt::obs::Event> ev;
  std::string tx;
  int count(const std::string& t) const { int n = 0; for (auto& e : ev) n += e.type == t; return n; }
};
static void attach(Cm& cm, Log& l) {
  cm.set_event_sink([&l](const dt::obs::Event& e) { l.ev.push_back(e); });
  cm.on_uart_tx = [&l](const dt::serial::SerialFrame& f) { l.tx += char(f.data); };
}
static bool rd(Cm& cm, uint32_t a, uint32_t& v, unsigned size = 4) {
  m4::MemAttrs at;
  return cm.read(a, size, v, at);
}
static uint32_t rd(Cm& cm, uint32_t a) { uint32_t v = 0; rd(cm, a, v); return v; }
static bool wr(Cm& cm, uint32_t a, uint32_t v, unsigned size = 4) {
  m4::MemAttrs at;
  return cm.write(a, size, v, at);
}
static std::vector<uint8_t> thumb(std::initializer_list<uint16_t> hw) {
  std::vector<uint8_t> b;
  for (uint16_t h : hw) { b.push_back(uint8_t(h)); b.push_back(uint8_t(h >> 8)); }
  return b;
}
// Debugger boot at `entry` with the given code there.
static void start(Cm& cm, uint32_t entry, std::initializer_list<uint16_t> code) {
  cm.load_bytes(entry, thumb(code));
  cm.release();
}

static void test_memory_map() {
  std::printf("CM memory map (hw_memmap.h, 2838x_FLASH_lnk_cm.cmd), write rights, bus errors\n");
  CmConfig c;
  Cm cm(c);
  Log l;
  attach(cm, l);
  struct R { uint32_t a; bool w; };
  for (R r : {R{0x1FFFC000, true}, R{0x1FFFFFFC, true}, R{0x20000000, true}, R{0x20013FFC, true},
              R{0x20082000, true}, R{0x20082FFC, true}, R{0x20086000, true}}) {
    CHECK(wr(cm, r.a, 0xA5A50000 | (r.a & 0xFFFF)));
    CHECK_EQ(rd(cm, r.a), 0xA5A50000 | (r.a & 0xFFFF));
  }
  // read-only for the CM: flash (no flash API), boot ROM, CPU1->CM and CPU2->CM message RAM
  for (uint32_t a : {0x00200000u, 0x0027FFFCu, 0x00000100u, 0x20080000u, 0x20084000u}) {
    const uint32_t before = rd(cm, a);
    CHECK(wr(cm, a, 0x12345678));
    CHECK_EQ(rd(cm, a), before);
  }
  CHECK_EQ(l.count("ram_write_denied"), 4);                 // once per region (flash twice)
  CHECK_EQ(rd(cm, 0x00200000), 0xFFFFFFFFu);              // erased flash
  // byte and halfword access
  CHECK(wr(cm, 0x20000011, 0xAB, 1));
  CHECK(wr(cm, 0x20000012, 0xCDEF, 2));
  CHECK_EQ(rd(cm, 0x20000010) & 0xFFFFFF00u, 0xCDEFAB00u);
  // holes: bus error (reported once per 4 KB page)
  uint32_t v = 0;
  for (uint32_t a : {0x00080000u, 0x1FFF0000u, 0x20014000u, 0x20088000u, 0x30000000u, 0x40001000u, 0x60000000u}) {
    CHECK(!rd(cm, a, v));
    CHECK(!wr(cm, a, 0));
  }
  CHECK_EQ(l.count("bus_error"), 7);
  // unmodelled peripheral windows keep what is written, reported once each
  CHECK(wr(cm, 0x400FC000, 0x1234));                      // CMSYSCTL
  CHECK(wr(cm, 0x400FC004, 0x5678));
  CHECK_EQ(rd(cm, 0x400FC000), 0x1234u);
  CHECK(wr(cm, 0x40080000 + 0x29 * 0, 0x68));             // WD
  CHECK(wr(cm, 0x40084000, 1));                           // CPU timer 0
  CHECK(wr(cm, 0x400FD080, 1));                           // CM<->CPU2 IPC (outside the plan)
  CHECK_EQ(l.count("unmodelled_peripheral"), 4);
  CHECK(wr(cm, 0x400FC002, 0xAA, 1));                     // byte write merges
  CHECK_EQ(rd(cm, 0x400FC000), 0x00AA1234u);
  // the boot ROM model's vector table: SP = 0x20000800, every vector -> "b ." at 0x200
  CHECK_EQ(rd(cm, 0x0), 0x20000800u);
  CHECK_EQ(rd(cm, 0x4), 0x201u);
  CHECK_EQ(rd(cm, 0x4 * 79), 0x201u);
  CHECK_EQ(rd(cm, 0x200) & 0xFFFF, 0xE7FEu);
  // as unmodelled_as_storage = false: bus error
  CmConfig c2;
  c2.unmodelled_as_storage = false;
  Cm cm2(c2);
  CHECK(!wr(cm2, 0x400FC000, 1));
}

static void test_core_config() {
  std::printf("Cortex-M4 as the CM: CPUID, 64 interrupts, 3 priority bits, no FPU, bit-band\n");
  CmConfig c;
  c.boot = "debugger";
  Cm cm(c);
  Log l;
  attach(cm, l);
  // movw r0,#0 (0xF240 0x0000) ; b . ; code at 0x20000800 run by the debugger boot from RAM
  cm.load_bytes(0x00200000, thumb({0xE7FE}));
  cm.release();
  CHECK(cm.running());
  CHECK_EQ(cm.core().r(15), 0x00200000u);                 // no image entry: flash start
  CHECK_EQ(cm.core().r(13), 0x20000800u);
  CHECK_EQ(cm.peek32(0xE000ED00), 0x410FC241u);           // CPUID
  CHECK_EQ(cm.peek32(0xE000E004), 1u);                    // ICTR: 64 interrupts
  CHECK(cm.poke32(0xE000E100, 0xFFFFFFFF));               // ISER0
  CHECK(cm.poke32(0xE000E104, 0xFFFFFFFF));               // ISER1
  CHECK(cm.poke32(0xE000E108, 0xFFFFFFFF));               // ISER2: no interrupts 64..95
  CHECK_EQ(cm.peek32(0xE000E104), 0xFFFFFFFFu);
  CHECK_EQ(cm.peek32(0xE000E108), 0u);
  CHECK(cm.poke32(0xE000E400, 0xFFFFFFFF));               // IPR0: 3 bits
  CHECK_EQ(cm.peek32(0xE000E400), 0xE0E0E0E0u);
  CHECK(cm.poke32(0xE000ED88, 0x00F00000));               // CPACR: no FPU -> stays 0
  CHECK_EQ(cm.peek32(0xE000ED88), 0u);
  CHECK(cm.poke32(0xE000E180, 0xFFFFFFFF));
  CHECK(cm.poke32(0xE000E184, 0xFFFFFFFF));
  // bit-band: str r1,[r0] with r0 = alias of 0x20000020 bit 3, r1 = 1 ; b .
  cm.poke32(0x20000020, 0);
  cm.load_bytes(0x20001000, thumb({0x6001, 0xE7FE}));
  cm.core().set_r(0, 0x22000000 + 0x20 * 32 + 3 * 4);
  cm.core().set_r(1, 1);
  cm.core().set_r(15, 0x20001000);
  cm.run_for(1 * kUs);
  CHECK_EQ(cm.peek32(0x20000020), 0x8u);
  // vadd.f32 s0,s0,s0 -> UsageFault NOCP (no FPU on the CM); fault -> boot ROM "b ."
  cm.poke32(0xE000ED28, 0xFFFFFFFF);                      // clear CFSR
  cm.poke32(0xE000ED24, 1u << 18);                        // USGFAULTENA
  cm.load_bytes(0x20001100, thumb({0xEE30, 0x0A00, 0xE7FE}));
  cm.core().set_r(15, 0x20001100);
  cm.run_for(1 * kUs);
  CHECK_EQ(cm.peek32(0xE000ED28), 1u << 19);              // CFSR.NOCP
  CHECK_EQ(cm.core().current_exception(), 6u);            // UsageFault handler (ROM "b .")
  CHECK_EQ(cm.core().r(15), 0x200u);
}

static void test_uart() {
  std::printf("UART0 at 0x4000C000 (TM4C model), clock CMCLK, interrupt 18\n");
  CmConfig c;
  Cm cm(c);
  Log l;
  attach(cm, l);
  cm.set_clock_hz(125e6);
  // UART_setConfig(125 MHz, 115200, 8N1): IBRD 67, FBRD 52; FIFO on; enable
  CHECK(wr(cm, 0x4000C030, 0));
  CHECK(wr(cm, 0x4000C024, 67));
  CHECK(wr(cm, 0x4000C028, 52));
  CHECK(wr(cm, 0x4000C02C, 0x70));
  CHECK(wr(cm, 0x4000C030, 0x301));
  CHECK(cm.uart().baud() > 115100 && cm.uart().baud() < 115300);
  CHECK_EQ(rd(cm, 0x4000CFC8), 0u);                       // no UARTCC on the CM
  CHECK(wr(cm, 0x4000CFC8, 5));
  CHECK_EQ(cm.uart().peek(0xFC8), 0u);
  CHECK(wr(cm, 0x4000C000, 'H'));
  CHECK(wr(cm, 0x4000C000, 'i'));
  cm.run_for(50 * kUs);
  CHECK_EQ(l.tx, std::string(""));                        // 10 bits = 86.8 us
  cm.run_for(150 * kUs);
  CHECK_EQ(l.tx, std::string("Hi"));
  // RX interrupt -> NVIC interrupt 18 (INT_UART0 = 34)
  CHECK(wr(cm, 0x4000C038, 0x10));                        // IM.RX
  CHECK(wr(cm, 0x4000C034, 0));                           // IFLS RX 1/8
  cm.uart_receive_char('a');
  cm.uart_receive_char('b');
  CHECK(cm.core().exception_pending(16 + 18));
  CHECK_EQ(rd(cm, 0x4000C000) & 0xFF, uint32_t('a'));
  // clock change follows CMCLK (divisor latched): baud scales
  cm.set_clock_hz(62.5e6);
  CHECK(cm.uart().baud() > 57500 && cm.uart().baud() < 57700);
}

static void test_boot_and_reset() {
  std::printf("Boot ROM wait, SYSRESETREQ, device reset, clock/time, flash folder\n");
  CmConfig c;
  Cm cm(c);
  Log l;
  attach(cm, l);
  cm.set_clock_hz(125e6);
  CHECK(cm.state() == Cm::State::Held);
  cm.run_for(10 * kUs);                                   // held: time passes
  CHECK_EQ(cm.now_ps(), 10 * kUs);
  cm.load_bytes(0x00200000, thumb({0xE7FE}));
  cm.release();
  CHECK(cm.state() == Cm::State::BootWait);
  cm.shared().cm_ipc.bootmode = 0x5A007D03;               // as CPU1 would write it
  cm.shared().cm_ipc.set_flags(0, 1);
  cm.run_for(1 * kUs);
  CHECK(cm.running());
  CHECK_EQ(cm.shared().cm_ipc.flags(0), 0u);              // flag 0 acknowledged
  // 1 ms at 125 MHz: 125000 core cycles (b . loop)
  const uint64_t c0 = cm.core().cycle_count();
  cm.run_for(1 * kMs);
  const uint64_t n = cm.core().cycle_count() - c0;
  CHECK(n >= 124990 && n <= 125010);
  // SYSRESETREQ: CM-only reset, the boot ROM waits for flag 0 again
  cm.load_bytes(0x20001000, thumb({0x6001, 0xE7FE}));    // str r1,[r0]
  cm.core().set_r(0, 0xE000ED0C);
  cm.core().set_r(1, 0x05FA0004);
  cm.core().set_r(15, 0x20001000);
  cm.run_for(1 * kUs);
  CHECK_EQ(l.count("cm_sysresetreq"), 1);
  CHECK(cm.state() == Cm::State::BootWait);
  cm.shared().cm_ipc.set_flags(0, 1);
  cm.run_for(1 * kUs);
  CHECK(cm.running());
  CHECK_EQ(cm.core().r(15), 0x00200000u);
  // device reset: held, UART registers back to reset values, RAM kept
  wr(cm, 0x4000C024, 67);
  wr(cm, 0x20000000, 0x55AA);
  cm.device_reset();
  CHECK(cm.state() == Cm::State::Held);
  CHECK_EQ(cm.uart().peek(0x24), 0u);
  CHECK_EQ(rd(cm, 0x20000000), 0x55AAu);
  // flash folder: .bin at 0x00200000; two files -> error; none -> error
  const fs::path dir = fs::temp_directory_path() / "dt_f28388d_cm_test";
  fs::remove_all(dir);
  fs::create_directories(dir);
  {
    std::ofstream f(dir / "a.bin", std::ios::binary);
    const auto b = thumb({0x2005, 0xE7FE});               // movs r0,#5 ; b .
    f.write(reinterpret_cast<const char*>(b.data()), std::streamsize(b.size()));
  }
  CmConfig cf;
  cf.flash_dir = dir.string();
  cf.boot = "debugger";
  Cm cm3(cf);
  std::string err;
  CHECK(cm3.power_on(&err));
  CHECK_EQ(cm3.peek32(0x00200000), 0xE7FE2005u);
  cm3.release();
  cm3.run_for(1 * kUs);
  CHECK_EQ(cm3.core().r(0), 5u);
  { std::ofstream f(dir / "b.hex"); f << ":00000001FF\n"; }
  Cm cm4(cf);
  CHECK(!cm4.power_on(&err));
  CHECK(err.find("several") != std::string::npos);
  fs::remove_all(dir);
  fs::create_directories(dir);
  Cm cm5(cf);
  CHECK(!cm5.power_on(&err));
  CHECK(err.find("no firmware") != std::string::npos);
  fs::remove_all(dir);
}

int main() {
  test_memory_map();
  test_core_config();
  test_uart();
  test_boot_and_reset();
  std::printf("%d checks passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
