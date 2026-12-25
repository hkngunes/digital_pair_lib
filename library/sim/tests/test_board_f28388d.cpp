// SPDX-License-Identifier: Apache-2.0
// M7: Hakan's F28388D board file (boards/f28388d_kart.yaml) on the board simulator, with the
// three M5 test programs in its flash folder. Each scenario runs in a child process (SystemC
// elaborates once per process):
//  1. power-up: hot-swap -> TPS3808 (20 ms) -> XRSn; the three cores report on SCI-A (USB),
//     SCI-B (LTC2855, read by a second RS-485 node on the line) and the CM UART0; LED, comparator,
//     PG/FLT pins and IMON reach the device; the FPGA is still reading its MT25QL256; the reset button (TPS3808 MR) restarts the device
//  2. the LTC6993 watchdog OUT wired straight to MR (kart dosyası K-09): OUT is low after power
//     up, the device stays in reset and never starts
//  3. M8, I2C and SPI: CPU1 runs fw_m8 (soc/f28388d/device/tests/fw_m8.py) instead of the M5
//     programs; it sets the TMP100 (on I2C-A, kart dosyası K-12) to 12 bits and reads its
//     temperature register in a loop (pointer write, repeated START, 2-byte read), the I2CA SCD
//     interrupt counts the transfers; SPI-A reads the JEDEC ID of an MT25QL256 added for the test
//  4. EMIF1 data bus (kart dosyası K-18..K-21): the programs in flash_emif (fw_emif.py) on CPU1 and
//     CPU2; they read 0xFFFF until the FPGA has loaded its design from the flash, then test the
//     registers and the RAM of the FPGA over EMIF1 CS2 and hand the bus from CPU1 to CPU2
//  5. the same with an FPGA that holds EM1WAIT: a short wait stretches the accesses, one longer
//     than MAX_EXT_WAIT ends in the EMIF's asynchronous timeout (INT_RAW.AT) and reads 0xFFFF
//  6. an erased configuration flash: the FPGA stops in the error state, nothing answers on EMIF1
//  7. FPGA -> DSP interrupt line (kart dosyası K-22..K-24): the programs in flash_kesme (fw_irq.py);
//     fpga.irq[0] -> GPIO60 -> XINT1 -> the ISR of CPU1 and of CPU2, which read and clear the FPGA's
//     interrupt status over EMIF1; events raised by the FPGA while both cores sleep, the debugger at
//     an ISR, the reset button; and the same with the wire on another pin: no ISR
#include <systemc>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sys/wait.h>
#include <unistd.h>
#include <functional>
#include <string>

#include "dt/board_parts/led.hpp"
#include "dt/board_parts/reset_button.hpp"
#include "dt/fpga/container/blocks.hpp"
#include "dt/fpga/cyclone5/cyclone5_fpga.hpp"
#include "dt/obs/hub.hpp"
#include "dt/sensors/tmp100/tmp100_sc.hpp"
#include "dt/serial/serial_endpoint.hpp"
#include "dt/sim/board.hpp"
#include "dt/soc/c2000/loader.hpp"
#include "dt/soc/f28388d/f28388d_sc.hpp"

#ifndef DT_LIBRARY_DIR
#define DT_LIBRARY_DIR "."
#endif

namespace dt::sim { void register_all_factories(); }
using namespace sc_core;

static const std::string kBoards = std::string(DT_LIBRARY_DIR) + "/../boards";

static int fails = 0, checks = 0;
#define CHECK(c) do { ++checks; if (!(c)) { ++fails; std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)

// The board file with extra lines (test-only parts and wires).
static YAML::Node board_with(const std::string& extra_components, const std::string& extra_connections) {
  YAML::Node root = YAML::LoadFile(kBoards + "/f28388d_kart.yaml");
  if (!extra_components.empty())
    for (auto c : YAML::Load(extra_components)) root["components"].push_back(c);
  if (!extra_connections.empty())
    for (auto c : YAML::Load(extra_connections)) root["connections"].push_back(c);
  return root;
}

static dt::sim::Board::Options options() {
  dt::sim::Board::Options o;
  o.library_dir = DT_LIBRARY_DIR;
  o.base_dir = kBoards;
  o.overrides["mcu.persist_flash"] = "false";   // nothing written into the repository's flash folder
  return o;
}

struct Text {
  std::string s;
  double first_s = -1;
  void attach(dt::sim::Board& b, const std::string& id) {
    auto* ep = static_cast<dt::serial::SerialEndpoint*>(b.component(id)->handle);
    ep->on_byte = [this](uint8_t c, bool err) {
      if (err) return;
      if (first_s < 0) first_s = sc_time_stamp().to_seconds();
      s += char(c);
    };
  }
};

static size_t count_of(const std::string& s, const std::string& w) {
  size_t n = 0;
  for (size_t p = s.find(w); p != std::string::npos; p = s.find(w, p + 1)) ++n;
  return n;
}

// ---------------------------------------------------------------------------------------------
static void scenario_power_up() {
  dt::sim::Board b(options());
  b.load_node(board_with(
      // a second RS-485 node on the SCI-B line (receiver only) with a terminal behind it
      "- { id: remote, type: rs485_transceiver, params: { part: LTC2855, de: false, re_n: false } }\n"
      "- { id: remote_term, type: icdi_vcp, params: { mode: test, tcp_port: 5002 } }\n",
      "- { from: rs485_b.yz, to: remote.ab }\n"
      "- { from: remote.ro_frame, to: remote_term.rx_frame }\n"));
  Text sci_a, cm, line_b;
  sci_a.attach(b, "usb_uart");
  cm.attach(b, "cm_uart");
  line_b.attach(b, "remote_term");
  auto* mcu = static_cast<dt::soc::f28388d::F28388D*>(b.component("mcu")->handle);
  auto* fpga = static_cast<dt::fpga::cyclone5::Cyclone5Fpga*>(b.component("fpga")->handle);
  auto* led1 = static_cast<dt::board_parts::Led*>(b.component("led1")->handle);
  auto* btn = static_cast<dt::board_parts::ResetButton*>(b.component("sw_rst")->handle);

  sc_start(sc_time(10, SC_MS));
  CHECK(mcu->in_reset());                                    // TPS3808 delay (20 ms) still running
  CHECK(sci_a.s.empty() && cm.s.empty());
  sc_start(sc_time(70, SC_MS));                              // t = 80 ms

  std::printf("SCI-A: %sCM UART0: %s\nRS-485 B line: %s", sci_a.s.c_str(), cm.s.c_str(), line_b.s.c_str());
  const std::string a_expect = "CPU1: CPU2 yanit verdi\r\nCPU1: CM yanit verdi\r\nCPU1: CPU2 durdu, IPC zaman asimi\r\nCPU1: M5 bitti\r\n";
  CHECK(sci_a.s == a_expect);
  CHECK(cm.s == "CM: hazir\r\nCM: CPU1 komutu dogru\r\nCM: CPU1 yaniti 00007777 dogru\r\n");
  CHECK(line_b.s == "CPU2: hazir\r\nCPU2: CPU1 komutu dogru\r\n");   // SCI-B -> LTC2855 -> line -> node
  CHECK(cm.first_s > 0.021 && cm.first_s < 0.040);           // boots after hot-swap start + 20 ms
  CHECK(!mcu->in_reset());
  CHECK(mcu->powered());

  auto& d = mcu->device();
  CHECK(d.cpu1().gpio().level(41));                          // comparator: 3.3 V / 2 > 1.242 V, released
  CHECK(!d.cpu1().gpio().level(42));                         // TPS2420 PG low = power good
  CHECK(d.cpu1().gpio().level(43));                          // FLT high = no fault
  CHECK(d.cpu1().gpio().driven(31) && d.cpu1().gpio().level(31));   // M5: GPIO31 output high
  CHECK(!led1->on());                                        // LED1 active low: off
  CHECK(d.cpu1().control().analog(0, 3) == 0.0);             // IMON: no load current
  CHECK(fpga->state() == dt::fpga::cyclone5::Cyclone5Fpga::State::Configuring);   // 0.56 s

  // reset button -> TPS3808 MR -> XRSn: the device starts again 20 ms after release
  btn->click(0.001);
  sc_start(sc_time(2, SC_MS));
  CHECK(mcu->in_reset());
  sc_start(sc_time(78, SC_MS));                              // t = 160 ms
  CHECK(!mcu->in_reset());
  CHECK(count_of(sci_a.s, "CPU1: M5 bitti") == 2);
  CHECK(count_of(cm.s, "CM: hazir") == 2);
}

// ---------------------------------------------------------------------------------------------
static void scenario_watchdog_on_mr() {
  dt::sim::Board b(options());
  b.load_node(board_with("", "- { from: watchdog.out, to: supervisor.mr }\n"));
  Text sci_a;
  sci_a.attach(b, "usb_uart");
  auto* mcu = static_cast<dt::soc::f28388d::F28388D*>(b.component("mcu")->handle);
  sc_start(sc_time(100, SC_MS));
  CHECK(mcu->in_reset());                                    // LTC6993 OUT low -> MR low -> held
  CHECK(sci_a.s.empty());
}

// ---------------------------------------------------------------------------------------------
static const std::vector<uint16_t> kFwM8 = {
#include "../../soc/f28388d/device/tests/fw_m8_cpu1.inc"
};

static void scenario_i2c_spi() {
  namespace fs = std::filesystem;
  const fs::path dir = fs::temp_directory_path() / "dt_board_f28388d_m8";
  fs::remove_all(dir);
  fs::create_directories(dir / "cpu1");
  dt::soc::c2000::Image img;
  img.chunks.push_back(dt::soc::c2000::Chunk{0x080000, kFwM8, ".text"});
  img.entry = 0x080000;
  img.has_entry = true;
  const std::vector<uint8_t> elf = dt::soc::c2000::write_elf(img);
  std::ofstream(dir / "cpu1" / "fw_m8.out", std::ios::binary)
      .write(reinterpret_cast<const char*>(elf.data()), std::streamsize(elf.size()));

  dt::sim::Board::Options o = options();
  o.flash_dir = dir.string();
  dt::sim::Board b(o);
  b.load_node(board_with("- { id: spiflash, type: mt25ql256, params: { timing: typical } }\n",
                         "- { from: \"mcu.spi[0]\", to: spiflash.spi }\n"));
  auto* mcu = static_cast<dt::soc::f28388d::F28388D*>(b.component("mcu")->handle);
  auto* tmp = static_cast<dt::sensors::tmp100::Tmp100*>(b.component("temp")->handle);
  tmp->set_temperature(31.25);
  sc_start(sc_time(500, SC_MS));
  auto& c1 = mcu->device().cpu1();
  std::printf("i2c_spi: 0x8000..5 = %04x %04x %04x %u %u %u, SPI %04x %04x %04x %04x, SCL %.0f Hz\n",
              c1.peek(0x8000), c1.peek(0x8001), c1.peek(0x8002), c1.peek(0x8003), c1.peek(0x8004),
              c1.peek(0x8005), c1.peek(0x8010), c1.peek(0x8011), c1.peek(0x8012), c1.peek(0x8013),
              c1.i2c(0).scl_hz());
  CHECK(c1.peek(0x8000) == 0xC0DE);                           // configuration write finished
  CHECK((tmp->core().config() & 0x60) == 0x60);               // TMP100: 12-bit resolution
  CHECK(std::fabs(c1.i2c(0).scl_hz() - 100e3) < 1.0);         // SYSCLK 10 MHz, ICCL = ICCH = 43
  CHECK(c1.peek(0x8001) == 0x1F && c1.peek(0x8002) == 0x40);  // 31.25 degC = 0x1F40 (12 bit)
  CHECK(c1.peek(0x8004) > 100);                               // SCD interrupt (PIE 8.1) per transfer
  CHECK(c1.peek(0x8005) == 6);                                // I2CISRC = SCD
  CHECK((c1.peek(0x8011) & 0xFF) == 0x20);                    // JEDEC ID: Micron
  CHECK((c1.peek(0x8012) & 0xFF) == 0xBA);                    // 3 V
  CHECK((c1.peek(0x8013) & 0xFF) == 0x19);                    // 256 Mb
  // a new die temperature reaches the program after the next 12-bit conversion (<= 2 x 320 ms)
  const unsigned n0 = c1.peek(0x8003);
  tmp->set_temperature(-10.0625);
  sc_start(sc_time(700, SC_MS));                              // t = 1.2 s
  CHECK(c1.peek(0x8001) == 0xF5 && c1.peek(0x8002) == 0xF0);  // -10.0625 degC = 0xF5F0
  // one loop: START + address 100 us, pointer 90 us, repeated START 100 us, 2 bytes 180 us,
  // STOP 10 us = 480 us of bus time, plus a few us of CPU code between the transfers
  const unsigned loops = unsigned(c1.peek(0x8003) - n0);
  std::printf("i2c_spi: %u transfers in 0.7 s\n", loops);
  CHECK(loops >= 1350 && loops <= 1458);
  CHECK(c1.peek(0x8004) >= c1.peek(0x8003));                  // the configuration write too
  fs::remove_all(dir);
}

// ---------------------------------------------------------------------------------------------
static void scenario_emif_bus() {
  dt::sim::Board::Options o = options();
  o.flash_dir = kBoards + "/f28388d_kart/flash_emif";
  dt::sim::Board b(o);
  b.load(kBoards + "/f28388d_kart.yaml");
  Text sci_a;
  sci_a.attach(b, "usb_uart");
  int fpga_errors = 0;
  dt::obs::Hub::instance().add_sink([&](const dt::obs::Event& e) { fpga_errors += e.type == "emif_fpga_error"; });
  auto* mcu = static_cast<dt::soc::f28388d::F28388D*>(b.component("mcu")->handle);
  auto* fpga = static_cast<dt::fpga::cyclone5::Cyclone5Fpga*>(b.component("fpga")->handle);
  auto& c1 = mcu->device().cpu1();
  auto& c2 = mcu->device().cpu2();
  using State = dt::fpga::cyclone5::Cyclone5Fpga::State;

  sc_start(sc_time(300, SC_MS));
  CHECK(fpga->state() == State::Configuring);
  CHECK(sci_a.s.empty());                                     // the program polls the ID register
  CHECK(c1.peek(0x100000) == 0xFFFF);                         // nobody drives the bus
  CHECK(fpga_errors == 1);                                    // reported once, not per poll
  while (fpga->state() != State::UserMode && sc_time_stamp() < sc_time(800, SC_MS)) sc_start(sc_time(1, SC_MS));
  std::printf("emif_bus: FPGA configured at %.3f s\n", sc_time_stamp().to_seconds());
  CHECK(fpga->state() == State::UserMode);
  CHECK(sc_time_stamp() > sc_time(500, SC_MS));
  sc_start(sc_time(20, SC_MS));
  std::printf("%s", sci_a.s.c_str());
  CHECK(sci_a.s == "EMIF: FPGA hazir\r\nEMIF: register ve RAM testi gecti\r\nEMIF: CPU2 FPGA'ya yazdi\r\nEMIF: bitti\r\n");
  CHECK(c1.peek(0x8000) == 0xC0DE && c2.peek(0x8000) == 0xC0DE);
  CHECK(c1.peek(0x8002) == 0xC5A7);                           // ID register, read by CPU1
  CHECK(c1.peek(0x8004) == 10);                               // WRITE_COUNT: 8 registers + 32-bit write
  CHECK(c1.peek(0x8005) == 0);                                // no difference in registers and RAM
  CHECK(c1.peek32(0x8018) == 0xCAFE1234);
  CHECK(c1.peek(0x8006) == 0xC5A7);                           // ID as CPU2 read it, back through the FPGA
  CHECK(c1.peek(0x8007) == 0x5555);                           // CPU2 without EMIF1: its write had no effect
  // the same from the FPGA's side
  auto* regs = dynamic_cast<dt::fpga::IpRegBank*>(fpga->block("regs"));
  CHECK(regs != nullptr);
  if (regs) {
    CHECK(regs->peek(0x10) == 0x1234 && regs->peek(0x12) == 0xCAFE);
    CHECK(regs->peek(0x1E) == 0x2222);                        // SCRATCH7, written by CPU2
  }
  // debugger view of the window, no bus cycle
  CHECK(c1.peek(0x100000) == 0xC5A7);
  CHECK(c2.peek(0x100800) == 0x2500 && c2.peek(0x1008FF) == 0x2500 + 3 * 255);
  CHECK(c1.peek(0x300000) == 0xFFFF);                         // CS3: nothing connected
}

static void scenario_emif_wait(unsigned wait_cycles) {
  dt::sim::Board::Options o = options();
  o.flash_dir = kBoards + "/f28388d_kart/flash_emif";
  dt::sim::Board b(o);
  YAML::Node root = board_with("", "");
  for (auto c : root["connections"])
    if (c["via"] && c["via"].as<std::string>() == "emif_bridge") c["params"]["fpga_wait_cycles"] = wait_cycles;
  b.load_node(root);
  Text sci_a;
  sci_a.attach(b, "usb_uart");
  auto& c1 = static_cast<dt::soc::f28388d::F28388D*>(b.component("mcu")->handle)->device().cpu1();
  sc_start(sc_time(620, SC_MS));
  CHECK(c1.peek(0x100000) == 0xC5A7);                         // the FPGA is there
  if (wait_cycles <= 2064) {                                  // (MAX_EXT_WAIT 0x80 + 1) x 16
    CHECK(sci_a.s.find("EMIF: bitti") != std::string::npos);
    CHECK((c1.peek(0x47020) & 1) == 0);
  } else {
    CHECK(sci_a.s.empty());                                   // the ID never arrives
    CHECK((c1.peek(0x47020) & 1) == 1);                       // INT_RAW.AT
  }
}

static void scenario_fpga_erased() {
  dt::sim::Board::Options o = options();
  o.flash_dir = kBoards + "/f28388d_kart/flash_emif";
  o.overrides["cfgflash.image_file"] = "\"\"";
  dt::sim::Board b(o);
  b.load(kBoards + "/f28388d_kart.yaml");
  Text sci_a;
  sci_a.attach(b, "usb_uart");
  auto* mcu = static_cast<dt::soc::f28388d::F28388D*>(b.component("mcu")->handle);
  auto* fpga = static_cast<dt::fpga::cyclone5::Cyclone5Fpga*>(b.component("fpga")->handle);
  sc_start(sc_time(80, SC_MS));
  CHECK(fpga->state() == dt::fpga::cyclone5::Cyclone5Fpga::State::Error);   // no bitstream
  CHECK(sci_a.s.empty());
  CHECK(mcu->device().cpu1().peek(0x100000) == 0xFFFF);
}

// ---------------------------------------------------------------------------------------------
static void scenario_fpga_irq() {
  dt::sim::Board::Options o = options();
  o.flash_dir = kBoards + "/f28388d_kart/flash_kesme";
  dt::sim::Board b(o);
  b.load(kBoards + "/f28388d_kart.yaml");
  Text sci_a;
  sci_a.attach(b, "usb_uart");
  int bad = 0;
  dt::obs::Hub::instance().add_sink([&](const dt::obs::Event& e) { bad += e.type == "unhandled_interrupt" || e.type == "eallow_violation"; });
  auto* mcu = static_cast<dt::soc::f28388d::F28388D*>(b.component("mcu")->handle);
  auto* fpga = static_cast<dt::fpga::cyclone5::Cyclone5Fpga*>(b.component("fpga")->handle);
  auto* btn = static_cast<dt::board_parts::ResetButton*>(b.component("sw_rst")->handle);
  auto& d = mcu->device();
  auto& c1 = d.cpu1();
  auto& c2 = d.cpu2();
  using dt::soc::f28388d::CoreId;
  using State = dt::fpga::cyclone5::Cyclone5Fpga::State;
  const std::string expect = "KESME: FPGA hazir\r\nKESME: CPU1 ISR calisti\r\nKESME: CPU2 ISR calisti\r\nKESME: bitti\r\n";

  sc_start(sc_time(500, SC_MS));
  CHECK(fpga->state() == State::Configuring);
  CHECK(!c1.gpio().level(60));                                // no interrupt from an FPGA without a design
  while (fpga->state() != State::UserMode && sc_time_stamp() < sc_time(800, SC_MS)) sc_start(sc_time(1, SC_MS));
  sc_start(sc_time(20, SC_MS));
  std::printf("%s", sci_a.s.c_str());
  CHECK(sci_a.s == expect);
  CHECK(c1.peek(0x8000) == 0xC0DE);
  CHECK(c1.peek(0x8009) == 10);                               // CPU1 alone, back to back: no edge lost
  CHECK(c1.peek(0x8003) == 21 && c2.peek(0x8003) == 11);      // ISR counts (fw_irq.py)
  CHECK(c2.peek(0x3B002) == 1 && c1.peek(0x8008) == 0);       // cleared by CPU2; nothing left
  CHECK(bad == 0);

  // the FPGA's own events: status bit 2, both cores in IDLE, at times that are no quantum boundary
  auto* regs = dynamic_cast<dt::fpga::IpRegBank*>(fpga->block("regs"));
  CHECK(regs != nullptr);
  if (!regs) return;
  double worst = 0;
  for (int i = 0; i < 20; ++i) {
    sc_start(sc_time(50 + 3.7 * i, SC_US));
    const unsigned n1 = c1.peek(0x8007), n2 = c2.peek(0x8003);
    const sc_time t0 = sc_time_stamp();
    regs->raise(4);
    while (c1.peek(0x8007) == n1 && sc_time_stamp() - t0 < sc_time(100, SC_US)) sc_start(sc_time(1, SC_US));
    worst = std::max(worst, (sc_time_stamp() - t0).to_seconds());
    sc_start(sc_time(20, SC_US));
    CHECK(c1.peek(0x8007) == n1 + 1 && c2.peek(0x8003) == n2 + 1);
    CHECK(regs->peek(0x06) == 0 && !c1.gpio().level(60));     // cleared over EMIF1, the line is low again
  }
  std::printf("fpga_irq: ISR done at most %.0f us after the event (quantum 10 us), XINT1CTR %u cycles\n",
              worst * 1e6, c1.peek(0x8005));
  CHECK(worst <= 21e-6);
  CHECK(c1.peek(0x8005) < 40);

  // debugger: CPU2 stops at its ISR (fw_irq_cpu2.inc), CPU1 serves the event meanwhile
  const unsigned m1 = c1.peek(0x8007), m2 = c2.peek(0x8003);
  c2.cpu().debug_set_breakpoint(0x080039, true);
  regs->raise(4);
  sc_start(sc_time(50, SC_US));
  CHECK(d.debug_halted(CoreId::Cpu2) && c2.cpu().regs().pc == 0x080039);
  CHECK(c1.peek(0x8007) == m1 + 1 && c2.peek(0x8003) == m2);
  c2.cpu().debug_set_breakpoint(0x080039, false);
  d.debug_continue(CoreId::Cpu2);
  sc_start(sc_time(50, SC_US));
  CHECK(c2.peek(0x8003) == m2 + 1);

  // reset button: XINT off, then the program sets everything up again (the FPGA keeps its design)
  btn->click(0.001);
  sc_start(sc_time(5, SC_MS));
  CHECK(mcu->in_reset() && (c1.peek(0x7070) & 1) == 0);
  c1.poke(0x8000, 0);
  sc_start(sc_time(40, SC_MS));
  CHECK(sci_a.s == expect + expect);
  CHECK(c1.peek(0x8003) == 21 && c2.peek(0x8003) == 11);
}

// The wire cut (or another pin on the real board): the FPGA raises its interrupt, no ISR runs.
static void scenario_fpga_irq_unwired() {
  dt::sim::Board::Options o = options();
  o.flash_dir = kBoards + "/f28388d_kart/flash_kesme";
  dt::sim::Board b(o);
  YAML::Node root = board_with("", "");
  for (auto c : root["connections"])
    if (c["from"].IsScalar() && c["from"].as<std::string>() == "fpga.irq[0]") c["to"] = "mcu.gpio[61]";
  b.load_node(root);
  Text sci_a;
  sci_a.attach(b, "usb_uart");
  auto& c1 = static_cast<dt::soc::f28388d::F28388D*>(b.component("mcu")->handle)->device().cpu1();
  sc_start(sc_time(600, SC_MS));
  CHECK(sci_a.s == "KESME: FPGA hazir\r\n");
  CHECK(c1.gpio().level(61) && !c1.gpio().level(60));
  CHECK(c1.peek(0x8006) == 1 && c1.peek(0x8003) == 0);
}

// Runs one scenario in a child process and adds its counts (a crash counts as one failure).
static void run(const char* name, const std::function<void()>& fn) {
  int fd[2];
  if (pipe(fd) != 0) { ++fails; return; }
  std::fflush(stdout);
  const pid_t pid = fork();
  if (pid == 0) {
    close(fd[0]);
    checks = fails = 0;
    try {
      fn();
    } catch (const std::exception& e) {
      std::printf("FAIL %s: exception %s\n", name, e.what());
      ++fails;
    }
    std::fflush(stdout);
    const int r[2] = {checks, fails};
    if (write(fd[1], r, sizeof r) < 0) {}
    _exit(0);
  }
  close(fd[1]);
  int r[2] = {0, 0};
  const ssize_t n = read(fd[0], r, sizeof r);
  close(fd[0]);
  waitpid(pid, nullptr, 0);
  if (n != sizeof r) { std::printf("FAIL %s: crashed\n", name); ++fails; return; }
  checks += r[0];
  fails += r[1];
  std::printf("%s: %d checks, %d failed\n", name, r[0], r[1]);
}

int sc_main(int, char**) {
  dt::sim::register_all_factories();
  std::fflush(stdout);
  run("power_up", scenario_power_up);
  run("watchdog_on_mr", scenario_watchdog_on_mr);
  run("i2c_spi", scenario_i2c_spi);
  run("emif_bus", scenario_emif_bus);
  run("emif_wait", [] { scenario_emif_wait(20); });
  run("emif_timeout", [] { scenario_emif_wait(3000); });
  run("fpga_erased", scenario_fpga_erased);
  run("fpga_irq", scenario_fpga_irq);
  run("fpga_irq_unwired", scenario_fpga_irq_unwired);
  std::printf("%d checks, %d failed\n", checks, fails);
  return fails ? 1 : 0;
}
