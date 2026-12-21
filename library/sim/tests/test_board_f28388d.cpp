// SPDX-License-Identifier: Apache-2.0
// M7: Hakan's F28388D board file (boards/f28388d_kart.yaml) on the board simulator, with the
// three M5 test programs in its flash folder. Each scenario runs in a child process (SystemC
// elaborates once per process):
//  1. power-up: hot-swap -> TPS3808 (20 ms) -> XRSn; the three cores report on SCI-A (USB),
//     SCI-B (LTC2855, read by a second RS-485 node on the line) and the CM UART0; LED, comparator,
//     PG/FLT pins and IMON reach the device; the FPGA reads its (empty) MT25QL256 and stops in
//     the configuration error; the reset button (TPS3808 MR) restarts the device
//  2. the LTC6993 watchdog OUT wired straight to MR (kart dosyası K-09): OUT is low after power
//     up, the device stays in reset and never starts
#include <systemc>

#include <cstdio>
#include <sys/wait.h>
#include <unistd.h>
#include <functional>
#include <string>

#include "dt/board_parts/led.hpp"
#include "dt/board_parts/reset_button.hpp"
#include "dt/fpga/cyclone5/cyclone5_fpga.hpp"
#include "dt/serial/serial_endpoint.hpp"
#include "dt/sim/board.hpp"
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
  CHECK(fpga->state() == dt::fpga::cyclone5::Cyclone5Fpga::State::Error);   // erased flash: no bitstream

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
  std::printf("%d checks, %d failed\n", checks, fails);
  return fails ? 1 : 0;
}
