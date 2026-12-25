// SPDX-License-Identifier: Apache-2.0
// library/sim tests: board loader / netlist binder.
//  1. bad board files fail with a message that names the connection and the reason
//  2. a small board (router + sysctl + GPIOF + button + RGB LED + CPU-less TLM access) runs:
//     bus window decode, clock signal fan-out, net between button and pad, irq_or gate
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include <cstdio>
#include <sys/wait.h>
#include <unistd.h>
#include <string>

#include "dt/board_parts/led.hpp"
#include "dt/board_parts/push_button.hpp"
#include "dt/common/bus.hpp"
#include "dt/common/bus_router.hpp"
#include "dt/sim/board.hpp"

#ifndef DT_LIBRARY_DIR
#define DT_LIBRARY_DIR "."
#endif

namespace dt::sim { void register_all_factories(); }
using namespace sc_core;

static int fails = 0, checks = 0;
#define CHECK(c) do { ++checks; if (!(c)) { ++fails; std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)

// Each bad board is loaded in a child process: a half-built netlist must not reach the
// elaboration of the good board below (unbound mandatory sockets).
static std::string expect_error(const std::string& yaml) {
  int fd[2];
  if (pipe(fd) != 0) return "pipe failed";
  const pid_t pid = fork();
  if (pid == 0) {
    close(fd[0]);
    std::string msg;
    dt::sim::Board::Options o;
    o.library_dir = DT_LIBRARY_DIR;
    try {
      dt::sim::Board b(o);
      b.load_node(YAML::Load(yaml));
    } catch (const dt::sim::SimError& e) {
      msg = e.what();
    } catch (const std::exception& e) {
      msg = std::string("other: ") + e.what();
    }
    if (write(fd[1], msg.data(), msg.size()) < 0) {}
    _exit(0);
  }
  close(fd[1]);
  std::string out;
  char buf[512];
  ssize_t n;
  while ((n = read(fd[0], buf, sizeof buf)) > 0) out.append(buf, static_cast<size_t>(n));
  close(fd[0]);
  waitpid(pid, nullptr, 0);
  if (out.rfind("other: ", 0) == 0) std::printf("unexpected exception: %s\n", out.c_str());
  return out;
}

struct Master : sc_module {
  tlm_utils::simple_initiator_socket<Master> sock{"sock"};
  explicit Master(sc_module_name n) : sc_module(n) {}
  uint32_t read32(uint64_t a, bool* ok = nullptr) {
    unsigned char buf[4] = {};
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, tlm::TLM_READ_COMMAND, a, buf, 4);
    sc_time d = SC_ZERO_TIME;
    sock->b_transport(gp, d);
    if (ok) *ok = gp.is_response_ok();
    return static_cast<uint32_t>(dt::common::load_le(buf, 4));
  }
  void write32(uint64_t a, uint32_t v) {
    unsigned char buf[4];
    dt::common::store_le(buf, 4, v);
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, tlm::TLM_WRITE_COMMAND, a, buf, 4);
    sc_time d = SC_ZERO_TIME;
    sock->b_transport(gp, d);
  }
};

int sc_main(int, char**) {
  dt::sim::register_all_factories();
  // ---- 1. errors (each board uses its own ids: SystemC names stay unique) ------------------
  std::string e;
  e = expect_error("board: {name: e1}\ncomponents: [{id: e1s, type: tm4c123_sysctl}, {id: e1u, type: tm4c123_uart}]\n"
                   "connections: [{from: e1s.sysclk_hz, to: e1u.clk_en}]\n");
  CHECK(e.find("connections[0]") != std::string::npos && e.find("cannot drive") != std::string::npos);
  e = expect_error("board: {name: e2}\ncomponents: [{id: e2u, type: tm4c123_uart, params: {nope: 1}}]\n");
  CHECK(e.find("unknown parameter") != std::string::npos);
  e = expect_error("board: {name: e3}\ncomponents: [{id: e3u, type: no_such_type}]\n");
  CHECK(e.find("no manifest") != std::string::npos);
  e = expect_error("board: {name: e4}\ncomponents: [{id: e4s, type: tm4c123_sysctl}, {id: e4u, type: tm4c123_uart}]\n"
                   "connections: [{from: e4s.sysclk_hz, to: e4u.sysclk_hz}, {from: e4s.piosc_hz, to: e4u.sysclk_hz}]\n");
  CHECK(e.find("already driven") != std::string::npos);
  e = expect_error("board: {name: e5}\ncomponents: [{id: e5s, type: tm4c123_sysctl}]\n"
                   "connections: [{from: \"e5s.gpio_clk_en[9]\", to: e5s.sleeping}]\n");
  CHECK(e.find("index out of range") != std::string::npos);
  e = expect_error("board: {name: e6}\ncomponents: [{id: e6u, type: tm4c123_uart, params: {index: 9}}]\n");
  CHECK(e.find("above max") != std::string::npos);
  // EMIF -> FPGA (via: emif_bridge, params) and the FPGA design beside params
  const std::string fpga = "board: {name: e7}\ncomponents: [{id: m, type: ti_f28388d}, {id: f, type: intel_cyclone5_5cea7, "
                           "blocks: [{id: r, type: ip_regbank, base: 0}]}]\nconnections: [{from: m.emif1, to: f.bridge";
  e = expect_error(fpga + ", via: emif_bridge, params: {base: 0x123456}}]\n");
  CHECK(e.find("not a chip-select window start") != std::string::npos && e.find("m.emif1 -> f.bridge") != std::string::npos);
  e = expect_error(fpga + ", via: emif_bridge, params: {bas: 0x100000}}]\n");
  CHECK(e.find("bas") != std::string::npos);
  e = expect_error(fpga + ", params: {base: 0x100000}}]\n");
  CHECK(e.find("only with via: emif_bridge") != std::string::npos);
  e = expect_error(fpga + ", via: emif_bridge}, {from: m.emif1, to: f.bridge, via: emif_bridge}]\n");
  CHECK(e.find("overlaps") != std::string::npos);             // two bridges on one chip select
  e = expect_error("board: {name: e8}\ncomponents: [{id: e8l, type: led, blocks: []}]\n");
  CHECK(e.find("has no 'blocks'") != std::string::npos);

  // ---- 2. a small board -------------------------------------------------------------------
  const char* yml = R"(
board: { name: mini }
components:
  - { id: bus, type: bus_router }
  - { id: sysctl, type: tm4c123_sysctl }
  - { id: gpiof, type: tm4c123_gpio_port, params: { port: F } }
  - { id: sw1, type: push_button, params: { active_low: true } }
  - { id: led, type: rgb_led }
  - { id: wdt0, type: tm4c123_watchdog, params: { index: 0 } }
  - { id: wdt1, type: tm4c123_watchdog, params: { index: 1 } }
  - { id: t0, type: tm4c123_gptm, params: { index: 0 } }
connections:
  - { from: bus, to: sysctl.bus, at: 0x400FE000 }
  - { from: bus, to: gpiof.apb, at: 0x40025000, size: 0x1000 }
  - { from: bus, to: wdt0.bus, at: 0x40000000, size: 0x1000 }
  - { from: bus, to: wdt1.bus, at: 0x40001000, size: 0x1000 }
  - { from: bus, to: t0.bus, at: 0x40030000, size: 0x1000 }
  - { from: "sysctl.gpio_clk_en[5]", to: gpiof.clk_en }
  - { from: "sysctl.wd_clk_en[0]", to: wdt0.clk_en }
  - { from: sysctl.sysclk_hz, to: [wdt0.clk_hz, wdt1.clk_hz, t0.sysclk_hz] }
  - { from: sysctl.gpiohbctl, to: gpiof.hbctl }
  - { from: [wdt0.irq, wdt1.irq], to: t0.ccp_in_a, via: irq_or }
  - { from: sw1.out, to: "gpiof.pad[4]" }
  - { from: "gpiof.pad[1]", to: led.r }
  - { from: t0.ccp_out_a, to: "gpiof.alt[2]", pmc: 7 }
)";
  dt::sim::Board::Options o;
  o.library_dir = DT_LIBRARY_DIR;
  dt::sim::Board b(o);
  b.load_node(YAML::Load(yml));
  Master m("master");
  m.sock.bind(static_cast<dt::common::BusRouter*>(b.component("bus")->handle)->target);
  auto* sw = static_cast<dt::board_parts::PushButton*>(b.component("sw1")->handle);
  auto* led = static_cast<dt::board_parts::RgbLed*>(b.component("led")->handle);
  CHECK(b.connection_report().size() >= 11);

  struct Run : sc_module {
    SC_HAS_PROCESS(Run);
    Master& m; dt::board_parts::PushButton* sw; dt::board_parts::RgbLed* led;
    Run(sc_module_name n, Master& mm, dt::board_parts::PushButton* s, dt::board_parts::RgbLed* l)
        : sc_module(n), m(mm), sw(s), led(l) { SC_THREAD(go); }
    void go() {
      wait(sc_time(1, SC_US));
      bool ok = false;
      CHECK(m.read32(0x400FE000, &ok) == 0x18050102u && ok);       // DID0 through the router
      m.read32(0x40026000, &ok);
      CHECK(!ok);                                                    // unmapped -> error
      m.write32(0x400FE608, 1u << 5);                                // RCGCGPIO port F
      wait(sc_time(1, SC_US));
      const uint32_t F = 0x40025000;
      m.write32(F + 0x51C, 0x12);                                    // DEN PF1, PF4
      m.write32(F + 0x510, 0x10);                                    // PUR PF4
      m.write32(F + 0x400, 0x02);                                    // DIR PF1 out
      wait(sc_time(1, SC_US));
      CHECK(((m.read32(F + (0x10 << 2)) >> 4) & 1) == 1);            // button released: 1
      sw->press();
      wait(sc_time(1, SC_US));
      CHECK(((m.read32(F + (0x10 << 2)) >> 4) & 1) == 0);            // pressed: 0 (net works)
      m.write32(F + (0x02 << 2), 0x02);                              // PF1 high
      wait(sc_time(1, SC_US));
      CHECK(led->red());                                             // pad net -> LED
      sc_stop();
    }
  };
  Run r("run", m, sw, led);
  sc_start(sc_time(1, SC_MS));
  std::printf("%s: %d checks, %d failures\n", fails ? "FAIL" : "OK", checks, fails);
  return fails ? 1 : 0;
}
