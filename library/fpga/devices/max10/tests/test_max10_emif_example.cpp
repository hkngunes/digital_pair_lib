// SPDX-License-Identifier: Apache-2.0
// End-to-end example (examples/f28379d_emif_10m16.yaml, same configuration in C++):
//   EmifMasterStim (stands in for the F28379D CPU + EMIF1, CS2 at word 0x100000)
//   -> Emif16Bridge (16-bit) -> Max10Fpga 10M16SAU169C8G
//      {regs ip_regbank @0x0000 irq0, uart0 ip_avalon_uart @0x0100 irq1, leds ip_avalon_pio @0x0200,
//       ram ip_scratch_ram @0x1000}, fabric clock = PLL 50 -> 100 MHz.
// Firmware view: polls the FPGA ID until configuration is done (reads float 0xFFFF before),
// prints "Hi" on the FPGA UART, lights LEDs, takes an FPGA interrupt on XINT1.
#include <systemc>

#include <string>

#include "dt/common/bus_router.hpp"
#include "dt/fpga/bridges/emif16/emif16_bridge_sc.hpp"
#include "dt/fpga/bridges/emif16/emif_master_stim.hpp"
#include "dt/fpga/max10/max10_fpga.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::fpga::max10;
namespace emif = dt::fpga::emif16;

namespace {
constexpr uint32_t CS2 = 0x100000;                  // EMIF1 CS2, C28x word address
constexpr uint32_t W(uint32_t fpga_byte) { return CS2 + fpga_byte / 2; }   // addr_shift 1
}  // namespace

Max10Config example_cfg() {
  Max10Config c;
  c.part = "10M16SAU169C8G";
  c.config_mode = "single_compressed";
  c.clock_hz = 50e6;
  c.fabric_clock = "pll1.c0";
  c.irq_count = 2;
  c.plls = {{"pll1", {100e6}, 0, 1e-3}};
  c.images[0].blocks = {
      {"regs", "ip_regbank", 0x0000, {{"id_value", "0x5A17"}}, 0},
      {"uart0", "ip_avalon_uart", 0x0100, {{"baud", "115200"}}, 1},
      {"leds", "ip_avalon_pio", 0x0200, {{"width", "4"}, {"direction", "output"}}, -1},
      {"ram", "ip_scratch_ram", 0x1000, {{"size_bytes", "4096"}}, -1}};
  c.images[0].pins = {{"PIN_M2", "uart0", "txd"}, {"PIN_M1", "uart0", "rxd"},
                      {"PIN_D1", "leds", "d0"}, {"PIN_D2", "leds", "d1"}, {"PIN_D3", "leds", "d2"}, {"PIN_D4", "leds", "d3"}};
  return c;
}

struct Tb : sc_module {
  SC_HAS_PROCESS(Tb);
  emif::EmifMasterStim cpu{"cpu"};
  dt::common::BusRouter cpu_bus{"cpu_bus"};
  emif::Emif16Bridge bridge;
  Max10Fpga fpga{"fpga", example_cfg()};
  sc_signal<bool> xint1{"xint1"}, xint2{"xint2"}, at{"at"}, conf_done{"conf_done"}, locked{"locked"};
  sc_signal<uint32_t> cs2_cr{"cs2_cr"}, wccr{"wccr"};
  dt::common::ClockRate emif_clk{"emif_clk", 100e6};
  dt::common::Net uart_tx{"uart_tx"}, uart_rx{"uart_rx"}, led[4] = {dt::common::Net{"led0"}, dt::common::Net{"led1"},
                                                                     dt::common::Net{"led2"}, dt::common::Net{"led3"}};
  std::string console;

  static emif::Config bridge_cfg() {
    emif::Config c;
    c.emif = 1; c.cs = 2; c.fpga_base = 0; c.addr_shift = 1;
    return c;
  }

  explicit Tb(sc_module_name n) : sc_module(n), bridge("bridge", bridge_cfg()) {
    cpu.sock.bind(cpu_bus.target);
    cpu_bus.map(bridge.cpu_window_base(), bridge.cpu_window_size(), bridge.cpu, "emif1_cs2");
    bridge.fpga.bind(fpga.bridge);
    bridge.cs_cr.bind(cs2_cr);
    bridge.wccr.bind(wccr);
    bridge.emif_clk.bind(emif_clk);
    bridge.at_pulse.bind(at);
    fpga.irq[0].bind(xint1);
    fpga.irq[1].bind(xint2);
    fpga.conf_done.bind(conf_done);
    fpga.pll_locked.bind(locked);
    fpga.io[size_t(fpga.io_index("PIN_M2"))].bind(uart_tx);
    fpga.io[size_t(fpga.io_index("PIN_M1"))].bind(uart_rx);
    for (int k = 0; k < 4; ++k) fpga.io[size_t(fpga.io_index("PIN_D" + std::to_string(k + 1)))].bind(led[k]);
    dt::fpga::emif::AsyncCsConfig cr;
    cr.r_setup = 1; cr.r_strobe = 4; cr.r_hold = 0; cr.w_setup = 0; cr.w_strobe = 2; cr.w_hold = 1; cr.ta = 1; cr.ew = false;
    cs2_cr.write(cr.encode());
    wccr.write(dt::fpga::emif::kWccrReset);
    SC_THREAD(firmware);
    SC_THREAD(terminal);
  }

  // A terminal on the FPGA UART pins: 8N1, 115200 baud from a 100 MHz fabric clock.
  void terminal() {
    const sc_time b(869.0 / 100e6, SC_SEC);   // divisor int(100e6/115200 + 0.5) = 868
    for (;;) {
      wait(uart_tx.value_changed_event());
      if (uart_tx.level() || !fpga.user_mode()) continue;
      wait(b / 2);
      uint32_t d = 0;
      for (int i = 0; i < 8; ++i) { wait(b); if (uart_tx.level()) d |= 1u << i; }
      wait(b);
      if (uart_tx.level()) console += static_cast<char>(d);
    }
  }

  void firmware() {
    wait(SC_ZERO_TIME);
    // 1. FPGA still configuring: EMIF reads float high (no FPGA answer, bridge float_value).
    CHECK_EQ(cpu.rd16(W(0x00)), 0xFFFFu);
    CHECK(!conf_done.read());
    int polls = 0;
    while (cpu.rd16(W(0x00)) != 0x5A17) { wait(sc_time(100, SC_US)); ++polls; }
    CHECK(polls >= 30 && polls <= 40);                  // 3.7 ms configuration (single compressed)
    CHECK(conf_done.read());
    // 2. Wait for the PLL (fabric clock), then talk to the UART through 16-bit EMIF cycles.
    while (!locked.read()) wait(locked.value_changed_event());
    CHECK_EQ(cpu.rd16(W(0x100 + IpAvalonUart::DIVISOR)), 868u);
    CHECK_EQ(cpu.rd32(W(0x100 + IpAvalonUart::STATUS)), uint32_t(IpAvalonUart::TRDY | IpAvalonUart::TMT));
    for (char ch : std::string("Hi")) {
      while (!(cpu.rd16(W(0x100 + IpAvalonUart::STATUS)) & IpAvalonUart::TRDY)) wait(sc_time(10, SC_US));
      cpu.wr16(W(0x100 + IpAvalonUart::TXDATA), static_cast<uint16_t>(ch));
    }
    wait(sc_time(250, SC_US));
    CHECK(console == "Hi");
    // 3. LEDs on the board nets.
    cpu.wr16(W(0x200), 0x5);
    wait(sc_time(1, SC_US));
    CHECK(led[0].state() == dt::common::NetState::High);
    CHECK(led[1].state() == dt::common::NetState::Low);
    CHECK(led[2].state() == dt::common::NetState::High);
    // 4. FPGA interrupt to XINT1 (register bank IRQ_SET), RAM through 32-bit EMIF access.
    cpu.wr16(W(0x08), 0x1);                               // IRQ_ENABLE
    cpu.wr16(W(0x0A), 0x1);                               // IRQ_SET
    wait(sc_time(1, SC_US));
    CHECK(xint1.read());
    cpu.wr16(W(0x06), 0x1);                               // IRQ_STATUS W1C
    wait(sc_time(1, SC_US));
    CHECK(!xint1.read());
    cpu.wr32(W(0x1000), 0xCAFE1234);
    CHECK_EQ(cpu.rd32(W(0x1000)), 0xCAFE1234u);
    sc_stop();
  }
};

int sc_main(int, char*[]) {
  sc_report_handler::set_actions(SC_WARNING, SC_DISPLAY);
  Tb tb("tb");
  sc_start(sc_time(100, SC_MS));
  CHECK(sc_time_stamp() < sc_time(100, SC_MS));
  return mt::run_all_already_run();
}
