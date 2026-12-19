// SPDX-License-Identifier: Apache-2.0
// Intel soft IP blocks of the family layer: ip_avalon_uart (signal-level serial on board
// Nets, loopback, bit timing, errors, IRQ) inside a Max10Fpga, and ip_avalon_pio standalone
// in a plain FpgaContainer (blocks work without the device).
#include <systemc>
#include <tlm_utils/simple_initiator_socket.h>

#include <cmath>
#include <vector>

#include "dt/common/bus.hpp"
#include "dt/fpga/container/fpga_container.hpp"
#include "dt/fpga/max10/max10_fpga.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::fpga::max10;
using dt::common::Drive;
using U = IpAvalonUart;

struct Master : sc_module {
  tlm_utils::simple_initiator_socket<Master> sock{"sock"};
  explicit Master(sc_module_name n) : sc_module(n) {}
  tlm::tlm_response_status acc(bool w, uint64_t a, void* d, unsigned len) {
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, w ? tlm::TLM_WRITE_COMMAND : tlm::TLM_READ_COMMAND, a, static_cast<unsigned char*>(d), len);
    sc_time t = SC_ZERO_TIME;
    sock->b_transport(gp, t);
    wait(t);
    return gp.get_response_status();
  }
  uint32_t rd32(uint64_t a) { uint32_t v = 0; acc(false, a, &v, 4); return v; }
  void wr32(uint64_t a, uint32_t v) { acc(true, a, &v, 4); }
};

static Max10Config uart_cfg() {
  Max10Config c;
  c.part = "10M16SAU169C8G";
  c.clock_hz = 50e6;
  c.config_time_s = 1e-3;
  c.images[0].blocks = {
      {"uart0", "ip_avalon_uart", 0x000, {{"baud", "115200"}}, 0},
      {"uart1", "ip_avalon_uart", 0x020, {{"baud", "9600"}, {"data_bits", "7"}, {"parity", "even"},
                                          {"stop_bits", "2"}, {"fixed_baud", "false"}}, 1}};
  c.images[0].pins = {{"PIN_A1", "uart0", "txd"}, {"PIN_A2", "uart0", "rxd"},
                      {"PIN_B1", "uart1", "txd"}, {"PIN_B2", "uart1", "rxd"}};
  return c;
}

struct Tb : sc_module {
  SC_HAS_PROCESS(Tb);
  Master cpu{"cpu"};
  Max10Fpga fpga{"fpga", uart_cfg()};
  dt::common::Net loop{"loop"}, tx1{"tx1"}, rx1{"rx1"};
  sc_signal<bool> irq0{"irq0"}, irq1{"irq1"};
  int rx1_drv = -1;
  std::vector<sc_time> loop_edges;
  std::vector<uint32_t> tx1_bytes;

  // Standalone PIO in a plain container (no device).
  Master cpu2{"cpu2"};
  dt::fpga::FpgaContainer plain{"plain", plain_cfg()};
  dt::common::Net led0{"led0"}, sw1{"sw1"};
  int sw_drv = -1;
  static dt::fpga::ContainerConfig plain_cfg() {
    register_max10_blocks(dt::fpga::BlockRegistry::instance());
    dt::fpga::ContainerConfig c;
    c.blocks = {{"pio", "ip_avalon_pio", 0x0, {{"width", "2"}, {"direction", "bidir"}}, -1}};
    return c;
  }

  explicit Tb(sc_module_name n) : sc_module(n) {
    cpu.sock.bind(fpga.bridge);
    fpga.irq[0].bind(irq0);
    fpga.irq[1].bind(irq1);
    fpga.io[static_cast<size_t>(fpga.io_index("PIN_A1"))].bind(loop);   // txd and rxd on one wire: loopback
    fpga.io[static_cast<size_t>(fpga.io_index("PIN_A2"))].bind(loop);
    fpga.io[static_cast<size_t>(fpga.io_index("PIN_B1"))].bind(tx1);
    fpga.io[static_cast<size_t>(fpga.io_index("PIN_B2"))].bind(rx1);
    rx1_drv = rx1.register_driver("tb");
    cpu2.sock.bind(plain.bridge);
    auto* pio = dynamic_cast<Max10Block*>(plain.block("pio"));
    pio->pin_port("d0")->bind(led0);
    pio->pin_port("d1")->bind(sw1);
    sw_drv = sw1.register_driver("switch");
    SC_THREAD(run);
    SC_THREAD(watch_loop);
    SC_THREAD(decode_tx1);
  }

  void watch_loop() {
    for (;;) { wait(loop.value_changed_event()); loop_edges.push_back(sc_time_stamp()); }
  }
  // 7E2 receiver for uart1's txd at 9600.6 baud (divisor 5207 at 50 MHz).
  void decode_tx1() {
    const sc_time b(5208.0 / 50e6, SC_SEC);
    for (;;) {
      wait(tx1.value_changed_event());
      if (tx1.level()) continue;
      wait(b / 2);
      uint32_t d = 0;
      for (int i = 0; i < 8; ++i) { wait(b); if (tx1.level()) d |= 1u << i; }   // 7 data + parity
      wait(b);
      if (tx1.level()) tx1_bytes.push_back(d);
    }
  }
  void send_rx1(uint32_t bits9, int nbits, const sc_time& b) {   // LSB first, start bit added
    rx1.drive(rx1_drv, Drive::Low);
    wait(b);
    for (int i = 0; i < nbits; ++i) { rx1.drive(rx1_drv, (bits9 >> i) & 1u ? Drive::High : Drive::Low); wait(b); }
    rx1.drive(rx1_drv, Drive::High);
    wait(b * 3);
  }

  void run() {
    rx1.drive(rx1_drv, Drive::High);
    wait(sc_time(1, SC_US));
    CHECK(loop.state() == dt::common::NetState::High);      // weak pull-up during configuration
    wait(sc_time(1, SC_MS));
    CHECK(fpga.user_mode());
    CHECK_EQ(cpu.rd32(U::STATUS), U::TRDY | U::TMT);
    CHECK_EQ(cpu.rd32(U::DIVISOR), 434u);                    // int(50e6 / 115200 + 0.5)
    CHECK(loop.state() == dt::common::NetState::High);      // idle line driven high

    // ---- loopback byte, bit timing, RRDY interrupt
    cpu.wr32(U::CONTROL, U::RRDY);                           // irrdy
    loop_edges.clear();
    const sc_time t0 = sc_time_stamp();
    cpu.wr32(U::TXDATA, 0x55);
    wait(sc_time(1, SC_US));
    CHECK_EQ(cpu.rd32(U::STATUS) & (U::TRDY | U::TMT), uint32_t(U::TRDY));   // in the shifter
    const double bt = 435.0 / 50e6;                          // (divisor + 1) / clk
    wait(sc_time(10 * bt, SC_SEC));
    CHECK(loop_edges.size() >= 2);
    if (loop_edges.size() >= 2) {
      CHECK_NEAR((loop_edges[0] - t0).to_seconds(), 0.0, 1e-8);          // start bit at once
      CHECK_NEAR((loop_edges[1] - loop_edges[0]).to_seconds(), bt, 1e-9); // 0x55: bit0 = 1 after one bit
    }
    CHECK_EQ(cpu.rd32(U::STATUS) & (U::RRDY | U::TMT), uint32_t(U::RRDY | U::TMT));
    wait(sc_time(10, SC_NS));
    CHECK(irq0.read());
    CHECK_EQ(cpu.rd32(U::RXDATA), 0x55u);
    wait(sc_time(10, SC_NS));
    CHECK(!irq0.read());
    CHECK_EQ(cpu.rd32(U::STATUS) & U::RRDY, 0u);

    // ---- overrun and transmit overrun, status write clears errors
    cpu.wr32(U::CONTROL, 0);
    cpu.wr32(U::TXDATA, 0x01);
    cpu.wr32(U::TXDATA, 0x02);
    cpu.wr32(U::TXDATA, 0x03);                               // holding register still full
    CHECK(cpu.rd32(U::STATUS) & U::TOE);
    wait(sc_time(25 * bt, SC_SEC));
    uint32_t st = cpu.rd32(U::STATUS);
    CHECK(st & U::ROE);
    CHECK(st & U::E);
    CHECK_EQ(cpu.rd32(U::RXDATA), 0x02u);                    // second byte overwrote the first
    cpu.wr32(U::CONTROL, U::E);                              // ie
    wait(sc_time(10, SC_NS));
    CHECK(irq0.read());
    cpu.wr32(U::STATUS, 0);
    st = cpu.rd32(U::STATUS);
    CHECK_EQ(st & (U::ROE | U::TOE | U::E), 0u);
    wait(sc_time(10, SC_NS));
    CHECK(!irq0.read());

    // ---- uart1: writable divisor, 7 data bits, even parity, 2 stop bits
    cpu.wr32(0x20 + U::DIVISOR, 5207);
    CHECK_EQ(cpu.rd32(0x20 + U::DIVISOR), 5207u);
    const sc_time b1(5208.0 / 50e6, SC_SEC);
    cpu.wr32(0x20 + U::TXDATA, 0x41);
    wait(b1 * 12);
    CHECK_EQ(tx1_bytes.size(), size_t(1));
    if (!tx1_bytes.empty()) CHECK_EQ(tx1_bytes[0], 0x41u);   // parity bit (bit 7) = 0 for two ones
    send_rx1(0x41, 8, b1);                                   // 0x41 + even parity 0
    st = cpu.rd32(0x20 + U::STATUS);
    CHECK(st & U::RRDY);
    CHECK_EQ(st & U::PE, 0u);
    CHECK_EQ(cpu.rd32(0x20 + U::RXDATA), 0x41u);
    send_rx1(0x41 | 0x80, 8, b1);                            // wrong parity
    CHECK(cpu.rd32(0x20 + U::STATUS) & U::PE);
    cpu.wr32(0x20 + U::STATUS, 0);
    cpu.rd32(0x20 + U::RXDATA);
    rx1.drive(rx1_drv, Drive::Low);                          // break: line low for > one frame
    wait(b1 * 15);
    rx1.drive(rx1_drv, Drive::High);
    wait(b1 * 2);
    st = cpu.rd32(0x20 + U::STATUS);
    CHECK(st & U::FE);
    CHECK(st & U::BRK);
    CHECK_EQ(cpu.rd32(0x20 + U::RXDATA), 0u);

    // ---- standalone PIO (plain container, no device): drive and read pins
    cpu2.wr32(0x4, 0x1);                                     // d0 output
    cpu2.wr32(0x0, 0x1);
    wait(sc_time(10, SC_NS));
    CHECK(led0.state() == dt::common::NetState::High);
    sw1.drive(sw_drv, Drive::High);
    wait(sc_time(10, SC_NS));
    CHECK_EQ(cpu2.rd32(0x0), 0x3u);
    sc_stop();
  }
};

int sc_main(int, char*[]) {
  sc_report_handler::set_actions(SC_WARNING, SC_DISPLAY);
  Tb tb("tb");
  sc_start(sc_time(1, SC_SEC));
  CHECK(sc_time_stamp() < sc_time(1, SC_SEC));
  return mt::run_all_already_run();
}
