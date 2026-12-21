// RS-485 transceiver behind the TM4C123 UART model, driven the way firmware does it:
// UART1 at 115200 8N1, DE on a GPIO pin, RE tied low. The remote node is an ADM2682E with a
// serial endpoint (virtual COM port).
//   1. DE dropped as soon as the TX FIFO is empty (UARTFR.TXFE): the last character is still
//      in the shift register, so it never reaches the line.
//   2. DE dropped once UARTFR.BUSY clears: everything arrives.
//   3. The remote node answers; the UART receives its own request as echo, then the answer.
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include <string>

#include "dt/common/bus.hpp"
#include "dt/common/net.hpp"
#include "dt/interfaces/rs485/rs485_sc.hpp"
#include "dt/serial/serial_endpoint.hpp"
#include "dt/soc/tm4c123/uart/uart_sc.hpp"
#include "mini_test.hpp"

using namespace sc_core;
namespace r = dt::interfaces::rs485;
namespace U = dt::soc::tm4c123::uart;
using dt::common::Drive;

struct Fw : sc_module {
  tlm_utils::simple_initiator_socket<Fw> bus{"bus"};
  dt::common::NetPort de_pin{"de_pin"};
  dt::serial::SerialEndpoint* remote = nullptr;
  r::Rs485Transceiver* remote_x = nullptr;
  r::Rs485Transceiver* local_x = nullptr;
  int de_id = -1;
  SC_HAS_PROCESS(Fw);
  explicit Fw(sc_module_name n) : sc_module(n) { SC_THREAD(run); }
  void start_of_simulation() override { de_id = de_pin->register_driver("pb2"); de(false); }
  void de(bool on) { de_pin->drive(de_id, on ? Drive::High : Drive::Low); }

  uint32_t rd(uint32_t off) {
    unsigned char b[4] = {};
    tlm::tlm_generic_payload gp;
    sc_time d = SC_ZERO_TIME;
    dt::common::make_access(gp, tlm::TLM_READ_COMMAND, off, b, 4);
    bus->b_transport(gp, d);
    return static_cast<uint32_t>(dt::common::load_le(b, 4));
  }
  void wr(uint32_t off, uint32_t v) {
    unsigned char b[4];
    dt::common::store_le(b, 4, v);
    tlm::tlm_generic_payload gp;
    sc_time d = SC_ZERO_TIME;
    dt::common::make_access(gp, tlm::TLM_WRITE_COMMAND, off, b, 4);
    bus->b_transport(gp, d);
  }
  void send(const std::string& s, bool wait_busy) {
    de(true);
    wait(2, SC_US);
    for (char c : s) wr(U::DR, static_cast<uint8_t>(c));
    if (wait_busy) while (rd(U::FR) & U::FR_BUSY) wait(1, SC_US);
    else while (!(rd(U::FR) & U::FR_TXFE)) wait(1, SC_US);
    de(false);
  }
  std::string drain() {
    std::string s;
    while (!(rd(U::FR) & U::FR_RXFE)) s.push_back(static_cast<char>(rd(U::DR) & 0xFF));
    return s;
  }

  void run() {
    const double clk = 16e6, baud = 115200;
    const uint32_t div = static_cast<uint32_t>(((clk * 8) / baud + 1) / 2);
    wr(U::CTL, 0);
    wr(U::IBRD, div / 64);
    wr(U::FBRD, div % 64);
    wr(U::LCRH, (3u << 5) | U::LCRH_FEN);
    wr(U::CTL, U::CTL_UARTEN | U::CTL_TXE | U::CTL_RXE);
    wait(10, SC_US);

    // 1. wrong: DE off at TXFE
    send("AB", false);
    wait(300, SC_US);
    CHECK(remote->received() == "A");
    CHECK_EQ(local_x->core().dropped_tx(), 1u);
    CHECK(drain() == "A");             // echo: only what was on the line
    remote->clear_received();

    // 2. right: DE off when BUSY clears
    send("AB", true);
    wait(100, SC_US);
    CHECK(remote->received() == "AB");
    CHECK(drain() == "AB");

    // 3. answer from the remote node
    remote_x->set_de(true);
    wait(1, SC_US);
    remote->send("ok");
    while (!remote->tx_idle()) wait(1, SC_US);
    remote_x->set_de(false);
    wait(50, SC_US);
    CHECK(drain() == "ok");
    CHECK(remote->received() == "ABok");   // remote's own echo
    sc_stop();
  }
};

int sc_main(int, char*[]) {
  U::Params up;
  up.index = 1;
  U::Uart uart1("uart1", up);
  Fw fw("fw");
  r::Params lp;
  lp.core.part = r::Part::LTC2855;
  r::Rs485Transceiver x1("x1", lp);
  r::Params rp;
  rp.core.part = r::Part::ADM2682E;
  r::Rs485Transceiver x2("x2", rp);
  dt::serial::EndpointParams ep;
  ep.baud = 115200;
  ep.log_bytes = false;
  dt::serial::SerialEndpoint vcp("vcp", ep);
  dt::common::Net line("line"), de_net("de_net");

  fw.bus.bind(uart1.bus);
  uart1.tx_frame.bind(x1.di_frame);
  x1.ro_frame.bind(uart1.rx_frame);
  fw.de_pin(de_net);
  x1.de(de_net);
  x1.ab(line); x1.yz(line);
  x2.ab(line); x2.yz(line);
  vcp.tx_frame.bind(x2.di_frame);
  x2.ro_frame.bind(vcp.rx_frame);
  fw.remote = &vcp;
  fw.remote_x = &x2;
  fw.local_x = &x1;

  sc_start(1, SC_SEC);
  return mt::run_all_already_run();
}
