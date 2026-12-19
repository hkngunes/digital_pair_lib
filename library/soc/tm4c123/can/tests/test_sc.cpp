// SystemC scenario: CAN0 and CAN1 models on one dt::can::CanBus with a test-system
// node and a SocketCAN bridge (socket absent here: test hooks only), a CPU-like
// initiator using TivaWare register sequences, IRQ lines, clock gating and reset.
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include <cstdio>
#include <vector>

#include <linux/can.h>

#include "dt/can/can_bus.hpp"
#include "dt/can/socketcan_bridge.hpp"
#include "dt/common/bus.hpp"
#include "dt/soc/tm4c123/can/can_sc.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::soc::tm4c123::can;
using dt::can::CanBus;
using dt::can::CanFrame;
using dt::can::FrameOutcome;

struct Cpu : sc_module {
  tlm_utils::simple_initiator_socket<Cpu> m0{"m0"}, m1{"m1"};
  sc_in<bool> irq0{"irq0"}, irq1{"irq1"};
  sc_signal<bool>* clk_en1 = nullptr;
  sc_signal<bool>* rst1 = nullptr;
  CanBus* bus = nullptr;
  dt::can::SocketCanBridge* bridge = nullptr;
  int tester = -1;
  std::vector<CanFrame> monitor;
  SC_HAS_PROCESS(Cpu);
  explicit Cpu(sc_module_name n) : sc_module(n) { SC_THREAD(run); }

  tlm::tlm_response_status acc(int which, bool wr, uint32_t off, uint32_t& v) {
    tlm::tlm_generic_payload gp;
    uint8_t d[4];
    dt::common::store_le(d, 4, v);
    dt::common::make_access(gp, wr ? tlm::TLM_WRITE_COMMAND : tlm::TLM_READ_COMMAND, off, d, 4);
    sc_time t = sc_time(20, SC_NS);
    (which ? m1 : m0)->b_transport(gp, t);
    wait(t);
    if (!wr) v = static_cast<uint32_t>(dt::common::load_le(d, 4));
    return gp.get_response_status();
  }
  void W(int c, uint32_t off, uint32_t v) { acc(c, true, off, v); }
  uint32_t R(int c, uint32_t off) { uint32_t v = 0; acc(c, false, off, v); return v; }

  void init_500k(int c) {  // CANInit + CANBitRateSet(16 MHz, 500k) register sequence
    W(c, CTL, CTL_INIT);
    W(c, IF1CRQ + IF_CMSK, CMSK_WRNRD | CMSK_ARB | CMSK_CONTROL);
    W(c, IF1CRQ + IF_ARB2, 0); W(c, IF1CRQ + IF_MCTL, 0);
    for (unsigned m = 1; m <= 32; ++m) W(c, IF1CRQ + IF_CRQ, m);
    W(c, CTL, CTL_INIT | CTL_CCE);
    W(c, BIT, (1u << BIT_TSEG2_S) | (12u << BIT_TSEG1_S) | 1u);  // prescaler 2, 16 tq
    W(c, BRPE, 0);
    W(c, CTL, CTL_INIT);
  }
  void obj(int c, unsigned n, uint32_t arb2, uint32_t mctl, uint32_t d0 = 0, uint32_t msk2 = 0) {
    W(c, IF1CRQ + IF_CMSK, CMSK_WRNRD | CMSK_ARB | CMSK_CONTROL | CMSK_DATAA | CMSK_DATAB | CMSK_MASK);
    W(c, IF1CRQ + IF_MSK1, 0); W(c, IF1CRQ + IF_MSK2, msk2);
    W(c, IF1CRQ + IF_ARB1, 0); W(c, IF1CRQ + IF_ARB2, arb2);
    W(c, IF1CRQ + IF_MCTL, mctl);
    W(c, IF1CRQ + IF_DA1, d0); W(c, IF1CRQ + IF_DA2, 0); W(c, IF1CRQ + IF_DB1, 0); W(c, IF1CRQ + IF_DB2, 0);
    W(c, IF1CRQ + IF_CRQ, n);
  }
  uint32_t get_da1(int c, unsigned n) {
    W(c, IF2CRQ + IF_CMSK, CMSK_DATAA | CMSK_CONTROL | CMSK_ARB | CMSK_CLRINTPND | CMSK_NEWDAT);
    W(c, IF2CRQ + IF_CRQ, n);
    return R(c, IF2CRQ + IF_DA1);
  }

  void run() {
    // Clock gating: CAN1 clock off -> bus error, then on.
    *clk_en1 = false;
    wait(SC_ZERO_TIME);
    uint32_t v = 0;
    CHECK(acc(1, false, CTL, v) == tlm::TLM_GENERIC_ERROR_RESPONSE);
    *clk_en1 = true;
    wait(SC_ZERO_TIME);
    CHECK_EQ(R(1, CTL), 1u);

    init_500k(0); init_500k(1);
    // CAN1: object 1 receives 0x2A0..0x2AF (mask 0x7F0), RX interrupt.
    obj(1, 1, ARB2_MSGVAL | (0x2A0u << 2), MCTL_EOB | MCTL_RXIE | MCTL_UMASK, 0, (0x7F0u << 2));
    W(0, CTL, CTL_IE | CTL_SIE);
    W(1, CTL, CTL_IE);
    wait(100, SC_US);
    // CAN0 sends 0x2A5 with one data byte.
    obj(0, 2, ARB2_MSGVAL | ARB2_DIR | (0x2A5u << 2), MCTL_EOB | MCTL_TXRQST | MCTL_TXIE | 2, 0xBEEF);
    wait(irq1.posedge_event());
    const double t_rx = sc_time_stamp().to_seconds();
    CHECK_EQ(R(1, INT), 1u);
    CHECK_EQ(get_da1(1, 1), 0xBEEFu);
    wait(SC_ZERO_TIME);
    CHECK(!irq1.read());
    CHECK(irq0.read());
    CHECK_EQ(R(0, INT), uint32_t(INT_STATUS));
    CHECK(R(0, STS) & STS_TXOK);
    CHECK_EQ(R(0, INT), 2u);
    CHECK(t_rx > 100e-6 && t_rx < 300e-6);

    // Test-system node sends an extended frame; CAN1 FIFO object 2 accepts any extended id.
    obj(1, 2, ARB2_MSGVAL | ARB2_XTD, MCTL_EOB | MCTL_UMASK, 0, MSK2_MXTD);
    CanFrame f; f.ide = true; f.id = 0x1ABCDE01; f.dlc = 2; f.data[0] = 0x34; f.data[1] = 0x12; f.bit_time_s = 2e-6;
    bus->send(tester, f);
    wait(500, SC_US);
    CHECK_EQ(get_da1(1, 2), 0x1234u);
    CHECK_EQ(bus->test_node(tester).sent, 1u);
    CHECK_EQ(bus->test_node(tester).received.size(), size_t(1));   // saw CAN0's frame

    // Bridge: host side frame reaches CAN1; CAN0 frame reaches the host side.
    obj(1, 3, ARB2_MSGVAL | (0x123u << 2), MCTL_EOB);
    CanFrame h; h.id = 0x123; h.dlc = 1; h.data[0] = 0x77;
    bridge->host_inject(h);
    wait(500, SC_US);
    CHECK_EQ(get_da1(1, 3) & 0xFF, 0x77u);
    CHECK(bridge->to_host() >= 2u);

    // Wrong bit rate on the tester: CAN0/CAN1 flag errors, the frame is destroyed.
    CanFrame bad = f; bad.bit_time_s = 4e-6;
    bus->set_test_node_ack(tester, false);
    bus->send(tester, bad);
    wait(400, SC_US);
    CHECK(R(1, ERR) >> 8 >= 1u);  // REC counted
    CHECK(bus->core().frames_error() >= 1u);
    // Reset CAN1 via the SRCAN line: back to INIT, leaves the bus.
    *rst1 = true; wait(SC_ZERO_TIME); *rst1 = false; wait(SC_ZERO_TIME);
    CHECK_EQ(R(1, CTL), 1u);
    CHECK(monitor.size() >= 3u);
    sc_stop();
  }
};

int sc_main(int, char*[]) {
  CanBus bus("can_bus");
  Params p0; p0.index = 0;
  Params p1; p1.index = 1;
  Can can0("can0", p0), can1("can1", p1);
  dt::can::SocketCanParams sp; sp.ifname = "dt_no_such_if";
  dt::can::SocketCanBridge bridge("bridge", sp);
  Cpu cpu("cpu");
  sc_signal<bool> irq0("irq0"), irq1("irq1"), clk_en1("clk_en1"), rst1("rst1");
  sc_signal<double> sysclk("sysclk");
  sysclk.write(16e6);
  clk_en1.write(true);
  cpu.m0.bind(can0.bus); cpu.m1.bind(can1.bus);
  can0.irq(irq0); can1.irq(irq1); cpu.irq0(irq0); cpu.irq1(irq1);
  can0.sysclk_hz(sysclk); can1.sysclk_hz(sysclk);
  can1.clk_en(clk_en1); can1.reset(rst1);
  can0.can_tx.bind(bus.nodes); bus.to_nodes.bind(can0.can_rx);
  can1.can_tx.bind(bus.nodes); bus.to_nodes.bind(can1.can_rx);
  bridge.can_tx.bind(bus.nodes); bus.to_nodes.bind(bridge.can_rx);
  cpu.clk_en1 = &clk_en1; cpu.rst1 = &rst1; cpu.bus = &bus; cpu.bridge = &bridge;
  cpu.tester = bus.add_test_node("tester");
  bus.on_frame = [&cpu](const CanFrame& f, const FrameOutcome& o) { if (o.ok) cpu.monitor.push_back(f); };

  // Conversion helpers.
  CanFrame x; x.ide = true; x.id = 0x1234567; x.dlc = 3; x.data = {1, 2, 3};
  ::can_frame lf;
  dt::can::SocketCanBridge::to_linux(x, lf);
  CHECK_EQ(lf.can_id, 0x1234567u | CAN_EFF_FLAG);
  CanFrame y;
  CHECK(dt::can::SocketCanBridge::from_linux(lf, 2e-6, y));
  CHECK(x == y);
  lf.can_id = CAN_ERR_FLAG;
  CHECK(!dt::can::SocketCanBridge::from_linux(lf, 2e-6, y));

  sc_start(sc_time(50, SC_MS));
  CHECK(!bridge.socket_open());
  return mt::run_all_already_run();
}
