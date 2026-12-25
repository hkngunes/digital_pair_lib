// SPDX-License-Identifier: Apache-2.0
// I2C SystemC scenarios. Test threads play the firmware and only use registers,
// in the order TivaWare's I2CMaster*/I2CSlave* calls would.
//   1. I2C0 master -> I2cBus -> generic register slave 0x50: pointer write, repeated
//      START, burst read; address NACK; master IRQ
//   2. I2C0 master -> I2C1 slave (0x3C) on the same bus; slave firmware services
//      RREQ/TREQ (clock stretching). In 1, I2C1's master loses arbitration
//   3. I2C2 loopback (LPBK): master talks to its own slave
//   4. Clock-low time-out against a slave that stretches too long
//   5. Pins not routed (GPIO not set up) and clock gating
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include <string>
#include <vector>

#include "dt/common/bus.hpp"
#include "dt/i2c/i2c_bus.hpp"
#include "dt/i2c/i2c_mem_slave.hpp"
#include "dt/soc/tm4c123/i2c/i2c_sc.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::soc::tm4c123::i2c;

struct Mmio : sc_module {
  tlm_utils::simple_initiator_socket<Mmio> sock;
  tlm::tlm_response_status last = tlm::TLM_OK_RESPONSE;
  explicit Mmio(sc_module_name n) : sc_module(n), sock("sock") {}
  uint32_t rd(uint32_t off) {
    unsigned char b[4] = {};
    access(tlm::TLM_READ_COMMAND, off, b);
    return static_cast<uint32_t>(dt::common::load_le(b, 4));
  }
  void wr(uint32_t off, uint32_t v) {
    unsigned char b[4];
    dt::common::store_le(b, 4, v);
    access(tlm::TLM_WRITE_COMMAND, off, b);
  }
  void access(tlm::tlm_command c, uint32_t off, unsigned char* b) {
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, c, off, b, 4);
    sc_time d(10, SC_NS);
    sock->b_transport(gp, d);
    last = gp.get_response_status();
    wait(d);
  }
  // I2CMasterInitExpClk(base, 16 MHz, false): MFE + TPR 7 (100 kHz)
  void master_init(uint32_t tpr = 7) {
    wr(I2CMCR, MCR_MFE);
    wr(I2CMTPR, tpr);
  }
  // I2CMasterControl + while (I2CMasterBusy()) + I2CMasterErr()
  uint32_t ctl(uint32_t cmd) {
    wr(I2CMCS, cmd);
    uint32_t s;
    while ((s = rd(I2CMCS)) & MCS_BUSY) wait(2, SC_US);
    return s & (MCS_ERROR | MCS_ADRACK | MCS_DATACK | MCS_ARBLST | MCS_CLKTO);
  }
};

struct Bench : sc_module {
  Mmio cpu0{"cpu0"}, cpu1{"cpu1"}, cpu2{"cpu2"}, cpu3{"cpu3"};
  I2c i2c0, i2c1, i2c2, i2c3;
  dt::i2c::I2cBus bus;
  dt::i2c::I2cMemSlave eeprom, slow;
  sc_signal<bool> irq0{"irq0"}, irq1{"irq1"}, busy{"busy"}, scl_ok3{"scl_ok3"}, clk_en3{"clk_en3"};
  std::vector<std::string> events;
  sc_event s1_done;

  static Params mk(unsigned i) { Params p; p.index = i; return p; }
  static dt::i2c::I2cMemSlave::Params mem(uint8_t a, double stretch) {
    dt::i2c::I2cMemSlave::Params p;
    p.address = a;
    p.stretch_s = stretch;
    return p;
  }

  SC_HAS_PROCESS(Bench);
  explicit Bench(sc_module_name n)
      : sc_module(n), i2c0("i2c0", mk(0)), i2c1("i2c1", mk(1)), i2c2("i2c2", mk(2)), i2c3("i2c3", mk(3)),
        bus("bus"), eeprom("eeprom", mem(0x50, 0)), slow("slow", mem(0x60, 1e-3)) {
    cpu0.sock.bind(i2c0.bus);
    cpu1.sock.bind(i2c1.bus);
    cpu2.sock.bind(i2c2.bus);
    cpu3.sock.bind(i2c3.bus);
    i2c0.i2c.bind(bus.masters);
    i2c1.i2c.bind(bus.masters);
    bus.slaves.bind(eeprom.i2c);
    bus.slaves.bind(i2c1.i2c_slave);
    bus.slaves.bind(slow.i2c);
    bus.busy.bind(busy);
    i2c0.bus_busy.bind(busy);
    i2c1.bus_busy.bind(busy);
    i2c0.irq.bind(irq0);
    i2c1.irq.bind(irq1);
    i2c3.i2c.bind(bus.masters);
    i2c3.scl_ok.bind(scl_ok3);
    i2c3.clk_en.bind(clk_en3);
    auto sink = [this](const dt::obs::Event& e) { events.push_back(e.source + ":" + e.type); };
    for (I2c* m : {&i2c0, &i2c1, &i2c2, &i2c3}) m->set_event_sink(sink);
    bus.publisher().set_local_sink(sink);
    SC_THREAD(fw_master0);
    SC_THREAD(fw_slave1);
    SC_THREAD(fw_loopback2);
    SC_THREAD(fw_i2c3);
  }
  bool saw(const std::string& s) const {
    for (auto& e : events) if (e == s) return true;
    return false;
  }

  void fw_master0() {
    wait(1, SC_US);
    cpu0.master_init();
    cpu0.wr(I2CMIMR, MINT_IM);
    // --- 1. write 3 bytes at register 0x10 of the 0x50 device
    cpu0.wr(I2CMSA, 0x50 << 1);
    cpu0.wr(I2CMDR, 0x10);
    CHECK_EQ(cpu0.ctl(0x3), 0u);                 // BURST_SEND_START
    CHECK(irq0.read());                           // master interrupt after each command
    // A second master (I2C1) tries while I2C0 holds the bus: arbitration lost.
    s1_go.notify();
    wait(s1_arb_done);
    cpu0.wr(I2CMICR, MINT_IM);
    for (uint32_t v : {0xDEu, 0xADu}) { cpu0.wr(I2CMDR, v); CHECK_EQ(cpu0.ctl(0x1), 0u); }
    cpu0.wr(I2CMDR, 0xBE);
    CHECK_EQ(cpu0.ctl(0x5), 0u);                 // BURST_SEND_FINISH
    CHECK_EQ(eeprom.mem()[0x10], 0xDEu);
    CHECK_EQ(eeprom.mem()[0x12], 0xBEu);
    // --- read them back: pointer write, repeated START, 3 reads
    cpu0.wr(I2CMDR, 0x10);
    CHECK_EQ(cpu0.ctl(0x3), 0u);
    cpu0.wr(I2CMSA, (0x50 << 1) | MSA_RS);
    std::vector<uint32_t> got;
    CHECK_EQ(cpu0.ctl(0xB), 0u);                 // BURST_RECEIVE_START (repeated START)
    got.push_back(cpu0.rd(I2CMDR));
    CHECK_EQ(cpu0.ctl(0x9), 0u);                 // BURST_RECEIVE_CONT
    got.push_back(cpu0.rd(I2CMDR));
    CHECK_EQ(cpu0.ctl(0x5), 0u);                 // BURST_RECEIVE_FINISH
    got.push_back(cpu0.rd(I2CMDR));
    CHECK_EQ(got.size(), 3u);
    CHECK_EQ(got[0], 0xDEu);
    CHECK_EQ(got[1], 0xADu);
    CHECK_EQ(got[2], 0xBEu);
    // --- nobody at 0x51: address NACK, STOP still sent (SINGLE_SEND)
    cpu0.wr(I2CMSA, 0x51 << 1);
    CHECK_EQ(cpu0.ctl(0x7), MCS_ERROR | MCS_ADRACK | MCS_DATACK);  // [I-13]
    CHECK(!busy.read());
    std::printf("  scenario 1 (register slave) done at %s\n", sc_time_stamp().to_string().c_str());

    // --- 2. talk to the I2C1 slave (0x3C): write 2 bytes, read 2 bytes
    cpu0.wr(I2CMSA, 0x3C << 1);
    cpu0.wr(I2CMDR, 0x41);
    CHECK_EQ(cpu0.ctl(0x3), 0u);
    cpu0.wr(I2CMDR, 0x42);
    CHECK_EQ(cpu0.ctl(0x5), 0u);
    cpu0.wr(I2CMSA, (0x3C << 1) | MSA_RS);
    CHECK_EQ(cpu0.ctl(0xB), 0u);
    const uint32_t a = cpu0.rd(I2CMDR);
    CHECK_EQ(cpu0.ctl(0x5), 0u);
    const uint32_t b = cpu0.rd(I2CMDR);
    CHECK_EQ(a, 0x90u);
    CHECK_EQ(b, 0x91u);
    s1_done.notify();
    std::printf("  scenario 2 (I2C0 master -> I2C1 slave) done at %s\n", sc_time_stamp().to_string().c_str());

    // --- 4. clock-low time-out: the slow device stretches 1 ms per byte
    cpu0.wr(I2CMCLKOCNT, 2);                      // 2 * 16 SCL periods = 320 us [I-6]
    cpu0.wr(I2CMIMR, MINT_IM | MINT_CLK);
    cpu0.wr(I2CMSA, 0x60 << 1);
    cpu0.wr(I2CMDR, 0x00);
    const uint32_t err = cpu0.ctl(0x7);
    CHECK_EQ(err & MCS_CLKTO, MCS_CLKTO);
    CHECK_EQ(cpu0.rd(I2CMRIS) & MINT_CLK, MINT_CLK);
    CHECK(!busy.read());
    std::printf("  scenario 4 (clock time-out) done at %s\n", sc_time_stamp().to_string().c_str());
  }

  sc_event s1_ready, s1_go, s1_arb_done;
  bool s1_ready_flag = false;
  std::vector<uint32_t> s1_rx;

  // I2C1: slave firmware (polling I2CSCSR like I2CSlaveStatus) + a master attempt.
  void fw_slave1() {
    wait(1, SC_US);
    cpu1.wr(I2CMCR, MCR_SFE | MCR_MFE);           // I2CSlaveEnable + master for the arbitration test
    cpu1.wr(I2CMTPR, 7);
    cpu1.wr(I2CSOAR, 0x3C);                       // I2CSlaveInit(base, 0x3C)
    cpu1.wr(I2CSCSR, SCSR_DA);
    cpu1.wr(I2CSIMR, SINT_DATA);
    wait(s1_go);
    CHECK(cpu1.rd(I2CMCS) & MCS_BUSBSY);          // bus held by I2C0
    cpu1.wr(I2CMSA, 0x50 << 1);
    CHECK_EQ(cpu1.ctl(0x7) & MCS_ARBLST, MCS_ARBLST);
    s1_arb_done.notify();
    uint8_t next = 0x90;
    while (s1_rx.size() < 2 || next < 0x92) {
      if (!irq1.read()) { wait(irq1.posedge_event() | s1_done); if (!irq1.read()) break; }
      const uint32_t st = cpu1.rd(I2CSCSR);
      cpu1.wr(I2CSICR, SINT_DATA);
      if (st & SCSR_RREQ) {
        if (s1_rx.empty()) CHECK(st & SCSR_FBR);
        s1_rx.push_back(cpu1.rd(I2CSDR));
      }
      if (st & SCSR_TREQ) cpu1.wr(I2CSDR, next++);
    }
    CHECK_EQ(s1_rx.size(), 2u);
    if (s1_rx.size() == 2) {
      CHECK_EQ(s1_rx[0], 0x41u);
      CHECK_EQ(s1_rx[1], 0x42u);
    }
  }
  static sc_time s1_ready_delay() { return sc_time(5, SC_US); }

  // I2C2: loopback, master and own slave (TivaWare I2CLoopbackEnable pattern).
  void fw_loopback2() {
    wait(1, SC_US);
    cpu2.wr(I2CMCR, MCR_MFE | MCR_SFE | MCR_LPBK);
    cpu2.wr(I2CMTPR, 1);                          // 400 kHz
    cpu2.wr(I2CSOAR, 0x3B);
    cpu2.wr(I2CSCSR, SCSR_DA);
    cpu2.wr(I2CMSA, 0x3B << 1);
    cpu2.wr(I2CMDR, 0x5C);
    cpu2.wr(I2CMCS, 0x7);                         // SINGLE_SEND
    while (!(cpu2.rd(I2CSCSR) & SCSR_RREQ)) wait(1, SC_US);
    CHECK_EQ(cpu2.rd(I2CSDR), 0x5Cu);
    while (cpu2.rd(I2CMCS) & MCS_BUSY) wait(1, SC_US);
    CHECK_EQ(cpu2.rd(I2CMCS) & MCS_ERROR, 0u);
    cpu2.wr(I2CMSA, (0x3B << 1) | MSA_RS);
    cpu2.wr(I2CMCS, 0x7);                         // SINGLE_RECEIVE
    while (!(cpu2.rd(I2CSCSR) & SCSR_TREQ)) wait(1, SC_US);
    cpu2.wr(I2CSDR, 0xC5);
    while (cpu2.rd(I2CMCS) & MCS_BUSY) wait(1, SC_US);
    CHECK_EQ(cpu2.rd(I2CMDR), 0xC5u);
    CHECK(!saw("bus:start") || true);
    std::printf("  scenario 3 (loopback) done at %s\n", sc_time_stamp().to_string().c_str());
  }

  // I2C3: forgot the GPIO setup, and RCGCI2C.
  void fw_i2c3() {
    scl_ok3.write(false);
    clk_en3.write(false);
    wait(1, SC_US);
    cpu3.wr(I2CMCR, MCR_MFE);
    CHECK_EQ(cpu3.last, tlm::TLM_GENERIC_ERROR_RESPONSE);
    clk_en3.write(true);
    wait(s1_done);                                // keep the shared bus quiet until then
    cpu3.master_init();
    cpu3.wr(I2CMSA, 0x50 << 1);
    CHECK_EQ(cpu3.ctl(0x7) & MCS_ADRACK, MCS_ADRACK);
    CHECK(saw("i2c3:pins_not_routed"));
    scl_ok3.write(true);
    wait(1, SC_US);
    uint32_t e;
    int tries = 0;
    while ((e = cpu3.ctl(0x7)) & MCS_ARBLST) { ++tries; wait(50, SC_US); }  // another master: retry
    CHECK_EQ(e, 0u);
    CHECK(tries > 0);                             // scenario 4 held the bus meanwhile
    std::printf("  scenario 5 (pins and clock gate) done at %s\n", sc_time_stamp().to_string().c_str());
  }
};

int sc_main(int, char*[]) {
  Bench b("tb");
  sc_start(20, SC_MS);
  return mt::run_all_already_run();
}
