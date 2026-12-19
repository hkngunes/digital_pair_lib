// SPDX-License-Identifier: Apache-2.0
// SystemC scenario: CPU + uDMA share one BusRouter with SRAM and a fake UART-like TX FIFO.
//  1. Peripheral basic transfer driven by a LEVEL request (FIFO has room for a burst):
//     32 bytes reach the FIFO in order without overflow; the done pulse reaches the
//     peripheral's NVIC line through IrqMerge.
//  2. Software channel 30, auto mode memcpy of 256 words -> irq_sw pulse.
//  3. Bus error -> irq_err level until ERRCLR.
//  4. RCGCDMA gate (clk_en = false) -> register access is a bus error.
#include <systemc>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include <cstdio>
#include <deque>
#include <vector>

#include "dt/common/bus_router.hpp"
#include "dt/soc/tm4c123/udma/udma_sc.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::soc::tm4c123::udma;

constexpr uint64_t SRAM = 0x20000000, TABLE = 0x20000400, FIFO = 0x4000C000, UDMA = 0x400FF000;

struct Mem : sc_module {
  tlm_utils::simple_target_socket<Mem> socket;
  std::vector<uint8_t> m;
  std::vector<unsigned> masters;  // BusAttr.master_id seen
  Mem(sc_module_name n, size_t size) : sc_module(n), socket("socket"), m(size, 0) {
    socket.register_b_transport(this, &Mem::bt);
  }
  void bt(tlm::tlm_generic_payload& gp, sc_time& d) {
    const uint64_t a = gp.get_address();
    if (a + gp.get_data_length() > m.size()) { gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return; }
    if (auto* x = gp.get_extension<dt::common::BusAttr>()) masters.push_back(x->master_id);
    if (gp.is_read()) std::memcpy(gp.get_data_ptr(), &m[a], gp.get_data_length());
    else std::memcpy(&m[a], gp.get_data_ptr(), gp.get_data_length());
    d += sc_time(1, SC_NS);
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
  }
};

// TX FIFO of 8 bytes, drains one byte per microsecond. dma_req = room for 4 or more (level).
struct FakeTx : sc_module {
  tlm_utils::simple_target_socket<FakeTx> socket;
  dt::common::SignalOutPort dma_req;
  std::deque<uint8_t> fifo;
  std::vector<uint8_t> out;
  unsigned overflow = 0;
  SC_HAS_PROCESS(FakeTx);
  explicit FakeTx(sc_module_name n) : sc_module(n), socket("socket"), dma_req("dma_req") {
    socket.register_b_transport(this, &FakeTx::bt);
    SC_THREAD(drain);
    set_stack_size(256 * 1024);
    SC_METHOD(drive); sensitive << changed;
  }
  // Like a real peripheral model, the request line is written by this module's own process
  // (b_transport runs in the initiator's process).
  sc_event changed;
  void update() { changed.notify(SC_ZERO_TIME); }
  void drive() { dt::common::write_if_bound(dma_req, fifo.size() <= 4); }
  void bt(tlm::tlm_generic_payload& gp, sc_time&) {
    if (gp.is_write()) {
      if (fifo.size() >= 8) ++overflow; else fifo.push_back(gp.get_data_ptr()[0]);
      update();
    }
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
  }
  void drain() {
    update();
    while (true) {
      wait(1, SC_US);
      if (!fifo.empty()) { out.push_back(fifo.front()); fifo.pop_front(); update(); }
    }
  }
};

struct Master : sc_module {
  tlm_utils::simple_initiator_socket<Master> socket;
  tlm::tlm_response_status last = tlm::TLM_OK_RESPONSE;
  explicit Master(sc_module_name n) : sc_module(n), socket("socket") {}
  void access(tlm::tlm_command c, uint64_t a, unsigned char* d, unsigned len) {
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, c, a, d, len);
    sc_time t = SC_ZERO_TIME; socket->b_transport(gp, t); wait(t + sc_time(62.5, SC_NS));
    last = gp.get_response_status();
  }
  void wr(uint64_t a, uint32_t v) { unsigned char d[4]; dt::common::store_le(d, 4, v); access(tlm::TLM_WRITE_COMMAND, a, d, 4); }
  uint32_t rd(uint64_t a) { unsigned char d[4] = {}; access(tlm::TLM_READ_COMMAND, a, d, 4); return (uint32_t)dt::common::load_le(d, 4); }
};

struct Tb : sc_module {
  Master cpu{"cpu"};
  dt::common::BusRouter router{"router"};
  Mem sram{"sram", 0x8000};
  FakeTx tx{"uart0"};
  Udma dma{"udma"};
  dt::dma::IrqMerge merge{"irq5_or", 2};
  dt::common::Signal req{"req"}, done{"done"}, uart_irq{"uart_irq"}, nvic5{"nvic5"}, swirq{"swirq"},
      errirq{"errirq"}, clk_en{"clk_en"};
  dt::common::ClockRate sysclk{"sysclk"};
  unsigned nvic5_edges = 0, sw_edges = 0;
  SC_HAS_PROCESS(Tb);
  explicit Tb(sc_module_name n) : sc_module(n) {
    cpu.socket.bind(router.target);
    dma.master.bind(router.target);
    router.map(SRAM, 0x8000, sram.socket, "sram");
    router.map(FIFO, 0x1000, tx.socket, "uart0");
    router.map(UDMA, 0x1000, dma.bus, "udma");
    tx.dma_req.bind(req);
    dma.req_port("uart0_tx").bind(req);
    dma.done_port("uart0_tx").bind(done);
    merge.in[0].bind(uart_irq);
    merge.in[1].bind(done);
    merge.out.bind(nvic5);
    dma.irq_sw.bind(swirq);
    dma.irq_err.bind(errirq);
    dma.clk_hz.bind(sysclk);
    dma.clk_en.bind(clk_en);
    SC_THREAD(run);
    set_stack_size(512 * 1024);
    SC_METHOD(count5); sensitive << nvic5.posedge_event(); dont_initialize();
    SC_METHOD(countsw); sensitive << swirq.posedge_event(); dont_initialize();
  }
  void count5() { ++nvic5_edges; }
  void countsw() { ++sw_edges; }

  void wait_for(const unsigned& counter, unsigned target, double max_us) {
    const sc_time end = sc_time_stamp() + sc_time(max_us, SC_US);
    while (counter < target && sc_time_stamp() < end) wait(1, SC_US);
  }
  void structure(unsigned ch, uint32_t srcend, uint32_t dstend, uint32_t ctl) {
    cpu.wr(TABLE + ch * 16 + 0, srcend);
    cpu.wr(TABLE + ch * 16 + 4, dstend);
    cpu.wr(TABLE + ch * 16 + 8, ctl);
  }

  void run() {
    sysclk.write(16e6);
    clk_en.write(true);
    wait(SC_ZERO_TIME);
    // SysCtlPeripheralEnable(UDMA); uDMAEnable(); uDMAControlBaseSet(table)
    cpu.wr(UDMA + reg::CFG, 1);
    cpu.wr(UDMA + reg::CTLBASE, TABLE);
    CHECK_EQ(cpu.rd(UDMA + reg::CTLBASE), uint32_t(TABLE));

    // ---- 1. UART0 TX basic, 32 bytes, ARB 4, level request -----------------------------
    for (unsigned i = 0; i < 32; i += 4) cpu.wr(SRAM + 0x2000 + i, 0x03020100u + 0x04040404u * (i / 4));
    structure(9, SRAM + 0x2000 + 31, FIFO, 0xC0000000u /*dst none, src inc 8*/ | (2u << 14) | (31u << 4) | 1u);
    cpu.wr(UDMA + reg::ENASET, 1u << 9);
    wait_for(nvic5_edges, 1, 200);
    CHECK_EQ(nvic5_edges, 1u);
    wait(20, SC_US);
    CHECK_EQ(tx.out.size(), 32u);
    for (unsigned i = 0; i < tx.out.size(); ++i) CHECK_EQ(tx.out[i], uint8_t(i));
    CHECK_EQ(tx.overflow, 0u);
    CHECK_EQ(cpu.rd(TABLE + 9 * 16 + 8) & 0x3FF7u, 0u);  // uDMAChannelModeGet == STOP, size 0
    CHECK_EQ(cpu.rd(UDMA + reg::ENASET), 0u);
    CHECK_EQ(cpu.rd(UDMA + reg::CHIS), 1u << 9);
    cpu.wr(UDMA + reg::CHIS, 1u << 9);
    bool saw_dma = false;
    for (unsigned m : sram.masters) saw_dma |= m == 1;
    CHECK(saw_dma);   // the uDMA's own accesses carry master_id 1

    // ---- 2. software memcpy, 256 words, auto ---------------------------------------------
    for (unsigned i = 0; i < 256; ++i) cpu.wr(SRAM + 0x3000 + 4 * i, 0xC0DE0000u + i);
    structure(30, SRAM + 0x3000 + 1023, SRAM + 0x4000 + 1023,
              0x22000000u | 0x08000000u | 0x80000000u | (3u << 14) | (255u << 4) | 2u);
    cpu.wr(UDMA + reg::ENASET, 1u << 30);
    const sc_time t0 = sc_time_stamp();
    cpu.wr(UDMA + reg::SWREQ, 1u << 30);
    wait_for(sw_edges, 1, 1000);
    CHECK_EQ(sw_edges, 1u);
    std::printf("  memcpy 256 words took %.2f us\n", (sc_time_stamp() - t0).to_seconds() * 1e6);
    unsigned bad = 0;
    for (unsigned i = 0; i < 256; ++i) bad += cpu.rd(SRAM + 0x4000 + 4 * i) != 0xC0DE0000u + i;
    CHECK_EQ(bad, 0u);
    CHECK_EQ(cpu.rd(UDMA + reg::CHIS), 1u << 30);
    cpu.wr(UDMA + reg::CHIS, 1u << 30);

    // ---- 3. bus error ---------------------------------------------------------------------
    structure(30, SRAM + 0x3000 + 15, 0x60000000u + 15, 0x22000000u | 0x08000000u | 0x80000000u | (2u << 14) | (3u << 4) | 2u);
    cpu.wr(UDMA + reg::ENASET, 1u << 30);
    cpu.wr(UDMA + reg::SWREQ, 1u << 30);
    wait(5, SC_US);
    CHECK(errirq.read());
    CHECK_EQ(cpu.rd(UDMA + reg::ERRCLR), 1u);
    cpu.wr(UDMA + reg::ERRCLR, 1);
    wait(1, SC_US);
    CHECK(!errirq.read());

    // ---- 4. clock gate ------------------------------------------------------------------
    clk_en.write(false);
    wait(SC_ZERO_TIME);
    cpu.rd(UDMA + reg::STAT);
    CHECK(cpu.last == tlm::TLM_GENERIC_ERROR_RESPONSE);
    clk_en.write(true);
    wait(SC_ZERO_TIME);
    CHECK_EQ(cpu.rd(UDMA + reg::STAT), 0x001F0001u);
    sc_stop();
  }
};

int sc_main(int, char*[]) {
  auto* tb = new Tb("tb");  // heap: keeps the testbench off sc_main's stack
  sc_start(5, SC_MS);
  (void)tb;
  return mt::run_all_already_run();
}
