// SPDX-License-Identifier: Apache-2.0
// MCAN core tests (no SystemC): configuration protection, message RAM layout,
// filters, Rx FIFOs and buffers, Tx buffers/FIFO/queue, Tx event FIFO, CAN FD with
// bit rate switching, loopback modes, errors, interrupts and timestamps.
#include <algorithm>
#include <vector>

#include "dt/soc/f28388d/mcan/mcan_core.hpp"
#include "mini_test.hpp"

using namespace dt::soc::f28388d::mcan;
using dt::can::BusCore;
using dt::can::CanFrame;
using dt::soc::f28388d::Ps;

namespace {

// 40 MHz MCAN clock: nominal 4 x 20 tq = 500 kbit/s, data 2 x 20 tq = 1 Mbit/s (C2000Ware MCAN examples).
constexpr uint32_t kNbtp = (8u << 25) | (3u << 16) | (9u << 8) | 8u;
constexpr uint32_t kDbtp = (1u << 16) | (9u << 8) | (8u << 4) | 8u;
// Message RAM layout used by the tests (byte addresses).
constexpr uint32_t kSidf = 0x000, kXidf = 0x040, kRxf0 = 0x100, kRxf1 = 0x400, kRxb = 0x700, kTxb = 0xB00, kTxef = 0xF00;
constexpr unsigned kElem = 72;  // 64-byte data field + 8

struct Sim {
  BusCore bus;
  std::vector<Core*> nodes;
  Ps now = 0;
  void add(Core& c, const char* n) { c.attach(bus, n); nodes.push_back(&c); }
  void run_until(Ps t) {
    for (int g = 0; g < 100000; ++g) {
      Ps d = bus.next_deadline();
      for (Core* c : nodes) d = std::min(d, c->next_deadline());
      if (d == dt::can::kNever || d > t) break;
      now = std::max(now, d);
      bus.advance(now);
      for (Core* c : nodes) c->advance(now);
    }
    now = std::max(now, t);
  }
  void run_for(double s) { run_until(now + dt::can::to_ps(s)); }
};

void W(Core& c, uint32_t off, uint32_t v, Ps t = 0) { c.write32(off, v, t); }
uint32_t R(Core& c, uint32_t off, Ps t = 0) { return c.read32(off, t); }

struct Layout {
  unsigned lss = 4, lse = 2, f0 = 4, f1 = 4, ndtb = 4, tfqs = 4, ef = 8;
  bool queue = false, f0_overwrite = false;
  uint32_t cccr_extra = CCCR_FDOE | CCCR_BRSE;
  uint32_t gfc = 0;  // accept non-matching in FIFO 0
};

void configure(Core& c, const Layout& l = Layout{}, Ps t = 0) {
  W(c, CCCR, CCCR_INIT, t);
  W(c, CCCR, CCCR_INIT | CCCR_CCE, t);
  W(c, CCCR, CCCR_INIT | CCCR_CCE | l.cccr_extra, t);
  W(c, NBTP, kNbtp, t);
  W(c, DBTP, kDbtp, t);
  W(c, GFC, l.gfc, t);
  W(c, SIDFC, kSidf | (l.lss << 16), t);
  W(c, XIDFC, kXidf | (l.lse << 16), t);
  W(c, RXF0C, kRxf0 | (l.f0 << 16) | (l.f0_overwrite ? RXFC_OM : 0u), t);
  W(c, RXF1C, kRxf1 | (l.f1 << 16), t);
  W(c, RXBC, kRxb, t);
  W(c, RXESC, 0x777, t);
  W(c, TXBC, kTxb | (l.ndtb << 16) | (l.tfqs << 24) | (l.queue ? TXBC_TFQM : 0u), t);
  W(c, TXESC, 7, t);
  W(c, TXEFC, kTxef | (l.ef << 16), t);
}

void start(Core& c, const Layout& l = Layout{}, Ps t = 0) { W(c, CCCR, l.cccr_extra, t); }

void std_filter(Core& c, unsigned i, unsigned sft, unsigned sfec, unsigned id1, unsigned id2) {
  W(c, kSidf + 4 * i, (sft << 30) | (sfec << 27) | (id1 << 16) | id2);
}
void ext_filter(Core& c, unsigned i, unsigned eft, unsigned efec, uint32_t id1, uint32_t id2) {
  W(c, kXidf + 8 * i, (efec << 29) | id1);
  W(c, kXidf + 8 * i + 4, (eft << 30) | id2);
}

void tx_element(Core& c, unsigned buf, uint32_t id, bool ext, std::vector<uint8_t> data, bool fd = false,
                bool brs = false, uint8_t mm = 0, bool efc = false) {
  const uint32_t a = kTxb + buf * kElem;
  W(c, a, ext ? (id | E0_XTD) : (id << E0_STD_ID_S));
  const uint8_t dlc = fd ? dt::can::fd_bytes_to_dlc(unsigned(data.size())) : uint8_t(data.size());
  W(c, a + 4, (uint32_t(dlc) << E1_DLC_S) | (fd ? E1_FDF : 0u) | (brs ? E1_BRS : 0u) | (efc ? E1_EFC : 0u) |
                  (uint32_t(mm) << E1_MM_S));
  for (size_t k = 0; k < data.size(); ++k) c.write(a + 8 + uint32_t(k), data[k], 1, 0);
}

void request(Core& c, unsigned buf, Ps t) { W(c, TXBAR, 1u << buf, t); }

std::vector<uint8_t> rx_data(Core& c, uint32_t elem_addr, unsigned n) {
  std::vector<uint8_t> d;
  for (unsigned k = 0; k < n; ++k) d.push_back(uint8_t(c.read(elem_addr + 8 + k, 1, 0)));
  return d;
}

}  // namespace

TEST(reset_values) {
  Core c;
  CHECK_EQ(R(c, CCCR), 1u);
  CHECK_EQ(R(c, NBTP), 0x06000A03u);
  CHECK_EQ(R(c, DBTP), 0x00000A33u);
  CHECK_EQ(R(c, PSR), 0x707u);
  CHECK_EQ(R(c, ENDN), 0x87654321u);
  CHECK_EQ(R(c, XIDAM), 0x1FFFFFFFu);
  CHECK_EQ(R(c, TOCV), 0xFFFFu);
  CHECK(R(c, SS_STAT) & SS_STAT_MEM_INIT_DONE);
  CHECK(!(R(c, SS_STAT) & SS_STAT_RESET));
}

TEST(protected_registers_need_init_and_cce) {
  Core c;
  W(c, NBTP, kNbtp);                         // INIT = 1, CCE = 0: ignored
  CHECK_EQ(R(c, NBTP), 0x06000A03u);
  W(c, CCCR, CCCR_INIT | CCCR_CCE | CCCR_FDOE);  // CCE set; FDOE needs CCE already set
  CHECK_EQ(R(c, CCCR), CCCR_INIT | CCCR_CCE);
  W(c, CCCR, CCCR_INIT | CCCR_CCE | CCCR_FDOE);
  CHECK(R(c, CCCR) & CCCR_FDOE);
  W(c, NBTP, kNbtp);
  W(c, DBTP, kDbtp);
  CHECK_NEAR(1.0 / c.nominal_bit_time_s(), 500e3, 1e-3);
  CHECK_NEAR(1.0 / c.data_bit_time_s(), 1e6, 1e-3);
  W(c, CCCR, CCCR_FDOE);                     // leave INIT: CCE clears, FDOE stays
  CHECK_EQ(R(c, CCCR), CCCR_FDOE);
  W(c, CCCR, CCCR_INIT);                     // protected bits keep their value without CCE
  CHECK_EQ(R(c, CCCR), CCCR_INIT | CCCR_FDOE);
  W(c, CCCR, CCCR_INIT | CCCR_CSR);          // clock stop request: acknowledged at once
  CHECK(R(c, CCCR) & CCCR_CSA);
}

TEST(classic_frame_to_dedicated_rx_buffer) {
  Sim s;
  Core a(Config{"mcana"}), b(Config{"peer"});
  s.add(a, "a"); s.add(b, "b");
  configure(a); configure(b);
  std_filter(b, 0, 0, 7, 0x4, 0x3);          // ID 4 exactly -> Rx buffer 3 (C2000Ware mcan_ex1 style)
  W(a, TXBTIE, 1u << 1);
  W(a, IE, IR_ALL);
  start(a); start(b);
  tx_element(a, 1, 0x4, false, {1, 2, 3, 4, 5, 6, 7, 8});
  s.run_for(1e-4);
  request(a, 1, s.now);
  CHECK_EQ(R(a, TXBRP), 2u);
  s.run_for(1e-3);
  CHECK_EQ(R(a, TXBRP), 0u);
  CHECK_EQ(R(a, TXBTO), 2u);
  CHECK(R(a, IR) & IR_TC);
  CHECK_EQ(R(b, NDAT1), 1u << 3);
  CHECK(R(b, IR) & IR_DRX);
  const uint32_t e = kRxb + 3 * kElem;
  CHECK_EQ(R(b, e), 0x4u << 18);
  CHECK_EQ((R(b, e + 4) >> 16) & 0xF, 8u);
  CHECK(!(R(b, e + 4) & E1_FDF));
  CHECK_EQ(R(b, e + 8), 0x04030201u);
  W(b, NDAT1, 1u << 3);                      // write 1 clears
  CHECK_EQ(R(b, NDAT1), 0u);
}

TEST(fd_frame_with_bit_rate_switch_into_fifo0) {
  Sim s;
  Core a, b;
  s.add(a, "a"); s.add(b, "b");
  configure(a); configure(b);
  std_filter(b, 0, 0, 1, 0x100, 0x1FF);      // range 0x100..0x1FF -> FIFO 0
  start(a); start(b);
  std::vector<uint8_t> d(64);
  for (unsigned k = 0; k < 64; ++k) d[k] = uint8_t(k * 3);
  tx_element(a, 0, 0x155, false, d, true, true);
  dt::can::FrameOutcome seen;
  s.bus.on_frame = [&](const CanFrame&, const dt::can::FrameOutcome& o) { seen = o; };
  s.run_for(1e-4);
  request(a, 0, s.now);
  s.run_for(2e-3);
  CHECK(seen.ok);
  // Same frame without BRS takes longer: data phase at 500 kbit/s instead of 1 Mbit/s.
  CanFrame f; f.fdf = true; f.brs = true; f.id = 0x155; f.dlc = 15; f.bit_time_s = 2e-6; f.data_bit_time_s = 1e-6;
  std::copy(d.begin(), d.end(), f.data.begin());
  CanFrame g = f; g.brs = false;
  const double t = dt::can::to_s(seen.end - seen.start);
  CHECK_NEAR(t, f.time_until_crc_s() + 13 * 2e-6, 1e-9);
  CHECK(t < g.time_until_crc_s());
  const uint32_t fs = R(b, RXF0S);
  CHECK_EQ(fs & RXFS_FL_M, 1u);
  CHECK(R(b, IR) & IR_RF0N);
  const uint32_t e = kRxf0 + ((fs >> RXFS_GI_S) & 0x3F) * kElem;
  CHECK(R(b, e + 4) & E1_FDF);
  CHECK(R(b, e + 4) & E1_BRS);
  CHECK_EQ((R(b, e + 4) >> 16) & 0xF, 15u);
  CHECK(rx_data(b, e, 64) == d);
  CHECK(R(b, PSR) & PSR_RFDF);               // read clears RFDF/RBRS and sets LEC to 7
  CHECK(!(R(b, PSR) & PSR_RFDF));
  CHECK_EQ(R(b, PSR) & PSR_LEC_M, 7u);
  W(b, RXF0A, (fs >> RXFS_GI_S) & 0x3F);
  CHECK_EQ(R(b, RXF0S) & RXFS_FL_M, 0u);
}

TEST(extended_filters_xidam_and_global_filter) {
  Sim s;
  Core a, b;
  s.add(a, "a"); s.add(b, "b");
  Layout l;
  l.gfc = (1u << GFC_ANFE_S) | (2u << GFC_ANFS_S) | GFC_RRFE;  // ext non-matching -> FIFO 1, std rejected
  configure(a); configure(b, l);
  ext_filter(b, 0, 2, 1, 0x18FF0000, 0x1FFF0000);   // classic: ID 0x18FFxxxx -> FIFO 0
  ext_filter(b, 1, 1, 3, 0x0000ABCD, 0x0000ABCE);   // dual: reject
  W(b, CCCR, CCCR_INIT | CCCR_CCE);
  W(b, XIDAM, 0x1FFFFFFF);
  start(a); start(b, l);
  auto send = [&](uint32_t id, bool ext) {
    tx_element(a, 0, id, ext, {0xAA});
    request(a, 0, s.now);
    s.run_for(5e-4);
  };
  s.run_for(1e-4);
  send(0x18FF1234, true);
  CHECK_EQ(R(b, RXF0S) & RXFS_FL_M, 1u);
  send(0x0000ABCE, true);                            // rejected by filter 1
  send(0x12345678, true);                            // no match -> FIFO 1, ANMF
  CHECK_EQ(R(b, RXF1S) & RXFS_FL_M, 1u);
  CHECK(R(b, kRxf1 + 4) & E1_ANMF);
  CHECK_EQ(R(b, kRxf1) & E0_ID_M, 0x12345678u);
  send(0x123, false);                                // std non-matching: rejected
  CHECK_EQ(R(b, RXF0S) & RXFS_FL_M, 1u);
  CHECK_EQ(R(b, RXF1S) & RXFS_FL_M, 1u);
  CHECK_EQ(b.frames_received(), 4u);                 // all acknowledged on the bus
}

TEST(tx_fifo_order_free_level_and_event_fifo) {
  Sim s;
  Core a, b;
  s.add(a, "a"); s.add(b, "b");
  configure(a); configure(b);
  W(a, IE, IR_ALL);
  start(a); start(b);
  s.run_for(1e-4);
  CHECK_EQ(R(a, TXFQS) & TXFQS_TFFL_M, 4u);
  CHECK_EQ((R(a, TXFQS) >> TXFQS_TFQPI_S) & 0x1F, 4u);  // FIFO follows the 4 dedicated buffers
  // Three FIFO elements; the FIFO keeps their order even though the IDs say otherwise.
  const uint32_t ids[3] = {0x300, 0x200, 0x100};
  for (unsigned k = 0; k < 3; ++k) {
    const unsigned put = (R(a, TXFQS) >> TXFQS_TFQPI_S) & 0x1F;
    tx_element(a, put, ids[k], false, {uint8_t(k)}, false, false, uint8_t(0x10 + k), true);
    request(a, put, s.now);
  }
  CHECK_EQ(R(a, TXFQS) & TXFQS_TFFL_M, 1u);
  std::vector<uint32_t> order;
  s.bus.on_frame = [&](const CanFrame& f, const dt::can::FrameOutcome& o) { if (o.ok) order.push_back(f.id); };
  s.run_for(3e-3);
  CHECK(order == std::vector<uint32_t>({0x300, 0x200, 0x100}));
  CHECK(R(a, IR) & IR_TFE);
  CHECK_EQ(R(a, TXFQS) & TXFQS_TFFL_M, 4u);
  const uint32_t efs = R(a, TXEFS);
  CHECK_EQ(efs & TXEFS_EFFL_M, 3u);
  CHECK(R(a, IR) & IR_TEFN);
  const uint32_t e1 = R(a, kTxef + 4);
  CHECK_EQ(e1 >> E1_MM_S, 0x10u);                    // message marker of the first frame
  CHECK_EQ((e1 >> E1_ET_S) & 3u, 1u);                // event type: transmitted
  CHECK_EQ(R(a, kTxef) >> E0_STD_ID_S, 0x300u);
  W(a, TXEFA, 2);                                    // acknowledge all three
  CHECK_EQ(R(a, TXEFS) & TXEFS_EFFL_M, 0u);
}

TEST(dedicated_buffers_go_by_id_and_queue_mode) {
  Sim s;
  Core a, b;
  s.add(a, "a"); s.add(b, "b");
  Layout l; l.queue = true;
  configure(a, l); configure(b);
  start(a, l); start(b);
  s.run_for(1e-4);
  tx_element(a, 0, 0x500, false, {1});
  tx_element(a, 2, 0x050, false, {2});
  tx_element(a, 5, 0x010, false, {3});               // queue buffer
  CHECK_EQ((R(a, TXFQS) >> TXFQS_TFQPI_S) & 0x1F, 4u);
  W(a, TXBAR, (1u << 0) | (1u << 2) | (1u << 5));
  std::vector<uint32_t> order;
  s.bus.on_frame = [&](const CanFrame& f, const dt::can::FrameOutcome& o) { if (o.ok) order.push_back(f.id); };
  s.run_for(3e-3);
  CHECK(order == std::vector<uint32_t>({0x010, 0x050, 0x500}));
  CHECK_EQ(R(a, TXBTO), (1u << 0) | (1u << 2) | (1u << 5));
}

TEST(cancellation_of_a_pending_buffer) {
  Sim s;
  Core a;
  s.add(a, "a");
  configure(a);
  W(a, TXBCIE, 1u << 3);
  start(a);
  tx_element(a, 3, 0x33, false, {1});
  tx_element(a, 2, 0x22, false, {1});
  s.run_for(1e-4);
  W(a, TXBAR, (1u << 3) | (1u << 2), s.now);
  s.run_for(1e-3);                                   // nobody acknowledges: both stay pending
  CHECK_EQ(R(a, TXBRP), (1u << 3) | (1u << 2));
  W(a, TXBCR, 1u << 3, s.now);                       // not in flight (0x22 wins) -> cancelled at once
  CHECK_EQ(R(a, TXBRP), 1u << 2);
  CHECK_EQ(R(a, TXBCF), 1u << 3);
  CHECK(R(a, IR) & IR_TCF);
}

TEST(internal_and_external_loopback) {
  {
    Sim s;
    Core a, b;
    s.add(a, "a"); s.add(b, "b");
    configure(a); configure(b);
    W(a, CCCR, CCCR_INIT | CCCR_CCE | CCCR_FDOE | CCCR_BRSE | CCCR_TEST | CCCR_MON);
    W(a, TEST, TEST_LBCK);
    std_filter(a, 0, 0, 7, 0x7, 0x0);
    W(a, CCCR, CCCR_FDOE | CCCR_BRSE | CCCR_TEST | CCCR_MON);
    start(b);
    tx_element(a, 0, 0x7, false, {9, 9});
    s.run_for(1e-4);
    request(a, 0, s.now);
    s.run_for(1e-3);
    CHECK(a.internal_loopback());
    CHECK_EQ(R(a, NDAT1), 1u);
    CHECK_EQ(s.bus.frames_ok() + s.bus.frames_error(), 0u);
    CHECK_EQ(b.frames_received(), 0u);
  }
  {
    Sim s;
    Core a;
    s.add(a, "a");
    configure(a);
    W(a, CCCR, CCCR_INIT | CCCR_CCE | CCCR_FDOE | CCCR_BRSE | CCCR_TEST);
    W(a, TEST, TEST_LBCK);
    W(a, CCCR, CCCR_FDOE | CCCR_BRSE | CCCR_TEST);
    tx_element(a, 0, 0x8, false, {7}, true, true);
    s.run_for(1e-4);
    request(a, 0, s.now);
    s.run_for(1e-3);
    CHECK_EQ(s.bus.frames_error(), 1u);              // on the bus, without an ACK ...
    CHECK_EQ(a.tec(), 0u);                           // ... which loopback ignores
    CHECK_EQ(R(a, RXF0S) & RXFS_FL_M, 1u);           // own frame received (non-matching -> FIFO 0)
    CHECK_EQ(R(a, TXBTO), 1u);
  }
}

TEST(fd_frame_seen_by_a_node_without_fd) {
  Sim s;
  Core a, b;
  s.add(a, "a"); s.add(b, "b");
  Layout classic; classic.cccr_extra = 0;
  configure(a); configure(b, classic);
  start(a); start(b, classic);
  tx_element(a, 0, 0x10, false, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12}, true, false);
  s.run_for(1e-4);
  request(a, 0, s.now);
  s.run_for(6e-4);
  CHECK(b.rec() >= 1);
  CHECK(R(b, IR) & IR_PEA);
  CHECK_EQ(R(b, PSR) & PSR_LEC_M, uint32_t(dt::can::FrameError::Form));
  CHECK(a.tec() >= 8);
}

TEST(error_passive_bus_off_and_recovery) {
  Sim s;
  Core a;
  s.add(a, "a");
  configure(a);
  W(a, IE, IR_ALL);
  start(a);
  tx_element(a, 0, 0x1, false, {1});
  s.run_for(1e-4);
  request(a, 0, s.now);
  s.run_for(5e-3);
  CHECK_EQ(a.tec(), 128u);
  CHECK(R(a, PSR) & PSR_EP);
  CHECK(R(a, IR) & IR_EP);
  CHECK(R(a, IR) & IR_EW);
  CHECK((R(a, ECR) >> ECR_CEL_S) > 0);               // CEL cleared by this read
  CHECK_EQ(R(a, ECR) >> ECR_CEL_S, 0u);
  // Another node flags every frame: bus-off after 16 more errors.
  Core b;
  s.add(b, "b");
  configure(b); start(b, Layout{}, s.now);
  s.bus.inject_error(dt::can::FrameError::Bit0, 16);
  s.run_for(5e-3);
  CHECK(a.bus_off());
  CHECK(R(a, CCCR) & CCCR_INIT);
  CHECK(R(a, IR) & IR_BO);
  W(a, CCCR, CCCR_FDOE | CCCR_BRSE, s.now);          // software ends INIT: 129 x 11 recessive bits
  s.run_for(4e-3);
  CHECK(!a.bus_off());
  CHECK_EQ(a.frames_sent(), 1u);                     // pending frame sent after recovery
}

TEST(interrupt_lines_and_end_of_interrupt) {
  Sim s;
  Core a, b;
  s.add(a, "a"); s.add(b, "b");
  configure(a); configure(b);
  int pie[2] = {0, 0};
  b.on_pie = [&](unsigned l) { ++pie[l]; };
  W(b, IE, IR_RF0N | IR_DRX);
  W(b, ILS, IR_DRX);                                  // DRX -> line 1
  W(b, ILE, ILE_EINT0 | ILE_EINT1);
  std_filter(b, 0, 0, 7, 0x20, 0x0);                 // 0x20 -> Rx buffer 0
  start(a); start(b);
  s.run_for(1e-4);
  tx_element(a, 0, 0x10, false, {1});
  request(a, 0, s.now);
  s.run_for(5e-4);
  CHECK(b.line(0));
  CHECK_EQ(pie[0], 1);
  tx_element(a, 0, 0x11, false, {1});
  request(a, 0, s.now);
  s.run_for(5e-4);
  CHECK_EQ(pie[0], 1);                                // still waiting for EOI
  W(b, SS_EOI, 1, s.now);                             // EOI line 0, IR still set -> one more pulse
  CHECK_EQ(pie[0], 2);
  W(b, IR, IR_RF0N, s.now);
  CHECK(!b.line(0));
  tx_element(a, 0, 0x20, false, {1});
  request(a, 0, s.now);
  s.run_for(5e-4);
  CHECK_EQ(pie[1], 1);
  CHECK(b.line(1));
}

TEST(rx_fifo_blocking_and_overwrite) {
  Sim s;
  Core a, b, c;
  s.add(a, "a"); s.add(b, "b"); s.add(c, "c");
  Layout small; small.f0 = 2;
  Layout ow = small; ow.f0_overwrite = true;
  configure(a); configure(b, small); configure(c, ow);
  W(b, IE, IR_ALL);
  start(a); start(b, small); start(c, ow);
  s.run_for(1e-4);
  for (uint8_t k = 1; k <= 3; ++k) {
    tx_element(a, 0, 0x60, false, {k});
    request(a, 0, s.now);
    s.run_for(4e-4);
  }
  CHECK(R(b, RXF0S) & RXFS_F);
  CHECK(R(b, RXF0S) & RXFS_RFL);
  CHECK(R(b, IR) & IR_RF0L);
  CHECK_EQ(c.read(kRxf0 + ((R(c, RXF0S) >> RXFS_GI_S) & 0x3F) * kElem + 8, 1, 0), 2u);  // oldest dropped
}

TEST(rx_buffer_locked_while_new_data_set) {
  Sim s;
  Core a, b;
  s.add(a, "a"); s.add(b, "b");
  configure(a); configure(b);
  std_filter(b, 0, 0, 7, 0x40, 0x1);
  start(a); start(b);
  s.run_for(1e-4);
  for (uint8_t k = 1; k <= 2; ++k) {
    tx_element(a, 0, 0x40, false, {k});
    request(a, 0, s.now);
    s.run_for(4e-4);
  }
  CHECK_EQ(b.read(kRxb + kElem + 8, 1, 0), 1u);      // second frame did not overwrite buffer 1
}

TEST(high_priority_message_status) {
  Sim s;
  Core a, b;
  s.add(a, "a"); s.add(b, "b");
  configure(a); configure(b);
  std_filter(b, 0, 3, 0, 0, 0);                       // disabled
  std_filter(b, 1, 1, 6, 0x123, 0x124);               // dual, priority + FIFO 1
  start(a); start(b);
  s.run_for(1e-4);
  tx_element(a, 0, 0x124, false, {5});
  request(a, 0, s.now);
  s.run_for(4e-4);
  CHECK(R(b, IR) & IR_HPM);
  const uint32_t h = R(b, HPMS);
  CHECK_EQ((h >> HPMS_MSI_S) & 3u, 3u);               // stored in FIFO 1
  CHECK_EQ((h >> HPMS_FIDX_S) & 0x7F, 1u);
  CHECK_EQ(R(b, RXF1S) & RXFS_FL_M, 1u);
  CHECK_EQ((R(b, kRxf1 + 4) >> E1_FIDX_S) & 0x7F, 1u);
}

TEST(timestamp_counter) {
  Sim s;
  Core a, b;
  s.add(a, "a"); s.add(b, "b");
  configure(a); configure(b);
  W(b, TSCC, 1u);                                      // TSS = 1, TCP = 0: one count per nominal bit
  W(b, IE, IR_TSW);
  start(a); start(b);
  s.run_for(1e-3);                                     // 500 bit times
  CHECK_NEAR(double(R(b, TSCV, s.now)), 500.0, 2.0);
  tx_element(a, 0, 0x1, false, {1});
  request(a, 0, s.now);
  s.run_for(4e-4);
  const uint32_t ts = R(b, kRxf0 + 4) & E1_TS_M;
  CHECK(ts >= 500 && ts < 700);
  s.run_for(0.14);                                     // 65536 bits = 131 ms: counter wraps
  CHECK(R(b, IR) & IR_TSW);
}

int main() { return mt::run_all(); }
