// Core-level tests (no SystemC): CAN controllers on a plain C++ dt::can::BusCore,
// driven through registers the way TivaWare driverlib does.
#include <algorithm>
#include <vector>

#include "dt/soc/tm4c123/can/can_core.hpp"
#include "mini_test.hpp"

using namespace dt::soc::tm4c123::can;
using dt::can::BusCore;

namespace {

struct Sim {
  BusCore bus;
  std::vector<Core*> nodes;
  Ps now = 0;
  void add(Core& c, const std::string& name) { c.attach(bus, name); nodes.push_back(&c); }
  void run_until(Ps t) {
    for (int guard = 0; guard < 100000; ++guard) {
      Ps d = bus.next_deadline();
      for (auto* c : nodes) d = std::min(d, c->next_deadline());
      if (d == kNever || d > t) break;
      now = std::max(now, d);
      bus.advance(now);
      for (auto* c : nodes) c->advance(now);
    }
    now = std::max(now, t);
  }
  void run_for(double s) { run_until(now + to_ps(s)); }
};

Sim* S = nullptr;
void W(Core& c, uint32_t off, uint32_t v) { c.write(off, v, S->now); }
uint32_t R(Core& c, uint32_t off) { return c.read(off, S->now); }

// --- TivaWare-like helpers (same register sequences as driverlib can.c) ---
void can_init(Core& c) {
  W(c, CTL, CTL_INIT);
  W(c, IF1CRQ + IF_CMSK, CMSK_WRNRD | CMSK_ARB | CMSK_CONTROL);
  W(c, IF1CRQ + IF_ARB2, 0);
  W(c, IF1CRQ + IF_MCTL, 0);
  for (unsigned m = 1; m <= 32; ++m) W(c, IF1CRQ + IF_CRQ, m);
  W(c, IF1CRQ + IF_CMSK, CMSK_NEWDAT | CMSK_CLRINTPND);
  for (unsigned m = 1; m <= 32; ++m) W(c, IF1CRQ + IF_CRQ, m);
  R(c, STS);
}
// prescaler, tseg1 (tq), tseg2 (tq), sjw (tq)
void set_timing(Core& c, unsigned pre, unsigned ts1, unsigned ts2, unsigned sjw = 1) {
  const uint32_t ctl = R(c, CTL);
  W(c, CTL, ctl | CTL_INIT | CTL_CCE);
  W(c, BIT, ((ts2 - 1) << BIT_TSEG2_S) | ((ts1 - 1) << BIT_TSEG1_S) | ((sjw - 1) << BIT_SJW_S) | ((pre - 1) & 0x3F));
  W(c, BRPE, ((pre - 1) >> 6) & 0xF);
  W(c, CTL, ctl);
}
void enable(Core& c, uint32_t extra = 0) { W(c, CTL, (R(c, CTL) & ~CTL_INIT) | extra); }

enum Type { TX, RX, TX_REMOTE, RXTX_REMOTE };
void msg_set(Core& c, unsigned obj, uint32_t id, Type t, std::vector<uint8_t> data = {}, bool ext = false,
             uint32_t mask = 0, bool use_mask = false, uint32_t flags = MCTL_EOB, bool mxtd = false) {
  uint32_t cmsk = CMSK_WRNRD | CMSK_DATAA | CMSK_DATAB | CMSK_CONTROL | CMSK_ARB;
  uint32_t arb1 = 0, arb2 = 0, mctl = flags, m1 = 0, m2 = 0;
  if (t == TX) { mctl |= MCTL_TXRQST; arb2 = ARB2_DIR; }
  if (t == TX_REMOTE) mctl |= MCTL_TXRQST;
  if (t == RXTX_REMOTE) { arb2 = ARB2_DIR; mctl |= MCTL_RMTEN | MCTL_UMASK; }
  if (use_mask || mxtd) {
    if (ext) { m1 = mask & 0xFFFF; m2 = (mask >> 16) & 0x1FFF; } else { m2 = (mask << 2) & 0x1FFF; }
    if (mxtd) m2 |= MSK2_MXTD;
    mctl |= MCTL_UMASK; cmsk |= CMSK_MASK;
  }
  if (ext) { arb1 = id & 0xFFFF; arb2 |= ((id >> 16) & 0x1FFF) | ARB2_MSGVAL | ARB2_XTD; }
  else arb2 |= ((id << 2) & 0x1FFF) | ARB2_MSGVAL;
  mctl |= data.size() & 0xF;
  data.resize(8, 0);
  W(c, IF1CRQ + IF_DA1, data[0] | data[1] << 8); W(c, IF1CRQ + IF_DA2, data[2] | data[3] << 8);
  W(c, IF1CRQ + IF_DB1, data[4] | data[5] << 8); W(c, IF1CRQ + IF_DB2, data[6] | data[7] << 8);
  W(c, IF1CRQ + IF_CMSK, cmsk);
  W(c, IF1CRQ + IF_MSK1, m1); W(c, IF1CRQ + IF_MSK2, m2);
  W(c, IF1CRQ + IF_ARB1, arb1); W(c, IF1CRQ + IF_ARB2, arb2);
  W(c, IF1CRQ + IF_MCTL, mctl);
  W(c, IF1CRQ + IF_CRQ, obj);
}
struct Got { uint32_t mctl, arb1, arb2; std::vector<uint8_t> data; };
Got msg_get(Core& c, unsigned obj, bool clr = true) {
  W(c, IF2CRQ + IF_CMSK, CMSK_DATAA | CMSK_DATAB | CMSK_CONTROL | CMSK_MASK | CMSK_ARB | (clr ? uint32_t(CMSK_CLRINTPND) : 0u));
  W(c, IF2CRQ + IF_CRQ, obj);
  Got g{R(c, IF2CRQ + IF_MCTL), R(c, IF2CRQ + IF_ARB1), R(c, IF2CRQ + IF_ARB2), {}};
  for (uint32_t o : {IF_DA1, IF_DA2, IF_DB1, IF_DB2}) {
    const uint32_t v = R(c, IF2CRQ + o);
    g.data.push_back(v & 0xFF); g.data.push_back(v >> 8);
  }
  if (g.mctl & MCTL_NEWDAT) { W(c, IF2CRQ + IF_CMSK, CMSK_NEWDAT); W(c, IF2CRQ + IF_CRQ, obj); }
  return g;
}
// 16 MHz, 500 kbit/s: prescaler 2, 16 tq (13 + 2 + sync... ts1 = 13, ts2 = 2)
void setup_500k(Core& c) { can_init(c); set_timing(c, 2, 13, 2); }

}  // namespace

TEST(reset_values) {
  Sim sim; S = &sim;
  Core c;
  CHECK_EQ(c.peek(CTL), 0x1u);
  CHECK_EQ(c.peek(BIT), 0x2301u);
  CHECK_EQ(c.peek(IF1CRQ + IF_CRQ), 0x1u);
  CHECK_EQ(c.peek(IF2CRQ + IF_MSK1), 0xFFFFu);
  CHECK_EQ(c.peek(IF2CRQ + IF_MSK2), 0xFFFFu);
  CHECK_EQ(c.peek(STS), 0u);
  CHECK_EQ(c.peek(INT), 0u);
  CHECK_NEAR(c.bitrate(), 1e6, 1);  // reset BIT at 16 MHz: prescaler 2, 8 tq
  CHECK(c.has_register(IF2CRQ + IF_DB2));
  CHECK(!c.has_register(0x01C));
  CHECK(!c.has_register(0x04C));
}

TEST(bit_timing_needs_init_and_cce) {
  Sim sim; S = &sim;
  Core c;
  W(c, CTL, CTL_INIT);
  W(c, BIT, 0x1C01);
  CHECK_EQ(c.peek(BIT), 0x2301u);  // ignored without CCE
  set_timing(c, 2, 13, 2);
  CHECK_NEAR(c.bitrate(), 500e3, 1);
  CHECK_EQ(c.peek(CTL), uint32_t(CTL_INIT));  // CCE restored
  set_timing(c, 100, 13, 2);  // prescaler > 64 uses BRPE
  CHECK_EQ(c.peek(BRPE), 1u);
  CHECK_NEAR(c.bitrate(), 10e3, 0.01);
  c.set_sysclk_hz(80e6, 0);
  CHECK_NEAR(c.bitrate(), 50e3, 0.01);
}

TEST(frame_length_and_arbitration_key) {
  dt::can::CanFrame f;
  f.id = 0x555; f.dlc = 0;
  CHECK_EQ(f.bits_until_crc().size(), size_t(34));
  CHECK(f.bits_ok() >= 47u && f.bits_ok() <= 47u + 8u);
  f.dlc = 8;
  CHECK(f.bits_ok() >= 111u && f.bits_ok() <= 111u + 24u);
  dt::can::CanFrame z;  // ID 0, DLC 0: 19 dominant bits -> at least 3 stuff bits
  CHECK(z.stuff_bits() >= 3u);
  dt::can::CanFrame s, x;
  s.id = 0x100; x.ide = true; x.id = 0x100u << 18;  // same base id
  CHECK(s.arbitration_key() < x.arbitration_key());      // standard data beats extended
  s.rtr = true;
  CHECK(s.arbitration_key() < x.arbitration_key());      // IDE dominant decides
  dt::can::CanFrame d = s; d.rtr = false;
  CHECK(d.arbitration_key() < s.arbitration_key());      // data beats remote
}

TEST(tx_rx_two_nodes) {
  Sim sim; S = &sim;
  Core a({0}), b({1});
  sim.add(a, "a"); sim.add(b, "b");
  setup_500k(a); setup_500k(b);
  msg_set(b, 1, 0x123, RX, {}, false, 0, false, MCTL_EOB | MCTL_RXIE);
  enable(a, CTL_IE | CTL_SIE); enable(b, CTL_IE);
  sim.run_for(100e-6);  // bus integration
  const Ps t0 = sim.now;
  msg_set(a, 5, 0x123, TX, {1, 2, 3, 4}, false, 0, false, MCTL_EOB | MCTL_TXIE);
  CHECK_EQ(R(a, TXRQ1), 1u << 4);
  sim.run_for(1e-3);
  CHECK_EQ(a.frames_sent(), 1u);
  CHECK_EQ(b.frames_received(), 1u);
  CHECK_EQ(R(a, TXRQ1), 0u);
  CHECK(R(a, STS) & STS_TXOK);
  CHECK(b.peek(STS) & STS_RXOK);
  CHECK_EQ(b.peek(NWDA1), 1u);
  CHECK_EQ(b.peek(INT), 1u);
  CHECK(b.irq_level());
  CHECK_EQ(a.peek(INT), 5u);  // TXIE -> object 5 pending (status int cleared by the STS read above)
  Got g = msg_get(b, 1);
  CHECK((g.mctl & MCTL_NEWDAT) != 0);
  CHECK_EQ(g.mctl & MCTL_DLC_M, 4u);
  CHECK_EQ(g.data[0], 1); CHECK_EQ(g.data[3], 4);
  CHECK_EQ(b.peek(NWDA1), 0u);
  CHECK_EQ(b.peek(INT), 0u);
  CHECK(!b.irq_level());
  // Timing: frame end = SOF + exact stuffed length at 2 us/bit.
  dt::can::CanFrame f; f.id = 0x123; f.dlc = 4; f.data = {1, 2, 3, 4};
  CHECK_NEAR(sim.bus.busy_time_s(), f.bits_ok() * 2e-6, 1e-9);
  (void)t0;
}

TEST(arbitration_lower_id_wins) {
  Sim sim; S = &sim;
  Core a({0}), b({1}), c({0});
  sim.add(a, "a"); sim.add(b, "b"); sim.add(c, "c");
  for (Core* n : {&a, &b, &c}) { setup_500k(*n); enable(*n); }
  msg_set(c, 1, 0, RX, {}, false, 0, true, 0);         // two-entry FIFO accepting all standard ids
  msg_set(c, 2, 0, RX, {}, false, 0, true, MCTL_EOB);
  sim.run_for(100e-6);
  msg_set(a, 1, 0x300, TX, {0xAA});
  msg_set(b, 1, 0x100, TX, {0xBB});
  sim.run_for(1e-3);
  Got g1 = msg_get(c, 1), g2 = msg_get(c, 2);
  CHECK_EQ((g1.arb2 & ARB2_ID_M) >> 2, 0x100u);  // b won arbitration: first in the FIFO
  CHECK_EQ(g1.data[0], 0xBB);
  CHECK_EQ((g2.arb2 & ARB2_ID_M) >> 2, 0x300u);
  CHECK_EQ(g2.data[0], 0xAA);
  CHECK_EQ(a.frames_sent(), 1u);
  CHECK_EQ(b.frames_sent(), 1u);
}

TEST(fifo_chain_and_message_lost) {
  Sim sim; S = &sim;
  Core a({0}), b({1});
  sim.add(a, "a"); sim.add(b, "b");
  setup_500k(a); setup_500k(b);
  msg_set(b, 3, 0x200, RX, {}, false, 0x700, true, 0);          // FIFO entries (EOB = 0)
  msg_set(b, 4, 0x200, RX, {}, false, 0x700, true, 0);
  msg_set(b, 5, 0x200, RX, {}, false, 0x700, true, MCTL_EOB);   // last
  enable(a); enable(b);
  sim.run_for(100e-6);
  for (uint8_t k = 0; k < 4; ++k) { msg_set(a, 1, 0x200 + k, TX, {k}); sim.run_for(400e-6); }
  CHECK_EQ(b.peek(NWDA1), (1u << 2) | (1u << 3) | (1u << 4));
  Got g3 = msg_get(b, 3), g5 = msg_get(b, 5);
  CHECK_EQ(g3.data[0], 0);
  CHECK_EQ(g5.data[0], 3);                    // 4th frame overwrote the last buffer
  CHECK((g5.mctl & MCTL_MSGLST) != 0);
  CHECK_EQ((g5.arb2 & ARB2_ID_M) >> 2, 0x203u);  // received identifier stored
}

TEST(lone_node_ack_errors_to_error_passive) {
  Sim sim; S = &sim;
  Core a({0});
  sim.add(a, "a");
  setup_500k(a);
  enable(a, CTL_IE | CTL_SIE | CTL_EIE);
  sim.run_for(100e-6);
  msg_set(a, 1, 0x42, TX, {9});
  sim.run_for(20e-3);
  CHECK_EQ(a.tec(), 128u);  // stops at 128: passive ACK errors are not counted
  CHECK(a.peek(STS) & STS_EPASS);
  CHECK(a.peek(STS) & STS_EWARN);
  CHECK_EQ(a.peek(STS) & STS_LEC_M, 3u);   // ACK error
  CHECK(!(a.peek(STS) & STS_BOFF));
  CHECK_EQ(a.peek(INT), uint32_t(INT_STATUS));
  CHECK_EQ(a.peek(ERR) & 0xFF, 128u);
  CHECK(a.irq_level());
  R(a, STS);                                // read clears the status interrupt
  CHECK_EQ(a.peek(INT), 0u);
  CHECK(R(a, TXRQ1) & 1u);                  // still retrying
}

TEST(dar_single_shot) {
  Sim sim; S = &sim;
  Core a({0});
  sim.add(a, "a");
  setup_500k(a);
  enable(a, CTL_DAR);
  sim.run_for(100e-6);
  msg_set(a, 1, 0x42, TX, {9});
  sim.run_for(5e-3);
  CHECK_EQ(a.tec(), 8u);
  CHECK_EQ(R(a, TXRQ1), 0u);
}

TEST(silent_node_does_not_ack) {
  Sim sim; S = &sim;
  Core a({0}), b({1});
  sim.add(a, "a"); sim.add(b, "b");
  setup_500k(a); setup_500k(b);
  msg_set(b, 1, 0, RX, {}, false, 0, true);
  enable(a);
  enable(b, CTL_TEST);
  W(b, TST, TST_SILENT);
  sim.run_for(100e-6);
  msg_set(a, 1, 0x10, TX, {1});
  sim.run_for(300e-6);
  CHECK_EQ(a.peek(STS) & STS_LEC_M, 3u);   // nobody acked
  CHECK_EQ(b.frames_received(), 0u);       // destroyed by the transmitter's error flag
  W(b, TST, 0);                            // silent off: b acks, a's retry succeeds
  sim.run_for(1e-3);
  CHECK_EQ(a.frames_sent(), 1u);
  CHECK_EQ(b.frames_received(), 1u);
  CHECK(R(b, TST) & TST_RX);
  W(b, CTL, R(b, CTL) & ~CTL_TEST);
  CHECK_EQ(R(b, TST), 0u);
}

TEST(loopback_self_test) {
  Sim sim; S = &sim;
  Core a({0}), other({1});
  sim.add(a, "a"); sim.add(other, "other");
  setup_500k(a); setup_500k(other);
  msg_set(other, 1, 0, RX, {}, false, 0, true);
  msg_set(a, 2, 0x77, RX, {}, false, 0, false, MCTL_EOB | MCTL_RXIE);
  enable(other);
  enable(a, CTL_TEST | CTL_IE);
  W(a, TST, TST_LBACK);
  sim.run_for(100e-6);
  msg_set(a, 1, 0x77, TX, {5, 6});
  sim.run_for(1e-3);
  CHECK_EQ(a.frames_sent(), 1u);
  CHECK_EQ(a.frames_received(), 1u);
  CHECK_EQ(a.tec(), 0u);
  CHECK_EQ(a.peek(INT), 2u);
  Got g = msg_get(a, 2);
  CHECK_EQ(g.data[1], 6);
  CHECK_EQ(other.frames_received(), 0u);   // not put on the bus [C-8]
  CHECK_EQ(sim.bus.frames_ok(), 0u);
}

TEST(bitrate_mismatch_destroys_frame) {
  Sim sim; S = &sim;
  Core a({0}), b({1});
  sim.add(a, "a"); sim.add(b, "b");
  setup_500k(a); can_init(b); set_timing(b, 4, 13, 2);  // b at 250 kbit/s
  msg_set(b, 1, 0, RX, {}, false, 0, true);
  enable(a); enable(b);
  sim.run_for(100e-6);
  msg_set(a, 1, 0x10, TX, {1});
  sim.run_for(200e-6);
  CHECK_EQ(a.peek(STS) & STS_LEC_M, uint32_t(FrameError::Bit1));
  CHECK_EQ(a.tec(), 8u);
  CHECK_EQ(b.rec(), 1u);
  CHECK_EQ(b.peek(STS) & STS_LEC_M, uint32_t(FrameError::Stuff));
  CHECK_EQ(b.frames_received(), 0u);
}

TEST(bus_off_and_recovery) {
  Sim sim; S = &sim;
  Core a({0}), b({1});
  sim.add(a, "a"); sim.add(b, "b");
  setup_500k(a); setup_500k(b);
  enable(a, CTL_IE | CTL_EIE); enable(b);
  sim.run_for(100e-6);
  sim.bus.inject_error(FrameError::Bit0, 40);
  msg_set(a, 1, 0x10, TX, {1});
  sim.run_for(10e-3);
  CHECK(a.bus_off());
  CHECK(a.in_init());
  CHECK(a.peek(STS) & STS_BOFF);
  CHECK_EQ(a.peek(INT), uint32_t(INT_STATUS));
  sim.bus.inject_error(FrameError::None, 0);
  R(a, STS);
  enable(a);                                  // clear INIT: recovery starts
  sim.run_for(128 * 11 * 2e-6 * 0.5);
  CHECK(a.bus_off());
  sim.run_for(128 * 11 * 2e-6);
  CHECK(!a.bus_off());
  CHECK_EQ(a.tec(), 0u);
  sim.run_for(1e-3);
  CHECK_EQ(a.frames_sent(), 1u);              // TXRQST survived bus-off
}

TEST(remote_frame_auto_reply) {
  Sim sim; S = &sim;
  Core a({0}), b({1});
  sim.add(a, "a"); sim.add(b, "b");
  setup_500k(a); setup_500k(b);
  // b: transmit object with RMTEN answers remote frames for 0x55 (TivaWare RXTX_REMOTE)
  msg_set(b, 7, 0x55, RXTX_REMOTE, {0xDE, 0xAD}, false, 0x7FF, true);
  enable(a); enable(b);
  sim.run_for(100e-6);
  msg_set(a, 3, 0x55, TX_REMOTE, std::vector<uint8_t>(2), false, 0, false, MCTL_EOB | MCTL_RXIE);
  sim.run_for(2e-3);
  CHECK_EQ(b.frames_sent(), 1u);
  Got g = msg_get(a, 3);
  CHECK((g.mctl & MCTL_NEWDAT) != 0);
  CHECK(!(g.mctl & MCTL_TXRQST));
  CHECK_EQ(g.data[0], 0xDE); CHECK_EQ(g.data[1], 0xAD);
}

TEST(extended_ids_and_mxtd_filter) {
  Sim sim; S = &sim;
  Core a({0}), b({1});
  sim.add(a, "a"); sim.add(b, "b");
  setup_500k(a); setup_500k(b);
  msg_set(b, 1, 0x18FF0000, RX, {}, true, 0x1FFF0000, true, MCTL_EOB, true);  // ext only, low 16 bits free
  msg_set(b, 2, 0x000, RX, {}, false, 0x000, true, MCTL_EOB, true);           // std only, any id
  enable(a); enable(b);
  sim.run_for(100e-6);
  msg_set(a, 1, 0x18FF1234, TX, {1}, true);
  sim.run_for(500e-6);
  msg_set(a, 1, 0x7AB, TX, {2});
  sim.run_for(500e-6);
  msg_set(a, 1, 0x18FE0001, TX, {3}, true);   // not accepted by any object
  sim.run_for(500e-6);
  Got g1 = msg_get(b, 1), g2 = msg_get(b, 2);
  CHECK_EQ(((g1.arb2 & 0x1FFF) << 16) | g1.arb1, 0x18FF1234u);
  CHECK_EQ(g1.data[0], 1);
  CHECK_EQ((g2.arb2 & 0x1FFF) >> 2, 0x7ABu);
  CHECK_EQ(b.frames_received(), 3u);  // RXOK independent of filtering
}

TEST(if_read_shows_bits_before_clear_and_mnum0) {
  Sim sim; S = &sim;
  Core c;
  W(c, IF1CRQ + IF_CMSK, CMSK_WRNRD | CMSK_CONTROL | CMSK_ARB);
  W(c, IF1CRQ + IF_ARB2, ARB2_MSGVAL);
  W(c, IF1CRQ + IF_MCTL, MCTL_NEWDAT | MCTL_INTPND | 3);
  W(c, IF1CRQ + IF_CRQ, 0);  // 0 = object 32
  CHECK_EQ(c.peek(MSG2VAL), 0x8000u);
  CHECK_EQ(c.peek(INT), 32u);
  W(c, IF2CRQ + IF_CMSK, CMSK_CONTROL | CMSK_CLRINTPND | CMSK_NEWDAT);
  W(c, IF2CRQ + IF_CRQ, 32);
  CHECK_EQ(c.peek(IF2CRQ + IF_MCTL), uint32_t(MCTL_NEWDAT | MCTL_INTPND | 3));
  CHECK_EQ(c.object(32).mctl, 3u);
  CHECK_EQ(c.peek(INT), 0u);
  W(c, IF1CRQ + IF_CMSK, CMSK_WRNRD | CMSK_TXRQST);  // TXRQST via CMSK alone
  W(c, IF1CRQ + IF_CRQ, 32);
  CHECK_EQ(c.peek(TXRQ2), 0x8000u);
}

TEST(status_interrupt_priority) {
  Sim sim; S = &sim;
  Core a({0}), b({1});
  sim.add(a, "a"); sim.add(b, "b");
  setup_500k(a); setup_500k(b);
  msg_set(b, 4, 0x1, RX, {}, false, 0, false, MCTL_EOB | MCTL_RXIE);
  enable(a); enable(b, CTL_IE | CTL_SIE);
  sim.run_for(100e-6);
  msg_set(a, 1, 0x1, TX, {});
  sim.run_for(500e-6);
  CHECK_EQ(b.peek(INT), uint32_t(INT_STATUS));
  R(b, STS);
  CHECK_EQ(b.peek(INT), 4u);
  W(b, STS, LEC_NOEVENT);
  CHECK_EQ(b.peek(STS) & STS_LEC_M, 7u);
}

// K9: a CAN 2.0 controller flags a CAN FD frame (FDF bit) with a form error.
TEST(can_fd_frame_is_a_form_error) {
  Sim sim; S = &sim;
  Core b({1});
  sim.add(b, "b");
  setup_500k(b);
  enable(b);
  dt::can::NodeHooks h; h.name = "fd_node";
  h.frame_end = [](const CanFrame&, const FrameOutcome&, bool) {};
  const int t = sim.bus.attach(h);
  sim.run_for(100e-6);
  CanFrame f; f.fdf = true; f.brs = true; f.id = 0x5; f.dlc = 12; f.bit_time_s = 2e-6; f.data_bit_time_s = 0.5e-6;
  sim.bus.offer(t, f, sim.now);
  sim.run_for(500e-6);
  CHECK_EQ(sim.bus.frames_error(), 1u);
  CHECK_EQ(b.rec(), 1u);
  CHECK_EQ(b.peek(STS) & STS_LEC_M, uint32_t(FrameError::Form));
  CHECK_EQ(b.frames_received(), 0u);
}

int main() { return mt::run_all(); }
