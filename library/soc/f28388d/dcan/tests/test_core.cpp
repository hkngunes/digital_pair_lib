// SPDX-License-Identifier: Apache-2.0
// DCAN core tests (no SystemC): registers, IF transfers, two nodes on a bus,
// interrupts and the C2000 global flags, loopback modes, error confinement.
#include <algorithm>
#include <vector>

#include "dt/soc/f28388d/dcan/dcan_core.hpp"
#include "mini_test.hpp"

using namespace dt::soc::f28388d::dcan;
using dt::can::BusCore;
using dt::soc::f28388d::Ps;

namespace {

constexpr uint32_t kBtr500k = 19u | (3u << BTR_SJW_S) | (10u << BTR_TSEG1_S) | (7u << BTR_TSEG2_S);  // 200 MHz

struct Sim {
  BusCore bus;
  std::vector<Core*> nodes;
  Ps now = 0;
  void add(Core& c, const char* name) { c.attach(bus, name); nodes.push_back(&c); }
  void run_until(Ps t) {
    for (int guard = 0; guard < 100000; ++guard) {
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

void start(Core& c, Ps t = 0, uint32_t ctl_extra = 0) {
  W(c, CTL, CTL_INIT | CTL_CCE, t);
  W(c, BTR, kBtr500k, t);
  W(c, CTL, ctl_extra, t);  // INIT = 0
}

void setup_tx(Core& c, unsigned n, uint32_t id, std::vector<uint8_t> data, uint32_t flags = MCTL_TXIE, Ps t = 0) {
  W(c, IF1CMD + IF_MSK, 0, t);
  W(c, IF1CMD + IF_ARB, ARB_MSGVAL | ARB_DIR | (id << ARB_STD_ID_S), t);
  W(c, IF1CMD + IF_MCTL, uint32_t(data.size()) | flags | MCTL_EOB, t);
  uint8_t d[8] = {};
  std::copy(data.begin(), data.end(), d);
  for (unsigned k = 0; k < 8; ++k) c.write(IF1CMD + IF_DATA + k, d[k], 1, t);  // HWREGB style
  W(c, IF1CMD, CMD_DIR | CMD_MASK | CMD_ARB | CMD_CONTROL | CMD_DATA_A | CMD_DATA_B | n, t);
}

void setup_rx(Core& c, unsigned n, uint32_t id, uint32_t mask, uint32_t flags = MCTL_RXIE | MCTL_EOB, Ps t = 0) {
  W(c, IF2CMD + IF_MSK, mask, t);
  W(c, IF2CMD + IF_ARB, ARB_MSGVAL | (id << ARB_STD_ID_S), t);
  W(c, IF2CMD + IF_MCTL, flags | (mask ? MCTL_UMASK : 0u), t);
  W(c, IF2CMD, CMD_DIR | CMD_MASK | CMD_ARB | CMD_CONTROL | n, t);
}

void send(Core& c, unsigned n, Ps t) { W(c, IF1CMD, CMD_DIR | CMD_TXRQST | n, t); }

// Read object n into IF2 (clearing NEWDAT and INTPND as driverlib CAN_readMessage does).
std::vector<uint8_t> read_obj(Core& c, unsigned n, uint32_t* mctl = nullptr, uint32_t* arb = nullptr) {
  W(c, IF2CMD, CMD_DATA_A | CMD_DATA_B | CMD_CONTROL | CMD_ARB | CMD_TXRQST | CMD_CLRINTPND | n);
  const uint32_t m = R(c, IF2CMD + IF_MCTL);
  if (mctl) *mctl = m;
  if (arb) *arb = R(c, IF2CMD + IF_ARB);
  std::vector<uint8_t> d;
  for (unsigned k = 0; k < (m & MCTL_DLC_M) && k < 8; ++k) d.push_back(uint8_t(c.read(IF2CMD + IF_DATA + k, 1, 0)));
  return d;
}

}  // namespace

TEST(reset_values) {
  Core c;
  CHECK_EQ(R(c, CTL), 0x1401u);
  CHECK_EQ(R(c, ES), 7u);
  CHECK_EQ(R(c, BTR), 0x2301u);
  CHECK_EQ(R(c, IF1CMD), 1u);
  CHECK_EQ(R(c, IF1CMD + IF_MSK), 0xFFFFFFFFu);
  CHECK_EQ(R(c, INT), 0u);
  CHECK_EQ(c.read(CTL, 2, 0), 0x1401u);      // 16-bit access, low half
  CHECK_EQ(c.read(CTL + 2, 2, 0), 0u);       // high half
  CHECK_EQ(c.read(BTR + 1, 1, 0), 0x23u);    // byte access
}

TEST(bit_timing_needs_init_and_cce) {
  Core c;
  W(c, BTR, kBtr500k);  // INIT = 1 but CCE = 0
  CHECK_EQ(R(c, BTR), 0x2301u);
  W(c, CTL, CTL_INIT | CTL_CCE);
  W(c, BTR, kBtr500k | (2u << BTR_BRPE_S));
  CHECK_EQ(R(c, BTR), kBtr500k | (2u << BTR_BRPE_S));
  CHECK_EQ(c.prescaler(), 2u * 64u + 20u);
  W(c, BTR, kBtr500k);
  CHECK_EQ(c.tq_per_bit(), 20u);
  CHECK_NEAR(c.bitrate(), 500e3, 1e-3);
  c.set_clock_hz(100e6, 0);
  CHECK_NEAR(c.bitrate(), 250e3, 1e-3);
}

TEST(ram_init_and_software_reset) {
  Core c;
  start(c);
  setup_tx(c, 3, 0x55, {1, 2});
  CHECK(c.object(3).msgval());
  W(c, CTL, CTL_INIT);
  c.write(CTL, CTL_INIT | CTL_SWR, 2, 0);   // SWR while INIT
  CHECK_EQ(R(c, CTL), 0x1401u);
  CHECK_EQ(R(c, BTR), 0x2301u);
  CHECK(c.object(3).msgval());               // message RAM survives SWR
  c.write(RAM_INIT, RAM_INIT_START | RAM_INIT_KEY, 2, 0);
  CHECK_EQ(R(c, RAM_INIT) & 0x3Fu, RAM_INIT_DONE | 0x5u);  // what driverlib CAN_initRAM polls for
  CHECK(!c.object(3).msgval());
}

TEST(transmit_and_receive_between_two_nodes) {
  Sim s;
  Core a(Config{"cana"}), b(Config{"canb"});
  s.add(a, "cana"); s.add(b, "canb");
  start(a, 0, CTL_IE0 | CTL_SIE);
  start(b, 0, CTL_IE0);
  setup_rx(b, 1, 0x123, 0);
  setup_tx(a, 2, 0x123, {0xDE, 0xAD, 0xBE, 0xEF, 5});
  s.run_for(1e-4);  // bus integration
  send(a, 2, s.now);
  s.run_for(1e-3);
  CHECK_EQ(a.frames_sent(), 1u);
  CHECK_EQ(b.frames_received(), 1u);
  CHECK_EQ(R(a, INT) & 0xFFFFu, INT_STATUS);   // status interrupt first (SIE)
  CHECK(R(a, ES) & ES_TXOK);                   // reading ES clears it
  CHECK_EQ(R(a, INT) & 0xFFFFu, 2u);           // then the TXIE object
  CHECK_EQ(R(a, ES) & ES_LEC_M, 7u);           // LEC = no event after the read
  CHECK_EQ(R(b, INT) & 0xFFFFu, 1u);
  CHECK(b.line(0));
  CHECK_EQ(R(b, NDAT_21), 1u);
  CHECK_EQ(R(b, NDAT_X), 1u);
  uint32_t mctl = 0, arb = 0;
  auto d = read_obj(b, 1, &mctl, &arb);
  CHECK_EQ(d.size(), 5u);
  CHECK_EQ(d[0], 0xDE); CHECK_EQ(d[4], 5);
  CHECK(mctl & MCTL_NEWDAT);
  CHECK_EQ((arb >> ARB_STD_ID_S) & 0x7FF, 0x123u);
  CHECK_EQ(R(b, NDAT_21), 0u);
  CHECK_EQ(R(b, INT), 0u);
  CHECK(!b.line(0));
}

TEST(global_flags_feed_the_pie_once_per_clear) {
  Sim s;
  Core a(Config{"cana"}), b(Config{"canb"});
  s.add(a, "a"); s.add(b, "b");
  int pie0 = 0, pie1 = 0;
  b.on_pie = [&](unsigned l) { (l ? pie1 : pie0)++; };
  start(a);
  start(b, 0, CTL_IE0 | CTL_IE1);
  b.write(GLB_INT_EN, GLB_INT0 | GLB_INT1, 2, 0);
  W(b, IP_MUX21, 1u << 1);              // object 2 -> INT1
  setup_rx(b, 1, 0x100, 0);
  setup_rx(b, 2, 0x200, 0);
  setup_tx(a, 1, 0x100, {1});
  setup_tx(a, 2, 0x200, {2});
  s.run_for(1e-4);
  send(a, 1, s.now); send(a, 2, s.now);
  s.run_for(2e-3);
  CHECK_EQ(pie0, 1); CHECK_EQ(pie1, 1);
  CHECK_EQ(R(b, INT), 1u | (2u << 16));
  CHECK_EQ(R(b, GLB_INT_FLG), 3u);
  b.write(GLB_INT_CLR, GLB_INT0, 2, s.now);   // line 0 still pending -> flag and PIE again
  CHECK_EQ(pie0, 2);
  read_obj(b, 1);
  b.write(GLB_INT_CLR, GLB_INT0, 2, s.now);
  CHECK_EQ(pie0, 2);
  CHECK_EQ(R(b, GLB_INT_FLG), GLB_INT1);
}

TEST(internal_loopback_keeps_the_bus_quiet) {
  Sim s;
  Core a(Config{"cana"}), b(Config{"canb"});
  s.add(a, "a"); s.add(b, "b");
  start(b);
  W(a, CTL, CTL_INIT | CTL_CCE | CTL_TEST);
  W(a, BTR, kBtr500k);
  W(a, TEST, TEST_LBACK);
  W(a, CTL, CTL_TEST);
  setup_rx(a, 1, 0x321, 0);
  setup_tx(a, 2, 0x321, {9, 8});
  s.run_for(1e-4);
  send(a, 2, s.now);
  s.run_for(1e-3);
  CHECK_EQ(a.frames_sent(), 1u);
  CHECK_EQ(a.frames_received(), 1u);
  CHECK_EQ(s.bus.frames_ok() + s.bus.frames_error(), 0u);
  CHECK_EQ(b.frames_received(), 0u);
  CHECK_EQ(read_obj(a, 1)[1], 8);
  CHECK(R(a, TEST) & TEST_RX);
}

TEST(external_loopback_alone_on_the_bus) {
  Sim s;
  Core a;
  s.add(a, "a");
  W(a, CTL, CTL_INIT | CTL_CCE | CTL_TEST);
  W(a, BTR, kBtr500k);
  W(a, TEST, TEST_EXL);
  W(a, CTL, CTL_TEST);
  setup_rx(a, 1, 0x10, 0);
  setup_tx(a, 2, 0x10, {0x42});
  s.run_for(1e-4);
  send(a, 2, s.now);
  s.run_for(1e-3);
  CHECK_EQ(s.bus.frames_error(), 1u);   // the bus saw no ACK from another node ...
  CHECK_EQ(a.tec(), 0u);                // ... but EXL ignores it [DC-7]
  CHECK_EQ(read_obj(a, 1)[0], 0x42);
}

TEST(no_ack_error_passive_then_bus_off_and_auto_bus_on) {
  Sim s;
  Core a;
  s.add(a, "a");
  start(a, 0, CTL_ABO | CTL_EIE | CTL_IE0);
  W(a, ABOTR, 2000);  // 10 us at 200 MHz
  setup_tx(a, 1, 0x7, {1});
  s.run_for(1e-4);
  send(a, 1, s.now);
  s.run_for(5e-3);
  CHECK_EQ(a.tec(), 128u);                 // ACK errors stop counting at error passive
  CHECK(R(a, ES) & ES_EPASS);
  CHECK_EQ(R(a, ES) & ES_LEC_M, 7u);       // previous read set LEC to 7
  // A second node that flags every frame drives the transmitter to bus-off.
  s.bus.inject_error(dt::can::FrameError::Bit0, 16);  // 16 x 8 = TEC 256
  Core b;
  s.add(b, "b");
  start(b, s.now);
  bool seen_bus_off = false;
  for (int i = 0; i < 200; ++i) {
    s.run_for(1e-4);
    seen_bus_off |= a.bus_off();
  }
  CHECK(seen_bus_off);
  // ABO cleared INIT after ABOTR clocks, recovery ran 128 x 11 bits, then the
  // pending frame went out (b acknowledges).
  CHECK(!a.bus_off());
  CHECK(!a.in_init());
  CHECK_EQ(a.frames_sent(), 1u);
  CHECK_EQ(b.frames_received(), 1u);
}

TEST(remote_frame_auto_reply) {
  Sim s;
  Core a, b;
  s.add(a, "a"); s.add(b, "b");
  start(a); start(b);
  setup_tx(a, 5, 0x77, {0xAB, 0xCD}, MCTL_RMTEN);     // answers remote frames
  // b: receive object with TXRQST sends a remote frame for 0x77
  setup_rx(b, 1, 0x77, 0, MCTL_EOB | 2u);
  s.run_for(1e-4);
  W(b, IF1CMD, CMD_DIR | CMD_TXRQST | 1, s.now);
  s.run_for(3e-3);
  CHECK_EQ(a.frames_sent(), 1u);
  auto d = read_obj(b, 1);
  CHECK_EQ(d.size(), 2u);
  CHECK_EQ(d[1], 0xCD);
}

TEST(fifo_with_eob_and_message_lost) {
  Sim s;
  Core a, b;
  s.add(a, "a"); s.add(b, "b");
  start(a); start(b);
  setup_rx(b, 1, 0x50, 0, MCTL_RXIE);              // FIFO 1 -> 2
  setup_rx(b, 2, 0x50, 0, MCTL_RXIE | MCTL_EOB);
  setup_tx(a, 3, 0x50, {1});
  s.run_for(1e-4);
  for (int i = 0; i < 3; ++i) { send(a, 3, s.now); s.run_for(1e-3); }
  CHECK(b.object(1).has(MCTL_NEWDAT));
  CHECK(b.object(2).has(MCTL_MSGLST));               // third frame overwrote the last buffer
}

TEST(classic_node_flags_can_fd_frames) {
  Sim s;
  Core b;
  s.add(b, "b");
  start(b);
  dt::can::NodeHooks h; h.name = "fd_tester";
  h.frame_end = [](const dt::can::CanFrame&, const dt::can::FrameOutcome&, bool) {};
  const int t = s.bus.attach(h);
  s.run_for(1e-4);
  dt::can::CanFrame f; f.fdf = true; f.brs = true; f.id = 0x1; f.dlc = 9; f.bit_time_s = 2e-6; f.data_bit_time_s = 0.5e-6;
  s.bus.offer(t, f, s.now);
  s.run_for(1e-3);
  CHECK_EQ(s.bus.frames_error(), 1u);
  CHECK_EQ(b.rec(), 1u);
  CHECK_EQ(R(b, ES) & ES_LEC_M, uint32_t(dt::can::FrameError::Form));
}

TEST(if3_automatic_update) {
  Sim s;
  Core a, b;
  s.add(a, "a"); s.add(b, "b");
  start(a); start(b);
  W(b, IF3OBS, OBS_ARB | OBS_CTRL | OBS_DATA_A | OBS_DATA_B);
  W(b, IF3UPD, 1u << 0);
  setup_rx(b, 1, 0x88, 0);
  setup_tx(a, 1, 0x88, {1, 2, 3, 4, 5, 6});
  s.run_for(1e-4);
  send(a, 1, s.now);
  s.run_for(1e-3);
  CHECK(R(b, IF3OBS) & OBS_IF3UPD);
  CHECK_EQ(R(b, IF3OBS + IF_DATA), 0x04030201u);
  CHECK_EQ(R(b, IF3OBS + IF_DATB), 0x0605u);   // reading data B ends the update
  CHECK(!(R(b, IF3OBS) & OBS_IF3UPD));
  W(b, IF3OBS + IF_DATA, 0);                    // IF3 data is read only
  CHECK_EQ(R(b, IF3OBS + IF_DATA), 0x04030201u);
}

TEST(sixteen_bit_command_write_starts_transfer) {
  Core c;
  W(c, IF1CMD + IF_ARB, ARB_MSGVAL | (0x12u << ARB_STD_ID_S));
  c.write(IF1CMD + 2, (CMD_DIR | CMD_ARB) >> 16, 2, 0);   // high half: no transfer yet
  CHECK(!c.object(4).msgval());
  c.write(IF1CMD, 4, 2, 0);                                // message number half starts it
  CHECK(c.object(4).msgval());
  c.write(IF1CMD, 0, 2, 0);                                // number 0 is invalid: ignored
  CHECK_EQ(R(c, IF1CMD) & 0xFFu, 0u);
}

TEST(byte_peripheral_frame_adapter) {
  Core c;
  dt::soc::f28388d::BytePeripheralFrame fr("cana", c);
  dt::soc::c2000::BusCtx ctx;
  CHECK_EQ(fr.read(BTR, ctx), 0x2301u);         // word offset = byte offset
  fr.write32(CTL, CTL_INIT | CTL_CCE);
  fr.write32(BTR, kBtr500k);
  CHECK_EQ(fr.read32(BTR), kBtr500k);
  fr.write8(IF1CMD + IF_DATA + 3, 0x99);
  CHECK_EQ(fr.read(IF1CMD + IF_DATA + 2, ctx), 0x9900u);
  ctx.debug = true;
  W(c, CTL, CTL_SIE);
  CHECK_EQ(fr.read(ES, ctx), 7u);               // debug read: no side effects
}

int main() { return mt::run_all(); }
