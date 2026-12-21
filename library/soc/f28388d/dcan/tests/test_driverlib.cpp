// SPDX-License-Identifier: Apache-2.0
// TI C2000Ware f2838x driverlib can.c (compiled for the host, unchanged) against the
// DCAN model. The scenarios follow the C2000Ware CAN examples (can_ex1, ex2, ex5,
// ex7, ex8). Built only with -DDT_C2000WARE_DIR (see CMakeLists.txt).
#include <algorithm>
#include <deque>

#include "c2kw_shim.hpp"
#include "can.h"
#include "dt/soc/f28388d/dcan/dcan_core.hpp"
#include "mini_test.hpp"

namespace dc = dt::soc::f28388d::dcan;
using dtshim::world;

namespace {

constexpr uint32_t kSysclk = 200000000u;  // DEVICE_SYSCLK_FREQ (25 MHz XTAL, controlCARD)

struct Rig {
  dt::can::BusCore bus;
  dc::Core cana{dc::Config{"cana"}}, canb{dc::Config{"canb"}};
  std::deque<std::pair<int, unsigned>> pie;   // (0 = CANA, 1 = CANB, line)
  int tester = -1;
  std::vector<dt::can::CanFrame> seen;
  Rig() {
    world() = dtshim::World{};
    world().map_bytes(CANA_BASE, dc::kFrameBytes, cana);
    world().map_bytes(CANB_BASE, dc::kFrameBytes, canb);
    cana.attach(bus, "cana");
    canb.attach(bus, "canb");
    cana.on_pie = [this](unsigned l) { pie.push_back({0, l}); };
    canb.on_pie = [this](unsigned l) { pie.push_back({1, l}); };
    bus.on_frame = [this](const dt::can::CanFrame& f, const dt::can::FrameOutcome& o) { if (o.ok) seen.push_back(f); };
    world().run_until = [this](dtshim::Ps t) { run_until(t); };
  }
  void run_until(dtshim::Ps t) {
    for (int g = 0; g < 100000; ++g) {
      const dtshim::Ps d = std::min({bus.next_deadline(), cana.next_deadline(), canb.next_deadline()});
      if (d == dt::can::kNever || d > t) break;
      bus.advance(d); cana.advance(d); canb.advance(d);
    }
  }
  // DEVICE_DELAY_US: let time pass without CPU accesses.
  void delay_us(double us) {
    world().now += dtshim::Ps(us * 1e6);
    run_until(world().now);
  }
  // Acknowledging node on the bus (the "other ECU").
  int add_tester() {
    dt::can::NodeHooks h;
    h.name = "tester";
    h.query = [](const dt::can::CanFrame&, dt::can::Ps) { dt::can::NodeReply r; r.ack = true; return r; };
    h.frame_end = [](const dt::can::CanFrame&, const dt::can::FrameOutcome&, bool) {};
    tester = bus.attach(h);
    return tester;
  }
  void tester_send(uint32_t id, bool ext, std::vector<uint8_t> d, double bitrate = 500e3) {
    dt::can::CanFrame f;
    f.id = id; f.ide = ext; f.dlc = uint8_t(d.size());
    std::copy(d.begin(), d.end(), f.data.begin());
    f.bit_time_s = 1.0 / bitrate;
    bus.offer(tester, f, world().now);
    delay_us(400);
  }
};

}  // namespace

// can_ex1_loopback: external loopback, polling.
TEST(ex1_external_loopback_polling) {
  Rig r;
  CAN_initModule(CANA_BASE);
  CAN_setBitRate(CANA_BASE, kSysclk, 500000, 16);
  CAN_enableTestMode(CANA_BASE, CAN_TEST_EXL);
  CAN_setupMessageObject(CANA_BASE, 1, 0x95555555, CAN_MSG_FRAME_EXT, CAN_MSG_OBJ_TYPE_TX, 0, CAN_MSG_OBJ_NO_FLAGS, 2);
  CAN_setupMessageObject(CANA_BASE, 2, 0x95555555, CAN_MSG_FRAME_EXT, CAN_MSG_OBJ_TYPE_RX, 0, CAN_MSG_OBJ_NO_FLAGS, 2);
  CAN_startModule(CANA_BASE);
  CHECK_NEAR(r.cana.bitrate(), 500e3, 1.0);
  uint16_t tx[2] = {0x01, 0x02}, rx[2] = {0, 0};
  int ok = 0;
  for (int i = 0; i < 5; ++i) {
    CAN_sendMessage(CANA_BASE, 1, 2, tx);
    r.delay_us(500);
    if (CAN_readMessage(CANA_BASE, 2, rx) && rx[0] == tx[0] && rx[1] == tx[1]) ++ok;
    tx[0]++; tx[1]++;
  }
  CHECK_EQ(ok, 5);
  CHECK_EQ(r.cana.frames_sent(), 5u);
  CHECK_EQ(r.seen.size(), 0u);   // no other node ACKs; EXL ignores the ACK error, frames show as errors
  CHECK_EQ(dtshim::assert_failures(), 0);
}

// can_ex2_loopback_interrupts: interrupt driven, CANINT0 through the global flag.
TEST(ex2_loopback_interrupts) {
  Rig r;
  CAN_initModule(CANA_BASE);
  CAN_setBitRate(CANA_BASE, kSysclk, 500000, 20);
  CAN_enableInterrupt(CANA_BASE, CAN_INT_IE0 | CAN_INT_ERROR | CAN_INT_STATUS);
  CAN_enableGlobalInterrupt(CANA_BASE, CAN_GLOBAL_INT_CANINT0);
  CAN_enableTestMode(CANA_BASE, CAN_TEST_EXL);
  CAN_setupMessageObject(CANA_BASE, 1, 0x1, CAN_MSG_FRAME_STD, CAN_MSG_OBJ_TYPE_TX, 0, CAN_MSG_OBJ_TX_INT_ENABLE, 4);
  CAN_setupMessageObject(CANA_BASE, 2, 0x1, CAN_MSG_FRAME_STD, CAN_MSG_OBJ_TYPE_RX, 0, CAN_MSG_OBJ_RX_INT_ENABLE, 4);
  CAN_startModule(CANA_BASE);
  uint16_t tx[4] = {0x12, 0x34, 0x56, 0x78}, rx[4] = {};
  int txc = 0, rxc = 0, err = 0;
  auto isr = [&]() {  // canISR of the example
    uint32_t status = CAN_getInterruptCause(CANA_BASE);
    if (status == CAN_INT_INT0ID_STATUS) {
      status = CAN_getStatus(CANA_BASE);
      if (((status & ~(CAN_STATUS_TXOK | CAN_STATUS_RXOK)) != 7) && ((status & ~(CAN_STATUS_TXOK | CAN_STATUS_RXOK)) != 0))
        ++err;
    } else if (status == 1) {
      CAN_clearInterruptStatus(CANA_BASE, 1); ++txc;
    } else if (status == 2) {
      CAN_readMessage(CANA_BASE, 2, rx); CAN_clearInterruptStatus(CANA_BASE, 2); ++rxc;
    }
    CAN_clearGlobalInterruptStatus(CANA_BASE, CAN_GLOBAL_INT_CANINT0);
  };
  for (int i = 0; i < 4; ++i) {
    CHECK_EQ(txc, rxc);
    CAN_sendMessage(CANA_BASE, 1, 4, tx);
    for (int k = 0; k < 100; ++k) {
      r.delay_us(10);
      while (!r.pie.empty()) { r.pie.pop_front(); isr(); }
    }
    for (auto& b : tx) b++;
  }
  CHECK_EQ(txc, 4); CHECK_EQ(rxc, 4); CHECK_EQ(err, 0);
  CHECK_EQ(rx[0], 0x15); CHECK_EQ(rx[3], 0x7B);
}

// can_ex5_transmit_receive: CANA transmits, CANB receives (extended ID), two nodes.
TEST(ex5_two_controllers) {
  Rig r;
  for (uint32_t b : {CANA_BASE, CANB_BASE}) {
    CAN_initModule(b);
    CAN_setBitRate(b, kSysclk, 500000, 20);
  }
  CAN_setupMessageObject(CANA_BASE, 1, 0x15555555, CAN_MSG_FRAME_EXT, CAN_MSG_OBJ_TYPE_TX, 0, CAN_MSG_OBJ_TX_INT_ENABLE, 4);
  CAN_setupMessageObject(CANB_BASE, 1, 0x15555555, CAN_MSG_FRAME_EXT, CAN_MSG_OBJ_TYPE_RX, 0, CAN_MSG_OBJ_RX_INT_ENABLE, 4);
  CAN_startModule(CANA_BASE);
  CAN_startModule(CANB_BASE);
  r.delay_us(100);
  uint16_t tx[4] = {0xA1, 0xB2, 0xC3, 0xD4}, rx[4] = {};
  CAN_sendMessage(CANA_BASE, 1, 4, tx);
  r.delay_us(500);
  CAN_MsgFrameType type = CAN_MSG_FRAME_STD;
  uint32_t id = 0;
  CHECK(CAN_readMessageWithID(CANB_BASE, 1, &type, &id, rx));
  CHECK_EQ(id, 0x15555555u);
  CHECK(type == CAN_MSG_FRAME_EXT);
  CHECK_EQ(rx[3], 0xD4);
  CHECK_EQ(CAN_getStatus(CANA_BASE) & CAN_STATUS_TXOK, CAN_STATUS_TXOK);
  CHECK_EQ(CAN_getStatus(CANB_BASE) & CAN_STATUS_RXOK, CAN_STATUS_RXOK);
  CHECK_EQ(r.seen.size(), 1u);
  CHECK_EQ(CAN_getNewDataFlags(CANB_BASE), 0u);
  CHECK_EQ(CAN_getValidMessageObjects(CANB_BASE), 1u);
}

// can_ex8_mask: one receive object, ID mask 0x1F9FFFFA / filter.
TEST(ex8_mask_filter) {
  Rig r;
  r.add_tester();
  CAN_initModule(CANA_BASE);
  CAN_setBitRate(CANA_BASE, kSysclk, 500000, 16);
  // Only bits set in the mask are compared (mask 0x1F9FFFFA, filter ID 0x1F9FFFFA).
  CAN_setupMessageObject(CANA_BASE, 1, 0x1F9FFFFA, CAN_MSG_FRAME_EXT, CAN_MSG_OBJ_TYPE_RX, 0x1F9FFFFA,
                         CAN_MSG_OBJ_USE_ID_FILTER, 8);
  CAN_startModule(CANA_BASE);
  r.delay_us(100);
  uint16_t rx[8] = {};
  r.tester_send(0x1F9FFFFF, true, {1});   // differs only in unmasked bits 0 and 2 -> accepted
  CHECK(CAN_readMessage(CANA_BASE, 1, rx));
  CHECK_EQ(rx[0], 1);
  r.tester_send(0x1F9FFFF8, true, {2});   // bit 1 differs (masked) -> rejected
  CHECK(!CAN_readMessage(CANA_BASE, 1, rx));
  r.tester_send(0x0F9FFFFA, true, {3});   // bit 28 differs -> rejected
  CHECK(!CAN_readMessage(CANA_BASE, 1, rx));
}

// can_ex7: remote frame request answered automatically by a TX_REMOTE / RXTX_REMOTE object.
TEST(ex7_remote_frame) {
  Rig r;
  for (uint32_t b : {CANA_BASE, CANB_BASE}) {
    CAN_initModule(b);
    CAN_setBitRate(b, kSysclk, 500000, 20);
  }
  // CANB answers remote frames for 0x111 with its data.
  CAN_setupMessageObject(CANB_BASE, 3, 0x111, CAN_MSG_FRAME_STD, CAN_MSG_OBJ_TYPE_RXTX_REMOTE, 0,
                         CAN_MSG_OBJ_NO_FLAGS, 2);
  CAN_startModule(CANA_BASE);
  CAN_startModule(CANB_BASE);
  r.delay_us(100);
  uint16_t answer[2] = {0x5A, 0xA5};
  CAN_sendMessage(CANB_BASE, 3, 2, answer);   // loads the data (and sends it once)
  r.delay_us(1000);
  // CANA asks with a remote frame from a TX_REMOTE object (DLC 0) and receives the answer.
  CAN_setupMessageObject(CANA_BASE, 3, 0x111, CAN_MSG_FRAME_STD, CAN_MSG_OBJ_TYPE_TX_REMOTE, 0,
                         CAN_MSG_OBJ_NO_FLAGS, 0);
  const size_t before = r.seen.size();
  CAN_sendRemoteRequestMessage(CANA_BASE, 3);
  r.delay_us(1000);
  CHECK_EQ(r.seen.size(), before + 2);       // remote frame + automatic answer
  CHECK(r.seen[before].rtr);
  uint16_t rx[2] = {};
  CHECK(CAN_readMessage(CANA_BASE, 3, rx));
  CHECK_EQ(rx[0], 0x5A); CHECK_EQ(rx[1], 0xA5);
}

// No acknowledgement: error counters and status as CAN_getErrorCount/CAN_getStatus report them.
TEST(error_counters_without_ack) {
  Rig r;
  CAN_initModule(CANA_BASE);
  CAN_setBitRate(CANA_BASE, kSysclk, 500000, 20);
  CAN_setupMessageObject(CANA_BASE, 1, 0x10, CAN_MSG_FRAME_STD, CAN_MSG_OBJ_TYPE_TX, 0, CAN_MSG_OBJ_NO_FLAGS, 1);
  CAN_startModule(CANA_BASE);
  uint16_t d[1] = {7};
  CAN_sendMessage(CANA_BASE, 1, 1, d);
  r.delay_us(5000);
  uint32_t rxc = 0, txc = 0;
  CAN_getErrorCount(CANA_BASE, &rxc, &txc);
  CHECK_EQ(txc, 128u);
  CHECK_EQ(rxc, 0u);
  const uint16_t st = CAN_getStatus(CANA_BASE);
  CHECK(st & CAN_STATUS_EPASS);
  CHECK_EQ(st & CAN_STATUS_LEC_MSK, CAN_STATUS_LEC_ACK);
  CHECK_EQ(CAN_getTxRequests(CANA_BASE), 1u);   // still pending: no one acknowledges
  CAN_disableAllMessageObjects(CANA_BASE);
  CHECK_EQ(CAN_getValidMessageObjects(CANA_BASE), 0u);
}

TEST(interrupt_mux_and_line1) {
  Rig r;
  for (uint32_t b : {CANA_BASE, CANB_BASE}) {
    CAN_initModule(b);
    CAN_setBitRate(b, kSysclk, 1000000, 20);
  }
  CAN_enableInterrupt(CANB_BASE, CAN_INT_IE1);
  CAN_enableGlobalInterrupt(CANB_BASE, CAN_GLOBAL_INT_CANINT1);
  CAN_setInterruptMux(CANB_BASE, 1u << 4);   // object 5 -> CANINT1
  CHECK_EQ(CAN_getInterruptMux(CANB_BASE), 1u << 4);
  CAN_setupMessageObject(CANA_BASE, 1, 0x55, CAN_MSG_FRAME_STD, CAN_MSG_OBJ_TYPE_TX, 0, CAN_MSG_OBJ_NO_FLAGS, 1);
  CAN_setupMessageObject(CANB_BASE, 5, 0x55, CAN_MSG_FRAME_STD, CAN_MSG_OBJ_TYPE_RX, 0, CAN_MSG_OBJ_RX_INT_ENABLE, 1);
  CAN_startModule(CANA_BASE);
  CAN_startModule(CANB_BASE);
  r.delay_us(50);
  uint16_t d[1] = {9};
  CAN_sendMessage(CANA_BASE, 1, 1, d);
  r.delay_us(300);
  CHECK_EQ(r.pie.size(), 1u);
  CHECK(!r.pie.empty() && r.pie.front().first == 1 && r.pie.front().second == 1);
  CHECK_EQ(CAN_getInterruptMessageSource(CANB_BASE), 1u << 4);
  CHECK(CAN_getGlobalInterruptStatus(CANB_BASE, CAN_GLOBAL_INT_CANINT1));
  CHECK_EQ(CAN_getInterruptCause(CANB_BASE), 5u << 16);
}

TEST(clock_source_register) {
  Rig r;
  CAN_selectClockSource(CANB_BASE, CAN_CLOCK_SOURCE_XTAL);
  CHECK_EQ(HWREGH(CLKCFG_BASE + SYSCTL_O_CLKSRCCTL2) & SYSCTL_CLKSRCCTL2_CANBBCLKSEL_M, 1u << 4);
}

int main() {
  const int rc = mt::run_all();
  std::printf("driverlib ASSERT failures: %d\n", dtshim::assert_failures());
  return rc || dtshim::assert_failures();
}
