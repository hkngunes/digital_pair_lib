// Conformance test: unmodified TI TivaWare driverlib can.c (compiled for the host
// through tests/tivaware_shim/inc/hw_types.h) drives two modelled CAN controllers.
// Built only with -DDT_TIVAWARE_DIR=<TivaWare root>.
// NOTE: written but NOT compiled or run in the authoring environment (running
// downloaded third-party code was not allowed there). Run it once locally.
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "dt/soc/tm4c123/can/can_core.hpp"
#include "mini_test.hpp"
#include "inc/hw_memmap.h"
#include "driverlib/can.h"

using namespace dt::soc::tm4c123::can;

namespace {
dt::can::BusCore g_bus;
Core g_can0({0}), g_can1({1});
Ps g_now = 0;
std::vector<Core*> g_nodes = {&g_can0, &g_can1};

void run_for(double s) {
  const Ps t = g_now + to_ps(s);
  for (int guard = 0; guard < 100000; ++guard) {
    Ps d = g_bus.next_deadline();
    for (auto* c : g_nodes) d = std::min(d, c->next_deadline());
    if (d == kNever || d > t) break;
    g_now = std::max(g_now, d);
    g_bus.advance(g_now);
    for (auto* c : g_nodes) c->advance(g_now);
  }
  g_now = t;
}
Core* decode(uint32_t addr, uint32_t& off) {
  if (addr >= CAN0_BASE && addr < CAN0_BASE + kWindowSize) { off = addr - CAN0_BASE; return &g_can0; }
  if (addr >= CAN1_BASE && addr < CAN1_BASE + kWindowSize) { off = addr - CAN1_BASE; return &g_can1; }
  return nullptr;
}
}  // namespace

uint32_t dt_shim_read(uint32_t addr, unsigned size) {
  uint32_t off = 0;
  Core* c = decode(addr, off);
  if (!c) { std::printf("  unmapped read 0x%08X\n", addr); ++mt::failures(); return 0; }
  const uint32_t w = c->read(off & ~3u, g_now);
  return (w >> ((off & 3) * 8)) & (size == 4 ? 0xFFFFFFFFu : ((1u << (size * 8)) - 1));
}
void dt_shim_write(uint32_t addr, unsigned size, uint32_t v) {
  uint32_t off = 0;
  Core* c = decode(addr, off);
  if (!c) { std::printf("  unmapped write 0x%08X\n", addr); ++mt::failures(); return; }
  if (size != 4) { std::printf("  narrow CAN write 0x%08X\n", addr); ++mt::failures(); }
  c->write(off, v, g_now);
}
// driverlib/interrupt.h functions used by CANIntRegister (not exercised here).
void IntRegister(uint32_t, void (*)(void)) {}
void IntUnregister(uint32_t) {}
void IntEnable(uint32_t) {}
void IntDisable(uint32_t) {}

TEST(tivaware_init_bitrate_send_receive) {
  g_can0.attach(g_bus, "can0");
  g_can1.attach(g_bus, "can1");
  for (uint32_t b : {CAN0_BASE, CAN1_BASE}) {
    CANInit(b);
    CHECK_EQ(CANBitRateSet(b, 16000000, 500000), 500000u);
    CANIntEnable(b, CAN_INT_MASTER | CAN_INT_ERROR | CAN_INT_STATUS);
    CANEnable(b);
  }
  CHECK_NEAR(g_can0.bitrate(), 500e3, 1);
  tCANBitClkParms p{};
  CANBitTimingGet(CAN0_BASE, &p);
  CHECK_EQ(p.ui32QuantumPrescaler * (p.ui32SyncPropPhase1Seg + p.ui32Phase2Seg + 1), 32u);

  uint8_t rxbuf[8] = {};
  tCANMsgObject rx{};
  rx.ui32MsgID = 0x10000000; rx.ui32MsgIDMask = 0x1FFFFF00;
  rx.ui32Flags = MSG_OBJ_RX_INT_ENABLE | MSG_OBJ_USE_ID_FILTER | MSG_OBJ_EXTENDED_ID;
  rx.ui32MsgLen = 8; rx.pui8MsgData = rxbuf;
  CANMessageSet(CAN1_BASE, 2, &rx, MSG_OBJ_TYPE_RX);
  run_for(100e-6);

  uint8_t txdata[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
  tCANMsgObject tx{};
  tx.ui32MsgID = 0x10000042; tx.ui32Flags = MSG_OBJ_TX_INT_ENABLE | MSG_OBJ_EXTENDED_ID;
  tx.ui32MsgLen = 6; tx.pui8MsgData = txdata;
  CANMessageSet(CAN0_BASE, 1, &tx, MSG_OBJ_TYPE_TX);
  CHECK_EQ(CANStatusGet(CAN0_BASE, CAN_STS_TXREQUEST), 1u);
  run_for(1e-3);

  CHECK_EQ(CANStatusGet(CAN0_BASE, CAN_STS_TXREQUEST), 0u);
  CHECK_EQ(CANIntStatus(CAN0_BASE, CAN_INT_STS_CAUSE), uint32_t(CAN_INT_INTID_STATUS));
  const uint32_t st = CANStatusGet(CAN0_BASE, CAN_STS_CONTROL);
  CHECK(st & CAN_STATUS_TXOK);
  CHECK_EQ(CANIntStatus(CAN0_BASE, CAN_INT_STS_CAUSE), 1u);
  CANIntClear(CAN0_BASE, 1);
  CHECK_EQ(CANIntStatus(CAN0_BASE, CAN_INT_STS_CAUSE), 0u);

  CHECK_EQ(CANIntStatus(CAN1_BASE, CAN_INT_STS_CAUSE), uint32_t(CAN_INT_INTID_STATUS));
  CANStatusGet(CAN1_BASE, CAN_STS_CONTROL);
  CHECK_EQ(CANIntStatus(CAN1_BASE, CAN_INT_STS_CAUSE), 2u);
  CHECK_EQ(CANStatusGet(CAN1_BASE, CAN_STS_NEWDAT), 2u);
  tCANMsgObject got{};
  got.pui8MsgData = rxbuf;
  CANMessageGet(CAN1_BASE, 2, &got, true);
  CHECK_EQ(got.ui32MsgID, 0x10000042u);
  CHECK_EQ(got.ui32MsgLen, 6u);
  CHECK(got.ui32Flags & MSG_OBJ_NEW_DATA);
  CHECK(got.ui32Flags & MSG_OBJ_EXTENDED_ID);
  CHECK(!(got.ui32Flags & MSG_OBJ_DATA_LOST));
  CHECK_EQ(rxbuf[0], 0x11); CHECK_EQ(rxbuf[5], 0x66);
  CHECK_EQ(CANIntStatus(CAN1_BASE, CAN_INT_STS_CAUSE), 0u);
  CHECK_EQ(CANStatusGet(CAN1_BASE, CAN_STS_NEWDAT), 0u);
  uint32_t rxc = 9, txc = 9;
  CHECK(!CANErrCntrGet(CAN0_BASE, &rxc, &txc));
  CHECK_EQ(rxc, 0u); CHECK_EQ(txc, 0u);
}

TEST(tivaware_remote_frame_and_lone_node) {
  uint8_t ans[2] = {0xCA, 0xFE};
  tCANMsgObject auto_reply{};
  auto_reply.ui32MsgID = 0x321; auto_reply.ui32MsgIDMask = 0x7FF;
  auto_reply.ui32Flags = MSG_OBJ_USE_ID_FILTER; auto_reply.ui32MsgLen = 2; auto_reply.pui8MsgData = ans;
  CANMessageSet(CAN1_BASE, 5, &auto_reply, MSG_OBJ_TYPE_RXTX_REMOTE);
  uint8_t buf[8] = {};
  tCANMsgObject req{};
  req.ui32MsgID = 0x321; req.ui32Flags = MSG_OBJ_RX_INT_ENABLE; req.ui32MsgLen = 2; req.pui8MsgData = buf;
  CANMessageSet(CAN0_BASE, 3, &req, MSG_OBJ_TYPE_TX_REMOTE);
  run_for(2e-3);
  tCANMsgObject got{};
  got.pui8MsgData = buf;
  CANMessageGet(CAN0_BASE, 3, &got, true);
  CHECK(got.ui32Flags & MSG_OBJ_NEW_DATA);
  CHECK_EQ(got.ui32MsgID, 0x321u);
  CHECK_EQ(buf[0], 0xCA); CHECK_EQ(buf[1], 0xFE);

  CANDisable(CAN1_BASE);
  uint8_t d = 1;
  tCANMsgObject tx{};
  tx.ui32MsgID = 0x10; tx.ui32MsgLen = 1; tx.pui8MsgData = &d;
  CANMessageSet(CAN0_BASE, 1, &tx, MSG_OBJ_TYPE_TX);
  run_for(20e-3);
  uint32_t rxc = 0, txc = 0;
  CANErrCntrGet(CAN0_BASE, &rxc, &txc);
  CHECK_EQ(txc, 128u);
  const uint32_t st = CANStatusGet(CAN0_BASE, CAN_STS_CONTROL);
  CHECK(st & CAN_STATUS_EPASS);
  CHECK_EQ(st & CAN_STATUS_LEC_MSK, uint32_t(CAN_STATUS_LEC_ACK));
  CANMessageClear(CAN0_BASE, 1);
  CHECK_EQ(CANStatusGet(CAN0_BASE, CAN_STS_MSGVAL) & 1u, 0u);
}

int main() { return mt::run_all(); }
