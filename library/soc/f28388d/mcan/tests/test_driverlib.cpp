// SPDX-License-Identifier: Apache-2.0
// TI C2000Ware f2838x driverlib mcan.c (compiled for the host, unchanged) against the
// MCAN model. MCANConfig() below is the configuration of the C2000Ware MCAN
// examples (mcan_ex1_loopback, ex4_receive, ex9_transmit ...): 40 MHz MCAN clock,
// 500 kbit/s nominal, 1 Mbit/s data, 64-byte elements. Built only with
// -DDT_C2000WARE_DIR (see CMakeLists.txt).
#include <algorithm>
#include <cstring>
#include <deque>

#include "c2kw_shim.hpp"
#include "debug.h"
#include "inc/stw_dataTypes.h"
#include "inc/stw_types.h"
#include "dt/soc/f28388d/mcan/mcan_core.hpp"
#include "mcan.h"
#include "mini_test.hpp"

namespace mc = dt::soc::f28388d::mcan;
using dtshim::world;

namespace {

#define STD_FILT_NUM 2U
#define EXT_FILT_NUM 1U
#define FIFO0_NUM 5U
#define FIFO1_NUM 10U
#define RXBUF_NUM 10U
#define TXBUF_NUM 10U
#define TXFQ_NUM 0U
#define STD_FILT_ADDR 0x0U
#define EXT_FILT_ADDR (STD_FILT_ADDR + STD_FILT_NUM * MCANSS_STD_ID_FILTER_SIZE_WORDS * 4U)
#define FIFO0_ADDR (EXT_FILT_ADDR + EXT_FILT_NUM * MCANSS_EXT_ID_FILTER_SIZE_WORDS * 4U)
#define FIFO1_ADDR (FIFO0_ADDR + MCAN_getMsgObjSize(MCAN_ELEM_SIZE_64BYTES) * 4U * FIFO0_NUM)
#define RXBUF_ADDR (FIFO1_ADDR + MCAN_getMsgObjSize(MCAN_ELEM_SIZE_64BYTES) * 4U * FIFO1_NUM)
#define TXBUF_ADDR (RXBUF_ADDR + MCAN_getMsgObjSize(MCAN_ELEM_SIZE_64BYTES) * 4U * RXBUF_NUM)
#define TXEV_ADDR (TXBUF_ADDR + MCAN_getMsgObjSize(MCAN_ELEM_SIZE_64BYTES) * 4U * (TXBUF_NUM + TXFQ_NUM))

struct Rig {
  dt::can::BusCore bus;
  mc::Core mcan;
  std::deque<unsigned> pie;
  int tester = -1;
  std::vector<dt::can::CanFrame> seen;
  explicit Rig(bool with_tester = true) {
    world() = dtshim::World{};
    world().map_bytes(MCANA_DRIVER_BASE, mc::kFrameBytes, mcan);
    mcan.attach(bus, "mcana");
    mcan.on_pie = [this](unsigned l) { pie.push_back(l); };
    bus.on_frame = [this](const dt::can::CanFrame& f, const dt::can::FrameOutcome& o) { if (o.ok) seen.push_back(f); };
    world().run_until = [this](dtshim::Ps t) { run_until(t); };
    if (!with_tester) return;
    dt::can::NodeHooks h;  // acknowledging FD-capable node (the other ECU)
    h.name = "tester";
    h.query = [](const dt::can::CanFrame&, dt::can::Ps) { dt::can::NodeReply r; r.ack = true; return r; };
    h.frame_end = [](const dt::can::CanFrame&, const dt::can::FrameOutcome&, bool) {};
    tester = bus.attach(h);
  }
  void run_until(dtshim::Ps t) {
    for (int g = 0; g < 100000; ++g) {
      const dtshim::Ps d = std::min(bus.next_deadline(), mcan.next_deadline());
      if (d == dt::can::kNever || d > t) break;
      bus.advance(d); mcan.advance(d);
    }
  }
  void delay_us(double us) { world().now += dtshim::Ps(us * 1e6); run_until(world().now); }
  void tester_send(uint32_t id, bool ext, std::vector<uint8_t> d, bool fd, bool brs) {
    dt::can::CanFrame f;
    f.id = id; f.ide = ext; f.fdf = fd; f.brs = brs;
    f.dlc = fd ? dt::can::fd_bytes_to_dlc(unsigned(d.size())) : uint8_t(d.size());
    std::copy(d.begin(), d.end(), f.data.begin());
    f.bit_time_s = 2e-6; f.data_bit_time_s = brs ? 1e-6 : 0;
    bus.offer(tester, f, world().now);
    delay_us(1500);
  }
};

void MCANConfig(bool loopback, uint32_t anf = 1U, MCAN_StdMsgIDFilterElement* sf = nullptr,
                MCAN_ExtMsgIDFilterElement* ef = nullptr) {
  MCAN_InitParams initParams;
  MCAN_ConfigParams configParams;
  MCAN_MsgRAMConfigParams ram;
  MCAN_BitTimingParams bitTimes;
  std::memset(&initParams, 0, sizeof initParams);
  std::memset(&configParams, 0, sizeof configParams);
  std::memset(&ram, 0, sizeof ram);
  std::memset(&bitTimes, 0, sizeof bitTimes);
  initParams.fdMode = 1U; initParams.brsEnable = 1U; initParams.wkupReqEnable = 1U; initParams.autoWkupEnable = 1U;
  initParams.emulationEnable = 1U; initParams.tdcEnable = 1U; initParams.wdcPreload = 0xFFU;
  initParams.tdcConfig.tdcf = 0xAU; initParams.tdcConfig.tdco = 0x6U;
  configParams.tsPrescalar = 0xFU; configParams.tsSelect = 0U; configParams.timeoutSelect = MCAN_TIMEOUT_SELECT_CONT;
  configParams.timeoutPreload = 0xFFFFU;
  configParams.filterConfig.rrfs = 1U; configParams.filterConfig.rrfe = 1U;
  configParams.filterConfig.anfe = anf; configParams.filterConfig.anfs = anf;
  ram.flssa = STD_FILT_ADDR; ram.lss = STD_FILT_NUM; ram.flesa = EXT_FILT_ADDR; ram.lse = EXT_FILT_NUM;
  ram.txStartAddr = TXBUF_ADDR; ram.txBufNum = TXBUF_NUM; ram.txFIFOSize = TXFQ_NUM; ram.txBufMode = 0U;
  ram.txBufElemSize = MCAN_ELEM_SIZE_64BYTES; ram.txEventFIFOStartAddr = TXEV_ADDR; ram.txEventFIFOSize = TXBUF_NUM;
  ram.txEventFIFOWaterMark = 3U;
  ram.rxFIFO0startAddr = FIFO0_ADDR; ram.rxFIFO0size = FIFO0_NUM; ram.rxFIFO0waterMark = 3U; ram.rxFIFO0OpMode = 0U;
  ram.rxFIFO1startAddr = FIFO1_ADDR; ram.rxFIFO1size = FIFO1_NUM; ram.rxFIFO1waterMark = 3U; ram.rxFIFO1OpMode = 0U;
  ram.rxBufStartAddr = RXBUF_ADDR; ram.rxBufElemSize = MCAN_ELEM_SIZE_64BYTES;
  ram.rxFIFO0ElemSize = MCAN_ELEM_SIZE_64BYTES; ram.rxFIFO1ElemSize = MCAN_ELEM_SIZE_64BYTES;
  bitTimes.nomRatePrescalar = 0x3U; bitTimes.nomTimeSeg1 = 0x9U; bitTimes.nomTimeSeg2 = 0x8U; bitTimes.nomSynchJumpWidth = 0x8U;
  bitTimes.dataRatePrescalar = 0x1U; bitTimes.dataTimeSeg1 = 0x9U; bitTimes.dataTimeSeg2 = 0x8U; bitTimes.dataSynchJumpWidth = 0x8U;

  MCAN_RevisionId revId;
  MCAN_getRevisionId(MCANA_DRIVER_BASE, &revId);
  int guard = 0;
  while (FALSE == MCAN_isMemInitDone(MCANA_DRIVER_BASE) && ++guard < 100) {}
  CHECK(guard < 100);
  MCAN_setOpMode(MCANA_DRIVER_BASE, MCAN_OPERATION_MODE_SW_INIT);
  CHECK_EQ(MCAN_getOpMode(MCANA_DRIVER_BASE), uint32_t(MCAN_OPERATION_MODE_SW_INIT));
  CHECK_EQ(MCAN_init(MCANA_DRIVER_BASE, &initParams), STW_SOK);
  CHECK_EQ(MCAN_config(MCANA_DRIVER_BASE, &configParams), STW_SOK);
  CHECK_EQ(MCAN_setBitTime(MCANA_DRIVER_BASE, &bitTimes), STW_SOK);
  CHECK_EQ(MCAN_msgRAMConfig(MCANA_DRIVER_BASE, &ram), STW_SOK);
  if (sf) MCAN_addStdMsgIDFilter(MCANA_DRIVER_BASE, 0U, sf);
  if (ef) MCAN_addExtMsgIDFilter(MCANA_DRIVER_BASE, 0U, ef);
  if (loopback) MCAN_lpbkModeEnable(MCANA_DRIVER_BASE, MCAN_LPBK_MODE_EXTERNAL, TRUE);
  MCAN_setOpMode(MCANA_DRIVER_BASE, MCAN_OPERATION_MODE_NORMAL);
  CHECK_EQ(MCAN_getOpMode(MCANA_DRIVER_BASE), uint32_t(MCAN_OPERATION_MODE_NORMAL));
}

MCAN_TxBufElement tx_msg(uint32_t id, bool ext, unsigned n, bool fd, bool brs, uint32_t mm = 0) {
  MCAN_TxBufElement m;
  std::memset(&m, 0, sizeof m);
  m.id = ext ? id : (id << 18U);
  m.xtd = ext; m.fdf = fd; m.brs = brs; m.efc = 1U; m.mm = mm;
  m.dlc = fd ? dt::can::fd_bytes_to_dlc(n) : n;
  for (unsigned k = 0; k < n; ++k) m.data[k] = uint16_t((k * 7 + 1) & 0xFF);
  return m;
}

}  // namespace

// mcan_ex1_loopback: external loopback, Rx buffer 0 through an SFEC = 7 filter,
// interrupt line 1 with EOI, Tx event FIFO with the message marker.
TEST(ex1_external_loopback) {
  Rig r;
  MCAN_StdMsgIDFilterElement sf;
  std::memset(&sf, 0, sizeof sf);
  sf.sfid2 = 0x0U; sf.sfid1 = 0x4U; sf.sfec = 0x7U; sf.sft = 0x0U;
  MCANConfig(true, 1U, &sf);
  CHECK(MCAN_isFDOpEnable(MCANA_DRIVER_BASE));
  CHECK_EQ(MCAN_getEndianVal(MCANA_DRIVER_BASE), 0x87654321u);
  MCAN_enableIntr(MCANA_DRIVER_BASE, MCAN_INTR_MASK_ALL, 1U);
  MCAN_selectIntrLine(MCANA_DRIVER_BASE, MCAN_INTR_MASK_ALL, MCAN_INTR_LINE_NUM_1);
  MCAN_enableIntrLine(MCANA_DRIVER_BASE, MCAN_INTR_LINE_NUM_1, 1U);
  MCAN_TxBufElement tx = tx_msg(0x4, false, 4, true, true, 0xAA);
  tx.data[0] = 0x12; tx.data[1] = 0x34; tx.data[2] = 0x56; tx.data[3] = 0x78;
  MCAN_writeMsgRam(MCANA_DRIVER_BASE, MCAN_MEM_TYPE_BUF, 1U, &tx);
  MCAN_txBufTransIntrEnable(MCANA_DRIVER_BASE, 1U, 1U);
  MCAN_txBufAddReq(MCANA_DRIVER_BASE, 1U);
  int isr = 0;
  for (int k = 0; k < 100 && isr == 0; ++k) {
    r.delay_us(10);
    while (!r.pie.empty()) {  // MCANIntr1ISR
      CHECK_EQ(r.pie.front(), 1u);
      r.pie.pop_front();
      const uint32_t st = MCAN_getIntrStatus(MCANA_DRIVER_BASE);
      MCAN_clearIntrStatus(MCANA_DRIVER_BASE, st);
      MCAN_clearInterrupt(MCANA_DRIVER_BASE, 0x2);
      ++isr;
    }
  }
  CHECK(isr > 0);
  r.delay_us(500);
  MCAN_RxBufElement rx;
  std::memset(&rx, 0, sizeof rx);
  MCAN_readMsgRam(MCANA_DRIVER_BASE, MCAN_MEM_TYPE_BUF, 0U, MCAN_RX_FIFO_NUM_1, &rx);
  MCAN_RxNewDataStatus nd;
  MCAN_getNewDataStatus(MCANA_DRIVER_BASE, &nd);
  CHECK_EQ(nd.statusLow, 1u);
  CHECK_EQ(rx.data[0], 0x12); CHECK_EQ(rx.data[3], 0x78);
  CHECK_EQ(rx.fdf, 1u); CHECK_EQ(rx.brs, 1u);
  CHECK_EQ(rx.id, 0x4u << 18);
  MCAN_TxEventFIFOStatus es;
  std::memset(&es, 0, sizeof es);
  MCAN_getTxEventFIFOStatus(MCANA_DRIVER_BASE, &es);
  CHECK_EQ(es.fillLvl, 1u);
  MCAN_TxEventFIFOElement ev;
  std::memset(&ev, 0, sizeof ev);
  MCAN_readTxEventFIFO(MCANA_DRIVER_BASE, &ev);
  CHECK_EQ(ev.mm, 0xAAu);
  CHECK_EQ(ev.et, 1u);
  CHECK_EQ(MCAN_getTxBufTransmissionStatus(MCANA_DRIVER_BASE), 1u << 1);
  CHECK_EQ(MCAN_writeTxEventFIFOAck(MCANA_DRIVER_BASE, es.getIdx), STW_SOK);
  MCAN_getTxEventFIFOStatus(MCANA_DRIVER_BASE, &es);
  CHECK_EQ(es.fillLvl, 0u);
  CHECK_EQ(dtshim::assert_failures(), 0);
}

// mcan_ex9_transmit: 64-byte FD frame with bit rate switching to another node.
TEST(ex9_transmit_fd_64_bytes) {
  Rig r;
  MCANConfig(false);
  r.delay_us(100);
  MCAN_TxBufElement tx = tx_msg(0x111, false, 64, true, true);
  MCAN_writeMsgRam(MCANA_DRIVER_BASE, MCAN_MEM_TYPE_BUF, 0U, &tx);
  MCAN_txBufAddReq(MCANA_DRIVER_BASE, 0U);
  CHECK_EQ(MCAN_getTxBufReqPend(MCANA_DRIVER_BASE), 1u);
  r.delay_us(1500);
  CHECK_EQ(MCAN_getTxBufReqPend(MCANA_DRIVER_BASE), 0u);
  CHECK_EQ(r.seen.size(), 1u);
  if (!r.seen.empty()) {
    const auto& f = r.seen[0];
    CHECK(f.fdf && f.brs);
    CHECK_EQ(f.data_bytes(), 64u);
    CHECK_EQ(f.data[63], uint8_t((63 * 7 + 1) & 0xFF));
    CHECK_NEAR(f.data_bit_time_s, 1e-6, 1e-12);
  }
}

// mcan_ex4_receive / ex8 range filter: received frames into a dedicated Rx buffer and FIFO 0.
TEST(ex4_ex8_receive_buffer_and_fifo) {
  Rig r;
  MCAN_StdMsgIDFilterElement sf;
  std::memset(&sf, 0, sizeof sf);
  sf.sfid1 = 0x10U; sf.sfid2 = 0x1FU; sf.sfec = 0x1U; sf.sft = 0x0U;   // range 0x10..0x1F -> FIFO 0
  MCANConfig(false, 2U, &sf);                                          // non-matching rejected
  MCAN_StdMsgIDFilterElement sb;
  std::memset(&sb, 0, sizeof sb);
  sb.sfid1 = 0x4U; sb.sfid2 = 0x2U; sb.sfec = 0x7U;                    // ID 4 -> Rx buffer 2
  MCAN_addStdMsgIDFilter(MCANA_DRIVER_BASE, 1U, &sb);
  r.delay_us(100);
  r.tester_send(0x4, false, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12}, true, true);
  r.tester_send(0x12, false, {0xA0}, false, false);
  r.tester_send(0x13, false, {0xB0}, true, false);
  r.tester_send(0x40, false, {0xC0}, false, false);                  // rejected
  MCAN_RxNewDataStatus nd;
  MCAN_getNewDataStatus(MCANA_DRIVER_BASE, &nd);
  CHECK_EQ(nd.statusLow, 1u << 2);
  MCAN_RxBufElement rx;
  MCAN_readMsgRam(MCANA_DRIVER_BASE, MCAN_MEM_TYPE_BUF, 2U, 0U, &rx);
  CHECK_EQ(rx.dlc, 9u);
  CHECK_EQ(rx.data[11], 12);
  MCAN_clearNewDataStatus(MCANA_DRIVER_BASE, &nd);
  MCAN_getNewDataStatus(MCANA_DRIVER_BASE, &nd);
  CHECK_EQ(nd.statusLow, 0u);
  MCAN_RxFIFOStatus fs;
  fs.num = MCAN_RX_FIFO_NUM_0;
  MCAN_getRxFIFOStatus(MCANA_DRIVER_BASE, &fs);
  CHECK_EQ(fs.fillLvl, 2u);
  std::vector<uint16_t> got;
  while (fs.fillLvl) {
    MCAN_readMsgRam(MCANA_DRIVER_BASE, MCAN_MEM_TYPE_FIFO, 0U, MCAN_RX_FIFO_NUM_0, &rx);
    got.push_back(rx.data[0]);
    CHECK_EQ(MCAN_writeRxFIFOAck(MCANA_DRIVER_BASE, MCAN_RX_FIFO_NUM_0, fs.getIdx), STW_SOK);
    MCAN_getRxFIFOStatus(MCANA_DRIVER_BASE, &fs);
  }
  CHECK(got == std::vector<uint16_t>({0xA0, 0xB0}));
}

// mcan_ex5_mask_filter_receive: extended classic (filter + mask) filter.
TEST(ex5_extended_mask_filter) {
  Rig r;
  MCAN_ExtMsgIDFilterElement ef;
  std::memset(&ef, 0, sizeof ef);
  ef.efid1 = 0x1F000000U; ef.efid2 = 0x1F000000U; ef.efec = 0x2U; ef.eft = 0x2U;   // top 5 bits -> FIFO 1
  MCANConfig(false, 2U, nullptr, &ef);
  r.delay_us(100);
  r.tester_send(0x1F123456, true, {1}, false, false);
  r.tester_send(0x0F123456, true, {2}, false, false);
  MCAN_RxFIFOStatus fs;
  fs.num = MCAN_RX_FIFO_NUM_1;
  MCAN_getRxFIFOStatus(MCANA_DRIVER_BASE, &fs);
  CHECK_EQ(fs.fillLvl, 1u);
  MCAN_RxBufElement rx;
  MCAN_readMsgRam(MCANA_DRIVER_BASE, MCAN_MEM_TYPE_FIFO, 0U, MCAN_RX_FIFO_NUM_1, &rx);
  CHECK_EQ(rx.id, 0x1F123456u);
  CHECK_EQ(rx.xtd, 1u);
  CHECK_EQ(rx.fidx, 0u);
  CHECK_EQ(rx.anmf, 0u);
}

// Alone on the bus: no acknowledgement. Error counters, protocol status and a
// cancellation that takes effect after the failed attempt in flight.
TEST(alone_error_counters_and_cancellation) {
  Rig r(false);
  MCANConfig(false);
  MCAN_TxBufElement tx = tx_msg(0x7, false, 1, false, false);
  MCAN_writeMsgRam(MCANA_DRIVER_BASE, MCAN_MEM_TYPE_BUF, 0U, &tx);
  MCAN_txBufTransIntrEnable(MCANA_DRIVER_BASE, 0U, 1U);
  MCAN_txBufAddReq(MCANA_DRIVER_BASE, 0U);
  r.delay_us(5000);
  MCAN_ErrCntStatus ec;
  MCAN_getErrCounters(MCANA_DRIVER_BASE, &ec);
  CHECK_EQ(ec.transErrLogCnt, 128u);
  // MCAN_getErrCounters reads ECR once per field; the first read already reset CEL
  // ("reset by read access to CEL"), so the driverlib value is 0 on the device too [MC-4].
  CHECK_EQ(ec.canErrLogCnt, 0u);
  MCAN_ProtocolStatus ps;
  MCAN_getProtocolStatus(MCANA_DRIVER_BASE, &ps);
  CHECK_EQ(ps.lastErrCode, 3u);   // ACK error
  CHECK_EQ(ps.errPassive, 1u);
  CHECK_EQ(ps.busOffStatus, 0u);
  CHECK_EQ(MCAN_getTxBufReqPend(MCANA_DRIVER_BASE), 1u);
  CHECK_EQ(MCAN_txBufCancellationReq(MCANA_DRIVER_BASE, 0U), STW_SOK);
  r.delay_us(500);
  CHECK_EQ(MCAN_getTxBufReqPend(MCANA_DRIVER_BASE), 0u);
  CHECK_EQ(MCAN_txBufCancellationStatus(MCANA_DRIVER_BASE), 1u);
  CHECK_EQ(MCAN_getTxBufTransmissionStatus(MCANA_DRIVER_BASE), 0u);
}

int main() {
  const int rc = mt::run_all();
  std::printf("driverlib ASSERT failures: %d\n", dtshim::assert_failures());
  return rc || dtshim::assert_failures();
}
