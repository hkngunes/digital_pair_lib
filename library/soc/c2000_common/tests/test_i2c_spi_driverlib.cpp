// SPDX-License-Identifier: Apache-2.0
// TI C2000Ware f2838x driverlib (i2c.h/.c, spi.h/.c, compiled for the host, unchanged) against
// the I2C and SPI models (plan step M8). The steps follow the C2000Ware examples i2c_ex1_loopback
// (digital loopback, FIFOs), the TMP100 / EEPROM register access of i2c_ex4 (pointer write without
// STOP, repeated START, read with STOP; NACK), spi_ex1_loopback (non-FIFO), spi_ex2_loopback_fifo
// and SPI_pollingFIFOTransaction / SPI_pollingNonFIFOTransaction towards an external target.
// Built only with -DDT_C2000WARE_DIR (see CMakeLists.txt); the host shim of
// soc/f28388d/common/tests sends HWREG/HWREGH to the models.
#include <algorithm>
#include <cstdio>
#include <vector>

#include "c2kw_shim.hpp"
#include "dt/soc/c2000/i2c.hpp"
#include "dt/soc/c2000/spi.hpp"
#include "i2c.h"
#include "spi.h"

using dtshim::world;
namespace c2 = dt::soc::c2000;

static int g_fail = 0, g_pass = 0;
#define CHECK(c)                                                              \
  do {                                                                        \
    if (c) ++g_pass;                                                          \
    else { ++g_fail; std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } \
  } while (0)

namespace {
constexpr uint64_t US = 1000000;

// Register-pointer target (TMP100 layout) at 0x48
struct Target {
  bool sel = false, first = true;
  uint8_t ptr = 0;
  unsigned idx = 0;
  uint8_t regs[4][2] = {{0x1F, 0x40}, {0x60, 0x00}, {0x4B, 0x00}, {0x50, 0x00}};
  unsigned starts = 0, stops = 0;
  void on(c2::I2cXfer& x) {
    switch (x.op) {
      case c2::I2cXfer::Op::Start: ++starts; sel = x.addr == 0x48; x.ack = sel; first = true; idx = 0; break;
      case c2::I2cXfer::Op::Write:
        x.ack = sel;
        if (!sel) break;
        if (first) { ptr = x.data & 3; first = false; } else if (idx < 2) regs[ptr][idx++] = x.data;
        break;
      case c2::I2cXfer::Op::Read: x.data = sel ? regs[ptr][std::min(idx++, 1u)] : 0xFF; break;
      case c2::I2cXfer::Op::Stop: ++stops; sel = false; break;
    }
  }
};

struct Rig {
  c2::I2c i2c{'A', true};
  c2::Spi spi{'A'};
  Target tgt;
  std::vector<c2::SpiXfer> frames;
  uint64_t t = 0;
  int i2c_int1 = 0, i2c_int2 = 0, spi_rx = 0, spi_tx = 0;
  Rig() {
    world() = dtshim::World{};
    world().access_ps = 5000;   // one SYSCLK (200 MHz) per register access
    world().map_words(I2CA_BASE, 0x40, i2c);
    world().map_words(SPIA_BASE, 0x10, spi);
    i2c.set_sysclk_hz(200e6);
    spi.set_lspclk_hz(50e6);
    i2c.on_bus = [this](c2::I2cXfer& x) { tgt.on(x); };
    i2c.on_int1 = [this] { ++i2c_int1; };
    i2c.on_int2 = [this] { ++i2c_int2; };
    spi.on_frame = [this](c2::SpiXfer& x) {
      x.miso = uint16_t(x.mosi ^ 0x5A5A) & uint16_t(x.bits >= 16 ? 0xFFFF : (1u << x.bits) - 1);
      frames.push_back(x);
    };
    spi.on_rx_irq = [this] { ++spi_rx; };
    spi.on_tx_irq = [this] { ++spi_tx; };
    world().run_until = [this](dtshim::Ps to) { run_until(to); };
  }
  void run_until(uint64_t to) {
    while (t < to) {
      const uint64_t dt = std::min({to - t, std::max<uint64_t>(1, i2c.ps_to_event()), std::max<uint64_t>(1, spi.ps_to_event())});
      t += dt;
      i2c.advance(dt);
      spi.advance(dt);
    }
  }
};

// i2c_ex1_loopback: I2CA talks to itself through the FIFOs (polled here instead of the ISR)
void test_i2c_loopback() {
  std::printf("driverlib I2C: i2c_ex1_loopback (DLB, FIFOs)\n");
  Rig r;
  I2C_disableModule(I2CA_BASE);
  I2C_initController(I2CA_BASE, 200000000, 400000, I2C_DUTYCYCLE_50);
  CHECK(HWREGH(I2CA_BASE + I2C_O_PSC) == 19);
  CHECK(HWREGH(I2CA_BASE + I2C_O_CLKH) == 7 && HWREGH(I2CA_BASE + I2C_O_CLKL) == 8);    // 25 - 2 x 5 = 15: 7 + 8
  CHECK(r.i2c.scl_hz() == 400000.0);
  I2C_setBitCount(I2CA_BASE, I2C_BITCOUNT_8);
  I2C_setTargetAddress(I2CA_BASE, 0x3C);
  I2C_setOwnAddress(I2CA_BASE, 0x3C);
  I2C_setEmulationMode(I2CA_BASE, I2C_EMULATION_FREE_RUN);
  I2C_enableLoopback(I2CA_BASE);
  I2C_enableFIFO(I2CA_BASE);
  I2C_clearInterruptStatus(I2CA_BASE, I2C_INT_RXFF | I2C_INT_TXFF);
  I2C_setFIFOInterruptLevel(I2CA_BASE, I2C_FIFO_TX2, I2C_FIFO_RX2);
  I2C_enableInterrupt(I2CA_BASE, I2C_INT_RXFF | I2C_INT_TXFF);
  I2C_enableModule(I2CA_BASE);
  uint16_t ok = 0;
  for (uint16_t k = 0; k < 4; ++k) {
    const uint16_t a = uint16_t(0x10 + k), b = uint16_t(0xF0 - k);
    I2C_setConfig(I2CA_BASE, I2C_CONTROLLER_SEND_MODE);   // MST clears after each STOP
    I2C_putData(I2CA_BASE, a);
    I2C_putData(I2CA_BASE, b);
    I2C_setDataCount(I2CA_BASE, 2);
    I2C_sendStartCondition(I2CA_BASE);
    I2C_sendStopCondition(I2CA_BASE);
    unsigned spin = 0;
    while (I2C_getRxFIFOStatus(I2CA_BASE) != I2C_FIFO_RX2 && ++spin < 100000) {}
    if (I2C_getData(I2CA_BASE) == a && I2C_getData(I2CA_BASE) == b) ++ok;
    I2C_clearInterruptStatus(I2CA_BASE, I2C_INT_RXFF | I2C_INT_TXFF);   // as the example's ISRs
    spin = 0;
    while (I2C_getStopConditionStatus(I2CA_BASE) && ++spin < 100000) {}
    while (I2C_isBusBusy(I2CA_BASE) && ++spin < 100000) {}
  }
  CHECK(ok == 4);
  CHECK(r.tgt.starts == 0);                 // nothing on the external bus
  CHECK(r.i2c_int2 >= 4);                   // the FIFO line pulses again after each flag clear
}

// TMP100 temperature read, the driverlib way, then a NACK from an absent target
void test_i2c_register_read() {
  std::printf("driverlib I2C: pointer write, repeated START, 2-byte read, NACK\n");
  Rig r;
  I2C_disableModule(I2CA_BASE);
  I2C_initController(I2CA_BASE, 200000000, 100000, I2C_DUTYCYCLE_50);
  CHECK(r.i2c.scl_hz() == 100000.0);
  I2C_setConfig(I2CA_BASE, I2C_CONTROLLER_SEND_MODE);
  I2C_setTargetAddress(I2CA_BASE, 0x48);
  I2C_setBitCount(I2CA_BASE, I2C_BITCOUNT_8);
  I2C_setEmulationMode(I2CA_BASE, I2C_EMULATION_FREE_RUN);
  I2C_enableInterrupt(I2CA_BASE, I2C_INT_STOP_CONDITION | I2C_INT_REG_ACCESS_RDY);
  I2C_enableModule(I2CA_BASE);
  // pointer 0, no STOP
  I2C_setDataCount(I2CA_BASE, 1);
  I2C_putData(I2CA_BASE, 0x00);
  I2C_sendStartCondition(I2CA_BASE);
  const uint64_t t0 = r.t;
  unsigned spin = 0;
  while (!(I2C_getStatus(I2CA_BASE) & I2C_STS_REG_ACCESS_RDY) && ++spin < 1000000) {}
  CHECK(r.t - t0 >= 190 * US && r.t - t0 < 191 * US);     // START + address 100 us, byte 90 us
  CHECK(I2C_isBusBusy(I2CA_BASE));
  CHECK(I2C_getInterruptSource(I2CA_BASE) == I2C_INTSRC_REG_ACCESS_RDY);
  // repeated START, 2 bytes, STOP
  I2C_setConfig(I2CA_BASE, I2C_CONTROLLER_RECEIVE_MODE);
  I2C_setDataCount(I2CA_BASE, 2);
  I2C_sendStartCondition(I2CA_BASE);
  I2C_sendStopCondition(I2CA_BASE);
  uint16_t d[2] = {0, 0};
  for (auto& v : d) {
    spin = 0;
    while (!(I2C_getStatus(I2CA_BASE) & I2C_STS_RX_DATA_RDY) && ++spin < 1000000) {}
    v = I2C_getData(I2CA_BASE);
  }
  CHECK(d[0] == 0x1F && d[1] == 0x40);
  spin = 0;
  while (I2C_getStopConditionStatus(I2CA_BASE) && ++spin < 1000000) {}
  CHECK(!I2C_getStopConditionStatus(I2CA_BASE));
  spin = 0;
  while (!(I2C_getStatus(I2CA_BASE) & I2C_STS_STOP_CONDITION) && ++spin < 1000000) {}
  CHECK(I2C_getStatus(I2CA_BASE) & I2C_STS_NACK_SENT);   // last byte NACKed by the controller
  CHECK(I2C_getInterruptSource(I2CA_BASE) == I2C_INTSRC_REG_ACCESS_RDY);   // count reached (higher priority)
  CHECK(I2C_getInterruptSource(I2CA_BASE) == I2C_INTSRC_STOP_CONDITION);
  CHECK(!(I2C_getStatus(I2CA_BASE) & I2C_STS_STOP_CONDITION));   // the read cleared SCD
  CHECK(!(I2C_getStatus(I2CA_BASE) & I2C_STS_BUS_BUSY));
  CHECK(!(HWREGH(I2CA_BASE + I2C_O_MDR) & I2C_MDR_MST));         // MST clears with the STOP
  CHECK(r.tgt.starts == 2 && r.tgt.stops == 1);
  // write TLOW (pointer 2, 2 bytes) with STOP
  I2C_clearStatus(I2CA_BASE, I2C_STS_REG_ACCESS_RDY | I2C_STS_NACK_SENT);
  I2C_setConfig(I2CA_BASE, I2C_CONTROLLER_SEND_MODE);
  I2C_setDataCount(I2CA_BASE, 3);
  I2C_putData(I2CA_BASE, 0x02);
  I2C_sendStartCondition(I2CA_BASE);
  I2C_sendStopCondition(I2CA_BASE);
  for (uint16_t v : {0x28, 0x80}) {
    spin = 0;
    while (!(I2C_getStatus(I2CA_BASE) & I2C_STS_TX_DATA_RDY) && ++spin < 1000000) {}
    I2C_putData(I2CA_BASE, v);
  }
  spin = 0;
  while (I2C_isBusBusy(I2CA_BASE) && ++spin < 1000000) {}
  CHECK(r.tgt.regs[2][0] == 0x28 && r.tgt.regs[2][1] == 0x80);
  // nobody at 0x4A: NACK; the examples send STOP and clear NACK
  I2C_setConfig(I2CA_BASE, I2C_CONTROLLER_SEND_MODE);
  I2C_setTargetAddress(I2CA_BASE, 0x4A);
  I2C_setDataCount(I2CA_BASE, 1);
  I2C_putData(I2CA_BASE, 0x00);
  I2C_sendStartCondition(I2CA_BASE);
  spin = 0;
  while (!(I2C_getStatus(I2CA_BASE) & I2C_STS_NO_ACK) && ++spin < 1000000) {}
  CHECK(I2C_getStatus(I2CA_BASE) & I2C_STS_NO_ACK);
  I2C_sendStopCondition(I2CA_BASE);
  I2C_clearStatus(I2CA_BASE, I2C_STS_NO_ACK);
  spin = 0;
  while (I2C_isBusBusy(I2CA_BASE) && ++spin < 1000000) {}
  CHECK(!I2C_isBusBusy(I2CA_BASE));
  CHECK(r.tgt.stops == 3);
}

// spi_ex1_loopback and spi_ex2_loopback_fifo
void test_spi_loopback() {
  std::printf("driverlib SPI: spi_ex1 (non-FIFO) and spi_ex2 (FIFO) loopback\n");
  Rig r;
  SPI_disableModule(SPIA_BASE);
  SPI_setConfig(SPIA_BASE, 50000000, SPI_PROT_POL0PHA0, SPI_MODE_CONTROLLER, 500000, 16);
  CHECK(HWREGH(SPIA_BASE + SPI_O_BRR) == 99);
  CHECK(r.spi.bit_rate() == 500000.0);
  SPI_enableLoopback(SPIA_BASE);
  SPI_setEmulationMode(SPIA_BASE, SPI_EMULATION_STOP_AFTER_TRANSMIT);
  SPI_enableModule(SPIA_BASE);
  uint16_t ok = 0;
  for (uint16_t s = 0; s < 8; ++s) {
    const uint16_t v = uint16_t(0x1234 * (s + 1));
    SPI_writeDataNonBlocking(SPIA_BASE, v);
    if (SPI_readDataBlockingNonFIFO(SPIA_BASE) == v) ++ok;
  }
  CHECK(ok == 8);
  CHECK(r.frames.empty());
  // FIFO loopback, 2 words per round
  SPI_disableModule(SPIA_BASE);
  SPI_enableFIFO(SPIA_BASE);
  SPI_clearInterruptStatus(SPIA_BASE, SPI_INT_RXFF | SPI_INT_TXFF);
  SPI_setFIFOInterruptLevel(SPIA_BASE, SPI_FIFO_TX2, SPI_FIFO_RX2);
  SPI_enableInterrupt(SPIA_BASE, SPI_INT_RXFF | SPI_INT_TXFF);
  SPI_enableModule(SPIA_BASE);
  ok = 0;
  for (uint16_t s = 0; s < 4; ++s) {
    SPI_writeDataNonBlocking(SPIA_BASE, uint16_t(s));
    SPI_writeDataNonBlocking(SPIA_BASE, uint16_t(~s));
    unsigned spin = 0;
    while (SPI_getRxFIFOStatus(SPIA_BASE) < SPI_FIFO_RX2 && ++spin < 1000000) {}
    if (SPI_readDataNonBlocking(SPIA_BASE) == s && SPI_readDataNonBlocking(SPIA_BASE) == uint16_t(~s)) ++ok;
  }
  CHECK(ok == 4);
  CHECK(r.spi_rx >= 4 && r.spi_tx >= 1);
}

// SPI_pollingNonFIFOTransaction / SPI_pollingFIFOTransaction towards an external target
void test_spi_target() {
  std::printf("driverlib SPI: polling transactions towards a target (8 and 12 bit)\n");
  Rig r;
  SPI_disableModule(SPIA_BASE);
  SPI_setConfig(SPIA_BASE, 50000000, SPI_PROT_POL0PHA1, SPI_MODE_CONTROLLER, 1000000, 8);
  SPI_disableLoopback(SPIA_BASE);
  SPI_enableModule(SPIA_BASE);
  const uint16_t rx = SPI_pollingNonFIFOTransaction(SPIA_BASE, 8, 0x9F);
  CHECK(r.frames.size() == 1 && r.frames[0].mosi == 0x9F && r.frames[0].bits == 8 && r.frames[0].mode == 0);
  CHECK(rx == (0x9F ^ 0x5A));
  SPI_disableModule(SPIA_BASE);
  SPI_setConfig(SPIA_BASE, 50000000, SPI_PROT_POL1PHA0, SPI_MODE_CONTROLLER, 1000000, 12);
  SPI_enableModule(SPIA_BASE);
  uint16_t tx[20], rxb[20];
  for (uint16_t k = 0; k < 20; ++k) tx[k] = uint16_t((k * 0x111) & 0xFFF);
  SPI_pollingFIFOTransaction(SPIA_BASE, 12, tx, rxb, 20, 0);
  CHECK(r.frames.size() == 21);
  bool same = r.frames.size() == 21;
  for (uint16_t k = 0; same && k < 20; ++k)
    same = r.frames[k + 1].mosi == tx[k] && r.frames[k + 1].bits == 12 && r.frames[k + 1].mode == 3 &&
           (rxb[k] & 0xFFF) == ((tx[k] ^ 0x5A5A) & 0xFFF);
  CHECK(same);
  CHECK(r.frames.size() == 21 && r.frames[1].cs_begin && !r.frames[2].cs_begin);   // one SPISTE period per 16 words
}
}  // namespace

int main() {
  test_i2c_loopback();
  test_i2c_register_read();
  test_spi_loopback();
  test_spi_target();
  std::printf("driverlib ASSERT failures: %d\n", dtshim::assert_failures());
  CHECK(dtshim::assert_failures() == 0);
  std::printf("\ni2c/spi driverlib: %d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
