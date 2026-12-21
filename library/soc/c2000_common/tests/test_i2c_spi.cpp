// SPDX-License-Identifier: Apache-2.0
// I2C and SPI modules (plan step M8) on a bench without a CPU: register writes as the CPU
// does them, time moved like DeviceBase does it (in steps no longer than the next event).
// Expected values are worked out by hand from the register settings:
//   I2C: SYSCLK 200 MHz, IPSC 19 -> module clock 10 MHz, ICCL = ICCH = 45, d = 5 ->
//        (45 + 5 + 45 + 5) / 10 MHz = 10 us per SCL period (100 kHz, the values driverlib
//        I2C_initMaster(base, 200000000, 100000, I2C_DUTYCYCLE_50) writes).
//        Phases: START + address + ACK 10 periods (100 us), data byte + ACK 9 (90 us), STOP 1 (10 us).
//   SPI: LSPCLK 50 MHz, SPIBRR 49 -> 1 MHz, 1 us per bit.
#include <cstdio>
#include <string>
#include <vector>

#include "dt/soc/c2000/i2c.hpp"
#include "dt/soc/c2000/spi.hpp"

using namespace dt::soc::c2000;

static int g_fail = 0, g_pass = 0;
#define CHECK(c)                                                              \
  do {                                                                        \
    if (c) ++g_pass;                                                          \
    else { ++g_fail; std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } \
  } while (0)

constexpr uint64_t US = 1000000;

// I2C register offsets and bits (hw_i2c.h)
enum : uint32_t { OAR = 0, IER = 1, STR = 2, CLKL = 3, CLKH = 4, CNT = 5, DRR = 6, SAR = 7, DXR = 8, MDR = 9,
                  ISRC = 0xA, EMDR = 0xB, PSC = 0xC, FFTX = 0x20, FFRX = 0x21 };
constexpr uint16_t ARBL = 0x1, NACK = 0x2, ARDY = 0x4, RRDY = 0x8, XRDY = 0x10, SCD = 0x20, BYTESENT = 0x40,
                   XSMT = 0x400, RSFULL = 0x800, BB = 0x1000, NACKSNT = 0x2000;
constexpr uint16_t IRS = 0x20, DLB = 0x40, RM = 0x80, TRX = 0x200, MST = 0x400, STP = 0x800, STT = 0x2000,
                   FREE = 0x4000;

// ---------------------------------------------------------------- I2C bench
struct Phase { uint64_t t; I2cXfer::Op op; uint8_t addr; bool read; uint8_t data; bool ack; };

// A target with a pointer register (as the TMP100): address 0x48, write: first byte = pointer,
// then data into regs[pointer] (2 bytes per register, MSB first); read: regs[pointer] MSB, LSB.
struct Target {
  uint8_t addr = 0x48;
  bool selected = false, reading = false, first = true;
  uint8_t ptr = 0;
  unsigned idx = 0;
  uint8_t regs[4][2] = {{0x19, 0x00}, {0x60, 0x00}, {0x4B, 0x00}, {0x50, 0x00}};
  void on(I2cXfer& x) {
    switch (x.op) {
      case I2cXfer::Op::Start:
        selected = x.addr == addr;
        x.ack = selected;
        reading = x.read;
        first = true;
        idx = 0;
        break;
      case I2cXfer::Op::Write:
        if (!selected) { x.ack = false; break; }
        if (first) { ptr = x.data & 3; first = false; idx = 0; }
        else if (idx < 2) regs[ptr][idx++] = x.data;
        x.ack = true;
        break;
      case I2cXfer::Op::Read:
        x.data = selected ? regs[ptr][idx < 2 ? idx : 1] : 0xFF;
        ++idx;
        break;
      case I2cXfer::Op::Stop: selected = false; break;
    }
  }
};

struct I2cBench {
  I2c m;
  Target tgt;
  uint64_t now = 0;
  std::vector<Phase> log;
  std::vector<uint64_t> int1, int2;
  std::vector<std::string> notes;
  explicit I2cBench(bool f2838x = true) : m('A', f2838x) {
    m.set_sysclk_hz(200e6);
    m.on_bus = [this](I2cXfer& x) {
      tgt.on(x);
      log.push_back({x.t_ps, x.op, x.addr, x.read, x.data, x.ack});
    };
    m.on_int1 = [this] { int1.push_back(now); };
    m.on_int2 = [this] { int2.push_back(now); };
    m.on_event = [this](const std::string& w, const std::string& d) { notes.push_back(w + ": " + d); };
  }
  void w(uint32_t off, uint16_t v) { m.write(off, v, BusCtx{}); }
  uint16_t r(uint32_t off) { return m.read(off, BusCtx{}); }
  void run_to(uint64_t t) {
    while (now < t) {
      uint64_t dt = std::min<uint64_t>(t - now, std::max<uint64_t>(1, m.ps_to_event()));
      now += dt;
      m.advance(dt);
    }
  }
  void init_100k() {   // driverlib I2C_initMaster(base, 200 MHz, 100 kHz, 50 %)
    w(MDR, 0);
    w(PSC, 19);
    w(CLKL, 45);
    w(CLKH, 45);
    w(MDR, IRS | FREE);
  }
};

static void test_i2c_reset_and_clock() {
  std::printf("I2C: reset values, SCL rate\n");
  I2cBench b;
  CHECK(b.r(STR) == (XSMT | XRDY));
  CHECK(b.r(SAR) == 0x3FF);
  CHECK(b.r(EMDR) == 1);
  CHECK(b.r(FFTX) == 0 && b.r(FFRX) == 0);
  b.init_100k();
  CHECK(b.m.scl_hz() > 99999.0 && b.m.scl_hz() < 100001.0);
  // IPSC 0: d = 7 -> (10 + 7 + 10 + 7) / 10 MHz = 3.4 us
  b.w(PSC, 0);
  b.w(CLKL, 10);
  b.w(CLKH, 10);
  b.m.set_sysclk_hz(10e6);
  CHECK(b.m.scl_hz() > 294117.0 && b.m.scl_hz() < 294118.0);
}

// The TMP100 read the driverlib way: pointer write without STOP (ARDY), repeated START, two
// bytes read with STOP; the second byte waits in the shift register until DRR is read.
static void test_i2c_write_then_read() {
  std::printf("I2C: pointer write, repeated START, 2-byte read, RSFULL hold\n");
  I2cBench b;
  b.init_100k();
  b.w(SAR, 0x48);
  b.w(CNT, 1);
  b.w(DXR, 0x00);                         // pointer 0: temperature
  CHECK(!(b.r(STR) & XRDY));
  b.w(MDR, IRS | FREE | MST | TRX | STT);   // no STP: the bus stays ours
  CHECK(b.r(STR) & BB);
  CHECK(!(b.r(MDR) & STT));                // STT clears once the START is generated
  b.run_to(99 * US);
  CHECK(b.log.empty());
  b.run_to(100 * US);
  CHECK(b.log.size() == 1 && b.log[0].op == I2cXfer::Op::Start && b.log[0].addr == 0x48 && !b.log[0].read && b.log[0].ack);
  CHECK(b.log.size() == 1 && b.log[0].t == 100 * US);
  CHECK(b.r(STR) & XRDY);                  // DXR moved into the shift register
  b.run_to(190 * US);
  CHECK(b.log.size() == 2 && b.log[1].op == I2cXfer::Op::Write && b.log[1].data == 0x00 && b.log[1].ack && b.log[1].t == 190 * US);
  CHECK(b.r(STR) & ARDY);
  CHECK(b.r(STR) & BB);                    // held for the repeated START
  CHECK(b.r(STR) & BYTESENT);              // F2838x
  CHECK(b.r(MDR) & MST);
  b.run_to(200 * US);
  CHECK(b.log.size() == 2);
  // repeated START, read 2 bytes, STOP
  b.w(CNT, 2);
  b.w(MDR, IRS | FREE | MST | STT | STP);
  CHECK(!(b.r(STR) & ARDY));
  b.run_to(300 * US);
  CHECK(b.log.size() == 3 && b.log[2].op == I2cXfer::Op::Start && b.log[2].read && b.log[2].ack && b.log[2].t == 300 * US);
  b.run_to(390 * US);
  CHECK(b.log.size() == 4 && b.log[3].op == I2cXfer::Op::Read && b.log[3].ack && b.log[3].data == 0x19);
  CHECK(b.r(STR) & RRDY);
  b.run_to(480 * US);
  CHECK(b.log.size() == 5 && b.log[4].op == I2cXfer::Op::Read && !b.log[4].ack && b.log[4].t == 480 * US);   // NACK on the last byte
  CHECK(b.r(STR) & RSFULL);                // DRR not read: the second byte waits, no STOP yet
  CHECK(b.r(STR) & NACKSNT);
  b.run_to(600 * US);
  CHECK(b.log.size() == 5);
  CHECK(b.r(DRR) == 0x19);                 // first byte; the second moves into DRR, STOP starts
  CHECK(b.r(STR) & RRDY);
  CHECK(!(b.r(STR) & RSFULL));
  b.run_to(610 * US);
  CHECK(b.log.size() == 6 && b.log[5].op == I2cXfer::Op::Stop && b.log[5].t == 610 * US);
  CHECK(b.r(DRR) == 0x00);
  CHECK(b.r(STR) & SCD);
  CHECK(!(b.r(STR) & BB));
  CHECK(!(b.r(MDR) & (MST | STP)));
  CHECK(b.int1.empty());                   // IER = 0
}

static void test_i2c_nack_and_isrc() {
  std::printf("I2C: NACK on the address, interrupt codes, ISRC clears ARBL/NACK/SCD\n");
  I2cBench b;
  b.init_100k();
  b.w(IER, NACK | ARDY | SCD);
  b.w(SAR, 0x50);                          // nobody at 0x50
  b.w(CNT, 1);
  b.w(DXR, 0xAA);
  b.w(MDR, IRS | FREE | MST | TRX | STT | STP);
  b.run_to(100 * US);
  CHECK(b.log.size() == 1 && !b.log[0].ack);
  CHECK(b.r(STR) & NACK);
  CHECK(b.int1.size() == 1 && b.int1[0] == 100 * US);
  b.run_to(110 * US);                      // STOP (STP was set)
  CHECK(b.log.size() == 2 && b.log[1].op == I2cXfer::Op::Stop);
  CHECK(!(b.r(STR) & BB) && (b.r(STR) & SCD));
  CHECK(b.int1.size() == 1);               // ISRC still holds NACK: no new pulse
  CHECK(b.r(ISRC) == 2);                   // NACK first ...
  CHECK(!(b.r(STR) & NACK));               // ... and its flag is cleared by the read
  CHECK(b.int1.size() == 2);               // the next pending code raises the line again
  CHECK(b.r(ISRC) == 3);                   // ARDY
  CHECK(b.r(STR) & ARDY);                  // ARDY stays (write 1 to clear)
  CHECK(b.r(ISRC) == 6);                   // SCD
  CHECK(!(b.r(STR) & SCD));
  CHECK(b.r(ISRC) == 0);
  CHECK(b.int1.size() == 3);               // ARDY stays set but is not pending again
  b.w(STR, ARDY);
  CHECK(!(b.r(STR) & ARDY));
  CHECK(b.tgt.selected == false);
  // the data byte was never sent: DXR still full
  CHECK(!(b.r(STR) & XRDY));
  // nobody on the bus at all: NACK too, reads 0xFF
  I2c lone('B', false);
  lone.set_sysclk_hz(200e6);
  BusCtx c;
  lone.write(PSC, 19, c); lone.write(CLKL, 45, c); lone.write(CLKH, 45, c);
  lone.write(MDR, IRS, c); lone.write(SAR, 0x48, c); lone.write(CNT, 1, c);
  lone.write(MDR, IRS | MST | STT | STP, c);
  lone.advance(200 * US);
  CHECK(lone.read(STR, c) & NACK);
  CHECK(!(lone.read(STR, c) & BYTESENT));  // F2837xD: no BYTESENT
}

static void test_i2c_fifo_tx_and_underflow() {
  std::printf("I2C: TX FIFO, FIFO interrupt, register write of 3 bytes; TX underflow hold\n");
  I2cBench b;
  b.init_100k();
  b.w(FFTX, 0x4000 | 0x2000 | 0x0020 | 0);   // I2CFFEN, TXFFRST, TXFFIENA, TXFFIL 0
  b.w(FFRX, 0x2000);
  CHECK(b.int2.size() == 1);                  // empty FIFO <= 0 at once
  b.w(SAR, 0x48);
  b.w(CNT, 3);
  b.w(DXR, 0x02);                             // pointer 2 (TLOW)
  b.w(DXR, 0x4B);
  b.w(DXR, 0x80);
  CHECK(((b.r(FFTX) >> 8) & 0x1F) == 3);
  b.w(FFTX, 0x4000 | 0x2000 | 0x0020 | 0x0040);   // clear TXFFINT: 3 > 0, stays clear
  CHECK(!(b.r(FFTX) & 0x0080));
  CHECK(b.int2.size() == 1);
  b.w(MDR, IRS | FREE | MST | TRX | STT | STP);
  b.run_to(100 * US + 3 * 90 * US + 10 * US);
  CHECK(b.log.size() == 5);
  CHECK(b.log.size() == 5 && b.log[1].data == 0x02 && b.log[2].data == 0x4B && b.log[3].data == 0x80);
  CHECK(b.tgt.regs[2][0] == 0x4B && b.tgt.regs[2][1] == 0x80);
  CHECK(b.int2.size() == 2);                  // FIFO empty again (third byte taken at 280 us)
  CHECK(b.int2.size() == 2 && b.int2[1] == 280 * US);
  CHECK(b.r(STR) & SCD);
  // non-FIFO TX underflow: 2 bytes, only one written; the controller holds SCL (XSMT = 0)
  I2cBench u;
  u.init_100k();
  u.w(SAR, 0x48);
  u.w(CNT, 2);
  u.w(DXR, 0x03);
  u.w(MDR, IRS | MST | TRX | STT | STP);
  u.run_to(190 * US);
  CHECK(u.log.size() == 2);
  CHECK(!(u.r(STR) & XSMT));
  CHECK(u.r(STR) & BB);
  u.run_to(300 * US);
  CHECK(u.log.size() == 2);
  u.w(DXR, 0x50);
  u.run_to(390 * US);
  CHECK(u.log.size() == 3 && u.log[2].data == 0x50 && u.log[2].t == 390 * US);
  CHECK(u.r(STR) & XSMT);
  u.run_to(400 * US);
  CHECK(u.log.size() == 4 && u.log[3].op == I2cXfer::Op::Stop);
  CHECK(u.tgt.regs[3][0] == 0x50);
}

// TI i2c_ex1_loopback: digital loopback with both FIFOs (the module talks to itself)
static void test_i2c_loopback_and_reset() {
  std::printf("I2C: digital loopback with FIFOs, RX FIFO interrupt, IRS reset\n");
  I2cBench b;
  b.init_100k();
  b.w(OAR, 0x3C);
  b.w(SAR, 0x3C);
  b.w(MDR, 0);                                       // I2C_disableModule
  b.w(MDR, DLB | FREE);
  b.w(MDR, IRS | DLB | FREE);
  b.w(FFTX, 0x4000 | 0x2000 | 0x0000 | 0);           // FIFO on, no TX interrupt
  b.w(FFRX, 0x2000 | 0x0020 | 2);                    // RX interrupt at 2 bytes
  b.w(CNT, 2);
  b.w(DXR, 0x12);
  b.w(DXR, 0x34);
  b.w(MDR, IRS | DLB | FREE | MST | TRX | STT | STP);
  b.run_to(400 * US);
  CHECK(b.log.empty());                              // nothing on the external bus
  CHECK(((b.r(FFRX) >> 8) & 0x1F) == 2);
  CHECK(b.int2.size() == 1 && b.int2[0] == 280 * US);
  CHECK(b.r(DRR) == 0x12);
  CHECK(b.r(DRR) == 0x34);
  CHECK(((b.r(FFRX) >> 8) & 0x1F) == 0);
  CHECK(b.r(STR) & SCD);
  // module reset (IRS = 0) puts I2CSTR back to its reset value
  b.w(MDR, 0);
  CHECK(b.r(STR) == (XSMT | XRDY));
  // STT without MST (target mode) is not modelled: reported, nothing starts
  b.w(MDR, IRS);
  b.w(MDR, IRS | STT);
  CHECK(!b.notes.empty());
  CHECK(!(b.r(STR) & BB));
}

static void test_i2c_repeat_mode() {
  std::printf("I2C: repeat mode, STP ends the transfer\n");
  I2cBench b;
  b.init_100k();
  b.w(SAR, 0x48);
  b.w(CNT, 1);                                       // ignored in repeat mode
  b.w(DXR, 0x01);
  b.w(MDR, IRS | MST | TRX | RM | STT);
  b.run_to(190 * US);
  CHECK(b.r(STR) & ARDY);                            // after each byte in repeat mode
  b.w(STR, ARDY);
  b.w(DXR, 0x60);
  b.run_to(280 * US);
  CHECK(b.log.size() == 3 && b.log[2].data == 0x60);
  b.w(DXR, 0x80);
  b.w(MDR, IRS | MST | TRX | RM | STP);              // STOP after the byte in progress
  b.run_to(380 * US);
  CHECK(b.log.size() == 5 && b.log[3].data == 0x80 && b.log[4].op == I2cXfer::Op::Stop);
  CHECK(b.tgt.regs[1][0] == 0x60 && b.tgt.regs[1][1] == 0x80);
  CHECK(!(b.r(STR) & BB));
}

// ---------------------------------------------------------------- SPI bench
enum : uint32_t { CCR = 0, CTL = 1, STS = 2, BRR = 4, RXEMU = 6, RXBUF = 7, TXBUF = 8, DAT = 9, SFFTX = 0xA,
                  SFFRX = 0xB, FFCT = 0xC, PRI = 0xF };
constexpr uint16_t SWRESET = 0x80, LBK = 0x10, POL = 0x40;
constexpr uint16_t INTENA = 0x1, TALK = 0x2, MASTER = 0x4, PHA = 0x8, OVRINTENA = 0x10;
constexpr uint16_t INT_FLAG = 0x40, OVERRUN = 0x80, BUFFULL = 0x20;

struct SpiBench {
  Spi s{'A'};
  uint64_t now = 0;
  std::vector<SpiXfer> frames;
  std::vector<uint64_t> rx_irq, tx_irq;
  SpiBench() {
    s.set_lspclk_hz(50e6);
    s.on_frame = [this](SpiXfer& x) {
      x.miso = uint16_t(~x.mosi) & uint16_t(x.bits >= 16 ? 0xFFFF : (1u << x.bits) - 1);   // target answers ~MOSI
      frames.push_back(x);
    };
    s.on_rx_irq = [this] { rx_irq.push_back(now); };
    s.on_tx_irq = [this] { tx_irq.push_back(now); };
  }
  void w(uint32_t off, uint16_t v) { s.write(off, v, BusCtx{}); }
  uint16_t r(uint32_t off) { return s.read(off, BusCtx{}); }
  void run_to(uint64_t t) {
    while (now < t) {
      uint64_t dt = std::min<uint64_t>(t - now, std::max<uint64_t>(1, s.ps_to_event()));
      now += dt;
      s.advance(dt);
    }
  }
  // driverlib SPI_setConfig(base, 50 MHz, SPI_PROT_POL0PHA1, SPI_MODE_CONTROLLER, 1 MHz, 8)
  void init(unsigned bits = 8, uint16_t ctl_extra = 0, uint16_t ccr_extra = 0) {
    w(CCR, 0);
    w(CCR, uint16_t(ccr_extra | (bits - 1)));
    w(CTL, uint16_t(MASTER | TALK | PHA | ctl_extra));
    w(BRR, 49);
    w(CCR, uint16_t(SWRESET | ccr_extra | (bits - 1)));
  }
};

static void test_spi_basic() {
  std::printf("SPI: 8-bit characters, shift register, BUFFULL, INT_FLAG, OVERRUN, mode, timing\n");
  SpiBench b;
  CHECK(b.r(SFFTX) == 0xA000 && b.r(SFFRX) == 0x201F);
  b.init(8, INTENA | OVRINTENA);
  CHECK(b.s.bit_rate() == 1e6);
  b.w(TXBUF, 0xA500);                                // left-justified 0xA5
  b.w(TXBUF, 0x3C00);                                // waits in SPITXBUF
  CHECK(b.r(STS) & BUFFULL);
  b.run_to(8 * US);
  CHECK(b.frames.size() == 1);
  CHECK(b.frames.size() == 1 && b.frames[0].mosi == 0xA5 && b.frames[0].bits == 8 && b.frames[0].t_ps == 8 * US);
  CHECK(b.frames.size() == 1 && b.frames[0].mode == 0 && b.frames[0].cs_begin && !b.frames[0].cs_end);
  CHECK(b.frames.size() == 1 && b.frames[0].sclk_hz == 1e6);
  CHECK(!(b.r(STS) & BUFFULL));
  CHECK(b.r(STS) & INT_FLAG);
  CHECK(b.rx_irq.size() == 1 && b.rx_irq[0] == 8 * US);
  CHECK(b.r(RXEMU) == 0x5A);                         // right-justified, RXEMU leaves INT_FLAG
  CHECK(b.r(STS) & INT_FLAG);
  b.run_to(16 * US);
  CHECK(b.frames.size() == 2 && b.frames[1].mosi == 0x3C && !b.frames[1].cs_begin && b.frames[1].cs_end);
  CHECK(b.r(STS) & OVERRUN);                         // first character never read
  CHECK(b.r(RXBUF) == 0xC3);                         // 0x5A shifted out of the 16-bit register
  CHECK(!(b.r(STS) & INT_FLAG));
  b.w(STS, OVERRUN);
  CHECK(!(b.r(STS) & OVERRUN));
  // SPI_clearInterruptStatus(SPI_INT_RX_DATA_TX_EMPTY) toggles SPISWRESET
  b.w(TXBUF, 0x0100);
  b.run_to(24 * US);
  CHECK(b.r(STS) & INT_FLAG);
  b.w(CCR, 7);
  b.w(CCR, SWRESET | 7);
  CHECK(!(b.r(STS) & INT_FLAG));
  // 16-bit characters, POL1 PHA0 = Motorola mode 3, SPIBRR 1 -> LSPCLK / 4
  SpiBench c;
  c.init(16, 0, POL);
  c.w(CTL, MASTER | TALK);
  c.w(BRR, 1);
  c.w(DAT, 0x1234);                                  // writing SPIDAT starts it
  c.run_to(1 * US);
  CHECK(c.frames.empty());                   // 16 bits at 12.5 MHz: 1.28 us
  c.run_to(uint64_t(16 * 0.08 * US));
  CHECK(c.frames.size() == 1 && c.frames[0].mosi == 0x1234 && c.frames[0].bits == 16 && c.frames[0].mode == 3);
  CHECK(c.r(RXBUF) == 0xEDCB);
  // TALK = 0: SIMO not driven (all ones), the target still answers
  c.w(CTL, MASTER);
  c.w(TXBUF, 0x0000);
  c.run_to(uint64_t(32 * 0.08 * US) + 1);
  CHECK(c.frames.size() == 2 && c.frames[1].mosi == 0xFFFF && !c.frames[1].talk);
}

static void test_spi_fifo_loopback() {
  std::printf("SPI: FIFOs, TXDLY, RX FIFO interrupt and overflow, loopback\n");
  SpiBench b;
  b.init(8);
  b.w(SFFTX, 0x8000 | 0x4000 | 0x2000 | 0x0040);    // SPIRST, SPIFFENA, TXFIFO, clear
  b.w(SFFRX, 0x2000 | 0x0020 | 0x0040 | 4);          // RXFIFO, RXFFIENA, clear, level 4
  b.w(FFCT, 2);                                      // TXDLY 2 SPICLK between words
  for (uint16_t v : {0x1100, 0x2200, 0x3300, 0x4400}) b.w(TXBUF, v);
  b.run_to(40 * US);
  CHECK(b.frames.size() == 4);
  // word k ends at 8k + 2(k-1) us
  CHECK(b.frames.size() == 4 && b.frames[0].t_ps == 8 * US && b.frames[1].t_ps == 18 * US && b.frames[3].t_ps == 38 * US);
  CHECK(b.frames.size() == 4 && b.frames[0].cs_end && b.frames[1].cs_begin);   // TXDLY: SPISTE goes inactive between words
  CHECK(((b.r(SFFRX) >> 8) & 0x1F) == 4);
  CHECK(b.rx_irq.size() == 1 && b.rx_irq[0] == 38 * US);
  CHECK((b.r(RXBUF) & 0xFF) == 0xEE);
  CHECK((b.r(RXBUF) & 0xFF) == 0xDD);
  // overflow: 18 words, nobody reads
  b.w(FFCT, 0);
  for (int k = 0; k < 16; ++k) b.w(TXBUF, uint16_t(k << 8));
  b.run_to(40 * US + 16 * 8 * US);
  CHECK(((b.r(SFFRX) >> 8) & 0x1F) == 16);
  CHECK(b.r(SFFRX) & 0x8000);                        // RXFFOVF
  b.w(SFFRX, 0x2000 | 0x4000 | 4);
  CHECK(!(b.r(SFFRX) & 0x8000));
  CHECK(b.frames.size() == 20 && !b.frames[5].cs_begin);   // TXDLY 0: one SPISTE period
  // internal loopback (SPI_enableLoopback): nothing on the bus, data comes back
  SpiBench l;
  l.init(16, 0, LBK);
  l.w(TXBUF, 0xBEEF);
  l.run_to(16 * US);
  CHECK(l.frames.empty());
  CHECK(l.r(RXBUF) == 0xBEEF);
}

int main() {
  test_i2c_reset_and_clock();
  test_i2c_write_then_read();
  test_i2c_nack_and_isrc();
  test_i2c_fifo_tx_and_underflow();
  test_i2c_loopback_and_reset();
  test_i2c_repeat_mode();
  test_spi_basic();
  test_spi_fifo_loopback();
  std::printf("\ni2c/spi: %d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
