// SPDX-License-Identifier: Apache-2.0
// C2000 I2C module (plan step M8), shared by the C28x device models: F2837xD I2CA/B and
// F2838x I2CA/B use the same block (C2000Ware f2837xd and f2838x hw_i2c.h: same offsets and
// bits; F2838x adds I2CSTR.BYTESENT and I2CEMDR.FCM). Bus frame: 0x40 words per module
// (I2CA 0x7300, I2CB 0x7340); FIFO registers at +0x20, +0x21.
//
// Modelled: controller (master) transmitter and receiver, 7-bit addressing, non-repeat mode
// (I2CCNT bytes, STP at the end, or the bus held for a repeated START) and repeat mode
// (until STP), NACK from the target, NACKMOD, the 16-word TX and RX FIFOs with their
// interrupts, I2CISRC (interrupt code, read clears ARBL/NACK/SCD), the basic interrupt
// (I2CINTx1, ISRC order) and the FIFO interrupt (I2CINTx2), digital loopback (DLB), the
// controller holding SCL while it waits for data (TX underflow XSMT = 0, RX overrun RSFULL),
// SCL rate from IPSC/ICCL/ICCH (TRM formula, d = 7/6/5) and the bus time of each phase.
// Not modelled (event "i2c_not_modelled"): target (slave) mode, 10-bit addressing (XA),
// free data format (FDF), START byte (STB), bit counts other than 8 (BC) on the wire.
// Assumptions: DOGRULAMA_NOTLARI.md, "I2C ve SPI (M8)" (A-I2C1..).
//
// The bus is transaction level, one call per phase as the i2c_link protocol of the board
// (dt/iface/i2c_link.hpp, rules I2C1-I2C4): on_bus() is called when the phase has been
// clocked out (end of its ninth clock), the target answers ACK / data in place. Nobody on
// the bus (on_bus empty): every phase is NACKed, reads give 0xFF.
#pragma once

#include <cstdint>
#include <deque>
#include <functional>
#include <string>

#include "dt/soc/c2000/periph.hpp"

namespace dt::soc::c2000 {

struct I2cXfer {
  enum class Op : uint8_t { Start = 0, Write = 1, Read = 2, Stop = 3 };   // = dt::iface::I2cOp
  Op op = Op::Start;
  uint8_t addr = 0;       // 7-bit target address (Start)
  bool read = false;      // R/W bit of the address byte (Start)
  uint8_t data = 0xFF;    // Write: controller's byte; Read: the target fills it
  bool ack = false;       // Start/Write: target ACK (answer); Read: controller's ACK (given)
  double scl_hz = 0;      // SCL rate of the transfer
  bool arb_lost = false;  // Start: the bus was owned by another controller (I2C6)
  uint64_t t_ps = 0;      // module time at the end of the phase (sum of advance())
};

class I2c : public Peripheral {
 public:
  I2c(char name, bool f2838x);
  const char* kind() const override { return "i2c"; }
  uint16_t read(uint32_t off, const BusCtx& c) override;
  void write(uint32_t off, uint16_t v, const BusCtx& c) override;
  void reset() override;
  void advance(uint64_t ps) override;
  uint64_t ps_to_event() const override;

  // Module clock = SYSCLK / (IPSC + 1) (C2000 I2C is clocked from SYSCLK).
  void set_sysclk_hz(double hz) { sysclk_hz_ = hz; }
  double scl_hz() const;          // from I2CPSC/I2CCLKL/I2CCLKH
  char name() const { return name_; }
  uint64_t now_ps() const { return now_ps_; }
  bool bus_busy() const { return str_ & kBB; }
  unsigned tx_fifo_level() const { return unsigned(txf_.size()); }
  unsigned rx_fifo_level() const { return unsigned(rxf_.size()); }

  std::function<void(I2cXfer&)> on_bus;                  // the I2C bus (see above)
  std::function<void()> on_int1, on_int2;                // pulses to the PIE: basic / FIFO
  std::function<void(const std::string& what, const std::string& detail)> on_event;

  // I2CSTR bits (hw_i2c.h)
  static constexpr uint16_t kARBL = 0x1, kNACK = 0x2, kARDY = 0x4, kRRDY = 0x8, kXRDY = 0x10,
                            kSCD = 0x20, kBYTESENT = 0x40, kAD0 = 0x100, kAAS = 0x200, kXSMT = 0x400,
                            kRSFULL = 0x800, kBB = 0x1000, kNACKSNT = 0x2000, kSDIR = 0x4000;
  // I2CMDR bits
  static constexpr uint16_t kFDF = 0x8, kSTB = 0x10, kIRS = 0x20, kDLB = 0x40, kRM = 0x80, kXA = 0x100,
                            kTRX = 0x200, kMST = 0x400, kSTP = 0x800, kSTT = 0x2000, kNACKMOD = 0x8000;

 private:
  enum class St : uint8_t { Idle, Start, Data, Stop, Held, Stalled };
  bool fifo_on() const { return ffTx_ & 0x4000; }                  // I2CFFEN
  bool in_reset() const { return !(mdr_ & kIRS); }
  uint64_t bit_ps() const;
  void begin_start();
  void begin_data();
  void begin_stop();
  void end_phase();
  void finish_byte();
  bool tx_available() const;
  uint8_t take_tx();
  bool rx_room() const;
  void put_rx(uint8_t b);
  void bus(I2cXfer& x);
  void write_mdr(uint16_t v);
  void room_freed();
  void load_code(bool pulse);
  void update_irqs();
  void note(const std::string& what, const std::string& detail);

  char name_;
  bool f2838x_;
  double sysclk_hz_ = 10e6;
  uint64_t now_ps_ = 0;
  uint16_t oar_ = 0, ier_ = 0, str_ = 0, clkl_ = 0, clkh_ = 0, cnt_ = 0, drr_ = 0, sar_ = 0, dxr_ = 0,
           mdr_ = 0, emdr_ = 0, psc_ = 0, ffTx_ = 0, ffRx_ = 0;
  uint8_t isrc_ = 0;           // loaded interrupt code (0 = none)
  uint8_t pending_ = 0;        // bit k: code k pending (flag rose while enabled, not yet read)
  uint8_t prev_req_ = 0;       // bit k: flag k set and enabled at the last evaluation
  bool int2_level_ = false;
  bool dxr_full_ = false;      // non-FIFO: DXR holds a byte not yet copied to XSR
  std::deque<uint8_t> txf_, rxf_;
  // transfer state
  St st_ = St::Idle;
  uint64_t left_ps_ = 0;       // time left of the running phase
  bool xfer_read_ = false;     // current transfer direction (TRX = 0)
  uint32_t remaining_ = 0;     // bytes left (non-repeat mode)
  uint8_t xsr_ = 0;            // byte being shifted out
  uint8_t rsr_ = 0;            // byte received, waiting for room (RSFULL)
  bool rsr_full_ = false;
  bool stall_rx_ = false;      // Stalled waiting for RX room (else for TX data)
  bool target_selected_ = false;   // a target acknowledged the address (until STOP)
  bool cur_ack_ = true;        // receiver: ACK given on the running byte
  bool dlb_ = false;           // transfer started in digital loopback
};

}  // namespace dt::soc::c2000
