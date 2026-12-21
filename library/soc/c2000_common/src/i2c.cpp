// SPDX-License-Identifier: Apache-2.0
// C2000 I2C module (plan step M8). Register layout: C2000Ware f2838x/f2837xd hw_i2c.h; behaviour
// from driverlib i2c.h/i2c.c and the TRM I2C chapter as summarised in DOGRULAMA_NOTLARI.md
// ("I2C ve SPI (M8)", A-I2C1..).
#include "dt/soc/c2000/i2c.hpp"

#include <algorithm>

namespace dt::soc::c2000 {

namespace {
constexpr uint32_t kOAR = 0x0, kIER = 0x1, kSTR = 0x2, kCLKL = 0x3, kCLKH = 0x4, kCNT = 0x5, kDRR = 0x6,
                   kSAR = 0x7, kDXR = 0x8, kMDR = 0x9, kISRC = 0xA, kEMDR = 0xB, kPSC = 0xC,
                   kFFTX = 0x20, kFFRX = 0x21;
// Interrupt codes 1..7 (I2CISRC.INTCODE) and their I2CSTR flag / I2CIER enable bits.
constexpr uint16_t kCodeFlag[8] = {0, 0x1, 0x2, 0x4, 0x8, 0x10, 0x20, 0x200};
constexpr uint16_t kCodeIer[8] = {0, 0x1, 0x2, 0x4, 0x8, 0x10, 0x20, 0x40};
// Bus phase lengths in SCL periods [A-I2C3]: START + 8 address bits + ACK, 8 data bits + ACK, STOP.
constexpr unsigned kStartBits = 10, kDataBits = 9, kStopBits = 1;
}  // namespace

I2c::I2c(char name, bool f2838x) : name_(name), f2838x_(f2838x) { reset(); }

void I2c::reset() {
  // Reset values: TRM register tables [A-I2C1]
  oar_ = 0; ier_ = 0; str_ = kXSMT | kXRDY; clkl_ = 0; clkh_ = 0; cnt_ = 0; drr_ = 0; sar_ = 0x03FF;
  dxr_ = 0; mdr_ = 0; emdr_ = 0x0001; psc_ = 0; ffTx_ = 0; ffRx_ = 0;
  isrc_ = 0; pending_ = 0; prev_req_ = 0; int2_level_ = false;
  dxr_full_ = false;
  txf_.clear(); rxf_.clear();
  st_ = St::Idle; left_ps_ = 0; remaining_ = 0; rsr_full_ = false; stall_rx_ = false; dlb_ = false;
  target_selected_ = false;
}

uint64_t I2c::bit_ps() const {
  // SCL period = (IPSC + 1) x ((ICCL + d) + (ICCH + d)) / SYSCLK, d = 7 (IPSC 0), 6 (IPSC 1), 5 [A-I2C2]
  const unsigned d = psc_ == 0 ? 7 : psc_ == 1 ? 6 : 5;
  const double clocks = double(psc_ + 1) * double(clkl_ + d + clkh_ + d);
  const double hz = sysclk_hz_ > 0 ? sysclk_hz_ : 10e6;
  return std::max<uint64_t>(1, uint64_t(clocks * double(kPsPerS) / hz + 0.5));
}

double I2c::scl_hz() const { return double(kPsPerS) / double(bit_ps()); }

void I2c::note(const std::string& what, const std::string& detail) {
  if (on_event) on_event(what, detail);
}

// ---------------------------------------------------------------- bus access
uint16_t I2c::read(uint32_t off, const BusCtx& c) {
  switch (off) {
    case kOAR: return oar_;
    case kIER: return ier_;
    case kSTR: return str_;
    case kCLKL: return clkl_;
    case kCLKH: return clkh_;
    case kCNT: return cnt_;
    case kDRR: {
      if (c.debug) return fifo_on() ? (rxf_.empty() ? drr_ : rxf_.front()) : drr_;
      if (fifo_on()) {
        if (!rxf_.empty()) { drr_ = rxf_.front(); rxf_.pop_front(); }
      } else {
        str_ &= uint16_t(~kRRDY);
      }
      const uint16_t v = drr_;
      room_freed();
      update_irqs();
      return v;
    }
    case kSAR: return sar_;
    case kDXR: return dxr_;
    case kMDR: return mdr_;
    case kISRC: {
      if (c.debug) return isrc_;
      // Reading ISRC gives the highest-priority pending code and clears it; ARBL, NACK and SCD
      // flags are cleared too (driverlib I2C_getInterruptSource). The next pending code
      // raises the interrupt again [A-I2C5].
      const uint8_t code = isrc_;
      if (code) {
        pending_ &= uint8_t(~(1u << code));
        if (code == 1 || code == 2 || code == 6) {
          str_ &= uint16_t(~kCodeFlag[code]);
          prev_req_ &= uint8_t(~(1u << code));
        }
      }
      isrc_ = 0;
      load_code(true);
      update_irqs();
      return code;
    }
    case kEMDR: return emdr_;
    case kPSC: return psc_;
    case kFFTX: return uint16_t((ffTx_ & ~0x1F00) | (std::min<size_t>(txf_.size(), 16) << 8));
    case kFFRX: return uint16_t((ffRx_ & ~0x1F00) | (std::min<size_t>(rxf_.size(), 16) << 8));
    default: return 0;
  }
}

void I2c::write(uint32_t off, uint16_t v, const BusCtx& c) {
  switch (off) {
    case kOAR: oar_ = uint16_t(v & 0x3FF); break;
    case kIER: ier_ = uint16_t(v & 0x7F); break;
    case kSTR: {
      // Write 1 to clear: ARBL, NACK, ARDY, RRDY, SCD, BYTESENT (F2838x), NACKSNT, SDIR
      // (driverlib I2C_clearStatus); the other bits are cleared by the hardware [A-I2C4].
      uint16_t clr = kARBL | kNACK | kARDY | kRRDY | kSCD | kNACKSNT | kSDIR | kAAS;
      if (f2838x_) clr |= kBYTESENT;
      str_ &= uint16_t(~(v & clr));
      if (v & kRRDY) room_freed();
      break;
    }
    case kCLKL: clkl_ = v; break;
    case kCLKH: clkh_ = v; break;
    case kCNT: cnt_ = v; break;
    case kSAR: sar_ = uint16_t(v & 0x3FF); break;
    case kDXR: {
      dxr_ = uint16_t(v & 0xFF);
      if (c.debug) break;
      if (fifo_on()) {
        if ((ffTx_ & 0x2000) && txf_.size() < 16) txf_.push_back(uint8_t(dxr_));
        ffTx_ &= uint16_t(~0x0080);   // FIFO level changed: re-evaluate the flag
      } else {
        dxr_full_ = true;
        str_ &= uint16_t(~kXRDY);
      }
      if (st_ == St::Stalled && !stall_rx_) begin_data();   // the controller was holding SCL
      break;
    }
    case kMDR: write_mdr(v); break;
    case kISRC: break;   // INTCODE read only; write zeros
    case kEMDR: emdr_ = uint16_t(v & (f2838x_ ? 0x3 : 0x1)); break;
    case kPSC: psc_ = uint16_t(v & 0xFF); break;
    case kFFTX: {
      if (v & 0x0040) { ffTx_ &= uint16_t(~0x0080); int2_level_ = false; }   // TXFFINTCLR: a flag set again is a new edge
      ffTx_ = uint16_t((ffTx_ & 0x0080) | (v & 0x603F));
      if (!(ffTx_ & 0x2000)) txf_.clear();          // TXFFRST = 0: FIFO held empty
      break;
    }
    case kFFRX: {
      if (v & 0x0040) { ffRx_ &= uint16_t(~0x0080); int2_level_ = false; }   // RXFFINTCLR
      ffRx_ = uint16_t((ffRx_ & 0x0080) | (v & 0x203F));
      if (!(ffRx_ & 0x2000)) rxf_.clear();          // RXFFRST = 0
      break;
    }
    default: break;
  }
  update_irqs();
}

void I2c::write_mdr(uint16_t v) {
  const bool was_reset = in_reset();
  mdr_ = uint16_t(v & 0xEFFF);
  if (in_reset()) {
    if (!was_reset) {
      // IRS = 0: the module is held in reset, I2CSTR to its reset value, transfer abandoned [A-I2C1]
      if (target_selected_ || (str_ & kBB)) {
        I2cXfer x;
        x.op = I2cXfer::Op::Stop;
        bus(x);
      }
      str_ = kXSMT | kXRDY;
      isrc_ = 0; pending_ = 0; prev_req_ = 0;
      dxr_full_ = false;
      st_ = St::Idle; left_ps_ = 0; rsr_full_ = false; stall_rx_ = false;
    }
    mdr_ &= uint16_t(~(kSTT | kSTP));
    return;
  }
  if (mdr_ & (kFDF | kSTB)) note("i2c_not_modelled", mdr_ & kFDF ? "free data format (FDF)" : "START byte (STB)");
  if ((mdr_ & kSTT) && !(mdr_ & kMST)) {
    note("i2c_not_modelled", "target (slave) mode");
    mdr_ &= uint16_t(~kSTT);
    return;
  }
  if ((mdr_ & kSTT) && (st_ == St::Idle || st_ == St::Held)) { begin_start(); return; }
  if ((mdr_ & kSTP) && st_ == St::Held) begin_stop();
}

// ---------------------------------------------------------------- transfer
void I2c::bus(I2cXfer& x) {
  x.scl_hz = scl_hz();
  x.t_ps = now_ps_;
  if (dlb_) {
    // Digital loopback: the module is its own target; every phase is acknowledged and the
    // transmitted bytes come back into DRR / the RX FIFO [A-I2C6]
    x.ack = true;
    return;
  }
  if (on_bus) on_bus(x);
  else if (x.op == I2cXfer::Op::Read) x.data = 0xFF;
  else x.ack = false;
}

void I2c::begin_start() {
  if (mdr_ & kXA) note("i2c_not_modelled", "10-bit addressing (XA): the low 7 address bits are used");
  if ((mdr_ & 0x7) != 0) note("i2c_not_modelled", "bit count BC != 8: whole bytes on the bus");
  xfer_read_ = !(mdr_ & kTRX);
  remaining_ = cnt_ ? cnt_ : 0x10000u;
  dlb_ = mdr_ & kDLB;
  mdr_ &= uint16_t(~kSTT);                  // STT clears once the START is generated
  str_ |= kBB;
  str_ &= uint16_t(~kARDY);                 // new register values in use [A-I2C4]
  st_ = St::Start;
  left_ps_ = kStartBits * bit_ps();
}

bool I2c::tx_available() const { return fifo_on() ? !txf_.empty() : dxr_full_; }

uint8_t I2c::take_tx() {
  uint8_t b;
  if (fifo_on()) {
    b = txf_.front();
    txf_.pop_front();
    ffTx_ &= uint16_t(~0x0080);
  } else {
    b = uint8_t(dxr_);
    dxr_full_ = false;
    str_ |= kXRDY;                          // DXR copied into XSR: room for the next byte
  }
  return b;
}

bool I2c::rx_room() const {
  if (fifo_on()) return (ffRx_ & 0x2000) ? rxf_.size() < 16 : true;
  return !(str_ & kRRDY);
}

void I2c::put_rx(uint8_t b) {
  if (fifo_on()) {
    if (ffRx_ & 0x2000) rxf_.push_back(b);   // RX FIFO in reset: the byte is lost
    ffRx_ &= uint16_t(~0x0080);
  } else {
    drr_ = b;
    str_ |= kRRDY;
  }
}

void I2c::begin_data() {
  stall_rx_ = false;
  if (!xfer_read_) {
    if (!tx_available()) {
      // nothing to send: the controller holds SCL low until DXR is written (XSMT = 0) [A-I2C7]
      str_ &= uint16_t(~kXSMT);
      st_ = St::Stalled;
      return;
    }
    str_ |= kXSMT;
    xsr_ = take_tx();
  } else {
    // receiver: NACK on the last byte of a non-repeat transfer with STP, on any byte after
    // STP in repeat mode, and on the byte after NACKMOD was set [A-I2C8]
    cur_ack_ = true;
    if (mdr_ & kNACKMOD) { cur_ack_ = false; mdr_ &= uint16_t(~kNACKMOD); }
    if (mdr_ & kRM) { if (mdr_ & kSTP) cur_ack_ = false; }
    else if (remaining_ == 1 && (mdr_ & kSTP)) cur_ack_ = false;
  }
  st_ = St::Data;
  left_ps_ = kDataBits * bit_ps();
}

void I2c::begin_stop() {
  st_ = St::Stop;
  left_ps_ = kStopBits * bit_ps();
}

void I2c::end_phase() {
  switch (st_) {
    case St::Start: {
      I2cXfer x;
      x.op = I2cXfer::Op::Start;
      x.addr = uint8_t(sar_ & 0x7F);
      x.read = xfer_read_;
      bus(x);
      if (x.arb_lost) {
        // another controller won the bus: ARBL, the module becomes a target (MST = 0) [A-I2C9]
        str_ |= kARBL;
        mdr_ &= uint16_t(~(kMST | kSTP));
        st_ = St::Idle;
        target_selected_ = false;
        return;
      }
      target_selected_ = x.ack;
      if (!x.ack) {
        str_ |= kNACK | kARDY;
        if (mdr_ & kSTP) begin_stop(); else st_ = St::Held;
        return;
      }
      begin_data();
      return;
    }
    case St::Data: {
      if (!xfer_read_) {
        I2cXfer x;
        x.op = I2cXfer::Op::Write;
        x.data = xsr_;
        bus(x);
        if (f2838x_) str_ |= kBYTESENT;
        if (dlb_) {   // loopback: the byte comes back into the receiver
          if (rx_room()) put_rx(xsr_);
          else { rsr_ = xsr_; rsr_full_ = true; str_ |= kRSFULL; stall_rx_ = true; st_ = St::Stalled; return; }
        }
        if (!x.ack) {
          // NACK from the target: the transfer stops; STOP if STP is set, else the bus stays
          // held until software sets STP or STT [A-I2C10]
          str_ |= kNACK | kARDY;
          if (mdr_ & kSTP) begin_stop(); else st_ = St::Held;
          return;
        }
        finish_byte();
        return;
      }
      I2cXfer x;
      x.op = I2cXfer::Op::Read;
      x.ack = cur_ack_;
      bus(x);
      if (dlb_) x.data = 0xFF;
      if (!cur_ack_) str_ |= kNACKSNT;
      if (rx_room()) {
        put_rx(x.data);
        finish_byte();
      } else {
        // DRR (or the RX FIFO) still full: the byte waits in the shift register, SCL held [A-I2C7]
        rsr_ = x.data;
        rsr_full_ = true;
        str_ |= kRSFULL;
        stall_rx_ = true;
        st_ = St::Stalled;
      }
      return;
    }
    case St::Stop: {
      I2cXfer x;
      x.op = I2cXfer::Op::Stop;
      bus(x);
      target_selected_ = false;
      str_ &= uint16_t(~kBB);
      str_ |= kSCD;
      mdr_ &= uint16_t(~(kSTP | kMST));     // STP and MST clear after the STOP
      st_ = St::Idle;
      return;
    }
    default: return;
  }
}

void I2c::finish_byte() {
  if (!(mdr_ & kRM)) {
    if (remaining_ > 0) --remaining_;
    if (remaining_ == 0) {
      str_ |= kARDY;                         // I2CCNT bytes done [A-I2C4]
      if (mdr_ & kSTP) begin_stop();
      else if (mdr_ & kSTT) begin_start();   // repeated START requested during the transfer
      else st_ = St::Held;
      return;
    }
    begin_data();
    return;
  }
  if (!xfer_read_) str_ |= kARDY;           // repeat mode: after each transmitted byte
  if (mdr_ & kSTP) begin_stop();
  else begin_data();
}

// DRR read / RX FIFO popped: a byte waiting in the shift register moves in, the transfer goes on
void I2c::room_freed() {
  if (!rsr_full_ || !rx_room()) return;
  put_rx(rsr_);
  rsr_full_ = false;
  str_ &= uint16_t(~kRSFULL);
  if (st_ == St::Stalled && stall_rx_) {
    stall_rx_ = false;
    st_ = St::Data;   // finish_byte decides what comes next
    finish_byte();
  }
}

// ---------------------------------------------------------------- time
void I2c::advance(uint64_t ps) {
  while (ps > 0) {
    const bool running = st_ == St::Start || st_ == St::Data || st_ == St::Stop;
    if (!running) { now_ps_ += ps; break; }
    if (left_ps_ > ps) { left_ps_ -= ps; now_ps_ += ps; break; }
    ps -= left_ps_;
    now_ps_ += left_ps_;
    left_ps_ = 0;
    end_phase();
    update_irqs();
  }
}

uint64_t I2c::ps_to_event() const {
  if (st_ == St::Start || st_ == St::Data || st_ == St::Stop) return std::max<uint64_t>(1, left_ps_);
  return ~uint64_t(0);
}

// ---------------------------------------------------------------- interrupts
// I2CINTx1: an enabled flag that rises becomes pending; I2CISRC holds the highest-priority
// pending code (1 ARBL .. 7 AAS) until it is read; the line pulses when a code is loaded [A-I2C5].
void I2c::load_code(bool pulse) {
  if (isrc_ || !pending_) return;
  for (uint8_t k = 1; k <= 7; ++k)
    if (pending_ & (1u << k)) { isrc_ = k; break; }
  if (pulse && on_int1) on_int1();
}

void I2c::update_irqs() {
  uint8_t req = 0;
  for (uint8_t k = 1; k <= 7; ++k)
    if ((str_ & kCodeFlag[k]) && (ier_ & kCodeIer[k])) req |= uint8_t(1u << k);
  pending_ |= uint8_t(req & ~prev_req_);
  pending_ &= req;                          // a cleared or disabled flag is no longer pending
  prev_req_ = req;
  if (isrc_ && !(pending_ & (1u << isrc_))) isrc_ = 0;   // its flag went away before the read
  const bool had = isrc_ != 0;
  load_code(false);
  if (!had && isrc_ && on_int1) on_int1();
  // I2CINTx2 (FIFO): TXFFINT when TXFFST <= TXFFIL, RXFFINT when RXFFST >= RXFFIL
  bool l2 = false;
  if (fifo_on()) {
    if ((ffTx_ & 0x2000) && txf_.size() <= unsigned(ffTx_ & 0x1F)) ffTx_ |= 0x0080;
    if ((ffRx_ & 0x2000) && (ffRx_ & 0x1F) != 0 && rxf_.size() >= unsigned(ffRx_ & 0x1F)) ffRx_ |= 0x0080;
    l2 = ((ffTx_ & 0x0080) && (ffTx_ & 0x0020)) || ((ffRx_ & 0x0080) && (ffRx_ & 0x0020));
  }
  if (l2 && !int2_level_ && on_int2) on_int2();
  int2_level_ = l2;
}

}  // namespace dt::soc::c2000
