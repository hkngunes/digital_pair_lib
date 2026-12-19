// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/uart/uart_core.hpp"

#include <cmath>
#include <cstdio>

namespace dt::soc::tm4c123::uart {

using dt::obs::Level;
using dt::serial::SerialFrame;

namespace {
// IFLS encodings 0..4 -> 1/8, 1/4, 1/2, 3/4, 7/8 of 16 entries (MEM).
constexpr unsigned kLevels[5] = {2, 4, 8, 12, 14};
}  // namespace

Core::Core(const Config& cfg) : cfg_(cfg), sysclk_hz_(cfg.sysclk_hz), pub_("uart" + std::to_string(cfg.index)) {}

std::string Core::hex(uint32_t v, int digits) {
  char b[16];
  std::snprintf(b, sizeof b, "0x%0*X", digits, v);
  return b;
}

void Core::emit(Ps t, const std::string& type, std::map<std::string, std::string> d, Level l) {
  if (pub_.enabled(l)) pub_.emit(to_s(t), type, std::move(d), l);
}

// ---------------------------------------------------------------------------------
void Core::reset(Ps now) {
  rsr_ = ilpr_ = ibrd_ = fbrd_ = lcrh_ = im_ = ris_ = dmactl_ = addr9_ = cc_ = 0;
  ctl_ = RESET_CTL;
  ifls_ = RESET_IFLS;
  amask9_ = RESET_9BITAMASK;
  lat_ibrd_ = lat_fbrd_ = 0;
  tx_fifo_.clear();
  rx_fifo_.clear();
  tx_active_ = brk_active_ = pending_oe_ = addr_matched_ = false;
  rt_deadline_ = kNever;
  emit(now, "reset", {});
  update_outputs(now);
}

void Core::set_sysclk_hz(double hz, Ps now) {
  if (hz == sysclk_hz_) return;
  sysclk_hz_ = hz;
  if (cc_ != CC_PIOSC) emit(now, "clock_change", {{"sysclk_hz", std::to_string(hz)}, {"baud", std::to_string(baud())}});
  try_start_tx(now);
}

void Core::set_piosc_hz(double hz, Ps now) {
  if (hz == piosc_hz_) return;
  piosc_hz_ = hz;
  if (cc_ == CC_PIOSC) emit(now, "clock_change", {{"piosc_hz", std::to_string(hz)}, {"baud", std::to_string(baud())}});
  try_start_tx(now);
}

double Core::uart_clk_hz() const { return cc_ == CC_PIOSC ? piosc_hz_ : sysclk_hz_; }

double Core::bit_time_s() const {
  const double clk = uart_clk_hz();
  if (clk <= 0 || lat_ibrd_ == 0) return 0.0;  // IBRD = 0 is not a valid divisor [U-2]
  const double clkdiv = (ctl_ & CTL_HSE) ? 8.0 : 16.0;
  // BRD = UARTSysClk / (ClkDiv * Baud) = IBRD + FBRD/64  (MEM, ch. 14.3.2)
  return clkdiv * (64.0 * lat_ibrd_ + lat_fbrd_) / (64.0 * clk);
}

unsigned Core::tx_level() const {
  const unsigned s = ifls_ & 7;
  return kLevels[s < 5 ? s : 4];
}
unsigned Core::rx_level() const {
  const unsigned s = (ifls_ >> 3) & 7;
  return kLevels[s < 5 ? s : 4];
}

bool Core::rx_enabled() const { return (ctl_ & CTL_UARTEN) && (ctl_ & CTL_RXE); }
bool Core::slot_sampled() const { return (lcrh_ & LCRH_PEN) || (addr9_ & BIT9_EN); }

// ---------------------------------------------------------------------------------
bool Core::has_register(uint32_t off) const {
  switch (off) {
    case DR: case RSR_ECR: case FR: case ILPR: case IBRD: case FBRD: case LCRH: case CTL: case IFLS:
    case IM: case RIS: case MIS: case ICR: case DMACTL: case BIT9ADDR: case BIT9AMASK: case PP: case CC:
    case PERIPHID4: case PERIPHID5: case PERIPHID6: case PERIPHID7: case PERIPHID0: case PERIPHID1:
    case PERIPHID2: case PERIPHID3: case PCELLID0: case PCELLID1: case PCELLID2: case PCELLID3:
      return true;
    default:
      return false;
  }
}

uint32_t Core::peek(uint32_t off) const {
  switch (off) {
    case DR: return rx_fifo_.empty() ? 0 : rx_fifo_.front();
    case RSR_ECR: return rsr_;
    case FR: {
      uint32_t v = 0;
      if (cfg_.flow_control && cts_) v |= FR_CTS;
      if (tx_active_ || !tx_fifo_.empty()) v |= FR_BUSY;
      if (rx_fifo_.empty()) v |= FR_RXFE;
      if (tx_fifo_.size() >= depth()) v |= FR_TXFF;
      if (rx_fifo_.size() >= depth()) v |= FR_RXFF;
      if (tx_fifo_.empty()) v |= FR_TXFE;
      return v;
    }
    case ILPR: return ilpr_;
    case IBRD: return ibrd_;
    case FBRD: return fbrd_;
    case LCRH: return lcrh_;
    case CTL: return ctl_;
    case IFLS: return ifls_;
    case IM: return im_;
    case RIS: return ris_;
    case MIS: return ris_ & im_;
    case ICR: return 0;
    case DMACTL: return dmactl_;
    case BIT9ADDR: return addr9_;
    case BIT9AMASK: return amask9_;
    case PP: return cfg_.pp;
    case CC: return cc_;
    case PERIPHID0: return kPeriphId[0];
    case PERIPHID1: return kPeriphId[1];
    case PERIPHID2: return kPeriphId[2];
    case PERIPHID3: return kPeriphId[3];
    case PERIPHID4: return kPeriphId[4];
    case PERIPHID5: return kPeriphId[5];
    case PERIPHID6: return kPeriphId[6];
    case PERIPHID7: return kPeriphId[7];
    case PCELLID0: return kPCellId[0];
    case PCELLID1: return kPCellId[1];
    case PCELLID2: return kPCellId[2];
    case PCELLID3: return kPCellId[3];
    default: return 0;
  }
}

uint32_t Core::read(uint32_t off, Ps now) {
  advance(now);
  if (off != DR) return peek(off);
  if (rx_fifo_.empty()) {  // reading an empty FIFO returns 0 [U-6]
    emit(now, "rx_underflow", {}, Level::Debug);
    return 0;
  }
  const uint16_t e = rx_fifo_.front();
  rx_fifo_.pop_front();
  // RSR holds FE/PE/BE of the character just read; OE is sticky until ECR (MEM).
  rsr_ = (rsr_ & RSR_OE) | ((e >> 8) & (RSR_FE | RSR_PE | RSR_BE));
  // RX interrupt is cleared by reading until the FIFO is below the trigger level (MEM).
  if (!(lcrh_ & LCRH_FEN) || rx_fifo_.size() < rx_level()) ris_ &= ~INT_RX;
  if (rx_fifo_.empty()) {  // time-out interrupt clears when the FIFO is emptied (MEM)
    ris_ &= ~INT_RT;
    rt_deadline_ = kNever;
  }
  update_outputs(now);
  return e;
}

void Core::write(uint32_t off, uint32_t v, Ps now) {
  advance(now);
  if (pub_.enabled(Level::Debug) && off != DR)
    emit(now, "register_write", {{"offset", hex(off, 3)}, {"value", hex(v, 8)}}, Level::Debug);
  const bool cfg_reg = off == IBRD || off == FBRD || off == ILPR || off == CC;
  if (cfg_reg && enabled())
    emit(now, "config_while_enabled", {{"offset", hex(off, 3)},
         {"doc", "DS 14.4: clear UARTEN before changing the configuration"}}, Level::Warn);
  switch (off) {
    case DR: {
      const uint8_t c = static_cast<uint8_t>(v & 0xFF);
      if (tx_fifo_.size() >= depth()) {  // write to a full FIFO is lost [U-8]
        emit(now, "tx_overflow", {{"value", hex(c)}}, Level::Warn);
        break;
      }
      tx_fifo_.push_back(c);
      if (ctl_ & CTL_EOT) ris_ &= ~INT_TX;
      else if (!(lcrh_ & LCRH_FEN) || tx_fifo_.size() > tx_level()) ris_ &= ~INT_TX;
      try_start_tx(now);
      break;
    }
    case RSR_ECR: rsr_ = 0; break;                     // any write clears (MEM)
    case ILPR: ilpr_ = v & 0xFF; break;
    case IBRD: ibrd_ = v & 0xFFFF; break;
    case FBRD: fbrd_ = v & 0x3F; break;
    case LCRH: write_lcrh(v & 0xFF, now); break;
    case CTL: write_ctl(v & CTL_WRITE_MASK, now); break;
    case IFLS: ifls_ = v & 0x3F; break;
    case IM: im_ = v & INT_ALL; break;
    case ICR: ris_ &= ~(v & INT_ALL); break;
    case DMACTL: dmactl_ = v & 7; break;
    case BIT9ADDR:
      if (cfg_.pp & PP_NB) addr9_ = v & (BIT9_EN | BIT9_ADDR_MASK);
      break;
    case BIT9AMASK:
      if (cfg_.pp & PP_NB) amask9_ = v & 0xFF;
      break;
    case CC: {
      const uint32_t cs = v & 0xF;
      if (cs != CC_SYSCLK && cs != CC_PIOSC)
        emit(now, "reserved_value", {{"register", "UARTCC"}, {"value", hex(cs, 1)}}, Level::Warn);
      cc_ = cs;
      break;
    }
    default: break;  // read-only (FR, RIS, MIS, PP, IDs): write ignored
  }
  update_outputs(now);
}

void Core::write_lcrh(uint32_t v, Ps now) {
  const uint32_t old = lcrh_;
  if (enabled() && ((old ^ v) & ~LCRH_BRK))
    emit(now, "config_while_enabled", {{"offset", hex(LCRH, 3)},
         {"doc", "DS 14.4: clear UARTEN before changing the configuration"}}, Level::Warn);
  lcrh_ = v;
  // An LCRH write latches IBRD/FBRD into the baud generator (MEM, ch. 14.3.2).
  const bool div_changed = lat_ibrd_ != ibrd_ || lat_fbrd_ != fbrd_;
  lat_ibrd_ = ibrd_;
  lat_fbrd_ = fbrd_;
  if (div_changed || ((old ^ v) & ~LCRH_BRK)) {
    if (bit_time_s() <= 0)
      emit(now, "invalid_baud", {{"ibrd", std::to_string(lat_ibrd_)}, {"fbrd", std::to_string(lat_fbrd_)}}, Level::Warn);
    else {
      const char par = !(v & LCRH_PEN) ? 'N' : (v & LCRH_SPS) ? ((v & LCRH_EPS) ? 'S' : 'M') : ((v & LCRH_EPS) ? 'E' : 'O');
      char fmt[8];
      std::snprintf(fmt, sizeof fmt, "%u%c%u", word_bits(), par, (v & LCRH_STP2) ? 2u : 1u);
      emit(now, "line_config", {{"baud", std::to_string(baud())}, {"format", fmt},
                                {"fifo", (v & LCRH_FEN) ? "on" : "off"}});
    }
  }
  // Clearing FEN flushes the transmit FIFO (MEM, ch. 14.4 step 3). RX kept [U-9].
  if ((old & LCRH_FEN) && !(v & LCRH_FEN) && !tx_fifo_.empty()) {
    emit(now, "tx_fifo_flush", {{"dropped", std::to_string(tx_fifo_.size())}}, Level::Debug);
    tx_fifo_.clear();
  }
  // Break: the line goes low after the current character (MEM).
  if (!(old & LCRH_BRK) && (v & LCRH_BRK) && !tx_active_ && !brk_active_) {
    brk_active_ = true;
    brk_start_ = now;
    SerialFrame b = dt::serial::make_break(0.0, bit_time_s() > 0 ? 1.0 / bit_time_s() : 1.0);
    if (on_tx_start) on_tx_start(b, now);
    emit(now, "break_start", {});
  } else if ((old & LCRH_BRK) && !(v & LCRH_BRK) && brk_active_) {
    brk_active_ = false;
    const double bt = bit_time_s();
    SerialFrame b = dt::serial::make_break(to_s(now - brk_start_), bt > 0 ? 1.0 / bt : 1.0);
    emit(now, "break_end", {{"duration_s", std::to_string(b.break_s)}});
    if (ctl_ & CTL_LBE) { if (rx_enabled()) deliver_rx(sample(b), now); }
    else if (on_tx_frame) on_tx_frame(b, now);
  }
  try_start_tx(now);
}

void Core::write_ctl(uint32_t v, Ps now) {
  const uint32_t old = ctl_;
  constexpr uint32_t kCfgBits = CTL_SIREN | CTL_SIRLP | CTL_SMART | CTL_EOT | CTL_HSE | CTL_LBE;
  if ((old & CTL_UARTEN) && (v & CTL_UARTEN) && ((old ^ v) & kCfgBits))
    emit(now, "config_while_enabled", {{"offset", hex(CTL, 3)},
         {"doc", "DS 14.4: clear UARTEN before changing the configuration"}}, Level::Warn);
  ctl_ = v;
  if ((old & CTL_UARTEN) && !(v & CTL_UARTEN) && tx_active_)
    emit(now, "disable_mid_char", {{"doc", "current character completes, then the UART stops"}}, Level::Debug);
  if ((v & CTL_SMART) && !(old & CTL_SMART))
    emit(now, "unsupported_feature", {{"feature", "ISO 7816 smart card (SMART)"}}, Level::Warn);
  if ((v & CTL_SIREN) && !(old & CTL_SIREN))
    emit(now, "unsupported_feature", {{"feature", "IrDA SIR: treated as a normal UART at frame level"}}, Level::Info);
  if ((v & (CTL_RTSEN | CTL_CTSEN | CTL_RTS)) && !cfg_.flow_control && !(old & (CTL_RTSEN | CTL_CTSEN | CTL_RTS)))
    emit(now, "no_flow_control_pins", {{"doc", "only UART1 has U1RTS/U1CTS on TM4C123GH6PM"}}, Level::Info);
  if ((v ^ old) & (CTL_UARTEN | CTL_TXE | CTL_RXE))
    emit(now, "enable", {{"uarten", (v & CTL_UARTEN) ? "1" : "0"}, {"txe", (v & CTL_TXE) ? "1" : "0"},
                         {"rxe", (v & CTL_RXE) ? "1" : "0"}, {"baud", std::to_string(baud())}});
  try_start_tx(now);
}

// ---------------------------------------------------------------------------------
SerialFrame Core::build_tx_frame(uint8_t data) const {
  SerialFrame f;
  f.data_bits = static_cast<uint8_t>(word_bits());
  f.data = static_cast<uint16_t>(data & ((1u << f.data_bits) - 1));
  f.has_parity = lcrh_ & LCRH_PEN;
  if (f.has_parity) {
    char mode;
    if (lcrh_ & LCRH_SPS) mode = (lcrh_ & LCRH_EPS) ? 'S' : 'M';   // stick parity (MEM)
    else mode = (lcrh_ & LCRH_EPS) ? 'E' : 'O';
    f.parity_bit = dt::serial::parity_for(f.data, f.data_bits, mode);
  }
  f.stop_bits = (lcrh_ & LCRH_STP2) ? 2 : 1;
  f.bit_time_s = bit_time_s();
  return f;
}

void Core::try_start_tx(Ps now) {
  if (tx_active_ || brk_active_ || tx_fifo_.empty()) return;
  if (!(ctl_ & CTL_UARTEN) || !(ctl_ & CTL_TXE)) return;
  if (cfg_.flow_control && (ctl_ & CTL_CTSEN) && !cts_) return;
  if (bit_time_s() <= 0) return;
  const size_t before = tx_fifo_.size();
  const uint8_t c = tx_fifo_.front();
  tx_fifo_.pop_front();
  tx_frame_ = build_tx_frame(c);
  tx_active_ = true;
  tx_end_ = now + to_ps(tx_frame_.duration_s());
  // TX interrupt (non-EOT): FIFO passes through the trigger level, or the
  // one-character holding register becomes empty (MEM, ch. 14.3.7).
  if (!(ctl_ & CTL_EOT)) {
    if (!(lcrh_ & LCRH_FEN)) ris_ |= INT_TX;
    else if (before > tx_level() && tx_fifo_.size() <= tx_level()) ris_ |= INT_TX;
  }
  if (on_tx_start) on_tx_start(tx_frame_, now);
}

void Core::finish_tx(Ps end) {
  tx_active_ = false;
  const SerialFrame f = tx_frame_;
  emit(end, "tx_byte", {{"value", hex(f.data)}, {"char", (f.data >= 32 && f.data < 127) ? std::string(1, char(f.data)) : ""}});
  if (ctl_ & CTL_LBE) { if (rx_enabled()) deliver_rx(sample(f), end); }  // loopback: TX feeds RX internally [U-11]
  else if (on_tx_frame) on_tx_frame(f, end);
  if ((ctl_ & CTL_EOT) && tx_fifo_.empty()) ris_ |= INT_TX;  // all bits incl. stop sent (MEM)
  if (lcrh_ & LCRH_BRK) {
    brk_active_ = true;
    brk_start_ = end;
    SerialFrame b = dt::serial::make_break(0.0, 1.0 / f.bit_time_s);
    if (on_tx_start) on_tx_start(b, end);
    emit(end, "break_start", {});
    return;
  }
  try_start_tx(end);
}

// ---------------------------------------------------------------------------------
RxSample Core::sample(const SerialFrame& f) const {
  RxSample s;
  const double tr = bit_time_s();
  if (tr <= 0) { s.start_ok = false; return s; }
  // Mid-bit sampling of the sender's waveform with this receiver's bit period.
  const unsigned wl = word_bits();
  s.start_ok = !f.level_at(0.5 * tr);
  bool any_one = !s.start_ok;
  for (unsigned i = 0; i < wl; ++i)
    if (f.level_at((1.5 + i) * tr)) { s.data |= static_cast<uint16_t>(1u << i); any_one = true; }
  unsigned k = 1 + wl;
  if (slot_sampled()) { s.slot = f.level_at((k + 0.5) * tr); any_one |= s.slot; ++k; }
  s.stop = f.level_at((k + 0.5) * tr);
  any_one |= s.stop;
  s.all_zero = !any_one;
  return s;
}

void Core::receive_frame(const SerialFrame& f, Ps now) {
  advance(now);
  if (ctl_ & CTL_LBE) {  // in loopback the RX pin is not used [U-11]
    emit(now, "rx_ignored", {{"reason", "loopback"}}, Level::Debug);
    return;
  }
  if (!rx_enabled()) {
    emit(now, "rx_ignored", {{"reason", "receiver disabled"}}, Level::Debug);
    return;
  }
  // Baud-rate mismatch information for the log (the sampling itself decides the result).
  const double tr = bit_time_s();
  if (tr > 0 && !f.is_break && f.bit_time_s > 0) {
    const double err = (f.bit_time_s - tr) / tr;
    if (std::fabs(err) > 0.02)
      emit(now, "baud_mismatch", {{"rx_baud", std::to_string(1.0 / tr)}, {"line_baud", std::to_string(1.0 / f.bit_time_s)}},
           Level::Warn);
  }
  deliver_rx(sample(f), now);
  update_outputs(now);
}

void Core::receive_sampled(const RxSample& s, Ps now) {
  advance(now);
  if (!rx_enabled() || (ctl_ & CTL_LBE)) return;
  deliver_rx(s, now);
  update_outputs(now);
}

void Core::deliver_rx(const RxSample& s, Ps now) {
  if (!s.start_ok) {  // start bit not low at its middle: noise, ignored (MEM)
    emit(now, "rx_false_start", {}, Level::Debug);
    return;
  }
  const unsigned wl = word_bits();
  uint16_t entry = s.data & ((1u << wl) - 1) & 0xFF;
  uint32_t err = 0;
  if (s.all_zero) {
    err = DR_BE | DR_FE;  // break: 0 character with BE (and FE) [U-3]
    entry = 0;
  } else {
    if (!s.stop) err |= DR_FE;
    if ((lcrh_ & LCRH_PEN) && !(addr9_ & BIT9_EN)) {
      bool expect;
      if (lcrh_ & LCRH_SPS) expect = !(lcrh_ & LCRH_EPS);
      else expect = dt::serial::parity_for(entry, wl, (lcrh_ & LCRH_EPS) ? 'E' : 'O');
      if (s.slot != expect) err |= DR_PE;
    }
  }
  // 9-bit (multi-drop) mode: slot = address qualifier (MEM; details [U-12]).
  if ((addr9_ & BIT9_EN) && !(err & DR_BE)) {
    if (s.slot) {
      const uint32_t m = amask9_ & 0xFF;
      addr_matched_ = ((entry ^ (addr9_ & BIT9_ADDR_MASK)) & m) == 0;
      emit(now, "rx_9bit_address", {{"value", hex(entry)}, {"match", addr_matched_ ? "1" : "0"}}, Level::Debug);
      if (!addr_matched_) return;
      ris_ |= INT_9BIT;
    } else if (!addr_matched_) {
      emit(now, "rx_9bit_dropped", {{"value", hex(entry)}}, Level::Debug);
      return;
    }
  }
  if (err & DR_FE) ris_ |= INT_FE;
  if (err & DR_PE) ris_ |= INT_PE;
  if (err & DR_BE) ris_ |= INT_BE;
  if (err) {
    emit(now, (err & DR_BE) ? "break_rx" : "rx_error",
         {{"value", hex(entry)}, {"fe", (err & DR_FE) ? "1" : "0"}, {"pe", (err & DR_PE) ? "1" : "0"},
          {"be", (err & DR_BE) ? "1" : "0"}}, Level::Warn);
  } else {
    emit(now, "rx_byte", {{"value", hex(entry)}, {"char", (entry >= 32 && entry < 127) ? std::string(1, char(entry)) : ""}});
  }
  push_rx(static_cast<uint16_t>(entry | err), now);
}

void Core::push_rx(uint16_t entry, Ps now) {
  if (rx_fifo_.size() >= depth()) {
    // Overrun: character lost, OE set at once in RSR and RIS (MEM); flagged on the
    // next stored character too [U-5].
    rsr_ |= RSR_OE;
    ris_ |= INT_OE;
    pending_oe_ = true;
    emit(now, "rx_overrun", {{"lost", hex(entry & 0xFF)}}, Level::Warn);
  } else {
    if (pending_oe_) { entry |= DR_OE; pending_oe_ = false; }
    rx_fifo_.push_back(entry);
    // RX interrupt: FIFO at/above trigger level, or one character with FIFOs off [U-1].
    if (!(lcrh_ & LCRH_FEN) || rx_fifo_.size() >= rx_level()) ris_ |= INT_RX;
  }
  const double tr = bit_time_s();
  rt_deadline_ = tr > 0 ? now + to_ps(cfg_.rx_timeout_bits * tr) : kNever;
}

void Core::set_cts(bool asserted, Ps now) {
  advance(now);
  if (asserted == cts_) return;
  cts_ = asserted;
  if (cfg_.flow_control) {
    ris_ |= INT_CTS;
    emit(now, "cts_change", {{"asserted", asserted ? "1" : "0"}}, Level::Debug);
  }
  try_start_tx(now);
  update_outputs(now);
}

// ---------------------------------------------------------------------------------
Ps Core::next_deadline() const {
  Ps d = kNever;
  if (tx_active_) d = tx_end_;
  if (rt_deadline_ < d) d = rt_deadline_;
  return d;
}

void Core::advance(Ps now) {
  bool changed = false;
  while (true) {
    const Ps d = next_deadline();
    if (d > now) break;
    changed = true;
    if (tx_active_ && tx_end_ == d) {
      finish_tx(d);
    } else {
      rt_deadline_ = kNever;
      if (!rx_fifo_.empty()) {
        ris_ |= INT_RT;
        emit(d, "rx_timeout", {{"count", std::to_string(rx_fifo_.size())}}, Level::Debug);
      }
    }
  }
  if (changed) update_outputs(now);
}

void Core::update_outputs(Ps now) {
  const bool irq = (ris_ & im_) != 0;
  if (irq != irq_) {
    irq_ = irq;
    emit(now, "irq_change", {{"level", irq ? "1" : "0"}, {"mis", hex(ris_ & im_, 4)}}, Level::Debug);
    if (on_irq) on_irq(irq);
  }
  if (cfg_.flow_control) {
    bool rts;
    if (ctl_ & CTL_RTSEN) rts = rx_fifo_.size() < ((lcrh_ & LCRH_FEN) ? rx_level() : 1u);  // [U-10]
    else rts = ctl_ & CTL_RTS;
    if (rts != rts_) {
      rts_ = rts;
      if (on_rts) on_rts(rts);
    }
  }
  const bool err_block = (dmactl_ & DMA_DMAERR) && (ris_ & (INT_FE | INT_PE | INT_BE | INT_OE));
  const bool drx = (dmactl_ & DMA_RXDMAE) && !rx_fifo_.empty() && !err_block;
  const bool dtx = (dmactl_ & DMA_TXDMAE) && tx_fifo_.size() < depth();
  if (drx != dma_rx_ || dtx != dma_tx_) {
    dma_rx_ = drx;
    dma_tx_ = dtx;
    if (on_dma) on_dma(drx, dtx);
  }
  const bool fen = (lcrh_ & LCRH_FEN) != 0;
  const bool brx = (dmactl_ & DMA_RXDMAE) && !err_block &&
                   (fen ? rx_fifo_.size() >= rx_level() : !rx_fifo_.empty());
  const bool btx = (dmactl_ & DMA_TXDMAE) && (fen ? tx_fifo_.size() <= tx_level() : tx_fifo_.empty());
  if (brx != dma_rxb_ || btx != dma_txb_) {
    dma_rxb_ = brx;
    dma_txb_ = btx;
    if (on_dma_burst) on_dma_burst(brx, btx);
  }
}

}  // namespace dt::soc::tm4c123::uart
