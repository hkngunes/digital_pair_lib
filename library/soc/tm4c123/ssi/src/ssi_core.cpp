// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/ssi/ssi_core.hpp"

#include <algorithm>
#include <cstdio>

namespace dt::soc::tm4c123::ssi {

using dt::obs::Level;

const char* format_name(Format f) {
  switch (f) {
    case Format::Freescale: return "freescale_spi";
    case Format::Ti: return "ti_ssf";
    case Format::Microwire: return "microwire";
    default: return "reserved";
  }
}

Core::Core(const Config& cfg) : cfg_(cfg), sysclk_hz_(cfg.sysclk_hz) {
  pub_.set_source("ssi" + std::to_string(cfg.index));
}

std::string Core::hex(uint32_t v, int digits) {
  char b[16];
  std::snprintf(b, sizeof b, "0x%0*X", digits, v);
  return b;
}

void Core::emit(Ps t, const std::string& type, std::map<std::string, std::string> d, Level l) const {
  if (pub_.enabled(l)) pub_.emit(to_s(t), type, std::move(d), l);
}

// ---------------------------------------------------------------- reset / clock
void Core::reset(Ps now) {
  cr0_ = cr1_ = cpsr_ = im_ = dmactl_ = cc_ = 0;
  ris_ = RESET_RIS;
  tx_fifo_.clear();
  rx_fifo_.clear();
  active_ = false;
  cs_low_ = false;
  ++seq_;  // a word in flight is dropped
  next_start_ = now;
  warned_prescale_ = false;
  slave_frame_ = false;
  rt_deadline_ = kNever;
  emit(now, "reset", {});
  update_outputs(now);
}

void Core::set_sysclk_hz(double hz, Ps now) {
  if (hz == sysclk_hz_) return;
  sysclk_hz_ = hz;
  emit(now, "clock_change", {{"sysclk_hz", std::to_string(hz)}, {"bit_rate_hz", std::to_string(bit_rate_hz())}},
       Level::Debug);
  try_start(now);
}

void Core::set_piosc_hz(double hz, Ps now) {
  if (hz == piosc_hz_) return;
  piosc_hz_ = hz;
  try_start(now);
}

double Core::ssi_clk_hz() const {
  return (cc_ & CC_CS_MASK) == CC_PIOSC ? piosc_hz_ : sysclk_hz_;  // other codes reserved [S-9]
}

double Core::bit_rate_hz() const {
  const unsigned d = cpsdvsr();
  if (d < 2) return 0.0;
  return ssi_clk_hz() / (static_cast<double>(d) * (1.0 + scr()));
}

unsigned Core::data_bits() const {
  const unsigned dss = cr0_ & CR0_DSS_MASK;
  return dss < 3 ? 4 : dss + 1;  // 0..2 reserved: treated as 4 bits [S-10]
}

// ------------------------------------------------------------------- registers
bool Core::has_register(uint32_t off) const {
  if (off <= SSIDMACTL && (off & 3) == 0) return true;
  if (off == SSICC) return true;
  return off >= kIdBase && off <= 0xFFC && (off & 3) == 0;
}

uint32_t Core::peek(uint32_t off) const {
  switch (off) {
    case SSICR0: return cr0_;
    case SSICR1: return cr1_;
    case SSIDR: return rx_fifo_.empty() ? 0 : rx_fifo_.front();
    case SSISR: {
      uint32_t v = 0;
      if (tx_fifo_.empty()) v |= SR_TFE;
      if (tx_fifo_.size() < kFifoDepth) v |= SR_TNF;
      if (!rx_fifo_.empty()) v |= SR_RNE;
      if (rx_fifo_.size() >= kFifoDepth) v |= SR_RFF;
      if (!tx_fifo_.empty() || active_ || slave_frame_) v |= SR_BSY;
      return v;
    }
    case SSICPSR: return cpsr_ & 0xFE;  // bit 0 reads 0 [S-4]
    case SSIIM: return im_;
    case SSIRIS: return ris_;
    case SSIMIS: return ris_ & im_;
    case SSIICR: return 0;
    case SSIDMACTL: return dmactl_;
    case SSICC: return cc_;
    default:
      if (off >= kIdBase && off <= 0xFFC) return kIdValues[(off - kIdBase) / 4];
      return 0;
  }
}

uint32_t Core::read(uint32_t off, Ps now) {
  const uint32_t v = peek(off);
  if (off == SSIDR) {
    if (rx_fifo_.empty()) {
      emit(now, "rx_underflow", {}, Level::Debug);  // reads 0 [S-5]
    } else {
      rx_fifo_.pop_front();
      const double rate = bit_rate_hz();  // time-out restarts on every read [S-6]
      rt_deadline_ = rx_fifo_.empty() || rate <= 0 ? kNever : now + to_ps(cfg_.rx_timeout_clocks / rate);
      update_outputs(now);
    }
  }
  return v;
}

void Core::write(uint32_t off, uint32_t v, Ps now) {
  emit(now, "register_write", {{"offset", hex(off, 3)}, {"value", hex(v, 8)}}, Level::Trace);
  switch (off) {
    case SSICR0: write_cr0(v & 0xFFFF, now); break;
    case SSICR1: write_cr1(v & 0x1F, now); break;
    case SSIDR:
      if (tx_fifo_.size() >= kFifoDepth) {
        emit(now, "tx_overflow", {{"value", hex(v & 0xFFFF)}}, Level::Warn);  // lost [S-7]
      } else {
        tx_fifo_.push_back(static_cast<uint16_t>(v & 0xFFFF));
      }
      try_start(now);
      break;
    case SSICPSR:
      if (enabled()) emit(now, "config_while_enabled", {{"register", "SSICPSR"}}, Level::Warn);
      cpsr_ = v & 0xFF;
      if ((v & 0xFF) != 0 && (v & 0xFF) < 2) emit(now, "reserved_value", {{"register", "SSICPSR"}, {"value", hex(v, 2)}}, Level::Warn);
      warned_prescale_ = false;
      if (enabled()) report_config(now);
      try_start(now);
      break;
    case SSIIM: im_ = v & INT_ALL; break;
    case SSIICR: ris_ &= ~(v & (INT_ROR | INT_RT)); break;
    case SSIDMACTL: dmactl_ = v & (DMA_RXDMAE | DMA_TXDMAE); break;
    case SSICC: {
      const uint32_t cs = v & CC_CS_MASK;
      if (cs != CC_SYSCLK && cs != CC_PIOSC) emit(now, "reserved_value", {{"register", "SSICC"}, {"value", hex(cs, 1)}}, Level::Warn);
      if (enabled()) emit(now, "config_while_enabled", {{"register", "SSICC"}}, Level::Warn);
      cc_ = cs;
      try_start(now);
      break;
    }
    default: break;  // SR, RIS, MIS, ID: read only
  }
  update_outputs(now);
}

void Core::write_cr0(uint32_t v, Ps now) {
  if (enabled() && v != cr0_) emit(now, "config_while_enabled", {{"register", "SSICR0"}}, Level::Warn);
  cr0_ = v;
  if ((v & CR0_DSS_MASK) < 3) emit(now, "reserved_value", {{"register", "SSICR0.DSS"}, {"value", std::to_string(v & 0xF)}}, Level::Warn);
  if (format() == Format::Reserved) emit(now, "reserved_value", {{"register", "SSICR0.FRF"}, {"value", "3"}}, Level::Warn);
  if (enabled()) report_config(now);
}

void Core::write_cr1(uint32_t v, Ps now) {
  const uint32_t old = cr1_;
  if ((old & CR1_SSE) && (v & CR1_SSE) && ((old ^ v) & (CR1_MS | CR1_LBM)))
    emit(now, "config_while_enabled", {{"register", "SSICR1"}}, Level::Warn);
  cr1_ = v;
  if (!(old & CR1_SSE) && (v & CR1_SSE)) {
    emit(now, "enable", {{"role", master() ? "master" : "slave"}});
    report_config(now);
    next_start_ = std::max(next_start_, now);
  } else if ((old & CR1_SSE) && !(v & CR1_SSE)) {
    emit(now, "disable", {{"word_in_progress", active_ ? "1" : "0"}});  // current word completes [S-11]
  }
  try_start(now);
}

void Core::report_config(Ps now) {
  emit(now, "line_config",
       {{"format", format_name(format())}, {"mode", std::to_string(mode())}, {"bits", std::to_string(data_bits())},
        {"role", master() ? "master" : "slave"}, {"bit_rate_hz", std::to_string(bit_rate_hz())},
        {"loopback", loopback() ? "1" : "0"}});
  if (master() && bit_rate_hz() <= 0)
    emit(now, "invalid_prescale", {{"cpsdvsr", std::to_string(cpsr_)}}, Level::Warn);
}

// ---------------------------------------------------------------------- master
bool Core::continues_after_current() const {
  return enabled() && master() && format() == Format::Freescale && (cr0_ & CR0_SPH) && !tx_fifo_.empty() &&
         bit_rate_hz() > 0;
}

void Core::try_start(Ps now) {
  if (active_ || !enabled() || !master() || tx_fifo_.empty()) return;
  if (format() == Format::Reserved) return;
  const double rate = bit_rate_hz();
  if (rate <= 0) {
    if (!warned_prescale_) emit(now, "invalid_prescale", {{"cpsdvsr", std::to_string(cpsr_)}}, Level::Warn);
    warned_prescale_ = true;
    return;
  }
  if (now < next_start_) return;  // advance() starts it after the frame gap
  Word w;
  w.seq = ++seq_;
  w.tx = tx_fifo_.front();
  tx_fifo_.pop_front();
  w.data_bits = data_bits();
  w.format = format();
  w.mode = mode();
  w.loopback = loopback();
  w.sclk_hz = rate;
  w.cs_begin = !cs_low_;
  const double t = 1.0 / rate;
  double clocks = 0;
  switch (w.format) {
    case Format::Microwire: w.wire_bits = 8 + 1 + w.data_bits; clocks = w.wire_bits; break;
    case Format::Ti: w.wire_bits = w.data_bits; clocks = w.data_bits + 1.0; break;  // + frame pulse clock
    default: w.wire_bits = w.data_bits; clocks = w.data_bits; break;
  }
  w.start = now;
  w.end = now + to_ps(clocks * t);
  cur_tx_ = static_cast<uint16_t>(w.tx & (w.format == Format::Microwire ? 0xFF : mask()));
  active_ = true;
  cs_low_ = true;
  emit(now, "tx_word", {{"value", hex(cur_tx_)}, {"bits", std::to_string(w.data_bits)}, {"cs_begin", w.cs_begin ? "1" : "0"}},
       Level::Debug);
  update_outputs(now);
  if (on_word_start) on_word_start(w);
}

void Core::complete_word(uint32_t seq, uint16_t miso, Ps end) {
  if (!active_ || seq != seq_) return;  // reset happened meanwhile
  active_ = false;
  const uint16_t rx = loopback() ? cur_tx_ : static_cast<uint16_t>(miso & mask());
  push_rx(rx, end);
  const bool cont = continues_after_current();
  cs_low_ = cont;
  const double rate = bit_rate_hz();
  next_start_ = cont || rate <= 0 ? end : end + to_ps(cfg_.frame_gap_clocks / rate);
  update_outputs(end);
  try_start(end);
}

// ----------------------------------------------------------------------- slave
uint16_t Core::slave_next_tx(Ps now) {
  if (tx_fifo_.empty()) {
    emit(now, "slave_tx_underrun", {}, Level::Warn);  // shifts out 0 [S-12]
    return 0;
  }
  const uint16_t v = static_cast<uint16_t>(tx_fifo_.front() & mask());
  tx_fifo_.pop_front();
  update_outputs(now);
  return v;
}

void Core::slave_word_done(uint16_t mosi, Ps now) {
  if (!enabled() || master()) return;
  push_rx(static_cast<uint16_t>(mosi & mask()), now);
  update_outputs(now);
}

void Core::slave_frame_active(bool a, Ps now) {
  slave_frame_ = a;
  update_outputs(now);
}

void Core::check_slave_clock(double sclk_hz, Ps now) {
  if (sclk_hz > 0 && sclk_hz > sysclk_hz_ / 12.0 * 1.0001)
    emit(now, "slave_clock_too_fast", {{"sclk_hz", std::to_string(sclk_hz)}, {"max_hz", std::to_string(sysclk_hz_ / 12.0)}},
         Level::Warn);
}

// --------------------------------------------------------------------- shared
void Core::push_rx(uint16_t v, Ps now) {
  if (rx_fifo_.size() >= kFifoDepth) {
    ris_ |= INT_ROR;  // new word lost [S-7]
    emit(now, "rx_overrun", {{"value", hex(v)}}, Level::Warn);
  } else {
    rx_fifo_.push_back(v);
    emit(now, "rx_word", {{"value", hex(v)}}, Level::Debug);
  }
  const double rate = bit_rate_hz();
  rt_deadline_ = rate > 0 ? now + to_ps(cfg_.rx_timeout_clocks / rate) : kNever;
}

Ps Core::next_deadline() const {
  Ps d = rt_deadline_;
  if (!active_ && enabled() && master() && !tx_fifo_.empty() && bit_rate_hz() > 0) d = std::min(d, next_start_);
  return d;
}

void Core::advance(Ps now) {
  if (rt_deadline_ != kNever && now >= rt_deadline_) {
    rt_deadline_ = kNever;
    if (!rx_fifo_.empty()) {
      ris_ |= INT_RT;
      emit(now, "rx_timeout", {{"rx_count", std::to_string(rx_fifo_.size())}}, Level::Debug);
    }
  }
  try_start(now);
  update_outputs(now);
}

void Core::update_outputs(Ps now) {
  // Level-type FIFO interrupts [S-6].
  ris_ &= ~(INT_TX | INT_RX);
  const bool eot = cr1_ & CR1_EOT;
  if (eot ? (tx_fifo_.empty() && !active_) : tx_fifo_.size() <= kFifoDepth / 2) ris_ |= INT_TX;
  if (rx_fifo_.size() >= kFifoDepth / 2) ris_ |= INT_RX;
  const bool irq = (ris_ & im_) != 0;
  if (irq != irq_) {
    irq_ = irq;
    emit(now, "irq_change", {{"level", irq ? "1" : "0"}, {"mis", hex(ris_ & im_, 1)}}, Level::Debug);
    if (on_irq) on_irq(irq);
  }
  const bool drx = (dmactl_ & DMA_RXDMAE) && !rx_fifo_.empty();
  const bool dtx = (dmactl_ & DMA_TXDMAE) && tx_fifo_.size() < kFifoDepth;
  if (drx != dma_rx_ || dtx != dma_tx_) {
    dma_rx_ = drx;
    dma_tx_ = dtx;
    if (on_dma) on_dma(drx, dtx);
  }
  const bool brx = (dmactl_ & DMA_RXDMAE) && rx_fifo_.size() >= kFifoDepth / 2;
  const bool btx = (dmactl_ & DMA_TXDMAE) && tx_fifo_.size() <= kFifoDepth / 2;
  if (brx != dma_rxb_ || btx != dma_txb_) {
    dma_rxb_ = brx;
    dma_txb_ = btx;
    if (on_dma_burst) on_dma_burst(brx, btx);
  }
}

}  // namespace dt::soc::tm4c123::ssi
