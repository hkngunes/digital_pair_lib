// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/f28379d/peripherals.hpp"

#include <algorithm>
#include <cmath>

namespace dt::soc::f28379d {

// ======================================================================= ClockCfg
ClockCfg::ClockCfg() : RegBank16("clkcfg", /*eallow*/ true) {
  add32(0x02, "CLKCFGLOCK1");
  add(0x08, "CLKSRCCTL1", 0x0010);   // OSCCLKSRCSEL=INTOSC2, XTALOFF=1 [A-C1]
  add(0x09, "CLKSRCCTL1_H");
  add(0x0A, "CLKSRCCTL2");
  add(0x0B, "CLKSRCCTL2_H");
  add(0x0C, "CLKSRCCTL3");
  add(0x0D, "CLKSRCCTL3_H");
  add(0x0E, "SYSPLLCTL1", 0, 0x0003);
  add(0x0F, "SYSPLLCTL1_H");
  add(0x14, "SYSPLLMULT", 0, 0x037F);
  add(0x15, "SYSPLLMULT_H");
  add(0x16, "SYSPLLSTS", 0, 0);
  add(0x17, "SYSPLLSTS_H", 0, 0);
  add(0x18, "AUXPLLCTL1", 0, 0x0003);
  add(0x19, "AUXPLLCTL1_H");
  add(0x1E, "AUXPLLMULT", 0, 0x037F);
  add(0x1F, "AUXPLLMULT_H");
  add(0x20, "AUXPLLSTS", 0, 0);
  add(0x21, "AUXPLLSTS_H", 0, 0);
  add(0x22, "SYSCLKDIVSEL", 0x0002, 0x003F);   // reset /4 [A-C2]
  add(0x23, "SYSCLKDIVSEL_H");
  add(0x24, "AUXCLKDIVSEL", 0x0000, 0x0007);
  add(0x25, "AUXCLKDIVSEL_H");
  add(0x26, "PERCLKDIVSEL", 0x0001);
  add(0x27, "PERCLKDIVSEL_H");
  add(0x28, "XCLKOUTDIVSEL", 0x0003);
  add(0x29, "XCLKOUTDIVSEL_H");
  add(0x2C, "LOSPCP", 0x0002, 0x0007);
  add(0x2D, "LOSPCP_H");
  add(0x2E, "MCDCR", 0, 0x000C);
  add(0x2F, "MCDCR_H");
  add(0x30, "X1CNT", 0, 0);
  add(0x31, "X1CNT_H", 0, 0);

  // PLL lock is immediate in the model (SYSPLLSTS.LOCKS follows PLLEN) [A-C3].
  find(0x16)->on_read = [this](uint16_t) { return uint16_t(get(0x0E) & 1); };   // LOCKS, SLIPS=0
  find(0x20)->on_read = [this](uint16_t) { return uint16_t(get(0x18) & 1); };
  // X1 counter saturates at 0x3FF once the crystal runs [A-C4].
  find(0x30)->on_read = [this](uint16_t) { return uint16_t((get(0x08) & 0x10) ? 0 : 0x3FF); };
  // MCDCR: MCLKCLR (bit1) is write-1 action; missing clock never detected.
  find(0x2E)->on_write = [this](uint16_t& s, uint16_t v) { s = uint16_t(v & 0x0C); recompute(); };
  // "Write multiplier, which automatically turns on the PLL" (driverlib sysctl.c).
  find(0x14)->on_write = [this](uint16_t& s, uint16_t v) { s = uint16_t(v & 0x037F); value(0x0E) |= 1; recompute(); };
  for (uint32_t o : {0x08u, 0x0Au, 0x0Eu, 0x18u, 0x1Eu, 0x22u, 0x24u, 0x2Cu}) {
    Reg* r = find(o);
    const uint16_t m = r->wmask;
    r->on_write = [this, m](uint16_t& s, uint16_t v) { s = uint16_t((s & ~m) | (v & m)); recompute(); };
  }
  recompute();
}

void ClockCfg::reset() {
  RegBank16::reset();
  recompute();
}

void ClockCfg::recompute() {
  const uint16_t src1 = get(0x08);
  const unsigned sel = src1 & 3;
  double osc = st_.intosc2_hz;
  if (sel == 1) osc = (src1 & 0x10) ? 0.0 : st_.xtal_hz;   // XTAL off -> no clock
  else if (sel == 2) osc = st_.intosc1_hz;
  st_.oscclk_hz = osc;
  const uint16_t pllctl = get(0x0E);
  const uint16_t mul = get(0x14);
  double pll = osc;
  if ((pllctl & 1) && (pllctl & 2)) pll = osc * (double(mul & 0x7F) + double((mul >> 8) & 3) / 4.0);
  const unsigned div = get(0x22) & 0x3F;
  st_.sysclk_hz = pll / (div ? 2.0 * div : 1.0);
  const unsigned ls = get(0x2C) & 7;
  st_.lspclk_hz = st_.sysclk_hz / (ls ? 2.0 * ls : 1.0);
  // AUX: AUXOSCCLK (0 INTOSC2, 1 XTAL, 2 AUXCLKIN(=XTAL in the model)) -> AUXPLL -> divider
  const unsigned asel = get(0x0A) & 3;
  double aux = asel == 0 ? st_.intosc2_hz : ((src1 & 0x10) && asel == 1 ? 0.0 : st_.xtal_hz);
  const uint16_t actl = get(0x18), amul = get(0x1E);
  if ((actl & 1) && (actl & 2)) aux = aux * (double(amul & 0x7F) + double((amul >> 8) & 3) / 4.0);
  static const double adiv[8] = {1, 2, 4, 8, 3, 5, 6, 7};
  st_.auxpllclk_hz = aux / adiv[get(0x24) & 7];
  if (on_change) on_change();
}

// ======================================================================= CpuSys
CpuSys::CpuSys() : RegBank16("cpusys", /*eallow*/ true) {
  add32(0x00, "CPUSYSLOCK1");
  add32(0x0A, "HIBBOOTMODE");
  add32(0x0C, "IORESTOREADDR");
  add32(0x0E, "PIEERRORADDR");
  for (uint32_t o = 0x22; o <= 0x43; ++o) add(o, "PCLKCR" + std::to_string((o - 0x22) / 2));
  add32(0x6E, "SIMRESET");
  add32(0x74, "LPMCR");
  add32(0x76, "GPIOLPMSEL0");
  add32(0x78, "GPIOLPMSEL1");
  add(0x7C, "TMR2CLKCTL", 0, 0x003F);
  add(0x7D, "TMR2CLKCTL_H");
  add32(0x80, "RESC", 0x00000003);   // POR | XRSn after power-up [A-C5]
}

// ======================================================================= PIE
Pie::Pie() { reset(); }

void Pie::reset() {
  ctrl_ = 0;
  ack_ = 0;
  ier_.fill(0);
  ifr_.fill(0);
  // Vector table RAM content is undefined at power-up; the boot ROM leaves it.
}

unsigned Pie::vector_index(unsigned group, unsigned index) {
  if (group < 1 || group > 12 || index < 1 || index > 16) return 0;
  return index <= 8 ? 32 + (group - 1) * 8 + (index - 1) : 128 + (group - 1) * 8 + (index - 9);
}

uint16_t Pie::read(uint32_t off, const BusCtx&) {
  if (off == 0) return ctrl_;
  if (off == 1) return ack_;
  if (off >= 2 && off < 26) {
    const unsigned g = (off - 2) / 2;
    return (off & 1) ? ifr_[g] : ier_[g];
  }
  return 0;
}

void Pie::write(uint32_t off, uint16_t v, const BusCtx&) {
  if (off == 0) { ctrl_ = uint16_t((ctrl_ & 0xFFFE) | (v & 1)); return; }
  if (off == 1) {   // write 1 to acknowledge (clear) a group
    const uint16_t clr = v & 0x0FFF;
    ack_ &= uint16_t(~clr);
    for (unsigned g = 0; g < 12; ++g)
      if (clr & (1u << g)) evaluate(g);
    return;
  }
  if (off >= 2 && off < 26) {
    const unsigned g = (off - 2) / 2;
    if (off & 1) ifr_[g] = v; else ier_[g] = v;
    evaluate(g);
  }
}

void Pie::vec_write(uint32_t off, uint16_t v, const BusCtx& c) {
  if (off >= table_.size()) return;
  if (!c.eallow && !c.debug) {   // PIE vector table is EALLOW protected
    if (on_protected_write) on_protected_write("PIEVECTTABLE");
    return;
  }
  table_[off] = v;
}

void Pie::raise(unsigned group, unsigned index) {
  if (group < 1 || group > 12 || index < 1 || index > 16) return;
  ifr_[group - 1] |= uint16_t(1u << (index - 1));
  evaluate(group - 1);
}

void Pie::evaluate(unsigned g) {
  const uint16_t bit = uint16_t(1u << g);
  if (ack_ & bit) return;                       // group blocked until PIEACK is cleared
  if (!(ifr_[g] & ier_[g])) return;
  ack_ |= bit;
  if (to_cpu) to_cpu(g + 1);
}

uint32_t Pie::vector_fetch(unsigned cpu_vec) {
  unsigned idx = cpu_vec;
  if (cpu_vec >= 1 && cpu_vec <= 12) {
    const unsigned g = cpu_vec - 1;
    const uint16_t pend = ifr_[g] & ier_[g];
    unsigned y = 1;
    if (pend) {
      while (!(pend & (1u << (y - 1)))) ++y;
      ifr_[g] &= uint16_t(~(1u << (y - 1)));
    }
    idx = vector_index(cpu_vec, y);
  }
  ctrl_ = uint16_t((ctrl_ & 1) | ((0x0D00 + 2 * idx) & 0xFFFE));
  return (uint32_t(table_[2 * idx + 1]) << 16) | table_[2 * idx];
}

// ======================================================================= CPU timer
void CpuTimer::reset() {
  tim_ = 0xFFFFFFFFu;
  prd_ = 0xFFFFFFFFu;
  tcr_ = 0x0000;   // running after reset, interrupt disabled [A-T1]
  tddr_ = 0;
  psc_ = 0;
  phase_ = 0.0;
}

uint16_t CpuTimer::read(uint32_t off, const BusCtx&) {
  switch (off) {
    case 0: return uint16_t(tim_);
    case 1: return uint16_t(tim_ >> 16);
    case 2: return uint16_t(prd_);
    case 3: return uint16_t(prd_ >> 16);
    case 4: return tcr_;
    case 6: return uint16_t((tddr_ & 0xFF) | ((psc_ & 0xFF) << 8));
    case 7: return uint16_t((tddr_ >> 8) | (psc_ & 0xFF00));
    default: return 0;
  }
}

void CpuTimer::write(uint32_t off, uint16_t v, const BusCtx& c) {
  switch (off) {
    case 0: tim_ = (tim_ & 0xFFFF0000u) | v; break;
    case 1: tim_ = (tim_ & 0xFFFFu) | (uint32_t(v) << 16); break;
    case 2: prd_ = (prd_ & 0xFFFF0000u) | v; break;
    case 3: prd_ = (prd_ & 0xFFFFu) | (uint32_t(v) << 16); break;
    case 4: {
      if (c.debug) { tcr_ = v; break; }
      if (v & 0x8000) tcr_ &= uint16_t(~0x8000);                // TIF: write 1 to clear
      tcr_ = uint16_t((tcr_ & 0x8000) | (v & 0x4C10));          // TIE, FREE, SOFT, TSS
      if (v & 0x0020) { tim_ = prd_; psc_ = tddr_; }            // TRB
      break;
    }
    case 6: tddr_ = uint16_t((tddr_ & 0xFF00) | (v & 0xFF)); break;
    case 7: tddr_ = uint16_t((tddr_ & 0x00FF) | ((v & 0xFF) << 8)); break;
    default: break;
  }
}

void CpuTimer::tick(uint64_t n) {
  if (!n || (tcr_ & 0x0010)) return;
  const uint64_t div = uint64_t(tddr_) + 1;
  // prescaler: TIM decrements when PSC reaches 0, then PSC reloads from TDDR
  uint64_t k;
  if (n < uint64_t(psc_) + 1) { psc_ = uint16_t(psc_ - n); return; }
  n -= uint64_t(psc_) + 1;
  k = 1 + n / div;
  psc_ = uint16_t(tddr_ - n % div);
  // k decrements of TIM; from 0 the next decrement reloads PRD and flags
  bool fired = false;
  if (k <= tim_) { tim_ = uint32_t(tim_ - k); }
  else {
    k -= uint64_t(tim_) + 1;
    fired = true;
    const uint64_t per = uint64_t(prd_) + 1;
    tim_ = uint32_t(prd_ - (k % per));
  }
  if (fired) {
    tcr_ |= 0x8000;
    if ((tcr_ & 0x4000) && on_interrupt) on_interrupt();
  }
}

void CpuTimer::advance(uint64_t ps) {
  if (tcr_ & 0x0010) return;
  phase_ += double(ps) * clk_hz_ / double(kPsPerS);
  const double whole = std::floor(phase_);
  phase_ -= whole;
  tick(uint64_t(whole));
}

uint64_t CpuTimer::ps_to_event() const {
  if ((tcr_ & 0x0010) || !(tcr_ & 0x4000) || clk_hz_ <= 0) return ~uint64_t(0);
  const double ticks = (double(psc_) + 1) + double(tim_) * (double(tddr_) + 1);
  return uint64_t(std::max(0.0, (ticks - phase_)) * double(kPsPerS) / clk_hz_) + 1;
}

// ======================================================================= SCI
void Sci::reset() {
  ccr_ = ctl1_ = hbaud_ = lbaud_ = ctl2_ = rxst_ = 0;
  rxbuf_ = txbuf_ = 0;
  fftx_ = 0xA000;
  ffrx_ = 0x201F;
  ffct_ = pri_ = 0;
  txbuf_full_ = shift_busy_ = false;
  shift_left_ps_ = 0;
  txfifo_.clear();
  rxfifo_.clear();
  txint_level_ = rxint_level_ = false;
}

double Sci::baud() const {
  const unsigned brr = (unsigned(hbaud_ & 0xFF) << 8) | (lbaud_ & 0xFF);
  return lspclk_hz_ / ((brr + 1) * 8.0);   // TRM: BRR=0 gives LSPCLK/16 [A-S1]
}

uint64_t Sci::frame_ps() const {
  const unsigned brr = (unsigned(hbaud_ & 0xFF) << 8) | (lbaud_ & 0xFF);
  const double bit_s = (brr == 0 ? 16.0 : (brr + 1) * 8.0) / lspclk_hz_;
  unsigned bits = 1 + char_bits() + ((ccr_ & 0x20) ? 1 : 0) + ((ccr_ & 0x80) ? 2 : 1) + ((ccr_ & 0x08) ? 1 : 0);
  return uint64_t(bits * bit_s * double(kPsPerS));
}

SciFrame Sci::make_frame(uint16_t data) const {
  SciFrame f;
  f.data_bits = uint8_t(char_bits());
  f.data = uint16_t(data & ((1u << f.data_bits) - 1));
  f.parity_en = ccr_ & 0x20;
  f.parity_even = ccr_ & 0x40;
  f.stop_bits = (ccr_ & 0x80) ? 2 : 1;
  const unsigned brr = (unsigned(hbaud_ & 0xFF) << 8) | (lbaud_ & 0xFF);
  f.bit_time_s = (brr == 0 ? 16.0 : (brr + 1) * 8.0) / lspclk_hz_;
  return f;
}

void Sci::start_tx_if_idle() {
  if (shift_busy_ || in_reset() || !(ctl1_ & 0x02)) return;   // TXENA
  if (fifo_on()) {
    if (txfifo_.empty()) return;
    shift_data_ = txfifo_.front();
    txfifo_.pop_front();
  } else {
    if (!txbuf_full_) return;
    shift_data_ = txbuf_;
    txbuf_full_ = false;
  }
  shift_busy_ = true;
  shift_left_ps_ = frame_ps();
}

void Sci::rx_char(uint16_t data, bool fe, bool pe) {
  if (in_reset() || !(ctl1_ & 0x01)) return;   // RXENA
  data &= uint16_t((1u << char_bits()) - 1);
  if (fifo_on()) {
    if (!(ffrx_ & 0x2000)) return;              // RXFIFORESET held
    if (rxfifo_.size() >= 16) { ffrx_ |= 0x8000; return; }   // RXFFOVF
    rxfifo_.push_back(uint16_t(data | (fe ? 0x8000 : 0) | (pe ? 0x4000 : 0)));
  } else {
    if (rxst_ & 0x40) rxst_ |= 0x08;            // OE: previous char not read
    rxbuf_ = uint16_t(data | (fe ? 0x8000 : 0) | (pe ? 0x4000 : 0));
    rxst_ |= 0x40;                               // RXRDY
  }
  if (fe) rxst_ |= 0x10;
  if (pe) rxst_ |= 0x04;
}

void Sci::receive(const SciFrame& f) {
  if (f.is_break) { rxst_ |= 0x20; update_irqs(); return; }   // BRKDT
  bool pe = false;
  if ((ccr_ & 0x20) && f.parity_en) {
    unsigned ones = 0;
    for (unsigned i = 0; i < f.data_bits; ++i) ones += (f.data >> i) & 1;
    const bool even = ccr_ & 0x40;
    pe = (f.parity_even != even) || !f.parity_ok;
  }
  rx_char(f.data, !f.stop_ok, pe);
  update_irqs();
}

void Sci::update_irqs() {
  // TX
  bool tx = false, rx = false;
  if (fifo_on()) {
    const unsigned st = unsigned(txfifo_.size());
    if (st <= (fftx_ & 0x1F)) fftx_ |= 0x0080;    // TXFFINT
    tx = (fftx_ & 0x0080) && (fftx_ & 0x0020);
    const unsigned rs = unsigned(rxfifo_.size());
    if (rs >= (ffrx_ & 0x1F) && (ffrx_ & 0x1F) != 0) ffrx_ |= 0x0080;   // RXFFINT
    rx = (ffrx_ & 0x0080) && (ffrx_ & 0x0020);
  } else {
    tx = !txbuf_full_ && !in_reset() && (ctl2_ & 0x01);
  }
  const bool rxerr = rxst_ & 0x3C;
  if (!fifo_on()) rx = ((rxst_ & 0x40) && (ctl2_ & 0x02)) || ((rxst_ & 0x20) && (ctl2_ & 0x02));
  if (rxerr && (ctl1_ & 0x40)) rx = true;
  if (tx && !txint_level_ && on_tx_irq) on_tx_irq();
  if (rx && !rxint_level_ && on_rx_irq) on_rx_irq();
  txint_level_ = tx;
  rxint_level_ = rx;
}

uint16_t Sci::read(uint32_t off, const BusCtx& c) {
  switch (off) {
    case 0x0: return ccr_;
    case 0x1: return ctl1_;
    case 0x2: return hbaud_;
    case 0x3: return lbaud_;
    case 0x4: {
      uint16_t v = uint16_t(ctl2_ & 0x03);
      const bool txrdy = fifo_on() ? txfifo_.size() < 16 : !txbuf_full_;
      if (txrdy || in_reset()) v |= 0x80;
      if ((!txbuf_full_ && txfifo_.empty() && !shift_busy_) || in_reset()) v |= 0x40;
      return v;
    }
    case 0x5: {
      uint16_t v = uint16_t(rxst_ & 0x7E);
      if (v & 0x3C) v |= 0x80;
      return v;
    }
    case 0x6: return uint16_t(fifo_on() ? (rxfifo_.empty() ? 0 : rxfifo_.front() & 0xFF) : rxbuf_ & 0xFF);
    case 0x7: {
      if (fifo_on()) {
        if (rxfifo_.empty()) return 0;
        const uint16_t v = rxfifo_.front();
        if (!c.debug) { rxfifo_.pop_front(); update_irqs(); }
        return uint16_t((v & 0xFF) | (v & 0xC000));
      }
      const uint16_t v = rxbuf_;
      if (!c.debug) { rxst_ &= uint16_t(~0x40); update_irqs(); }
      return uint16_t((v & 0xFF) | (v & 0xC000));
    }
    case 0x9: return txbuf_;
    case 0xA: return uint16_t((fftx_ & 0xE0BF) | (uint16_t(std::min<size_t>(txfifo_.size(), 16)) << 8));
    case 0xB: return uint16_t((ffrx_ & 0xE0BF) | (uint16_t(std::min<size_t>(rxfifo_.size(), 16)) << 8));
    case 0xC: return ffct_;
    case 0xF: return pri_;
    default: return 0;
  }
}

void Sci::write(uint32_t off, uint16_t v, const BusCtx& c) {
  switch (off) {
    case 0x0: ccr_ = uint16_t(v & 0xFF); break;
    case 0x1: {
      const bool was_reset = in_reset();
      ctl1_ = uint16_t(v & 0x6F);
      if (in_reset() && !was_reset) {   // entering SW reset: flags to reset state
        rxst_ = 0;
        txbuf_full_ = false;
        shift_busy_ = false;
      }
      break;
    }
    case 0x2: hbaud_ = uint16_t(v & 0xFF); break;
    case 0x3: lbaud_ = uint16_t(v & 0xFF); break;
    case 0x4: ctl2_ = uint16_t(v & 0x03); break;
    case 0x9: {
      if (c.debug) { txbuf_ = uint16_t(v & 0xFF); break; }
      txbuf_ = uint16_t(v & 0xFF);
      if (in_reset()) break;
      if (fifo_on()) {
        if ((fftx_ & 0x2000) && txfifo_.size() < 16) txfifo_.push_back(txbuf_);
        fftx_ &= uint16_t(~0x0080);   // FIFO level changed, re-evaluate the flag
      } else txbuf_full_ = true;
      break;
    }
    case 0xA: {
      if (v & 0x0040) fftx_ &= uint16_t(~0x0080);   // TXFFINTCLR
      fftx_ = uint16_t((fftx_ & 0x0080) | (v & 0xE03F));
      if (!(fftx_ & 0x2000) || !(fftx_ & 0x8000)) txfifo_.clear();   // TXFIFORESET / SCIRST low
      break;
    }
    case 0xB: {
      if (v & 0x0040) ffrx_ &= uint16_t(~0x0080);   // RXFFINTCLR
      if (v & 0x4000) ffrx_ &= uint16_t(~0x8000);   // RXFFOVRCLR
      ffrx_ = uint16_t((ffrx_ & 0x8080) | (v & 0x203F));
      if (!(ffrx_ & 0x2000)) rxfifo_.clear();
      break;
    }
    case 0xC: ffct_ = uint16_t(v & 0xA0FF); break;   // ABDCLR (14) is an action, not stored
    case 0xF: pri_ = uint16_t(v & 0x18); break;
    default: break;
  }
  if (!c.debug) {
    start_tx_if_idle();
    update_irqs();
  }
}

void Sci::advance(uint64_t ps) {
  while (ps) {
    if (!shift_busy_) { start_tx_if_idle(); if (!shift_busy_) break; }
    if (ps < shift_left_ps_) { shift_left_ps_ -= ps; break; }
    ps -= shift_left_ps_;
    shift_left_ps_ = 0;
    shift_busy_ = false;
    const SciFrame f = make_frame(shift_data_);
    if (on_tx) on_tx(f);
    if (ccr_ & 0x10) rx_char(shift_data_, false, false);   // LOOPBKENA
    start_tx_if_idle();
    update_irqs();
  }
}

uint64_t Sci::ps_to_event() const { return shift_busy_ ? shift_left_ps_ : ~uint64_t(0); }

// ======================================================================= Watchdog
Watchdog::Watchdog() : RegBank16("wd", /*eallow*/ true) {
  add(0x22, "SCSR", 0x0000, 0x0003);
  add(0x23, "WDCNTR", 0, 0);
  add(0x25, "WDKEY", 0, 0x00FF);
  add(0x29, "WDCR", 0x0000, 0x00FF);
  add(0x2A, "WDWCR", 0x0000, 0x00FF);
  find(0x23)->on_read = [this](uint16_t) { return cntr_; };
  find(0x22)->on_write = [this](uint16_t& s, uint16_t v) {
    // WDOVERRIDE (bit0) is write-1-to-clear; WDENINT writable while WDOVERRIDE = 1 [A-W1]
    uint16_t n = s;
    if (v & 1) n &= uint16_t(~1);
    n = uint16_t((n & ~2u) | (v & 2u));
    s = n;
  };
  find(0x25)->on_write = [this](uint16_t& s, uint16_t v) {
    s = uint16_t(v & 0xFF);
    if ((v & 0xFF) == 0x55) key_state_ = 1;
    else if ((v & 0xFF) == 0xAA && key_state_ == 1) { cntr_ = 0; key_state_ = 0; }
    else key_state_ = 0;
  };
  find(0x29)->on_write = [this](uint16_t& s, uint16_t v) {
    // WDCHK must be written as 101b, otherwise the device resets immediately.
    if (((v >> 3) & 7) != 5) { if (on_reset_request) on_reset_request(); return; }
    uint16_t n = uint16_t(v & 0x47);
    if (!(get(0x22) & 1)) n = uint16_t((n & ~0x40) | (s & 0x40));   // WDDIS locked when WDOVERRIDE=0
    if (v & 0x80) n &= uint16_t(~0x80);                                // WDFLG write-1-clear
    s = n;
  };
  reset();
}

void Watchdog::reset() {
  RegBank16::reset();
  value(0x22) = 0x0001;   // WDOVERRIDE = 1 after reset (WDDIS may be changed once)
  cntr_ = 0;
  key_state_ = 0;
  phase_ = 0;
}

double Watchdog::wdclk_hz() const {
  const unsigned ps = get(0x29) & 7;
  const double pre = ps <= 1 ? 1.0 : double(1u << (ps - 1));
  return osc_hz_ / 512.0 / pre;
}

void Watchdog::advance(uint64_t ps) {
  if (!enabled()) return;
  phase_ += double(ps) * wdclk_hz() / double(kPsPerS);
  const double whole = std::floor(phase_);
  phase_ -= whole;
  uint64_t n = uint64_t(whole);
  if (!n) return;
  if (cntr_ + n >= 256) {
    cntr_ = uint16_t((cntr_ + n) & 0xFF);
    if (get(0x22) & 2) { if (on_interrupt) on_interrupt(); }
    else if (on_reset_request) on_reset_request();
  } else cntr_ = uint16_t(cntr_ + n);
}

uint64_t Watchdog::ps_to_event() const {
  if (!enabled()) return ~uint64_t(0);
  const double ticks = 256.0 - cntr_ - phase_;
  return uint64_t(ticks * double(kPsPerS) / wdclk_hz()) + 1;
}

}  // namespace dt::soc::f28379d
