// SPDX-License-Identifier: Apache-2.0
// C2000 ADC (type 4). Offsets and bits: C2000Ware hw_adc.h, adc.h (f2837xd, f2838x).
#include "dt/soc/c2000/adc.hpp"

#include <algorithm>
#include <cmath>

namespace dt::soc::c2000 {

namespace {
constexpr uint32_t CTL1 = 0x00, CTL2 = 0x01, INTFLG = 0x03, INTFLGCLR = 0x04, INTOVF = 0x05,
                   INTOVFCLR = 0x06, INTSEL1N2 = 0x07, SOCPRICTL = 0x09, INTSOCSEL1 = 0x0A,
                   SOCFLG1 = 0x0C, SOCFRC1 = 0x0D, SOCOVF1 = 0x0E, SOCOVFCLR1 = 0x0F,
                   PPB1CONFIG = 0x40, PPB1OFFCAL = 0x42, PPB1OFFREF = 0x43;
// EALLOW protected: configuration registers; INTFLGCLR, INTOVFCLR, SOCFRC1, SOCOVFCLR1 are not [A-ADC6]
bool eallow_reg(uint32_t o) {
  return o <= 0x02 || (o >= 0x07 && o <= 0x0B) || (o >= 0x10 && o <= 0x2F) || o == 0x3B || o >= 0x40;
}
}  // namespace

Adc::Adc(unsigned index) : index_(index) { reset(); }

void Adc::reset() {
  r_.fill(0);
  result_.fill(0);
  ppb_result_.fill(0);
  socflg_ = socovf_ = 0;
  busy_ = sampled_ = false;
  cur_soc_ = 0;
  cur_code_ = 0;
  left_ps_ = 0;
  rr_ = 16;
}

double Adc::adcclk_hz() const {
  // CTL2.PRESCALE: 0 -> /1, n >= 2 -> /(1 + n/2) (adc.h ADC_CLK_DIV_x_y) [A-ADC1]
  const unsigned p = r_[CTL2] & 0xF;
  const double div = p == 0 ? 1.0 : 1.0 + p / 2.0;
  return sysclk_hz_ / div;
}

uint16_t Adc::convert(unsigned ch) const {
  const bool bits16 = r_[CTL2] & 0x40, diff = r_[CTL2] & 0x80;
  const double full = bits16 ? 65536.0 : 4096.0;
  const double span = vrefhi - vreflo;
  double code;
  if (diff) {
    const unsigned p = ch & ~1u, n = p + 1;   // pair: CHSEL even = positive, odd = negative [A-ADC4]
    const double vp = vin ? vin(p) : 0.0, vn = vin ? vin(n) : 0.0;
    code = std::floor(((vp - vn) / (2.0 * span) + 0.5) * full);
  } else {
    const double v = vin ? vin(ch) : 0.0;
    code = std::floor((v - vreflo) / span * full);
  }
  return uint16_t(std::clamp(code, 0.0, full - 1.0));
}

// ---------------------------------------------------------------- triggers
void Adc::trigger(unsigned trigsel) {
  bool any = false;
  for (unsigned s = 0; s < 16; ++s) {
    if (((soc_ctl(s) >> 20) & 0x3F) != trigsel) continue;
    if (socflg_ >> s & 1) socovf_ = uint16_t(socovf_ | (1u << s));
    socflg_ = uint16_t(socflg_ | (1u << s));
    any = true;
  }
  if (any) start_next();
}

void Adc::start_next() {
  if (busy_ || !powered() || !socflg_) return;
  const unsigned npri = r_[SOCPRICTL] & 0x1F;   // SOC0..npri-1 high priority (16 = all)
  int pick = -1;
  for (unsigned s = 0; s < std::min(npri, 16u); ++s)
    if (socflg_ >> s & 1) { pick = int(s); break; }
  if (pick < 0) {
    for (unsigned i = 1; i <= 16; ++i) {
      const unsigned s = rr_ >= 16 ? i - 1 : (rr_ + i) % 16;
      if (s < npri || !(socflg_ >> s & 1)) continue;
      pick = int(s);
      rr_ = s;
      break;
    }
  }
  if (pick < 0) return;
  cur_soc_ = unsigned(pick);
  socflg_ = uint16_t(socflg_ & ~(1u << cur_soc_));
  busy_ = true;
  sampled_ = false;
  left_ps_ = uint64_t((soc_ctl(cur_soc_) & 0x1FF) + 1) * sysclk_ps();   // sample window [A-ADC2]
}

void Adc::end_of_window() {
  sampled_ = true;
  const unsigned ch = (soc_ctl(cur_soc_) >> 15) & 0xF;
  cur_code_ = convert(ch);
  // conversion: 10.5 ADCCLK (12-bit), 29.5 ADCCLK (16-bit) [A-ADC2]
  const double cyc = (r_[CTL2] & 0x40) ? 29.5 : 10.5;
  left_ps_ = std::max<uint64_t>(1, uint64_t(std::llround(cyc * double(kPsPerS) / adcclk_hz())));
  if (!(r_[CTL1] & 0x4)) eoc(cur_soc_, false);   // INTPULSEPOS = 0: end of the window
}

void Adc::end_of_conversion() {
  const unsigned s = cur_soc_;
  int32_t res = cur_code_;
  const int32_t max = (r_[CTL2] & 0x40) ? 0xFFFF : 0xFFF;
  for (unsigned p = 0; p < 4; ++p) {   // PPB offset correction (OFFCAL, 10-bit signed) [A-ADC5]
    const uint16_t cfg = r_[PPB1CONFIG + 8 * p];
    if ((cfg & 0xF) != s) continue;
    int32_t cal = r_[PPB1OFFCAL + 8 * p] & 0x3FF;
    if (cal & 0x200) cal -= 0x400;
    res = std::clamp(res - cal, 0, max);
  }
  result_[s] = uint16_t(res);
  for (unsigned p = 0; p < 4; ++p) {
    const uint16_t cfg = r_[PPB1CONFIG + 8 * p];
    if ((cfg & 0xF) != s) continue;
    const int32_t ref = r_[PPB1OFFREF + 8 * p];
    const int32_t d = (cfg & 0x10) ? ref - res : res - ref;   // TWOSCMPEN
    ppb_result_[p] = int16_t(std::clamp(d, -32768, 32767));
  }
  if (on_conversion) {
    const unsigned ch = (soc_ctl(s) >> 15) & 0xF;
    on_conversion(s, ch, vin ? vin(ch) : 0.0, result_[s]);
  }
  busy_ = false;
  if (r_[CTL1] & 0x4) eoc(s, true);   // INTPULSEPOS = 1: end of conversion
  start_next();
}

void Adc::eoc(unsigned soc, bool) {
  for (unsigned n = 1; n <= 4; ++n) {
    const uint16_t sel = r_[INTSEL1N2 + (n - 1) / 2] >> (((n - 1) & 1) * 8);
    if (!(sel & 0x20) || (sel & 0xF) != soc) continue;   // INTxE, INTxSEL
    int_event(n);
  }
}

void Adc::int_event(unsigned n) {
  const uint16_t bit = uint16_t(1u << (n - 1));
  const uint16_t sel = r_[INTSEL1N2 + (n - 1) / 2] >> (((n - 1) & 1) * 8);
  const bool cont = sel & 0x40;
  if (r_[INTFLG] & bit) {
    r_[INTOVF] |= bit;
    if (!cont) return;   // no new pulse until the flag is cleared
  }
  r_[INTFLG] |= bit;
  if (on_int) on_int(n);
  // SOCs re-triggered by ADCINT1/2 (INTSOCSEL1/2: 1 = ADCINT1, 2 = ADCINT2)
  if (n <= 2) {
    bool any = false;
    for (unsigned s = 0; s < 16; ++s) {
      const unsigned t = (r_[INTSOCSEL1 + s / 8] >> (2 * (s % 8))) & 3;
      if (t != n) continue;
      if (socflg_ >> s & 1) socovf_ = uint16_t(socovf_ | (1u << s));
      socflg_ = uint16_t(socflg_ | (1u << s));
      any = true;
    }
    if (any) start_next();
  }
}

// ---------------------------------------------------------------- time
void Adc::advance(uint64_t ps) {
  while (ps && busy_) {
    if (ps < left_ps_) { left_ps_ -= ps; return; }
    ps -= left_ps_;
    left_ps_ = 0;
    if (!sampled_) end_of_window();
    else end_of_conversion();
  }
}

uint64_t Adc::ps_to_event() const { return busy_ ? std::max<uint64_t>(1, left_ps_) : ~uint64_t(0); }

// ---------------------------------------------------------------- bus
uint16_t Adc::result_read(uint32_t off) const {
  if (off < 16) return result_[off];
  if (off >= 0x10 && off < 0x18) {
    const int32_t v = ppb_result_[(off - 0x10) / 2];
    return (off & 1) ? uint16_t(uint32_t(v) >> 16) : uint16_t(v);
  }
  return 0;
}

uint16_t Adc::read(uint32_t off, const BusCtx&) {
  if (off >= r_.size()) return 0;
  switch (off) {
    case CTL1: return uint16_t((r_[CTL1] & ~0x2F00u) | (busy_ ? 0x2000 | ((cur_soc_ & 0xF) << 8) : 0));
    case SOCPRICTL: return uint16_t((r_[SOCPRICTL] & 0x1F) | ((rr_ & 0x1F) << 5));
    case SOCFLG1: return socflg_;
    case SOCOVF1: return socovf_;
    case INTFLGCLR: case INTOVFCLR: case SOCFRC1: case SOCOVFCLR1: return 0;
    default: return r_[off];
  }
}

void Adc::write(uint32_t off, uint16_t v, const BusCtx& c) {
  if (off >= r_.size()) return;
  if (eallow_reg(off) && !c.eallow && !c.debug) {
    if (on_protected_write) on_protected_write(std::string("ADC") + char('A' + index_) + " 0x" + std::to_string(off));
    return;
  }
  switch (off) {
    case CTL1:
      r_[CTL1] = uint16_t(v & ~0x2F00u);
      start_next();   // powered up with SOCs pending
      return;
    case INTFLG: case INTOVF: case SOCFLG1: case SOCOVF1: return;
    case INTFLGCLR: r_[INTFLG] = uint16_t(r_[INTFLG] & ~v); return;
    case INTOVFCLR: r_[INTOVF] = uint16_t(r_[INTOVF] & ~v); return;
    case SOCOVFCLR1: socovf_ = uint16_t(socovf_ & ~v); return;
    case SOCPRICTL:
      r_[SOCPRICTL] = uint16_t(v & 0x1F);
      rr_ = 16;   // writing the priority resets the round robin pointer [A-ADC3]
      return;
    case SOCFRC1:
      if (c.debug) return;
      socovf_ = uint16_t(socovf_ | (socflg_ & v));
      socflg_ = uint16_t(socflg_ | v);
      start_next();
      return;
    default:
      r_[off] = v;
      return;
  }
}

}  // namespace dt::soc::c2000
