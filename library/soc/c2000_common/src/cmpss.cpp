// SPDX-License-Identifier: Apache-2.0
// C2000 CMPSS. Offsets and bits: C2000Ware hw_cmpss.h, cmpss.h (f2837xd, f2838x).
#include "dt/soc/c2000/cmpss.hpp"

namespace dt::soc::c2000 {

namespace {
constexpr uint32_t COMPCTL = 0x00, COMPSTS = 0x02, COMPSTSCLR = 0x03, COMPDACCTL = 0x04,
                   DACHVALS = 0x06, DACHVALA = 0x07, DACLVALS = 0x12, DACLVALA = 0x13;
// EALLOW protected: COMPCTL, COMPHYSCTL, COMPDACCTL, filter control, COMPLOCK [A-CMP2]
bool eallow_reg(uint32_t o) { return o <= 0x01 || o == 0x04 || (o >= 0x16 && o <= 0x1A); }
}  // namespace

Cmpss::Cmpss(unsigned index) : index_(index) { reset(); }

void Cmpss::reset() {
  r_.fill(0);
  comp_h_ = comp_l_ = latch_h_ = latch_l_ = false;
  evaluate();
}

double Cmpss::dac_h_volts() const {
  return double(r_[DACHVALA] & 0xFFF) / 4096.0 * ((r_[COMPDACCTL] & 0x20) ? vdac : vdda);
}
double Cmpss::dac_l_volts() const {
  return double(r_[DACLVALA] & 0xFFF) / 4096.0 * ((r_[COMPDACCTL] & 0x20) ? vdac : vdda);
}

void Cmpss::set_input(Pin p, double volts) {
  if (v_[p] == volts) return;
  v_[p] = volts;
  evaluate();
}

void Cmpss::pwm_sync() {
  bool ch = false;
  if (r_[COMPDACCTL] & 0x80) {   // SWLOADSEL = 1: DACxVALS -> DACxVALA on EPWMSYNCPER
    r_[DACHVALA] = r_[DACHVALS];
    r_[DACLVALA] = r_[DACLVALS];
    ch = true;
  }
  if (r_[COMPSTSCLR] & 0x4) { latch_h_ = false; ch = true; }    // HSYNCCLREN
  if (r_[COMPSTSCLR] & 0x400) { latch_l_ = false; ch = true; }  // LSYNCCLREN
  if (ch) evaluate();
}

void Cmpss::evaluate() {
  const uint16_t ctl = r_[COMPCTL];
  const bool on = ctl & 0x8000;   // COMPDACE
  // positive > negative -> 1, then COMPxINV; the filter passes it at once [A-CMP3]
  const double nh = (ctl & 0x1) ? v_[HN] : dac_h_volts();
  const double nl = (ctl & 0x100) ? v_[LN] : dac_l_volts();
  comp_h_ = on && ((v_[HP] > nh) ^ bool(ctl & 0x2));
  comp_l_ = on && ((v_[LP] > nl) ^ bool(ctl & 0x200));
  if (comp_h_) latch_h_ = true;
  if (comp_l_) latch_l_ = true;
  auto path = [](unsigned sel, bool async_en, bool comp, bool latch) {
    bool v = sel == 3 ? latch : comp;   // 0 async, 1 sync, 2 filter: same level in the model
    return v || (async_en && comp);
  };
  const bool th = path((ctl >> 2) & 3, ctl & 0x40, comp_h_, latch_h_);
  const bool tl = path((ctl >> 10) & 3, ctl & 0x4000, comp_l_, latch_l_);
  r_[COMPSTS] = uint16_t((comp_h_ ? 1 : 0) | (latch_h_ ? 2 : 0) | (comp_l_ ? 0x100 : 0) | (latch_l_ ? 0x200 : 0));
  if (th != trip_h_ || tl != trip_l_) {
    trip_h_ = th;
    trip_l_ = tl;
    if (on_trip_change) on_trip_change();
  }
}

uint16_t Cmpss::read(uint32_t off, const BusCtx&) {
  if (off >= r_.size()) return 0;
  if (off == COMPSTSCLR) return uint16_t(r_[COMPSTSCLR] & 0x404);
  return r_[off];
}

void Cmpss::write(uint32_t off, uint16_t v, const BusCtx& c) {
  if (off >= r_.size()) return;
  if (eallow_reg(off) && !c.eallow && !c.debug) {
    if (on_protected_write) on_protected_write("CMPSS" + std::to_string(index_) + " 0x" + std::to_string(off));
    return;
  }
  switch (off) {
    case COMPSTS: case DACHVALA: case DACLVALA: return;   // read only
    case COMPSTSCLR:
      r_[COMPSTSCLR] = uint16_t(v & 0x404);
      if (v & 0x2) latch_h_ = false;
      if (v & 0x200) latch_l_ = false;
      break;
    case DACHVALS: case DACLVALS:
      r_[off] = uint16_t(v & 0xFFF);
      // SWLOADSEL = 0: loaded on the next SYSCLK (at once); DACSOURCE = 1 (ramp) not modelled [A-CMP4]
      if (!(r_[COMPDACCTL] & 0x80)) r_[off + 1] = r_[off];
      break;
    default:
      r_[off] = v;
      break;
  }
  evaluate();
}

}  // namespace dt::soc::c2000
