// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/f28388d/clocks.hpp"

#include <algorithm>
#include <string>

namespace dt::soc::f28388d {

namespace {
// PLL output: OSCCLK * IMULT / ((REFDIV + 1) * (ODIV + 1)) (driverlib SysCtl_getClock;
// the SYSCTL_REFDIV(x)/SYSCTL_ODIV(x) macros store x - 1). IMULT = 0 -> no output.
double pll_out(double in, uint16_t mult_lo, uint16_t mult_hi) {
  const unsigned imult = mult_lo & 0xFF;
  const unsigned odiv = mult_hi & 0x1F;            // bits 20:16
  const unsigned refdiv = (mult_hi >> 8) & 0x1F;   // bits 28:24
  return in * double(imult) / (double(refdiv + 1) * double(odiv + 1));
}
}  // namespace

// ======================================================================= ClockCfg
ClockCfg::ClockCfg() : RegBank16("clkcfg", /*eallow*/ true) {
  add32(0x00, "CLKSEM");
  add32(0x02, "CLKCFGLOCK1");
  add(0x08, "CLKSRCCTL1", 0x0000, 0x003B);   // OSCCLKSRCSEL = INTOSC2, XTALOFF = 0 [A-C1]
  add(0x09, "CLKSRCCTL1_H");
  add(0x0A, "CLKSRCCTL2");
  add(0x0B, "CLKSRCCTL2_H");
  add(0x0C, "CLKSRCCTL3");
  add(0x0D, "CLKSRCCTL3_H");
  add(0x0E, "SYSPLLCTL1", 0, 0x0003);
  add(0x0F, "SYSPLLCTL1_H");
  add(0x14, "SYSPLLMULT", 0, 0x00FF);        // IMULT 7:0
  add(0x15, "SYSPLLMULT_H", 0, 0x1F1F);      // ODIV 20:16, REFDIV 28:24
  add(0x16, "SYSPLLSTS", 0, 0);
  add(0x17, "SYSPLLSTS_H", 0, 0);
  add(0x18, "AUXPLLCTL1", 0, 0x0003);
  add(0x19, "AUXPLLCTL1_H");
  add(0x1E, "AUXPLLMULT", 0, 0x00FF);
  add(0x1F, "AUXPLLMULT_H", 0, 0x1F1F);
  add(0x20, "AUXPLLSTS", 0, 0);
  add(0x21, "AUXPLLSTS_H", 0, 0);
  add(0x22, "SYSCLKDIVSEL", 0x0002, 0x003F);   // reset /4 [A-C2]
  add(0x23, "SYSCLKDIVSEL_H");
  add(0x24, "AUXCLKDIVSEL", 0x0000, 0x1F07);   // AUXPLLDIV 2:0, MCANCLKDIV 12:8
  add(0x25, "AUXCLKDIVSEL_H");
  add(0x26, "PERCLKDIVSEL", 0x0051);           // reset: EPWM, EMIF1 and EMIF2 clocks /2 [A-E2]
  add(0x27, "PERCLKDIVSEL_H");
  add(0x28, "XCLKOUTDIVSEL", 0x0003);
  add(0x29, "XCLKOUTDIVSEL_H");
  add(0x2A, "CLBCLKCTL");
  add(0x2B, "CLBCLKCTL_H");
  add(0x2C, "LOSPCP", 0x0002, 0x0007);         // reset /4
  add(0x2D, "LOSPCP_H");
  add(0x2E, "MCDCR", 0, 0x000C);
  add(0x2F, "MCDCR_H");
  // X1CNT is not EALLOW protected: driverlib SysCtl_pollX1Counter writes CLR without EALLOW.
  add(0x30, "X1CNT", 0, 0).eallow = false;
  add(0x31, "X1CNT_H", 0, 0x0001).eallow = false;   // CLR (bit 16)
  add(0x32, "XTALCR", 0x0000, 0x0003);         // OSCOFF, SE; reset: crystal on [A-C1]
  add(0x33, "XTALCR_H");
  add(0x36, "ETHERCATCLKCTL");
  add(0x37, "ETHERCATCLKCTL_H");
  add(0x38, "CMCLKCTL", 0x0000, 0x00FF);       // CMDIVSRCSEL, CMCLKDIV, ETHDIVSRCSEL, ETHDIV [A-C8]
  add(0x39, "CMCLKCTL_H");

  // PLL lock is immediate in the model (xxPLLSTS.LOCKS follows PLLEN) [A-C3].
  find(0x16)->on_read = [this](uint16_t) { return uint16_t(get(0x0E) & 1); };
  find(0x20)->on_read = [this](uint16_t) { return uint16_t(get(0x18) & 1); };
  // X1CNT counts X1 clock edges up to 0x3FF; writing CLR = 1 clears and holds it, CLR = 0
  // lets it count again (driverlib SysCtl_pollX1Counter) [A-C4].
  find(0x30)->on_read = [this](uint16_t) { return x1cnt(); };
  find(0x31)->on_write = [this](uint16_t& s, uint16_t v) {
    s = uint16_t(v & 1);
    x1_clear_ = v & 1;
    x1_saturated_ = false;
    x1_start_ps_ = now_ps_;
  };
  // MCDCR: MCLKCLR (bit1) is a write-1 action; a missing clock is never detected.
  find(0x2E)->on_write = [this](uint16_t& s, uint16_t v) { s = uint16_t(v & 0x0C); recompute(); };
  for (uint32_t o : {0x08u, 0x0Au, 0x0Eu, 0x14u, 0x15u, 0x18u, 0x1Eu, 0x1Fu, 0x22u, 0x24u, 0x2Cu, 0x32u, 0x38u}) {
    Reg* r = find(o);
    const uint16_t m = r->wmask;
    r->on_write = [this, o, m](uint16_t& s, uint16_t v) {
      const bool was_on = st_.xtal_on;
      s = uint16_t((s & ~m) | (v & m));
      recompute();
      if ((o == 0x08 || o == 0x32) && st_.xtal_on && !was_on) {   // crystal starts
        x1_start_ps_ = now_ps_;
        x1_saturated_ = false;
      }
    };
  }
  recompute();
}

void ClockCfg::reset() {
  RegBank16::reset();
  x1_clear_ = false;
  x1_saturated_ = true;   // the crystal has been running since before reset [A-C4]
  x1_start_ps_ = now_ps_;
  recompute();
}

uint16_t ClockCfg::x1cnt() const {
  if (x1_clear_ || !st_.xtal_on) return 0;
  if (x1_saturated_) return 0x3FF;
  const double edges = double(now_ps_ - x1_start_ps_) * st_.xtal_hz / double(kPsPerS);
  return uint16_t(std::min(edges, 1023.0));
}

void ClockCfg::recompute() {
  const uint16_t src1 = get(0x08);
  st_.xtal_on = !(get(0x32) & 0x0001) && !(src1 & 0x0010);
  // OSCCLKSRCSEL: 0 INTOSC2, 1 XTAL, 2 INTOSC1, 3 reserved (INTOSC1 in the model)
  const unsigned sel = src1 & 3;
  st_.oscclk_hz = sel == 0 ? st_.intosc2_hz : sel == 1 ? st_.x_hz() : st_.intosc1_hz;
  const uint16_t pllctl = get(0x0E);
  st_.pllraw_hz = (pllctl & 1) ? pll_out(st_.oscclk_hz, get(0x14), get(0x15)) : 0.0;
  st_.pllsysclk_hz = ((pllctl & 3) == 3) ? st_.pllraw_hz : st_.oscclk_hz;
  const unsigned div = get(0x22) & 0x3F;
  st_.sysclk_hz = st_.pllsysclk_hz / (div ? 2.0 * div : 1.0);
  const unsigned ls = get(0x2C) & 7;
  st_.lspclk_hz = st_.sysclk_hz / (ls ? 2.0 * ls : 1.0);
  // AUXOSCCLKSRCSEL: 0 INTOSC2, 1 XTAL, 2 AUXCLKIN (= XTAL in the model) [A-C7]
  const unsigned asel = get(0x0A) & 3;
  st_.auxoscclk_hz = asel == 0 ? st_.intosc2_hz : st_.x_hz();
  const uint16_t actl = get(0x18);
  st_.auxpllraw_hz = (actl & 1) ? pll_out(st_.auxoscclk_hz, get(0x1E), get(0x1F)) : 0.0;
  const double aux = ((actl & 3) == 3) ? st_.auxpllraw_hz : st_.auxoscclk_hz;
  static const double adiv[8] = {1, 2, 4, 8, 3, 5, 6, 7};
  st_.auxpllclk_hz = aux / adiv[get(0x24) & 7];
  const uint16_t cm = get(0x38);
  st_.cmclk_hz = ((cm & 1) ? st_.pllraw_hz : st_.auxpllclk_hz) / double(((cm >> 1) & 7) + 1);
  if (on_change) on_change();
}

// ======================================================================= CpuSys
CpuSys::CpuSys() : RegBank16("cpusys", /*eallow*/ true) {
  add32(0x00, "CPUSYSLOCK1");
  add32(0x02, "CPUSYSLOCK2");
  add32(0x0A, "PIEVERRADDR");
  for (uint32_t o = 0x22; o <= 0x51; ++o) add(o, "PCLKCR" + std::to_string((o - 0x22) / 2) + ((o & 1) ? "_H" : ""));
  add32(0x70, "SIMRESET");
  add32(0x76, "LPMCR");
  add32(0x78, "GPIOLPMSEL0");
  add32(0x7A, "GPIOLPMSEL1");
  add(0x7C, "TMR2CLKCTL", 0, 0x003F);
  add(0x7D, "TMR2CLKCTL_H");
  add32(0x7E, "RESCCLR");
  add32(0x80, "RESC", 0x00000003);   // POR | XRSn after power-up [A-C5]
  add32(0x98, "MCANWAKESTATUS");
  add32(0x9A, "MCANWAKESTATUSCLR");
  // RESCCLR: writing 1 clears the RESC bit
  find(0x7E)->on_write = [this](uint16_t&, uint16_t v) { value(0x80) &= uint16_t(~v); };
  find(0x7F)->on_write = [this](uint16_t&, uint16_t v) { value(0x81) &= uint16_t(~v); };
}

}  // namespace dt::soc::f28388d
