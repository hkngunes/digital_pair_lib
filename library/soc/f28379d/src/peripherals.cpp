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

}  // namespace dt::soc::f28379d
