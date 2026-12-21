// SPDX-License-Identifier: Apache-2.0
// F28388D (F2838x) clock configuration and CPU1 system control. Register offsets and bit
// fields from TI C2000Ware f2838x driverlib (hw_sysctl.h, sysctl.c/.h); what is not in
// those files is listed as an assumption (A-xx) in ../DOGRULAMA_NOTLARI.md.
//
// Differences from F2837xD (soc/f28379d): the PLLs have IMULT (8 bit), REFDIV and ODIV and
// no FMULT; the crystal has its own control register (XTALCR) and the X1 counter is cleared
// by software; the CM clock (CMCLKCTL) is new. driverlib SysCtl_setClock checks the PLL with
// a DCC (dcc.hpp), so the clock tree exports every clock a DCC can count.
#pragma once

#include <cstdint>
#include <functional>

#include "dt/soc/c2000/periph.hpp"

namespace dt::soc::f28388d {

using c2000::BusCtx;
using c2000::kPsPerS;
using c2000::RegBank16;

// Clock tree (TRM "Clock Sources"/"PLL", formulas as in driverlib SysCtl_getClock):
//   OSCCLK     = INTOSC2 (reset), XTAL or INTOSC1                      (CLKSRCCTL1.OSCCLKSRCSEL)
//   PLLRAWCLK  = OSCCLK * IMULT / ((REFDIV + 1) * (ODIV + 1))          when SYSPLLCTL1.PLLEN
//   PLLSYSCLK  = PLLRAWCLK if PLLEN and PLLCLKEN, else OSCCLK
//   SYSCLK     = PLLSYSCLK / (PLLSYSCLKDIV ? 2 * PLLSYSCLKDIV : 1)      (SYSCLKDIVSEL, reset /4)
//   LSPCLK     = SYSCLK / (LSPCLKDIV ? 2 * LSPCLKDIV : 1)               (LOSPCP, reset /4)
//   AUXPLLCLK  = AUXOSCCLK (INTOSC2, XTAL, AUXCLKIN) through the AUXPLL, then AUXCLKDIVSEL
//                (/1 /2 /4 /8 /3 /5 /6 /7)
//   CMCLK      = (CMDIVSRCSEL ? PLLRAWCLK : AUXPLLCLK) / (CMCLKDIV + 1)              [A-C8]
struct ClockState {
  double intosc1_hz = 10e6;
  double intosc2_hz = 10e6;
  double xtal_hz = 25e6;          // board parameter (Hakan's board / TI controlCARD: 25 MHz)
  bool xtal_on = true;            // XTALCR.OSCOFF = 0 and CLKSRCCTL1.XTALOFF = 0 [A-C1]
  double oscclk_hz = 10e6;
  double pllraw_hz = 0;           // SYSPLL output (0 when the PLL is off)
  double pllsysclk_hz = 10e6;
  double sysclk_hz = 2.5e6;
  double lspclk_hz = 625e3;
  double auxoscclk_hz = 10e6;
  double auxpllraw_hz = 0;        // AUXPLL output (0 when off)
  double auxpllclk_hz = 10e6;
  double cmclk_hz = 10e6;
  double x_hz() const { return xtal_on ? xtal_hz : 0.0; }
};

class ClockCfg : public RegBank16 {   // CLKCFG frame 0x5D200 (EALLOW protected)
 public:
  ClockCfg();
  void reset() override;
  void advance(uint64_t ps) override { now_ps_ += ps; }
  const ClockState& clocks() const { return st_; }
  ClockState& clocks_mut() { return st_; }
  void recompute();
  std::function<void()> on_change;    // a clock changed
 private:
  uint16_t x1cnt() const;
  ClockState st_;
  uint64_t now_ps_ = 0;               // own time (X1 counter)
  uint64_t x1_start_ps_ = 0;          // X1 counter restarted (clear released / crystal on)
  bool x1_clear_ = false;
  bool x1_saturated_ = true;
};

// CPUSYS frame 0x5D300 (F2838x offsets): peripheral clock gates (storage), TMR2CLKCTL,
// RESC (reset cause).
class CpuSys : public RegBank16 {
 public:
  CpuSys();
  unsigned tmr2_src() const { return get(0x7C) & 7; }
  unsigned tmr2_prescale() const { return (get(0x7C) >> 3) & 7; }
};

}  // namespace dt::soc::f28388d
