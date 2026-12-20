// SPDX-License-Identifier: Apache-2.0
// F28379D peripherals. The device-specific part lives here: clock configuration
// (CLKCFG: oscillators, PLL with IMULT/FMULT) and CPUSYS. PIE, CPU timers, SCI and the
// watchdog are shared C2000 models (library/soc/c2000_common) and are made visible in
// this namespace under their old names.
#pragma once

#include <cstdint>
#include <functional>

#include "dt/soc/c2000/peripherals.hpp"
#include "dt/soc/f28379d/periph.hpp"

namespace dt::soc::f28379d {

using c2000::CpuTimer;
using c2000::Pie;
using c2000::Sci;
using c2000::SciFrame;
using c2000::Watchdog;

// ------------------------------------------------------------------ clocks
// Oscillators and PLL (TRM "Clock Sources"/"PLL"): OSCCLK = INTOSC2 (reset), XTAL or
// INTOSC1; PLLSYSCLK = OSCCLK * (IMULT + FMULT/4) when the PLL is enabled and
// selected; SYSCLK = PLLSYSCLK / (SYSCLKDIVSEL ? 2*SYSCLKDIVSEL : 1);
// LSPCLK = SYSCLK / (LOSPCP ? 2*LOSPCP : 1) (reset LOSPCP = 2 -> /4).
struct ClockState {
  double intosc1_hz = 10e6;
  double intosc2_hz = 10e6;
  double xtal_hz = 10e6;        // board parameter (LAUNCHXL-F28379D: 10 MHz)
  double sysclk_hz = 10e6;
  double lspclk_hz = 2.5e6;
  double auxpllclk_hz = 10e6;
  double oscclk_hz = 10e6;
};

class ClockCfg : public RegBank16 {   // CLKCFG frame 0x5D200 (EALLOW protected)
 public:
  ClockCfg();
  void reset() override;
  const ClockState& clocks() const { return st_; }
  ClockState& clocks_mut() { return st_; }
  void recompute();
  std::function<void()> on_change;    // called when SYSCLK/LSPCLK changed
 private:
  ClockState st_;
};

// CPUSYS frame 0x5D300: peripheral clock gates, TMR2CLKCTL, reset cause (storage).
class CpuSys : public RegBank16 {
 public:
  CpuSys();
  unsigned tmr2_src() const { return get(0x7C) & 7; }
  unsigned tmr2_prescale() const { return (get(0x7C) >> 3) & 7; }
};

}  // namespace dt::soc::f28379d
