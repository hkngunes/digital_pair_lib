// SPDX-License-Identifier: Apache-2.0
// Register access sequences of real TM4C123 firmware, replayed against the model.
//   - tivaware_clock_set / tivaware_clock_get: TivaWare 2.1 driverlib/sysctl.c
//     SysCtlClockSet() and SysCtlClockGet() (TM4C123 path), same register writes
//     and the same polling loops with their iteration limits.
//   - valvano_pll_init: the widely used bare-metal PLL_Init() for the LaunchPad
//     (Valvano, "Embedded Systems: Introduction to ARM Cortex-M", PLL.c), 80 MHz.
// Bus is any object with read(off) / write(off, v); each access advances time.
#pragma once

#include <cstdint>

#include "dt/soc/tm4c123/sysctl/sysctl_regs.hpp"

namespace fw {
using namespace dt::soc::tm4c123::sysctl;

// TivaWare sysctl.h constants
constexpr uint32_t SYSCTL_SYSDIV_1 = 0x07800000, SYSCTL_SYSDIV_4 = 0x01C00000, SYSCTL_SYSDIV_5 = 0x02400000;
constexpr uint32_t SYSCTL_SYSDIV_2_5 = 0xC1000000;
constexpr uint32_t SYSCTL_USE_PLL = 0x00000000, SYSCTL_USE_OSC = 0x00003800;
constexpr uint32_t SYSCTL_XTAL_16MHZ = 0x00000540;
constexpr uint32_t SYSCTL_OSC_MAIN = 0x00000000, SYSCTL_OSC_INT = 0x00000010;
constexpr uint32_t SYSCTL_MAIN_OSC_DIS = 0x00000001;

// Returns false if a loop timed out (as TivaWare would silently do).
template <typename Bus>
bool tivaware_clock_set(Bus& b, uint32_t cfg) {
  using namespace bits;
  uint32_t rcc = b.read(reg::RCC), rcc2 = b.read(reg::RCC2);
  rcc |= RCC_BYPASS;
  rcc &= ~RCC_USESYSDIV;
  rcc2 |= RCC2_BYPASS2;
  b.write(reg::RCC, rcc);
  b.write(reg::RCC2, rcc2);
  if ((rcc & RCC_MOSCDIS) && !(cfg & SYSCTL_MAIN_OSC_DIS)) {
    rcc &= (~RCC_MOSCDIS | (cfg & SYSCTL_MAIN_OSC_DIS));
    b.write(reg::MISC, INT_MOSCPUP);
    b.write(reg::RCC, rcc);
    uint32_t delay = 524288;
    while ((b.read(reg::RIS) & INT_MOSCPUP) == 0) {
      if (--delay == 0) break;
    }
    if (delay == 0) return false;
  }
  rcc &= ~(RCC_XTAL_M | RCC_OSCSRC_M);
  rcc |= cfg & (RCC_XTAL_M | RCC_OSCSRC_M);
  rcc2 &= ~(RCC2_USERCC2 | RCC2_OSCSRC2_M);
  rcc2 |= cfg & (RCC2_USERCC2 | RCC_OSCSRC_M);
  rcc2 |= (cfg & 0x00000008) << 3;
  b.write(reg::RCC, rcc);
  b.write(reg::RCC2, rcc2);
  rcc &= ~RCC_PWRDN;
  rcc |= cfg & RCC_PWRDN;
  rcc2 &= ~RCC2_PWRDN2;
  rcc2 |= cfg & RCC2_PWRDN2;
  b.write(reg::MISC, INT_PLLL);
  if (rcc2 & RCC2_USERCC2) {
    b.write(reg::RCC2, rcc2);
    b.write(reg::RCC, rcc);
  } else {
    b.write(reg::RCC, rcc);
    b.write(reg::RCC2, rcc2);
  }
  rcc &= ~(RCC_SYSDIV_M | RCC_USESYSDIV | RCC_MOSCDIS);
  rcc |= cfg & (RCC_SYSDIV_M | RCC_USESYSDIV | RCC_MOSCDIS);
  rcc2 &= ~RCC2_SYSDIV2_M;
  rcc2 |= cfg & RCC2_SYSDIV2_M;
  if (cfg & RCC2_DIV400) {
    rcc |= RCC_USESYSDIV;
    rcc2 &= ~RCC_USESYSDIV;
    rcc2 |= cfg & (RCC2_DIV400 | RCC2_SYSDIV2LSB);
  } else {
    rcc2 &= ~RCC2_DIV400;
  }
  bool locked = true;
  if (!(cfg & RCC_BYPASS)) {
    uint32_t delay;
    for (delay = 32768; delay > 0; delay--)
      if (b.read(reg::PLLSTAT) & PLLSTAT_LOCK) break;
    locked = delay > 0;
    rcc &= ~RCC_BYPASS;
    rcc2 &= ~RCC2_BYPASS2;
  }
  b.write(reg::RCC, rcc);
  b.write(reg::RCC2, rcc2);
  return locked;
}

template <typename Bus>
uint32_t tivaware_clock_get(Bus& b) {
  using namespace bits;
  const uint32_t rcc0 = b.read(reg::RCC), rcc2 = b.read(reg::RCC2);
  uint32_t rcc = rcc0, clk = 0, max = 0xFFFFFFFFu;
  switch ((rcc2 & RCC2_USERCC2) ? (rcc2 & RCC2_OSCSRC2_M) : (rcc & RCC_OSCSRC_M)) {
    case 0x00: clk = kXtalHz[(rcc & RCC_XTAL_M) >> RCC_XTAL_S]; break;
    case 0x10: clk = 16000000; break;
    case 0x20: clk = 16000000 / 4; break;
    case 0x30: clk = 30000; break;
    case 0x70: clk = 32768; break;
    default: return 0;
  }
  const bool pll = ((rcc2 & RCC2_USERCC2) && !(rcc2 & RCC2_BYPASS2)) ||
                   (!(rcc2 & RCC2_USERCC2) && !(rcc & RCC_BYPASS));
  if (pll) {
    const uint32_t f0 = b.read(reg::PLLFREQ0), f1 = b.read(reg::PLLFREQ1);
    clk /= ((((f1 & 0x1F00) >> 8) + 1) * ((f1 & 0x1F) + 1) * 2);
    clk = (clk * (f0 & 0x3FF)) + ((clk * ((f0 & 0xFFC00) >> 10)) >> 10);
    rcc |= RCC_USESYSDIV;
    switch (b.read(reg::DC1) & 0x0000F000) {
      case 0x1000: max = 80000000; break;
      case 0x2000: max = 66666666; break;
      case 0x3000: max = 50000000; break;
      case 0x4000: max = 40000000; break;
      case 0x7000: max = 25000000; break;
      case 0x9000: max = 20000000; break;
      default: break;
    }
  }
  if (rcc & RCC_USESYSDIV) {
    if (rcc2 & RCC2_USERCC2) {
      if ((rcc2 & RCC2_DIV400) && pll)
        clk = (clk * 2) / (((rcc2 & (RCC2_SYSDIV2_M | RCC2_SYSDIV2LSB)) >> 22) + 1);
      else
        clk /= (((rcc2 & RCC2_SYSDIV2_M) >> 23) + 1);
    } else {
      clk /= (((rcc & RCC_SYSDIV_M) >> 23) + 1);
    }
  }
  return max < clk ? max : clk;
}

// Valvano PLL_Init(): 80 MHz from the 16 MHz crystal, polls RIS.PLLLRIS.
// Note: never clears RCC.MOSCDIS (A-12). Returns false if the poll limit hit.
template <typename Bus>
bool valvano_pll_init(Bus& b, unsigned poll_limit = 1000000) {
  b.write(reg::RCC2, b.read(reg::RCC2) | 0x80000000);               // USERCC2
  b.write(reg::RCC2, b.read(reg::RCC2) | 0x00000800);               // BYPASS2
  b.write(reg::RCC, (b.read(reg::RCC) & ~0x000007C0u) + 0x00000540); // XTAL 16 MHz
  b.write(reg::RCC2, b.read(reg::RCC2) & ~0x00000070u);             // OSCSRC2 = MOSC
  b.write(reg::RCC2, b.read(reg::RCC2) & ~0x00002000u);             // PWRDN2 = 0
  b.write(reg::RCC2, b.read(reg::RCC2) | 0x40000000);               // DIV400
  b.write(reg::RCC2, (b.read(reg::RCC2) & ~0x1FC00000u) + (4u << 22)); // 400/(4+1) = 80 MHz
  unsigned n = 0;
  while ((b.read(reg::RIS) & 0x00000040) == 0)
    if (++n > poll_limit) return false;
  b.write(reg::RCC2, b.read(reg::RCC2) & ~0x00000800u);             // BYPASS2 = 0
  return true;
}

}  // namespace fw
