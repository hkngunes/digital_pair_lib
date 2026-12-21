// SPDX-License-Identifier: Apache-2.0
// Host replacement of C2000Ware sysctl.h: only what can.h / mcan.h / epwm.h use.
#ifndef SYSCTL_H
#define SYSCTL_H
#include <stdbool.h>
#include <stdint.h>
#include "cpu.h"
#include "inc/hw_memmap.h"
#include "inc/hw_sysctl.h"
#include "inc/hw_types.h"
#define SYSCTL_CLKSRCCTL_DELAY SysCtl_delay(60)
// SysCtl_delay(n) waits about 5n + 9 cycles on the device: let simulated time pass.
static inline void SysCtl_delay(uint32_t count) {
  for (uint32_t i = 0; i < count / 4 + 1; ++i) dtshim::world().tick();
}
#ifndef SYSCTL_REGWRITE_DELAY
#define SYSCTL_REGWRITE_DELAY
#endif
// epwm.h (M6): EPWM clock divider (sysctl.h SysCtl_setEPWMClockDivider)
typedef enum { SYSCTL_EPWMCLK_DIV_1, SYSCTL_EPWMCLK_DIV_2 } SysCtl_EPWMCLKDivider;
static inline void SysCtl_setEPWMClockDivider(SysCtl_EPWMCLKDivider divider) {
  HWREGH(CLKCFG_BASE + SYSCTL_O_PERCLKDIVSEL) =
      (HWREGH(CLKCFG_BASE + SYSCTL_O_PERCLKDIVSEL) & ~SYSCTL_PERCLKDIVSEL_EPWMCLKDIV_M) | (uint16_t)divider;
}
#endif
