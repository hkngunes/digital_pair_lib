// SPDX-License-Identifier: Apache-2.0
// Host replacement of C2000Ware sysctl.h: only what can.h / mcan.h use.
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
#endif
