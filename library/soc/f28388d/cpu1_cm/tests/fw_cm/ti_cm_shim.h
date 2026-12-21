/* SPDX-License-Identifier: Apache-2.0
   Lets C2000Ware's f2838x driverlib_cm (written for TI's ARM compiler) build with
   arm-none-eabi-gcc unchanged: forced in with -include. TI compiler keywords and intrinsics
   are declared here and implemented in ti_cm_shim.c. */
#ifndef TI_CM_SHIM_H
#define TI_CM_SHIM_H
#include <stdint.h>
#define __interrupt
uint32_t __get_PRIMASK(void);
uint32_t _disable_interrupts(void);
uint32_t _enable_interrupts();
uint32_t _disable_IRQ();
uint32_t _enable_IRQ();
uint32_t _set_interrupt_priority(uint32_t);
#endif
