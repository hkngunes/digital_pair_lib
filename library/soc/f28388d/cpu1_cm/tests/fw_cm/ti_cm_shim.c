/* SPDX-License-Identifier: Apache-2.0
   TI ARM compiler intrinsics used by driverlib_cm (cpu.h), for arm-none-eabi-gcc. */
#include "ti_cm_shim.h"

uint32_t __get_PRIMASK(void) { uint32_t r; __asm volatile("mrs %0, primask" : "=r"(r)); return r; }
uint32_t _disable_interrupts(void) { uint32_t r = __get_PRIMASK(); __asm volatile("cpsid i" ::: "memory"); return r; }
uint32_t _enable_interrupts() { uint32_t r = __get_PRIMASK(); __asm volatile("cpsie i" ::: "memory"); return r; }
uint32_t _disable_IRQ() { return _disable_interrupts(); }
uint32_t _enable_IRQ() { return _enable_interrupts(); }
uint32_t _set_interrupt_priority(uint32_t p) {
  uint32_t r; __asm volatile("mrs %0, basepri\n msr basepri, %1" : "=&r"(r) : "r"(p) : "memory"); return r;
}
