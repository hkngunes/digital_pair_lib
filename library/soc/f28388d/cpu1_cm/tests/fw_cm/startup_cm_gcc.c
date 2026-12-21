/* SPDX-License-Identifier: Apache-2.0
   CM start-up for arm-none-eabi-gcc, laid out like C2000Ware's startup_cm.c (_FLASH):
   .resetisr at 0x00200000 (the boot ROM's flash entry) branches to the C start-up; the flash
   vector table (.vftable) is installed by main through Interrupt_setVectorTableOffset. */
#include <stdint.h>

extern uint32_t __stack_end, __data_load, __data_start, __data_end, __bss_start, __bss_end;
extern int main(void);
void cm_c_int00(void);
static void default_isr(void) { for (;;) {} }
static void fault_isr(void) { for (;;) {} }

__attribute__((section(".resetisr"), naked, used)) void resetISR(void) {
  __asm volatile("b.w cm_c_int00");
}

void cm_c_int00(void) {
  __asm volatile("ldr sp, =__stack_end");
  for (uint32_t *s = &__data_load, *d = &__data_start; d < &__data_end;) *d++ = *s++;
  for (uint32_t* d = &__bss_start; d < &__bss_end;) *d++ = 0;
  main();
  for (;;) {}
}

#define D default_isr
__attribute__((section(".vftable"), used)) void (*vectorTableFlash[80])(void) = {
    (void (*)(void))(uintptr_t)&__stack_end, resetISR, D, fault_isr, D, D, D, 0, 0, 0, 0, D, D, 0, D, D,
    D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D,
    D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D};
