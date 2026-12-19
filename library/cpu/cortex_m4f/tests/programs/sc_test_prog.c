/* Program for the SystemC wrapper test: IRQ5 and SysTick counters, WFI loop. */
#include "rt.h"
extern uint32_t _estack, _etext, _sdata, _edata, _sbss, _ebss;
volatile uint32_t irq_count, tick_count;
void IRQ5_Handler(void) { irq_count++; }
void SysTick_Handler(void) { tick_count++; }
void Default_Handler(void) { for (;;) {} }
void reset_handler(void);
__attribute__((section(".vectors"), used)) void (*const vectors[16 + 6])(void) = {
  (void (*)(void))&_estack, reset_handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,
  Default_Handler, 0, 0, 0, 0, Default_Handler, Default_Handler, 0, Default_Handler, SysTick_Handler,
  Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler, IRQ5_Handler};
void reset_handler(void) {
  uint32_t* src = &_etext; for (uint32_t* d = &_sdata; d < &_edata;) *d++ = *src++;
  for (uint32_t* d = &_sbss; d < &_ebss;) *d++ = 0;
  NVIC_ISER(0) = 1u << 5;
  SYST_RVR = 15999; SYST_CVR = 0; SYST_CSR = 7;     /* 16000 processor cycles per tick */
  for (;;) __asm__ volatile("wfi");
}
