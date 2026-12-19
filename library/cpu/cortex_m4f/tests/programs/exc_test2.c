/* Second scenario: VTOR relocation to RAM, sub-priority ordering (PRIGROUP),
   same-priority ordering by number, NMI pend, ICPR, tail-chaining order,
   SLEEPONEXIT-free WFI wake with PRIMASK set, CONTROL/SPSEL, FPCCR lazy off. */
#include "rt.h"

extern uint32_t _estack, _etext, _sdata, _edata, _sbss, _ebss;
volatile uint32_t lg_buf[32], lg_n;
static void lg(uint32_t v) { if (lg_n < 32) lg_buf[lg_n++] = v; }

void irq_common(void) { lg(SCB_ICSR & 0x1FF); }
void NMI_Handler(void) { lg(0x2); }
void Default_Handler(void) { puts0("unexpected\n"); exit_fail(); }
void reset_handler(void);
void HardFault_Handler(void) { puts0("hardfault\n"); put_hex("cfsr", SCB_CFSR); put_hex("hfsr", SCB_HFSR); exit_fail(); }

__attribute__((section(".vectors"), used)) void (*const vectors[16])(void) = {
  (void (*)(void))&_estack, reset_handler, NMI_Handler, HardFault_Handler, Default_Handler, Default_Handler,
  Default_Handler, 0, 0, 0, 0, Default_Handler, Default_Handler, 0, Default_Handler, Default_Handler};

/* RAM vector table. TM4C123 (155 vectors) needs 1024-byte alignment: VTABLE.OFFSET is bits 31:10 [TM4C 3.6]. */
void (*ram_vectors[64])(void) __attribute__((aligned(1024)));

int main(void) {
  for (int i = 0; i < 16; ++i) ram_vectors[i] = vectors[i];
  for (int i = 16; i < 64; ++i) ram_vectors[i] = irq_common;
  SCB_VTOR = (uint32_t)ram_vectors;
  DSB_ISB();
  put_hex("vtor_ok", SCB_VTOR == (uint32_t)ram_vectors);

  /* PRIGROUP 5: group = bits[7:6], sub = bits[5:0] (implemented bits [7:5]) */
  SCB_AIRCR = 0x05FA0000 | (5 << 8);
  put_hex("aircr", SCB_AIRCR & 0xFFFF0700);
  NVIC_IPR8(10) = 0x60;  /* group 1 sub 1 */
  NVIC_IPR8(11) = 0x40;  /* group 1 sub 0 */
  NVIC_IPR8(12) = 0x40;  /* same as 11, higher number */
  NVIC_IPR8(13) = 0x20;  /* group 0 */
  NVIC_ISER(0) = (0xFu << 10);
  __asm__ volatile("cpsid i");
  NVIC_ISPR(0) = (0xFu << 10);
  put_hex("vectpending", (SCB_ICSR >> 12) & 0x1FF);
  NVIC_ICPR(0) = 1u << 12;
  put_hex("after_icpr", (NVIC_ISPR(0) >> 10) & 0xF);
  __asm__ volatile("cpsie i");
  DSB_ISB();
  for (uint32_t i = 0; i < lg_n; ++i) put_hex("order", lg_buf[i]);

  /* NMI via ICSR.NMIPENDSET (taken even with PRIMASK) */
  lg_n = 0;
  __asm__ volatile("cpsid i");
  SCB_ICSR = 1u << 31;
  DSB_ISB();
  put_hex("nmi", lg_n ? lg_buf[0] : 0);

  /* WFI with PRIMASK=1 wakes on pending enabled IRQ but does not take it */
  lg_n = 0;
  NVIC_ISPR(0) = 1u << 10;
  __asm__ volatile("wfi");
  put_hex("wfi_woke_not_taken", lg_n);
  __asm__ volatile("cpsie i");
  DSB_ISB();
  put_hex("taken_after", lg_n ? lg_buf[0] : 0);

  /* FPCCR: disable lazy (LSPEN=0) */
  FPCCR &= ~(1u << 30);
  put_hex("fpccr", FPCCR & 0xC0000000);

  /* CONTROL.SPSEL via MSR */
  static uint32_t pstack[64] __attribute__((aligned(8)));
  __asm__ volatile("msr psp, %0\n mrs r1, control\n orr r1, r1, #2\n msr control, r1\n isb" :: "r"(&pstack[64]) : "r1", "memory");
  uint32_t sp, ctrl;
  __asm__ volatile("mov %0, sp\n mrs %1, control" : "=r"(sp), "=r"(ctrl));
  put_hex("sp_is_psp", sp <= (uint32_t)&pstack[64] && sp >= (uint32_t)&pstack[0]);
  put_hex("control", ctrl & 3);
  __asm__ volatile("mrs r1, control\n bic r1, r1, #2\n msr control, r1\n isb" ::: "r1", "memory");

  /* ID registers */
  put_hex("cpuid_part", (REG(0xE000ED00) >> 4) & 0xFFF);
  put_hex("mvfr0", REG(0xE000EF40));
  put_hex("mvfr1", REG(0xE000EF44));
  exit0();
  return 0;
}

void reset_handler(void) {
  uint32_t* src = &_etext; for (uint32_t* d = &_sdata; d < &_edata;) *d++ = *src++;
  for (uint32_t* d = &_sbss; d < &_ebss;) *d++ = 0;
  SCB_CPACR |= 0xF << 20;
  DSB_ISB();
  main();
}
