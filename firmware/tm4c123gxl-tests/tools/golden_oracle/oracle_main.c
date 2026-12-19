/* Runs golden.c under QEMU mps2-an386 (Cortex-M4F) and prints the results with
 * semihosting, to produce include/golden_expected.h. QEMU is only the reference. */
#include <stdint.h>
#include "golden.h"

static void sh_write0(const char *s)
{
  register uint32_t r0 __asm("r0") = 4;   /* SYS_WRITE0 */
  register const char *r1 __asm("r1") = s;
  __asm volatile ("bkpt 0xab" : "+r"(r0) : "r"(r1) : "memory");
}
static void sh_exit(void)
{
  register uint32_t r0 __asm("r0") = 0x18;  /* SYS_EXIT */
  register uint32_t r1 __asm("r1") = 0x20026; /* ADP_Stopped_ApplicationExit */
  __asm volatile ("bkpt 0xab" : : "r"(r0), "r"(r1) : "memory");
}
static void hex(char *b, uint32_t v) { for (int i = 7; i >= 0; i--) { b[i] = "0123456789ABCDEF"[v & 15]; v >>= 4; } }

int main(void)
{
  char line[64];
  uint32_t f[GOLDEN_FPU_N];
  const char *p = "#define GOLD_ALU 0x"; int n = 0; while (*p) line[n++] = *p++;
  hex(line + n, golden_alu()); n += 8; line[n++] = 'u'; line[n++] = '\n'; line[n] = 0; sh_write0(line);
  n = 0; p = "#define GOLD_FLAGS 0x"; while (*p) line[n++] = *p++;
  hex(line + n, golden_flags()); n += 8; line[n++] = 'u'; line[n++] = '\n'; line[n] = 0; sh_write0(line);
  golden_fpu(f);
  sh_write0("#define GOLD_FPU_INIT { \\\n");
  for (int i = 0; i < GOLDEN_FPU_N; i++) {
    n = 0; line[n++] = ' '; line[n++] = '0'; line[n++] = 'x'; hex(line + n, f[i]); n += 8;
    line[n++] = 'u'; line[n++] = ','; line[n++] = ' '; line[n++] = '\\'; line[n++] = '\n'; line[n] = 0;
    sh_write0(line);
  }
  sh_write0("}\n");
  sh_exit();
  for (;;) {}
}

/* minimal vector table + reset for mps2-an386 */
extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void)
{
  *(volatile uint32_t *)0xE000ED88u |= 0x00F00000u;
  __asm volatile ("dsb\n isb");
  uint32_t *s = &_sidata, *d = &_sdata;
  while (d < &_edata) *d++ = *s++;
  for (d = &_sbss; d < &_ebss; d++) *d = 0;
  main();
}
__attribute__((section(".vectors"), used)) const void *vt[2] = { &_estack, (void *)Reset_Handler };
