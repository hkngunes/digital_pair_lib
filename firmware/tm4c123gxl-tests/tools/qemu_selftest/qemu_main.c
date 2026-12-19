/* Self-test of the firmware framework (fault guard, setjmp, reporting, exceptions,
 * NVIC, SysTick, FPU) on QEMU mps2-an386 (Cortex-M4F). TM4C peripherals are not
 * modelled there, so only the core and FPU cases run. Output: CMSDK UART0. */
#include "tm4c123_regs.h"
#include "report.h"
#include "board.h"
#include "tests.h"

#define CMSDK_UART0 0x40004000u
void uart0_init(uint32_t sysclk_hz, uint32_t baud)
{
  R32(CMSDK_UART0 + 0x10) = 16;      /* BAUDDIV */
  R32(CMSDK_UART0 + 0x08) = 1;       /* CTRL: TX enable */
}
void out_char(char c)
{
  while (R32(CMSDK_UART0 + 0x04) & 1u) {}
  R32(CMSDK_UART0 + 0x00) = (uint8_t)c;
}
void uart0_flush(void) {}

static void exit_qemu(void)
{
  register uint32_t r0 __asm("r0") = 0x18;
  register uint32_t r1 __asm("r1") = 0x20026;
  __asm volatile ("bkpt 0xab" : : "r"(r0), "r"(r1) : "memory");
}

int main(void)
{
  g_sysclk_hz = 25000000u;
  tb_start();
  uart0_init(g_sysclk_hz, 115200);
  out_printf("BEGIN qemu-selftest\r\n");
  t_suite("core");
  core_portable_cases();
  suite_fpu();
  t_summary();
  out_printf("END %s\r\n", t_fail_count() ? "FAIL" : "PASS");
  exit_qemu();
  for (;;) {}
}
