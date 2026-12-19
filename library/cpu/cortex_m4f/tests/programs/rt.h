/* Tiny bare-metal runtime for core test programs (QEMU mps2-an386 and m4f_run). */
#pragma once
#include <stdint.h>
#define REG(a) (*(volatile uint32_t*)(a))
#define SCB_ICSR REG(0xE000ED04)
#define SCB_VTOR REG(0xE000ED08)
#define SCB_AIRCR REG(0xE000ED0C)
#define SCB_SCR REG(0xE000ED10)
#define SCB_CCR REG(0xE000ED14)
#define SCB_SHPR1 REG(0xE000ED18)
#define SCB_SHPR2 REG(0xE000ED1C)
#define SCB_SHPR3 REG(0xE000ED20)
#define SCB_SHCSR REG(0xE000ED24)
#define SCB_CFSR REG(0xE000ED28)
#define SCB_HFSR REG(0xE000ED2C)
#define SCB_MMFAR REG(0xE000ED34)
#define SCB_BFAR REG(0xE000ED38)
#define SCB_CPACR REG(0xE000ED88)
#define FPCCR REG(0xE000EF34)
#define NVIC_ISER(n) REG(0xE000E100 + 4 * (n))
#define NVIC_ICER(n) REG(0xE000E180 + 4 * (n))
#define NVIC_ISPR(n) REG(0xE000E200 + 4 * (n))
#define NVIC_ICPR(n) REG(0xE000E280 + 4 * (n))
#define NVIC_IABR(n) REG(0xE000E300 + 4 * (n))
#define NVIC_IPR8(n) (*(volatile uint8_t*)(0xE000E400 + (n)))
#define NVIC_STIR REG(0xE000EF00)
#define SYST_CSR REG(0xE000E010)
#define SYST_RVR REG(0xE000E014)
#define SYST_CVR REG(0xE000E018)
#define MPU_CTRL REG(0xE000ED94)
#define MPU_RNR REG(0xE000ED98)
#define MPU_RBAR REG(0xE000ED9C)
#define MPU_RASR REG(0xE000EDA0)

static inline int semi(int op, const void* arg) {
  register int r0 __asm__("r0") = op;
  register const void* r1 __asm__("r1") = arg;
  __asm__ volatile("bkpt 0xAB" : "+r"(r0) : "r"(r1) : "memory");
  return r0;
}
static inline void puts0(const char* s) { semi(4, s); }
static inline void put_hex(const char* label, uint32_t v) {
  char b[64]; int i = 0;
  while (*label && i < 40) b[i++] = *label++;
  b[i++] = '=';
  for (int k = 7; k >= 0; --k) { int d = (v >> (4 * k)) & 15; b[i++] = d < 10 ? '0' + d : 'a' + d - 10; }
  b[i++] = '\n'; b[i] = 0;
  puts0(b);
}
static inline void exit0(void) { semi(0x18, (const void*)0x20026); for (;;) {} }
static inline void exit_fail(void) { semi(0x18, (const void*)0x20023); for (;;) {} }
#define DSB_ISB() __asm__ volatile("dsb\n isb" ::: "memory")
