/* Exception/NVIC/SysTick/MPU/FPU-context scenario test. Output must be identical
   on QEMU mps2-an386 (reference) and on the Cortex-M4F model (expected file). */
#include "rt.h"

extern uint32_t _estack, _etext, _sdata, _edata, _sbss, _ebss;
volatile uint32_t log_buf[64];
volatile uint32_t log_n;
static void lg(uint32_t v) { if (log_n < 64) log_buf[log_n++] = v; }

volatile uint32_t svc_seen, systicks, fault_cfsr, fault_hfsr, fault_addr, fault_count, ret_lr;
volatile float fp_in_isr;

/* ---- handlers ---- */
void SVC_Handler_C(uint32_t* frame) {
  uint8_t imm = ((uint8_t*)frame[6])[-2];          /* SVC immediate from the instruction */
  svc_seen = imm;
  frame[0] = frame[0] * 2 + imm;                    /* return value in r0 */
  if (imm == 7) { uint32_t c; __asm__ volatile("mrs %0, control" : "=r"(c)); __asm__ volatile("msr control, %0" :: "r"(c & ~1u)); }  /* back to privileged */
}
__attribute__((naked)) void SVC_Handler(void) {
  __asm__ volatile("tst lr, #4\n ite eq\n mrseq r0, msp\n mrsne r0, psp\n b SVC_Handler_C");
}
void PendSV_Handler(void) { lg(0x14); }
void SysTick_Handler(void) { systicks++; if (systicks == 5) SYST_CSR = 0; }
void IRQ0_Handler(void) {
  lg(0x100 | (SCB_ICSR & 0x1FF));
  lg(NVIC_IABR(0));
  NVIC_ISPR(0) = 1u << 1;                          /* pend higher-priority IRQ1 -> nests */
  lg(0x101);
}
void IRQ1_Handler(void) { lg(0x200 | (SCB_ICSR & 0x1FF)); lg((SCB_ICSR >> 11) & 1); }
void IRQ2_Handler(void) {                         /* FP use in handler with lazy stacking */
  uint32_t lr; __asm__ volatile("mov %0, lr" : "=r"(lr)); ret_lr = lr;
  lg(FPCCR & 0x1);                                  /* LSPACT before FP use */
  volatile float x = 3.0f; fp_in_isr = x * 2.0f;
  __asm__ volatile("vmov.f32 s0, #1.0" ::: "s0");
  lg(FPCCR & 0x1);
}
void IRQ3_Handler(void) { lg(0x300); }
void IRQ4_Handler(void) { lg(0x400); }

void Fault_C(uint32_t* frame, uint32_t which) {
  fault_count++;
  fault_cfsr = SCB_CFSR; fault_hfsr = SCB_HFSR;
  fault_addr = (fault_cfsr & 0x80) ? SCB_MMFAR : (fault_cfsr & 0x8000) ? SCB_BFAR : 0;
  lg(0xF00 | which);
  SCB_CFSR = fault_cfsr; SCB_HFSR = fault_hfsr;    /* W1C */
  uint16_t op = *(uint16_t*)frame[6];
  frame[6] += ((op >> 11) >= 0x1D) ? 4 : 2;         /* skip faulting instruction */
}
#define FAULT_STUB(name, n) __attribute__((naked)) void name(void) { \
  __asm__ volatile("tst lr, #4\n ite eq\n mrseq r0, msp\n mrsne r0, psp\n movs r1, #" #n "\n b Fault_C"); }
FAULT_STUB(HardFault_Handler, 3)
FAULT_STUB(MemManage_Handler, 4)
FAULT_STUB(BusFault_Handler, 5)
FAULT_STUB(UsageFault_Handler, 6)
void Default_Handler(void) { puts0("unexpected exception\n"); exit_fail(); }

void reset_handler(void);
__attribute__((section(".vectors"), used)) void (*const vectors[16 + 8])(void) = {
  (void (*)(void))&_estack, reset_handler, Default_Handler, HardFault_Handler, MemManage_Handler, BusFault_Handler,
  UsageFault_Handler, 0, 0, 0, 0, SVC_Handler, Default_Handler, 0, PendSV_Handler, SysTick_Handler,
  IRQ0_Handler, IRQ1_Handler, IRQ2_Handler, IRQ3_Handler, IRQ4_Handler, Default_Handler, Default_Handler, Default_Handler};

static uint32_t svc3(uint32_t a) { register uint32_t r0 __asm__("r0") = a; __asm__ volatile("svc 3" : "+r"(r0) :: "memory"); return r0; }

uint32_t psp_stack[128] __attribute__((aligned(8)));
uint32_t protected_word __attribute__((aligned(32)));

int main(void) {
  /* 1. SVC */
  put_hex("svc_ret", svc3(20));
  put_hex("svc_imm", svc_seen);

  /* 2. NVIC priorities, nesting, ICSR, IABR */
  SCB_AIRCR = 0x05FA0000 | (3 << 8);               /* PRIGROUP 3: 4 bits group (implemented bits only) */
  NVIC_IPR8(0) = 0xA0; NVIC_IPR8(1) = 0x40; NVIC_IPR8(3) = 0x60; NVIC_IPR8(4) = 0x60;
  put_hex("ipr0", REG(0xE000E400));
  NVIC_ISER(0) = 0x1F;
  put_hex("iser", NVIC_ISER(0) & 0x1F);
  log_n = 0;
  NVIC_STIR = 0;                                    /* software trigger IRQ0 */
  DSB_ISB();
  for (uint32_t i = 0; i < log_n; ++i) put_hex("nest", log_buf[i]);

  /* 3. PRIMASK and BASEPRI */
  log_n = 0;
  __asm__ volatile("cpsid i" ::: "memory");
  NVIC_ISPR(0) = 1u << 3;
  put_hex("pend_masked", NVIC_ISPR(0) & 0x1F);
  put_hex("icsr_masked", SCB_ICSR & 0x1FF000);
  __asm__ volatile("cpsie i" ::: "memory");
  DSB_ISB();
  put_hex("log_after_cpsie", log_n ? log_buf[0] : 0);
  log_n = 0;
  uint32_t bp = 0x60; __asm__ volatile("msr basepri, %0" :: "r"(bp));
  NVIC_ISPR(0) = (1u << 4);                         /* prio 0x60 == basepri -> masked */
  DSB_ISB();
  put_hex("basepri_masked", log_n);
  bp = 0; __asm__ volatile("msr basepri, %0" :: "r"(bp));
  DSB_ISB();
  put_hex("basepri_released", log_n ? log_buf[0] : 0);

  /* 4. PendSV via ICSR, SysTick interrupt count */
  log_n = 0;
  SCB_ICSR = 1u << 28;
  DSB_ISB();
  put_hex("pendsv", log_n ? log_buf[0] : 0);
  SYST_RVR = 999; SYST_CVR = 0; SYST_CSR = 7;
  while (systicks < 5) __asm__ volatile("wfi");
  put_hex("systicks", systicks);
  put_hex("syst_csr", SYST_CSR & 0x7);

  /* 5. Faults: UsageFault (UDF), DIV0, unaligned, escalation, bus fault */
  SCB_SHCSR |= (1u << 16) | (1u << 17) | (1u << 18);
  log_n = 0;
  __asm__ volatile("udf #1");
  put_hex("udf_cfsr", fault_cfsr);
  SCB_CCR |= (1u << 4) | (1u << 3);                 /* DIV_0_TRP, UNALIGN_TRP */
  volatile uint32_t zero = 0, x = 5;
  volatile uint32_t q = x / zero; (void)q;
  put_hex("div0_cfsr", fault_cfsr);
  volatile uint32_t* un = (volatile uint32_t*)((uint32_t)&psp_stack[4] + 1);
  volatile uint32_t uv = *un; (void)uv;
  put_hex("unaligned_cfsr", fault_cfsr);
  SCB_CCR &= ~((1u << 4) | (1u << 3));
  uv = *un;                                          /* allowed now */
  put_hex("unaligned_ok_faults", fault_count);
  SCB_SHCSR &= ~(1u << 18);                          /* UsageFault disabled -> HardFault FORCED */
  __asm__ volatile("udf #2");
  put_hex("forced_hfsr", fault_hfsr);
  put_hex("forced_cfsr", fault_cfsr);
  SCB_SHCSR |= (1u << 18);
  log_n = 0;
  for (uint32_t i = 0; i < log_n; ++i) put_hex("flog", log_buf[i]);

  /* 6. FP context: lazy stacking, EXC_RETURN with FPCA */
  log_n = 0;
  register float keep __asm__("s0") = 42.0f;
  __asm__ volatile("vadd.f32 %0, %0, %0" : "+t"(keep));   /* thread uses FP -> FPCA=1 */
  NVIC_ISPR(0) = 1u << 2;
  DSB_ISB();
  uint32_t kbits; __asm__ volatile("vmov %0, %1" : "=r"(kbits) : "t"(keep));
  put_hex("s0_after_isr", kbits);
  put_hex("isr_exc_return", ret_lr);
  put_hex("lspact_log0", log_buf[0]);
  put_hex("lspact_log1", log_buf[1]);
  put_hex("fp_in_isr", *(uint32_t*)&fp_in_isr);
  uint32_t ctrl; __asm__ volatile("mrs %0, control" : "=r"(ctrl));
  put_hex("control_fpca", ctrl);

  /* 7. PSP + unprivileged thread, SVC back */
  uint32_t top = (uint32_t)&psp_stack[128];
  __asm__ volatile("msr psp, %0\n mrs r1, control\n orr r1, r1, #3\n msr control, r1\n isb" :: "r"(top) : "r1", "memory");
  __asm__ volatile("mrs %0, control" : "=r"(ctrl));
  put_hex("control_user", ctrl & 3);
  volatile uint32_t ppb = SCB_CPACR;               /* unprivileged PPB access -> BusFault */
  (void)ppb;
  put_hex("user_ppb_cfsr", fault_cfsr);
  __asm__ volatile("svc 7" ::: "r0", "memory");    /* handler clears nPRIV */
  __asm__ volatile("mrs %0, control" : "=r"(ctrl));
  put_hex("control_after_svc", ctrl & 3);
  __asm__ volatile("mrs r1, control\n bic r1, r1, #2\n msr control, r1\n isb" ::: "r1", "memory");

  /* 8. MPU: region 0 = whole map RW (priv & user), region 1 = protected_word, priv-only */
  MPU_RBAR = 0x00000000 | 0x10 | 0; MPU_RASR = (3u << 24) | (31u << 1) | 1;
  MPU_RBAR = (uint32_t)&protected_word | 0x10 | 1; MPU_RASR = (1u << 24) | (4u << 1) | 1;   /* 32 bytes, AP=priv RW */
  MPU_CTRL = 1 | 4;
  DSB_ISB();
  protected_word = 0x1234;                          /* privileged: OK */
  __asm__ volatile("msr psp, %0\n mrs r1, control\n orr r1, r1, #3\n msr control, r1\n isb" :: "r"(top) : "r1", "memory");
  fault_cfsr = 0;
  protected_word = 0x5678;                          /* unprivileged: MemManage */
  put_hex("mpu_cfsr", fault_cfsr);
  put_hex("mpu_mmfar_ok", fault_addr == (uint32_t)&protected_word);
  __asm__ volatile("svc 7" ::: "r0", "memory");
  __asm__ volatile("mrs r1, control\n bic r1, r1, #2\n msr control, r1\n isb" ::: "r1", "memory");
  MPU_CTRL = 0;
  put_hex("protected_word", protected_word);

  /* 9. LDREX/STREX and exception clearing the monitor */
  uint32_t res;
  __asm__ volatile("ldrex r1, [%1]\n add r1, r1, #1\n strex %0, r1, [%1]" : "=&r"(res) : "r"(&protected_word) : "r1", "memory");
  put_hex("strex_ok", res);
  __asm__ volatile("ldrex r1, [%1]\n svc 3\n strex %0, r1, [%1]" : "=&r"(res) : "r"(&protected_word) : "r0", "r1", "memory");
  put_hex("strex_after_exc", res);

  /* 10. Bit-band alias in SRAM */
  volatile uint32_t* bb = (volatile uint32_t*)(0x22000000 + (((uint32_t)&protected_word - 0x20000000) * 32) + 4 * 3);
  protected_word = 0;
  *bb = 1;
  put_hex("bitband_set", protected_word);
  put_hex("bitband_read", bb[1]);

  /* 11. Fault counts */
  put_hex("fault_count", fault_count);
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
