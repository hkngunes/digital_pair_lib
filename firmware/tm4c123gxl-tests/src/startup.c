/* Startup, vector table, interrupt dispatch and the HardFault recovery path. */
#include <stdint.h>
#include "tm4c123_regs.h"
#include "report.h"
#include "board.h"
#include "tests.h"

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;
int main(void);

#define NUM_VECTORS 155 /* 16 system + 139 device interrupts (IRQ 0..138) */

/* run-time handler table, indexed by exception number (IRQ n = 16 + n) */
isr_fn g_vec[NUM_VECTORS];
volatile uint32_t g_unexpected_irq, g_unexpected_count;

volatile int g_guard_armed;
dt_jmp_buf g_guard_jb;
volatile uint32_t g_fault_cfsr, g_fault_hfsr, g_fault_bfar, g_fault_pc, g_fault_count;

void set_irq_handler(unsigned irq, isr_fn fn)
{
    g_vec[16 + irq] = fn;
}

void set_exc_handler(unsigned exc, isr_fn fn)
{
    g_vec[exc] = fn;
}

void irq_dispatch(void)
{
    uint32_t ipsr;
    __asm volatile("mrs %0, ipsr" : "=r"(ipsr));
    ipsr &= 0x1FFu;
    isr_fn f = ipsr < NUM_VECTORS ? g_vec[ipsr] : 0;
    if (f) {
        f();
        return;
    }
    g_unexpected_irq = ipsr;
    g_unexpected_count++;
    if (ipsr >= 16) {
        nvic_disable(ipsr - 16); /* stop an interrupt storm */
    } else if (ipsr == 15) {
        R32(STK_CTRL) &= ~2u; /* SysTick interrupt off */
    }
}

/* SVC: r0 of the caller is returned + 1, svc number recorded (see t_core.c) */
volatile uint32_t g_svc_number, g_svc_count;

void svc_c(uint32_t *frame)
{
    uint16_t insn = *(uint16_t *)(frame[6] - 2);
    g_svc_number = insn & 0xFFu;
    g_svc_count++;
    frame[0] = frame[0] + 1u;
}

__attribute__((naked)) void SVC_Handler(void)
{
    __asm volatile("tst lr, #4      \n"
                   "ite eq          \n"
                   "mrseq r0, msp   \n"
                   "mrsne r0, psp   \n"
                   "b svc_c         \n");
}

static void fault_trampoline(void)
{
    dt_longjmp(&g_guard_jb, 1);
}

void hardfault_c(uint32_t *frame, uint32_t exc_return)
{
    g_fault_cfsr = R32(SCB_CFSR);
    g_fault_hfsr = R32(SCB_HFSR);
    g_fault_bfar = R32(SCB_BFAR);
    g_fault_pc = frame[6];
    g_fault_count++;
    R32(SCB_CFSR) = g_fault_cfsr; /* write-1-to-clear */
    R32(SCB_HFSR) = g_fault_hfsr;
    if (g_guard_armed && (exc_return & 8u)) { /* fault came from thread mode */
        g_guard_armed = 0;
        frame[6] = (uint32_t)(uintptr_t)fault_trampoline;
        frame[7] = 0x01000000u; /* Thumb, no IT state */
        return;                 /* exception return -> trampoline */
    }
    out_printf("\r\nFATAL hardfault cfsr=0x%08x hfsr=0x%08x bfar=0x%08x pc=0x%08x lr=0x%08x\r\nEND fatal\r\n",
               g_fault_cfsr, g_fault_hfsr, g_fault_bfar, frame[6], frame[5]);
    uart0_flush();
    for (;;) {
        leds_set(LED_R);
        for (volatile uint32_t i = 0; i < 400000u; i++) {}
        leds_set(0);
        for (volatile uint32_t i = 0; i < 400000u; i++) {}
    }
}

__attribute__((naked)) void HardFault_Handler(void)
{
    __asm volatile("tst lr, #4      \n"
                   "ite eq          \n"
                   "mrseq r0, msp   \n"
                   "mrsne r0, psp   \n"
                   "mov r1, lr      \n"
                   "b hardfault_c   \n");
}

void Reset_Handler(void)
{
    /* FPU on before any compiler-generated FP instruction */
    R32(SCB_CPACR) |= 0x00F00000u;
    __asm volatile("dsb\n isb" ::: "memory");
    uint32_t *s = &_sidata, *d = &_sdata;
    while (d < &_edata) {
        *d++ = *s++;
    }
    for (d = &_sbss; d < &_ebss; d++) {
        *d = 0;
    }
    for (unsigned i = 0; i < NUM_VECTORS; i++) {
        g_vec[i] = 0;
    }
    main();
    for (;;) {}
}

typedef void (*vec_t)(void);
__attribute__((section(".vectors"), used)) const vec_t g_vector_table[NUM_VECTORS] = {
    [0] = (vec_t)(uintptr_t)&_estack,
    [1] = Reset_Handler,
    [2] = irq_dispatch, /* NMI */
    [3] = HardFault_Handler,
    [4] = irq_dispatch,
    [5] = irq_dispatch,
    [6] = irq_dispatch,
    [11] = SVC_Handler,
    [12] = irq_dispatch,
    [14] = irq_dispatch, /* PendSV */
    [15] = irq_dispatch, /* SysTick */
    [16 ... NUM_VECTORS - 1] = irq_dispatch,
};
