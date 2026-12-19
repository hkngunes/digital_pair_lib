/* Test suites. Each suite prints its own SUITE/TEST/GOLD/REG/VAL lines. */
#ifndef TESTS_H
#define TESTS_H
#include <stdint.h>

typedef void (*isr_fn)(void);
void set_irq_handler(unsigned irq, isr_fn fn);   /* device IRQ number (NVIC input) */
void set_exc_handler(unsigned exc, isr_fn fn);   /* exception number 2..15 */
extern volatile uint32_t g_svc_number, g_svc_count;

void suite_boot(void);       /* reset values captured before init, IDs */
void suite_core(void);       /* ALU, NVIC, SysTick, exceptions, faults, SCB IDs */
void core_portable_cases(void);
void suite_fpu(void);
void suite_mem(void);        /* SRAM, bit-band, flash program/erase/persistence, EEPROM */
void suite_sysctl(void);     /* PLL, clock measurement, peripheral present */
void suite_gpio(void);
void suite_uart(void);
void suite_timer(void);      /* GPTM, wide timer, watchdog */
void suite_adc(void);
void suite_ssi(void);
void suite_i2c(void);
void suite_pwm(void);
void suite_qei(void);
void suite_interactive(void);/* SW1/SW2 presses (emulator test system can press them) */
void suite_reset(void);      /* software and watchdog reset (build RESET_TESTS=1) */
#ifdef FULL_SUITES
void suite_udma(void);
void suite_hib(void);
void suite_can(void);
void suite_usb(void);
#endif
#endif
