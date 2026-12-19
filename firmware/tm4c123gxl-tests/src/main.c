/* EK-TM4C123GXL test firmware: the same binary runs on the board and in the digital twin.
 * Results go to UART0 (ICDI virtual COM port), 115200 8N1. See README.md. */
#include "tm4c123_regs.h"
#include "report.h"
#include "board.h"
#include "tests.h"

#ifndef FW_VERSION
#define FW_VERSION "dev"
#endif
#ifdef FULL_SUITES
#define FW_VARIANT "full"
#else
#define FW_VARIANT "core"
#endif

int main(void)
{
    take_reset_snapshot(); /* before anything is configured */
    SC(SC_RESC) = 0;       /* so the next reset cause is fresh */
    tb_start();
    clock_init_80mhz();
    tb_start();
    uart0_init(g_sysclk_hz, 115200);
    leds_init();

    out_printf("\r\nBEGIN tm4c123gxl-tests version=%s variant=%s\r\n", FW_VERSION, FW_VARIANT);
    out_printf(
        "INFO format: TEST <suite>.<case> PASS|FAIL|SKIP [detail] / GOLD / REG / VAL / SUMMARY / END\r\n");
    out_printf("INFO sysclk=%u pll_locked=%d\r\n", g_sysclk_hz, g_pll_locked);

#ifdef RESET_TESTS
    suite_reset();
#endif
    suite_boot();
    suite_core();
    suite_fpu();
    suite_sysctl();
    suite_mem();
    suite_gpio();
    suite_uart();
    suite_timer();
    suite_adc();
    suite_ssi();
    suite_i2c();
    suite_pwm();
    suite_qei();
#ifdef FULL_SUITES
    suite_udma();
    suite_hib();
    suite_can();
    suite_usb();
#endif
    suite_interactive();
    t_summary();
    out_printf("END %s\r\n", t_fail_count() ? "FAIL" : "PASS");
    uart0_flush();

    /* result on the LED: green blinking = all passed, red blinking = something failed */
    uint32_t led = t_fail_count() ? LED_R : LED_G;
    for (;;) {
        leds_set(led);
        delay_ms(200);
        leds_set(0);
        delay_ms(800);
    }
}
