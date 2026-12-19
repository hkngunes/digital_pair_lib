/* System control (clock, peripheral clocks and resets) and GPIO / LEDs / buttons. */
#include "tm4c123_regs.h"
#include "report.h"
#include "board.h"
#include "tests.h"

/* ================= sysctl ================= */
static void c_pll(void)
{
    t_reg("RCC", SYSCTL + SC_RCC);
    t_reg("RCC2", SYSCTL + SC_RCC2);
    t_reg("PLLFREQ0", SYSCTL + SC_PLLFREQ0);
    t_reg("PLLFREQ1", SYSCTL + SC_PLLFREQ1);
    t_reg("PLLSTAT", SYSCTL + SC_PLLSTAT);
    t_check(g_pll_locked, "sysclk=%u", g_sysclk_hz);
}

/* System clock measured against PIOSC: watchdog 1 runs from PIOSC (16 MHz). */
static void wdt1_wait_wrc(void)
{
    for (uint32_t n = 0; n < 100000u && !(WD(WDT1, WD_CTL) & 0x80000000u); n++) {}
}

static void c_clock_measure(void)
{
    if (!periph_on(P_WD, 1)) {
        t_fail("WDT1 clock not ready");
        return;
    }
    wdt1_wait_wrc();
    WD(WDT1, WD_LOCK) = WD_UNLOCK_KEY;
    wdt1_wait_wrc();
    WD(WDT1, WD_LOAD) = 0xFFFFFFFFu;
    wdt1_wait_wrc();
    WD(WDT1, WD_CTL) = 1u; /* INTEN starts the counter (no reset: RESEN = 0) */
    wdt1_wait_wrc();
    nvic_disable(IRQ_WDT);
    delay_us(100);
    uint64_t t0 = tb_ticks();
    uint32_t v0 = WD(WDT1, WD_VALUE);
    delay_ms(50);
    uint32_t v1 = WD(WDT1, WD_VALUE);
    uint64_t t1 = tb_ticks();
    uint32_t piosc_ticks = v0 - v1;
    uint32_t est = piosc_ticks ? (uint32_t)((t1 - t0) * 16000000ull / piosc_ticks) : 0;
    t_val("sysclk_est_hz", "%u (PIOSC ticks %u in 50 ms)", est, piosc_ticks);
    uint32_t lo = g_sysclk_hz / 100u * 97u, hi = g_sysclk_hz / 100u * 103u;
    t_check(est > lo && est < hi, "est=%u expected=%u +-3%%", est, g_sysclk_hz);
}

static void c_periph_ready(void)
{
    /* Timer 2: clock on -> PR set; register write; software reset -> back to reset value */
    int on = periph_on(P_TIMER, 2);
    uint32_t T2 = 0x40032000u;
    TM(T2, TM_TAILR) = 0x1234u;
    uint32_t wrote = TM(T2, TM_TAILR);
    SC(0x500 + 4 * P_TIMER) |= 1u << 2; /* SRTIMER: assert reset */
    delay_us(1);
    SC(0x500 + 4 * P_TIMER) &= ~(1u << 2);
    for (uint32_t n = 0; n < 10000u && !(SC(SC_PR(P_TIMER)) & 4u); n++) {}
    uint32_t after = TM(T2, TM_TAILR);
    SC(SC_RCGC(P_TIMER)) &= ~(1u << 2);
    uint32_t pr_off = 1;
    for (uint32_t n = 0; n < 1000u; n++) {
        if (!(SC(SC_PR(P_TIMER)) & 4u)) {
            pr_off = 0;
            break;
        }
    }
    t_gold("tailr_after_sr", after);
    t_check(on && wrote == 0x1234u && after == 0xFFFFFFFFu && pr_off == 0,
            "wrote=0x%x after_sr=0x%08x pr_off=%u", wrote, after, pr_off);
}

void suite_sysctl(void)
{
    t_suite("sysctl");
    run_case("pll_80mhz", c_pll);
    run_case("clock_vs_piosc", c_clock_measure);
    run_case("periph_ready_reset", c_periph_ready);
}

/* ================= GPIO ================= */
static void c_led_masked(void)
{
    leds_init();
    GP_DATA(GPIOF, 0x0E) = 0;
    GP_DATA(GPIOF, LED_R) = 0xFF; /* only PF1 may change */
    uint32_t a = GP(GPIOF, GP_DATA_ALL) & 0x0Eu;
    GP_DATA(GPIOF, LED_B | LED_G) = LED_B; /* PF2 on, PF3 off, PF1 untouched */
    uint32_t b = GP(GPIOF, GP_DATA_ALL) & 0x0Eu;
    uint32_t m = GP_DATA(GPIOF, LED_B); /* masked read returns only PF2 */
    GP_DATA(GPIOF, 0x0E) = 0;
    t_gold("masked_a", a);
    t_gold("masked_b", b);
    t_gold("masked_read", m);
    t_check(a == 0x02u && b == 0x06u && m == 0x04u, "a=0x%x b=0x%x m=0x%x", a, b, m);
}

static void c_led_show(void)
{
    static const uint32_t seq[3] = { LED_R, LED_G, LED_B };
    for (int i = 0; i < 3; i++) {
        leds_set(seq[i]);
        delay_ms(250);
    }
    leds_set(0);
    t_pass("red, green, blue shown for 250 ms each (check by eye)");
}

static void c_commit_protect(void)
{
    /* PF0 is locked after reset: PUR bit 0 must not change until LOCK/CR are opened */
    GP(GPIOF, GP_PUR) |= 0x01u;
    uint32_t pur_locked = GP(GPIOF, GP_PUR) & 1u;
    uint32_t lock_before = GP(GPIOF, GP_LOCK);
    GP(GPIOF, GP_LOCK) = GPIO_LOCK_KEY;
    uint32_t lock_open = GP(GPIOF, GP_LOCK);
    GP(GPIOF, GP_CR) |= 0x01u;
    uint32_t cr = GP(GPIOF, GP_CR);
    GP(GPIOF, GP_PUR) |= 0x01u;
    uint32_t pur_open = GP(GPIOF, GP_PUR) & 1u;
    GP(GPIOF, GP_LOCK) = 0; /* re-lock; CR stays */
    uint32_t lock_again = GP(GPIOF, GP_LOCK);
    t_gold("pur_while_locked", pur_locked);
    t_gold("lock_before", lock_before);
    t_gold("lock_open", lock_open);
    t_gold("cr_open", cr);
    t_gold("lock_again", lock_again);
    t_check(pur_locked == 0 && lock_before == 1 && lock_open == 0 && (cr & 1u) && pur_open == 1,
            "pur_locked=%u lock=%u/%u cr=0x%x", pur_locked, lock_before, lock_open, cr);
}

static void c_buttons_idle(void)
{
    /* SW1 = PF4, SW2 = PF0 pull the pin to ground when pressed; internal pull-ups needed */
    GP(GPIOF, GP_DIR) &= ~0x11u;
    GP(GPIOF, GP_AFSEL) &= ~0x11u;
    GP(GPIOF, GP_PUR) |= 0x11u;
    GP(GPIOF, GP_DEN) |= 0x11u;
    delay_us(50);
    uint32_t v = GP_DATA(GPIOF, 0x11);
    t_gold("idle_level", v);
    t_check(v == 0x11u, "PF4/PF0=0x%02x (0x11 = both released; hold no button now)", v);
}

static void c_pur_pdr(void)
{
    GP(GPIOF, GP_PDR) |= 0x10u; /* PDR on PF4 must clear its PUR bit */
    uint32_t pur = GP(GPIOF, GP_PUR) & 0x10u, pdr = GP(GPIOF, GP_PDR) & 0x10u;
    delay_us(50);
    uint32_t lvl = GP_DATA(GPIOF, 0x10); /* open switch + pull-down -> 0 */
    GP(GPIOF, GP_PUR) |= 0x10u;          /* back to pull-up (clears PDR) */
    uint32_t pdr2 = GP(GPIOF, GP_PDR) & 0x10u;
    t_gold("pur_after_pdr", pur);
    t_gold("level_pulldown", lvl);
    t_gold("pdr_after_pur", pdr2);
    t_check(pur == 0 && pdr == 0x10u && lvl == 0 && pdr2 == 0, "pur=0x%x pdr=0x%x level=0x%x", pur, pdr, lvl);
}

static volatile uint32_t gpiof_irqs, gpiof_last_mis;

static void gpiof_isr(void)
{
    gpiof_last_mis = GP(GPIOF, GP_MIS);
    GP(GPIOF, GP_ICR) = gpiof_last_mis;
    gpiof_irqs++;
}

static void c_edge_irq(void)
{
    /* PF3 (green LED) is an output; its input buffer still sees the pad, so toggling it
   * produces edge interrupts without any wiring */
    set_irq_handler(IRQ_GPIOF, gpiof_isr);
    GP(GPIOF, GP_IM) &= ~0x08u;
    GP_DATA(GPIOF, LED_G) = 0;
    GP(GPIOF, GP_IS) &= ~0x08u; /* edge */
    GP(GPIOF, GP_IBE) &= ~0x08u;
    GP(GPIOF, GP_IEV) |= 0x08u; /* rising */
    GP(GPIOF, GP_ICR) = 0x08u;
    GP(GPIOF, GP_IM) |= 0x08u;
    nvic_clear_pending(IRQ_GPIOF);
    nvic_enable(IRQ_GPIOF);
    gpiof_irqs = 0;
    GP_DATA(GPIOF, LED_G) = LED_G;
    delay_us(20);
    uint32_t after_rise = gpiof_irqs;
    GP_DATA(GPIOF, LED_G) = 0;
    delay_us(20);
    uint32_t after_fall = gpiof_irqs;
    GP(GPIOF, GP_IBE) |= 0x08u; /* both edges */
    GP(GPIOF, GP_ICR) = 0x08u;
    gpiof_irqs = 0;
    GP_DATA(GPIOF, LED_G) = LED_G;
    delay_us(20);
    GP_DATA(GPIOF, LED_G) = 0;
    delay_us(20);
    uint32_t both = gpiof_irqs;
    GP(GPIOF, GP_IM) &= ~0x08u;
    GP(GPIOF, GP_IBE) &= ~0x08u;
    nvic_disable(IRQ_GPIOF);
    t_gold("rise", after_rise);
    t_gold("fall_extra", after_fall - after_rise);
    t_gold("both_edges", both);
    t_check(after_rise == 1 && after_fall == 1 && both == 2, "rising=%u after_falling=%u both=%u", after_rise,
            after_fall, both);
}

/* optional jumper PE1-PC5 and PE2-PC6 (also used by the QEI test) */
int g_jumper_qei;

static void c_jumper_detect(void)
{
    periph_on(P_GPIO, 2);
    periph_on(P_GPIO, 4);
    GP(GPIOE, GP_AFSEL) &= ~0x06u;
    GP(GPIOE, GP_DIR) |= 0x06u;
    GP(GPIOE, GP_DEN) |= 0x06u;
    GP(GPIOC, GP_AFSEL) &= ~0x60u;
    GP(GPIOC, GP_DIR) &= ~0x60u;
    GP(GPIOC, GP_PDR) |= 0x60u;
    GP(GPIOC, GP_DEN) |= 0x60u;
    int follow = 1;
    static const uint8_t pat[4] = { 0x00, 0x02, 0x06, 0x04 };
    static const uint8_t want[4] = { 0x00, 0x20, 0x60, 0x40 };
    for (int i = 0; i < 4; i++) {
        GP_DATA(GPIOE, 0x06) = pat[i];
        delay_us(20);
        if (GP_DATA(GPIOC, 0x60) != want[i]) {
            follow = 0;
        }
    }
    GP_DATA(GPIOE, 0x06) = 0;
    g_jumper_qei = follow;
    if (follow) {
        t_pass("jumpers PE1-PC5 and PE2-PC6 present");
    } else {
        t_skip("no jumpers PE1-PC5 / PE2-PC6 (optional)");
    }
}

void suite_gpio(void)
{
    t_suite("gpio");
    run_case("led_masked_data", c_led_masked);
    run_case("led_sequence", c_led_show);
    run_case("commit_protect_pf0", c_commit_protect);
    run_case("buttons_idle", c_buttons_idle);
    run_case("pur_pdr_exclusive", c_pur_pdr);
    run_case("edge_interrupt", c_edge_irq);
    run_case("jumper_detect", c_jumper_detect);
}

/* ================= interactive: buttons ================= */
static int wait_press(uint32_t pinmask, uint32_t ms)
{
    return WAIT_UNTIL((GP_DATA(GPIOF, pinmask) & pinmask) == 0, ms);
}

static void c_sw1(void)
{
    out_printf("PROMPT press SW1 (left, PF4) within 4 s\r\n");
    leds_set(LED_B);
    int p = wait_press(0x10u, 4000);
    leds_set(0);
    if (p) {
        delay_ms(50);
        WAIT_UNTIL((GP_DATA(GPIOF, 0x10u)) != 0, 4000);
        t_pass("pressed");
    } else {
        t_skip("not pressed");
    }
}

static void c_sw2(void)
{
    out_printf("PROMPT press SW2 (right, PF0) within 4 s\r\n");
    leds_set(LED_B | LED_R);
    int p = wait_press(0x01u, 4000);
    leds_set(0);
    if (p) {
        delay_ms(50);
        WAIT_UNTIL((GP_DATA(GPIOF, 0x01u)) != 0, 4000);
        t_pass("pressed");
    } else {
        t_skip("not pressed");
    }
}

void suite_interactive(void)
{
    t_suite("interactive");
    run_case("sw1_press", c_sw1);
    run_case("sw2_press", c_sw2);
}
