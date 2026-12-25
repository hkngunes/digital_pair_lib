/* UART (UART0 settings, UART1 internal loopback) and timers / watchdog. */
#include "tm4c123_regs.h"
#include "report.h"
#include "board.h"
#include "tests.h"

/* ================= UART ================= */
static void c_uart0_regs(void)
{
    t_reg("IBRD", UART0 + UA_IBRD);
    t_reg("FBRD", UART0 + UA_FBRD);
    t_reg("LCRH", UART0 + UA_LCRH);
    t_reg("CTL", UART0 + UA_CTL);
    t_reg("IFLS", UART0 + UA_IFLS);
    t_reg("PP", UART0 + UA_PP);
    static const char *idn[8] = { "PeriphID0", "PeriphID1", "PeriphID2", "PeriphID3",
                                  "PCellID0",  "PCellID1",  "PCellID2",  "PCellID3" };
    static const uint16_t ido[8] = { 0xFE0, 0xFE4, 0xFE8, 0xFEC, 0xFF0, 0xFF4, 0xFF8, 0xFFC };
    for (int i = 0; i < 8; i++) {
        t_reg(idn[i], UART0 + ido[i]);
    }
    /* 115200 baud at 80 MHz: 80e6 / (16 * 115200) = 43.40 -> IBRD 43, FBRD 26 */
    uint32_t ib = UA(UART0, UA_IBRD), fb = UA(UART0, UA_FBRD);
    t_check(!g_pll_locked || (ib == 43 && fb == 26), "IBRD=%u FBRD=%u", ib, fb);
}

static void u1_setup(uint32_t ctl_extra)
{
    UA(UART1, UA_CTL) = 0;
    UA(UART1, UA_IBRD) = UA(UART0, UA_IBRD);
    UA(UART1, UA_FBRD) = UA(UART0, UA_FBRD);
    UA(UART1, UA_LCRH) = 0x70;
    UA(UART1, UA_IM) = 0;
    UA(UART1, UA_ICR) = 0x17F2;
    UA(UART1, UA_CTL) = 0x381u | ctl_extra; /* RXE TXE LBE UARTEN */
}

static void u1_drain(void)
{
    for (int i = 0; i < 64 && !(UA(UART1, UA_FR) & UA_FR_RXFE); i++) {
        (void)UA(UART1, UA_DR);
    }
    UA(UART1, UA_RSR) = 0;
}

static void c_uart1_loopback(void)
{
    if (!periph_on(P_UART, 1)) {
        t_fail("UART1 clock");
        return;
    }
    u1_setup(0);
    u1_drain();
    static const char msg[] = "TM4C loopback!!"; /* 15 chars + NUL */
    for (int i = 0; i < 16; i++) {
        UA(UART1, UA_DR) = (uint8_t)msg[i];
    }
    int done = WAIT_UNTIL(!(UA(UART1, UA_FR) & UA_FR_BUSY) && (UA(UART1, UA_FR) & UA_FR_RXFF), 20);
    uint32_t fr_full = UA(UART1, UA_FR);
    int ok = done;
    for (int i = 0; i < 16; i++) {
        if (UA(UART1, UA_FR) & UA_FR_RXFE) {
            ok = 0;
            break;
        }
        uint32_t d = UA(UART1, UA_DR);
        if (d != (uint8_t)msg[i]) {
            ok = 0;
        }
    }
    uint32_t fr_empty = UA(UART1, UA_FR);
    t_gold("fr_rx_full", fr_full & 0xF8u);
    t_gold("fr_after_drain", fr_empty & 0xF8u);
    t_check(ok && (fr_empty & UA_FR_RXFE), "fr_full=0x%02x fr_empty=0x%02x", fr_full, fr_empty);
}

static void c_uart1_overrun(void)
{
    u1_setup(0);
    u1_drain();
    for (int i = 0; i < 16; i++) {
        UA(UART1, UA_DR) = (uint8_t)('a' + i);
    }
    WAIT_UNTIL(!(UA(UART1, UA_FR) & UA_FR_BUSY), 20);
    for (int i = 0; i < 2; i++) {
        UA(UART1, UA_DR) = (uint8_t)('X' + i);
    }
    WAIT_UNTIL(!(UA(UART1, UA_FR) & UA_FR_BUSY), 20);
    uint32_t ris = UA(UART1, UA_RIS), first = UA(UART1, UA_DR), rsr = UA(UART1, UA_RSR);
    u1_drain();
    UA(UART1, UA_ICR) = 0x17F2;
    t_gold("ris_oe", (ris >> 10) & 1u);
    t_gold("first_char", first & 0xFFu);
    t_check((ris & (1u << 10)) && (first & 0xFFu) == 'a', "ris=0x%x first=0x%x rsr=0x%x", ris, first, rsr);
}

static void c_uart1_break(void)
{
    u1_setup(0);
    u1_drain();
    UA(UART1, UA_LCRH) |= 1u; /* BRK */
    delay_ms(2);
    UA(UART1, UA_LCRH) &= ~1u;
    delay_ms(1);
    int got = !(UA(UART1, UA_FR) & UA_FR_RXFE);
    uint32_t d = got ? UA(UART1, UA_DR) : 0;
    u1_drain();
    t_gold("break_dr", d);
    t_check(got && (d & (1u << 10)), "dr=0x%03x (BE=bit10 FE=bit8)", d);
}

static volatile uint32_t u1_rx_count, u1_rt_hits, u1_rx_hits;
static uint8_t u1_buf[32];

static void uart1_isr(void)
{
    uint32_t mis = UA(UART1, UA_MIS);
    if (mis & (1u << 4)) {
        u1_rx_hits++;
    }
    if (mis & (1u << 6)) {
        u1_rt_hits++;
    }
    UA(UART1, UA_ICR) = mis;
    while (!(UA(UART1, UA_FR) & UA_FR_RXFE)) {
        uint8_t c = (uint8_t)UA(UART1, UA_DR);
        if (u1_rx_count < sizeof u1_buf) {
            u1_buf[u1_rx_count] = c;
        }
        u1_rx_count++;
    }
}

static void c_uart1_irq(void)
{
    u1_setup(0);
    u1_drain();
    set_irq_handler(IRQ_UART1, uart1_isr);
    UA(UART1, UA_IFLS) = 0x12; /* RX at 1/2 (8 chars) */
    u1_rx_count = u1_rt_hits = u1_rx_hits = 0;
    UA(UART1, UA_IM) = (1u << 4) | (1u << 6); /* RX + receive timeout */
    nvic_clear_pending(IRQ_UART1);
    nvic_enable(IRQ_UART1);
    for (int i = 0; i < 11; i++) {
        UA(UART1, UA_DR) = (uint8_t)('0' + i);
    }
    int ok = WAIT_UNTIL(u1_rx_count >= 11, 50);
    nvic_disable(IRQ_UART1);
    UA(UART1, UA_IM) = 0;
    int data_ok = 1;
    for (int i = 0; i < 11; i++) {
        if (u1_buf[i] != '0' + i) {
            data_ok = 0;
        }
    }
    t_gold("rx_irq_hits", u1_rx_hits);
    t_gold("rt_irq_hits", u1_rt_hits);
    t_check(ok && data_ok && u1_rx_hits >= 1 && u1_rt_hits >= 1, "received=%u rx_irqs=%u timeout_irqs=%u",
            u1_rx_count, u1_rx_hits, u1_rt_hits);
}

void suite_uart(void)
{
    t_suite("uart");
    run_case("uart0_config", c_uart0_regs);
    run_case("uart1_loopback", c_uart1_loopback);
    run_case("uart1_overrun", c_uart1_overrun);
    run_case("uart1_break", c_uart1_break);
    run_case("uart1_rx_irq", c_uart1_irq);
}

/* ================= timers ================= */
static void c_timer_reset_values(void)
{
    if (!periph_on(P_TIMER, 0) || !periph_on(P_TIMER, 1) || !periph_on(P_WTIMER, 0)) {
        t_fail("clock");
        return;
    }
    t_reg("T0_CFG", TIMER0 + TM_CFG);
    t_reg("T0_TAMR", TIMER0 + TM_TAMR);
    t_reg("T0_CTL", TIMER0 + TM_CTL);
    t_reg("T0_TAILR", TIMER0 + TM_TAILR);
    t_reg("T0_TBILR", TIMER0 + TM_TBILR);
    t_reg("T0_TAR", TIMER0 + TM_TAR);
    t_reg("T0_PP", TIMER0 + TM_PP);
    t_reg("WT0_TAILR", WTIMER0 + TM_TAILR);
    t_reg("WT0_PP", WTIMER0 + TM_PP);
    uint32_t ilr = TM(TIMER0, TM_TAILR);
    t_check(ilr == 0xFFFFFFFFu, "T0_TAILR=0x%08x", ilr);
}

static volatile uint32_t t0_hits;

static void timer0a_isr(void)
{
    TM(TIMER0, TM_ICR) = 1u;
    t0_hits++;
}

static void c_timer0_periodic(void)
{
    set_irq_handler(IRQ_TIMER0A, timer0a_isr);
    TM(TIMER0, TM_CTL) = 0;
    TM(TIMER0, TM_CFG) = 0;  /* 32-bit */
    TM(TIMER0, TM_TAMR) = 2; /* periodic, count down */
    TM(TIMER0, TM_TAILR) = g_sysclk_hz / 1000u - 1u;
    TM(TIMER0, TM_ICR) = 1u;
    TM(TIMER0, TM_IMR) = 1u; /* TATOIM */
    nvic_clear_pending(IRQ_TIMER0A);
    nvic_enable(IRQ_TIMER0A);
    t0_hits = 0;
    TM(TIMER0, TM_CTL) = 1u;
    delay_ms(50);
    uint32_t hits = t0_hits;
    TM(TIMER0, TM_CTL) = 0;
    nvic_disable(IRQ_TIMER0A);
    t_val("irqs_in_50ms", "%u", hits);
    t_check(hits >= 49 && hits <= 51, "irqs=%u expected 50", hits);
}

static void c_timer_vs_systick(void)
{
    TM(TIMER1, TM_CTL) = 0;
    TM(TIMER1, TM_CFG) = 0;
    TM(TIMER1, TM_TAMR) = 2;
    TM(TIMER1, TM_TAILR) = 0xFFFFFFFFu;
    TM(TIMER1, TM_CTL) = 1u;
    uint64_t s0 = tb_ticks();
    uint32_t a = TM(TIMER1, TM_TAR);
    delay_ms(20);
    uint32_t b = TM(TIMER1, TM_TAR);
    uint64_t s1 = tb_ticks();
    TM(TIMER1, TM_CTL) = 0;
    uint32_t tdelta = a - b, sdelta = (uint32_t)(s1 - s0);
    t_val("ticks", "timer=%u systick=%u", tdelta, sdelta);
    uint32_t diff = tdelta > sdelta ? tdelta - sdelta : sdelta - tdelta;
    t_check(diff < sdelta / 100u, "timer=%u systick=%u", tdelta, sdelta);
}

static void c_timer_oneshot(void)
{
    TM(TIMER0, TM_CTL) = 0;
    TM(TIMER0, TM_CFG) = 0;
    TM(TIMER0, TM_TAMR) = 1; /* one-shot */
    TM(TIMER0, TM_TAILR) = 5000;
    TM(TIMER0, TM_IMR) = 0;
    TM(TIMER0, TM_ICR) = 1u;
    TM(TIMER0, TM_CTL) = 1u;
    int fired = WAIT_UNTIL(TM(TIMER0, TM_RIS) & 1u, 5);
    delay_us(200);
    uint32_t ctl = TM(TIMER0, TM_CTL), tar = TM(TIMER0, TM_TAR);
    /* a second timeout must not happen: clear and wait */
    TM(TIMER0, TM_ICR) = 1u;
    delay_us(200);
    uint32_t ris2 = TM(TIMER0, TM_RIS) & 1u;
    TM(TIMER0, TM_CTL) = 0;
    t_gold("ctl_after", ctl);
    t_gold("tar_after", tar);
    t_check(fired && ris2 == 0, "fired=%d ctl=0x%x tar=0x%x again=%u", fired, ctl, tar, ris2);
}

static volatile uint32_t t1_hits;

static void timer1a_isr(void)
{
    TM(TIMER1, TM_ICR) = 1u;
    t1_hits++;
}

static void c_timer_prescaler(void)
{
    /* 16-bit periodic, prescaler (sysclk/1 MHz) -> 1 MHz ticks, reload 1000 -> 1 kHz */
    set_irq_handler(IRQ_TIMER1A, timer1a_isr);
    TM(TIMER1, TM_CTL) = 0;
    TM(TIMER1, TM_CFG) = 4;
    TM(TIMER1, TM_TAMR) = 2;
    TM(TIMER1, TM_TAPR) = g_sysclk_hz / 1000000u - 1u;
    TM(TIMER1, TM_TAILR) = 999;
    TM(TIMER1, TM_ICR) = 1u;
    TM(TIMER1, TM_IMR) = 1u;
    nvic_clear_pending(IRQ_TIMER1A);
    nvic_enable(IRQ_TIMER1A);
    t1_hits = 0;
    TM(TIMER1, TM_CTL) = 1u;
    delay_ms(50);
    uint32_t hits = t1_hits;
    TM(TIMER1, TM_CTL) = 0;
    TM(TIMER1, TM_IMR) = 0;
    TM(TIMER1, TM_TAPR) = 0;
    nvic_disable(IRQ_TIMER1A);
    t_val("irqs_in_50ms", "%u", hits);
    t_check(hits >= 49 && hits <= 51, "irqs=%u expected 50", hits);
}

static void c_wtimer64(void)
{
    TM(WTIMER0, TM_CTL) = 0;
    TM(WTIMER0, TM_CFG) = 0; /* 64-bit */
    TM(WTIMER0, TM_TAMR) = 2;
    /* High word first: the pair takes effect when TAILR is written (TivaWare TimerLoadSet64 order).
     * Version 1.0 wrote TAILR first; on the board the high word then read 0 (2026-12-25). */
    TM(WTIMER0, TM_TBILR) = 0x0000000Fu;
    TM(WTIMER0, TM_TAILR) = 0xFFFFFFFFu;
    TM(WTIMER0, TM_CTL) = 1u;
    uint64_t s0 = tb_ticks();
    uint32_t a = TM(WTIMER0, TM_TAV), ah = TM(WTIMER0, TM_TBV);
    delay_ms(10);
    uint32_t b = TM(WTIMER0, TM_TAV), bh = TM(WTIMER0, TM_TBV);
    uint64_t s1 = tb_ticks();
    TM(WTIMER0, TM_CTL) = 0;
    uint32_t td = a - b, sd = (uint32_t)(s1 - s0);
    uint32_t diff = td > sd ? td - sd : sd - td;
    t_val("ticks", "timer=%u systick=%u high=%u->%u", td, sd, ah, bh);
    t_check(diff < sd / 50u && ah == 0xFu && bh == 0xFu, "timer=%u systick=%u high=0x%x", td, sd, bh);
}

/* The wrong order on purpose (TAILR, then TBILR): shows how the chip treats a lone high word.
 * Expected high = 0, as the board gave on 2026-12-25; the other values are GOLD (board vs emulator). */
static void c_wtimer64_order(void)
{
    SC(0x500 + 4 * P_WTIMER) |= 1u; /* start from the reset state */
    delay_us(1);
    SC(0x500 + 4 * P_WTIMER) &= ~1u;
    if (!periph_on(P_WTIMER, 0)) {
        t_fail("WTIMER0 clock");
        return;
    }
    t_reg("WT0_TBILR", WTIMER0 + TM_TBILR);
    TM(WTIMER0, TM_CFG) = 0;
    TM(WTIMER0, TM_TAMR) = 2;
    TM(WTIMER0, TM_TAILR) = 0xFFFFFFFFu;
    uint32_t after_low = TM(WTIMER0, TM_TBILR);
    TM(WTIMER0, TM_TBILR) = 0x0000000Fu;
    uint32_t after_high = TM(WTIMER0, TM_TBILR);
    TM(WTIMER0, TM_CTL) = 1u;
    uint32_t high = TM(WTIMER0, TM_TBV);
    uint32_t ris = TM(WTIMER0, TM_RIS); /* bit 16 = write update error */
    TM(WTIMER0, TM_CTL) = 0;
    TM(WTIMER0, TM_ICR) = 0xFFFFFFFFu;
    t_gold("tbilr_after_low", after_low);
    t_gold("tbilr_after_high", after_high);
    t_gold("order_ris", ris);
    t_check(high == 0, "high=0x%x expected 0 ris=0x%x", high, ris);
}

static volatile uint32_t wdt0_hits;

static void wdt_isr(void)
{
    if (WD(WDT0, WD_MIS) & 1u) {
        WD(WDT0, WD_ICR) = 1u;
        wdt0_hits++;
    }
}

static void c_watchdog0_irq(void)
{
    if (!periph_on(P_WD, 0)) {
        t_fail("WDT0 clock");
        return;
    }
    t_reg("WDT0_LOAD_reset", WDT0 + WD_LOAD);
    t_reg("WDT0_CTL_reset", WDT0 + WD_CTL);
    set_irq_handler(IRQ_WDT, wdt_isr);
    WD(WDT0, WD_LOCK) = WD_UNLOCK_KEY;
    WD(WDT0, WD_LOAD) = g_sysclk_hz / 100u; /* 10 ms */
    WD(WDT0, WD_ICR) = 1u;
    nvic_clear_pending(IRQ_WDT);
    nvic_enable(IRQ_WDT);
    wdt0_hits = 0;
    WD(WDT0, WD_CTL) = 1u; /* INTEN, no reset */
    uint32_t v0 = WD(WDT0, WD_VALUE);
    delay_ms(55);
    uint32_t hits = wdt0_hits;
    /* INTEN cannot be cleared before reset: make the period very long and mask the IRQ */
    WD(WDT0, WD_LOAD) = 0xFFFFFFFFu;
    WD(WDT0, WD_ICR) = 1u;
    nvic_disable(IRQ_WDT);
    WD(WDT0, WD_LOCK) = 0; /* lock again */
    uint32_t lock = WD(WDT0, WD_LOCK);
    t_gold("lock_after_relock", lock);
    t_val("irqs_in_55ms", "%u (first value 0x%08x)", hits, v0);
    t_check(hits >= 4 && hits <= 6 && lock == 1, "irqs=%u expected 5 lock=%u", hits, lock);
}

void suite_timer(void)
{
    t_suite("timer");
    run_case("reset_values", c_timer_reset_values);
    run_case("timer0_periodic_irq", c_timer0_periodic);
    run_case("timer1_vs_systick", c_timer_vs_systick);
    run_case("timer0_oneshot", c_timer_oneshot);
    run_case("timer1_16bit_prescaler", c_timer_prescaler);
    run_case("wtimer0_64bit", c_wtimer64);
    run_case("wtimer0_write_order", c_wtimer64_order);
    run_case("watchdog0_irq", c_watchdog0_irq);
}
