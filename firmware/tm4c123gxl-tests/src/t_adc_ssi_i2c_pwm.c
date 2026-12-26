/* ADC (internal temperature sensor), SSI and I2C loopback, PWM, QEI. */
#include "tm4c123_regs.h"
#include "report.h"
#include "board.h"
#include "tests.h"

/* ================= ADC ================= */
static int adc_ok;

static int adc_run_ss(unsigned ss, uint32_t *out, unsigned max, unsigned *n)
{
    AD(AD_ISC) = 1u << ss;
    AD(AD_PSSI) = 1u << ss;
    if (!WAIT_UNTIL(AD(AD_RIS) & (1u << ss), 10)) {
        return 0;
    }
    *n = 0;
    while (!(AD(AD_SSFSTAT(ss)) & (1u << 8)) && *n < max) {
        out[(*n)++] = AD(AD_SSFIFO(ss)) & 0xFFFu;
    }
    AD(AD_ISC) = 1u << ss;
    return 1;
}

static void c_adc_init(void)
{
    if (!periph_on(P_ADC, 0)) {
        t_fail("ADC0 clock");
        return;
    }
    t_reg("PP", ADC0 + AD_PP);
    t_reg("PC", ADC0 + AD_PC);
    t_reg("ACTSS_reset", ADC0 + AD_ACTSS);
    t_reg("SSPRI_reset", ADC0 + 0x020);
    if (!g_pll_locked) {
        AD(AD_CC) = 1u; /* PIOSC when the PLL is not running */
    }
    AD(AD_ACTSS) = 0;
    AD(AD_EMUX) = 0; /* processor trigger for all sequencers */
    AD(AD_SAC) = 6;  /* 64x hardware averaging */
    adc_ok = 1;
    t_pass("");
}

static void c_adc_temp(void)
{
    if (!adc_ok) {
        t_skip("ADC not initialised");
        return;
    }
    AD(AD_ACTSS) &= ~8u;
    AD(AD_SSMUX(3)) = 0;
    AD(AD_SSCTL(3)) = 0xEu; /* TS0 | IE0 | END0 */
    AD(AD_ACTSS) |= 8u;
    uint32_t v[2];
    unsigned n = 0;
    int ok = adc_run_ss(3, v, 2, &n) && n == 1;
    /* datasheet: TEMP = 147.5 - (75 * 3.3 * ADC) / 4096, in tenths of a degree */
    int32_t t10 = ok ? 1475 - (int32_t)(2475u * v[0] / 4096u) : -9999;
    t_val("temp_raw", "%u", ok ? v[0] : 0);
    t_val("temp_c_x10", "%d (%d.%d C)", t10, t10 / 10, t10 < 0 ? -t10 % 10 : t10 % 10);
    t_check(ok && t10 > 50 && t10 < 850, "raw=%u temp=%d.%d C (expect 5..85)", ok ? v[0] : 0, t10 / 10,
            t10 < 0 ? -t10 % 10 : t10 % 10);
}

static void c_adc_seq0(void)
{
    if (!adc_ok) {
        t_skip("ADC not initialised");
        return;
    }
    /* sequencer 0, two steps (temperature twice): FIFO must hold exactly 2 results */
    AD(AD_ACTSS) &= ~1u;
    AD(AD_SSMUX(0)) = 0;
    AD(AD_SSCTL(0)) = 0x08u | 0xE0u; /* step0 TS0, step1 TS1|IE1|END1 */
    AD(AD_ACTSS) |= 1u;
    uint32_t v[8];
    unsigned n = 0;
    int ok = adc_run_ss(0, v, 8, &n);
    uint32_t diff = n == 2 ? (v[0] > v[1] ? v[0] - v[1] : v[1] - v[0]) : 9999;
    t_gold("fifo_count", n);
    t_check(ok && n == 2 && diff < 40, "count=%u values=%u,%u", n, v[0], n > 1 ? v[1] : 0);
}

static void c_adc_ain0(void)
{
    if (!adc_ok) {
        t_skip("ADC not initialised");
        return;
    }
    /* AIN0 = PE3. Floating unless wired: 3.3 V -> ~4095, GND -> ~0 */
    periph_on(P_GPIO, 4);
    GP(GPIOE, GP_DIR) &= ~0x08u;
    GP(GPIOE, GP_AFSEL) |= 0x08u;
    GP(GPIOE, GP_DEN) &= ~0x08u;
    GP(GPIOE, GP_AMSEL) |= 0x08u;
    AD(AD_ACTSS) &= ~4u;
    AD(AD_SSMUX(2)) = 0;    /* AIN0 */
    AD(AD_SSCTL(2)) = 0x6u; /* IE0 | END0 */
    AD(AD_ACTSS) |= 4u;
    uint32_t v[2];
    unsigned n = 0;
    int ok = adc_run_ss(2, v, 2, &n) && n == 1;
    t_val("ain0_pe3_raw", "%u (floating unless PE3 is wired)", ok ? v[0] : 0);
    t_check(ok, "converted=%d", ok);
}

void suite_adc(void)
{
    t_suite("adc");
    run_case("init", c_adc_init);
    run_case("temp_sensor", c_adc_temp);
    run_case("seq0_two_steps", c_adc_seq0);
    run_case("ain0_pe3", c_adc_ain0);
}

/* ================= SSI ================= */
static int ssi_loop(uint32_t b, uint32_t cr0, const uint16_t *tx, unsigned n, uint16_t mask,
                    uint32_t *sr_full)
{
    SS(b, SS_CR1) = 0;
    SS(b, SS_CPSR) = 2;
    SS(b, SS_CR0) = cr0;
    SS(b, SS_CR1) = 0x3; /* LBM | SSE, master */
    while (SS(b, SS_SR) & 0x4u) {
        (void)SS(b, SS_DR);
    }
    for (unsigned i = 0; i < n; i++) {
        SS(b, SS_DR) = tx[i];
    }
    int done = WAIT_UNTIL(!(SS(b, SS_SR) & 0x10u), 10);
    *sr_full = SS(b, SS_SR);
    int ok = done;
    for (unsigned i = 0; i < n; i++) {
        if (!(SS(b, SS_SR) & 0x4u)) {
            ok = 0;
            break;
        }
        if ((SS(b, SS_DR) & mask) != (tx[i] & mask)) {
            ok = 0;
        }
    }
    ok = ok && !(SS(b, SS_SR) & 0x4u);
    SS(b, SS_CR1) = 0;
    return ok;
}

static void c_ssi0_spi8(void)
{
    if (!periph_on(P_SSI, 0)) {
        t_fail("SSI0 clock");
        return;
    }
    t_reg("SSI0_CR0_reset", SSI0 + SS_CR0);
    t_reg("SSI0_SR_reset", SSI0 + SS_SR);
    t_reg("SSI0_PeriphID0", SSI0 + 0xFE0);
    static const uint16_t tx[8] = { 0x55, 0xAA, 0x00, 0xFF, 0x12, 0x34, 0x80, 0x01 };
    uint32_t sr;
    int ok = ssi_loop(SSI0, (3u << 8) | 0x7u, tx, 8, 0xFFu, &sr); /* Freescale SPI mode 0, 8 bit */
    t_gold("sr_after_8", sr & 0x1Fu);
    t_check(ok, "sr_after_8=0x%02x", sr);
}

static void c_ssi1_ti16(void)
{
    if (!periph_on(P_SSI, 1)) {
        t_fail("SSI1 clock");
        return;
    }
    static const uint16_t tx[4] = { 0xBEEF, 0x1234, 0x8001, 0x7FFE };
    uint32_t sr;
    int ok = ssi_loop(SSI1, (3u << 8) | (1u << 4) | 0xFu, tx, 4, 0xFFFFu, &sr); /* TI frame, 16 bit */
    t_gold("sr_after_4", sr & 0x1Fu);
    t_check(ok, "sr_after_4=0x%02x", sr);
}

static void c_ssi0_spi_mode3_12bit(void)
{
    static const uint16_t tx[6] = { 0xABC, 0x123, 0xFFF, 0x000, 0x800, 0x001 };
    uint32_t sr;
    int ok = ssi_loop(SSI0, (1u << 8) | (1u << 7) | (1u << 6) | 0xBu, tx, 6, 0xFFFu,
                      &sr); /* SPO=1 SPH=1, 12 bit */
    t_check(ok, "sr=0x%02x", sr);
}

void suite_ssi(void)
{
    t_suite("ssi");
    run_case("ssi0_spi_8bit_loopback", c_ssi0_spi8);
    run_case("ssi0_spi_mode3_12bit", c_ssi0_spi_mode3_12bit);
    run_case("ssi1_ti_16bit_loopback", c_ssi1_ti16);
}

/* ================= I2C ================= */
#define SLAVE_ADDR 0x3Cu

static int i2c_master_idle(void)
{
    return WAIT_UNTIL(!(IC(IC_MCS) & 1u), 5);
}

static void c_i2c_loopback(void)
{
    if (!periph_on(P_I2C, 0) || !periph_on(P_GPIO, 1)) {
        t_fail("I2C0 clock");
        return;
    }
    t_reg("MCR_reset", I2C0 + IC_MCR);
    t_reg("MTPR_reset", I2C0 + IC_MTPR);
    t_reg("PP", I2C0 + IC_PP);
    /* PB2 = SCL, PB3 = SDA (open drain), as in TI's loopback example */
    GP(GPIOB, GP_AFSEL) |= 0x0Cu;
    GP(GPIOB, GP_ODR) |= 0x08u;
    GP(GPIOB, GP_DEN) |= 0x0Cu;
    GP(GPIOB, GP_PCTL) = (GP(GPIOB, GP_PCTL) & ~0xFF00u) | 0x3300u;
    IC(IC_MCR) = 0x31u;                               /* LPBK | MFE | SFE */
    IC(IC_MTPR) = g_sysclk_hz / (20u * 100000u) - 1u; /* 100 kHz */
    IC(IC_SOAR) = SLAVE_ADDR;
    IC(IC_SCSR) = 1u; /* slave DA */
    static const uint8_t tx[4] = { 0xA5, 0x5A, 0x00, 0xFF };
    uint8_t rx[4] = { 0 };
    int ok = 1;
    IC(IC_MSA) = SLAVE_ADDR << 1; /* write */
    for (int i = 0; i < 4 && ok; i++) {
        IC(IC_MDR) = tx[i];
        IC(IC_MCS) = i == 0 ? 0x3u : (i == 3 ? 0x5u : 0x1u); /* START|RUN, RUN, RUN|STOP */
        if (!WAIT_UNTIL(IC(IC_SCSR) & 1u, 5)) {
            ok = 0;
            break;
        } /* RREQ */
        rx[i] = (uint8_t)IC(IC_SDR);
        if (!i2c_master_idle() || (IC(IC_MCS) & 0x2u)) {
            ok = 0; /* ERROR */
        }
    }
    int write_ok = ok && rx[0] == tx[0] && rx[1] == tx[1] && rx[2] == tx[2] && rx[3] == tx[3];
    /* master read of one byte from the slave */
    IC(IC_MSA) = (SLAVE_ADDR << 1) | 1u;
    IC(IC_MCS) = 0x7u; /* START|RUN|STOP, no ACK: single byte */
    int treq = WAIT_UNTIL(IC(IC_SCSR) & 2u, 5);
    if (treq) {
        IC(IC_SDR) = 0xC3;
    }
    int idle = i2c_master_idle();
    uint32_t mcs = IC(IC_MCS), got = IC(IC_MDR) & 0xFFu;
    int read_ok = treq && idle && !(mcs & 0x2u) && got == 0xC3u;
    IC(IC_MCR) = 0;
    t_gold("mcs_after_read", mcs & 0x3Fu);
    t_check(write_ok && read_ok, "write=%d (rx %02x %02x %02x %02x) read=%d got=0x%02x mcs=0x%02x", write_ok,
            rx[0], rx[1], rx[2], rx[3], read_ok, got, mcs);
}

static void c_i2c_nack(void)
{
    /* address nobody answers: ADRACK error expected */
    IC(IC_MCR) = 0x11u; /* LPBK | MFE, slave off */
    IC(IC_MSA) = 0x50u << 1;
    IC(IC_MDR) = 0x11;
    IC(IC_MCS) = 0x7u;
    int idle = i2c_master_idle();
    uint32_t mcs = IC(IC_MCS); /* STOP was part of the command */
    IC(IC_MCR) = 0;
    t_gold("mcs_nack", mcs & 0x1Fu);
    t_check(idle && (mcs & 0x2u) && (mcs & 0x4u), "mcs=0x%02x (ERROR|ADRACK expected)", mcs);
}

void suite_i2c(void)
{
    t_suite("i2c");
    run_case("i2c0_loopback", c_i2c_loopback);
    run_case("i2c0_address_nack", c_i2c_nack);
}

/* ================= PWM ================= */
static volatile uint32_t pwm_hits;

static void pwm1_gen2_isr(void)
{
    PW(PW_GEN(2, PG_ISC)) = 1u;
    pwm_hits++;
}

static void c_pwm_red_led(void)
{
    if (!periph_on(P_PWM, 1)) {
        t_fail("PWM1 clock");
        return;
    }
    t_reg("PP", PWM1 + PW_PP);
    t_reg("GEN2_LOAD_reset", PWM1 + PW_GEN(2, PG_LOAD));
    /* M1PWM5 = generator 2 output B = PF1 (red LED).
   * The PWM counter is 16 bit: at 80 MHz 1 kHz needs 80000 counts, so the PWM clock is the
   * system clock / 2 (RCC.USEPWMDIV = 1, PWMDIV = 0) for this test and restored afterwards.
   * (2026-12-18: the first version used LOAD = 79999, which wraps to 14463 = 5.5 kHz.) */
    uint32_t rcc_saved = SC(SC_RCC);
    SC(SC_RCC) = (rcc_saved & ~(7u << 17)) | (1u << 20);
    uint32_t pwm_hz = g_sysclk_hz / 2u;
    uint32_t load = pwm_hz / 1000u - 1u; /* 1 kHz */
    if (load > 0xFFFFu) {
        SC(SC_RCC) = rcc_saved;
        t_fail("PWM clock %u too fast for 1 kHz", pwm_hz);
        return;
    }
    set_irq_handler(IRQ_PWM1_GEN2, pwm1_gen2_isr);
    PW(PW_GEN(2, PG_CTL)) = 0;
    PW(PW_GEN(2, PG_LOAD)) = load;
    PW(PW_GEN(2, PG_CMPB)) = load - load / 10u;      /* about 10 % duty */
    PW(PW_GEN(2, PG_GENB)) = (3u << 2) | (2u << 10); /* high on load, low on CMPB down */
    PW(PW_GEN(2, PG_INTEN)) = 1u;                    /* interrupt at counter = 0 */
    PW(PW_INTEN) = 1u << 2;
    PW(PW_GEN(2, PG_ISC)) = 0x3Fu;
    nvic_clear_pending(IRQ_PWM1_GEN2);
    nvic_enable(IRQ_PWM1_GEN2);
    pwm_hits = 0;
    PW(PW_GEN(2, PG_CTL)) = 1u;
    PW(PW_ENABLE) |= 1u << 5;
    GP(GPIOF, GP_AFSEL) |= 0x02u;
    GP(GPIOF, GP_PCTL) = (GP(GPIOF, GP_PCTL) & ~0xF0u) | 0x50u;
    uint32_t c1 = PW(PW_GEN(2, PG_COUNT));
    delay_us(37);
    uint32_t c2 = PW(PW_GEN(2, PG_COUNT));
    delay_ms(50); /* red LED dim for 50 ms */
    uint32_t hits = pwm_hits;
    PW(PW_ENABLE) &= ~(1u << 5);
    PW(PW_GEN(2, PG_CTL)) = 0;
    SC(SC_RCC) = rcc_saved;
    nvic_disable(IRQ_PWM1_GEN2);
    GP(GPIOF, GP_AFSEL) &= ~0x02u;
    GP(GPIOF, GP_PCTL) &= ~0xF0u;
    t_val("irqs_in_50ms", "%u count %u->%u", hits, c1, c2);
    t_check(hits >= 49 && hits <= 51 && c1 != c2, "irqs=%u expected 50, counter %u->%u", hits, c1, c2);
}

void suite_pwm(void)
{
    t_suite("pwm");
    run_case("pwm1_gen2_pf1", c_pwm_red_led);
}

/* ================= QEI ================= */
extern int g_jumper_qei;

static void c_qei_regs(void)
{
    if (!periph_on(P_QEI, 0)) {
        t_fail("QEI0 clock");
        return;
    }
    t_reg("CTL_reset", QEI0 + QE_CTL);
    t_reg("MAXPOS_reset", QEI0 + QE_MAXPOS);
    t_reg("LOAD_reset", QEI0 + QE_LOAD);
    QE(QEI0, QE_MAXPOS) = 999;
    QE(QEI0, QE_POS) = 123;
    uint32_t pos = QE(QEI0, QE_POS), maxp = QE(QEI0, QE_MAXPOS);
    /* velocity timer: TIME counts up from 0 to LOAD while VELEN and ENABLE are set (board, 2026-12-25) */
    QE(QEI0, QE_LOAD) = g_sysclk_hz / 1000u;
    QE(QEI0, QE_CTL) = (1u << 5) | 1u; /* VELEN | ENABLE */
    uint32_t t1 = QE(QEI0, QE_TIME);
    uint32_t p0 = QE(QEI0, QE_POS);
    delay_us(50);
    uint32_t t2 = QE(QEI0, QE_TIME);
    uint32_t p1 = QE(QEI0, QE_POS);
    uint32_t stat = QE(QEI0, QE_STAT), ris = QE(QEI0, QE_RIS), count = QE(QEI0, QE_COUNT);
    delay_us(50);
    uint32_t p2 = QE(QEI0, QE_POS);
    /* The PhA/PhB/IDX inputs are not routed to pins. On the board (2026-12-26, version 1.1) setting
     * ENABLE clears the position: 123 written before reads 0 after, with STAT, RIS and COUNT 0.
     * What happens at ENABLE is GOLD (board vs emulator). The PASS condition is that the position
     * holds still once it is written again with the module running. */
    QE(QEI0, QE_POS) = 123;
    delay_us(50);
    uint32_t p3 = QE(QEI0, QE_POS);
    t_gold("pos_readback", pos);
    t_gold("pos_enable", p1);
    t_gold("stat_enable", stat);
    t_gold("ris_enable", ris);
    t_val("pos_after_enable", "%u, 50 us %u, 100 us %u, rewritten %u count=%u", p0, p1, p2, p3, count);
    t_check(pos == 123 && maxp == 999 && t2 > t1 && p3 == 123,
            "pos=%u max=%u time %u->%u pos_enable=%u,%u,%u pos_rewritten=%u", pos, maxp, t1, t2, p0, p1, p2, p3);
    /* ENABLE can only be cleared by reset: reset the module */
    SC(0x500 + 4 * P_QEI) |= 1u;
    delay_us(1);
    SC(0x500 + 4 * P_QEI) &= ~1u;
}

static void c_qei1_jumper(void)
{
    if (!g_jumper_qei) {
        t_skip("no jumpers PE1-PC5 / PE2-PC6 (optional)");
        return;
    }
    if (!periph_on(P_QEI, 1)) {
        t_fail("QEI1 clock");
        return;
    }
    GP(GPIOC, GP_AFSEL) |= 0x60u;
    GP(GPIOC, GP_PCTL) = (GP(GPIOC, GP_PCTL) & ~0x0FF00000u) | 0x06600000u; /* PhA1, PhB1 */
    QE(QEI1, QE_MAXPOS) = 0xFFFFFFFFu;
    QE(QEI1, QE_POS) = 0;
    QE(QEI1, QE_CTL) = (1u << 3) | 1u;                        /* CAPMODE = both phases, ENABLE */
    static const uint8_t seq[4] = { 0x02, 0x06, 0x04, 0x00 }; /* PE1 = A leads PE2 = B */
    for (int cyc = 0; cyc < 25; cyc++) {
        for (int s = 0; s < 4; s++) {
            GP_DATA(GPIOE, 0x06) = seq[s];
            delay_us(20);
        }
    }
    uint32_t pos = QE(QEI1, QE_POS), stat = QE(QEI1, QE_STAT);
    SC(0x500 + 4 * P_QEI) |= 2u;
    delay_us(1);
    SC(0x500 + 4 * P_QEI) &= ~2u;
    GP(GPIOC, GP_AFSEL) &= ~0x60u;
    GP(GPIOC, GP_PCTL) &= ~0x0FF00000u;
    t_gold("pos_after_100_edges", pos);
    t_check(pos == 100u || pos == (uint32_t)-100, "pos=%d dir_bit=%u", (int32_t)pos, (stat >> 1) & 1u);
}

void suite_qei(void)
{
    t_suite("qei");
    run_case("qei0_registers", c_qei_regs);
    run_case("qei1_jumper_quadrature", c_qei1_jumper);
}
