#include "tm4c123_regs.h"
#include "board.h"

uint32_t g_sysclk_hz = 16000000u;
int g_pll_locked;
reset_snapshot_t g_snap;
noinit_t g_noinit __attribute__((section(".noinit")));

/* ---------------- clock: 16 MHz crystal -> PLL 400 MHz -> /5 = 80 MHz ----------------
 * Same register sequence as TivaWare SysCtlClockSet(SYSCTL_SYSDIV_2_5 | USE_PLL |
 * XTAL_16MHZ | OSC_MAIN) / Valvano PLL_Init, written with RCC2. */
int clock_init_80mhz(void)
{
    SC(SC_RCC2) |= 0x80000000u; /* USERCC2 */
    SC(SC_RCC2) |= 0x00000800u; /* BYPASS2: run from oscillator while configuring */
    SC(SC_RCC) = (SC(SC_RCC) & ~0x000007C0u) | (0x15u << 6); /* XTAL = 16 MHz */
    SC(SC_RCC) &= ~0x00000001u;                              /* MOSCDIS = 0: main oscillator on */
    SC(SC_RCC2) &= ~0x00000070u;                             /* OSCSRC2 = main oscillator */
    SC(SC_RCC2) &= ~0x00002000u;                             /* PWRDN2 = 0: PLL on */
    SC(SC_RCC2) |= 0x40000000u;                              /* DIV400 */
    SC(SC_RCC2) = (SC(SC_RCC2) & ~0x1FC00000u) | (4u << 22); /* SYSDIV2:LSB = 4 -> /5 */
    uint32_t n = 0;
    while ((SC(SC_RIS) & 0x40u) == 0) { /* PLLLRIS */
        if (++n > 2000000u) {
            SC(SC_RCC2) |= 0x00000800u; /* stay bypassed: system clock = 16 MHz crystal */
            SC(SC_RCC2) &= ~0x1FC00000u;
            SC(SC_RCC2) &= ~0x40000000u;
            g_sysclk_hz = 16000000u;
            g_pll_locked = 0;
            return 0;
        }
    }
    SC(SC_RCC2) &= ~0x00000800u; /* use the PLL */
    g_sysclk_hz = 80000000u;
    g_pll_locked = 1;
    return 1;
}

/* ---------------- time base ---------------- */
static uint64_t tb_acc;
static uint32_t tb_last;

void tb_start(void)
{
    R32(STK_CTRL) = 0;
    R32(STK_LOAD) = 0x00FFFFFFu;
    R32(STK_VAL) = 0;
    R32(STK_CTRL) = 0x5; /* processor clock, enabled, no interrupt */
    tb_last = R32(STK_VAL) & 0x00FFFFFFu;
    tb_acc = 0;
}

uint64_t tb_ticks(void)
{
    uint32_t v = R32(STK_VAL) & 0x00FFFFFFu;
    tb_acc += (tb_last - v) & 0x00FFFFFFu; /* down counter */
    tb_last = v;
    return tb_acc;
}

uint32_t tb_us_since(uint64_t t0)
{
    return (uint32_t)((tb_ticks() - t0) / (g_sysclk_hz / 1000000u));
}

void delay_us(uint32_t us)
{
    uint64_t t0 = tb_ticks();
    uint64_t n = (uint64_t)us * (g_sysclk_hz / 1000000u);
    while (tb_ticks() - t0 < n) {}
}

void delay_ms(uint32_t ms)
{
    while (ms--) {
        delay_us(1000);
    }
}

int periph_on(unsigned idx, unsigned bit)
{
    SC(SC_RCGC(idx)) |= 1u << bit;
    for (uint32_t n = 0; n < 100000u; n++) {
        if (SC(SC_PR(idx)) & (1u << bit)) {
            return 1;
        }
    }
    return 0;
}

/* ---------------- LEDs ---------------- */
void leds_init(void)
{
    periph_on(P_GPIO, 5);
    GP(GPIOF, GP_DIR) |= 0x0Eu;
    GP(GPIOF, GP_AFSEL) &= ~0x0Eu;
    GP(GPIOF, GP_DEN) |= 0x0Eu;
    GP_DATA(GPIOF, 0x0E) = 0;
}

void leds_set(uint32_t mask)
{
    GP_DATA(GPIOF, 0x0E) = mask & 0x0Eu;
}

/* ---------------- reset snapshot ---------------- */
static const uint32_t gpio_base[6] = { GPIOA, GPIOB, GPIOC, GPIOD, GPIOE, GPIOF };
static const uint16_t gpio_off[12] = { GP_DIR,  GP_AFSEL, GP_DEN,  GP_PUR, GP_PDR,   GP_ODR,
                                       GP_DR2R, GP_PCTL,  GP_LOCK, GP_CR,  GP_AMSEL, GP_SLR };

void take_reset_snapshot(void)
{
    g_snap.rcc = SC(SC_RCC);
    g_snap.rcc2 = SC(SC_RCC2);
    g_snap.resc = SC(SC_RESC);
    g_snap.dslpclkcfg = SC(SC_DSLPCLKCFG);
    g_snap.gpiohbctl = SC(SC_GPIOHBCTL);
    g_snap.moscctl = SC(SC_MOSCCTL);
    g_snap.misc_ris = SC(SC_RIS);
    SC(SC_RCGC(P_GPIO)) |= 0x3Fu;
    for (uint32_t n = 0; n < 100000u && (SC(SC_PR(P_GPIO)) & 0x3Fu) != 0x3Fu; n++) {}
    for (int p = 0; p < 6; p++) {
        for (int r = 0; r < 12; r++) {
            g_snap.gpio[p][r] = GP(gpio_base[p], gpio_off[r]);
        }
    }
    g_snap.valid = 1;
}
