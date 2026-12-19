/* EK-TM4C123GXL live-monitor demo (firmware/tm4c123gxl-demo). Register level, no TivaWare.
 *
 *   SW1 (PF4)  next mode:  1 colour cycle (GPIO)  2 breathing (PWM1 gen 2/3, PF1-PF3)  3 buttons
 *   SW2 (PF0)  blink period 1000 -> 500 -> 250 -> 125 ms
 *   RESET      restarts; the banner prints the reset cause (EXT for the RESET button)
 *   UART0 115200 8N1 (ICDI virtual COM): 1/2/3 mode, f/s faster/slower, r software reset,
 *              x HardFault on purpose (to see it in the CPU monitor), h help
 * The CPU sleeps (WFI) between interrupts: SysTick 1 kHz, Timer0A 1 Hz, GPIOF edges, UART0 RX. */
#include <stdint.h>
#include "tm4c123_regs.h"

#define PWM1B      0x40029000u
#define PWM_ENABLE 0x008
#define PWM_GEN(n) (0x040 + 0x40 * (n))
#define PG_CTL     0x00
#define PG_LOAD    0x10
#define PG_CMPA    0x18
#define PG_CMPB    0x1C
#define PG_GENA    0x20
#define PG_GENB    0x24
#define PWM_LOAD   1249u /* 80 MHz / 64 / 1250 = 1 kHz */

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;

static volatile uint32_t ms, seconds, period_ms = 500, mode = 1, colour, fault_demo;
static volatile uint32_t sw1_last, sw2_last, presses1, presses2, rx_head, rx_tail, tick_flag, resc;
static volatile uint8_t rx_buf[64];
static const uint8_t colours[] = { 0x02, 0x08, 0x04, 0x0A, 0x0C, 0x06, 0x0E }; /* R G B Y C M W */
static const char *colour_names[] = { "kirmizi", "yesil", "mavi", "sari", "camgobegi", "mor", "beyaz" };

/* ---------------- UART0 ---------------- */
static void putc_(char c)
{
    while (UA(UART0, UA_FR) & UA_FR_TXFF) {}
    UA(UART0, UA_DR) = (uint8_t)c;
}

static void puts_(const char *s)
{
    while (*s) {
        if (*s == '\n') {
            putc_('\r');
        }
        putc_(*s++);
    }
}

static void putu(uint32_t v)
{
    char b[11];
    int i = 10;
    b[i] = 0;
    do {
        b[--i] = (char)('0' + v % 10);
        v /= 10;
    } while (v);
    puts_(&b[i]);
}

static void puthex(uint32_t v)
{
    puts_("0x");
    for (int i = 28; i >= 0; i -= 4) {
        putc_("0123456789ABCDEF"[(v >> i) & 15]);
    }
}

static void uart_init(void)
{
    SC(SC_RCGC(P_UART)) |= 1;
    SC(SC_RCGC(P_GPIO)) |= 1;
    while (!(SC(SC_PR(P_UART)) & 1) || !(SC(SC_PR(P_GPIO)) & 1)) {}
    GP(GPIOA, GP_AFSEL) |= 0x03;
    GP(GPIOA, GP_PCTL) = (GP(GPIOA, GP_PCTL) & ~0xFFu) | 0x11;
    GP(GPIOA, GP_DEN) |= 0x03;
    UA(UART0, UA_CTL) = 0;
    UA(UART0, UA_IBRD) = 43;
    UA(UART0, UA_FBRD) = 26;   /* 80 MHz / (16 * 115200) = 43.40 */
    UA(UART0, UA_LCRH) = 0x70; /* 8N1, FIFO */
    UA(UART0, UA_IM) = 0x50;   /* RX + RX timeout */
    UA(UART0, UA_CTL) = 0x301;
    nvic_enable(IRQ_UART0);
}

/* ---------------- clock 80 MHz (same sequence as the test firmware) ---------------- */
static void clock_80mhz(void)
{
    SC(SC_RCC2) |= 0x80000000u;
    SC(SC_RCC2) |= 0x00000800u;
    SC(SC_RCC) = (SC(SC_RCC) & ~0x000007C0u) | (0x15u << 6);
    SC(SC_RCC) &= ~1u;
    SC(SC_RCC2) &= ~0x70u;
    SC(SC_RCC2) &= ~0x2000u;
    SC(SC_RCC2) |= 0x40000000u;
    SC(SC_RCC2) = (SC(SC_RCC2) & ~0x1FC00000u) | (4u << 22);
    while (!(SC(SC_RIS) & 0x40u)) {}
    SC(SC_RCC2) &= ~0x800u;
}

/* ---------------- LEDs: GPIO or PWM on PF1 (R, M1PWM5) PF2 (B, M1PWM6) PF3 (G, M1PWM7) ---------------- */
static void leds_gpio(void)
{
    GP(GPIOF, GP_AFSEL) &= ~0x0Eu;
    R32(PWM1B + PWM_ENABLE) = 0;
}

static void leds_pwm(void)
{
    GP(GPIOF, GP_PCTL) = (GP(GPIOF, GP_PCTL) & ~0xFFF0u) | 0x5550u;
    GP(GPIOF, GP_AFSEL) |= 0x0Eu;
}

static void pwm_init(void)
{
    SC(SC_RCC) = (SC(SC_RCC) & ~0x000E0000u) | 0x00100000u | (5u << 17); /* USEPWMDIV, /64 */
    SC(SC_RCGC(P_PWM)) |= 2;
    while (!(SC(SC_PR(P_PWM)) & 2)) {}
    for (int g = 2; g <= 3; g++) {
        R32(PWM1B + PWM_GEN(g) + PG_CTL) = 0;
        R32(PWM1B + PWM_GEN(g) + PG_LOAD) = PWM_LOAD;
        R32(PWM1B + PWM_GEN(g) + PG_GENA) = 0x8C;  /* high at LOAD, low at CMPA down */
        R32(PWM1B + PWM_GEN(g) + PG_GENB) = 0x80C; /* high at LOAD, low at CMPB down */
        R32(PWM1B + PWM_GEN(g) + PG_CMPA) = PWM_LOAD - 1;
        R32(PWM1B + PWM_GEN(g) + PG_CMPB) = PWM_LOAD - 1;
        R32(PWM1B + PWM_GEN(g) + PG_CTL) = 1;
    }
}

/* duty 0..1000 per channel: r = M1PWM5 (gen2 B), b = M1PWM6 (gen3 A), g = M1PWM7 (gen3 B) */
static void pwm_set(uint32_t r, uint32_t g, uint32_t b)
{
    uint32_t en = 0;
    const uint32_t d[3] = { r, b, g };
    for (int i = 0; i < 3; i++) {
        uint32_t cmp = PWM_LOAD - (PWM_LOAD * d[i]) / 1000u;
        if (cmp < 1) {
            cmp = 1;
        }
        if (i == 0) {
            R32(PWM1B + PWM_GEN(2) + PG_CMPB) = cmp;
        }
        if (i == 1) {
            R32(PWM1B + PWM_GEN(3) + PG_CMPA) = cmp;
        }
        if (i == 2) {
            R32(PWM1B + PWM_GEN(3) + PG_CMPB) = cmp;
        }
        if (d[i] > 3) {
            en |= 1u << (5 + i);
        }
    }
    R32(PWM1B + PWM_ENABLE) = en;
}

static void set_mode(uint32_t m)
{
    mode = m;
    if (m == 2) {
        leds_pwm();
    } else {
        leds_gpio();
        GP_DATA(GPIOF, 0x0E) = 0;
    }
}

/* ---------------- interrupts ---------------- */
void SysTick_Handler(void)
{
    ms++;
    if (mode == 1) {
        if (ms % period_ms == 0) {
            colour = (colour + 1) % 7;
            GP_DATA(GPIOF, 0x0E) = colours[colour];
        }
    } else if (mode == 2) {
        if (ms % 10 == 0) { /* breathing: triangle wave, colour turns slowly */
            uint32_t ph = (ms * 2000u / (period_ms * 4)) % 2000u;
            uint32_t lvl = ph < 1000 ? ph : 2000 - ph;
            lvl = lvl * lvl / 1000; /* rough gamma */
            uint32_t c = colours[(ms / (period_ms * 4)) % 7];
            pwm_set(c & 2 ? lvl : 0, c & 8 ? lvl : 0, c & 4 ? lvl : 0);
        }
    } else {
        uint32_t in = GP_DATA(GPIOF, 0x11); /* low = pressed */
        uint32_t out = 0;
        if (!(in & 0x10)) {
            out |= 0x02; /* SW1 -> red */
        }
        if (!(in & 0x01)) {
            out |= 0x04; /* SW2 -> blue */
        }
        if (out == 0x06) {
            out = 0x08; /* both -> green */
        }
        GP_DATA(GPIOF, 0x0E) = out;
    }
}

void GPIOF_Handler(void)
{
    uint32_t mis = GP(GPIOF, GP_MIS);
    GP(GPIOF, GP_ICR) = mis;
    if ((mis & 0x10) && ms - sw1_last > 40) { /* SW1: next mode (40 ms debounce) */
        sw1_last = ms;
        presses1++;
        set_mode(mode % 3 + 1);
        tick_flag |= 2;
    }
    if ((mis & 0x01) && ms - sw2_last > 40) { /* SW2: blink period */
        sw2_last = ms;
        presses2++;
        period_ms = period_ms <= 125 ? 1000 : period_ms / 2;
        tick_flag |= 4;
    }
}

void Timer0A_Handler(void)
{
    TM(TIMER0, TM_ICR) = 1;
    seconds++;
    tick_flag |= 1;
}

void UART0_Handler(void)
{
    UA(UART0, UA_ICR) = 0x50;
    while (!(UA(UART0, UA_FR) & UA_FR_RXFE)) {
        uint8_t c = (uint8_t)UA(UART0, UA_DR);
        uint32_t n = (rx_head + 1) % sizeof rx_buf;
        if (n != rx_tail) {
            rx_buf[rx_head] = c;
            rx_head = n;
        }
    }
}

void HardFault_Handler(void)
{
    for (;;) {
        GP_DATA(GPIOF, 0x0E) = (ms / 0x40000u) & 1 ? 0x02 : 0;
    }
}

void Default_Handler(void)
{
    for (;;) {}
}

/* ---------------- main ---------------- */
static void help(void)
{
    puts_(
        "Komutlar: 1 renk dongusu, 2 nefes (PWM), 3 dugmeler, f hizli, s yavas, r yazilim reseti, x HardFault, h yardim\n"
        "SW1 = sonraki mod, SW2 = yanip sonme suresi, RESET = bastan baslat\n");
}

static void status(void)
{
    static const char *mn[] = { "", "renk dongusu", "nefes (PWM)", "dugmeler" };
    puts_("t=");
    putu(seconds);
    puts_(" s  mod=");
    puts_(mn[mode]);
    puts_("  sure=");
    putu(period_ms);
    puts_(" ms  renk=");
    puts_(colour_names[colour]);
    puts_("  SW1=");
    putu(presses1);
    puts_(" SW2=");
    putu(presses2);
    puts_("\n");
}

int main(void)
{
    resc = SC(SC_RESC);
    SC(SC_RESC) = 0;
    clock_80mhz();
    uart_init();
    /* GPIOF: PF1-3 outputs, PF0 (locked) and PF4 inputs with pull-up, falling-edge interrupts */
    SC(SC_RCGC(P_GPIO)) |= 0x20;
    while (!(SC(SC_PR(P_GPIO)) & 0x20)) {}
    GP(GPIOF, GP_LOCK) = GPIO_LOCK_KEY;
    GP(GPIOF, GP_CR) |= 0x01;
    GP(GPIOF, GP_LOCK) = 0;
    GP(GPIOF, GP_DIR) = (GP(GPIOF, GP_DIR) & ~0x11u) | 0x0Eu;
    GP(GPIOF, GP_PUR) |= 0x11;
    GP(GPIOF, GP_DEN) |= 0x1F;
    GP(GPIOF, GP_IS) &= ~0x11u;
    GP(GPIOF, GP_IBE) &= ~0x11u;
    GP(GPIOF, GP_IEV) &= ~0x11u;
    GP(GPIOF, GP_ICR) = 0x11;
    GP(GPIOF, GP_IM) |= 0x11;
    nvic_enable(30);
    pwm_init();
    /* Timer0A: 1 s periodic */
    SC(SC_RCGC(P_TIMER)) |= 1;
    while (!(SC(SC_PR(P_TIMER)) & 1)) {}
    TM(TIMER0, TM_CTL) = 0;
    TM(TIMER0, TM_CFG) = 0;
    TM(TIMER0, TM_TAMR) = 2;
    TM(TIMER0, TM_TAILR) = 80000000u - 1;
    TM(TIMER0, TM_ICR) = 1;
    TM(TIMER0, TM_IMR) = 1;
    TM(TIMER0, TM_CTL) = 1;
    nvic_enable(IRQ_TIMER0A);
    /* SysTick 1 kHz from the processor clock */
    R32(STK_LOAD) = 80000u - 1;
    R32(STK_VAL) = 0;
    R32(STK_CTRL) = 7;
    set_mode(1);

    puts_("\n=== EK-TM4C123GXL canli izleme demosu ===\nReset nedeni (RESC): ");
    puthex(resc);
    if (resc & 1) {
        puts_(" EXT (RESET dugmesi)");
    }
    if (resc & 2) {
        puts_(" POR (guc acilisi)");
    }
    if (resc & 0x10) {
        puts_(" SW (yazilim)");
    }
    if (resc & 0x28) {
        puts_(" WDT");
    }
    puts_("\n");
    help();

    for (;;) {
        __asm volatile("wfi");
        if (tick_flag) {
            uint32_t f = tick_flag;
            tick_flag = 0;
            if (f & 2) {
                puts_("SW1: mod degisti\n");
            }
            if (f & 4) {
                puts_("SW2: sure ");
                putu(period_ms);
                puts_(" ms\n");
            }
            if (f & 1) {
                status();
            }
        }
        while (rx_tail != rx_head) {
            char c = (char)rx_buf[rx_tail];
            rx_tail = (rx_tail + 1) % sizeof rx_buf;
            switch (c) {
                case '1':
                case '2':
                case '3':
                    set_mode((uint32_t)(c - '0'));
                    status();
                    break;
                case 'f':
                    if (period_ms > 125) {
                        period_ms /= 2;
                    }
                    status();
                    break;
                case 's':
                    if (period_ms < 2000) {
                        period_ms *= 2;
                    }
                    status();
                    break;
                case 'h':
                case '?':
                    help();
                    break;
                case 'r':
                    puts_("yazilim reseti...\n");
                    while (UA(UART0, UA_FR) & UA_FR_BUSY) {}
                    R32(SCB_AIRCR) = 0x05FA0004u;
                    break;
                case 'x':
                    puts_("HardFault gosterimi: gecersiz adrese okuma\n");
                    while (UA(UART0, UA_FR) & UA_FR_BUSY) {}
                    fault_demo = R32(0xFFFFFFF0u);
                    break;
                case '\r':
                case '\n':
                    break;
                default:
                    putc_(c);
                    puts_(" ? (h = yardim)\n");
            }
        }
    }
}

/* ---------------- startup ---------------- */
void Reset_Handler(void)
{
    uint32_t *s = &_sidata, *d = &_sdata;
    while (d < &_edata) {
        *d++ = *s++;
    }
    for (d = &_sbss; d < &_ebss;) {
        *d++ = 0;
    }
    R32(SCB_CPACR) |= 0xFu << 20; /* FPU on */
    main();
    for (;;) {}
}

__attribute__((section(".vectors"), used)) static void (*const vectors[16 + 139])(void) = {
    [0] = (void (*)(void))(uintptr_t)&_estack,
    [1] = Reset_Handler,
    [2] = Default_Handler,
    [3] = HardFault_Handler,
    [4 ... 14] = Default_Handler,
    [15] = SysTick_Handler,
    [16 ... 16 + 138] = Default_Handler,
    [16 + IRQ_UART0] = UART0_Handler,
    [16 + IRQ_TIMER0A] = Timer0A_Handler,
    [16 + 30] = GPIOF_Handler,
};
