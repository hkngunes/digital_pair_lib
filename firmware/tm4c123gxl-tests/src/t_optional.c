/* Reset tests (build RESET_TESTS=1) and the optional suites of the "full" build:
 * uDMA, hibernation, CAN, USB. None of them needs external wiring. */
#include "tm4c123_regs.h"
#include "report.h"
#include "board.h"
#include "tests.h"

/* ================= reset (SW reset, then watchdog reset) ================= */
#define RST_MAGIC 0x52535431u

static void c_reset_sequence(void)
{
    uint32_t resc = g_snap.resc;
    if (g_noinit.magic == RST_MAGIC && g_noinit.phase == 1) {
        t_check((resc & 0x10u) != 0, "after SYSRESETREQ RESC=0x%08x (SW bit 4)", resc);
        t_gold("resc_after_sw", resc & 0x3Fu);
        g_noinit.phase = 2;
        out_printf("INFO watchdog 0 reset in 100 ms; the program starts again\r\n");
        uart0_flush();
        periph_on(P_WD, 0);
        WD(WDT0, WD_LOCK) = WD_UNLOCK_KEY;
        WD(WDT0, WD_LOAD) = g_sysclk_hz / 20u; /* reset at the second timeout: 100 ms */
        WD(WDT0, WD_CTL) = 3u;                 /* INTEN | RESEN */
        nvic_disable(IRQ_WDT);
        delay_ms(400);
        g_noinit.magic = 0;
        out_printf("INFO no watchdog reset happened\r\n");
    } else if (g_noinit.magic == RST_MAGIC && g_noinit.phase == 2) {
        g_noinit.magic = 0;
        t_gold("resc_after_wdt", resc & 0x3Fu);
        t_check((resc & 0x08u) != 0, "after watchdog RESC=0x%08x (WDT0 bit 3)", resc);
    } else if (resc & 0x18u) {
        t_fail("reset by SW/WDT but marker lost (SRAM not kept over reset?) RESC=0x%08x", resc);
    } else {
        g_noinit.magic = RST_MAGIC;
        g_noinit.phase = 1;
        out_printf("INFO software reset now (AIRCR.SYSRESETREQ); the program starts again\r\n");
        uart0_flush();
        __asm volatile("dsb" ::: "memory");
        R32(SCB_AIRCR) = 0x05FA0004u;
        __asm volatile("dsb" ::: "memory");
        delay_ms(100);
        g_noinit.magic = 0;
        t_fail("SYSRESETREQ did not reset");
    }
}

void suite_reset(void)
{
    t_suite("reset");
    run_case("sw_then_watchdog", c_reset_sequence);
}

#ifdef FULL_SUITES
/* ================= uDMA: software channel 30, memory to memory ================= */
static uint32_t dma_table[256] __attribute__((aligned(1024)));
static uint32_t dma_src[64], dma_dst[64];

static void c_udma_mem2mem(void)
{
    if (!periph_on(P_DMA, 0)) {
        t_fail("uDMA clock");
        return;
    }
    t_reg("DMASTAT", UDMA + 0x000);
    t_reg("PeriphID0", UDMA + 0xFE0);
    for (int i = 0; i < 64; i++) {
        dma_src[i] = 0xD0A00000u + (uint32_t)i * 0x01010101u;
        dma_dst[i] = 0;
    }
    DM(0x004) = 1u;                             /* DMACFG.MASTEN */
    DM(0x008) = (uint32_t)(uintptr_t)dma_table; /* DMACTLBASE */
    /* volatile + barrier: the control structure must be in SRAM before DMASWREQ. Without them
   * GCC -O2 moved these three stores after the DMASWREQ write (found in the emulator,
   * 2026-12-18); the uDMA then read an empty structure. */
    volatile uint32_t *e = &dma_table[30 * 4];
    e[0] = (uint32_t)(uintptr_t)&dma_src[63];
    e[1] = (uint32_t)(uintptr_t)&dma_dst[63];
    e[2] = (2u << 30) | (2u << 28) | (2u << 26) | (2u << 24) | (3u << 14) | (63u << 4) |
           2u; /* words, arb 8, auto */
    __asm volatile("dsb" ::: "memory");
    DM(0x034) = 1u << 30; /* DMAALTCLR: primary */
    DM(0x024) = 1u << 30; /* DMAREQMASKCLR */
    DM(0x028) = 1u << 30; /* DMAENASET */
    DM(0x014) = 1u << 30; /* DMASWREQ */
    int done = WAIT_UNTIL((e[2] & 7u) == 0, 10);
    int ok = done;
    for (int i = 0; i < 64; i++) {
        if (dma_dst[i] != dma_src[i]) {
            ok = 0;
            break;
        }
    }
    t_gold("chctl_after", e[2]);
    t_gold("enaset_after", DM(0x028) & (1u << 30));
    DM(0x004) = 0;
    t_check(ok, "done=%d chctl=0x%08x dst[63]=0x%08x", done, e[2], dma_dst[63]);
}

void suite_udma(void)
{
    t_suite("udma");
    run_case("sw_channel_mem2mem", c_udma_mem2mem);
}

/* ================= hibernation module: RTC on the 32.768 kHz crystal ================= */
static int hib_wrc(void)
{
    return WAIT_UNTIL(HB(0x010) & 0x80000000u, 50);
}

static uint32_t hib_time(void) /* seconds * 32768 + subseconds */
{
    uint32_t s1, ss, s2;
    do {
        s1 = HB(0x000);
        ss = HB(0x028) & 0x7FFFu;
        s2 = HB(0x000);
    } while (s1 != s2);
    return s1 * 32768u + ss;
}

static void c_hib_rtc(void)
{
    if (!periph_on(P_HIB, 0)) {
        t_fail("HIB clock");
        return;
    }
    t_reg("HIBCTL", HIB + 0x010);
    if (!(HB(0x010) & 0x40u)) {
        hib_wrc();
        HB(0x010) = 0x40u; /* CLK32EN */
        hib_wrc();
    }
    if (!(HB(0x010) & 1u)) {
        hib_wrc();
        HB(0x00C) = 0; /* RTCLD */
        hib_wrc();
        HB(0x010) |= 1u; /* RTCEN */
        hib_wrc();
    }
    /* wait for the crystal: subseconds must move */
    uint32_t a = hib_time();
    int running = WAIT_UNTIL(hib_time() != a, 2000);
    if (!running) {
        t_fail("RTC not counting (32.768 kHz crystal?)");
        return;
    }
    uint64_t t0 = tb_ticks();
    a = hib_time();
    delay_ms(100);
    uint32_t b = hib_time();
    uint32_t us = tb_us_since(t0);
    uint32_t ticks = b - a, exp = (uint32_t)((uint64_t)us * 32768u / 1000000u);
    t_val("rtc_ticks_100ms", "%u expected %u", ticks, exp);
    uint32_t diff = ticks > exp ? ticks - exp : exp - ticks;
    t_check(diff < exp / 50u, "ticks=%u expected=%u", ticks, exp);
}

static void c_hib_data(void)
{
    /* battery backed memory: VBAT is tied to 3.3 V on the LaunchPad, so it keeps its
   * content over resets while the board is powered */
    if (!(SC(SC_PR(P_HIB)) & 1u)) {
        t_skip("HIB not ready");
        return;
    }
    uint32_t magic = HB(0x030), count = HB(0x034);
    if (magic != 0x4B1BDA7Au) {
        count = 0;
    }
    count++;
    hib_wrc();
    HB(0x030) = 0x4B1BDA7Au;
    hib_wrc();
    HB(0x034) = count;
    hib_wrc();
    int ok = HB(0x030) == 0x4B1BDA7Au && HB(0x034) == count;
    t_val("boot_count", "%u (HIB data, kept while powered)", count);
    t_check(ok, "count=%u", count);
}

void suite_hib(void)
{
    t_suite("hib");
    run_case("rtc_32k", c_hib_rtc);
    run_case("battery_backed_data", c_hib_data);
}

/* ================= CAN0: internal loopback + silent (no transceiver needed) ================= */
static int can_if_wait(uint32_t crq)
{
    return WAIT_UNTIL(!(CA(crq) & 0x8000u), 5);
}

static void c_can_loopback(void)
{
    if (!periph_on(P_CAN, 0)) {
        t_fail("CAN0 clock");
        return;
    }
    t_reg("CANCTL_reset", CAN0 + 0x000);
    t_reg("CANBIT_reset", CAN0 + 0x00C);
    CA(0x000) = 0x41u;                                                               /* INIT | CCE */
    CA(0x00C) = (1u << 12) | (12u << 8) | (0u << 6) | (g_sysclk_hz / 8000000u - 1u); /* 500 kbit/s: 16 tq */
    CA(0x018) = 0;
    CA(0x000) = 0x81u;                 /* INIT | TEST */
    CA(0x014) = (1u << 4) | (1u << 3); /* LBACK | SILENT */
    /* message object 2: receive standard ID 0x123 */
    CA(0x084) = 0xF0u; /* IF2CMSK: WRNRD MASK ARB CONTROL */
    CA(0x088) = 0xFFFFu;
    CA(0x08C) = 0x1FFCu; /* exact ID match */
    CA(0x090) = 0;
    CA(0x094) = 0x8000u | (0x123u << 2); /* MSGVAL, receive */
    CA(0x098) = 0x1088u;                 /* UMASK | EOB | DLC 8 */
    CA(0x080) = 2u;
    int ok = can_if_wait(0x080);
    /* message object 1: transmit standard ID 0x123, 8 bytes */
    CA(0x024) = 0xB3u; /* IF1CMSK: WRNRD ARB CONTROL DATAA DATAB */
    CA(0x030) = 0;
    CA(0x034) = 0xA000u | (0x123u << 2); /* MSGVAL | DIR(transmit) */
    CA(0x038) = 0x0088u;                 /* EOB | DLC 8 */
    CA(0x03C) = 0x3412u;
    CA(0x040) = 0x7856u;
    CA(0x044) = 0xBC9Au;
    CA(0x048) = 0xF0DEu;
    CA(0x020) = 1u;
    ok &= can_if_wait(0x020);
    CA(0x000) = 0x80u; /* leave INIT, keep TEST */
    CA(0x024) = 0x84u; /* WRNRD | TXRQST */
    CA(0x020) = 1u;
    ok &= can_if_wait(0x020);
    int rx = WAIT_UNTIL(CA(0x120) & 2u, 20); /* NWDA1: object 2 has new data */
    CA(0x084) = 0x3Fu;                       /* read: ARB CONTROL CLRINTPND NEWDAT DATAA DATAB */
    CA(0x080) = 2u;
    can_if_wait(0x080);
    uint32_t mctl = CA(0x098), d0 = CA(0x09C), d1 = CA(0x0A0), d2 = CA(0x0A4), d3 = CA(0x0A8);
    uint32_t sts = CA(0x004);
    CA(0x000) = 0x01u; /* back to INIT */
    int data_ok = d0 == 0x3412u && d1 == 0x7856u && d2 == 0xBC9Au && d3 == 0xF0DEu && (mctl & 0xFu) == 8u;
    t_gold("sts", sts & 0x1Fu);
    t_check(ok && rx && data_ok, "rx=%d mctl=0x%04x data=%04x %04x %04x %04x sts=0x%x", rx, mctl, d0, d1, d2,
            d3, sts);
}

void suite_can(void)
{
    t_suite("can");
    run_case("can0_loopback_silent", c_can_loopback);
}

/* ================= USB0: register access only ================= */
static void c_usb_regs(void)
{
    if (!periph_on(P_USB, 0)) {
        t_fail("USB0 clock");
        return;
    }
    t_reg("USBPP", USB0 + 0xFC0);
    t_reg("USBPC", USB0 + 0xFC4);
    R8(USB0 + 0x000) = 0x2A; /* FADDR */
    uint32_t fa = R8(USB0 + 0x000);
    R8(USB0 + 0x000) = 0;
    t_gold("faddr_rw", fa);
    t_check(fa == 0x2A, "FADDR=0x%02x", fa);
}

void suite_usb(void)
{
    t_suite("usb");
    run_case("usb0_registers", c_usb_regs);
}
#endif
