/* Boot snapshot, Cortex-M4 core, NVIC, SysTick, exceptions and faults. */
#include "tm4c123_regs.h"
#include "report.h"
#include "board.h"
#include "tests.h"
#include "golden.h"
#include "golden_expected.h"

/* ================= boot: values captured before any init ================= */
static void c_reset_values(void)
{
    if (!g_snap.valid) {
        t_skip("no snapshot");
        return;
    }
    t_reg_val("RCC", SYSCTL + SC_RCC, g_snap.rcc);
    t_reg_val("RCC2", SYSCTL + SC_RCC2, g_snap.rcc2);
    t_reg_val("DSLPCLKCFG", SYSCTL + SC_DSLPCLKCFG, g_snap.dslpclkcfg);
    t_reg_val("GPIOHBCTL", SYSCTL + SC_GPIOHBCTL, g_snap.gpiohbctl);
    t_reg_val("MOSCCTL", SYSCTL + SC_MOSCCTL, g_snap.moscctl);
    t_val("RESC", "0x%08x (reset cause: bit0 EXT, 1 POR, 2 BOR, 3 WDT0, 4 SW, 5 WDT1)", g_snap.resc);
    t_val("RIS_at_reset", "0x%08x", g_snap.misc_ris);
    static const char *pn[6] = { "A", "B", "C", "D", "E", "F" };
    static const char *rn[12] = { "DIR",  "AFSEL", "DEN",  "PUR", "PDR",   "ODR",
                                  "DR2R", "PCTL",  "LOCK", "CR",  "AMSEL", "SLR" };
    static const uint16_t ro[12] = { GP_DIR,  GP_AFSEL, GP_DEN,  GP_PUR, GP_PDR,   GP_ODR,
                                     GP_DR2R, GP_PCTL,  GP_LOCK, GP_CR,  GP_AMSEL, GP_SLR };
    static const uint32_t pb[6] = { GPIOA, GPIOB, GPIOC, GPIOD, GPIOE, GPIOF };
    char name[16];
    for (int p = 0; p < 6; p++) {
        for (int r = 0; r < 12; r++) {
            int n = 0;
            name[n++] = 'P';
            name[n++] = pn[p][0];
            name[n++] = '_';
            for (const char *s = rn[r]; *s; s++) {
                name[n++] = *s;
            }
            name[n] = 0;
            t_reg_val(name, pb[p] + ro[r], g_snap.gpio[p][r]);
        }
    }
    /* well known reset values (datasheet + memory notes): GPIOF locked, PF0 commit off */
    int ok = g_snap.gpio[5][8] == 1u && (g_snap.gpio[5][9] & 1u) == 0 && (g_snap.gpio[2][9] & 0xFu) == 0;
    t_check(ok, "GPIOF.LOCK=0x%x GPIOF.CR=0x%x GPIOC.CR=0x%x", g_snap.gpio[5][8], g_snap.gpio[5][9],
            g_snap.gpio[2][9]);
}

static void c_ids(void)
{
    t_reg("DID0", SYSCTL + SC_DID0);
    t_reg("DID1", SYSCTL + SC_DID1);
    t_reg("DC0", SYSCTL + SC_DC0);
    t_reg("DC1", SYSCTL + SC_DC1);
    t_reg("DC2", SYSCTL + SC_DC2);
    t_reg("DC3", SYSCTL + SC_DC3);
    t_reg("DC4", SYSCTL + SC_DC4);
    t_reg("SYSPROP", SYSCTL + SC_SYSPROP);
    t_reg("BOOTCFG", SYSCTL + SC_BOOTCFG);
    t_reg("USER_REG0", SYSCTL + SC_USER_REG0);
    t_reg("FSIZE", FLASHC + FL_FSIZE);
    t_reg("SSIZE", FLASHC + FL_SSIZE);
    static const char *pp[] = {
        "PPWD",  "PPTIMER", "PPGPIO", "PPDMA", "PP4",  "PPHIB", "PPUART",   "PPSSI",
        "PPI2C", "PP9",     "PPUSB",  "PP11",  "PP12", "PPCAN", "PPADC",    "PPACMP",
        "PPPWM", "PPQEI",   "PP18",   "PP19",  "PP20", "PP21",  "PPEEPROM", "PPWTIMER"
    };
    for (unsigned i = 0; i < 24; i++) {
        t_reg(pp[i], SYSCTL + SC_PP(i));
    }
    t_reg("CPUID", SCB_CPUID);
    t_reg("ID_PFR0", SCB_ID_PFR0);
    t_reg("ID_ISAR0", SCB_ID_ISAR0);
    t_reg("MPU_TYPE", MPU_TYPE);
    t_reg("ICTR", ICTR);
    t_reg("STK_CALIB", STK_CALIB);
    t_reg("MVFR0", MVFR0);
    t_reg("MVFR1", MVFR1);
    t_reg("FPCCR", FPCCR);
    t_reg("FPDSCR", FPDSCR);
    t_reg("CCR", SCB_CCR);
    t_reg("AIRCR", SCB_AIRCR);
    uint32_t did0 = SC(SC_DID0), did1 = SC(SC_DID1), cpuid = R32(SCB_CPUID);
    /* DID0.CLASS = 5 (TM4C123), DID1.PARTNO = 0xA1 (TM4C123GH6PM), CPUID = Cortex-M4 */
    int ok = ((did0 >> 16) & 0xFFu) == 0x05u && ((did1 >> 16) & 0xFFu) == 0xA1u &&
             (cpuid & 0xFF0FFFF0u) == 0x410FC240u;
    t_check(ok, "DID0=0x%08x DID1=0x%08x CPUID=0x%08x", did0, did1, cpuid);
}

void suite_boot(void)
{
    t_suite("boot");
    run_case("reset_values", c_reset_values);
    run_case("ids", c_ids);
}

/* ================= core ================= */
static void c_actlr(void)
{
    /* make bus faults precise so the fault tests see an exact BFAR */
    R32(ACTLR) |= 2u;
    t_gold("ACTLR", R32(ACTLR));
    t_pass("");
}

static void c_alu(void)
{
    uint32_t h = golden_alu();
    t_gold("alu_hash", h);
    t_check(h == GOLD_ALU, "got=0x%08x exp=0x%08x", h, GOLD_ALU);
}

static void c_flags(void)
{
    uint32_t f = golden_flags();
    t_gold("apsr_flags", f);
    t_check(f == GOLD_FLAGS, "got=0x%08x exp=0x%08x", f, GOLD_FLAGS);
}

static void c_div0(void)
{
    volatile uint32_t a = 1234, z = 0;
    volatile int32_t mn = (int32_t)0x80000000, m1 = -1;
    uint32_t q;
    int32_t s;
    __asm volatile("udiv %0, %1, %2" : "=r"(q) : "r"(a), "r"(z));
    __asm volatile("sdiv %0, %1, %2" : "=r"(s) : "r"(mn), "r"(m1));
    t_check(q == 0 && s == (int32_t)0x80000000, "udiv/0=%u sdiv(min,-1)=0x%08x", q, (uint32_t)s);
}

static void c_unaligned(void)
{
    static uint8_t buf[12] __attribute__((aligned(4))) = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66,
                                                           0x77, 0x88, 0x99, 0xAA, 0xBB, 0xCC };
    volatile uint32_t *p = (volatile uint32_t *)(buf + 1);
    volatile uint16_t *h = (volatile uint16_t *)(buf + 3);
    uint32_t v = *p;
    uint16_t w = *h;
    *p = 0xDEADBEEFu;
    int ok = v == 0x55443322u && w == 0x5544u && buf[1] == 0xEF && buf[4] == 0xDE;
    t_check(ok, "ldr=0x%08x ldrh=0x%04x", v, w);
}

static void do_div0_trap(void)
{
    volatile uint32_t a = 5, z = 0, q;
    __asm volatile("udiv %0, %1, %2" : "=r"(q) : "r"(a), "r"(z));
    (void)q;
}

static void c_div0_trap(void)
{
    R32(SCB_CCR) |= 0x10u; /* DIV_0_TRP */
    int f = expect_fault(do_div0_trap);
    R32(SCB_CCR) &= ~0x10u;
    t_gold("div0_cfsr", f ? g_fault_cfsr : 0);
    t_check(f && (g_fault_cfsr & (1u << 25)), "faulted=%d cfsr=0x%08x", f, g_fault_cfsr);
}

static void do_udf(void)
{
    __asm volatile("udf #0");
}

static void c_udf(void)
{
    int f = expect_fault(do_udf);
    t_gold("udf_cfsr", f ? g_fault_cfsr : 0);
    t_check(f && (g_fault_cfsr & (1u << 16)), "faulted=%d cfsr=0x%08x", f, g_fault_cfsr);
}

static void do_gated_read(void)
{
    (void)R32(0x4000E000u + UA_FR);
} /* UART2, clock off */

static void c_gated_periph(void)
{
    SC(SC_RCGC(P_UART)) &= ~(1u << 2);
    int f = expect_fault(do_gated_read);
    t_gold("gated_cfsr", f ? g_fault_cfsr : 0);
    t_gold("gated_bfar", f ? g_fault_bfar : 0);
    t_check(f && (g_fault_cfsr & 0x0000FF00u), "faulted=%d cfsr=0x%08x bfar=0x%08x", f, g_fault_cfsr,
            g_fault_bfar);
}

static void do_beyond_flash(void)
{
    (void)R32(0x00040000u);
}

static void c_beyond_flash(void)
{
    int f = expect_fault(do_beyond_flash);
    /* behaviour of the reserved region after the 256 KB flash is not confirmed: GOLD only */
    t_gold("beyond_flash_faulted", (uint32_t)f);
    t_gold("beyond_flash_cfsr", f ? g_fault_cfsr : 0);
    t_pass("faulted=%d", f);
}

static void c_svc(void)
{
    register uint32_t r0 __asm("r0") = 41;
    uint32_t before = g_svc_count;
    __asm volatile("svc #42" : "+r"(r0)::"memory");
    t_check(r0 == 42 && g_svc_number == 42 && g_svc_count == before + 1, "r0=%u num=%u", r0, g_svc_number);
}

static volatile uint32_t pendsv_hits;

static void pendsv_isr(void)
{
    pendsv_hits++;
}

static void c_pendsv(void)
{
    set_exc_handler(14, pendsv_isr);
    pendsv_hits = 0;
    R32(SCB_ICSR) = 1u << 28; /* PENDSVSET */
    __asm volatile("dsb\n isb" ::: "memory");
    t_check(pendsv_hits == 1, "hits=%u", pendsv_hits);
}

static void c_prio_bits(void)
{
    nvic_prio(IRQ_COMP0, 0xFF);
    uint8_t v = R8(NVIC_IPR8(IRQ_COMP0));
    nvic_prio(IRQ_COMP0, 0);
    R32(SCB_SHPR3) |= 0xFF000000u;
    uint32_t st = R32(SCB_SHPR3) >> 24;
    R32(SCB_SHPR3) &= 0x00FFFFFFu;
    t_gold("ipr_ff", v);
    t_gold("shpr3_systick_ff", st);
    t_check(v == 0xE0 && st == 0xE0, "ipr=0x%02x (3 priority bits expected)", v);
}

static void c_nvic_lines(void)
{
    uint32_t r[5];
    __asm volatile("cpsid i" ::: "memory");
    for (int i = 0; i < 5; i++) {
        R32(NVIC_ISER(i)) = 0xFFFFFFFFu;
        r[i] = R32(NVIC_ISER(i));
    }
    for (int i = 0; i < 5; i++) {
        R32(NVIC_ICER(i)) = 0xFFFFFFFFu;
        R32(NVIC_ICPR(i)) = 0xFFFFFFFFu;
    }
    __asm volatile("cpsie i" ::: "memory");
    t_gold("iser0", r[0]);
    t_gold("iser1", r[1]);
    t_gold("iser2", r[2]);
    t_gold("iser3", r[3]);
    t_gold("iser4", r[4]);
    /* 139 interrupt inputs: IRQ 0..138 */
    t_check(r[0] == 0xFFFFFFFFu && r[4] == 0x7FFu, "iser4=0x%08x", r[4]);
}

/* preemption order: LOW handler pends HIGH (preempts) and MID (same prio as LOW: waits) */
static char order[8];
static volatile int order_n;

static void rec(char c)
{
    if (order_n < 7) {
        order[order_n++] = c;
    }
}

static void isr_high(void)
{
    rec('H');
}

static void isr_mid(void)
{
    rec('M');
}

static void isr_low(void)
{
    rec('L');
    R32(NVIC_STIR) = IRQ_COMP1;
    __asm volatile("dsb\n isb" ::: "memory");
    R32(NVIC_STIR) = IRQ_TIMER2A;
    __asm volatile("dsb\n isb" ::: "memory");
    rec('l');
}

static void c_preempt(void)
{
    set_irq_handler(IRQ_COMP0, isr_low);
    set_irq_handler(IRQ_COMP1, isr_high);
    set_irq_handler(IRQ_TIMER2A, isr_mid);
    nvic_prio(IRQ_COMP0, 0xA0);
    nvic_prio(IRQ_COMP1, 0x20);
    nvic_prio(IRQ_TIMER2A, 0xA0);
    nvic_enable(IRQ_COMP0);
    nvic_enable(IRQ_COMP1);
    nvic_enable(IRQ_TIMER2A);
    order_n = 0;
    R32(NVIC_STIR) = IRQ_COMP0;
    __asm volatile("dsb\n isb" ::: "memory");
    delay_us(10);
    order[order_n] = 0;
    /* BASEPRI masks priority >= 0x40 */
    int bp_ok;
    uint32_t mask = 0x40;
    __asm volatile("msr basepri, %0" ::"r"(mask) : "memory");
    int before = order_n;
    R32(NVIC_STIR) = IRQ_COMP1; /* 0x20 < 0x40: still taken */
    __asm volatile("dsb\n isb" ::: "memory");
    int high_taken = order_n == before + 1;
    R32(NVIC_STIR) = IRQ_TIMER2A; /* 0xA0: masked */
    __asm volatile("dsb\n isb" ::: "memory");
    int masked = order_n == before + 1;
    mask = 0;
    __asm volatile("msr basepri, %0" ::"r"(mask) : "memory");
    __asm volatile("isb" ::: "memory");
    bp_ok = high_taken && masked && order_n == before + 2;
    nvic_disable(IRQ_COMP0);
    nvic_disable(IRQ_COMP1);
    nvic_disable(IRQ_TIMER2A);
    uint32_t code = 0;
    for (int i = 0; i < 4; i++) {
        code = (code << 8) | (uint8_t)order[i];
    }
    t_gold("preempt_order", code);
    t_check(order[0] == 'L' && order[1] == 'H' && order[2] == 'l' && order[3] == 'M' && bp_ok,
            "order=%c%c%c%c basepri=%d", order[0], order[1], order[2], order[3], bp_ok);
}

static volatile uint32_t systick_hits;

static void systick_isr(void)
{
    systick_hits++;
}

static void c_systick(void)
{
    set_exc_handler(15, systick_isr);
    R32(STK_CTRL) = 0;
    uint32_t load = g_sysclk_hz / 1000u - 1u; /* 1 ms */
    R32(STK_LOAD) = load;
    R32(STK_VAL) = 0;
    systick_hits = 0;
    R32(STK_CTRL) = 7; /* core clock, interrupt, enable */
    uint32_t loops = 0;
    while (systick_hits < 20 && ++loops < 50000000u) {}
    uint32_t ctrl = R32(STK_CTRL);
    R32(STK_CTRL) = 0;
    uint32_t lr = R32(STK_LOAD);
    tb_start(); /* restore the free running time base */
    t_gold("load_readback", lr);
    t_check(systick_hits >= 20 && lr == load, "hits=%u loops=%u ctrl=0x%x", systick_hits, loops, ctrl);
}

static volatile uint32_t vtor_hits;

static void vtor_pendsv(void)
{
    vtor_hits++;
}

static uint32_t ram_vectors[256] __attribute__((aligned(1024)));

static void c_vtor(void)
{
    const uint32_t *flash_vt = (const uint32_t *)0;
    for (int i = 0; i < 155; i++) {
        ram_vectors[i] = flash_vt[i];
    }
    ram_vectors[14] = (uint32_t)(uintptr_t)vtor_pendsv;
    vtor_hits = 0;
    R32(SCB_VTOR) = (uint32_t)(uintptr_t)ram_vectors;
    __asm volatile("dsb\n isb" ::: "memory");
    uint32_t rb = R32(SCB_VTOR);
    R32(SCB_ICSR) = 1u << 28;
    __asm volatile("dsb\n isb" ::: "memory");
    R32(SCB_VTOR) = 0;
    __asm volatile("dsb\n isb" ::: "memory");
    t_check(vtor_hits == 1 && rb == (uint32_t)(uintptr_t)ram_vectors, "hits=%u vtor=0x%08x", vtor_hits, rb);
}

static void c_exclusive(void)
{
    static volatile uint32_t word = 5;
    uint32_t v, st1, st2;
    __asm volatile("ldrex %0, [%1]" : "=r"(v) : "r"(&word) : "memory");
    __asm volatile("strex %0, %2, [%1]" : "=&r"(st1) : "r"(&word), "r"(v + 1) : "memory");
    __asm volatile("ldrex %0, [%1]" : "=r"(v) : "r"(&word) : "memory");
    __asm volatile("clrex" ::: "memory");
    __asm volatile("strex %0, %2, [%1]" : "=&r"(st2) : "r"(&word), "r"(v + 10) : "memory");
    t_check(st1 == 0 && st2 == 1 && word == 6, "strex1=%u strex2=%u word=%u", st1, st2, word);
}

static void c_dwt(void)
{
    R32(DEMCR) |= 1u << 24; /* TRCENA */
    R32(DWT_CYCCNT) = 0;
    R32(DWT_CTRL) |= 1u;
    uint32_t a = R32(DWT_CYCCNT);
    delay_us(100);
    uint32_t b = R32(DWT_CYCCNT);
    t_val("cyccnt_100us", "%u (expect ~%u)", b - a, g_sysclk_hz / 10000u);
    uint32_t exp = g_sysclk_hz / 10000u;
    t_check(b - a > exp / 2 && b - a < exp * 2, "delta=%u", b - a);
}

static void c_control_psp(void)
{
    static uint32_t pstack[64] __attribute__((aligned(8)));
    uint32_t psp = (uint32_t)(uintptr_t)&pstack[64], ctl, sp_in, sp_back;
    __asm volatile("msr psp, %3        \n"
                   "mrs r1, control    \n"
                   "orr r1, r1, #2     \n" /* SPSEL = PSP */
                   "msr control, r1    \n"
                   "isb                \n"
                   "mov %1, sp         \n"
                   "mrs %0, control    \n"
                   "bic r1, r1, #2     \n"
                   "msr control, r1    \n"
                   "isb                \n"
                   "mov %2, sp         \n"
                   : "=r"(ctl), "=r"(sp_in), "=r"(sp_back)
                   : "r"(psp)
                   : "r1", "memory");
    t_check((ctl & 2u) && sp_in == psp && sp_back != psp, "control=0x%x sp_psp=0x%08x", ctl, sp_in);
}

/* cases that only depend on the Cortex-M4F core (also run by tools/qemu_selftest) */
void core_portable_cases(void)
{
    run_case("alu_golden", c_alu);
    run_case("apsr_flags", c_flags);
    run_case("div_by_zero", c_div0);
    run_case("unaligned", c_unaligned);
    run_case("div0_trap", c_div0_trap);
    run_case("udf_fault", c_udf);
    run_case("svc", c_svc);
    run_case("pendsv", c_pendsv);
    run_case("nvic_preempt", c_preempt);
    run_case("systick_irq", c_systick);
    run_case("vtor_relocate", c_vtor);
    run_case("ldrex_strex", c_exclusive);
    run_case("control_psp", c_control_psp);
}

void suite_core(void)
{
    t_suite("core");
    run_case("actlr", c_actlr);
    core_portable_cases();
    /* TM4C123 specific: priority bits, interrupt count, memory map, DWT */
    run_case("prio_bits", c_prio_bits);
    run_case("nvic_lines", c_nvic_lines);
    run_case("gated_periph_fault", c_gated_periph);
    run_case("beyond_flash", c_beyond_flash);
    run_case("dwt_cyccnt", c_dwt);
}
