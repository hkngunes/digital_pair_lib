/* FPU (golden values, lazy stacking) and memory (SRAM, bit-band, flash, EEPROM). */
#include "tm4c123_regs.h"
#include "report.h"
#include "board.h"
#include "tests.h"
#include "golden.h"
#include "golden_expected.h"

/* ================= FPU ================= */
static void c_fpu_golden(void)
{
    static const uint32_t exp[GOLDEN_FPU_N] = GOLD_FPU_INIT;
    uint32_t got[GOLDEN_FPU_N];
    golden_fpu(got);
    int bad = -1;
    for (int i = 0; i < GOLDEN_FPU_N; i++) {
        char key[4] = { 'r', (char)('0' + i / 10), (char)('0' + i % 10), 0 };
        t_gold(key, got[i]);
        if (got[i] != exp[i] && bad < 0) {
            bad = i;
        }
    }
    if (bad < 0) {
        t_pass("%u results", (uint32_t)GOLDEN_FPU_N);
    } else {
        t_fail("first mismatch r%d got=0x%08x exp=0x%08x", bad, got[bad], exp[bad]);
    }
}

static volatile uint32_t fpu_isr_hits;

static void fpu_clobber_isr(void)
{
    fpu_isr_hits++;
    /* clobber the caller-saved FP registers and FPSCR: hardware (lazy) stacking must restore them */
    uint32_t rz = 3u << 22;
    __asm volatile(
        "vmov s0, %0\n vmov s1, %0\n vmov s2, %0\n vmov s3, %0\n vmov s4, %0\n vmov s5, %0\n"
        "vmov s6, %0\n vmov s7, %0\n vmov s8, %0\n vmov s9, %0\n vmov s10, %0\n vmov s11, %0\n"
        "vmov s12, %0\n vmov s13, %0\n vmov s14, %0\n vmov s15, %0\n vmsr fpscr, %1\n" ::"r"(0x7F7FFFFFu),
        "r"(rz)
        : "s0", "s1", "s2", "s3", "s4", "s5", "s6", "s7", "s8", "s9", "s10", "s11", "s12", "s13", "s14",
          "s15", "memory");
}

static uint32_t fpu_work(void)
{
    volatile float seed = 1.0001f;
    float a = seed, b = 0.5f, c = 0.25f, d = 0.125f, e = 1.5f, f = 2.5f, g = 0.75f, h = 1.25f;
    for (int i = 0; i < 20000; i++) {
        a = a * 1.0000001f + b * 0.3f;
        b = b * 0.9999f + c;
        c = c * 0.5f + d * 0.5f;
        d = d + e * 1e-4f;
        e = e * 0.99999f + f * 1e-5f;
        f = f - g * 1e-6f;
        g = g * 1.000001f;
        h = h + a * 1e-7f;
    }

    union {
        float f;
        uint32_t u;
    } x = { .f = a + b + c + d + e + f + g + h };

    return x.u;
}

static void c_fpu_lazy_stacking(void)
{
    uint32_t ref = fpu_work();
    set_exc_handler(15, fpu_clobber_isr);
    fpu_isr_hits = 0;
    R32(STK_CTRL) = 0;
    R32(STK_LOAD) = g_sysclk_hz / 20000u - 1u; /* 20 kHz */
    R32(STK_VAL) = 0;
    R32(STK_CTRL) = 7;
    uint32_t got = fpu_work();
    uint32_t fpscr;
    __asm volatile("vmrs %0, fpscr" : "=r"(fpscr));
    R32(STK_CTRL) = 0;
    set_exc_handler(15, 0);
    tb_start();
    t_val("isr_hits", "%u", fpu_isr_hits);
    t_gold("work_result", ref);
    t_check(got == ref && fpu_isr_hits > 10 && ((fpscr >> 22) & 3u) == 0,
            "ref=0x%08x got=0x%08x hits=%u fpscr=0x%08x", ref, got, fpu_isr_hits, fpscr);
}

void suite_fpu(void)
{
    t_suite("fpu");
    run_case("golden", c_fpu_golden);
    run_case("lazy_stacking", c_fpu_lazy_stacking);
}

/* ================= memory ================= */
static uint32_t sram_buf[2048]; /* 8 KB */

static void c_sram_march(void)
{
    volatile uint32_t *p = sram_buf;
    const unsigned n = sizeof sram_buf / 4;
    int bad = -1;
    for (unsigned i = 0; i < n; i++) {
        p[i] = 0x55555555u;
    }
    for (unsigned i = 0; i < n && bad < 0; i++) {
        if (p[i] != 0x55555555u) {
            bad = (int)i;
        }
        p[i] = 0xAAAAAAAAu;
    }
    for (unsigned i = n; i-- > 0 && bad < 0;) {
        if (p[i] != 0xAAAAAAAAu) {
            bad = (int)i;
        }
        p[i] = (uint32_t)(uintptr_t)&p[i] ^ 0x5A5A0000u;
    }
    for (unsigned i = 0; i < n && bad < 0; i++) {
        if (p[i] != ((uint32_t)(uintptr_t)&p[i] ^ 0x5A5A0000u)) {
            bad = (int)i;
        }
    }
    /* byte and halfword lanes */
    volatile uint8_t *b = (volatile uint8_t *)sram_buf;
    volatile uint16_t *h = (volatile uint16_t *)sram_buf;
    p[0] = 0;
    b[1] = 0x12;
    h[1] = 0x3456;
    b[0] = 0x78;
    int lanes = p[0] == 0x34561278u;
    t_check(bad < 0 && lanes, "bad_index=%d word0=0x%08x", bad, p[0]);
}

static void c_bitband_sram(void)
{
    volatile uint32_t *w = &sram_buf[10];
    *w = 0;
    uint32_t off = (uint32_t)(uintptr_t)w - 0x20000000u;
    volatile uint32_t *alias = (volatile uint32_t *)(uintptr_t)(0x22000000u + off * 32u);
    alias[5] = 1;
    alias[31] = 1;
    alias[0] = 7; /* any non-zero bit 0 sets */
    uint32_t v1 = *w;
    alias[5] = 0;
    uint32_t v2 = *w, rd = alias[31];
    t_check(v1 == 0x80000021u && v2 == 0x80000001u && rd == 1, "v1=0x%08x v2=0x%08x", v1, v2);
}

static void c_bitband_periph(void)
{
    uint32_t reg = GPIOF + GP_DIR;
    volatile uint32_t *alias = (volatile uint32_t *)(uintptr_t)(0x42000000u + (reg - 0x40000000u) * 32u);
    uint32_t before = R32(reg);
    alias[4] = 1;
    uint32_t set = R32(reg), bit = alias[4];
    alias[4] = 0;
    uint32_t clr = R32(reg);
    R32(reg) = before;
    t_check((set & 0x10u) && bit == 1 && !(clr & 0x10u) && (clr & 0x0Eu) == (before & 0x0Eu),
            "dir set=0x%02x clr=0x%02x", set, clr);
}

/* ---- flash ---- */
#define FLASH_LOG     0x0003F800u
#define FLASH_SCRATCH 0x0003FC00u

static uint32_t flash_key(void)
{
    return (SC(SC_BOOTCFG) & 0x10u) ? 0xA4420000u : 0x71D50000u;
}

static int flash_wait(uint32_t reg, uint32_t bits)
{
    for (uint32_t n = 0; n < 8000000u; n++) {
        if ((FL(reg) & bits) == 0) {
            return 1;
        }
    }
    return 0;
}

static int flash_erase(uint32_t addr)
{
    FL(FL_FMA) = addr;
    FL(FL_FMC) = flash_key() | 2u; /* ERASE */
    return flash_wait(FL_FMC, 2u);
}

static int flash_write(uint32_t addr, uint32_t data)
{
    FL(FL_FMA) = addr;
    FL(FL_FMD) = data;
    FL(FL_FMC) = flash_key() | 1u; /* WRITE */
    return flash_wait(FL_FMC, 1u);
}

static void c_flash_ops(void)
{
    int ok = 1;
    uint64_t t0 = tb_ticks();
    ok &= flash_erase(FLASH_SCRATCH);
    uint32_t t_erase = tb_us_since(t0);
    for (uint32_t a = FLASH_SCRATCH; a < FLASH_SCRATCH + 1024u; a += 4) {
        if (R32(a) != 0xFFFFFFFFu) {
            ok = 0;
            break;
        }
    }
    int erased = ok;
    t0 = tb_ticks();
    for (uint32_t i = 0; i < 4; i++) {
        ok &= flash_write(FLASH_SCRATCH + 4u * i, 0xC0DE0000u | i);
    }
    uint32_t t_write = tb_us_since(t0) / 4u;
    for (uint32_t i = 0; i < 4; i++) {
        if (R32(FLASH_SCRATCH + 4u * i) != (0xC0DE0000u | i)) {
            ok = 0;
        }
    }
    int written = ok;
    /* 32-word buffered write (FMC2/FWBn) at scratch + 0x80 */
    FL(FL_FMA) = FLASH_SCRATCH + 0x80u;
    for (uint32_t i = 0; i < 32; i++) {
        FL(FL_FWB(i)) = 0xB0F00000u | i;
    }
    FL(FL_FMC2) = flash_key() | 1u; /* WRBUF */
    ok &= flash_wait(FL_FMC2, 1u);
    for (uint32_t i = 0; i < 32; i++) {
        if (R32(FLASH_SCRATCH + 0x80u + 4u * i) != (0xB0F00000u | i)) {
            ok = 0;
        }
    }
    int buffered = ok;
    /* second program of a word without erase: expected to only clear bits (0xC0DE0000).
   * Not confirmed for this flash, so GOLD only (compare board vs emulator). */
    flash_write(FLASH_SCRATCH, 0xFFFF0000u);
    uint32_t and_rule = R32(FLASH_SCRATCH);
    t_gold("and_rule", and_rule);
    t_val("erase_us", "%u", t_erase);
    t_val("word_write_us", "%u", t_write);
    t_reg("FCRIS", FLASHC + FL_FCRIS);
    flash_erase(FLASH_SCRATCH);
    t_check(ok, "erase=%d write=%d bufwrite=%d and_rule=0x%08x", erased, written, buffered, and_rule);
}

static void do_flash_store(void)
{
    R32(FLASH_SCRATCH + 8u) = 0x12345678u;
}

static void c_flash_direct_store(void)
{
    /* plain store to flash: board behaviour (ignored or bus fault) not confirmed -> GOLD only */
    int faulted = expect_fault(do_flash_store);
    t_gold("faulted", (uint32_t)faulted);
    t_gold("readback", R32(FLASH_SCRATCH + 8u));
    t_pass("faulted=%d readback=0x%08x", faulted, R32(FLASH_SCRATCH + 8u));
}

/* boot log: one word per boot in the last-but-one 1 KB block, survives reset and reload
 * of the program as long as the flash tool does not erase the whole chip */
static void c_flash_persist(void)
{
    uint32_t i = 0;
    int consistent = 1;
    for (; i < 256; i++) {
        uint32_t w = R32(FLASH_LOG + 4u * i);
        if (w == 0xFFFFFFFFu) {
            break;
        }
        if (w != (0xB0070000u | i)) {
            consistent = 0;
        }
    }
    if (i == 256 || !consistent) {
        flash_erase(FLASH_LOG);
        i = 0;
    }
    int ok = flash_write(FLASH_LOG + 4u * i, 0xB0070000u | i) && R32(FLASH_LOG + 4u * i) == (0xB0070000u | i);
    t_val("boot_count", "%u (1 = first run after a full erase)", i + 1u);
    t_check(ok && consistent, "boot_count=%u log_consistent=%d", i + 1u, consistent);
}

/* ---- EEPROM ---- */
static int ee_wait(void)
{
    for (uint32_t n = 0; n < 4000000u; n++) {
        if ((EE(EE_DONE) & 1u) == 0) {
            return 1;
        }
    }
    return 0;
}

static int ee_ready;

static void c_eeprom_init(void)
{
    int clk = periph_on(P_EEPROM, 0);
    delay_us(2);
    int ok = clk && ee_wait();
    uint32_t supp = EE(EE_SUPP);
    t_reg("EESIZE", EEPROM + EE_SIZE);
    t_reg("EEPROMPP", EEPROM + EE_PP);
    uint32_t size = EE(EE_SIZE);
    ee_ready = ok && (supp & 0xCu) == 0;
    t_check(ee_ready && size == 0x00200200u, "eesize=0x%08x eesupp=0x%08x", size, supp);
}

static void c_eeprom_rw(void)
{
    if (!ee_ready) {
        t_skip("eeprom not ready");
        return;
    }
    int ok = 1;
    EE(EE_BLOCK) = 2;
    EE(EE_OFFSET) = 0;
    uint64_t t0 = tb_ticks();
    for (uint32_t i = 0; i < 16; i++) {
        EE(EE_RDWRINC) = 0xEE000000u | (i * 0x01010101u & 0xFFFFFFu);
        ok &= ee_wait();
    }
    uint32_t t_w = tb_us_since(t0) / 16u;
    EE(EE_OFFSET) = 0;
    for (uint32_t i = 0; i < 16; i++) {
        if (EE(EE_RDWRINC) != (0xEE000000u | (i * 0x01010101u & 0xFFFFFFu))) {
            ok = 0;
        }
    }
    uint32_t wrapped = EE(EE_OFFSET); /* after 16 increments: offset wraps to 0 */
    t_gold("offset_after_16", wrapped);
    t_val("word_write_us", "%u", t_w);
    t_check(ok, "offset_after_16=%u", wrapped);
}

static void c_eeprom_persist(void)
{
    if (!ee_ready) {
        t_skip("eeprom not ready");
        return;
    }
    EE(EE_BLOCK) = 1;
    EE(EE_OFFSET) = 0;
    uint32_t magic = EE(EE_RDWR);
    EE(EE_OFFSET) = 1;
    uint32_t count = EE(EE_RDWR);
    if (magic != 0x5EED0001u) {
        count = 0;
        EE(EE_OFFSET) = 0;
        EE(EE_RDWR) = 0x5EED0001u;
        ee_wait();
    }
    count++;
    EE(EE_OFFSET) = 1;
    EE(EE_RDWR) = count;
    int ok = ee_wait();
    ok = ok && EE(EE_RDWR) == count;
    t_val("boot_count", "%u (EEPROM block 1 survives reflashing)", count);
    t_check(ok, "count=%u", count);
}

static void c_rom_table(void)
{
    uint32_t v;
    if (safe_read32(0x01000010u, &v)) {
        /* real board: TivaWare ROM API table; emulator trap mode: its own table */
        t_val("ROM_APITABLE", "0x%08x", v);
        t_pass("readable");
    } else {
        t_fail("ROM not readable");
    }
}

void suite_mem(void)
{
    t_suite("mem");
    run_case("sram_march", c_sram_march);
    run_case("bitband_sram", c_bitband_sram);
    run_case("bitband_periph", c_bitband_periph);
    run_case("flash_erase_program", c_flash_ops);
    run_case("flash_direct_store", c_flash_direct_store);
    run_case("flash_persist", c_flash_persist);
    run_case("eeprom_init", c_eeprom_init);
    run_case("eeprom_rw", c_eeprom_rw);
    run_case("eeprom_persist", c_eeprom_persist);
    run_case("rom_table", c_rom_table);
}
