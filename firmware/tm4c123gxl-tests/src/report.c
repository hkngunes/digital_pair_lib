/* UART0 output, tiny printf and the test framework. */
#include <stdarg.h>
#include "tm4c123_regs.h"
#include "report.h"
#include "board.h"

/* ---------------- UART0 (ICDI virtual COM port: PA0 RX, PA1 TX) ---------------- */
__attribute__((weak)) void uart0_init(uint32_t sysclk_hz, uint32_t baud)
{
    SC(SC_RCGC(P_UART)) |= 1u;
    SC(SC_RCGC(P_GPIO)) |= 1u;
    while ((SC(SC_PR(P_UART)) & 1u) == 0) {}
    while ((SC(SC_PR(P_GPIO)) & 1u) == 0) {}
    UA(UART0, UA_CTL) = 0;
    uint32_t brd64 = (uint32_t)(((uint64_t)sysclk_hz * 4u + baud / 2u) / baud); /* clk/(16*baud)*64 */
    UA(UART0, UA_IBRD) = brd64 >> 6;
    UA(UART0, UA_FBRD) = brd64 & 63u;
    UA(UART0, UA_LCRH) = 0x70; /* 8 data bits, FIFO on, 1 stop, no parity */
    UA(UART0, UA_CC) = 0;      /* system clock */
    UA(UART0, UA_CTL) = 0x301; /* RXE | TXE | UARTEN */
    GP(GPIOA, GP_AMSEL) &= ~3u;
    GP(GPIOA, GP_PCTL) = (GP(GPIOA, GP_PCTL) & ~0xFFu) | 0x11u;
    GP(GPIOA, GP_AFSEL) |= 3u;
    GP(GPIOA, GP_DEN) |= 3u;
}

__attribute__((weak)) void out_char(char c)
{
    while (UA(UART0, UA_FR) & UA_FR_TXFF) {}
    UA(UART0, UA_DR) = (uint8_t)c;
}

__attribute__((weak)) void uart0_flush(void)
{
    while (UA(UART0, UA_FR) & UA_FR_BUSY) {}
}

/* ---------------- formatter ---------------- */
typedef struct {
    char *buf;
    unsigned len, cap;
} sink_t;

static void put(sink_t *s, char c)
{
    if (s->len + 1 < s->cap) {
        s->buf[s->len++] = c;
    }
}

static void put_num(sink_t *s, uint32_t v, unsigned base, int width, char pad, int neg)
{
    char tmp[12];
    int n = 0;
    do {
        unsigned d = v % base;
        tmp[n++] = (char)(d < 10 ? '0' + d : 'A' + d - 10);
        v /= base;
    } while (v);
    if (neg) {
        tmp[n++] = '-';
    }
    while (n < width) {
        put(s, pad);
        width--;
    }
    while (n) {
        put(s, tmp[--n]);
    }
}

static void vfmt(sink_t *s, const char *f, va_list ap)
{
    for (; *f; f++) {
        if (*f != '%') {
            put(s, *f);
            continue;
        }
        f++;
        char pad = ' ';
        int width = 0;
        if (*f == '0') {
            pad = '0';
            f++;
        }
        while (*f >= '0' && *f <= '9') {
            width = width * 10 + (*f++ - '0');
        }
        switch (*f) {
            case 's': {
                const char *p = va_arg(ap, const char *);
                while (p && *p) {
                    put(s, *p++);
                }
                break;
            }
            case 'c':
                put(s, (char)va_arg(ap, int));
                break;
            case 'd': {
                int v = va_arg(ap, int);
                put_num(s, v < 0 ? (uint32_t)(-(int64_t)v) : (uint32_t)v, 10, width, pad, v < 0);
                break;
            }
            case 'u':
                put_num(s, va_arg(ap, uint32_t), 10, width, pad, 0);
                break;
            case 'x':
                put_num(s, va_arg(ap, uint32_t), 16, width, pad, 0);
                break;
            case '%':
                put(s, '%');
                break;
            default:
                put(s, '?');
                break;
        }
    }
    s->buf[s->len] = 0;
}

static void emit(const char *p)
{
    while (*p) {
        out_char(*p++);
    }
}

void out_printf(const char *fmt, ...)
{
    char b[200];
    sink_t s = { b, 0, sizeof b };
    va_list ap;
    va_start(ap, fmt);
    vfmt(&s, fmt, ap);
    va_end(ap);
    emit(b);
}

/* ---------------- CRC-32 (IEEE, reflected) ---------------- */
uint32_t crc32_update(uint32_t crc, const void *data, uint32_t len)
{
    const uint8_t *p = data;
    crc = ~crc;
    while (len--) {
        crc ^= *p++;
        for (int k = 0; k < 8; k++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

/* ---------------- test framework ---------------- */
static const char *g_suite = "?";
static const char *g_case = "?";
static int g_case_reported;
static unsigned n_pass, n_fail, n_skip, n_gold;
static uint32_t g_goldcrc;

void t_suite(const char *suite)
{
    g_suite = suite;
    out_printf("SUITE %s\r\n", suite);
}

static void result(const char *res, const char *fmt, va_list ap)
{
    char d[160];
    sink_t s = { d, 0, sizeof d };
    vfmt(&s, fmt, ap);
    if (d[0]) {
        out_printf("TEST %s.%s %s %s\r\n", g_suite, g_case, res, d);
    } else {
        out_printf("TEST %s.%s %s\r\n", g_suite, g_case, res);
    }
    g_case_reported = 1;
    if (res[0] == 'P') {
        n_pass++;
    } else if (res[0] == 'F') {
        n_fail++;
    } else {
        n_skip++;
    }
}

void t_pass(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    result("PASS", fmt, ap);
    va_end(ap);
}

void t_fail(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    result("FAIL", fmt, ap);
    va_end(ap);
}

void t_skip(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    result("SKIP", fmt, ap);
    va_end(ap);
}

void t_check(int ok, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    result(ok ? "PASS" : "FAIL", fmt, ap);
    va_end(ap);
}

static void gold_line(const char *line)
{
    g_goldcrc = crc32_update(g_goldcrc, line, (uint32_t)__builtin_strlen(line));
    n_gold++;
    emit(line);
    emit("\r\n");
}

void t_gold(const char *key, uint32_t v)
{
    char b[96];
    sink_t s = { b, 0, sizeof b };
    /* "GOLD suite.key 0xXXXXXXXX" */
    const char *parts[] = { "GOLD ", g_suite, ".", key, " 0x" };
    for (unsigned i = 0; i < 5; i++) {
        for (const char *p = parts[i]; *p; p++) {
            put(&s, *p);
        }
    }
    put_num(&s, v, 16, 8, '0', 0);
    b[s.len] = 0;
    gold_line(b);
}

void t_reg_val(const char *name, uint32_t addr, uint32_t v)
{
    char b[110];
    sink_t s = { b, 0, sizeof b };
    const char *parts[] = { "REG ", g_suite, ".", name, " 0x" };
    for (unsigned i = 0; i < 5; i++) {
        for (const char *p = parts[i]; *p; p++) {
            put(&s, *p);
        }
    }
    put_num(&s, addr, 16, 8, '0', 0);
    put(&s, ' ');
    put(&s, '0');
    put(&s, 'x');
    put_num(&s, v, 16, 8, '0', 0);
    b[s.len] = 0;
    gold_line(b);
}

void t_reg(const char *name, uint32_t addr)
{
    uint32_t v;
    if (safe_read32(addr, &v)) {
        t_reg_val(name, addr, v);
    } else {
        out_printf("REG %s.%s 0x%08x FAULT\r\n", g_suite, name, addr);
    }
}

void t_val(const char *key, const char *fmt, ...)
{
    char d[120];
    sink_t s = { d, 0, sizeof d };
    va_list ap;
    va_start(ap, fmt);
    vfmt(&s, fmt, ap);
    va_end(ap);
    out_printf("VAL %s.%s %s\r\n", g_suite, key, d);
}

int safe_read32(uint32_t addr, uint32_t *v)
{
    dt_jmp_buf saved = g_guard_jb;
    int saved_armed = g_guard_armed;
    volatile int ok = 0;
    if (dt_setjmp(&g_guard_jb) == 0) {
        g_guard_armed = 1;
        *v = R32(addr);
        __asm volatile("dsb" ::: "memory");
        ok = 1;
    }
    g_guard_jb = saved;
    g_guard_armed = saved_armed;
    return ok;
}

int expect_fault(void (*fn)(void))
{
    dt_jmp_buf saved = g_guard_jb;
    int saved_armed = g_guard_armed;
    volatile int faulted = 0;
    uint32_t before = g_fault_count;
    if (dt_setjmp(&g_guard_jb) == 0) {
        g_guard_armed = 1;
        fn();
        __asm volatile("dsb" ::: "memory");
    } else {
        faulted = g_fault_count != before;
    }
    g_guard_jb = saved;
    g_guard_armed = saved_armed;
    return faulted;
}

void run_case(const char *name, case_fn fn)
{
    dt_jmp_buf saved = g_guard_jb;
    int saved_armed = g_guard_armed;
    g_case = name;
    g_case_reported = 0;
    if (dt_setjmp(&g_guard_jb) == 0) {
        g_guard_armed = 1;
        fn();
    } else {
        __asm volatile("cpsie i" ::: "memory");
        t_fail("fault cfsr=0x%08x hfsr=0x%08x bfar=0x%08x pc=0x%08x", g_fault_cfsr, g_fault_hfsr,
               g_fault_bfar, g_fault_pc);
    }
    g_guard_jb = saved;
    g_guard_armed = saved_armed;
    if (!g_case_reported) {
        t_fail("no-result");
    }
    tb_ticks(); /* keep the time base fresh */
}

int t_fail_count(void)
{
    return (int)n_fail;
}

void t_summary(void)
{
    out_printf("SUMMARY pass=%u fail=%u skip=%u gold=%u unexpected_irq=%u\r\n", n_pass, n_fail, n_skip,
               n_gold, g_unexpected_count);
    out_printf("GOLDCRC 0x%08x\r\n", g_goldcrc);
}
