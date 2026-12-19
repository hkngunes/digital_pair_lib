/* Result reporting over UART0 and the per-test fault guard. */
#ifndef REPORT_H
#define REPORT_H
#include <stdint.h>

void uart0_init(uint32_t sysclk_hz, uint32_t baud);
void uart0_flush(void);
void out_char(char c);
void out_printf(const char *fmt, ...);   /* %s %c %d %u %x %08x %%, nothing else */

/* ---- test framework ----
 * Line formats (one per line, "\r\n" terminated):
 *   TEST <suite>.<case> PASS|FAIL|SKIP [detail]
 *   GOLD <suite>.<key> 0x<hex>            deterministic: must match board vs emulator
 *   REG  <suite>.<name> 0x<addr> 0x<val>  register dump: must match board vs emulator
 *   VAL  <suite>.<key> <text>             measured, may differ run to run
 *   INFO <text>                           human notes
 */
typedef void (*case_fn)(void);
void t_suite(const char *suite);
void run_case(const char *name, case_fn fn);
void t_pass(const char *fmt, ...);
void t_fail(const char *fmt, ...);
void t_skip(const char *fmt, ...);
void t_check(int ok, const char *fmt, ...);   /* PASS if ok, else FAIL; same detail */
void t_gold(const char *key, uint32_t v);
void t_reg(const char *name, uint32_t addr);   /* reads addr under the fault guard */
void t_reg_val(const char *name, uint32_t addr, uint32_t v);
void t_val(const char *key, const char *fmt, ...);
void t_summary(void);
int  t_fail_count(void);
uint32_t crc32_update(uint32_t crc, const void *data, uint32_t len);

/* Guarded register read: returns 1 and sets *v if the access did not fault. */
int safe_read32(uint32_t addr, uint32_t *v);
/* Runs fn under a nested guard; returns 1 if it faulted (g_fault_* hold the details). */
int expect_fault(void (*fn)(void));

/* fault guard internals (startup.c) */
typedef struct { uint32_t r[26]; } dt_jmp_buf;
int  dt_setjmp(dt_jmp_buf *b) __attribute__((returns_twice));
void dt_longjmp(dt_jmp_buf *b, int v) __attribute__((noreturn));
extern volatile int g_guard_armed;
extern dt_jmp_buf g_guard_jb;
extern volatile uint32_t g_fault_cfsr, g_fault_hfsr, g_fault_bfar, g_fault_pc, g_fault_count;
extern volatile uint32_t g_unexpected_irq, g_unexpected_count;

#endif
