/* EK-TM4C123GXL board helpers: clock, time base, LEDs, reset snapshot. */
#ifndef BOARD_H
#define BOARD_H
#include <stdint.h>

extern uint32_t g_sysclk_hz;      /* 80 MHz once the PLL is locked, else 16 MHz (PIOSC) */
extern int g_pll_locked;

int  clock_init_80mhz(void);      /* returns 1 if the PLL locked */

/* Time base: SysTick free running (24 bit) extended in software.
 * tb_ticks() must be called at least every ~200 ms (wait loops do). */
void     tb_start(void);
uint64_t tb_ticks(void);
uint32_t tb_us_since(uint64_t t0);
void     delay_us(uint32_t us);
void     delay_ms(uint32_t ms);
#define WAIT_UNTIL(cond, ms) ({ uint64_t _t0 = tb_ticks(); int _ok = 1;              \
    while (!(cond)) { if (tb_us_since(_t0) > (uint32_t)(ms) * 1000u) { _ok = 0; break; } } \
    _ok; })

/* enable a peripheral clock (RCGC index, bit) and wait until ready (PR) */
int periph_on(unsigned idx, unsigned bit);

/* LEDs on PF1 (red) PF2 (blue) PF3 (green) */
#define LED_R 0x02u
#define LED_B 0x04u
#define LED_G 0x08u
void leds_init(void);
void leds_set(uint32_t mask);

/* Registers captured right after reset, before the firmware changed anything. */
typedef struct {
  uint32_t rcc, rcc2, resc, dslpclkcfg, gpiohbctl, moscctl, misc_ris;
  uint32_t gpio[6][12];  /* per port: DIR AFSEL DEN PUR PDR ODR DR2R PCTL LOCK CR AMSEL SLR */
  uint32_t valid;
} reset_snapshot_t;
extern reset_snapshot_t g_snap;
void take_reset_snapshot(void);

/* survives a warm reset (not zeroed by startup) */
typedef struct { uint32_t magic, phase, aux; } noinit_t;
extern noinit_t g_noinit;

#endif
