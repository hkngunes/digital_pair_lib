/* Ordinary C with newlib (printf with floats, math, malloc, qsort) via semihosting. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

extern uint32_t _estack, _etext, _sdata, _edata, _sbss, _ebss;
extern void initialise_monitor_handles(void);
extern void __libc_init_array(void);
int main(void);
void reset_handler(void) {
  uint32_t* src = &_etext; for (uint32_t* d = &_sdata; d < &_edata;) *d++ = *src++;
  for (uint32_t* d = &_sbss; d < &_ebss;) *d++ = 0;
  *(volatile uint32_t*)0xE000ED88 |= 0xF << 20;
  __asm__ volatile("dsb\n isb");
  initialise_monitor_handles();
  __libc_init_array();
  exit(main());
}
void Fault(void) { for (;;) {} }
__attribute__((section(".vectors"), used)) void (*const vectors[16])(void) = {
  (void (*)(void))&_estack, reset_handler, Fault, Fault, Fault, Fault, Fault, 0, 0, 0, 0, Fault, Fault, 0, Fault, Fault};

static int cmp(const void* a, const void* b) { float x = *(const float*)a, y = *(const float*)b; return (x > y) - (x < y); }

int main(void) {
  float v[64];
  uint32_t s = 12345;
  for (int i = 0; i < 64; ++i) { s = s * 1103515245u + 12345u; v[i] = (float)(s >> 8) / 65536.0f - 128.0f; }
  qsort(v, 64, sizeof v[0], cmp);
  printf("min=%.6f max=%.6f\n", v[0], v[63]);
  double acc = 0;
  for (int i = 1; i <= 200; ++i) acc += sin(i * 0.1) * cos(i * 0.05) / sqrt((double)i) + log(i) * exp(-i / 50.0);
  printf("acc=%.12f\n", acc);
  float f = 0; for (int i = 1; i < 1000; ++i) f += sinf((float)i) / (float)i;
  printf("f=%.7f powf=%.7f atan2=%.9f\n", f, powf(1.0001f, 3000.0f), atan2(-1.5, 0.3));
  char* p = malloc(1000); memset(p, 'a', 999); p[999] = 0; printf("len=%u\n", (unsigned)strlen(p)); free(p);
  long long ll = 1; for (int i = 0; i < 40; ++i) ll = ll * 3 + i; printf("ll=%lld div=%lld\n", ll, ll / 7777);
  return 0;
}
