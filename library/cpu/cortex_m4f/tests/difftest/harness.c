/* Differential test harness (runs on QEMU mps2-an386 and on m4f_run).
   The generated block.S defines: test_block (saves state into 'out'),
   init values come from 'init' (filled by the generator as initialized data). */
#include <stdint.h>

struct state { uint32_t r[13]; uint32_t apsr; uint32_t s[32]; uint32_t fpscr; uint32_t mem[64]; };
extern struct state init;
struct state out;
uint32_t scratch[64] __attribute__((aligned(8)));
extern void test_block(void);
extern uint32_t _etext, _sdata, _edata, _sbss, _ebss, _estack;

static int semi(int op, void* arg) {
  register int r0 __asm__("r0") = op;
  register void* r1 __asm__("r1") = arg;
  __asm__ volatile("bkpt 0xAB" : "+r"(r0) : "r"(r1) : "memory");
  return r0;
}
static void puts0(const char* s) { semi(4, (void*)s); }
static void hex32(uint32_t v, char* p) { for (int i = 7; i >= 0; --i) { int d = v & 15; p[i] = d < 10 ? '0' + d : 'a' + d - 10; v >>= 4; } }

void main_c(void) {
  uint32_t* src = &_etext; for (uint32_t* d = &_sdata; d < &_edata;) *d++ = *src++;
  for (uint32_t* d = &_sbss; d < &_ebss;) *d++ = 0;
  for (int i = 0; i < 64; ++i) scratch[i] = init.mem[i];
  *(volatile uint32_t*)0xE000ED88 |= 0xF << 20;   /* CPACR: enable CP10/CP11 */
  __asm__ volatile("dsb; isb");
  test_block();
  for (int i = 0; i < 64; ++i) out.mem[i] = scratch[i];
  char line[16];
  const uint32_t* w = (const uint32_t*)&out;
  for (unsigned i = 0; i < sizeof(out) / 4; ++i) { hex32(w[i], line); line[8] = '\n'; line[9] = 0; puts0(line); }
  semi(0x18, (void*)0x20026);
  for (;;) {}
}

__attribute__((naked)) void reset_handler(void) { __asm__ volatile("ldr sp, =_estack\n bl main_c\n b ."); }
void fault_handler(void) { puts0("FAULT\n"); semi(0x18, (void*)0x20023); for (;;) {} }
__attribute__((section(".vectors"), used)) void* const vectors[16] = {
  (void*)&_estack, (void*)reset_handler, (void*)fault_handler, (void*)fault_handler, (void*)fault_handler,
  (void*)fault_handler, (void*)fault_handler, 0, 0, 0, 0, (void*)fault_handler, 0, 0, (void*)fault_handler, (void*)fault_handler};
