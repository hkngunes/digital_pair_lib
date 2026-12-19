#ifndef GOLDEN_H
#define GOLDEN_H
#include <stdint.h>
#define GOLDEN_FPU_N 28
uint32_t golden_alu(void);
uint32_t golden_flags(void);
void golden_fpu(uint32_t *out);
#endif
