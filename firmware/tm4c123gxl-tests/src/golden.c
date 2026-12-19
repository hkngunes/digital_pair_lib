/* Deterministic CPU/FPU computations. No peripheral access, so the same code is
 * run under QEMU (mps2-an386, Cortex-M4F) by tools/golden_oracle to obtain the
 * expected values in include/golden_expected.h. Board and emulator must match them. */
#include <stdint.h>
#include "golden.h"

static inline uint32_t rotl(uint32_t x, unsigned k)
{
    return (x << k) | (x >> (32 - k));
}

static uint32_t mix(uint32_t h, uint32_t v)
{
    h ^= v;
    h *= 0x9E3779B1u;
    return rotl(h, 13);
}

/* integer and DSP instructions, inline asm so the compiler cannot fold them */
uint32_t golden_alu(void)
{
    volatile uint32_t seed = 0x12345678u;
    uint32_t x = seed, h = 0x811C9DC5u;
    for (int i = 0; i < 64; i++) {
        uint32_t a = x, b = rotl(x, 7) ^ 0xA5A5A5A5u, r, lo, hi;
        x = x * 1664525u + 1013904223u;
        __asm("clz %0, %1" : "=r"(r) : "r"(a));
        h = mix(h, r);
        __asm("rbit %0, %1" : "=r"(r) : "r"(a));
        h = mix(h, r);
        __asm("rev %0, %1" : "=r"(r) : "r"(a));
        h = mix(h, r);
        __asm("rev16 %0, %1" : "=r"(r) : "r"(a));
        h = mix(h, r);
        __asm("revsh %0, %1" : "=r"(r) : "r"(a));
        h = mix(h, r);
        __asm("usat %0, #10, %1" : "=r"(r) : "r"(a));
        h = mix(h, r);
        __asm("ssat %0, #12, %1" : "=r"(r) : "r"(a));
        h = mix(h, r);
        __asm("ubfx %0, %1, #5, #11" : "=r"(r) : "r"(a));
        h = mix(h, r);
        __asm("sbfx %0, %1, #3, #9" : "=r"(r) : "r"(a));
        h = mix(h, r);
        r = b;
        __asm("bfi %0, %1, #8, #12" : "+r"(r) : "r"(a));
        h = mix(h, r);
        __asm("udiv %0, %1, %2" : "=r"(r) : "r"(a), "r"(b | 1u));
        h = mix(h, r);
        __asm("sdiv %0, %1, %2" : "=r"(r) : "r"(a), "r"((b >> 20) | 1u));
        h = mix(h, r);
        __asm("umull %0, %1, %2, %3" : "=&r"(lo), "=&r"(hi) : "r"(a), "r"(b));
        h = mix(h, lo);
        h = mix(h, hi);
        __asm("smull %0, %1, %2, %3" : "=&r"(lo), "=&r"(hi) : "r"(a), "r"(b));
        h = mix(h, lo);
        h = mix(h, hi);
        lo = a;
        hi = b;
        __asm("umlal %0, %1, %2, %3" : "+r"(lo), "+r"(hi) : "r"(a), "r"(b));
        h = mix(h, lo);
        h = mix(h, hi);
        __asm("mls %0, %1, %2, %3" : "=r"(r) : "r"(a), "r"(b), "r"(x));
        h = mix(h, r);
        __asm("qadd %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
        h = mix(h, r);
        __asm("qsub16 %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
        h = mix(h, r);
        __asm("uadd8 %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
        h = mix(h, r);
        __asm("sel %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
        h = mix(h, r); /* uses GE from uadd8 */
        __asm("smlabb %0, %1, %2, %3" : "=r"(r) : "r"(a), "r"(b), "r"(x));
        h = mix(h, r);
        __asm("smuad %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
        h = mix(h, r);
        __asm("usad8 %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
        h = mix(h, r);
        __asm("pkhbt %0, %1, %2, lsl #8" : "=r"(r) : "r"(a), "r"(b));
        h = mix(h, r);
        __asm("uxtab16 %0, %1, %2, ror #8" : "=r"(r) : "r"(a), "r"(b));
        h = mix(h, r);
        __asm("ror %0, %1, %2" : "=r"(r) : "r"(a), "r"(b & 63u));
        h = mix(h, r);
        __asm("asr %0, %1, %2" : "=r"(r) : "r"(a), "r"(b & 63u));
        h = mix(h, r);
    }
    return h;
}

/* APSR flags after a few flag-setting operations, packed */
uint32_t golden_flags(void)
{
    volatile uint32_t a = 0x7FFFFFFFu, b = 1u, c = 0x80000000u;
    uint32_t f1, f2, f3, r;
    __asm volatile("adds %0, %2, %3\n mrs %1, apsr" : "=&r"(r), "=r"(f1) : "r"(a), "r"(b) : "cc");
    __asm volatile("subs %0, %2, %3\n mrs %1, apsr" : "=&r"(r), "=r"(f2) : "r"(c), "r"(b) : "cc");
    __asm volatile("msr apsr_nzcvq, %2\n qadd %0, %3, %3\n mrs %1, apsr"
                   : "=&r"(r), "=r"(f3)
                   : "r"(0), "r"(c)
                   : "cc");
    return (f1 >> 27) | ((f2 >> 27) << 5) | ((f3 >> 27) << 10);
}

static inline float f_of(uint32_t u)
{
    union {
        uint32_t u;
        float f;
    } x = { .u = u };

    return x.f;
}

static inline uint32_t u_of(float f)
{
    union {
        uint32_t u;
        float f;
    } x = { .f = f };

    return x.u;
}

static uint32_t get_fpscr(void)
{
    uint32_t v;
    __asm volatile("vmrs %0, fpscr" : "=r"(v));
    return v;
}

static void set_fpscr(uint32_t v)
{
    __asm volatile("vmsr fpscr, %0" ::"r"(v) : "memory");
}

/* FPU results as bit patterns. out[] gets GOLDEN_FPU_N words. */
void golden_fpu(uint32_t *out)
{
    volatile float two = 2.0f, one = 1.0f, three = 3.0f, zero = 0.0f, mone = -1.0f;
    volatile float tiny = 1e-38f, small = 1e-5f, big = 3.0e38f, pi = 3.14159265f;
    volatile int32_t iv = -123456789;
    float r;
    int n = 0;
    uint32_t saved = get_fpscr();

    set_fpscr(0);
    __asm volatile("vsqrt.f32 %0, %1" : "=t"(r) : "t"(two));
    out[n++] = u_of(r);
    r = one / three;
    out[n++] = u_of(r);
    {
        float acc = 0.5f;
        __asm volatile("vfma.f32 %0, %1, %2" : "+t"(acc) : "t"(pi), "t"(three));
        out[n++] = u_of(acc);
    }
    {
        float acc = 0.5f;
        __asm volatile("vmla.f32 %0, %1, %2" : "+t"(acc) : "t"(pi), "t"(three));
        out[n++] = u_of(acc);
    }
    r = tiny * small;
    out[n++] = u_of(r); /* denormal result, FZ = 0 */
    r = big * two;
    out[n++] = u_of(r);     /* overflow -> +inf */
    out[n++] = get_fpscr(); /* OFC/UFC/IXC flags */
    set_fpscr(0);
    r = zero / zero;
    out[n++] = u_of(r); /* default NaN */
    r = one / zero;
    out[n++] = u_of(r); /* +inf, DZC */
    __asm volatile("vsqrt.f32 %0, %1" : "=t"(r) : "t"(mone));
    out[n++] = u_of(r);
    out[n++] = get_fpscr(); /* IOC | DZC */
    /* conversions */
    {
        float t = pi * 1000.0f;
        int32_t i;
        __asm volatile("vcvt.s32.f32 %0, %1" : "=t"(r) : "t"(t));
        out[n++] = u_of(r);
        (void)i;
    }
    r = (float)iv;
    out[n++] = u_of(r);
    {
        float t = pi;
        __asm volatile("vcvt.s32.f32 %0, %0, #16" : "+t"(t));
        out[n++] = u_of(t);
    } /* to Q16 fixed */
    /* rounding modes: RN, RP, RM, RZ */
    for (uint32_t mode = 0; mode < 4; mode++) {
        set_fpscr(mode << 22);
        r = one / three;
        out[n++] = u_of(r);
        {
            float t = -2.5f * one;
            __asm volatile("vcvtr.s32.f32 %0, %1" : "=t"(r) : "t"(t));
            out[n++] = u_of(r);
        }
    }
    /* flush-to-zero and default-NaN modes */
    set_fpscr((1u << 24) | (1u << 25));
    r = tiny * small;
    out[n++] = u_of(r);
    {
        volatile float qn = f_of(0x7FC12345u);
        r = qn + one;
        out[n++] = u_of(r);
    }
    out[n++] = get_fpscr();
    set_fpscr(0);
    {
        volatile float qn = f_of(0x7FC12345u);
        r = qn + one;
        out[n++] = u_of(r);
    } /* NaN payload kept */
    /* polynomial series (sin approximation), accumulates rounding */
    {
        float acc = 0.0f, x = 0.1f * one;
        for (int k = 0; k < 40; k++) {
            float x2 = x * x;
            float s = x * (1.0f - x2 * (1.0f / 6.0f - x2 * (1.0f / 120.0f - x2 / 5040.0f)));
            acc = acc * 0.75f + s;
            x = x + 0.0732f;
        }
        out[n++] = u_of(acc);
    }
    {
        uint32_t cnt = (uint32_t)n + 1u;
        out[n++] = cnt;
    }
    set_fpscr(saved);
}
