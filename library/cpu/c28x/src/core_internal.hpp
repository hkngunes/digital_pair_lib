// SPDX-License-Identifier: Apache-2.0
// Internal helpers shared by decode.cpp, core.cpp, exec.cpp and fpu.cpp.
#pragma once

#include <cstdint>
#include <string>

#include "dt/cpu/c28x/core.hpp"

namespace dt::cpu::c28x {

size_t opcode_count();
const char* opcode_key(uint16_t op);
int opcode_flags(uint16_t op);        // 0, 'R' (repeatable) or 'P' (repeatable, program address increments)
bool opcode_is_fpu(uint16_t op);
uint16_t opcode_index(const char* key);
std::string loc_text(uint8_t L, bool loc32);
std::string fpu_format_field(const std::string& key, const Decoded& d);

// Opcode ids as an enum, generated from the same tables (order = table order).
enum Op : uint16_t {
#define X(key, w1, w2, syn, fl) OP_##key,
#include "opcodes.def"
#include "fpu_opcodes.def"
#undef X
  OP_COUNT
};

// FPU32 helpers (fpu.cpp)
namespace fpu {
struct Res { uint32_t v = 0; bool lvf = false, luf = false; };
enum class Op2 { Mpy, Add, Sub, Div };
enum class Op1 { Inv, InvSqrt, Sqrt, Mpy2Pi, Div2Pi, SinPu, CosPu, AtanPu };
float f(uint32_t u);
uint32_t u(float x);
uint32_t ftz(uint32_t a);
Res arith(Op2 op, uint32_t a, uint32_t b, bool nearest);
Res unary(Op1 op, uint32_t a, bool nearest);
uint32_t to_float(int64_t v, bool nearest);
int64_t to_int(uint32_t a, bool round_even, int64_t lo, int64_t hi);
uint32_t frac(uint32_t a);
void compare(uint32_t a, uint32_t b, bool& zf, bool& nf);
uint32_t minmax_out(uint32_t v);
constexpr uint32_t LVF = 0x01, LUF = 0x02, NF = 0x04, ZF = 0x08, NI = 0x10, ZI = 0x20, TF = 0x40,
                   RND32 = 0x200, SHDWS = 0x80000000u;
}  // namespace fpu

inline int32_t sx16(uint32_t v) { return int32_t(int16_t(uint16_t(v))); }
inline int32_t sx8(uint32_t v) { return int32_t(int8_t(uint8_t(v))); }

}  // namespace dt::cpu::c28x
