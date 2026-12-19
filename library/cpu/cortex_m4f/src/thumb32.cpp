// SPDX-License-Identifier: Apache-2.0
// 32-bit Thumb-2 instructions [ARM A5.3], including the DSP extension.
#include "dt/cpu/cortex_m4f/core.hpp"
#include "core_internal.hpp"

namespace dt::cpu::cortex_m4f {
using namespace detail;

void Core::exec32(uint16_t hw1, uint16_t hw2) {
  const unsigned op1 = bits(hw1, 12, 11), op2 = bits(hw1, 10, 4);
  if (op1 == 2 && bit(hw2, 15)) { exec32_branch_misc(hw1, hw2); return; }   // own condition handling
  if (!condition_passed(current_cond())) return;
  if (op1 == 1) {
    if ((op2 & 0x64) == 0x00) exec32_ldst_multiple(hw1, hw2);
    else if ((op2 & 0x64) == 0x04) exec32_ldst_dual_excl(hw1, hw2);
    else if ((op2 & 0x60) == 0x20) exec32_dp_shiftreg(hw1, hw2);
    else exec32_coproc(hw1, hw2);
    return;
  }
  if (op1 == 2) {
    if (!(op2 & 0x20)) exec32_dp_modimm(hw1, hw2);
    else exec32_dp_plainimm(hw1, hw2);
    return;
  }
  // op1 == 3
  if ((op2 & 0x71) == 0x00 || (op2 & 0x67) == 0x01 || (op2 & 0x67) == 0x03 || (op2 & 0x67) == 0x05) {
    exec32_ldst_single(hw1, hw2);
  } else if ((op2 & 0x70) == 0x20) {
    exec32_dp_reg(hw1, hw2);
  } else if ((op2 & 0x78) == 0x30) {
    exec32_mul(hw1, hw2);
  } else if ((op2 & 0x78) == 0x38) {
    exec32_long_mul(hw1, hw2);
  } else if (op2 & 0x40) {
    exec32_coproc(hw1, hw2);
  } else {
    undefined();
  }
}

// ---- data processing common to modified-immediate and shifted-register forms ----
namespace {
enum DpOp { AND = 0, BIC = 1, ORR = 2, ORN = 3, EOR = 4, PKH = 6, ADD = 8, ADC = 10, SBC = 11, SUB = 13, RSB = 14 };
}

// Shared body; returns false when the encoding is undefined.
static inline bool dp_common_undefined(unsigned op) {
  return !(op == AND || op == BIC || op == ORR || op == ORN || op == EOR || op == ADD || op == ADC || op == SBC ||
           op == SUB || op == RSB);
}

void Core::exec32_dp_modimm(uint16_t hw1, uint16_t hw2) {
  const unsigned op = bits(hw1, 8, 5), rn = hw1 & 0xF, rd = bits(hw2, 11, 8);
  const bool s = bit(hw1, 4);
  const uint32_t imm12 = (bit(hw1, 10) << 11) | (bits(hw2, 14, 12) << 8) | (hw2 & 0xFF);
  if (dp_common_undefined(op)) undefined();
  uint32_t imm; bool carry;
  if (!thumb_expand_imm_c(imm12, apsr_c_, imm, carry)) undefined();
  const uint32_t a = (rn == 15 && (op == ORR || op == ORN)) ? 0 : reg(rn);
  uint32_t res = 0;
  bool write = true;
  switch (op) {
    case AND: res = a & imm; if (rd == 15) { if (!s) undefined(); write = false; } if (s) set_nzc(res, carry); break;  // TST
    case BIC: res = a & ~imm; if (s) set_nzc(res, carry); break;
    case ORR: res = a | imm; if (s) set_nzc(res, carry); break;                  // MOV when rn==15
    case ORN: res = a | ~imm; if (rn == 15) res = ~imm; if (s) set_nzc(res, carry); break;  // MVN when rn==15
    case EOR: res = a ^ imm; if (rd == 15) { if (!s) undefined(); write = false; } if (s) set_nzc(res, carry); break;  // TEQ
    case ADD: { auto r = add_with_carry(a, imm, false); res = r.r; if (rd == 15) { if (!s) undefined(); write = false; } if (s) set_nzcv(res, r.c, r.v); break; }  // CMN
    case ADC: { auto r = add_with_carry(a, imm, apsr_c_); res = r.r; if (s) set_nzcv(res, r.c, r.v); break; }
    case SBC: { auto r = add_with_carry(a, ~imm, apsr_c_); res = r.r; if (s) set_nzcv(res, r.c, r.v); break; }
    case SUB: { auto r = add_with_carry(a, ~imm, true); res = r.r; if (rd == 15) { if (!s) undefined(); write = false; } if (s) set_nzcv(res, r.c, r.v); break; }  // CMP
    case RSB: { auto r = add_with_carry(~a, imm, true); res = r.r; if (s) set_nzcv(res, r.c, r.v); break; }
  }
  if (write) { if (rd == 15) undefined(); set_reg(rd, res); }
}

void Core::exec32_dp_shiftreg(uint16_t hw1, uint16_t hw2) {
  const unsigned op = bits(hw1, 8, 5), rn = hw1 & 0xF, rd = bits(hw2, 11, 8), rm = hw2 & 0xF;
  const bool s = bit(hw1, 4);
  const unsigned type = bits(hw2, 5, 4), imm5 = (bits(hw2, 14, 12) << 2) | bits(hw2, 7, 6);
  unsigned st, sn;
  decode_imm_shift(type, imm5, st, sn);
  if (op == PKH) {                                      // PKHBT / PKHTB [ARM A7.7.93]
    if (s || bit(hw2, 4)) undefined();
    const bool tb = bit(hw2, 5);
    const uint32_t op2 = shift_c(reg(rm), st, sn, apsr_c_).r;
    const uint32_t res = tb ? ((reg(rn) & 0xFFFF0000u) | (op2 & 0xFFFF)) : ((op2 & 0xFFFF0000u) | (reg(rn) & 0xFFFF));
    set_reg(rd, res);
    return;
  }
  if (dp_common_undefined(op)) undefined();
  const auto sh = shift_c(reg(rm), st, sn, apsr_c_);
  const uint32_t b = sh.r;
  const bool carry = sh.c;
  const uint32_t a = (rn == 15 && (op == ORR || op == ORN)) ? 0 : reg(rn);
  uint32_t res = 0;
  bool write = true;
  switch (op) {
    case AND: res = a & b; if (rd == 15) { if (!s) undefined(); write = false; } if (s) set_nzc(res, carry); break;
    case BIC: res = a & ~b; if (s) set_nzc(res, carry); break;
    case ORR: res = a | b; if (s) set_nzc(res, carry); break;
    case ORN: res = (rn == 15) ? ~b : (a | ~b); if (s) set_nzc(res, carry); break;
    case EOR: res = a ^ b; if (rd == 15) { if (!s) undefined(); write = false; } if (s) set_nzc(res, carry); break;
    case ADD: { auto r = add_with_carry(a, b, false); res = r.r; if (rd == 15) { if (!s) undefined(); write = false; } if (s) set_nzcv(res, r.c, r.v); break; }
    case ADC: { auto r = add_with_carry(a, b, apsr_c_); res = r.r; if (s) set_nzcv(res, r.c, r.v); break; }
    case SBC: { auto r = add_with_carry(a, ~b, apsr_c_); res = r.r; if (s) set_nzcv(res, r.c, r.v); break; }
    case SUB: { auto r = add_with_carry(a, ~b, true); res = r.r; if (rd == 15) { if (!s) undefined(); write = false; } if (s) set_nzcv(res, r.c, r.v); break; }
    case RSB: { auto r = add_with_carry(~a, b, true); res = r.r; if (s) set_nzcv(res, r.c, r.v); break; }
  }
  if (write) { if (rd == 15) undefined(); set_reg(rd, res); }
}

void Core::exec32_dp_plainimm(uint16_t hw1, uint16_t hw2) {
  const unsigned op = bits(hw1, 8, 4), rn = hw1 & 0xF, rd = bits(hw2, 11, 8);
  const uint32_t imm12 = (bit(hw1, 10) << 11) | (bits(hw2, 14, 12) << 8) | (hw2 & 0xFF);
  const unsigned imm5 = (bits(hw2, 14, 12) << 2) | bits(hw2, 7, 6);
  switch (op) {
    case 0x00: set_reg(rd, rn == 15 ? (reg(15) & ~3u) + imm12 : reg(rn) + imm12); return;   // ADDW / ADR
    case 0x0A: set_reg(rd, rn == 15 ? (reg(15) & ~3u) - imm12 : reg(rn) - imm12); return;   // SUBW / ADR
    case 0x04: set_reg(rd, (rn << 12) | imm12); return;                                     // MOVW
    case 0x0C: set_reg(rd, (R_[rd] & 0xFFFF) | (((rn << 12) | imm12) << 16)); return;       // MOVT
    case 0x10: case 0x12: {                                                                 // SSAT / SSAT16
      if (op == 0x12 && imm5 == 0) {                    // SSAT16
        const unsigned n = (hw2 & 0xF) + 1;
        bool s1, s2;
        const int64_t lo = ssat_q(sext(reg(rn), 16), n, s1);
        const int64_t hi = ssat_q(sext(reg(rn) >> 16, 16), n, s2);
        set_reg(rd, (static_cast<uint32_t>(hi) << 16) | (static_cast<uint32_t>(lo) & 0xFFFF));
        if (s1 || s2) apsr_q_ = true;
        return;
      }
      const unsigned n = (hw2 & 0x1F) + 1;
      const auto sh = shift_c(reg(rn), bit(hw1, 5) ? ASR : LSL, imm5 ? imm5 : (bit(hw1, 5) ? 32 : 0), apsr_c_);
      bool sat;
      const int64_t r = ssat_q(static_cast<int32_t>(sh.r), n, sat);
      set_reg(rd, static_cast<uint32_t>(r));
      if (sat) apsr_q_ = true;
      return;
    }
    case 0x18: case 0x1A: {                                                                 // USAT / USAT16
      if (op == 0x1A && imm5 == 0) {
        const unsigned n = hw2 & 0xF;
        bool s1, s2;
        const int64_t lo = usat_q(sext(reg(rn), 16), n, s1);
        const int64_t hi = usat_q(sext(reg(rn) >> 16, 16), n, s2);
        set_reg(rd, (static_cast<uint32_t>(hi) << 16) | (static_cast<uint32_t>(lo) & 0xFFFF));
        if (s1 || s2) apsr_q_ = true;
        return;
      }
      const unsigned n = hw2 & 0x1F;
      const auto sh = shift_c(reg(rn), bit(hw1, 5) ? ASR : LSL, imm5 ? imm5 : (bit(hw1, 5) ? 32 : 0), apsr_c_);
      bool sat;
      const int64_t r = usat_q(static_cast<int32_t>(sh.r), n, sat);
      set_reg(rd, static_cast<uint32_t>(r));
      if (sat) apsr_q_ = true;
      return;
    }
    case 0x14: case 0x1C: {                                                                 // SBFX / UBFX
      const unsigned lsb = imm5, width = (hw2 & 0x1F) + 1;
      if (lsb + width > 32) undefined();
      uint32_t v = reg(rn) >> lsb;
      if (width < 32) v &= (1u << width) - 1;
      if (op == 0x14) v = static_cast<uint32_t>(sext(v, width));
      set_reg(rd, v);
      return;
    }
    case 0x16: {                                                                            // BFI / BFC
      const unsigned lsb = imm5, msb = hw2 & 0x1F;
      if (msb < lsb) undefined();
      const unsigned width = msb - lsb + 1;
      const uint32_t mask = (width == 32 ? 0xFFFFFFFFu : ((1u << width) - 1)) << lsb;
      const uint32_t src = rn == 15 ? 0 : (reg(rn) << lsb);
      set_reg(rd, (R_[rd] & ~mask) | (src & mask));
      return;
    }
    default: undefined();
  }
}

void Core::exec32_branch_misc(uint16_t hw1, uint16_t hw2) {
  const unsigned op1 = bits(hw2, 14, 12), op = bits(hw1, 10, 4);
  const uint32_t S = bit(hw1, 10), J1 = bit(hw2, 13), J2 = bit(hw2, 11);
  if ((op1 & 5) == 0) {
    if ((op & 0x38) != 0x38) {                          // B<cond> T3
      if (in_it_block()) undefined();
      const unsigned cond = bits(hw1, 9, 6);
      const uint32_t imm = (S << 20) | (J2 << 19) | (J1 << 18) | (bits(hw1, 5, 0) << 12) | (bits(hw2, 10, 0) << 1);
      if (condition_passed(cond)) { branch_to(reg(15) + sext(imm, 21)); icycles_ += 2; }
      return;
    }
    if (!condition_passed(current_cond())) return;
    if ((op & 0x7E) == 0x38) {                          // MSR [ARM B5.2.3]
      const unsigned mask = bits(hw2, 11, 10);
      const unsigned sysm = hw2 & 0xFF;
      write_special(sysm, mask, reg(hw1 & 0xF));
      return;
    }
    if (op == 0x3A) {                                   // hints
      switch (hw2 & 0xFF) {
        case 2: sleep_req_ = true; sleep_is_wfe_ = true; return;
        case 3: sleep_req_ = true; sleep_is_wfe_ = false; return;
        case 4: event_reg_ = true; return;
        default: return;                                // NOP, YIELD, DBG
      }
    }
    if (op == 0x3B) {                                   // misc control
      switch (bits(hw2, 7, 4)) {
        case 2: excl_monitor_ = false; return;          // CLREX
        case 4: case 5: return;                         // DSB DMB
        case 6: fetch_start_ = 1; fetch_end_ = 0; return;   // ISB
        default: undefined();
      }
    }
    if ((op & 0x7E) == 0x3E) {                          // MRS
      set_reg(bits(hw2, 11, 8), read_special(hw2 & 0xFF));
      return;
    }
    undefined();
  }
  if (op1 == 2 && op == 0x7F) undefined();              // UDF.W
  if (op1 & 1) {                                        // B T4 / BL
    if (!condition_passed(current_cond())) return;
    const uint32_t I1 = !(J1 ^ S), I2 = !(J2 ^ S);
    const uint32_t imm = (S << 24) | (I1 << 23) | (I2 << 22) | (bits(hw1, 9, 0) << 12) | (bits(hw2, 10, 0) << 1);
    const uint32_t target = reg(15) + sext(imm, 25);
    if (op1 & 4) {                                      // BL
      if (in_it_block() && !last_in_it_block()) undefined();
      R_[14] = next_pc_ | 1;
    } else if (in_it_block() && !last_in_it_block()) {
      undefined();
    }
    branch_to(target);
    icycles_ += 2;
    return;
  }
  undefined();                                          // BLX (immediate): ARM state, not on M profile
}

void Core::exec32_ldst_multiple(uint16_t hw1, uint16_t hw2) {
  const unsigned op = bits(hw1, 8, 7), rn = hw1 & 0xF;
  const bool load = bit(hw1, 4), wback = bit(hw1, 5);
  if (op == 0 || op == 3) undefined();                  // SRS / RFE: not in M profile
  uint32_t list = hw2;
  if (!load) list &= 0x5FFF;                            // PC, SP not storable
  const unsigned cnt = __builtin_popcount(list);
  if (cnt == 0) undefined();
  const uint32_t base = reg(rn);
  uint32_t addr = (op == 1) ? base : base - 4 * cnt;
  const uint32_t new_base = (op == 1) ? base + 4 * cnt : base - 4 * cnt;
  icycles_ += cnt;
  if (!load) {
    for (unsigned i = 0; i < 15; ++i)
      if (list & (1u << i)) { mem_write_a(addr, 4, R_[i]); addr += 4; }
    if (wback) set_reg(rn, new_base);
    return;
  }
  uint32_t vals[16];
  for (unsigned i = 0; i < 16; ++i)
    if (list & (1u << i)) { vals[i] = mem_read_a(addr, 4); addr += 4; }
  for (unsigned i = 0; i < 15; ++i) if (list & (1u << i)) set_reg(i, vals[i]);
  if (wback && !(list & (1u << rn))) set_reg(rn, new_base);
  if (list & 0x8000) { icycles_ += 2; load_write_pc(vals[15]); }
}

void Core::exec32_ldst_dual_excl(uint16_t hw1, uint16_t hw2) {
  const unsigned op1 = bits(hw1, 8, 7), op2 = bits(hw1, 5, 4), op3 = bits(hw2, 7, 4);
  const unsigned rn = hw1 & 0xF, rt = bits(hw2, 15, 12), rd = bits(hw2, 11, 8);
  if (op1 == 0 && op2 == 0) {                           // STREX
    const uint32_t addr = reg(rn) + ((hw2 & 0xFF) << 2);
    if (addr & 3) usage_fault(1u << 24);
    if (excl_monitor_) { mem_write(addr, 4, reg(rt)); set_reg(rd, 0); }
    else set_reg(rd, 1);
    excl_monitor_ = false;
    ++icycles_;
    return;
  }
  if (op1 == 0 && op2 == 1) {                           // LDREX
    const uint32_t addr = reg(rn) + ((hw2 & 0xFF) << 2);
    if (addr & 3) usage_fault(1u << 24);
    const uint32_t v = mem_read(addr, 4, false, true);
    excl_monitor_ = true; excl_addr_ = addr;
    set_reg(rt, v);
    ++icycles_;
    return;
  }
  if ((op1 & 2) || (op2 & 2)) {                         // LDRD / STRD (immediate, literal)
    const bool P = bit(hw1, 8), U = bit(hw1, 7), W = bit(hw1, 5), L = bit(hw1, 4);
    const uint32_t imm = (hw2 & 0xFF) << 2;
    const uint32_t base = (rn == 15) ? (reg(15) & ~3u) : reg(rn);
    const uint32_t offset_addr = U ? base + imm : base - imm;
    const uint32_t addr = P ? offset_addr : base;
    if (L) {
      const uint32_t v1 = mem_read_a(addr, 4), v2 = mem_read_a(addr + 4, 4);
      set_reg(rt, v1); set_reg(rd, v2);
    } else {
      mem_write_a(addr, 4, reg(rt)); mem_write_a(addr + 4, 4, reg(rd));
    }
    if (W && rn != 15) set_reg(rn, offset_addr);
    icycles_ += 2;
    return;
  }
  if (op1 == 1 && op2 == 0) {                           // STREXB / STREXH
    const unsigned size = op3 == 4 ? 1 : op3 == 5 ? 2 : 0;
    if (!size) undefined();
    const unsigned rd2 = hw2 & 0xF;
    const uint32_t addr = reg(rn);
    if (size == 2 && (addr & 1)) usage_fault(1u << 24);
    if (excl_monitor_) { mem_write(addr, size, reg(rt)); set_reg(rd2, 0); }
    else set_reg(rd2, 1);
    excl_monitor_ = false;
    ++icycles_;
    return;
  }
  if (op1 == 1 && op2 == 1) {
    if (op3 == 0 || op3 == 1) {                         // TBB / TBH
      if (in_it_block() && !last_in_it_block()) undefined();
      const unsigned rm = hw2 & 0xF;
      uint32_t off;
      if (op3 == 0) off = mem_read(reg(rn) + reg(rm), 1);
      else off = mem_read_u(reg(rn) + (reg(rm) << 1), 2);
      branch_to(reg(15) + 2 * off);
      icycles_ += 3;
      return;
    }
    const unsigned size = op3 == 4 ? 1 : op3 == 5 ? 2 : 0;   // LDREXB / LDREXH
    if (!size) undefined();
    const uint32_t addr = reg(rn);
    if (size == 2 && (addr & 1)) usage_fault(1u << 24);
    const uint32_t v = mem_read(addr, size, false, true);
    excl_monitor_ = true; excl_addr_ = addr;
    set_reg(rt, v);
    ++icycles_;
    return;
  }
  undefined();
}

void Core::exec32_ldst_single(uint16_t hw1, uint16_t hw2) {
  const unsigned size_code = bits(hw1, 6, 5);
  if (size_code == 3) undefined();
  const unsigned size = 1u << size_code;
  const bool sign = bit(hw1, 8), load = bit(hw1, 4);
  const unsigned rn = hw1 & 0xF, rt = bits(hw2, 15, 12);
  if (!load && sign) undefined();
  uint32_t addr;
  bool unpriv = false;
  bool wback = false;
  uint32_t wb_value = 0;
  if (rn == 15) {                                       // literal (loads only)
    if (!load) undefined();
    const uint32_t imm = hw2 & 0xFFF;
    const uint32_t base = reg(15) & ~3u;
    addr = bit(hw1, 7) ? base + imm : base - imm;
  } else if (bit(hw1, 7)) {                             // imm12
    addr = reg(rn) + (hw2 & 0xFFF);
  } else if (bit(hw2, 11)) {                            // imm8 with P U W
    const bool P = bit(hw2, 10), U = bit(hw2, 9), W = bit(hw2, 8);
    const uint32_t imm = hw2 & 0xFF;
    if (P && U && !W) {                                 // LDRT / STRT family
      unpriv = true;
      addr = reg(rn) + imm;
    } else {
      if (!P && !W) undefined();
      const uint32_t off = U ? reg(rn) + imm : reg(rn) - imm;
      addr = P ? off : reg(rn);
      if (W) { wback = true; wb_value = off; }
    }
  } else if (bits(hw2, 11, 6) == 0) {                   // register offset, LSL #imm2
    addr = reg(rn) + (reg(hw2 & 0xF) << bits(hw2, 5, 4));
  } else {
    undefined();
  }
  if (!load) {
    const uint32_t v = reg(rt);
    if (size == 1) mem_write(addr, 1, v, unpriv);
    else mem_write_u(addr, size, v, unpriv);
    if (wback) set_reg(rn, wb_value);
    return;
  }
  if (rt == 15 && size != 4) {                          // PLD / PLI / hints: no effect
    if (wback) set_reg(rn, wb_value);
    return;
  }
  uint32_t v = size == 1 ? mem_read(addr, 1, unpriv) : mem_read_u(addr, size, unpriv);
  if (sign) v = static_cast<uint32_t>(sext(v, 8 * size));
  ++icycles_;
  if (wback) set_reg(rn, wb_value);
  if (rt == 15) {
    if (in_it_block() && !last_in_it_block()) undefined();
    icycles_ += 2;
    load_write_pc(v);
  } else {
    set_reg(rt, v);
  }
}

void Core::exec32_dp_reg(uint16_t hw1, uint16_t hw2) {
  const unsigned op1 = bits(hw1, 7, 4), op2 = bits(hw2, 7, 4);
  const unsigned rn = hw1 & 0xF, rd = bits(hw2, 11, 8), rm = hw2 & 0xF;
  if (bits(hw2, 15, 12) != 0xF) undefined();
  if ((op1 & 0x8) == 0 && op2 == 0) {                   // LSL/LSR/ASR/ROR (register)
    const unsigned t = bits(hw1, 6, 5);
    const auto sh = shift_c(reg(rn), t, reg(rm) & 0xFF, apsr_c_);
    set_reg(rd, sh.r);
    if (bit(hw1, 4)) set_nzc(sh.r, sh.c);
    return;
  }
  if (op1 <= 5 && (op2 & 0x8)) {                        // extend (+add) with rotation
    const uint32_t rot = ror(reg(rm), 8 * bits(hw2, 5, 4));
    const bool add = rn != 15;
    const uint32_t a = add ? reg(rn) : 0;
    uint32_t res;
    switch (op1) {
      case 0: res = a + static_cast<uint32_t>(sext(rot, 16)); break;                  // SXTAH / SXTH
      case 1: res = a + (rot & 0xFFFF); break;                                         // UXTAH / UXTH
      case 2: {                                                                        // SXTAB16 / SXTB16
        const uint32_t lo = (a & 0xFFFF) + static_cast<uint32_t>(sext(rot, 8));
        const uint32_t hi = (a >> 16) + static_cast<uint32_t>(sext(rot >> 16, 8));
        res = (hi << 16) | (lo & 0xFFFF);
        break;
      }
      case 3: {                                                                        // UXTAB16 / UXTB16
        const uint32_t lo = (a & 0xFFFF) + (rot & 0xFF);
        const uint32_t hi = (a >> 16) + ((rot >> 16) & 0xFF);
        res = (hi << 16) | (lo & 0xFFFF);
        break;
      }
      case 4: res = a + static_cast<uint32_t>(sext(rot, 8)); break;                   // SXTAB / SXTB
      default: res = a + (rot & 0xFF); break;                                          // UXTAB / UXTB
    }
    set_reg(rd, res);
    return;
  }
  if ((op1 & 0x8) && (op2 & 0x8) == 0) {                // parallel add/sub
    exec_parallel_addsub(op1, op2, rd, rn, rm);
    return;
  }
  if ((op1 & 0xC) == 0x8 && (op2 & 0xC) == 0x8) {       // misc operations
    exec_misc_ops(op1 & 3, op2 & 3, rd, rn, rm);
    return;
  }
  undefined();
}

void Core::exec_parallel_addsub(uint32_t op1, uint32_t op2, unsigned d, unsigned n, unsigned m) {
  const unsigned oper = op1 & 7;          // 001 ADD16 010 ASX 110 SAX 101 SUB16 000 ADD8 100 SUB8
  const bool uns = (op2 & 4) != 0;
  const unsigned kind = op2 & 3;          // 0 plain (GE), 1 saturating, 2 halving
  if (kind == 3) undefined();
  const uint32_t a = reg(n), b = reg(m);
  const bool byte = (oper == 0 || oper == 4);
  if (!byte && !(oper == 1 || oper == 2 || oper == 6 || oper == 5)) undefined();
  const unsigned w = byte ? 8 : 16, lanes = byte ? 4 : 2;
  auto lane = [&](uint32_t v, unsigned i) -> int64_t {
    const uint32_t x = (v >> (w * i)) & ((1u << w) - 1);
    return uns ? static_cast<int64_t>(x) : static_cast<int64_t>(sext(x, w));
  };
  int64_t r[4];
  bool is_add[4];
  if (byte) {
    for (unsigned i = 0; i < 4; ++i) { is_add[i] = oper == 0; r[i] = is_add[i] ? lane(a, i) + lane(b, i) : lane(a, i) - lane(b, i); }
  } else if (oper == 1) {
    is_add[0] = is_add[1] = true; r[0] = lane(a, 0) + lane(b, 0); r[1] = lane(a, 1) + lane(b, 1);
  } else if (oper == 5) {
    is_add[0] = is_add[1] = false; r[0] = lane(a, 0) - lane(b, 0); r[1] = lane(a, 1) - lane(b, 1);
  } else if (oper == 2) {                 // ASX: lo = a.lo - b.hi, hi = a.hi + b.lo
    is_add[0] = false; is_add[1] = true; r[0] = lane(a, 0) - lane(b, 1); r[1] = lane(a, 1) + lane(b, 0);
  } else {                                // SAX: lo = a.lo + b.hi, hi = a.hi - b.lo
    is_add[0] = true; is_add[1] = false; r[0] = lane(a, 0) + lane(b, 1); r[1] = lane(a, 1) - lane(b, 0);
  }
  uint32_t res = 0, ge = 0;
  for (unsigned i = 0; i < lanes; ++i) {
    int64_t v = r[i];
    if (kind == 0) {
      bool g;
      if (uns) g = is_add[i] ? (v >= (int64_t{1} << w)) : (v >= 0);
      else g = v >= 0;
      if (g) ge |= byte ? (1u << i) : (3u << (2 * i));
    } else if (kind == 1) {
      bool sat;
      v = uns ? usat_q(v, w, sat) : ssat_q(v, w, sat);
    } else {
      v >>= 1;                            // arithmetic: int64 keeps the sign
    }
    res |= (static_cast<uint32_t>(v) & ((1u << w) - 1)) << (w * i);
  }
  if (kind == 0) ge_ = ge;
  set_reg(d, res);
}

void Core::exec_misc_ops(uint32_t op1, uint32_t op2, unsigned d, unsigned n, unsigned m) {
  const uint32_t a = reg(n), b = reg(m);
  bool sat = false, sat2 = false;
  switch ((op1 << 2) | op2) {
    case 0x0: { int64_t r = ssat_q(int64_t{static_cast<int32_t>(b)} + static_cast<int32_t>(a), 32, sat); set_reg(d, static_cast<uint32_t>(r)); break; }  // QADD
    case 0x1: { int64_t dbl = ssat_q(2 * int64_t{static_cast<int32_t>(a)}, 32, sat2); int64_t r = ssat_q(int64_t{static_cast<int32_t>(b)} + dbl, 32, sat); sat |= sat2; set_reg(d, static_cast<uint32_t>(r)); break; }  // QDADD
    case 0x2: { int64_t r = ssat_q(int64_t{static_cast<int32_t>(b)} - static_cast<int32_t>(a), 32, sat); set_reg(d, static_cast<uint32_t>(r)); break; }  // QSUB
    case 0x3: { int64_t dbl = ssat_q(2 * int64_t{static_cast<int32_t>(a)}, 32, sat2); int64_t r = ssat_q(int64_t{static_cast<int32_t>(b)} - dbl, 32, sat); sat |= sat2; set_reg(d, static_cast<uint32_t>(r)); break; }  // QDSUB
    case 0x4: set_reg(d, __builtin_bswap32(b)); break;                                                     // REV
    case 0x5: set_reg(d, ((b & 0x00FF00FFu) << 8) | ((b & 0xFF00FF00u) >> 8)); break;                     // REV16
    case 0x6: { uint32_t v = b, r = 0; for (int i = 0; i < 32; ++i) { r = (r << 1) | (v & 1); v >>= 1; } set_reg(d, r); break; }  // RBIT
    case 0x7: set_reg(d, static_cast<uint32_t>(sext(((b & 0xFF) << 8) | ((b >> 8) & 0xFF), 16))); break;  // REVSH
    case 0x8: {                                                                                          // SEL
      uint32_t r = 0;
      for (unsigned i = 0; i < 4; ++i) r |= (((ge_ >> i) & 1) ? a : b) & (0xFFu << (8 * i));
      set_reg(d, r);
      break;
    }
    case 0xC: set_reg(d, clz32(b)); break;                                                              // CLZ
    default: undefined();
  }
  if (sat) apsr_q_ = true;
}

void Core::exec32_mul(uint16_t hw1, uint16_t hw2) {
  const unsigned op1 = bits(hw1, 6, 4), op2 = bits(hw2, 5, 4);
  const unsigned rn = hw1 & 0xF, ra = bits(hw2, 15, 12), rd = bits(hw2, 11, 8), rm = hw2 & 0xF;
  if (bits(hw2, 7, 6) != 0) undefined();
  const uint32_t a = reg(rn), b = reg(rm);
  const bool acc = ra != 15;
  const int32_t acc_v = static_cast<int32_t>(acc ? reg(ra) : 0);
  auto lo16 = [](uint32_t v) { return static_cast<int64_t>(sext(v, 16)); };
  auto hi16 = [](uint32_t v) { return static_cast<int64_t>(sext(v >> 16, 16)); };
  auto set_q_if = [&](int64_t r) { if (r != static_cast<int32_t>(r)) apsr_q_ = true; };
  switch (op1) {
    case 0:
      if (op2 == 0) { set_reg(rd, a * b + (acc ? reg(ra) : 0)); return; }          // MUL / MLA
      if (op2 == 1) { if (!acc) undefined(); set_reg(rd, reg(ra) - a * b); return; }   // MLS
      undefined();
    case 1: {                                                                       // SMLA<x><y> / SMUL<x><y>
      const int64_t p = (bit(hw2, 5) ? hi16(a) : lo16(a)) * (bit(hw2, 4) ? hi16(b) : lo16(b));
      const int64_t r = p + acc_v;
      if (acc) set_q_if(r);
      set_reg(rd, static_cast<uint32_t>(r));
      return;
    }
    case 2: case 4: {                                                               // SMLAD/SMUAD, SMLSD/SMUSD
      if (op2 & 2) undefined();
      const uint32_t bb = bit(hw2, 4) ? ror(b, 16) : b;
      const int64_t p1 = lo16(a) * lo16(bb), p2 = hi16(a) * hi16(bb);
      const int64_t r = (op1 == 2 ? p1 + p2 : p1 - p2) + acc_v;
      set_q_if(r);
      set_reg(rd, static_cast<uint32_t>(r));
      return;
    }
    case 3: {                                                                       // SMLAW<y> / SMULW<y>
      if (op2 & 2) undefined();
      const int64_t p = static_cast<int64_t>(static_cast<int32_t>(a)) * (bit(hw2, 4) ? hi16(b) : lo16(b));
      const int64_t r = (p >> 16) + acc_v;
      if (acc) set_q_if(r);
      set_reg(rd, static_cast<uint32_t>(r));
      return;
    }
    case 5: case 6: {                                                               // SMMLA/SMMUL, SMMLS
      if (op2 & 2) undefined();
      if (op1 == 6 && !acc) undefined();
      const int64_t p = static_cast<int64_t>(static_cast<int32_t>(a)) * static_cast<int32_t>(b);
      const uint64_t accv = static_cast<uint64_t>(static_cast<uint32_t>(acc_v)) << 32;
      uint64_t r = op1 == 5 ? accv + static_cast<uint64_t>(p) : accv - static_cast<uint64_t>(p);
      if (bit(hw2, 4)) r += 0x80000000ull;
      set_reg(rd, static_cast<uint32_t>(r >> 32));
      return;
    }
    case 7: {                                                                       // USAD8 / USADA8
      if (op2 != 0) undefined();
      uint32_t sum = acc ? reg(ra) : 0;
      for (unsigned i = 0; i < 4; ++i) {
        const int x = static_cast<int>((a >> (8 * i)) & 0xFF) - static_cast<int>((b >> (8 * i)) & 0xFF);
        sum += static_cast<uint32_t>(x < 0 ? -x : x);
      }
      set_reg(rd, sum);
      return;
    }
  }
}

void Core::exec32_long_mul(uint16_t hw1, uint16_t hw2) {
  const unsigned op1 = bits(hw1, 6, 4), op2 = bits(hw2, 7, 4);
  const unsigned rn = hw1 & 0xF, rdlo = bits(hw2, 15, 12), rdhi = bits(hw2, 11, 8), rm = hw2 & 0xF;
  const uint32_t a = reg(rn), b = reg(rm);
  const uint64_t accum = (static_cast<uint64_t>(R_[rdhi]) << 32) | R_[rdlo];
  auto lo16 = [](uint32_t v) { return static_cast<int64_t>(sext(v, 16)); };
  auto hi16 = [](uint32_t v) { return static_cast<int64_t>(sext(v >> 16, 16)); };
  auto put64 = [&](uint64_t r) { set_reg(rdlo, static_cast<uint32_t>(r)); set_reg(rdhi, static_cast<uint32_t>(r >> 32)); };
  if (op1 == 0 && op2 == 0) { put64(static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(a)) * static_cast<int32_t>(b))); return; }  // SMULL
  if (op1 == 2 && op2 == 0) { put64(static_cast<uint64_t>(a) * b); return; }                                                                  // UMULL
  if (op1 == 4 && op2 == 0) { put64(accum + static_cast<uint64_t>(static_cast<int64_t>(static_cast<int32_t>(a)) * static_cast<int32_t>(b))); return; }  // SMLAL
  if (op1 == 6 && op2 == 0) { put64(accum + static_cast<uint64_t>(a) * b); return; }                                                           // UMLAL
  if (op1 == 6 && op2 == 6) { put64(static_cast<uint64_t>(a) * b + R_[rdlo] + R_[rdhi]); return; }                                            // UMAAL
  if (op1 == 4 && (op2 & 0xC) == 0x8) {                                                                       // SMLAL<x><y>
    const int64_t p = (bit(hw2, 5) ? hi16(a) : lo16(a)) * (bit(hw2, 4) ? hi16(b) : lo16(b));
    put64(accum + static_cast<uint64_t>(p));
    return;
  }
  if ((op1 == 4 || op1 == 5) && (op2 & 0xE) == 0xC) {                                                       // SMLALD / SMLSLD
    const uint32_t bb = bit(hw2, 4) ? ror(b, 16) : b;
    const int64_t p1 = lo16(a) * lo16(bb), p2 = hi16(a) * hi16(bb);
    put64(accum + static_cast<uint64_t>(op1 == 4 ? p1 + p2 : p1 - p2));
    return;
  }
  if ((op1 == 1 || op1 == 3) && op2 == 0xF) {                                                              // SDIV / UDIV
    const unsigned rd = rdhi;
    if (b == 0) {
      if (ccr_ & 0x10) usage_fault(1u << 25);         // DIV_0_TRP -> DIVBYZERO
      set_reg(rd, 0);
      return;
    }
    uint32_t q;
    if (op1 == 1) {
      const int32_t x = static_cast<int32_t>(a), y = static_cast<int32_t>(b);
      q = (x == INT32_MIN && y == -1) ? 0x80000000u : static_cast<uint32_t>(x / y);
    } else {
      q = a / b;
    }
    // [TRM 3.3.1] 2..12 cycles, early termination: approximate from operand magnitudes.
    const uint32_t an = op1 == 1 && static_cast<int32_t>(a) < 0 ? 0u - a : a;
    const uint32_t bn = op1 == 1 && static_cast<int32_t>(b) < 0 ? 0u - b : b;
    const int diff = static_cast<int>(clz32(bn)) - static_cast<int>(clz32(an));
    icycles_ += 1 + (diff > 0 ? (diff + 3) / 4 : 0);
    if (icycles_ > 12) icycles_ = 12;
    set_reg(rd, q);
    return;
  }
  undefined();
}

}  // namespace dt::cpu::cortex_m4f
