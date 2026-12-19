// SPDX-License-Identifier: Apache-2.0
// 16-bit Thumb instructions [ARM A5.2].
#include "dt/cpu/cortex_m4f/core.hpp"
#include "core_internal.hpp"

namespace dt::cpu::cortex_m4f {
using namespace detail;

void Core::exec16(uint16_t hw) {
  const bool setflags_out_it = !in_it_block();
  const unsigned op6 = hw >> 10;

  // Conditional branch / SVC / UDF have their own condition handling.
  if ((hw >> 12) == 0xD) {
    const unsigned cond = bits(hw, 11, 8);
    if (cond == 0xE) undefined();                       // UDF (permanently undefined)
    if (cond == 0xF) {                                  // SVC [ARM A7.7.175]
      if (!condition_passed(current_cond())) return;
      sync_exc_ = kSVCall;
      return;
    }
    if (in_it_block()) undefined();                     // UNPREDICTABLE in IT block
    if (condition_passed(cond)) { branch_to(reg(15) + (sext(hw & 0xFF, 8) << 1)); icycles_ += 2; }
    return;
  }
  // IT and hints have no condition of their own.
  if ((hw & 0xFF00) == 0xBF00) {
    const unsigned firstcond = bits(hw, 7, 4), mask = hw & 0xF;
    if (mask != 0) {                                    // IT [ARM A7.7.38]
      if (firstcond == 0xF || (firstcond == 0xE && __builtin_popcount(mask) != 1) || in_it_block()) undefined();
      itstate_ = static_cast<uint8_t>(hw & 0xFF);
      return;
    }
    if (!condition_passed(current_cond())) return;
    switch (firstcond) {
      case 0: return;                                   // NOP
      case 1: return;                                   // YIELD
      case 2: sleep_req_ = true; sleep_is_wfe_ = true; return;   // WFE
      case 3: sleep_req_ = true; sleep_is_wfe_ = false; return;  // WFI
      case 4: event_reg_ = true; return;                // SEV (single core: sets own event register)
      default: return;                                  // other hints execute as NOP
    }
  }

  if (!condition_passed(current_cond())) return;

  if (op6 < 0x10) {                                     // 00xxxx: shift, add, sub, mov, cmp
    const unsigned opc = bits(hw, 13, 9);
    const unsigned rd = hw & 7, rn = bits(hw, 5, 3);
    if (opc < 0xC) {
      const unsigned op = bits(hw, 12, 11);
      const unsigned imm5 = bits(hw, 10, 6);
      unsigned t, n;
      decode_imm_shift(op, imm5, t, n);
      if (op == 0 && imm5 == 0) {                       // MOVS Rd, Rm (T2) - ignores IT? (outside IT only valid)
        const uint32_t v = reg(rn);
        R_[rd] = v;
        if (setflags_out_it) set_nz(v);
        return;
      }
      const auto s = shift_c(reg(rn), t, n, apsr_c_);
      R_[rd] = s.r;
      if (setflags_out_it) set_nzc(s.r, s.c);
      return;
    }
    if (opc < 0x10) {                                   // ADD/SUB register / imm3
      const unsigned m_or_imm = bits(hw, 8, 6);
      const bool imm = bit(hw, 10), sub = bit(hw, 9);
      const uint32_t y = imm ? m_or_imm : reg(m_or_imm);
      const auto r = sub ? add_with_carry(reg(rn), ~y, true) : add_with_carry(reg(rn), y, false);
      R_[rd] = r.r;
      if (setflags_out_it) set_nzcv(r.r, r.c, r.v);
      return;
    }
    const unsigned rdn = bits(hw, 10, 8);
    const uint32_t imm8 = hw & 0xFF;
    switch (bits(hw, 12, 11)) {
      case 0: R_[rdn] = imm8; if (setflags_out_it) set_nz(imm8); return;           // MOVS imm
      case 1: { const auto r = add_with_carry(R_[rdn], ~imm8, true); set_nzcv(r.r, r.c, r.v); return; }  // CMP
      case 2: { const auto r = add_with_carry(R_[rdn], imm8, false); R_[rdn] = r.r; if (setflags_out_it) set_nzcv(r.r, r.c, r.v); return; }
      default: { const auto r = add_with_carry(R_[rdn], ~imm8, true); R_[rdn] = r.r; if (setflags_out_it) set_nzcv(r.r, r.c, r.v); return; }
    }
  }

  if (op6 == 0x10) {                                    // data processing [ARM A5.2.2]
    const unsigned rdn = hw & 7, rm = bits(hw, 5, 3);
    const uint32_t a = R_[rdn], b = R_[rm];
    const bool sf = setflags_out_it;
    switch (bits(hw, 9, 6)) {
      case 0x0: { uint32_t r = a & b; R_[rdn] = r; if (sf) set_nz(r); return; }      // AND
      case 0x1: { uint32_t r = a ^ b; R_[rdn] = r; if (sf) set_nz(r); return; }      // EOR
      case 0x2: case 0x3: case 0x4: case 0x7: {                                       // LSL LSR ASR ROR (register)
        static const unsigned map[8] = {0, 0, LSL, LSR, ASR, 0, 0, ROR};
        const auto s = shift_c(a, map[bits(hw, 9, 6)], b & 0xFF, apsr_c_);
        R_[rdn] = s.r; if (sf) set_nzc(s.r, s.c); return;
      }
      case 0x5: { const auto r = add_with_carry(a, b, apsr_c_); R_[rdn] = r.r; if (sf) set_nzcv(r.r, r.c, r.v); return; }   // ADC
      case 0x6: { const auto r = add_with_carry(a, ~b, apsr_c_); R_[rdn] = r.r; if (sf) set_nzcv(r.r, r.c, r.v); return; }  // SBC
      case 0x8: set_nz(a & b); return;                                                  // TST
      case 0x9: { const auto r = add_with_carry(~b, 0, true); R_[rdn] = r.r; if (sf) set_nzcv(r.r, r.c, r.v); return; }   // RSB #0
      case 0xA: { const auto r = add_with_carry(a, ~b, true); set_nzcv(r.r, r.c, r.v); return; }  // CMP
      case 0xB: { const auto r = add_with_carry(a, b, false); set_nzcv(r.r, r.c, r.v); return; }  // CMN
      case 0xC: { uint32_t r = a | b; R_[rdn] = r; if (sf) set_nz(r); return; }      // ORR
      case 0xD: { uint32_t r = a * b; R_[rdn] = r; if (sf) set_nz(r); return; }      // MUL
      case 0xE: { uint32_t r = a & ~b; R_[rdn] = r; if (sf) set_nz(r); return; }     // BIC
      default: { uint32_t r = ~b; R_[rdn] = r; if (sf) set_nz(r); return; }          // MVN
    }
  }

  if (op6 == 0x11) {                                    // special data, branch and exchange [ARM A5.2.3]
    const unsigned rm = bits(hw, 6, 3);
    const unsigned rdn = (bit(hw, 7) << 3) | (hw & 7);
    switch (bits(hw, 9, 8)) {
      case 0: {                                         // ADD (register) high
        const auto r = add_with_carry(reg(rdn), reg(rm), false);
        if (rdn == 15) { alu_write_pc(r.r); icycles_ += 2; } else set_reg(rdn, r.r);
        return;
      }
      case 1: { const auto r = add_with_carry(reg(rdn), ~reg(rm), true); set_nzcv(r.r, r.c, r.v); return; }  // CMP high
      case 2:                                           // MOV high
        if (rdn == 15) { alu_write_pc(reg(rm)); icycles_ += 2; } else set_reg(rdn, reg(rm));
        return;
      default: {
        const uint32_t target = reg(rm);
        if (bit(hw, 7)) {                               // BLX
          if (rm == 15) undefined();
          R_[14] = (next_pc_) | 1;
        }
        icycles_ += 2;
        bx_write_pc(target);
        return;
      }
    }
  }

  if ((hw >> 11) == 0x9) {                              // LDR literal [ARM A7.7.43]
    const uint32_t addr = ((reg(15)) & ~3u) + ((hw & 0xFF) << 2);
    R_[bits(hw, 10, 8)] = mem_read_u(addr, 4);
    icycles_ += 1;
    return;
  }

  if ((hw >> 12) == 0x5) {                              // load/store register offset [ARM A5.2.4]
    const unsigned rt = hw & 7, rn = bits(hw, 5, 3), rm = bits(hw, 8, 6);
    const uint32_t addr = R_[rn] + R_[rm];
    switch (bits(hw, 11, 9)) {
      case 0: mem_write_u(addr, 4, R_[rt]); return;                         // STR
      case 1: mem_write_u(addr, 2, R_[rt]); return;                         // STRH
      case 2: mem_write(addr, 1, R_[rt]); return;                           // STRB
      case 3: R_[rt] = static_cast<uint32_t>(sext(mem_read(addr, 1), 8)); ++icycles_; return;   // LDRSB
      case 4: R_[rt] = mem_read_u(addr, 4); ++icycles_; return;             // LDR
      case 5: R_[rt] = mem_read_u(addr, 2); ++icycles_; return;             // LDRH
      case 6: R_[rt] = mem_read(addr, 1); ++icycles_; return;               // LDRB
      default: R_[rt] = static_cast<uint32_t>(sext(mem_read_u(addr, 2), 16)); ++icycles_; return;  // LDRSH
    }
  }
  if ((hw >> 13) == 0x3 || (hw >> 12) == 0x8) {         // load/store immediate offset
    const unsigned rt = hw & 7, rn = bits(hw, 5, 3), imm5 = bits(hw, 10, 6);
    const bool load = bit(hw, 11);
    unsigned size;
    if ((hw >> 13) == 0x3) size = bit(hw, 12) ? 1 : 4; else size = 2;
    const uint32_t addr = R_[rn] + imm5 * size;
    if (load) { R_[rt] = size == 1 ? mem_read(addr, 1) : mem_read_u(addr, size); ++icycles_; }
    else { if (size == 1) mem_write(addr, 1, R_[rt]); else mem_write_u(addr, size, R_[rt]); }
    return;
  }
  if ((hw >> 12) == 0x9) {                              // LDR/STR SP-relative
    const unsigned rt = bits(hw, 10, 8);
    const uint32_t addr = R_[13] + ((hw & 0xFF) << 2);
    if (bit(hw, 11)) { R_[rt] = mem_read_u(addr, 4); ++icycles_; } else mem_write_u(addr, 4, R_[rt]);
    return;
  }
  if ((hw >> 11) == 0x14) { R_[bits(hw, 10, 8)] = (reg(15) & ~3u) + ((hw & 0xFF) << 2); return; }   // ADR
  if ((hw >> 11) == 0x15) { R_[bits(hw, 10, 8)] = R_[13] + ((hw & 0xFF) << 2); return; }            // ADD Rd, SP, #imm

  if ((hw >> 12) == 0xB) {                              // miscellaneous [ARM A5.2.5]
    const unsigned op = bits(hw, 11, 5);
    if ((op & 0x7C) == 0x00) { R_[13] = R_[13] + ((hw & 0x7F) << 2); return; }     // ADD SP, SP, #imm
    if ((op & 0x7C) == 0x04) { R_[13] = R_[13] - ((hw & 0x7F) << 2); return; }     // SUB SP, SP, #imm
    if ((hw & 0x0500) == 0x0100) {                      // CBZ / CBNZ
      if (in_it_block()) undefined();
      const uint32_t imm = (bit(hw, 9) << 6) | (bits(hw, 7, 3) << 1);
      const bool nonzero = bit(hw, 11);
      if ((R_[hw & 7] == 0) != nonzero) { branch_to(reg(15) + imm); icycles_ += 2; }
      return;
    }
    if ((op & 0x78) == 0x10) {                          // SXTH SXTB UXTH UXTB
      const uint32_t m = R_[bits(hw, 5, 3)];
      uint32_t v;
      switch (bits(hw, 7, 6)) {
        case 0: v = static_cast<uint32_t>(sext(m, 16)); break;
        case 1: v = static_cast<uint32_t>(sext(m, 8)); break;
        case 2: v = m & 0xFFFF; break;
        default: v = m & 0xFF; break;
      }
      R_[hw & 7] = v;
      return;
    }
    if ((op & 0x70) == 0x20) {                          // PUSH [ARM A7.7.101]
      const uint32_t list = (hw & 0xFF) | (bit(hw, 8) << 14);
      const unsigned cnt = __builtin_popcount(list);
      if (cnt == 0) undefined();
      uint32_t addr = R_[13] - 4 * cnt;
      const uint32_t base = addr;
      for (unsigned i = 0; i < 15; ++i)
        if (list & (1u << i)) { mem_write_a(addr, 4, R_[i]); addr += 4; }
      R_[13] = base;
      icycles_ += cnt;
      return;
    }
    if (op == 0x33) {                                   // CPS [ARM B5.2.1]
      if (privileged()) {
        const bool disable = bit(hw, 4);
        if (bit(hw, 1)) primask_ = disable ? 1 : 0;
        if (bit(hw, 0)) { if (!disable) faultmask_ = 0; else if (execution_priority() > -1) faultmask_ = 1; }
        pend_dirty_ = true;
      }
      return;
    }
    if ((op & 0x78) == 0x50) {                          // REV REV16 REVSH
      const uint32_t m = R_[bits(hw, 5, 3)];
      uint32_t v;
      switch (bits(hw, 7, 6)) {
        case 0: v = __builtin_bswap32(m); break;
        case 1: v = ((m & 0x00FF00FFu) << 8) | ((m & 0xFF00FF00u) >> 8); break;
        case 3: v = static_cast<uint32_t>(sext(((m & 0xFF) << 8) | ((m >> 8) & 0xFF), 16)); break;
        default: undefined();
      }
      R_[hw & 7] = v;
      return;
    }
    if ((op & 0x70) == 0x60) {                          // POP [ARM A7.7.99]
      const uint32_t list = (hw & 0xFF) | (bit(hw, 8) << 15);
      const unsigned cnt = __builtin_popcount(list);
      if (cnt == 0) undefined();
      uint32_t addr = R_[13];
      uint32_t vals[16];
      for (unsigned i = 0; i < 16; ++i)
        if (list & (1u << i)) { vals[i] = mem_read_a(addr, 4); addr += 4; }
      for (unsigned i = 0; i < 15; ++i) if (list & (1u << i)) R_[i] = vals[i];
      R_[13] = addr;
      icycles_ += cnt;
      if (list & 0x8000) { icycles_ += 2; load_write_pc(vals[15]); }
      return;
    }
    if ((op & 0x78) == 0x70) {                          // BKPT [ARM A7.7.17]
      if (cfg_.semihosting && (hw & 0xFF) == 0xAB) { semihosting(); return; }
      // No debugger attached: BKPT escalates to HardFault with HFSR.DEBUGEVT [ARM C1.6].
      hfsr_ |= 1u << 31;
      emit("cpu_bkpt", {{"imm", std::to_string(hw & 0xFF)}});
      sync_exc_ = kHardFault;
      return;
    }
    undefined();
  }

  if ((hw >> 12) == 0xC) {                              // STM / LDM (IA, writeback)
    const unsigned rn = bits(hw, 10, 8);
    const uint32_t list = hw & 0xFF;
    const unsigned cnt = __builtin_popcount(list);
    if (cnt == 0) undefined();
    uint32_t addr = R_[rn];
    if (!bit(hw, 11)) {                                 // STMIA
      for (unsigned i = 0; i < 8; ++i)
        if (list & (1u << i)) { mem_write_a(addr, 4, R_[i]); addr += 4; }
      R_[rn] = addr;
    } else {                                            // LDMIA (writeback unless Rn in list)
      uint32_t vals[8];
      for (unsigned i = 0; i < 8; ++i)
        if (list & (1u << i)) { vals[i] = mem_read_a(addr, 4); addr += 4; }
      for (unsigned i = 0; i < 8; ++i) if (list & (1u << i)) R_[i] = vals[i];
      if (!(list & (1u << rn))) R_[rn] = addr;
    }
    icycles_ += cnt;
    return;
  }
  if ((hw >> 11) == 0x1C) {                             // B (T2)
    if (in_it_block() && !last_in_it_block()) undefined();
    branch_to(reg(15) + (sext(hw & 0x7FF, 11) << 1));
    icycles_ += 2;
    return;
  }
  undefined();
}

}  // namespace dt::cpu::cortex_m4f
