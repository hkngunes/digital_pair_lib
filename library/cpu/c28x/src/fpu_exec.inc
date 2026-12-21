// SPDX-License-Identifier: Apache-2.0
// FPU32 + TMU0 instruction semantics (included by exec.cpp; member of Exec so the
// integer unit's operand resolver, stack and flags are shared). Behaviour per TI
// SPRUEO2/SPRUHS1 as modelled by the SLEIGH references; see DOGRULAMA_NOTLARI.md A-F*.

unsigned Exec::fpu() {
  if (opcode_is_fpu64(d.op)) return fpu64();
  using namespace fpu;
  uint32_t& stf = r.stf;
  auto R = [&](unsigned i) -> uint32_t& { return r.rh[i & 7]; };
  const bool nearest = stf & RND32;
  auto setb = [&](uint32_t b, bool v) { if (v) stf |= b; else stf &= ~b; };
  auto zfnf = [&](uint32_t v) {   // update_stf: ZF/NF from the exponent and sign
    const bool z = (v & 0x7F800000u) == 0;
    setb(ZF, z);
    setb(NF, (v >> 31) && !z);
  };
  auto stf_mov = [&](uint32_t v) {   // MOV32/MOVD32 loads: ZF, NF, ZI, NI
    zfnf(v);
    setb(NI, v >> 31);
    setb(ZI, v == 0);
  };
  auto latch = [&](const Res& x) {
    if (x.lvf) stf |= LVF;
    if (x.luf) stf |= LUF;
    return x.v;
  };
  auto cmp = [&](uint32_t a, uint32_t b) {
    bool z = false, n = false;
    compare(a, b, z, n);
    setb(ZF, z);
    setb(NF, n);
  };
  auto cndf = [&](unsigned k) -> bool {
    const bool z = stf & ZF, n = stf & NF;
    switch (k & 15) {
      case 0: return !z;
      case 1: return z;
      case 2: return !z && !n;
      case 3: return !n;
      case 4: return n;
      case 5: return z || n;
      case 10: return stf & TF;
      case 11: return !(stf & TF);
      case 12: return stf & LUF;
      case 13: return stf & LVF;
      case 14: case 15: return true;
      default: return false;
    }
  };
  auto imm32 = [&]() { return (d.imm & 0xFFFFu) << 16; };   // 16-bit float immediate
  auto par_arith = [&](Op2 op) { return latch(arith(op, R(d.fe), R(d.ff), nearest)); };

  switch (d.op) {
    // ---------------------------------------------------------------- moves
    case OP_F_MOV32_LOC_STF: { Ea e = L32(); wr32(e, stf); return 1; }
    case OP_F_MOV32_STF_LOC: { Ea e = L32(); stf = rd32(e); return 1; }
    case OP_F_MOV32_LOC_RA: { const uint32_t v = R(d.fa); Ea e = L32(); wr32(e, v); return 1; }
    case OP_F_MOV16_LOC_RA: { const uint16_t v = uint16_t(R(d.fa)); Ea e = L16(); wr16(e, v); return 1; }
    case OP_F_MOVD32_RA_LOC: {
      Ea e = L32();
      const uint32_t v = rd32(e);
      R(d.fa) = v;
      if (e.kind == EA_MEM) c.write32(e.addr + 2, v);   // data move: [mem32+2] = [mem32]
      stf_mov(v);
      return 1;
    }
    case OP_F_MOV32_RA_LOC: {
      Ea e = L32();
      const uint32_t v = rd32(e);
      if ((d.cond & 15) == 15) { R(d.fa) = v; stf_mov(v); }
      else if (cndf(d.cond)) R(d.fa) = v;
      return 1;
    }
    case OP_F_MOV32_RA_XLOC: { Ea e = L32(); R(d.fa - 4) = rd32(e); return 1; }
    case OP_F_MOV32_XLOC_RA: {
      const uint32_t v = R(d.fa - 4);
      Ea e = L32();
      wr32(e, v);
      if (is_acc(e)) nz32(v);
      return 1;
    }
    case OP_F_MOV32_RA_RB: {
      if ((d.cond & 15) == 15) { R(d.fa) = R(d.fb); stf_mov(R(d.fa)); }
      else if (cndf(d.cond)) R(d.fa) = R(d.fb);
      return 1;
    }
    case OP_F_SWAPF: if (cndf(d.cond)) std::swap(R(d.fa), R(d.fb)); return 1;
    case OP_F_MOVIZ: R(d.fa) = imm32(); return 1;
    case OP_F_MOVXI: R(d.fa) = (R(d.fa) & 0xFFFF0000u) | (d.imm & 0xFFFFu); return 1;
    case OP_F_ZERO: R(d.fa) = 0; return 1;
    case OP_F_ZEROA: for (int i = 0; i < 4; ++i) R(i) = 0; return 1;

    // ---------------------------------------------------------------- arithmetic
    case OP_F_MPYF32: R(d.fa) = latch(arith(Op2::Mpy, R(d.fb), R(d.fc), nearest)); return 1;
    case OP_F_ADDF32: R(d.fa) = latch(arith(Op2::Add, R(d.fb), R(d.fc), nearest)); return 1;
    case OP_F_SUBF32: R(d.fa) = latch(arith(Op2::Sub, R(d.fb), R(d.fc), nearest)); return 1;
    case OP_F_MPYF32_IMM: R(d.fa) = latch(arith(Op2::Mpy, R(d.fb), imm32(), nearest)); return 1;
    case OP_F_ADDF32_IMM: R(d.fa) = latch(arith(Op2::Add, R(d.fb), imm32(), nearest)); return 1;
    case OP_F_SUBF32_IMM: R(d.fa) = latch(arith(Op2::Sub, imm32(), R(d.fb), nearest)); return 1;   // Ra = #imm - Rb
    case OP_F_MPY_ADD:
    case OP_F_MPY_SUB: {
      const uint32_t m = latch(arith(Op2::Mpy, R(d.fb), R(d.fc), nearest));
      const uint32_t s = latch(arith(d.op == OP_F_MPY_ADD ? Op2::Add : Op2::Sub, R(d.fe), R(d.ff), nearest));
      R(d.fa) = m;
      R(d.fd) = s;
      return 1;
    }
    case OP_F_MACF32_R7_R3_LOC: {
      // R3H = R3H + R2H; R2H = [mem32] * [XAR7++]. Under RPT the pairs alternate
      // R3H/R2H and R7H/R6H (SPRUEO2 MACF32 notes).
      const bool odd = c.in_repeat_ && (c.repeat_index_ & 1);
      uint32_t& acc = R(odd ? 7 : 3);
      uint32_t& prod = R(odd ? 6 : 2);
      const uint32_t xa = xar(7);
      Ea e = L32();
      const uint32_t m = rd32(e);
      const uint32_t k = c.read32(xa);
      acc = latch(arith(Op2::Add, acc, prod, nearest));
      prod = latch(arith(Op2::Mpy, m, k, nearest));
      xar(7) = xa + 2;
      return 1;
    }
    case OP_F_ABSF32: R(d.fa) = ftz(R(d.fb)) & 0x7FFFFFFFu; zfnf(R(d.fa)); return 1;
    case OP_F_NEGF32: {
      if ((d.cond & 15) == 15) { R(d.fa) = ftz(R(d.fb)) ^ 0x80000000u; zfnf(R(d.fa)); }
      else R(d.fa) = cndf(d.cond) ? (R(d.fb) ^ 0x80000000u) : R(d.fb);
      return 1;
    }
    case OP_F_EINVF32: R(d.fa) = latch(unary(Op1::Inv, R(d.fb), nearest)); return 1;
    case OP_F_EISQRTF32: R(d.fa) = latch(unary(Op1::InvSqrt, R(d.fb), nearest)); return 1;
    case OP_F_FRACF32: R(d.fa) = frac(R(d.fb)); return 1;

    // ---------------------------------------------------------------- compare / min / max
    case OP_F_CMPF32: cmp(R(d.fa), R(d.fb)); return 1;
    case OP_F_CMPF32_ZERO: cmp(R(d.fa), 0); return 1;
    case OP_F_CMPF32_IMM: cmp(R(d.fa), imm32()); return 1;
    case OP_F_MAXF32:
    case OP_F_MAXF32_IMM:
    case OP_F_MAXF32_MOV: {
      const uint32_t b = d.op == OP_F_MAXF32_IMM ? imm32() : R(d.fb);
      const uint32_t mv = R(d.fd);
      cmp(R(d.fa), b);
      if (stf & NF) { R(d.fa) = b; if (d.op == OP_F_MAXF32_MOV) R(d.fc) = mv; }
      R(d.fa) = minmax_out(R(d.fa));
      return 1;
    }
    case OP_F_MINF32:
    case OP_F_MINF32_IMM:
    case OP_F_MINF32_MOV: {
      const uint32_t b = d.op == OP_F_MINF32_IMM ? imm32() : R(d.fb);
      const uint32_t mv = R(d.fd);
      cmp(R(d.fa), b);
      if (!(stf & NF) && !(stf & ZF)) { R(d.fa) = b; if (d.op == OP_F_MINF32_MOV) R(d.fc) = mv; }
      R(d.fa) = minmax_out(R(d.fa));
      return 1;
    }
    case OP_F_TESTTF: setb(TF, cndf(d.cond)); return 1;

    // ---------------------------------------------------------------- conversions
    case OP_F_F32TOI32: R(d.fa) = uint32_t(int32_t(to_int(R(d.fb), false, INT32_MIN, INT32_MAX))); return 1;
    case OP_F_F32TOUI32: R(d.fa) = uint32_t(to_int(R(d.fb), false, 0, 0xFFFFFFFFll)); return 1;
    case OP_F_F32TOI16:
    case OP_F_F32TOI16R:
      R(d.fa) = uint32_t(int32_t(int16_t(to_int(R(d.fb), d.op == OP_F_F32TOI16R, INT16_MIN, INT16_MAX))));
      return 1;
    case OP_F_F32TOUI16:
    case OP_F_F32TOUI16R:
      R(d.fa) = uint32_t(to_int(R(d.fb), d.op == OP_F_F32TOUI16R, 0, 0xFFFF));
      return 1;
    case OP_F_I32TOF32: R(d.fa) = to_float(int32_t(R(d.fb)), nearest); return 1;
    case OP_F_UI32TOF32: R(d.fa) = to_float(R(d.fb), nearest); return 1;
    case OP_F_I16TOF32: R(d.fa) = to_float(int16_t(R(d.fb)), nearest); return 1;
    case OP_F_UI16TOF32: R(d.fa) = to_float(uint16_t(R(d.fb)), nearest); return 1;
    case OP_F_I32TOF32_LOC: { Ea e = L32(); R(d.fa) = to_float(int32_t(rd32(e)), nearest); return 1; }
    case OP_F_UI32TOF32_LOC: { Ea e = L32(); R(d.fa) = to_float(rd32(e), nearest); return 1; }
    case OP_F_I16TOF32_LOC: { Ea e = L16(); R(d.fa) = to_float(int16_t(rd16(e)), nearest); return 1; }
    case OP_F_UI16TOF32_LOC: { Ea e = L16(); R(d.fa) = to_float(rd16(e), nearest); return 1; }

    // ---------------------------------------------------------------- TMU0
    case OP_F_DIVF32: R(d.fa) = latch(arith(Op2::Div, R(d.fb), R(d.fc), nearest)); return 5;
    case OP_F_SQRTF32: R(d.fa) = latch(unary(Op1::Sqrt, R(d.fb), nearest)); return 5;
    case OP_F_MPY2PIF32: R(d.fa) = latch(unary(Op1::Mpy2Pi, R(d.fb), nearest)); return 2;
    case OP_F_DIV2PIF32: R(d.fa) = latch(unary(Op1::Div2Pi, R(d.fb), nearest)); return 2;
    case OP_F_SINPUF32: R(d.fa) = unary(Op1::SinPu, R(d.fb), nearest).v; return 4;
    case OP_F_COSPUF32: R(d.fa) = unary(Op1::CosPu, R(d.fb), nearest).v; return 4;
    case OP_F_ATANPUF32: R(d.fa) = unary(Op1::AtanPu, R(d.fb), nearest).v; return 4;

    // ---------------------------------------------------------------- parallel MOV32
    case OP_F_PMPY_ST: case OP_F_PADD_ST: case OP_F_PSUB_ST: {
      const uint32_t mv = R(d.fa);
      const Op2 op = d.op == OP_F_PMPY_ST ? Op2::Mpy : (d.op == OP_F_PADD_ST ? Op2::Add : Op2::Sub);
      const uint32_t v = par_arith(op);
      R(d.fd) = v;
      Ea e = L32();
      wr32(e, mv);
      return 1;
    }
    case OP_F_PMPY_LD: case OP_F_PADD_LD: case OP_F_PSUB_LD: case OP_F_PMAC32_LD: case OP_F_PMAC76_LD: {
      Op2 op = Op2::Mpy;
      if (d.op == OP_F_PADD_LD) op = Op2::Add;
      if (d.op == OP_F_PSUB_LD) op = Op2::Sub;
      const uint32_t v = par_arith(op);
      if (d.op == OP_F_PMAC32_LD) R(3) = latch(arith(Op2::Add, R(3), R(2), nearest));
      if (d.op == OP_F_PMAC76_LD) R(7) = latch(arith(Op2::Add, R(7), R(6), nearest));
      R(d.fd) = v;
      Ea e = L32();
      R(d.fa) = rd32(e);
      stf_mov(R(d.fa));
      return 1;
    }

    // ---------------------------------------------------------------- status, context
    case OP_F_MOVST0: {
      const uint32_t m = d.imm & 0xFF;
      const bool lv = stf & LVF, lu = stf & LUF, nf = stf & NF, ni = stf & NI, zf = stf & ZF, zi = stf & ZI,
                 tf = stf & TF;
      if (m & 0x03) setf(st0::V, ((m & 0x01) && lv) || ((m & 0x02) && lu));
      if (m & 0x0C) setf(st0::N, ((m & 0x04) && nf) || ((m & 0x08) && ni));
      if (m & 0x30) setf(st0::Z, ((m & 0x10) && zf) || ((m & 0x20) && zi));
      if (m & 0x40) setf(st0::C, tf);
      if (m & 0x80) setf(st0::TC, tf);
      if (m & 0x01) stf &= ~LVF;   // reading LVF/LUF clears them
      if (m & 0x02) stf &= ~LUF;
      return 1;
    }
    case OP_F_SETFLG:
    case OP_F_SAVE: {
      const uint32_t flag = (((d.imm >> 16) & 0x3F) << 5) | ((d.imm >> 11) & 0x1F);
      const uint32_t val = d.imm & 0x7FF;
      if (d.op == OP_F_SAVE) {
        for (int i = 0; i < 8; ++i) r.rh_shadow[i] = r.rh[i];
        r.stf_shadow = stf;
      }
      stf = (stf & ~flag) | (val & flag);
      if (d.op == OP_F_SAVE) stf |= SHDWS;
      return 1;
    }
    case OP_F_RESTORE:
      for (int i = 0; i < 8; ++i) r.rh[i] = r.rh_shadow[i];
      stf = r.stf_shadow & 0x7FFFFFFFu;
      return 1;
    case OP_F_PUSH_RB: {
      const uint32_t size = (c.rptb_end_ - c.rptb_start_) & 0x7F;
      r.rb = (c.rptb_count_ & 0xFFFF) | ((c.rptb_end_ & 0x7F) << 16) | (size << 23) | (c.rptb_active_ ? 1u << 30 : 0);
      c.push32(r.rb);
      return 1;
    }
    case OP_F_POP_RB:
      r.rb = c.pop32();
      c.rptb_count_ = r.rb & 0xFFFF;
      c.rptb_active_ = (r.rb >> 30) & 1;
      return 1;
    case OP_F_RPTB_LOC:
    case OP_F_RPTB_IMM: {
      unsigned size, count;
      if (d.op == OP_F_RPTB_LOC) { size = d.imm & 0x7F; Ea e = L16(); count = rd16(e); }
      else { size = (d.imm >> 16) & 0x7F; count = d.imm & 0xFFFF; }
      c.rptb_start_ = (pc + 2) & kAddrMask;
      c.rptb_end_ = (pc + 2 + size) & kAddrMask;
      c.rptb_count_ = count;
      c.rptb_active_ = size != 0;
      return 1;
    }
    case OP_F_QUADF32:
    default:
      unsupported("FPU/TMU instruction semantics not implemented");
      return 1;
  }
}
