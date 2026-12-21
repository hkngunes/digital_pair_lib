// SPDX-License-Identifier: Apache-2.0
// FPU64 (double precision) instruction semantics (included by exec.cpp; member of Exec).
// Behaviour per TI SPRUHS1C chapter 2; assumptions A-D* in DOGRULAMA_NOTLARI.md.
// Rn = RnH:RnL (RnH upper 32 bits). Pipeline delays (2p/3p) are not modelled: results are
// written at once, like the FPU32 model (A-K1). Parallel forms read every source before
// either half writes its destination.

unsigned Exec::fpu64() {
  using namespace fpu;
  uint32_t& stf = r.stf;
  auto D = [&](unsigned i) -> uint64_t { return (uint64_t(r.rh[i & 7]) << 32) | r.rl[i & 7]; };
  auto setD = [&](unsigned i, uint64_t v) { r.rh[i & 7] = uint32_t(v >> 32); r.rl[i & 7] = uint32_t(v); };
  const bool near64 = stf & RND64;
  const bool near32 = stf & RND32;
  auto setb = [&](uint32_t b, bool v) { if (v) stf |= b; else stf &= ~b; };
  auto zfnf64 = [&](uint64_t v) {   // ZF/NF from the sign and the 11-bit exponent
    const bool z = exp_zero64(v);
    setb(ZF, z);
    setb(NF, (v >> 63) && !z);
  };
  auto stf_movh = [&](uint32_t v) {   // MOV32 RaH,mem32 (same as FPU32)
    const bool z = (v & 0x7F800000u) == 0;
    setb(ZF, z);
    setb(NF, (v >> 31) && !z);
    setb(NI, v >> 31);
    setb(ZI, v == 0);
  };
  auto stf_movl = [&](unsigned a) {   // MOV32 RaL,mem32 / MOVDD32 RaL: SPRUHS1C flag lines [A-F9]
    zfnf64(D(a));
    if (r.rl[a & 7] != 0) stf &= ~ZI;
  };
  auto latch = [&](const Res64& x) {
    if (x.lvf) stf |= LVF;
    if (x.luf) stf |= LUF;
    return x.v;
  };
  auto cmp = [&](uint64_t a, uint64_t b) {
    bool z = false, n = false;
    compare64(a, b, z, n);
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
  auto op2 = [&](unsigned key) {
    switch (key) {
      case OP_D_ADDF64: case OP_D_PADD_STH: case OP_D_PADD_STL: case OP_D_PADD_LDH: case OP_D_PADD_LDL:
        return Op2::Add;
      case OP_D_SUBF64: case OP_D_PSUB_STH: case OP_D_PSUB_STL: case OP_D_PSUB_LDH: case OP_D_PSUB_LDL:
        return Op2::Sub;
      default: return Op2::Mpy;
    }
  };
  // Memory double delay line: MOVDD32 copies the word pair 4 words up ([mem32+4] = [mem32]).
  auto delay_copy = [&](const Ea& e, uint32_t v) { if (e.kind == EA_MEM) c.write32(e.addr + 4, v); };

  switch (d.op) {
    // ---------------------------------------------------------------- moves of the lower half
    case OP_D_MOV32_LOC_RAL: { const uint32_t v = r.rl[d.fa & 7]; Ea e = L32(); wr32(e, v); return 1; }
    case OP_D_MOV32_RAL_LOC: {
      Ea e = L32();
      const uint32_t v = rd32(e);
      if ((d.cond & 15) == 15) { r.rl[d.fa & 7] = v; stf_movl(d.fa); }
      else if (cndf(d.cond)) r.rl[d.fa & 7] = v;
      return 1;
    }
    case OP_D_MOVDD32_RAL: {
      Ea e = L32();
      const uint32_t v = rd32(e);
      r.rl[d.fa & 7] = v;
      delay_copy(e, v);
      stf_movl(d.fa);
      return 1;
    }
    case OP_D_MOVDD32_RAH: {
      Ea e = L32();
      const uint32_t v = rd32(e);
      r.rh[d.fa & 7] = v;
      delay_copy(e, v);
      stf_movh(v);
      return 1;
    }
    case OP_D_MOVIX_RAL: r.rl[d.fa & 7] = (r.rl[d.fa & 7] & 0x0000FFFFu) | ((d.imm & 0xFFFFu) << 16); return 1;
    case OP_D_MOVXI_RAL: r.rl[d.fa & 7] = (r.rl[d.fa & 7] & 0xFFFF0000u) | (d.imm & 0xFFFFu); return 1;
    case OP_D_ZERO: setD(d.fa, 0); return 1;
    case OP_D_MOV64: {
      const uint64_t v = D(d.fb);
      if ((d.cond & 15) == 15) {
        setD(d.fa, v);
        zfnf64(v);
        setb(NI, v >> 63);
        setb(ZI, v == 0);
      } else if (cndf(d.cond)) {
        setD(d.fa, v);
      }
      return 1;
    }

    // ---------------------------------------------------------------- arithmetic
    case OP_D_MPYF64: case OP_D_ADDF64: case OP_D_SUBF64:
      setD(d.fa, latch(arith64(op2(d.op), D(d.fb), D(d.fc), near64)));
      return 1;
    case OP_D_MPYF64_IMM: setD(d.fa, latch(arith64(Op2::Mpy, D(d.fb), imm_to_f64(d.imm), near64))); return 1;
    case OP_D_ADDF64_IMM: setD(d.fa, latch(arith64(Op2::Add, D(d.fb), imm_to_f64(d.imm), near64))); return 1;
    case OP_D_SUBF64_IMM: setD(d.fa, latch(arith64(Op2::Sub, imm_to_f64(d.imm), D(d.fb), near64))); return 1;
    case OP_D_MPY_ADD:
    case OP_D_MPY_SUB: {
      const uint64_t m = latch(arith64(Op2::Mpy, D(d.fb), D(d.fc), near64));
      const uint64_t s = latch(arith64(d.op == OP_D_MPY_ADD ? Op2::Add : Op2::Sub, D(d.fe), D(d.ff), near64));
      setD(d.fa, m);
      setD(d.fd, s);
      return 1;
    }
    case OP_D_EINVF64: setD(d.fa, latch(unary64(Op1::Inv, D(d.fb), near64))); return 1;
    case OP_D_EISQRTF64: setD(d.fa, latch(unary64(Op1::InvSqrt, D(d.fb), near64))); return 1;
    case OP_D_FRACF64: setD(d.fa, frac64(D(d.fb))); return 1;
    case OP_D_ABSF64: {
      const uint64_t v = ftz64(D(d.fb)) & 0x7FFFFFFFFFFFFFFFull;
      setD(d.fa, v);
      setb(NF, false);
      setb(ZF, exp_zero64(v));
      return 1;
    }
    case OP_D_NEGF64: {
      const uint64_t b = D(d.fb);
      if ((d.cond & 15) == 15) { const uint64_t v = ftz64(b) ^ 0x8000000000000000ull; setD(d.fa, v); zfnf64(v); }
      else setD(d.fa, cndf(d.cond) ? (b ^ 0x8000000000000000ull) : b);
      return 1;
    }

    // ---------------------------------------------------------------- compare / min / max
    case OP_D_CMPF64: cmp(D(d.fa), D(d.fb)); return 1;
    case OP_D_CMPF64_ZERO: cmp(D(d.fa), 0); return 1;
    case OP_D_CMPF64_IMM: cmp(D(d.fa), imm_to_f64(d.imm)); return 1;
    case OP_D_MAXF64:
    case OP_D_MAXF64_IMM:
    case OP_D_MAXF64_MOV: {
      const uint64_t b = d.op == OP_D_MAXF64_IMM ? imm_to_f64(d.imm) : D(d.fb);
      const uint64_t mv = D(d.fd);
      cmp(D(d.fa), b);
      if (stf & NF) { setD(d.fa, b); if (d.op == OP_D_MAXF64_MOV) setD(d.fc, mv); }
      setD(d.fa, minmax_out64(D(d.fa)));
      return 1;
    }
    case OP_D_MINF64:
    case OP_D_MINF64_IMM:
    case OP_D_MINF64_MOV: {
      const uint64_t b = d.op == OP_D_MINF64_IMM ? imm_to_f64(d.imm) : D(d.fb);
      const uint64_t mv = D(d.fd);
      cmp(D(d.fa), b);
      if (!(stf & NF) && !(stf & ZF)) { setD(d.fa, b); if (d.op == OP_D_MINF64_MOV) setD(d.fc, mv); }
      setD(d.fa, minmax_out64(D(d.fa)));
      return 1;
    }

    // ---------------------------------------------------------------- conversions
    case OP_D_F64TOI32: r.rh[d.fa & 7] = uint32_t(int32_t(f64_to_int(D(d.fb), INT32_MIN, INT32_MAX))); return 1;
    case OP_D_F64TOUI32: r.rh[d.fa & 7] = uint32_t(f64_to_u64(D(d.fb), 0xFFFFFFFFull)); return 1;
    case OP_D_F64TOI64: setD(d.fa, uint64_t(f64_to_int(D(d.fb), INT64_MIN, INT64_MAX))); return 1;
    case OP_D_F64TOUI64: setD(d.fa, f64_to_u64(D(d.fb), ~0ull)); return 1;
    case OP_D_I32TOF64: setD(d.fa, i_to_f64(int32_t(r.rh[d.fb & 7]), near64)); return 1;
    case OP_D_UI32TOF64: setD(d.fa, u_to_f64(r.rh[d.fb & 7], near64)); return 1;
    case OP_D_I64TOF64: setD(d.fa, i_to_f64(int64_t(D(d.fb)), near64)); return 1;
    case OP_D_UI64TOF64: setD(d.fa, u_to_f64(D(d.fb), near64)); return 1;
    case OP_D_I32TOF64_LOC: { Ea e = L32(); setD(d.fa, i_to_f64(int32_t(rd32(e)), near64)); return 1; }
    case OP_D_UI32TOF64_LOC: { Ea e = L32(); setD(d.fa, u_to_f64(rd32(e), near64)); return 1; }
    case OP_D_F64TOF32: r.rh[d.fa & 7] = f64_to_f32(D(d.fb), near32); return 1;
    case OP_D_F32TOF64: { const uint64_t v = f32_to_f64(r.rh[d.fb & 7]); setD(d.fa, v); zfnf64(v); return 1; }
    case OP_D_F32TOF64_LOC: { Ea e = L32(); const uint64_t v = f32_to_f64(rd32(e)); setD(d.fa, v); zfnf64(v); return 1; }
    case OP_D_F32DTOF64: {
      Ea e = L32();
      const uint32_t w = rd32(e);
      if (e.kind == EA_MEM) c.write32(e.addr + 2, w);   // [mem32+2] = [mem32]
      const uint64_t v = f32_to_f64(w);
      setD(d.fa, v);
      zfnf64(v);
      return 1;
    }

    // ---------------------------------------------------------------- parallel MOV32
    case OP_D_PMPY_STH: case OP_D_PADD_STH: case OP_D_PSUB_STH:
    case OP_D_PMPY_STL: case OP_D_PADD_STL: case OP_D_PSUB_STL: {
      const bool low = d.op == OP_D_PMPY_STL || d.op == OP_D_PADD_STL || d.op == OP_D_PSUB_STL;
      const uint32_t mv = low ? r.rl[d.fa & 7] : r.rh[d.fa & 7];
      const uint64_t v = latch(arith64(op2(d.op), D(d.fe), D(d.ff), near64));
      setD(d.fd, v);
      Ea e = L32();
      wr32(e, mv);
      return 1;
    }
    case OP_D_PMPY_LDH: case OP_D_PADD_LDH: case OP_D_PSUB_LDH: case OP_D_PMAC32_LDH: case OP_D_PMAC76_LDH:
    case OP_D_PMPY_LDL: case OP_D_PADD_LDL: case OP_D_PSUB_LDL: case OP_D_PMAC32_LDL: case OP_D_PMAC76_LDL: {
      const bool low = d.op == OP_D_PMPY_LDL || d.op == OP_D_PADD_LDL || d.op == OP_D_PSUB_LDL ||
                       d.op == OP_D_PMAC32_LDL || d.op == OP_D_PMAC76_LDL;
      const bool mac32 = d.op == OP_D_PMAC32_LDH || d.op == OP_D_PMAC32_LDL;
      const bool mac76 = d.op == OP_D_PMAC76_LDH || d.op == OP_D_PMAC76_LDL;
      const uint64_t v = latch(arith64(op2(d.op), D(d.fe), D(d.ff), near64));
      if (mac32) setD(3, latch(arith64(Op2::Add, D(3), D(2), near64)));
      if (mac76) setD(7, latch(arith64(Op2::Add, D(7), D(6), near64)));
      setD(d.fd, v);
      Ea e = L32();
      const uint32_t w = rd32(e);
      if (low) { r.rl[d.fa & 7] = w; stf_movl(d.fa); }
      else { r.rh[d.fa & 7] = w; stf_movh(w); }
      return 1;
    }

    default:
      unsupported("FPU64 instruction semantics not implemented");
      return 1;
  }
}
