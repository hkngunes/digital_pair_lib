// SPDX-License-Identifier: Apache-2.0
// C28x instruction semantics (OBJMODE=1, AMODE=0). Flag rules follow SPRU430;
// where the manual could not be read here, the behaviour follows the Apache-2.0
// SLEIGH semantics of mwdmwd/ghidra-c28x and is listed in DOGRULAMA_NOTLARI.md.
#include <cstdio>

#include "core_internal.hpp"

namespace dt::cpu::c28x {

namespace {

enum EaKind : uint8_t { EA_MEM, EA_R16, EA_R32 };
// register ids for EA_R16: 0..7 ARn, 8 AH, 9 AL, 10 PH, 11 PL, 12 TH(T), 13 SP
// register ids for EA_R32: 0..7 XARn, 9 ACC, 11 P, 12 XT
struct Ea {
  EaKind kind = EA_MEM;
  uint32_t addr = 0;
  uint8_t reg = 0;
  // byte addressing support (MOVB with *+XARn[AR0|AR1|3bit])
  bool indexed = false;
  uint32_t index = 0;
  uint8_t base_reg = 0;
};

}  // namespace

struct Exec {
  Core& c;
  Regs& r;
  const Decoded& d;
  uint32_t pc;     // address of the instruction
  unsigned cyc = 1;

  // ------------------------------------------------------------ flags
  bool fl(uint16_t b) const { return (r.st0 & b) != 0; }
  void setf(uint16_t b, bool v) { if (v) r.st0 |= b; else r.st0 &= uint16_t(~b); }
  void nz16(uint16_t v) { setf(st0::N, v & 0x8000); setf(st0::Z, v == 0); }
  void nz32(uint32_t v) { setf(st0::N, v & 0x80000000u); setf(st0::Z, v == 0); }
  void nz64(uint64_t v) { setf(st0::N, v >> 63); setf(st0::Z, v == 0); }
  int ovc() const { return c.ovc(); }
  void set_ovc(int v) { r.st0 = uint16_t((r.st0 & 0x03FF) | ((uint32_t(v) & 0x3F) << st0::OVC_SHIFT)); }
  bool sxm() const { return fl(st0::SXM); }
  bool ovm() const { return fl(st0::OVM); }
  unsigned pm_raw() const { return (r.st0 >> st0::PM_SHIFT) & 7; }
  bool amode() const { return r.st1 & st1::AMODE; }
  unsigned arp() const { return r.st1 >> st1::ARP_SHIFT; }
  void set_arp(unsigned n) { r.st1 = uint16_t((r.st1 & 0x1FFF) | ((n & 7) << st1::ARP_SHIFT)); }

  // Product shift (PM): raw 0 -> <<1, 1 -> none, 2..7 -> >>1..>>6 (arithmetic).
  // AMODE=1 turns raw 5 into <<4 (C2xLP compatibility).
  int pm_shift() const {
    const unsigned raw = pm_raw();
    if (raw == 5 && amode()) return 4;
    return 1 - int(raw);
  }
  uint32_t pshift(uint32_t v) const {
    const int s = pm_shift();
    if (s > 0) return v << s;
    if (s < 0) return uint32_t(int32_t(v) >> (-s));
    return v;
  }
  uint64_t pshift64(uint64_t v) const {   // used for 38-bit products (IMPYL P etc.)
    const int s = pm_shift();
    if (s > 0) return v << s;
    if (s < 0) return uint64_t(int64_t(v) >> (-s));
    return v;
  }

  // Condition codes (NOV/OV clear V after the test, SPRU430 table 6-?).
  bool cond(unsigned k) {
    const bool Z = fl(st0::Z), N = fl(st0::N), C = fl(st0::C), V = fl(st0::V), TC = fl(st0::TC);
    switch (k & 15) {
      case 0: return !Z;
      case 1: return Z;
      case 2: return !Z && !N;
      case 3: return !N;
      case 4: return N;
      case 5: return Z || N;
      case 6: return C && !Z;
      case 7: return C;
      case 8: return !C;
      case 9: return !C || Z;
      case 10: setf(st0::V, false); return !V;
      case 11: setf(st0::V, false); return V;
      case 12: return !TC;
      case 13: return TC;
      case 14: return true;   // NBIO: BIO input not modelled (reads high) -> treat as "not BIO" true
      default: return true;
    }
  }

  // ------------------------------------------------------------ operands
  uint32_t& xar(unsigned n) { return r.xar[n & 7]; }
  void set_ar16(unsigned n, uint16_t v) { r.xar[n & 7] = (r.xar[n & 7] & 0xFFFF0000u) | v; }

  static uint16_t bitrev16(uint16_t v) {
    v = uint16_t((v >> 8) | (v << 8));
    v = uint16_t(((v >> 4) & 0x0F0F) | ((v & 0x0F0F) << 4));
    v = uint16_t(((v >> 2) & 0x3333) | ((v & 0x3333) << 2));
    v = uint16_t(((v >> 1) & 0x5555) | ((v & 0x5555) << 1));
    return v;
  }

  void unsupported(const char* what) {
    if (c.unsupported_reports_ < 50) {
      ++c.unsupported_reports_;
      c.emit("cpu_unsupported", {{"what", what}, {"insn", format(d, pc)}});
    }
  }

  // Resolve a loc16/loc32 field once (side effects on pointers happen here).
  Ea resolve(uint8_t L, bool w32) {
    Ea e;
    const unsigned inc = w32 ? 2 : 1;
    const unsigned n = L & 7;
    if (amode()) unsupported("AMODE=1 (C2xLP) addressing; decoded as AMODE=0");
    if ((L & 0xC0) == 0x00) { e.addr = (uint32_t(r.dp) << 6) | (L & 0x3F); return e; }
    if ((L & 0xC0) == 0x40) {
      if (r.st1 & st1::PAGE0) e.addr = L & 0x3F;   // PAGE0 direct addressing mode
      else e.addr = uint16_t(r.sp - (L & 0x3F));
      return e;
    }
    if ((L & 0xC0) == 0xC0) {
      const unsigned off = (L >> 3) & 7;
      e.addr = xar(n) + off;
      e.indexed = true; e.index = off; e.base_reg = uint8_t(n);
      set_arp(n);
      return e;
    }
    switch (L & 0xF8) {
      case 0x80: e.addr = xar(n); xar(n) += inc; set_arp(n); return e;
      case 0x88: xar(n) -= inc; e.addr = xar(n); set_arp(n); return e;
      case 0x90: e.addr = xar(n) + r.ar(0); e.indexed = true; e.index = r.ar(0); e.base_reg = uint8_t(n); set_arp(n); return e;
      case 0x98: e.addr = xar(n) + r.ar(1); e.indexed = true; e.index = r.ar(1); e.base_reg = uint8_t(n); set_arp(n); return e;
      case 0xA0: e.kind = w32 ? EA_R32 : EA_R16; e.reg = uint8_t(n); return e;
      case 0xB0: e.addr = xar(arp()); set_arp(n); return e;   // *,ARPn
      default: break;
    }
    switch (L) {
      case 0xA8: e.kind = EA_R16; e.reg = 8; if (w32) unsupported("loc32 0xA8"); return e;
      case 0xA9: if (w32) { e.kind = EA_R32; e.reg = 9; } else { e.kind = EA_R16; e.reg = 9; } return e;
      case 0xAA: e.kind = EA_R16; e.reg = 10; if (w32) unsupported("loc32 0xAA"); return e;
      case 0xAB: if (w32) { e.kind = EA_R32; e.reg = 11; } else { e.kind = EA_R16; e.reg = 11; } return e;
      case 0xAC: if (w32) { e.kind = EA_R32; e.reg = 12; } else { e.kind = EA_R16; e.reg = 12; } return e;
      case 0xAD: e.kind = EA_R16; e.reg = 13; if (w32) unsupported("loc32 0xAD"); return e;
      case 0xAE: {   // *BR0++ : reverse-carry add of AR0 to AR(ARP)
        const unsigned p = arp();
        e.addr = xar(p);
        uint16_t v = bitrev16(uint16_t(bitrev16(r.ar(p)) + bitrev16(r.ar(0))));
        set_ar16(p, v);
        return e;
      }
      case 0xAF: {   // *BR0--
        const unsigned p = arp();
        e.addr = xar(p);
        uint16_t v = bitrev16(uint16_t(bitrev16(r.ar(p)) - bitrev16(r.ar(0))));
        set_ar16(p, v);
        return e;
      }
      case 0xB8: e.addr = xar(arp()); return e;                                  // *
      case 0xB9: e.addr = xar(arp()); xar(arp()) += inc; return e;               // *++
      case 0xBA: e.addr = xar(arp()); xar(arp()) -= inc; return e;               // *--
      case 0xBB: e.addr = xar(arp()); xar(arp()) += r.ar(0); return e;           // *0++
      case 0xBC: e.addr = xar(arp()); xar(arp()) -= r.ar(0); return e;           // *0--
      case 0xBD: e.addr = r.sp; r.sp = uint16_t(r.sp + inc); return e;           // *SP++
      case 0xBE: r.sp = uint16_t(r.sp - inc); e.addr = r.sp; return e;           // *--SP
      case 0xBF: {   // *AR6%++ circular (AR1[7:0] = end)
        e.addr = xar(6);
        uint16_t a6 = r.ar(6);
        if ((a6 & 0xFF) == (r.ar(1) & 0xFF)) a6 &= 0xFF00;
        else a6 = uint16_t(a6 + inc);
        set_ar16(6, a6);
        return e;
      }
      default: break;
    }
    unsupported("reserved loc encoding");
    return e;
  }

  uint16_t rd16(const Ea& e) {
    if (e.kind == EA_MEM) return c.read16(e.addr);
    switch (e.reg) {
      case 8: return r.ah();
      case 9: return r.al();
      case 10: return uint16_t(r.p >> 16);
      case 11: return uint16_t(r.p);
      case 12: return r.t();
      case 13: return r.sp;
      default: return r.ar(e.reg);
    }
  }
  void wr16(const Ea& e, uint16_t v) {
    if (e.kind == EA_MEM) { c.write16(e.addr, v); return; }
    switch (e.reg) {
      case 8: r.acc = (r.acc & 0xFFFFu) | (uint32_t(v) << 16); return;
      case 9: r.acc = (r.acc & 0xFFFF0000u) | v; return;
      case 10: r.p = (r.p & 0xFFFFu) | (uint32_t(v) << 16); return;
      case 11: r.p = (r.p & 0xFFFF0000u) | v; return;
      case 12: r.xt = (r.xt & 0xFFFFu) | (uint32_t(v) << 16); return;
      case 13: r.sp = v; return;
      default: set_ar16(e.reg, v); return;
    }
  }
  uint32_t rd32(const Ea& e) {
    if (e.kind == EA_MEM) return c.read32(e.addr);
    if (e.kind == EA_R16) return rd16(e);
    switch (e.reg) {
      case 9: return r.acc;
      case 11: return r.p;
      case 12: return r.xt;
      default: return r.xar[e.reg & 7];
    }
  }
  void wr32(const Ea& e, uint32_t v) {
    if (e.kind == EA_MEM) { c.write32(e.addr, v); return; }
    if (e.kind == EA_R16) { wr16(e, uint16_t(v)); return; }
    switch (e.reg) {
      case 9: r.acc = v; return;
      case 11: r.p = v; return;
      case 12: r.xt = v; return;
      default: r.xar[e.reg & 7] = v; return;
    }
  }
  bool is_ax(const Ea& e) const { return e.kind == EA_R16 && (e.reg == 8 || e.reg == 9); }
  bool is_acc(const Ea& e) const { return e.kind == EA_R32 && e.reg == 9; }

  Ea L16() { return resolve(d.loc, false); }
  Ea L32() { return resolve(d.loc, true); }

  // Byte operand for MOVB (SPRU430 5.10): indexed modes address bytes.
  uint8_t rd_byte(const Ea& e) {
    if (e.indexed) {
      const uint32_t w = xar(e.base_reg) + (e.index >> 1);
      const uint16_t v = c.read16(w);
      return uint8_t((e.index & 1) ? (v >> 8) : v);
    }
    return uint8_t(rd16(e));
  }
  void wr_byte(const Ea& e, uint8_t b) {
    if (e.indexed) {
      const uint32_t w = xar(e.base_reg) + (e.index >> 1);
      uint16_t v = c.read16(w);
      v = (e.index & 1) ? uint16_t((v & 0x00FF) | (b << 8)) : uint16_t((v & 0xFF00) | b);
      c.write16(w, v);
      return;
    }
    const uint16_t v = rd16(e);
    wr16(e, uint16_t((v & 0xFF00) | b));
  }

  uint16_t ax() const { return d.ax ? r.ah() : r.al(); }
  void set_ax(uint16_t v) {
    if (d.ax) r.acc = (r.acc & 0xFFFFu) | (uint32_t(v) << 16);
    else r.acc = (r.acc & 0xFFFF0000u) | v;
  }
  void set_t(uint16_t v) { r.xt = (r.xt & 0xFFFFu) | (uint32_t(v) << 16); }

  // ------------------------------------------------------------ arithmetic
  // ACC = ACC + b + cin (32-bit, signed overflow -> V/OVC or saturation).
  void acc_add(uint32_t b, uint32_t cin = 0) {
    const uint32_t a = r.acc;
    const int64_t wide = int64_t(int32_t(a)) + int64_t(int32_t(b)) + int64_t(cin);
    const uint64_t uw = uint64_t(a) + uint64_t(b) + cin;
    setf(st0::C, (uw >> 32) & 1);
    acc_commit(wide);
  }
  void acc_sub(uint32_t b, uint32_t bin = 0) {
    const uint32_t a = r.acc;
    const int64_t wide = int64_t(int32_t(a)) - int64_t(int32_t(b)) - int64_t(bin);
    setf(st0::C, uint64_t(a) >= uint64_t(b) + bin);
    acc_commit(wide);
  }
  void acc_commit(int64_t wide) {
    uint32_t res = uint32_t(wide);
    if (wide > INT32_MAX || wide < INT32_MIN) {
      setf(st0::V, true);
      if (ovm()) res = wide > 0 ? 0x7FFFFFFFu : 0x80000000u;
      else set_ovc(ovc() + (wide > 0 ? 1 : -1));
    }
    r.acc = res;
    nz32(res);
  }
  // Unsigned 32-bit add/sub with OVCU counting (ADDUL, SUBUL, IMPYAL, ...).
  void add_u32(uint32_t& dst, uint32_t b) {
    const uint32_t a = dst;
    const uint64_t uw = uint64_t(a) + b;
    const int64_t sw = int64_t(int32_t(a)) + int32_t(b);
    dst = uint32_t(uw);
    const bool carry = uw >> 32;
    setf(st0::C, carry);
    if (sw > INT32_MAX || sw < INT32_MIN) setf(st0::V, true);
    if (carry) set_ovc(ovc() + 1);
    nz32(dst);
  }
  void sub_u32(uint32_t& dst, uint32_t b) {
    const uint32_t a = dst;
    const bool borrow = a < b;
    const int64_t sw = int64_t(int32_t(a)) - int32_t(b);
    dst = a - b;
    setf(st0::C, !borrow);
    if (sw > INT32_MAX || sw < INT32_MIN) setf(st0::V, true);
    if (borrow) set_ovc(ovc() - 1);
    nz32(dst);
  }
  uint16_t add16(uint16_t a, uint16_t b) {
    const uint32_t uw = uint32_t(a) + b;
    const int32_t sw = int32_t(int16_t(a)) + int16_t(b);
    setf(st0::C, uw >> 16);
    if (sw > 32767 || sw < -32768) setf(st0::V, true);
    const uint16_t res = uint16_t(uw);
    nz16(res);
    return res;
  }
  uint16_t sub16(uint16_t a, uint16_t b) {
    const int32_t sw = int32_t(int16_t(a)) - int16_t(b);
    setf(st0::C, a >= b);
    if (sw > 32767 || sw < -32768) setf(st0::V, true);
    const uint16_t res = uint16_t(a - b);
    nz16(res);
    return res;
  }
  void cmp16(uint16_t a, uint16_t b) {
    setf(st0::N, int16_t(a) < int16_t(b));
    setf(st0::Z, a == b);
    setf(st0::C, a >= b);
  }
  void cmp32(uint32_t a, uint32_t b) {
    setf(st0::N, int32_t(a) < int32_t(b));
    setf(st0::Z, a == b);
    setf(st0::C, a >= b);
  }
  uint32_t ext16(uint16_t v) const { return sxm() ? uint32_t(int32_t(int16_t(v))) : v; }

  // 64-bit ACC:P helpers
  uint64_t accp() const { return (uint64_t(r.acc) << 32) | r.p; }
  void set_accp(uint64_t v) { r.acc = uint32_t(v >> 32); r.p = uint32_t(v); }

  // ------------------------------------------------------------ flow helpers
  void branch_rel(int32_t off) { r.pc = (pc + uint32_t(off)) & kAddrMask; cyc = 4; }
  void jump(uint32_t t) { r.pc = t & kAddrMask; cyc = 4; }
  uint32_t ret_addr() const { return (pc + d.len) & kAddrMask; }

  // Program address of a 'P' (pma) instruction inside RPT.
  uint32_t pma_rep(uint32_t base) const { return (base + (c.in_repeat_ ? c.repeat_index_ : 0)) & kAddrMask; }

  void setc_clrc(uint8_t bits, bool set) {
    auto m0 = [&](uint16_t b) { if (set) r.st0 |= b; else r.st0 &= uint16_t(~b); };
    auto m1 = [&](uint16_t b) { if (set) r.st1 |= b; else r.st1 &= uint16_t(~b); };
    if (bits & 0x01) m0(st0::SXM);
    if (bits & 0x02) m0(st0::OVM);
    if (bits & 0x04) m0(st0::TC);
    if (bits & 0x08) m0(st0::C);
    if (bits & 0x10) m1(st1::INTM);
    if (bits & 0x20) m1(st1::DBGM);
    if (bits & 0x40) m1(st1::PAGE0);
    if (bits & 0x80) m1(st1::VMAP);
  }

  unsigned run();
  unsigned fpu();
  unsigned fpu64();
};

unsigned Exec::run() {
  switch (d.op) {
    // -------------------------------------------------- traps and control
    case OP_ITRAP0:
    case OP_ITRAP1: {
      c.emit("cpu_illegal", {{"opcode", d.op == OP_ITRAP0 ? "0x0000" : "0xffff"}});
      r.pc = pc;
      c.take_interrupt(VEC_ILLEGAL, false);
      return 9;
    }
    case OP_ABORTI: r.st1 &= uint16_t(~st1::DBGM); return 2;
    case OP_TRAP: c.take_interrupt(d.imm & 31, false); return 8;
    case OP_INTR: {
      const unsigned k = d.imm & 15;
      const unsigned vec = k < 14 ? unsigned(VEC_INT1) + k : (k == 14 ? unsigned(VEC_DLOGINT) : unsigned(VEC_RTOSINT));
      c.take_interrupt(vec, true);
      return 8;
    }
    case OP_INTR_NMI: c.take_interrupt(VEC_NMI, false); return 8;
    case OP_INTR_EMUINT: c.take_interrupt(VEC_EMUINT, false); return 8;
    case OP_IRET: {
      r.pc = c.pop32() & kAddrMask;
      const uint32_t ier = c.pop32();
      r.ier = uint16_t(ier);
      r.dbgstat = uint16_t(ier >> 16);
      const uint32_t dpst1 = c.pop32();
      r.st1 = uint16_t(dpst1);
      r.dp = uint16_t(dpst1 >> 16);
      const uint32_t ar10 = c.pop32();
      set_ar16(0, uint16_t(ar10));
      set_ar16(1, uint16_t(ar10 >> 16));
      r.p = c.pop32();
      r.acc = c.pop32();
      const uint32_t tst0 = c.pop32();
      r.st0 = uint16_t(tst0);
      set_t(uint16_t(tst0 >> 16));
      r.sp = uint16_t(r.sp - 1);
      if (!c.rptb_stack_.empty()) {   // repeat block of the interrupted code (RB.RAS -> RA)
        const auto& b = c.rptb_stack_.back();
        c.rptb_start_ = b.start; c.rptb_end_ = b.end; c.rptb_count_ = b.count; c.rptb_active_ = b.active;
        c.rptb_stack_.pop_back();
      }
      return 7;
    }
    case OP_IDLE:
      r.st1 |= st1::IDLESTAT;
      c.stop_ = StopReason::Idle;
      return 5;
    case OP_ESTOP0:
    case OP_ESTOP1:
      c.emit("cpu_estop", {{"which", d.op == OP_ESTOP0 ? "ESTOP0" : "ESTOP1"}});
      if (c.estop_) c.estop_(c);
      return 1;
    case OP_EALLOW: r.st1 |= st1::EALLOW; return 1;
    case OP_EDIS: r.st1 &= uint16_t(~st1::EALLOW); return 1;
    case OP_IACK_IMM: c.emit("cpu_iack", {{"value", std::to_string(d.imm)}}); return 1;
    case OP_SETC_MODE: setc_clrc(uint8_t(d.imm), true); return (d.imm & 0x10) ? 2 : 1;
    case OP_CLRC_MODE: setc_clrc(uint8_t(d.imm), false); return (d.imm & 0x10) ? 2 : 1;
    case OP_SETC_OBJMODE: r.st1 |= st1::OBJMODE; return 1;
    case OP_CLRC_OBJMODE:
      r.st1 &= uint16_t(~st1::OBJMODE);
      unsupported("OBJMODE=0 (C27x object mode) is not modelled");
      return 1;
    case OP_SETC_M0M1MAP: r.st1 |= st1::M0M1MAP; return 1;
    case OP_CLRC_M0M1MAP: r.st1 &= uint16_t(~st1::M0M1MAP); return 1;
    case OP_SETC_AMODE: r.st1 |= st1::AMODE; return 1;
    case OP_CLRC_AMODE: r.st1 &= uint16_t(~st1::AMODE); return 1;
    case OP_SETC_XF: r.st1 |= st1::XF; return 1;
    case OP_CLRC_XF: r.st1 &= uint16_t(~st1::XF); return 1;
    case OP_CLRC_OVC: set_ovc(0); return 1;
    case OP_SPM: r.st0 = uint16_t((r.st0 & ~(7u << st0::PM_SHIFT)) | ((d.shift & 7u) << st0::PM_SHIFT)); return 1;
    case OP_ASP:
      if (r.sp & 1) { r.sp = uint16_t(r.sp + 1); r.st1 |= st1::SPA; }
      else r.st1 &= uint16_t(~st1::SPA);
      return 1;
    case OP_NASP:
      if (r.st1 & st1::SPA) { r.sp = uint16_t(r.sp - 1); r.st1 &= uint16_t(~st1::SPA); }
      return 1;
    case OP_RPT_IMM: c.rptc_ = d.imm & 0xFF; c.rpt_pending_ = true; return 1;
    case OP_RPT_LOC: { Ea e = L16(); c.rptc_ = rd16(e); c.rpt_pending_ = true; return 4; }
    case OP_NOP_LOC: if (d.loc != 0x00) (void)L16(); return 1;   // NOP *ind updates pointers
    case OP_CMPR_0: case OP_CMPR_1: case OP_CMPR_2: case OP_CMPR_3: {
      const uint16_t a = r.ar(0), b = r.ar(arp());
      bool t = false;
      if (d.op == OP_CMPR_0) t = b == a;
      else if (d.op == OP_CMPR_1) t = b < a;
      else if (d.op == OP_CMPR_2) t = b > a;
      else t = b != a;
      setf(st0::TC, t);
      return 1;
    }

    // -------------------------------------------------- branches, calls
    case OP_B: case OP_BF: if (cond(d.cond)) branch_rel(sx16(d.imm)); else cyc = d.op == OP_BF ? 4 : 4; return cyc;
    case OP_SB: if (cond(d.cond)) branch_rel(sx8(d.imm)); return cyc;
    case OP_SBF_EQ: if (fl(st0::Z)) branch_rel(sx8(d.imm)); return 4;
    case OP_SBF_NEQ: if (!fl(st0::Z)) branch_rel(sx8(d.imm)); return 4;
    case OP_SBF_TC: if (fl(st0::TC)) branch_rel(sx8(d.imm)); return 4;
    case OP_SBF_NTC: if (!fl(st0::TC)) branch_rel(sx8(d.imm)); return 4;
    case OP_BANZ: {
      const uint16_t v = r.ar(d.n);
      set_ar16(d.n, uint16_t(v - 1));
      if (v != 0) branch_rel(sx16(d.imm));
      return 4;
    }
    case OP_BAR: {
      const bool eq = r.ar(d.n) == r.ar(d.m);
      if (d.ax ? !eq : eq) branch_rel(sx16(d.imm));
      return 4;
    }
    case OP_LB: jump(d.imm); return 4;
    case OP_LB_XAR7: jump(xar(7)); return 4;
    case OP_LC: c.push32(ret_addr()); jump(d.imm); return 4;
    case OP_LC_XAR7: c.push32(ret_addr()); jump(xar(7)); return 4;
    case OP_FFC: xar(7) = ret_addr(); jump(d.imm); return 4;
    case OP_LCR: c.push32(r.rpc); r.rpc = ret_addr(); jump(d.imm); return 4;
    case OP_LCR_XARN: c.push32(r.rpc); r.rpc = ret_addr(); jump(xar(d.n)); return 4;
    case OP_LRET: jump(c.pop32()); return 4;
    case OP_LRETE: jump(c.pop32()); r.st1 &= uint16_t(~st1::INTM); return 4;
    case OP_LRETR: { const uint32_t t = r.rpc; r.rpc = c.pop32() & kAddrMask; jump(t); return 4; }
    case OP_LOOPZ: case OP_LOOPNZ: {
      Ea e = L16();
      const uint16_t m = uint16_t(rd16(e) & d.imm);
      setf(st0::N, m & 0x8000);
      setf(st0::Z, m == 0);
      const bool again = (d.op == OP_LOOPZ) ? (m == 0) : (m != 0);
      if (again) { r.st1 |= st1::LOOP; r.pc = pc; }
      else r.st1 &= uint16_t(~st1::LOOP);
      return 5;
    }
    // C2xLP compatible program-page 0x3F flow (XB/XCALL/XRETC/XBANZ)
    case OP_XB_AL: jump(0x3F0000u | r.al()); return 4;
    case OP_XCALL_AL: c.push16(uint16_t(ret_addr())); jump(0x3F0000u | r.al()); return 4;
    case OP_XB_PMA_COND: if (cond(d.cond)) jump(0x3F0000u | d.imm); return 4;
    case OP_XCALL_PMA_COND:
      if (cond(d.cond)) { c.push16(uint16_t(ret_addr())); jump(0x3F0000u | d.imm); }
      return 4;
    case OP_XRETC:
      if (cond(d.cond)) jump(0x3F0000u | c.pop16());
      return 4;
    case OP_XB_PMA_ARP: set_arp(d.n); jump(0x3F0000u | d.imm); return 4;
    case OP_XCALL_PMA_ARP: set_arp(d.n); c.push16(uint16_t(ret_addr())); jump(0x3F0000u | d.imm); return 4;
    case OP_XBANZ: case OP_XBANZ_INC: case OP_XBANZ_DEC: case OP_XBANZ_INC0: case OP_XBANZ_DEC0:
    case OP_XBANZ_ARP: case OP_XBANZ_INC_ARP: case OP_XBANZ_DEC_ARP: case OP_XBANZ_INC0_ARP: case OP_XBANZ_DEC0_ARP: {
      const unsigned p = arp();
      const bool nz = r.ar(p) != 0;
      switch (d.op) {
        case OP_XBANZ_INC: case OP_XBANZ_INC_ARP: xar(p) += 1; break;
        case OP_XBANZ_DEC: case OP_XBANZ_DEC_ARP: xar(p) -= 1; break;
        case OP_XBANZ_INC0: case OP_XBANZ_INC0_ARP: xar(p) += r.ar(0); break;
        case OP_XBANZ_DEC0: case OP_XBANZ_DEC0_ARP: xar(p) -= r.ar(0); break;
        default: break;
      }
      if (d.op >= OP_XBANZ_ARP && d.op <= OP_XBANZ_DEC0_ARP) set_arp(d.n);
      if (nz) jump(0x3F0000u | d.imm);
      return 4;
    }

    // -------------------------------------------------- stack
    case OP_PUSH_LOC: { Ea e = L16(); c.push16(rd16(e)); return 2; }
    case OP_POP_LOC: { const uint16_t v = c.pop16(); Ea e = L16(); wr16(e, v); return 2; }
    case OP_PUSH_ST0: c.push16(r.st0); return 1;
    case OP_PUSH_ST1: c.push16(r.st1); return 1;
    case OP_PUSH_DP: c.push16(r.dp); return 1;
    case OP_PUSH_IFR: c.push16(r.ifr); return 1;
    case OP_PUSH_DBGIER: c.push16(r.dbgier); return 1;
    case OP_PUSH_T_ST0: c.push32((uint32_t(r.t()) << 16) | r.st0); return 1;
    case OP_PUSH_DP_ST1: c.push32((uint32_t(r.dp) << 16) | r.st1); return 1;
    case OP_PUSH_AR1_AR0: c.push32((uint32_t(r.ar(1)) << 16) | r.ar(0)); return 1;
    case OP_PUSH_AR3_AR2: c.push32((uint32_t(r.ar(3)) << 16) | r.ar(2)); return 1;
    case OP_PUSH_AR5_AR4: c.push32((uint32_t(r.ar(5)) << 16) | r.ar(4)); return 1;
    case OP_PUSH_AR1H_AR0H: c.push32((r.xar[1] & 0xFFFF0000u) | (r.xar[0] >> 16)); return 1;
    case OP_PUSH_P: c.push32(r.p); return 1;
    case OP_PUSH_RPC: c.push32(r.rpc); return 1;
    case OP_POP_ST0: r.st0 = c.pop16(); return 1;
    case OP_POP_ST1: r.st1 = c.pop16(); return 5;
    case OP_POP_DP: r.dp = c.pop16(); return 1;
    case OP_POP_IFR: r.ifr = c.pop16(); return 5;
    case OP_POP_DBGIER: r.dbgier = c.pop16(); return 5;
    case OP_POP_T_ST0: { const uint32_t v = c.pop32(); r.st0 = uint16_t(v); set_t(uint16_t(v >> 16)); return 1; }
    case OP_POP_DP_ST1: { const uint32_t v = c.pop32(); r.st1 = uint16_t(v); r.dp = uint16_t(v >> 16); return 5; }
    case OP_POP_AR1_AR0: { const uint32_t v = c.pop32(); set_ar16(0, uint16_t(v)); set_ar16(1, uint16_t(v >> 16)); return 1; }
    case OP_POP_AR3_AR2: { const uint32_t v = c.pop32(); set_ar16(2, uint16_t(v)); set_ar16(3, uint16_t(v >> 16)); return 1; }
    case OP_POP_AR5_AR4: { const uint32_t v = c.pop32(); set_ar16(4, uint16_t(v)); set_ar16(5, uint16_t(v >> 16)); return 1; }
    case OP_POP_AR1H_AR0H: {
      const uint32_t v = c.pop32();
      r.xar[0] = (r.xar[0] & 0xFFFFu) | (v << 16);
      r.xar[1] = (r.xar[1] & 0xFFFFu) | (v & 0xFFFF0000u);
      return 1;
    }
    case OP_POP_P: r.p = c.pop32(); return 1;
    case OP_POP_RPC: r.rpc = c.pop32() & kAddrMask; return 1;

    // -------------------------------------------------- interrupt registers
    case OP_MOV_LOC_IER: { Ea e = L16(); wr16(e, r.ier); return 1; }
    case OP_MOV_IER_LOC: { Ea e = L16(); r.ier = rd16(e); return 5; }
    case OP_AND_IER_IMM: r.ier &= uint16_t(d.imm); return 2;
    case OP_OR_IER_IMM: r.ier |= uint16_t(d.imm); return 2;
    case OP_AND_IFR_IMM: r.ifr &= uint16_t(d.imm); return 2;
    case OP_OR_IFR_IMM: r.ifr |= uint16_t(d.imm); return 2;

    // -------------------------------------------------- DP / SP / XARn immediates
    case OP_MOV_DP_IMM: r.dp = uint16_t((r.dp & 0xFC00) | (d.imm & 0x3FF)); return 1;
    case OP_MOVZ_DP_IMM: r.dp = uint16_t(d.imm & 0x3FF); return 1;
    case OP_MOVW_DP_IMM: r.dp = uint16_t(d.imm); return 1;
    case OP_ADDB_SP_IMM: r.sp = uint16_t(r.sp + d.imm); return 1;
    case OP_SUBB_SP_IMM: r.sp = uint16_t(r.sp - d.imm); return 1;
    case OP_ADDB_XARN_IMM: xar(d.n) += d.imm; return 1;
    case OP_SUBB_XARN_IMM: xar(d.n) -= d.imm; return 1;
    case OP_ADRK_IMM: xar(arp()) += d.imm; return 1;
    case OP_SBRK_IMM: xar(arp()) -= d.imm; return 1;
    case OP_MOVB_XARN_IMM:
      if (d.n > 5) unsupported("MOVB XARn n>5");
      xar(d.n) = d.imm & 0xFF; return 1;
    case OP_MOVB_AR67_IMM: set_ar16(6 + d.ax, uint16_t(d.imm & 0xFF)); return 1;
    case OP_MOVB_XAR6_IMM: xar(6) = d.imm & 0xFF; return 1;
    case OP_MOVB_XAR7_IMM: xar(7) = d.imm & 0xFF; return 1;
    case OP_MOVL_XAR0123_IMM: xar(d.n) = d.imm & kAddrMask; return 1;
    case OP_MOVL_XAR45_IMM: xar(4 + d.n) = d.imm & kAddrMask; return 1;
    case OP_MOVL_XAR6_IMM: xar(6) = d.imm & kAddrMask; return 1;
    case OP_MOVL_XAR7_IMM: xar(7) = d.imm & kAddrMask; return 1;
    case OP_MOV_XARN_PC: xar(d.n) = pc; return 1;
    case OP_MOVZ_ARN_LOC: { Ea e = L16(); xar(d.n) = rd16(e); return 1; }
    case OP_MOVZ_AR6_LOC: { Ea e = L16(); xar(6) = rd16(e); return 1; }
    case OP_MOVZ_AR7_LOC: { Ea e = L16(); xar(7) = rd16(e); return 1; }
    case OP_MOV_AR67_LOC: { Ea e = L16(); set_ar16(6 + d.ax, rd16(e)); return 1; }
    case OP_MOV_LOC_ARN: { Ea e = L16(); const uint16_t v = r.ar(d.n); wr16(e, v); if (is_ax(e)) nz16(v); return 1; }

    // -------------------------------------------------- 32-bit moves
    case OP_MOVL_XAR0_LOC: { Ea e = L32(); xar(0) = rd32(e); return 1; }
    case OP_MOVL_XAR1_LOC: { Ea e = L32(); xar(1) = rd32(e); return 1; }
    case OP_MOVL_XAR2_LOC: { Ea e = L32(); xar(2) = rd32(e); return 1; }
    case OP_MOVL_XAR3_LOC: { Ea e = L32(); xar(3) = rd32(e); return 1; }
    case OP_MOVL_XAR4_LOC: { Ea e = L32(); xar(4) = rd32(e); return 1; }
    case OP_MOVL_XAR5_LOC: { Ea e = L32(); xar(5) = rd32(e); return 1; }
    case OP_MOVL_XAR6_LOC: { Ea e = L32(); xar(6) = rd32(e); return 1; }
    case OP_MOVL_XAR7_LOC: { Ea e = L32(); xar(7) = rd32(e); return 1; }
    case OP_MOVL_LOC_XAR0: { const uint32_t v = xar(0); Ea e = L32(); wr32(e, v); if (is_acc(e)) nz32(v); return 1; }
    case OP_MOVL_LOC_XAR1: { const uint32_t v = xar(1); Ea e = L32(); wr32(e, v); if (is_acc(e)) nz32(v); return 1; }
    case OP_MOVL_LOC_XAR2: { const uint32_t v = xar(2); Ea e = L32(); wr32(e, v); if (is_acc(e)) nz32(v); return 1; }
    case OP_MOVL_LOC_XAR3: { const uint32_t v = xar(3); Ea e = L32(); wr32(e, v); if (is_acc(e)) nz32(v); return 1; }
    case OP_MOVL_LOC_XAR4: { const uint32_t v = xar(4); Ea e = L32(); wr32(e, v); if (is_acc(e)) nz32(v); return 1; }
    case OP_MOVL_LOC_XAR5: { const uint32_t v = xar(5); Ea e = L32(); wr32(e, v); if (is_acc(e)) nz32(v); return 1; }
    case OP_MOVL_LOC_XAR6: { const uint32_t v = xar(6); Ea e = L32(); wr32(e, v); if (is_acc(e)) nz32(v); return 1; }
    case OP_MOVL_LOC_XAR7: { const uint32_t v = xar(7); Ea e = L32(); wr32(e, v); if (is_acc(e)) nz32(v); return 1; }
    case OP_MOVL_ABS16_LOC: { Ea e = L32(); c.write32(d.imm & 0xFFFE, rd32(e)); return 1; }
    case OP_MOVL_LOC_ABS16: { const uint32_t v = c.read32(d.imm & 0xFFFE); Ea e = L32(); wr32(e, v); if (is_acc(e)) nz32(v); return 1; }
    case OP_MOVL_ACC_LOC: { Ea e = L32(); r.acc = rd32(e); nz32(r.acc); return 1; }
    case OP_MOVL_LOC_ACC: { const uint32_t v = r.acc; Ea e = L32(); wr32(e, v); if (is_acc(e)) nz32(v); return 1; }
    case OP_MOVL_LOC_ACC_COND: { Ea e = L32(); if (cond(d.cond)) wr32(e, r.acc); return 1; }
    case OP_MOVL_P_LOC: { Ea e = L32(); r.p = rd32(e); return 1; }
    case OP_MOVL_LOC_P: { const uint32_t v = r.p; Ea e = L32(); wr32(e, v); if (is_acc(e)) nz32(v); return 1; }
    case OP_MOVL_XT_LOC: { Ea e = L32(); r.xt = rd32(e); return 1; }
    case OP_MOVL_LOC_XT: { const uint32_t v = r.xt; Ea e = L32(); wr32(e, v); if (is_acc(e)) nz32(v); return 1; }
    case OP_MOVL_P_ACC: r.p = r.acc; return 1;
    case OP_MOVDL_XT_LOC: {
      Ea e = L32();
      r.xt = rd32(e);
      if (e.kind == EA_MEM) c.write32(e.addr + 2, r.xt);
      return 1;
    }

    // -------------------------------------------------- ACC loads
    case OP_MOV_ACC_IMM_S: r.acc = ext16(uint16_t(d.imm)) << d.shift; nz32(r.acc); return 1;
    case OP_MOV_ACC_LOC: { Ea e = L16(); r.acc = ext16(rd16(e)); nz32(r.acc); return 1; }
    case OP_MOV_ACC_LOC_S: { Ea e = L16(); r.acc = ext16(rd16(e)) << d.shift; nz32(r.acc); return 1; }
    case OP_MOV_ACC_LOC_16: { Ea e = L16(); r.acc = uint32_t(rd16(e)) << 16; nz32(r.acc); return 1; }
    case OP_MOV_ACC_LOC_T: { Ea e = L16(); r.acc = ext16(rd16(e)) << (r.t() & 15); nz32(r.acc); return 1; }
    case OP_MOVU_ACC_LOC: { Ea e = L16(); r.acc = rd16(e); nz32(r.acc); return 1; }
    case OP_MOVB_ACC_IMM: r.acc = d.imm & 0xFF; nz32(r.acc); return 1;
    case OP_ZALR_ACC_LOC: { Ea e = L16(); r.acc = (uint32_t(rd16(e)) << 16) | 0x8000u; nz32(r.acc); return 1; }
    case OP_ZAPA: r.acc = 0; r.p = 0; set_ovc(0); setf(st0::N, false); setf(st0::Z, true); return 1;

    // -------------------------------------------------- 16-bit moves
    case OP_MOV_AX_LOC: { Ea e = L16(); const uint16_t v = rd16(e); set_ax(v); nz16(v); return 1; }
    case OP_MOV_LOC_AX: { const uint16_t v = ax(); Ea e = L16(); wr16(e, v); if (is_ax(e)) nz16(v); return 1; }
    case OP_MOV_LOC_AX_COND: { Ea e = L16(); if (cond(d.cond)) wr16(e, ax()); return 1; }
    case OP_MOV_LOC_IMM: { Ea e = L16(); wr16(e, uint16_t(d.imm)); if (is_ax(e)) nz16(uint16_t(d.imm)); return 1; }
    case OP_MOV_LOC_0: { Ea e = L16(); wr16(e, 0); if (is_ax(e)) nz16(0); return 1; }
    case OP_MOVB_AX_IMM: set_ax(uint16_t(d.imm & 0xFF)); nz16(uint16_t(d.imm & 0xFF)); return 1;
    case OP_MOVB_LOC_IMM_COND: { Ea e = L16(); if (cond(d.cond)) wr16(e, uint16_t(d.imm & 0xFF)); return 1; }
    case OP_MOVB_AX_LSB_LOC: { Ea e = L16(); const uint16_t v = rd_byte(e); set_ax(v); setf(st0::N, false); setf(st0::Z, v == 0); return 1; }
    case OP_MOVB_AX_MSB_LOC: {
      Ea e = L16();
      const uint16_t v = uint16_t((ax() & 0x00FF) | (uint16_t(rd_byte(e)) << 8));
      set_ax(v); nz16(v); return 1;
    }
    case OP_MOVB_LOC_AX_LSB: { const uint8_t b = uint8_t(ax()); Ea e = L16(); wr_byte(e, b); return 1; }
    case OP_MOVB_LOC_AX_MSB: { const uint8_t b = uint8_t(ax() >> 8); Ea e = L16(); wr_byte(e, b); return 1; }
    case OP_MOV_LOC_ACC_1: { const uint16_t v = uint16_t(r.acc << 1); Ea e = L16(); wr16(e, v); if (is_ax(e)) nz16(v); return 1; }
    case OP_MOVH_LOC_ACC_1: { const uint16_t v = uint16_t((r.acc << 1) >> 16); Ea e = L16(); wr16(e, v); if (is_ax(e)) nz16(v); return 1; }
    case OP_MOV_LOC_ACC_S: { const uint16_t v = uint16_t(r.acc << (d.shift + 1)); Ea e = L16(); wr16(e, v); if (is_ax(e)) nz16(v); return 1; }
    case OP_MOVH_LOC_ACC_S: { const uint16_t v = uint16_t((r.acc << (d.shift + 1)) >> 16); Ea e = L16(); wr16(e, v); if (is_ax(e)) nz16(v); return 1; }
    case OP_MOV_LOC_P: { const uint16_t v = uint16_t(pshift(r.p)); Ea e = L16(); wr16(e, v); if (is_ax(e)) nz16(v); return 1; }
    case OP_MOVH_LOC_P: { const uint16_t v = uint16_t(pshift(r.p) >> 16); Ea e = L16(); wr16(e, v); if (is_ax(e)) nz16(v); return 1; }
    case OP_MOV_LOC_T: { const uint16_t v = r.t(); Ea e = L16(); wr16(e, v); if (is_ax(e)) nz16(v); return 1; }
    case OP_MOV_T_LOC: { Ea e = L16(); set_t(rd16(e)); return 1; }
    case OP_MOV_PH_LOC: { Ea e = L16(); r.p = (r.p & 0xFFFFu) | (uint32_t(rd16(e)) << 16); return 1; }
    case OP_MOV_PL_LOC: { Ea e = L16(); r.p = (r.p & 0xFFFF0000u) | rd16(e); return 1; }
    case OP_MOV_TL_0: r.xt &= 0xFFFF0000u; return 1;
    case OP_MOVX_TL_LOC: { Ea e = L16(); r.xt = uint32_t(int32_t(int16_t(rd16(e)))); return 1; }
    case OP_MOV_PM_AX: r.st0 = uint16_t((r.st0 & ~(7u << st0::PM_SHIFT)) | ((ax() & 7u) << st0::PM_SHIFT)); return 1;
    case OP_MOV_OVC_LOC: { Ea e = L16(); set_ovc(rd16(e) >> 10); return 1; }
    case OP_MOVU_OVC_LOC: { Ea e = L16(); set_ovc(rd16(e) & 0x3F); return 1; }
    case OP_MOV_LOC_OVC: { Ea e = L16(); wr16(e, uint16_t(r.st0 & 0xFC00)); return 1; }
    case OP_MOVU_LOC_OVC: { Ea e = L16(); wr16(e, uint16_t(r.st0 >> 10)); return 1; }
    case OP_MOV_PMA_LOC: { Ea e = L16(); c.write16(pma_rep(d.imm & 0xFFFF), rd16(e)); return 2; }
    case OP_MOV_LOC_PMA: { const uint16_t v = c.read16(pma_rep(d.imm & 0xFFFF)); Ea e = L16(); wr16(e, v); return 2; }
    case OP_PREAD_LOC_XAR7: { const uint16_t v = c.read16(pma_rep(xar(7))); Ea e = L16(); wr16(e, v); return 2; }
    case OP_PWRITE_XAR7_LOC: { Ea e = L16(); c.write16(pma_rep(xar(7)), rd16(e)); return 2; }
    case OP_XPREAD_LOC_PMA: { const uint16_t v = c.read16(pma_rep(0x3F0000u | (d.imm & 0xFFFF))); Ea e = L16(); wr16(e, v); return 2; }
    case OP_XPREAD_LOC_AL: { const uint16_t v = c.read16(pma_rep(0x3F0000u | r.al())); Ea e = L16(); wr16(e, v); return 2; }
    case OP_XPWRITE_AL_LOC: { Ea e = L16(); c.write16(pma_rep(0x3F0000u | r.al()), rd16(e)); return 2; }
    case OP_DMOV_LOC: {
      Ea e = L16();
      if (e.kind == EA_MEM) c.write16(e.addr + 1, c.read16(e.addr));
      else unsupported("DMOV with register operand");
      return 1;
    }
    case OP_IN_LOC_PA: { unsupported("IN (I/O space not present on F2837x)"); Ea e = L16(); wr16(e, 0); return 2; }
    case OP_OUT_PA_LOC: case OP_UOUT_PA_LOC: { unsupported("OUT/UOUT (I/O space not present on F2837x)"); (void)L16(); return 2; }

    // -------------------------------------------------- ACC arithmetic
    case OP_ADD_ACC_LOC: { Ea e = L16(); acc_add(ext16(rd16(e))); return 1; }
    case OP_ADD_ACC_LOC_S: { Ea e = L16(); acc_add(ext16(rd16(e)) << d.shift); return 1; }
    case OP_ADD_ACC_LOC_16: { Ea e = L16(); acc_add(uint32_t(rd16(e)) << 16); return 1; }
    case OP_ADD_ACC_LOC_T: { Ea e = L16(); acc_add(ext16(rd16(e)) << (r.t() & 15)); return 1; }
    case OP_ADD_ACC_IMM_S: acc_add(ext16(uint16_t(d.imm)) << d.shift); return 1;
    case OP_ADDB_ACC_IMM: acc_add(d.imm & 0xFF); return 1;
    case OP_ADDCU_ACC_LOC: { Ea e = L16(); acc_add(rd16(e), fl(st0::C)); return 1; }
    case OP_ADDU_ACC_LOC: { Ea e = L16(); acc_add(rd16(e)); return 1; }
    case OP_ADDL_ACC_LOC: { Ea e = L32(); acc_add(rd32(e)); return 1; }
    case OP_ADDCL_ACC_LOC: { Ea e = L32(); acc_add(rd32(e), fl(st0::C)); return 1; }
    case OP_ADDUL_ACC_LOC: { Ea e = L32(); const uint32_t v = rd32(e); add_u32(r.acc, v); return 1; }
    case OP_ADDUL_P_LOC: { Ea e = L32(); const uint32_t v = rd32(e); add_u32(r.p, v); return 1; }
    case OP_ADDL_LOC_ACC: {
      Ea e = L32();
      const uint32_t a = rd32(e), b = r.acc;
      const uint32_t save = r.acc;
      r.acc = a;
      acc_add(b);
      const uint32_t res = r.acc;
      r.acc = save;
      wr32(e, res);
      return 1;
    }
    case OP_SUB_ACC_LOC: { Ea e = L16(); acc_sub(ext16(rd16(e))); return 1; }
    case OP_SUB_ACC_LOC_S: { Ea e = L16(); acc_sub(ext16(rd16(e)) << d.shift); return 1; }
    case OP_SUB_ACC_LOC_16: { Ea e = L16(); acc_sub(uint32_t(rd16(e)) << 16); return 1; }
    case OP_SUB_ACC_LOC_T: { Ea e = L16(); acc_sub(ext16(rd16(e)) << (r.t() & 15)); return 1; }
    case OP_SUB_ACC_IMM_S: acc_sub(ext16(uint16_t(d.imm)) << d.shift); return 1;
    case OP_SUBB_ACC_IMM: acc_sub(d.imm & 0xFF); return 1;
    case OP_SBBU_ACC_LOC: { Ea e = L16(); acc_sub(rd16(e), !fl(st0::C)); return 1; }
    case OP_SUBU_ACC_LOC: { Ea e = L16(); acc_sub(rd16(e)); return 1; }
    case OP_SUBL_ACC_LOC: { Ea e = L32(); acc_sub(rd32(e)); return 1; }
    case OP_SUBBL_ACC_LOC: { Ea e = L32(); acc_sub(rd32(e), !fl(st0::C)); return 1; }
    case OP_SUBUL_ACC_LOC: { Ea e = L32(); const uint32_t v = rd32(e); sub_u32(r.acc, v); return 1; }
    case OP_SUBUL_P_LOC: { Ea e = L32(); const uint32_t v = rd32(e); sub_u32(r.p, v); return 1; }
    case OP_SUBL_LOC_ACC: case OP_SUBRL_LOC_ACC: {
      Ea e = L32();
      const uint32_t m = rd32(e), save = r.acc;
      uint32_t res;
      if (d.op == OP_SUBL_LOC_ACC) { r.acc = m; acc_sub(save); }      // [loc32] = [loc32] - ACC
      else { r.acc = save; acc_sub(m); }                              // [loc32] = ACC - [loc32]
      res = r.acc;
      r.acc = save;
      wr32(e, res);
      return 1;
    }
    case OP_SUBCU_ACC_LOC: {
      Ea e = L16();
      const uint16_t div = rd16(e);
      const uint32_t old = r.acc;
      const uint32_t sh = old << 1;
      const uint32_t sub = uint32_t(div) << 16;
      const bool nb = (old >> 31) || sh >= sub;
      setf(st0::C, nb);
      r.acc = nb ? (sh - sub) + 1 : sh;
      nz32(r.acc);
      return 1;
    }
    case OP_SUBCUL_ACC_LOC: {
      Ea e = L32();
      const uint32_t div = rd32(e);
      const uint32_t oa = r.acc, op = r.p;
      const uint32_t sh = (oa << 1) | (op >> 31);
      const bool nb = (oa >> 31) || sh >= div;
      setf(st0::C, nb);
      r.acc = nb ? sh - div : sh;
      r.p = (op << 1) | (nb ? 1u : 0u);
      nz32(r.acc);
      return 1;
    }
    case OP_NEG_ACC: {
      const uint32_t a = r.acc;
      uint32_t v = uint32_t(-int64_t(int32_t(a)));
      if (a == 0x80000000u) { setf(st0::V, true); if (ovm()) v = 0x7FFFFFFFu; }
      r.acc = v;
      setf(st0::C, v == 0);
      nz32(v);
      return 1;
    }
    case OP_ABS_ACC: case OP_ABSTC_ACC: {
      const uint32_t a = r.acc;
      const bool neg = int32_t(a) < 0;
      uint32_t v = neg ? uint32_t(0) - a : a;
      if (a == 0x80000000u) { setf(st0::V, true); if (ovm()) v = 0x7FFFFFFFu; }
      r.acc = v;
      setf(st0::C, false);
      if (d.op == OP_ABSTC_ACC) setf(st0::TC, fl(st0::TC) != neg);
      nz32(v);
      return 1;
    }
    case OP_NEGTC_ACC: {
      if (fl(st0::TC)) {
        const uint32_t a = r.acc;
        uint32_t v = uint32_t(0) - a;
        if (a == 0x80000000u) { setf(st0::V, true); if (ovm()) v = 0x7FFFFFFFu; }
        r.acc = v;
        setf(st0::C, v == 0);
      }
      nz32(r.acc);
      return 1;
    }
    case OP_NOT_ACC: r.acc = ~r.acc; nz32(r.acc); return 1;
    case OP_SAT_ACC: {
      setf(st0::C, false);
      const int o = ovc();
      if (o == 0) setf(st0::V, false);
      else { setf(st0::V, true); r.acc = o > 0 ? 0x7FFFFFFFu : 0x80000000u; }
      set_ovc(0);
      nz32(r.acc);
      return 1;
    }
    case OP_TEST_ACC: nz32(r.acc); return 1;
    case OP_CMPL_ACC_LOC: { Ea e = L32(); cmp32(r.acc, rd32(e)); return 1; }
    case OP_CMPL_ACC_P: cmp32(r.acc, pshift(r.p)); return 1;
    case OP_MAXL_ACC_LOC: case OP_MINL_ACC_LOC: {
      Ea e = L32();
      const uint32_t v = rd32(e);
      cmp32(r.acc, v);
      const bool take = d.op == OP_MAXL_ACC_LOC ? int32_t(r.acc) < int32_t(v) : int32_t(r.acc) > int32_t(v);
      if (take) { r.acc = v; setf(st0::V, true); }
      return 1;
    }
    case OP_MAXCUL_P_LOC: case OP_MINCUL_P_LOC: {
      // 64-bit max/min helpers following a CMP64 (N,Z describe the upper half).
      Ea e = L32();
      const uint32_t v = rd32(e);
      const bool N = fl(st0::N), Z = fl(st0::Z);
      if (d.op == OP_MAXCUL_P_LOC) {
        if (N && !Z) r.p = v;
        else if (Z && r.p < v) { r.p = v; setf(st0::V, true); }
      } else {
        if (!N && !Z) r.p = v;
        else if (Z && r.p > v) { r.p = v; setf(st0::V, true); }
      }
      return 1;
    }
    case OP_CSB_ACC: {
      const uint32_t a = r.acc;
      const uint32_t x = int32_t(a) < 0 ? ~a : a;
      unsigned lz = 0;
      for (int b = 31; b >= 0 && !((x >> b) & 1); --b) ++lz;
      set_t(uint16_t(lz - 1));
      nz32(a);
      setf(st0::TC, fl(st0::N));
      return 1;
    }
    case OP_NORM_ACC_IND: case OP_NORM_ACC_INC: case OP_NORM_ACC_DEC: case OP_NORM_ACC_INC0: case OP_NORM_ACC_DEC0:
    case OP_NORM_ACC_XARN_INC: case OP_NORM_ACC_XARN_DEC: {
      const uint32_t a = r.acc;
      const bool shift = a != 0 && (((a >> 31) ^ (a >> 30)) & 1) == 0;
      if (shift) {
        r.acc = a << 1;
        setf(st0::TC, false);
        unsigned reg = (d.op == OP_NORM_ACC_XARN_INC || d.op == OP_NORM_ACC_XARN_DEC) ? d.n : arp();
        switch (d.op) {
          case OP_NORM_ACC_XARN_INC: case OP_NORM_ACC_INC: xar(reg) += 1; break;
          case OP_NORM_ACC_XARN_DEC: case OP_NORM_ACC_DEC: xar(reg) -= 1; break;
          case OP_NORM_ACC_INC0: xar(reg) += r.ar(0); break;
          case OP_NORM_ACC_DEC0: xar(reg) -= r.ar(0); break;
          default: break;
        }
      } else setf(st0::TC, true);
      nz32(r.acc);
      return 1;
    }

    // -------------------------------------------------- 16-bit arithmetic / logic
    case OP_ADD_AX_LOC: { Ea e = L16(); set_ax(add16(ax(), rd16(e))); return 1; }
    case OP_ADD_LOC_AX: { const uint16_t a = ax(); Ea e = L16(); wr16(e, add16(rd16(e), a)); return 1; }
    case OP_ADD_LOC_IMM: { Ea e = L16(); wr16(e, add16(rd16(e), uint16_t(d.imm))); return 1; }
    case OP_ADDB_AX_IMM: set_ax(add16(ax(), uint16_t(sx8(d.imm)))); return 1;
    case OP_SUB_AX_LOC: { Ea e = L16(); set_ax(sub16(ax(), rd16(e))); return 1; }
    case OP_SUB_LOC_AX: { const uint16_t a = ax(); Ea e = L16(); wr16(e, sub16(rd16(e), a)); return 1; }
    case OP_SUBR_LOC_AX: { const uint16_t a = ax(); Ea e = L16(); wr16(e, sub16(a, rd16(e))); return 1; }
    case OP_INC_LOC: { Ea e = L16(); wr16(e, add16(rd16(e), 1)); return 1; }
    case OP_DEC_LOC: { Ea e = L16(); wr16(e, sub16(rd16(e), 1)); return 1; }
    case OP_NEG_AX: {
      const uint16_t a = ax();
      const uint16_t v = uint16_t(0 - a);
      if (a == 0x8000) setf(st0::V, true);
      set_ax(v);
      setf(st0::C, v == 0);
      nz16(v);
      return 1;
    }
    case OP_NOT_AX: { const uint16_t v = uint16_t(~ax()); set_ax(v); nz16(v); return 1; }
    case OP_CMP_AX_LOC: { Ea e = L16(); cmp16(ax(), rd16(e)); return 1; }
    case OP_CMP_LOC_IMM: { Ea e = L16(); cmp16(rd16(e), uint16_t(d.imm)); return 1; }
    case OP_CMPB_AX_IMM: cmp16(ax(), uint16_t(d.imm & 0xFF)); return 1;
    case OP_MAX_AX_LOC: case OP_MIN_AX_LOC: {
      Ea e = L16();
      const uint16_t v = rd16(e), a = ax();
      cmp16(a, v);
      const bool take = d.op == OP_MAX_AX_LOC ? int16_t(a) < int16_t(v) : int16_t(a) > int16_t(v);
      if (take) { set_ax(v); setf(st0::V, true); }
      return 1;
    }
    case OP_AND_ACC_LOC: { Ea e = L16(); r.acc &= rd16(e); nz32(r.acc); return 1; }
    case OP_OR_ACC_LOC: { Ea e = L16(); r.acc |= rd16(e); nz32(r.acc); return 1; }
    case OP_XOR_ACC_LOC: { Ea e = L16(); r.acc ^= rd16(e); nz32(r.acc); return 1; }
    case OP_AND_ACC_IMM_S: r.acc &= (d.imm & 0xFFFFu) << d.shift; nz32(r.acc); return 1;
    case OP_OR_ACC_IMM_S: r.acc |= (d.imm & 0xFFFFu) << d.shift; nz32(r.acc); return 1;
    case OP_XOR_ACC_IMM_S: r.acc ^= (d.imm & 0xFFFFu) << d.shift; nz32(r.acc); return 1;
    case OP_AND_ACC_IMM_16: r.acc &= (d.imm & 0xFFFFu) << 16; nz32(r.acc); return 1;
    case OP_OR_ACC_IMM_16: r.acc |= (d.imm & 0xFFFFu) << 16; nz32(r.acc); return 1;
    case OP_XOR_ACC_IMM_16: r.acc ^= (d.imm & 0xFFFFu) << 16; nz32(r.acc); return 1;
    case OP_AND_AX_LOC: { Ea e = L16(); const uint16_t v = ax() & rd16(e); set_ax(v); nz16(v); return 1; }
    case OP_OR_AX_LOC: { Ea e = L16(); const uint16_t v = ax() | rd16(e); set_ax(v); nz16(v); return 1; }
    case OP_XOR_AX_LOC: { Ea e = L16(); const uint16_t v = ax() ^ rd16(e); set_ax(v); nz16(v); return 1; }
    case OP_AND_LOC_AX: { const uint16_t a = ax(); Ea e = L16(); const uint16_t v = rd16(e) & a; wr16(e, v); nz16(v); return 1; }
    case OP_OR_LOC_AX: { const uint16_t a = ax(); Ea e = L16(); const uint16_t v = rd16(e) | a; wr16(e, v); nz16(v); return 1; }
    case OP_XOR_LOC_AX: { const uint16_t a = ax(); Ea e = L16(); const uint16_t v = rd16(e) ^ a; wr16(e, v); nz16(v); return 1; }
    case OP_AND_LOC_IMM: { Ea e = L16(); const uint16_t v = uint16_t(rd16(e) & d.imm); wr16(e, v); nz16(v); return 1; }
    case OP_OR_LOC_IMM: { Ea e = L16(); const uint16_t v = uint16_t(rd16(e) | d.imm); wr16(e, v); nz16(v); return 1; }
    case OP_XOR_LOC_IMM: { Ea e = L16(); const uint16_t v = uint16_t(rd16(e) ^ d.imm); wr16(e, v); nz16(v); return 1; }
    case OP_AND_AX_LOC_IMM: { Ea e = L16(); const uint16_t v = uint16_t(rd16(e) & d.imm); set_ax(v); nz16(v); return 1; }
    case OP_ANDB_AX_IMM: { const uint16_t v = uint16_t(ax() & (d.imm & 0xFF)); set_ax(v); nz16(v); return 1; }
    case OP_ORB_AX_IMM: { const uint16_t v = uint16_t(ax() | (d.imm & 0xFF)); set_ax(v); nz16(v); return 1; }
    case OP_XORB_AX_IMM: { const uint16_t v = uint16_t(ax() ^ (d.imm & 0xFF)); set_ax(v); nz16(v); return 1; }
    case OP_FLIP_AX: { const uint16_t v = bitrev16(ax()); set_ax(v); nz16(v); return 1; }
    case OP_TBIT_LOC_BIT: { Ea e = L16(); setf(st0::TC, (rd16(e) >> d.shift) & 1); return 1; }
    case OP_TBIT_LOC_T: { Ea e = L16(); setf(st0::TC, (rd16(e) >> (15 - (r.t() & 15))) & 1); return 1; }
    case OP_TSET_LOC_BIT: case OP_TCLR_LOC_BIT: {
      Ea e = L16();
      uint16_t v = rd16(e);
      setf(st0::TC, (v >> d.shift) & 1);
      if (d.op == OP_TSET_LOC_BIT) v = uint16_t(v | (1u << d.shift));
      else v = uint16_t(v & ~(1u << d.shift));
      wr16(e, v);
      nz16(v);
      return 1;
    }

    // -------------------------------------------------- shifts
    case OP_LSL_ACC_IMM: {
      const unsigned s = d.shift + 1u;
      setf(st0::C, (r.acc >> (32 - s)) & 1);
      r.acc = s >= 32 ? 0 : r.acc << s;
      nz32(r.acc);
      return 1;
    }
    case OP_LSL_ACC_T: case OP_LSLL_ACC_T: {
      const unsigned s = d.op == OP_LSL_ACC_T ? (r.t() & 15) : (r.t() & 31);
      if (s == 0) setf(st0::C, false);
      else { setf(st0::C, (r.acc >> (32 - s)) & 1); r.acc <<= s; }
      nz32(r.acc);
      return 1;
    }
    case OP_SFR_ACC_IMM: case OP_SFR_ACC_T: {
      const unsigned s = d.op == OP_SFR_ACC_IMM ? d.shift + 1u : (r.t() & 15);
      if (s == 0) { setf(st0::C, false); nz32(r.acc); return 1; }
      setf(st0::C, (r.acc >> (s - 1)) & 1);
      r.acc = sxm() ? uint32_t(int32_t(r.acc) >> s) : (r.acc >> s);
      nz32(r.acc);
      return 1;
    }
    case OP_ASRL_ACC_T: case OP_LSRL_ACC_T: {
      const unsigned s = r.t() & 31;
      if (s == 0) setf(st0::C, false);
      else {
        setf(st0::C, (r.acc >> (s - 1)) & 1);
        r.acc = d.op == OP_ASRL_ACC_T ? uint32_t(int32_t(r.acc) >> s) : (r.acc >> s);
      }
      nz32(r.acc);
      return 1;
    }
    case OP_ROL_ACC: { const bool oc = fl(st0::C); setf(st0::C, r.acc >> 31); r.acc = (r.acc << 1) | (oc ? 1u : 0u); nz32(r.acc); return 1; }
    case OP_ROR_ACC: { const bool oc = fl(st0::C); setf(st0::C, r.acc & 1); r.acc = (r.acc >> 1) | (oc ? 0x80000000u : 0u); nz32(r.acc); return 1; }
    case OP_LSL_AX_IMM: case OP_LSL_AX_T: case OP_LSR_AX_IMM: case OP_LSR_AX_T: case OP_ASR_AX_IMM: case OP_ASR_AX_T: {
      const bool imm = d.op == OP_LSL_AX_IMM || d.op == OP_LSR_AX_IMM || d.op == OP_ASR_AX_IMM;
      const unsigned s = imm ? d.shift + 1u : (r.t() & 15);
      uint16_t a = ax();
      if (s == 0) { setf(st0::C, false); nz16(a); return 1; }
      if (d.op == OP_LSL_AX_IMM || d.op == OP_LSL_AX_T) {
        setf(st0::C, (uint32_t(a) >> (16 - s)) & 1);
        a = s >= 16 ? 0 : uint16_t(a << s);
      } else if (d.op == OP_LSR_AX_IMM || d.op == OP_LSR_AX_T) {
        setf(st0::C, (a >> (s - 1)) & 1);
        a = s >= 16 ? 0 : uint16_t(a >> s);
      } else {
        setf(st0::C, (int32_t(int16_t(a)) >> (s - 1)) & 1);
        a = uint16_t(int32_t(int16_t(a)) >> (s >= 16 ? 15 : s));
      }
      set_ax(a);
      nz16(a);
      return 1;
    }
    case OP_ASR64_ACCP_IMM: case OP_ASR64_ACCP_T: case OP_LSR64_ACCP_IMM: case OP_LSR64_ACCP_T:
    case OP_LSL64_ACCP_IMM: case OP_LSL64_ACCP_T: {
      const bool imm = d.op == OP_ASR64_ACCP_IMM || d.op == OP_LSR64_ACCP_IMM || d.op == OP_LSL64_ACCP_IMM;
      const unsigned s = imm ? d.shift + 1u : (r.t() & 63);
      uint64_t v = accp();
      if (s == 0) { setf(st0::C, false); nz64(v); return 1; }
      if (d.op == OP_LSL64_ACCP_IMM || d.op == OP_LSL64_ACCP_T) {
        setf(st0::C, (v >> (64 - s)) & 1);
        v = v << s;
      } else if (d.op == OP_LSR64_ACCP_IMM || d.op == OP_LSR64_ACCP_T) {
        setf(st0::C, (v >> (s - 1)) & 1);
        v = v >> s;
      } else {
        setf(st0::C, (uint64_t(int64_t(v) >> (s - 1))) & 1);
        v = uint64_t(int64_t(v) >> s);
      }
      set_accp(v);
      nz64(v);
      return 1;
    }
    case OP_NEG64_ACCP: {
      const uint64_t a = accp();
      uint64_t v = uint64_t(0) - a;
      if (a == 0x8000000000000000ull) { setf(st0::V, true); if (ovm()) v = 0x7FFFFFFFFFFFFFFFull; }
      set_accp(v);
      setf(st0::C, v == 0);
      nz64(v);
      return 1;
    }
    case OP_CMP64_ACCP: {
      setf(st0::N, ((r.acc >> 31) & 1) != (fl(st0::V) ? 1u : 0u));
      setf(st0::Z, accp() == 0);
      setf(st0::V, false);
      return 1;
    }
    case OP_SAT64_ACCP: {
      setf(st0::C, false);
      const int o = ovc();
      if (o == 0) setf(st0::V, false);
      else {
        setf(st0::V, true);
        if (o > 0) { r.acc = 0x7FFFFFFFu; r.p = 0xFFFFFFFFu; }
        else { r.acc = 0x80000000u; r.p = 0; }
      }
      set_ovc(0);
      setf(st0::N, r.acc >> 31);
      setf(st0::Z, (r.acc | r.p) == 0);
      return 1;
    }

    // -------------------------------------------------- multiply family
    case OP_MPY_ACC_T_LOC: { Ea e = L16(); r.acc = uint32_t(int32_t(int16_t(r.t())) * int16_t(rd16(e))); nz32(r.acc); return 1; }
    case OP_MPY_P_T_LOC: { Ea e = L16(); r.p = uint32_t(int32_t(int16_t(r.t())) * int16_t(rd16(e))); return 1; }
    case OP_MPY_ACC_LOC_IMM: { Ea e = L16(); set_t(rd16(e)); r.acc = uint32_t(int32_t(int16_t(r.t())) * int16_t(d.imm)); nz32(r.acc); return 1; }
    case OP_MPY_P_LOC_IMM: { Ea e = L16(); r.p = uint32_t(int32_t(int16_t(rd16(e))) * int16_t(d.imm)); return 1; }
    case OP_MPYB_ACC_T_IMM: r.acc = uint32_t(int32_t(int16_t(r.t())) * int32_t(d.imm & 0xFF)); nz32(r.acc); return 1;
    case OP_MPYB_P_T_IMM: r.p = uint32_t(int32_t(int16_t(r.t())) * int32_t(d.imm & 0xFF)); return 1;
    case OP_MPYU_ACC_T_LOC: { Ea e = L16(); r.acc = uint32_t(r.t()) * rd16(e); nz32(r.acc); return 1; }
    case OP_MPYU_P_T_LOC: { Ea e = L16(); r.p = uint32_t(r.t()) * rd16(e); return 1; }
    case OP_MPYXU_ACC_T_LOC: { Ea e = L16(); r.acc = uint32_t(int32_t(int16_t(r.t())) * int32_t(rd16(e))); nz32(r.acc); return 1; }
    case OP_MPYXU_P_T_LOC: { Ea e = L16(); r.p = uint32_t(int32_t(int16_t(r.t())) * int32_t(rd16(e))); return 1; }
    case OP_MPYA_P_LOC_IMM: { Ea e = L16(); acc_add(pshift(r.p)); set_t(rd16(e)); r.p = uint32_t(int32_t(int16_t(r.t())) * int16_t(d.imm)); return 1; }
    case OP_MPYA_P_T_LOC: { Ea e = L16(); acc_add(pshift(r.p)); r.p = uint32_t(int32_t(int16_t(r.t())) * int16_t(rd16(e))); return 1; }
    case OP_MPYS_P_T_LOC: { Ea e = L16(); acc_sub(pshift(r.p)); r.p = uint32_t(int32_t(int16_t(r.t())) * int16_t(rd16(e))); return 1; }
    case OP_MOVA_T_LOC: { Ea e = L16(); set_t(rd16(e)); acc_add(pshift(r.p)); return 1; }
    case OP_MOVS_T_LOC: { Ea e = L16(); set_t(rd16(e)); acc_sub(pshift(r.p)); return 1; }
    case OP_MOVP_T_LOC: { Ea e = L16(); set_t(rd16(e)); r.acc = pshift(r.p); nz32(r.acc); return 1; }
    case OP_MOVAD_T_LOC: {
      Ea e = L16();
      set_t(rd16(e));
      if (e.kind == EA_MEM) c.write16(e.addr + 1, r.t());
      acc_add(pshift(r.p));
      return 1;
    }
    case OP_MAC_P_LOC_PMA: case OP_XMAC_P_LOC_PMA: case OP_XMACD_P_LOC_PMA: {
      Ea e = L16();
      acc_add(pshift(r.p));
      set_t(rd16(e));
      const uint32_t base = d.op == OP_MAC_P_LOC_PMA ? (d.imm & 0xFFFF) : (0x3F0000u | (d.imm & 0xFFFF));
      const int16_t coeff = int16_t(c.read16(pma_rep(base)));
      r.p = uint32_t(int32_t(int16_t(r.t())) * coeff);
      if (d.op == OP_XMACD_P_LOC_PMA && e.kind == EA_MEM) c.write16(e.addr + 1, r.t());
      return 2;
    }
    case OP_MAC_P_LOC_XAR7: {
      const uint32_t pa = xar(7);
      Ea e = L16();
      acc_add(pshift(r.p));
      set_t(rd16(e));
      r.p = uint32_t(int32_t(int16_t(r.t())) * int16_t(c.read16(pa)));
      if (!d.ax) xar(7) += 1;
      return 2;
    }
    case OP_SQRA_LOC: case OP_SQRS_LOC: {
      Ea e = L16();
      if (d.op == OP_SQRA_LOC) acc_add(pshift(r.p)); else acc_sub(pshift(r.p));
      set_t(rd16(e));
      r.p = uint32_t(int32_t(int16_t(r.t())) * int16_t(r.t()));
      return 1;
    }
    case OP_IMPYL_P_XT_LOC: { Ea e = L32(); r.p = uint32_t(pshift64(uint64_t(int64_t(int32_t(r.xt)) * int32_t(rd32(e))) & 0x3FFFFFFFFFull)); return 2; }
    case OP_IMPYL_ACC_XT_LOC: { Ea e = L32(); r.acc = uint32_t(int64_t(int32_t(r.xt)) * int32_t(rd32(e))); nz32(r.acc); return 2; }
    case OP_IMPYAL_P_XT_LOC: case OP_IMPYSL_P_XT_LOC: {
      Ea e = L32();
      const uint32_t m = rd32(e);
      if (d.op == OP_IMPYAL_P_XT_LOC) add_u32(r.acc, r.p); else sub_u32(r.acc, r.p);
      r.p = uint32_t(pshift64(uint64_t(int64_t(int32_t(r.xt)) * int32_t(m)) & 0x3FFFFFFFFFull));
      return 2;
    }
    case OP_IMPYXUL_P_XT_LOC: {
      Ea e = L32();
      r.p = uint32_t(pshift64(uint64_t(int64_t(int32_t(r.xt)) * int64_t(uint64_t(rd32(e)))) & 0x3FFFFFFFFFull));
      return 2;
    }
    case OP_QMPYL_P_XT_LOC: { Ea e = L32(); r.p = uint32_t(uint64_t(int64_t(int32_t(r.xt)) * int32_t(rd32(e))) >> 32); return 2; }
    case OP_QMPYL_ACC_XT_LOC: { Ea e = L32(); r.acc = uint32_t(uint64_t(int64_t(int32_t(r.xt)) * int32_t(rd32(e))) >> 32); nz32(r.acc); return 2; }
    case OP_QMPYAL_P_XT_LOC: case OP_QMPYSL_P_XT_LOC: {
      Ea e = L32();
      const uint32_t m = rd32(e);
      if (d.op == OP_QMPYAL_P_XT_LOC) acc_add(pshift(r.p)); else acc_sub(pshift(r.p));
      r.p = uint32_t(uint64_t(int64_t(int32_t(r.xt)) * int32_t(m)) >> 32);
      return 2;
    }
    case OP_QMPYUL_P_XT_LOC: { Ea e = L32(); r.p = uint32_t((uint64_t(r.xt) * rd32(e)) >> 32); return 2; }
    case OP_QMPYXUL_P_XT_LOC: { Ea e = L32(); r.p = uint32_t(uint64_t(int64_t(int32_t(r.xt)) * int64_t(uint64_t(rd32(e)))) >> 32); return 2; }
    case OP_IMACL_P_LOC_XAR7: {
      const uint32_t pa = xar(7);
      Ea e = L32();
      const uint32_t m = rd32(e);
      add_u32(r.acc, r.p);
      r.xt = m;
      const int32_t coeff = int32_t(c.read32(pa));
      r.p = uint32_t(pshift64(uint64_t(int64_t(int32_t(m)) * coeff) & 0x3FFFFFFFFFull));
      if (!d.ax) xar(7) += 2;
      return 2;
    }
    case OP_QMACL_P_LOC_XAR7: {
      const uint32_t pa = xar(7);
      Ea e = L32();
      const uint32_t m = rd32(e);
      acc_add(pshift(r.p));
      r.xt = m;
      const int32_t coeff = int32_t(c.read32(pa));
      r.p = uint32_t(uint64_t(int64_t(int32_t(m)) * coeff) >> 32);
      if (!d.ax) xar(7) += 2;
      return 2;
    }
    case OP_DMAC_ACCP_LOC_XAR7: {
      const uint32_t pa = xar(7);
      Ea e = L32();
      r.xt = rd32(e);
      const uint32_t coeff = c.read32(pa);
      const uint32_t hi = uint32_t(int32_t(int16_t(r.xt >> 16)) * int16_t(coeff >> 16));
      const uint32_t lo = uint32_t(int32_t(int16_t(r.xt)) * int16_t(coeff));
      acc_add(pshift(hi));
      r.p += pshift(lo);
      if (!d.ax) xar(7) += 2;
      return 2;
    }
    default:
      if (opcode_is_fpu(d.op)) return fpu();
      unsupported("instruction semantics not implemented");
      return 1;
  }
}

#include "fpu_exec.inc"
#include "fpu64_exec.inc"

unsigned Core::execute(const Decoded& d, uint32_t pc) {
  Exec x{*this, r_, d, pc};
  return x.run();
}

}  // namespace dt::cpu::c28x
