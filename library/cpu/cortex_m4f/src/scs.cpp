// SPDX-License-Identifier: Apache-2.0
// Private Peripheral Bus: System Control Space (NVIC, SCB, SysTick, MPU, FPU), DWT.
// Register map: [ARM B3.2.2 Table B3-4], [TM4C 3.5 Table 3-8].
#include "dt/cpu/cortex_m4f/core.hpp"
#include "core_internal.hpp"

namespace dt::cpu::cortex_m4f {
using namespace detail;

namespace {
constexpr uint32_t kScs = 0xE000E000u;
}

uint32_t Core::icsr_read() const {
  uint32_t v = ipsr_ & 0x1FF;
  int act = 0;
  for (unsigned e = 1; e < num_exc_; ++e) act += active_[e];
  if (act <= 1) v |= 1u << 11;                          // RETTOBASE
  int p;
  const unsigned hp = pending_highest(p);
  v |= (hp & 0x1FF) << 12;                              // VECTPENDING
  for (unsigned e = kIrq0; e < num_exc_; ++e) if (pending_[e]) { v |= 1u << 22; break; }   // ISRPENDING
  if (pending_[kSysTick]) v |= 1u << 26;
  if (pending_[kPendSV]) v |= 1u << 28;
  if (pending_[kNMI]) v |= 1u << 31;
  return v;
}

uint32_t Core::scs_read32(uint32_t off, bool& ok) {
  ok = true;
  const unsigned nirq = cfg_.num_irq;
  if (off >= 0x100 && off < 0x140) {                    // ISER
    const unsigned base = (off - 0x100) * 8;
    uint32_t v = 0;
    for (unsigned i = 0; i < 32 && base + i < nirq; ++i) v |= static_cast<uint32_t>(enabled_[kIrq0 + base + i]) << i;
    return v;
  }
  if (off >= 0x180 && off < 0x1C0) return scs_read32(off - 0x80, ok);   // ICER reads as ISER
  if ((off >= 0x200 && off < 0x240) || (off >= 0x280 && off < 0x2C0)) {  // ISPR / ICPR
    const unsigned base = ((off & 0x7F)) * 8;
    uint32_t v = 0;
    for (unsigned i = 0; i < 32 && base + i < nirq; ++i) v |= static_cast<uint32_t>(pending_[kIrq0 + base + i]) << i;
    return v;
  }
  if (off >= 0x300 && off < 0x340) {                    // IABR
    const unsigned base = (off - 0x300) * 8;
    uint32_t v = 0;
    for (unsigned i = 0; i < 32 && base + i < nirq; ++i) v |= static_cast<uint32_t>(active_[kIrq0 + base + i]) << i;
    return v;
  }
  if (off >= 0x400 && off < 0x5F0) {                    // IPR
    uint32_t v = 0;
    for (unsigned i = 0; i < 4; ++i) { const unsigned n = off - 0x400 + i; if (n < nirq) v |= static_cast<uint32_t>(prio_[kIrq0 + n]) << (8 * i); }
    return v;
  }
  switch (off) {
    case 0x004: return (nirq + 31) / 32 - 1;            // ICTR
    case 0x008: return actlr_;
    case 0x010: return st_ctrl_;                        // COUNTFLAG clear handled by caller
    case 0x014: return st_reload_ & 0xFFFFFF;
    case 0x018: return st_current_ & 0xFFFFFF;
    case 0x01C: return cfg_.systick_calib;
    case 0xD00: return cfg_.cpuid;
    case 0xD04: return icsr_read();
    case 0xD08: return vtor_;
    case 0xD0C: return 0xFA050000u | (aircr_prigroup_ << 8);
    case 0xD10: return scr_;
    case 0xD14: return ccr_;
    case 0xD18: return prio_[4] | (prio_[5] << 8) | (prio_[6] << 16);
    case 0xD1C: return static_cast<uint32_t>(prio_[11]) << 24;
    case 0xD20: return prio_[12] | (static_cast<uint32_t>(prio_[14]) << 16) | (static_cast<uint32_t>(prio_[15]) << 24);
    case 0xD24: {
      uint32_t v = 0;
      v |= active_[kMemManage] << 0; v |= active_[kBusFault] << 1; v |= active_[kUsageFault] << 3;
      v |= active_[kSVCall] << 7; v |= active_[kDebugMon] << 8; v |= active_[kPendSV] << 10; v |= active_[kSysTick] << 11;
      v |= pending_[kUsageFault] << 12; v |= pending_[kMemManage] << 13; v |= pending_[kBusFault] << 14; v |= pending_[kSVCall] << 15;
      v |= shcsr_ & 0x70000u;
      return v;
    }
    case 0xD28: return cfsr_;
    case 0xD2C: return hfsr_;
    case 0xD30: return 0;                               // DFSR
    case 0xD34: return mmfar_;
    case 0xD38: return bfar_;
    case 0xD3C: return afsr_;
    // Feature ID registers [TRM 3.2 Table 3-1]
    case 0xD40: return 0x00000030u;  // ID_PFR0
    case 0xD44: return 0x00000200u;  // ID_PFR1
    case 0xD48: return 0x00100000u;  // ID_DFR0
    case 0xD4C: return 0x00000000u;  // ID_AFR0
    case 0xD50: return 0x00100030u;  // ID_MMFR0
    case 0xD54: return 0x00000000u;  // ID_MMFR1
    case 0xD58: return 0x01000000u;  // ID_MMFR2
    case 0xD5C: return 0x00000000u;  // ID_MMFR3
    case 0xD60: return 0x01101110u;  // ID_ISAR0
    case 0xD64: return 0x02111000u;  // ID_ISAR1
    case 0xD68: return 0x21112231u;  // ID_ISAR2
    case 0xD6C: return 0x01111110u;  // ID_ISAR3
    case 0xD70: return 0x01310132u;  // ID_ISAR4
    case 0xD88: return cpacr_;
    case 0xD90: return cfg_.mpu ? (cfg_.mpu_regions << 8) : 0;
    case 0xD94: return mpu_ctrl_;
    case 0xD98: return mpu_rnr_;
    case 0xD9C: case 0xDA4: case 0xDAC: case 0xDB4: return (mpu_rbar_[mpu_rnr_ & 15] & ~0x1Fu) | (mpu_rnr_ & 0xF);
    case 0xDA0: case 0xDA8: case 0xDB0: case 0xDB8: return mpu_rasr_[mpu_rnr_ & 15];
    case 0xDFC: return demcr_;
    case 0xF00: return 0;                               // STIR (write-only)
    case 0xF34: return cfg_.fpu ? fpccr_ : 0;
    case 0xF38: return cfg_.fpu ? fpcar_ : 0;
    case 0xF3C: return cfg_.fpu ? fpdscr_ : 0;
    case 0xF40: return cfg_.fpu ? 0x10110021u : 0;      // MVFR0 [TRM 7.3]
    case 0xF44: return cfg_.fpu ? 0x11000011u : 0;      // MVFR1
    default: return 0;                                  // reserved: RAZ
  }
}

void Core::scs_write32(uint32_t off, uint32_t v, bool& ok) {
  ok = true;
  pend_dirty_ = true;
  const unsigned nirq = cfg_.num_irq;
  const unsigned pmask = (0xFF00u >> cfg_.prio_bits) & 0xFF;   // implemented priority bits (MSBs)
  if (off >= 0x100 && off < 0x140) {
    const unsigned base = (off - 0x100) * 8;
    for (unsigned i = 0; i < 32 && base + i < nirq; ++i) if (v & (1u << i)) enabled_[kIrq0 + base + i] = 1;
    return;
  }
  if (off >= 0x180 && off < 0x1C0) {
    const unsigned base = (off - 0x180) * 8;
    for (unsigned i = 0; i < 32 && base + i < nirq; ++i) if (v & (1u << i)) enabled_[kIrq0 + base + i] = 0;
    return;
  }
  if (off >= 0x200 && off < 0x240) {
    const unsigned base = (off - 0x200) * 8;
    for (unsigned i = 0; i < 32 && base + i < nirq; ++i) if (v & (1u << i)) pending_[kIrq0 + base + i] = 1;
    return;
  }
  if (off >= 0x280 && off < 0x2C0) {
    const unsigned base = (off - 0x280) * 8;
    for (unsigned i = 0; i < 32 && base + i < nirq; ++i)
      if (v & (1u << i)) {
        const unsigned e = kIrq0 + base + i;
        // Level-sensitive line still asserted and not active: stays pending [Cortex-M4 DGUG 4.2.9]
        pending_[e] = (level_[e] && !active_[e]) ? 1 : 0;
      }
    return;
  }
  if (off >= 0x300 && off < 0x340) return;              // IABR read-only
  if (off >= 0x400 && off < 0x5F0) {
    for (unsigned i = 0; i < 4; ++i) { const unsigned n = off - 0x400 + i; if (n < nirq) prio_[kIrq0 + n] = (v >> (8 * i)) & pmask; }
    return;
  }
  switch (off) {
    case 0x008: actlr_ = v & 0x307; return;
    case 0x010: st_ctrl_ = (st_ctrl_ & (1u << 16)) | (v & 7); return;
    case 0x014: st_reload_ = v & 0xFFFFFF; return;
    case 0x018: st_current_ = 0; st_ctrl_ &= ~(1u << 16); st_ref_frac_ = 0; return;
    case 0xD04:
      if (v & (1u << 31)) pending_[kNMI] = 1;
      if (v & (1u << 28)) pending_[kPendSV] = 1;
      if (v & (1u << 27)) pending_[kPendSV] = 0;
      if (v & (1u << 26)) pending_[kSysTick] = 1;
      if (v & (1u << 25)) pending_[kSysTick] = 0;
      return;
    case 0xD08: {
      uint32_t align = 128;
      while (align < num_exc_ * 4) align <<= 1;         // table must be aligned to its size (pow2) [ARM B3.2.5]
      vtor_ = v & ~(align - 1);
      return;
    }
    case 0xD0C:
      if ((v >> 16) != 0x05FA) return;                  // VECTKEY
      aircr_prigroup_ = (v >> 8) & 7;
      if (v & 2) {                                      // VECTCLRACTIVE (debug use; clears state)
        std::fill(active_.begin(), active_.end(), 0);
      }
      if (v & 4) {                                      // SYSRESETREQ
        emit("cpu_sysresetreq", {});
        if (on_sysresetreq) on_sysresetreq();
      }
      return;
    case 0xD10: scr_ = v & 0x16; return;
    case 0xD14: ccr_ = (ccr_ & ~0x31Bu) | (v & 0x31Bu); return;
    case 0xD18: prio_[4] = v & pmask; prio_[5] = (v >> 8) & pmask; prio_[6] = (v >> 16) & pmask; return;
    case 0xD1C: prio_[11] = (v >> 24) & pmask; return;
    case 0xD20: prio_[12] = v & pmask; prio_[14] = (v >> 16) & pmask; prio_[15] = (v >> 24) & pmask; return;
    case 0xD24:
      active_[kMemManage] = v & 1; active_[kBusFault] = (v >> 1) & 1; active_[kUsageFault] = (v >> 3) & 1;
      active_[kSVCall] = (v >> 7) & 1; active_[kPendSV] = (v >> 10) & 1; active_[kSysTick] = (v >> 11) & 1;
      pending_[kUsageFault] = (v >> 12) & 1; pending_[kMemManage] = (v >> 13) & 1; pending_[kBusFault] = (v >> 14) & 1;
      pending_[kSVCall] = (v >> 15) & 1;
      shcsr_ = v & 0x70000u;
      return;
    case 0xD28: cfsr_ &= ~v; return;                    // W1C
    case 0xD2C: hfsr_ &= ~(v & 0xC0000002u); return;    // W1C
    case 0xD30: return;
    case 0xD34: mmfar_ = v; return;
    case 0xD38: bfar_ = v; return;
    case 0xD3C: afsr_ &= ~v; return;
    case 0xD88: if (cfg_.fpu) cpacr_ = v & 0x00F00000u; return;
    case 0xD94: mpu_ctrl_ = v & 7; invalidate_dmi(); return;
    case 0xD98: mpu_rnr_ = v & 0xFF; return;
    case 0xD9C: case 0xDA4: case 0xDAC: case 0xDB4:
      if (v & 0x10) mpu_rnr_ = v & 0xF;                 // VALID: region number from REGION field
      if ((mpu_rnr_ & 15) < cfg_.mpu_regions) mpu_rbar_[mpu_rnr_ & 15] = v & ~0x1Fu;
      invalidate_dmi();
      return;
    case 0xDA0: case 0xDA8: case 0xDB0: case 0xDB8:
      if ((mpu_rnr_ & 15) < cfg_.mpu_regions) mpu_rasr_[mpu_rnr_ & 15] = v & 0x173FFF3Fu;
      invalidate_dmi();
      return;
    case 0xDFC: demcr_ = v & 0x010F07F1u; return;
    case 0xF00: { const unsigned n = v & 0x1FF; if (n < nirq) pending_[kIrq0 + n] = 1; return; }   // STIR
    case 0xF34: if (cfg_.fpu) fpccr_ = (fpccr_ & ~0xC000017Bu) | (v & 0xC000017Bu); return;
    case 0xF38: if (cfg_.fpu) fpcar_ = v & ~7u; return;
    case 0xF3C: if (cfg_.fpu) fpdscr_ = v & 0x07C00000u; return;
    default: return;                                    // read-only or reserved: WI
  }
}

bool Core::ppb_read(uint32_t addr, unsigned size, uint32_t& v, bool priv, bool debug) {
  if (!priv && !debug) return false;                    // PPB is privileged only [ARM B3.2]
  const uint32_t word = addr & ~3u;
  const unsigned shift = (addr & 3) * 8;
  uint32_t w = 0;
  bool ok = true;
  if (word >= 0xE0001000u && word < 0xE0002000u) {      // DWT (cycle counter only)
    if (word == 0xE0001000u) w = dwt_ctrl_;
    else if (word == 0xE0001004u) w = dwt_cyccnt_;
  } else if (word >= kScs && word < kScs + 0x1000) {
    w = scs_read32(word - kScs, ok);
    if (word == kScs + 0x010 && !debug) st_ctrl_ &= ~(1u << 16);   // reading CSR clears COUNTFLAG
  }  // everything else in the PPB (ITM, TPIU, FPB, ...) reads as zero
  if (!ok) return false;
  v = size == 4 ? w : (w >> shift) & ((1u << (8 * size)) - 1);
  return true;
}

bool Core::ppb_write(uint32_t addr, unsigned size, uint32_t v, bool priv, bool debug) {
  const uint32_t word = addr & ~3u;
  // STIR may be written unprivileged when CCR.USERSETMPEND = 1.
  if (!priv && !debug && !(word == kScs + 0xF00 && (ccr_ & 2))) return false;
  if (word >= 0xE0001000u && word < 0xE0002000u) {
    if (word == 0xE0001000u) dwt_ctrl_ = (dwt_ctrl_ & ~1u) | (v & 1);
    else if (word == 0xE0001004u) dwt_cyccnt_ = v;
    return true;
  }
  if (!(word >= kScs && word < kScs + 0x1000)) return true;   // other PPB: WI
  const uint32_t off = word - kScs;
  bool ok = true;
  if (size == 4) { scs_write32(off, v, ok); return ok; }
  const unsigned shift = (addr & 3) * 8;
  const uint32_t lane = ((1u << (8 * size)) - 1) << shift;
  const uint32_t in = (v << shift) & lane;
  // Byte/halfword accessible registers: IPR, SHPR, CFSR (W1C), and generic RMW for others.
  if (off == 0xD28 || off == 0xD2C || (off >= 0x100 && off < 0x2C0)) { scs_write32(off, in, ok); return ok; }   // W1C / set-clear regs
  if ((off >= 0x400 && off < 0x5F0) || (off >= 0xD18 && off <= 0xD20)) {
    bool rok;
    const uint32_t cur = scs_read32(off, rok);
    scs_write32(off, (cur & ~lane) | in, ok);
    return ok;
  }
  bool rok;
  const uint32_t cur = scs_read32(off, rok);
  scs_write32(off, (cur & ~lane) | in, ok);
  return ok;
}

}  // namespace dt::cpu::cortex_m4f
