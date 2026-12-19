// SPDX-License-Identifier: Apache-2.0
// Cortex-M4F core: state, run loop, memory access, IT state, 16-bit Thumb.
#include "dt/cpu/cortex_m4f/core.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>

#include "core_internal.hpp"

namespace dt::cpu::cortex_m4f {
using namespace detail;

// CFSR bits [ARM B3.2.15]
namespace cfsr {
constexpr uint32_t IACCVIOL = 1u << 0, DACCVIOL = 1u << 1, MUNSTKERR = 1u << 3, MSTKERR = 1u << 4,
                   MLSPERR = 1u << 5, MMARVALID = 1u << 7, IBUSERR = 1u << 8, PRECISERR = 1u << 9,
                   UNSTKERR = 1u << 11, STKERR = 1u << 12, LSPERR = 1u << 13, BFARVALID = 1u << 15,
                   UNDEFINSTR = 1u << 16, INVSTATE = 1u << 17, INVPC = 1u << 18, NOCP = 1u << 19,
                   UNALIGNED = 1u << 24, DIVBYZERO = 1u << 25;
}

Core::Core(const Config& cfg, MemoryPort& mem) : cfg_(cfg), mem_(mem) {
  num_exc_ = 16 + cfg_.num_irq;
  pending_.assign(num_exc_, 0);
  active_.assign(num_exc_, 0);
  enabled_.assign(num_exc_, 0);
  prio_.assign(num_exc_, 0);
  level_.assign(num_exc_, 0);
  state_ = State::Halted;   // call reset() once memory is reachable
}

void Core::reset() {
  std::fill(pending_.begin(), pending_.end(), 0);
  std::fill(active_.begin(), active_.end(), 0);
  std::fill(enabled_.begin(), enabled_.end(), 0);
  std::fill(prio_.begin(), prio_.end(), 0);
  // keep level_ (external lines keep their level across a reset)
  R_.fill(0);
  sreg_.fill(0);
  apsr_n_ = apsr_z_ = apsr_c_ = apsr_v_ = apsr_q_ = false;
  ge_ = 0; ipsr_ = 0; itstate_ = 0;
  control_ = primask_ = faultmask_ = basepri_ = 0;
  event_reg_ = false; excl_monitor_ = false;
  fpscr_ = 0; cpacr_ = 0; fpccr_ = 0xC0000000u; fpcar_ = 0; fpdscr_ = 0;   // [ARM B3.2.20-23] ASPEN=LSPEN=1
  vtor_ = cfg_.reset_vtor; aircr_prigroup_ = 0; scr_ = 0;
  ccr_ = 0x200u | (cfg_.unaligned_trap_reset ? 0x8u : 0u);   // STKALIGN=1 on r0p1 [TRM 4.3.8]
  shcsr_ = 0; cfsr_ = hfsr_ = mmfar_ = bfar_ = afsr_ = actlr_ = 0;
  st_ctrl_ = 0; st_reload_ = 0; st_current_ = 0; st_ref_frac_ = 0;
  mpu_ctrl_ = 0; mpu_rnr_ = 0; mpu_rbar_.fill(0); mpu_rasr_.fill(0);
  demcr_ = 0; dwt_cyccnt_ = 0;
  fetch_start_ = dmi_rw_start_ = dmi_ro_start_ = 1; fetch_end_ = dmi_rw_end_ = dmi_ro_end_ = 0;
  state_ = State::Running;
  pend_dirty_ = true;
  // Reset behaviour [ARM B1.5.5 TakeReset]: SP_main from vector 0, PC from vector 1.
  uint32_t sp = 0, pc = 0;
  MemAttrs a; a.privileged = true;
  if (!raw_read(vtor_, 4, sp, a) || !raw_read(vtor_ + 4, 4, pc, a)) {
    R_[15] = 0;
    lockup("vector table read failed at reset");
    return;
  }
  sp_main_ = sp & ~3u; sp_proc_ = 0;
  R_[13] = sp_main_;
  R_[14] = 0xFFFFFFFFu;
  R_[15] = pc & ~1u;
  tbit_ = (pc & 1) != 0;
  emit("cpu_reset", {{"sp", std::to_string(sp)}, {"pc", std::to_string(pc & ~1u)}});
}

uint64_t Core::run(uint64_t budget) {
  const uint64_t start = cycles_;
  end_run_ = false;
  if (dbg_on_) return run_debug(budget);   // debugger in use; its state only changes between run() calls
  while (state_ == State::Running && cycles_ - start < budget && !end_run_) {
    if (pend_dirty_ && take_pending_exception()) continue;
    execute_one();
  }
  return cycles_ - start;
}

// ---- debugger ------------------------------------------------------------------------------
// Kept out of run() so the normal loop compiles exactly as before (no measurable cost).
#if defined(__GNUC__)
__attribute__((noinline, cold))
#endif
uint64_t Core::run_debug(uint64_t budget) {
  const uint64_t start = cycles_;
  while (state_ == State::Running && cycles_ - start < budget && !end_run_ && !debug_run_one()) {}
  return cycles_ - start;
}

void Core::debug_update() {
  dbg_on_ = dbg_halted_ || dbg_req_halt_ || step_mode_ != StepMode::None || !bp_.empty();
}

void Core::debug_halt() {
  if (!dbg_halted_) dbg_req_halt_ = true;
  debug_update();
}

void Core::debug_continue() {
  if (dbg_halted_) dbg_skip_ = true;      // leave a breakpoint we are standing on
  dbg_halted_ = false;
  dbg_req_halt_ = false;
  dbg_reason_ = HaltReason::None;
  step_mode_ = StepMode::None;
  ret_pending_ = false;
  debug_update();
}

void Core::debug_step(unsigned n, bool skip_isr) {
  debug_continue();
  step_mode_ = StepMode::Count;
  steps_left_ = n ? n : 1;
  step_skip_isr_ = skip_isr;
  debug_update();
}

void Core::debug_step_range(uint32_t lo, uint32_t hi, bool over, bool skip_isr) {
  debug_continue();
  step_mode_ = StepMode::Range;
  range_lo_ = lo;
  range_hi_ = hi > lo ? hi : lo + 2;
  step_over_ = over;
  step_skip_isr_ = skip_isr;
  debug_update();
}

bool Core::debug_set_breakpoint(uint32_t addr, bool on) {
  addr &= ~1u;
  auto it = std::find(bp_.begin(), bp_.end(), addr);
  if (on && it == bp_.end()) {
    if (bp_.size() >= kMaxBreakpoints) return false;
    bp_.push_back(addr);
  } else if (!on && it != bp_.end()) {
    bp_.erase(it);
  }
  debug_update();
  return true;
}

void Core::debug_clear_breakpoints() { bp_.clear(); debug_update(); }

bool Core::debug_should_stop(bool running) {
  if (dbg_req_halt_) { dbg_req_halt_ = false; dbg_reason_ = HaltReason::Request; return true; }
  const uint32_t pc = R_[15];
  if (ret_pending_ && pc == ret_addr_ && R_[13] >= ret_sp_ && ipsr_ == ret_ipsr_) ret_pending_ = false;
  // A breakpoint means "before this instruction runs": only checked when it is about to run.
  if (running && !dbg_skip_ && !bp_.empty() && std::find(bp_.begin(), bp_.end(), pc) != bp_.end()) {
    dbg_reason_ = HaltReason::Breakpoint;
    step_mode_ = StepMode::None; ret_pending_ = false;
    return true;
  }
  if (ret_pending_) return false;
  if ((step_mode_ == StepMode::Count && steps_left_ == 0) ||
      (step_mode_ == StepMode::Range && (pc < range_lo_ || pc >= range_hi_))) {
    dbg_reason_ = HaltReason::Step;
    step_mode_ = StepMode::None;
    return true;
  }
  return false;
}

bool Core::debug_take_halt() {
  if (!dbg_halted_ && dbg_on_ && debug_should_stop(false)) { dbg_halted_ = true; ++dbg_halts_; debug_update(); }
  return dbg_halted_;
}

bool Core::debug_run_one() {
  if (dbg_halted_) return true;
  if (debug_should_stop(true)) { dbg_halted_ = true; ++dbg_halts_; debug_update(); return true; }
  const uint32_t pc0 = R_[15], sp0 = R_[13], ipsr0 = ipsr_;
  const bool in0 = pc0 >= range_lo_ && pc0 < range_hi_;
  bool exc = false;
  if (pend_dirty_ && take_pending_exception()) exc = true;
  else execute_one();
  dbg_skip_ = false;
  if (step_mode_ == StepMode::None || ret_pending_) return false;
  if (exc && step_skip_isr_) {                 // interrupt entry: the handler runs to its return
    ret_pending_ = true; ret_addr_ = pc0; ret_sp_ = sp0; ret_ipsr_ = ipsr0;
    return false;
  }
  if (step_mode_ == StepMode::Count) {
    if (steps_left_) --steps_left_;
  } else if (step_over_ && !exc && in0) {
    // BL/BLX out of the range: LR = return address | 1 [ARM A7.7.18/19]. LR may hold the same
    // value already (the same call ran before), so only its value is compared, not a change.
    const uint32_t pc1 = R_[15];
    const bool left = pc1 < range_lo_ || pc1 >= range_hi_;
    if (left && (R_[14] & 1u) && ((R_[14] & ~1u) == pc0 + 2 || (R_[14] & ~1u) == pc0 + 4)) {
      ret_pending_ = true; ret_addr_ = R_[14] & ~1u; ret_sp_ = sp0; ret_ipsr_ = ipsr0;
    }
  }
  return false;
}

void Core::wake() {
  if (state_ == State::Sleeping) { state_ = State::Running; pend_dirty_ = true; }
}

void Core::execute_one() {
  pc_ = R_[15];
  icycles_ = 1;
  pc_written_ = false;
  exc_return_done_ = false;
  sync_exc_ = 0;
  sleep_req_ = false;
  const uint8_t it_before = itstate_;
  bool is_it = false;
  try {
    if (!tbit_) usage_fault(cfsr::INVSTATE);
    const uint16_t hw1 = fetch16(pc_);
    if ((hw1 >> 11) >= 0x1D) {
      const uint16_t hw2 = fetch16(pc_ + 2);
      next_pc_ = pc_ + 4;
      if (trace_instructions) {
        char b[48]; std::snprintf(b, sizeof b, "0x%08X %04X %04X", pc_, hw1, hw2);
        emit("insn", {{"op", b}});
      }
      exec32(hw1, hw2);
    } else {
      next_pc_ = pc_ + 2;
      if (trace_instructions) {
        char b[48]; std::snprintf(b, sizeof b, "0x%08X %04X", pc_, hw1);
        emit("insn", {{"op", b}});
      }
      is_it = (hw1 & 0xFF00) == 0xBF00 && (hw1 & 0xF) != 0;
      exec16(hw1);
    }
  } catch (const FaultException& e) {
    if (!exc_return_done_) {
      itstate_ = it_before;
      R_[15] = pc_;
    }
    cycles_ += icycles_;
    systick_tick(icycles_);
    raise_fault(e.f, exc_return_done_ ? R_[15] : pc_);
    return;
  }
  if (!is_it && !exc_return_done_) {
    if (pc_written_) itstate_ = 0;   // a branch in an IT block must be the last one [ARM A7.3.2]
    else it_advance();
  }
  R_[15] = next_pc_;
  ++instret_;
  cycles_ += icycles_;
  if (dwt_ctrl_ & 1) dwt_cyccnt_ += static_cast<uint32_t>(icycles_);
  systick_tick(icycles_);
  if (sync_exc_) synchronous_exception(sync_exc_, sync_exc_ == kHardFault ? pc_ : next_pc_);
  else if (sleep_req_) {
    if (sleep_is_wfe_) {
      if (event_reg_) event_reg_ = false;
      else if (!wake_eligible()) state_ = State::Sleeping;
    } else if (!wake_eligible()) {
      state_ = State::Sleeping;
    }
    if (state_ == State::Sleeping) emit("cpu_sleep", {{"kind", sleep_is_wfe_ ? "wfe" : "wfi"}});
  }
}

void Core::invalidate_dmi() {
  fetch_start_ = dmi_rw_start_ = dmi_ro_start_ = 1;
  fetch_end_ = dmi_rw_end_ = dmi_ro_end_ = 0;
}

// ---- IT block ---------------------------------------------------------------
void Core::it_advance() {
  if ((itstate_ & 0x7) == 0) itstate_ = 0;
  else itstate_ = static_cast<uint8_t>((itstate_ & 0xE0) | ((itstate_ << 1) & 0x1F));
}
unsigned Core::current_cond() const { return in_it_block() ? (itstate_ >> 4) : 0xE; }
bool Core::condition_passed(unsigned cond) const {
  bool r;
  switch (cond >> 1) {
    case 0: r = apsr_z_; break;
    case 1: r = apsr_c_; break;
    case 2: r = apsr_n_; break;
    case 3: r = apsr_v_; break;
    case 4: r = apsr_c_ && !apsr_z_; break;
    case 5: r = apsr_n_ == apsr_v_; break;
    case 6: r = (apsr_n_ == apsr_v_) && !apsr_z_; break;
    default: r = true; break;
  }
  if ((cond & 1) && cond != 0xF) r = !r;
  return r;
}

// ---- registers --------------------------------------------------------------
void Core::set_reg(unsigned n, uint32_t v) {
  if (n == 15) { branch_to(v); return; }
  if (n == 13) v &= ~3u;
  R_[n] = v;
}
void Core::bx_write_pc(uint32_t a) {
  // In handler mode, 0xFxxxxxxx triggers exception return [ARM B1.5.8].
  if (ipsr_ != 0 && (a >> 28) == 0xF) {
    // Executed after the instruction completes (see exec paths): mark via special value.
    exception_return(a);   // sets next_pc_, restores state, sets exc_return_done_
    return;
  }
  tbit_ = (a & 1) != 0;
  branch_to(a);
}
void Core::write_sp_select(bool process) {
  const bool cur = (control_ & 2) && ipsr_ == 0;
  if (cur) sp_proc_ = R_[13]; else sp_main_ = R_[13];
  control_ = process ? (control_ | 2) : (control_ & ~2u);
  const bool now = (control_ & 2) && ipsr_ == 0;
  R_[13] = now ? sp_proc_ : sp_main_;
}
uint32_t Core::r(unsigned n) const { return n == 15 ? R_[15] : R_[n & 15]; }
void Core::set_r(unsigned n, uint32_t v) {
  if (n == 15) R_[15] = v & ~1u;
  else R_[n & 15] = v;
}
uint32_t Core::msp() const { return ((control_ & 2) && ipsr_ == 0) ? sp_main_ : R_[13]; }
uint32_t Core::psp() const { return ((control_ & 2) && ipsr_ == 0) ? R_[13] : sp_proc_; }
uint32_t Core::xpsr() const {
  uint32_t v = (apsr_n_ << 31) | (apsr_z_ << 30) | (apsr_c_ << 29) | (apsr_v_ << 28) | (apsr_q_ << 27);
  v |= (ge_ & 0xF) << 16;
  v |= ipsr_ & 0x1FF;
  v |= (tbit_ ? 1u : 0u) << 24;
  v |= static_cast<uint32_t>(itstate_ & 0x3) << 25;
  v |= static_cast<uint32_t>(itstate_ >> 2) << 10;
  return v;
}
float Core::s(unsigned n) const { float f; std::memcpy(&f, &sreg_[n & 31], 4); return f; }

// MRS/MSR special registers [ARM B5.2.2/B5.2.3]
uint32_t Core::read_special(unsigned sysm) {
  const uint32_t x = xpsr();
  switch (sysm >> 3) {
    case 0: {
      uint32_t v = 0;
      if (sysm & 1) v |= x & 0x1FF;                 // IPSR
      if (!(sysm & 4)) v |= x & 0xF80F0000u;        // APSR (N Z C V Q GE)
      return v;                                     // EPSR reads as zero
    }
    case 1:
      if (!privileged()) return 0;
      if (sysm == 8) return msp();
      if (sysm == 9) return psp();
      return 0;
    case 2:
      switch (sysm & 7) {
        case 0: return primask_ & 1;
        case 1: case 2: return basepri_;
        case 3: return faultmask_ & 1;
        case 4: return control_ & (cfg_.fpu ? 7u : 3u);
        default: return 0;
      }
    default: return 0;
  }
}
void Core::write_special(unsigned sysm, unsigned mask, uint32_t v) {
  pend_dirty_ = true;
  switch (sysm >> 3) {
    case 0:
      if (!(sysm & 4)) {
        if (mask & 2) { apsr_n_ = v >> 31; apsr_z_ = (v >> 30) & 1; apsr_c_ = (v >> 29) & 1; apsr_v_ = (v >> 28) & 1; apsr_q_ = (v >> 27) & 1; }
        if (mask & 1) ge_ = (v >> 16) & 0xF;   // DSP extension: _g
      }
      return;
    case 1:
      if (!privileged()) return;
      if (sysm == 8) { if ((control_ & 2) && ipsr_ == 0) sp_main_ = v & ~3u; else R_[13] = v & ~3u; }
      if (sysm == 9) { if ((control_ & 2) && ipsr_ == 0) R_[13] = v & ~3u; else sp_proc_ = v & ~3u; }
      return;
    case 2:
      if (!privileged()) return;
      switch (sysm & 7) {
        case 0: primask_ = v & 1; return;
        case 1: basepri_ = v & 0xFF & ~((1u << (8 - cfg_.prio_bits)) - 1); return;
        case 2: {  // BASEPRI_MAX: only raise the priority
          const uint32_t nv = v & 0xFF & ~((1u << (8 - cfg_.prio_bits)) - 1);
          if (nv != 0 && (nv < basepri_ || basepri_ == 0)) basepri_ = nv;
          return;
        }
        case 3: if (execution_priority() > -1) faultmask_ = v & 1; return;  // not in NMI/HardFault
        case 4:
          if (ipsr_ == 0) write_sp_select((v & 2) != 0);  // SPSEL only writable in thread mode
          control_ = (control_ & ~1u) | (v & 1);
          if (cfg_.fpu) control_ = (control_ & ~4u) | (v & 4);
          return;
        default: return;
      }
    default: return;
  }
}

// ---- memory -----------------------------------------------------------------
bool Core::default_xn(uint32_t a) const {
  // Default memory map XN regions [ARM B3.1 Table B3-1]
  return (a >= 0x40000000u && a < 0x60000000u) || (a >= 0xA0000000u);
}

void Core::mpu_check(uint32_t addr, bool write, bool priv, bool ifetch) {
  if (ifetch && default_xn(addr) && !(cfg_.mpu && (mpu_ctrl_ & 1))) {
    throw FaultException{{kMemManage, cfsr::IACCVIOL, addr, false}};
  }
  if (!cfg_.mpu || !(mpu_ctrl_ & 1)) return;
  // HardFault / NMI / FAULTMASK with HFNMIENA=0 -> MPU off [ARM B3.5.2]
  if (!(mpu_ctrl_ & 2) && execution_priority() < 0) {
    if (ifetch && default_xn(addr)) throw FaultException{{kMemManage, cfsr::IACCVIOL, addr, false}};
    return;
  }
  if (addr >= 0xE0000000u && addr < 0xE0100000u) return;   // PPB always uses default map
  int hit = -1;
  for (int n = static_cast<int>(cfg_.mpu_regions) - 1; n >= 0; --n) {
    const uint32_t rasr = mpu_rasr_[n];
    if (!(rasr & 1)) continue;
    const unsigned size = bits(rasr, 5, 1);
    if (size < 4) continue;   // < 32 bytes: UNPREDICTABLE, ignore
    const uint64_t len = uint64_t{1} << (size + 1);
    const uint32_t base = mpu_rbar_[n] & ~static_cast<uint32_t>(len - 1);
    if (addr < base || addr - base >= len) continue;
    if (size >= 7) {  // sub-regions (only for regions >= 256 bytes)
      const unsigned sub = static_cast<unsigned>((addr - base) / (len / 8));
      if (bit(rasr, 8 + sub)) continue;
    }
    hit = n;
    break;
  }
  const uint32_t mm_bit = ifetch ? cfsr::IACCVIOL : (cfsr::DACCVIOL | cfsr::MMARVALID);
  if (hit < 0) {
    if (priv && (mpu_ctrl_ & 4)) {   // PRIVDEFENA: default map for privileged
      if (ifetch && default_xn(addr)) throw FaultException{{kMemManage, cfsr::IACCVIOL, addr, false}};
      return;
    }
    throw FaultException{{kMemManage, mm_bit, addr, !ifetch}};
  }
  const uint32_t rasr = mpu_rasr_[hit];
  const unsigned ap = bits(rasr, 26, 24);
  bool ok;
  switch (ap) {   // [ARM B3.5.9 Table B3-15]
    case 0: ok = false; break;
    case 1: ok = priv; break;
    case 2: ok = priv || !write; break;
    case 3: ok = true; break;
    case 5: ok = priv && !write; break;
    case 6: case 7: ok = !write; break;
    default: ok = false; break;   // 4 reserved
  }
  if (ifetch && bit(rasr, 28)) ok = false;   // XN
  if (!ok) throw FaultException{{kMemManage, mm_bit, addr, !ifetch}};
}

bool Core::raw_read(uint32_t addr, unsigned size, uint32_t& v, const MemAttrs& a) {
  if (addr >= 0xE0000000u && addr < 0xE0100000u) return ppb_read(addr, size, v, a.privileged, a.debug);
  if (cfg_.bitband && ((addr >= 0x22000000u && addr < 0x24000000u) || (addr >= 0x42000000u && addr < 0x44000000u))) {
    const uint32_t region = addr & 0xF0000000u;
    const uint32_t off = addr - (region | 0x02000000u);
    const uint32_t byte_addr = region | (off >> 5);
    const unsigned bitn = (off >> 2) & 7;
    uint32_t b = 0;
    if (!mem_.read(byte_addr, 1, b, a)) return false;
    v = (b >> bitn) & 1;
    return true;
  }
  if (addr >= dmi_ro_start_ && addr + size - 1 <= dmi_ro_end_ && !a.exclusive) {
    const uint8_t* p = dmi_ro_ + (addr - dmi_ro_start_);
    v = p[0] | (size > 1 ? (p[1] << 8) : 0) | (size > 2 ? (p[2] << 16 | static_cast<uint32_t>(p[3]) << 24) : 0);
    return true;
  }
  if (addr >= dmi_rw_start_ && addr + size - 1 <= dmi_rw_end_ && !a.exclusive) {
    const uint8_t* p = dmi_rw_ + (addr - dmi_rw_start_);
    v = p[0] | (size > 1 ? (p[1] << 8) : 0) | (size > 2 ? (p[2] << 16 | static_cast<uint32_t>(p[3]) << 24) : 0);
    return true;
  }
  if (!a.debug) {
    uint32_t s, e;
    if (uint8_t* p = mem_.direct(addr, true, s, e)) { dmi_rw_ = p; dmi_rw_start_ = s; dmi_rw_end_ = e; }
    else if (uint8_t* q = mem_.direct(addr, false, s, e)) { dmi_ro_ = q; dmi_ro_start_ = s; dmi_ro_end_ = e; }
  }
  return mem_.read(addr, size, v, a);
}

bool Core::raw_write(uint32_t addr, unsigned size, uint32_t v, const MemAttrs& a) {
  if (addr >= 0xE0000000u && addr < 0xE0100000u) return ppb_write(addr, size, v, a.privileged, a.debug);
  if (cfg_.bitband && ((addr >= 0x22000000u && addr < 0x24000000u) || (addr >= 0x42000000u && addr < 0x44000000u))) {
    const uint32_t region = addr & 0xF0000000u;
    const uint32_t off = addr - (region | 0x02000000u);
    const uint32_t byte_addr = region | (off >> 5);
    const unsigned bitn = (off >> 2) & 7;
    uint32_t b = 0;
    if (!mem_.read(byte_addr, 1, b, a)) return false;   // locked read-modify-write
    b = (b & ~(1u << bitn)) | ((v & 1) << bitn);
    return mem_.write(byte_addr, 1, b, a);
  }
  if (addr >= dmi_rw_start_ && addr + size - 1 <= dmi_rw_end_) {
    uint8_t* p = dmi_rw_ + (addr - dmi_rw_start_);
    p[0] = static_cast<uint8_t>(v);
    if (size > 1) p[1] = static_cast<uint8_t>(v >> 8);
    if (size > 2) { p[2] = static_cast<uint8_t>(v >> 16); p[3] = static_cast<uint8_t>(v >> 24); }
    return true;
  }
  if (!a.debug) {
    uint32_t s, e;
    if (uint8_t* p = mem_.direct(addr, true, s, e)) {
      dmi_rw_ = p; dmi_rw_start_ = s; dmi_rw_end_ = e;
      return raw_write(addr, size, v, a);
    }
  }
  return mem_.write(addr, size, v, a);
}

uint32_t Core::mem_read(uint32_t addr, unsigned size, bool unpriv, bool excl) {
  MemAttrs a; a.privileged = privileged() && !unpriv; a.exclusive = excl;
  mpu_check(addr, false, a.privileged, false);
  uint32_t v = 0;
  if (size == 4 && (addr & 3)) {   // unaligned word: split into bytes (little endian)
    for (unsigned i = 0; i < 4; ++i) { uint32_t b; if (!raw_read(addr + i, 1, b, a)) throw FaultException{{kBusFault, cfsr::PRECISERR | cfsr::BFARVALID, addr + i, true}}; v |= (b & 0xFF) << (8 * i); }
    return v;
  }
  if (size == 2 && (addr & 1)) {
    for (unsigned i = 0; i < 2; ++i) { uint32_t b; if (!raw_read(addr + i, 1, b, a)) throw FaultException{{kBusFault, cfsr::PRECISERR | cfsr::BFARVALID, addr + i, true}}; v |= (b & 0xFF) << (8 * i); }
    return v;
  }
  if (!raw_read(addr, size, v, a)) throw FaultException{{kBusFault, cfsr::PRECISERR | cfsr::BFARVALID, addr, true}};
  if (size == 1) v &= 0xFF; else if (size == 2) v &= 0xFFFF;
  return v;
}

void Core::mem_write(uint32_t addr, unsigned size, uint32_t v, bool unpriv) {
  MemAttrs a; a.privileged = privileged() && !unpriv;
  mpu_check(addr, true, a.privileged, false);
  if ((size == 4 && (addr & 3)) || (size == 2 && (addr & 1))) {
    for (unsigned i = 0; i < size; ++i)
      if (!raw_write(addr + i, 1, (v >> (8 * i)) & 0xFF, a))
        throw FaultException{{kBusFault, cfsr::PRECISERR | cfsr::BFARVALID, addr + i, true}};
    return;
  }
  // NOTE: real M4 may report store bus errors as imprecise (write buffer); modelled as precise.
  if (!raw_write(addr, size, v, a)) throw FaultException{{kBusFault, cfsr::PRECISERR | cfsr::BFARVALID, addr, true}};
  if (excl_monitor_ && ((addr ^ excl_addr_) & ~3u) == 0) {}  // local monitor not cleared by own stores
}

uint32_t Core::mem_read_a(uint32_t addr, unsigned size, bool unpriv) {
  if (addr & (size - 1)) usage_fault(cfsr::UNALIGNED);
  return mem_read(addr, size, unpriv);
}
void Core::mem_write_a(uint32_t addr, unsigned size, uint32_t v, bool unpriv) {
  if (addr & (size - 1)) usage_fault(cfsr::UNALIGNED);
  mem_write(addr, size, v, unpriv);
}
uint32_t Core::mem_read_u(uint32_t addr, unsigned size, bool unpriv) {
  if ((addr & (size - 1)) && (ccr_ & 0x8)) usage_fault(cfsr::UNALIGNED);
  return mem_read(addr, size, unpriv);
}
void Core::mem_write_u(uint32_t addr, unsigned size, uint32_t v, bool unpriv) {
  if ((addr & (size - 1)) && (ccr_ & 0x8)) usage_fault(cfsr::UNALIGNED);
  mem_write(addr, size, v, unpriv);
}

uint16_t Core::fetch16(uint32_t addr) {
  if (addr >= fetch_start_ && addr + 1 <= fetch_end_) {
    const uint8_t* p = fetch_base_ + (addr - fetch_start_);
    return static_cast<uint16_t>(p[0] | (p[1] << 8));
  }
  mpu_check(addr, false, privileged(), true);
  MemAttrs a; a.privileged = privileged(); a.instruction = true;
  if (!(cfg_.mpu && (mpu_ctrl_ & 1)) && !(addr >= 0xE0000000u)) {
    uint32_t s, e;
    if (const uint8_t* p = mem_.direct(addr, false, s, e)) {
      if (!default_xn(s) && !default_xn(e)) { fetch_base_ = p; fetch_start_ = s; fetch_end_ = e; }
    }
  }
  uint32_t v = 0;
  if (!raw_read(addr, 2, v, a)) throw FaultException{{kBusFault, cfsr::IBUSERR, addr, false}};
  return static_cast<uint16_t>(v);
}

bool Core::debug_read(uint32_t addr, unsigned size, uint32_t& v) {
  MemAttrs a; a.debug = true;
  return raw_read(addr, size, v, a);
}
bool Core::debug_write(uint32_t addr, unsigned size, uint32_t v) {
  MemAttrs a; a.debug = true;
  fetch_start_ = 1; fetch_end_ = 0;   // code may have changed
  return raw_write(addr, size, v, a);
}

void Core::undefined() { usage_fault(cfsr::UNDEFINSTR); }
void Core::usage_fault(uint32_t b) { throw FaultException{{kUsageFault, b, 0, false}}; }

void Core::emit(const std::string& type, std::initializer_list<std::pair<const std::string, std::string>> kv) {
  if (!event_sink) return;
  dt::obs::Event e;
  e.time_s = now();
  e.source = "cpu";
  e.type = type;
  e.data = kv;
  event_sink(e);
}

}  // namespace dt::cpu::cortex_m4f
