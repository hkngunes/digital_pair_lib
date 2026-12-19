// SPDX-License-Identifier: Apache-2.0
// Exception model: priorities, entry/return, faults, SysTick counting [ARM B1.5].
#include <cstdio>
#include <string>

#include "dt/cpu/cortex_m4f/core.hpp"
#include "core_internal.hpp"

namespace dt::cpu::cortex_m4f {
using namespace detail;

static std::string hex(uint32_t v) { char b[16]; std::snprintf(b, sizeof b, "0x%08X", v); return b; }

int Core::exc_priority(unsigned exc) const {
  switch (exc) {
    case kReset: return -3;
    case kNMI: return -2;
    case kHardFault: return -1;
    default: return prio_[exc];
  }
}
// Group priority: priority with the sub-priority field masked [ARM B1.5.4].
int Core::group_priority(int raw) const {
  if (raw < 0) return raw;
  const unsigned subgroup_bits = aircr_prigroup_ + 1;   // PRIGROUP n -> bits [n:0] are sub-priority
  const uint32_t mask = subgroup_bits >= 8 ? 0 : (0xFFu << subgroup_bits) & 0xFF;
  return static_cast<int>(static_cast<uint32_t>(raw) & mask);
}
// ExecutionPriority() [ARM B1.5.4]
int Core::execution_priority() const {
  int high = 256, boosted = 256;
  for (unsigned e = 2; e < num_exc_; ++e)
    if (active_[e]) { const int g = group_priority(exc_priority(e)); if (g < high) high = g; }
  if (basepri_ & 0xFF) boosted = group_priority(static_cast<int>(basepri_ & 0xFF));
  if (primask_ & 1) boosted = 0;
  if (faultmask_ & 1) boosted = -1;
  return boosted < high ? boosted : high;
}
bool Core::exc_enabled(unsigned exc) const {
  switch (exc) {
    case kMemManage: return shcsr_ & (1u << 16);
    case kBusFault: return shcsr_ & (1u << 17);
    case kUsageFault: return shcsr_ & (1u << 18);
    case kNMI: case kHardFault: case kSVCall: case kPendSV: case kSysTick: return true;
    case kDebugMon: return false;   // no debug monitor model
    default: return exc >= kIrq0 && exc < num_exc_ && enabled_[exc];
  }
}
// Highest-priority pending and enabled exception; ties -> lowest number.
unsigned Core::pending_highest(int& prio) const {
  unsigned best = 0;
  int bp = 1000;
  for (unsigned e = 2; e < num_exc_; ++e) {
    if (!pending_[e] || !exc_enabled(e)) continue;
    const int p = exc_priority(e);
    if (p < bp) { bp = p; best = e; }
  }
  prio = bp;
  return best;
}
bool Core::exception_pending(unsigned exc) const { return exc < num_exc_ && pending_[exc]; }
bool Core::exception_active(unsigned exc) const { return exc < num_exc_ && active_[exc]; }

bool Core::wake_eligible() const {
  // WFI wakes on a pending exception that would preempt if PRIMASK were 0 [ARM B1.5.19].
  int p;
  const unsigned e = pending_highest(p);
  if (!e) return false;
  int high = 256;
  for (unsigned x = 2; x < num_exc_; ++x)
    if (active_[x]) { const int g = group_priority(exc_priority(x)); if (g < high) high = g; }
  int boosted = 256;
  if (basepri_ & 0xFF) boosted = group_priority(static_cast<int>(basepri_ & 0xFF));
  if (faultmask_ & 1) boosted = -1;
  const int ep = boosted < high ? boosted : high;
  return group_priority(p) < ep || (scr_ & 0x10);   // SEVONPEND: any pending wakes (WFE)
}

bool Core::take_pending_exception() {
  int p;
  const unsigned e = pending_highest(p);
  if (!e || group_priority(p) >= execution_priority()) { pend_dirty_ = false; return false; }
  exception_entry(e, R_[15]);
  return true;
}

void Core::lockup(const char* why) {
  state_ = State::Lockup;
  emit("cpu_lockup", {{"reason", why}, {"pc", hex(R_[15])}});
}

bool Core::push_stack(uint32_t ret, unsigned exc) {
  const bool fpca = cfg_.fpu && (control_ & 4);
  const uint32_t framesize = fpca ? 0x68 : 0x20;
  const bool forcealign = fpca || (ccr_ & 0x200);
  const uint32_t spmask = ~static_cast<uint32_t>(forcealign ? 4 : 0);
  const bool thread_psp = ipsr_ == 0 && (control_ & 2);
  uint32_t sp = R_[13];
  const uint32_t align_bit = (sp & 4) && forcealign ? 1 : 0;
  sp = (sp - framesize) & spmask;
  R_[13] = sp;
  const uint32_t psr = (xpsr() & ~(1u << 9)) | (align_bit << 9);
  const uint32_t vals[8] = {R_[0], R_[1], R_[2], R_[3], R_[12], R_[14], ret, psr};
  MemAttrs a; a.privileged = privileged();
  bool ok = true;
  uint32_t fault_bits = 0;
  unsigned fault_exc = 0;
  auto store = [&](uint32_t addr, uint32_t v) {
    try {
      mpu_check(addr, true, a.privileged, false);
      if (!raw_write(addr, 4, v, a)) { ok = false; fault_exc = kBusFault; fault_bits = 1u << 12; }   // STKERR
    } catch (const FaultException&) { ok = false; fault_exc = kMemManage; fault_bits = 1u << 4; }      // MSTKERR
  };
  for (unsigned i = 0; i < 8; ++i) store(sp + 4 * i, vals[i]);
  if (fpca) {
    if (!(fpccr_ & (1u << 30))) {                       // LSPEN = 0: save now
      for (unsigned i = 0; i < 16; ++i) store(sp + 0x20 + 4 * i, sreg_[i]);
      store(sp + 0x60, fpscr_);
    } else {                                            // lazy: reserve space, UpdateFPCCR [ARM B1.5.7]
      fpcar_ = sp + 0x20;
      uint32_t f = fpccr_ & 0xC0000000u;
      f |= 1u;                                          // LSPACT
      if (ipsr_ == 0 && (control_ & 1)) f |= 1u << 1;   // USER
      if (ipsr_ == 0) f |= 1u << 3;                     // THREAD
      f |= 1u << 4;                                     // HFRDY
      const int ep = execution_priority();
      if (exc_enabled(kMemManage) && group_priority(prio_[kMemManage]) < ep) f |= 1u << 5;
      if (exc_enabled(kBusFault) && group_priority(prio_[kBusFault]) < ep) f |= 1u << 6;
      fpccr_ = f;
    }
  }
  (void)thread_psp;
  // EXC_RETURN [ARM B1.5.6]
  uint32_t lr = 0xFFFFFFE1u | (fpca ? 0 : 0x10);
  if (ipsr_ == 0) lr |= 0x8 | ((control_ & 2) ? 0x4 : 0);
  R_[14] = lr;
  if (!ok) {
    cfsr_ |= fault_bits;
    // Derived fault: pend it (escalates to HardFault if it cannot be taken) [ARM B1.5.15]
    if (exc_enabled(fault_exc) && fault_exc != exc) set_pending(fault_exc, true);
    else { hfsr_ |= 1u << 30; set_pending(kHardFault, true); }
  }
  return ok;
}

void Core::exception_entry(unsigned exc, uint32_t ret) {
  if (trace_exceptions) emit("cpu_exception", {{"event", "entry"}, {"exception", std::to_string(exc)}, {"return", hex(ret)}});
  push_stack(ret, exc);
  // Switch to handler mode / main stack.
  if (ipsr_ == 0 && (control_ & 2)) { sp_proc_ = R_[13]; R_[13] = sp_main_; }
  ipsr_ = exc;
  itstate_ = 0;
  if (cfg_.fpu) control_ &= ~4u;                        // FPCA = 0 on entry [ARM B1.5.6]
  control_ &= ~2u;                                      // SPSEL = 0
  active_[exc] = 1;
  pending_[exc] = 0;
  excl_monitor_ = false;
  event_reg_ = true;
  pend_dirty_ = true;
  uint32_t vec = 0;
  MemAttrs a;
  if (!raw_read(vtor_ + 4 * exc, 4, vec, a)) {
    if (exc == kHardFault || exc == kNMI) { lockup("vector read failed in HardFault/NMI"); return; }
    active_[exc] = 0;
    hfsr_ |= 1u << 1;                                   // VECTTBL
    exception_entry(kHardFault, ret);
    return;
  }
  tbit_ = (vec & 1) != 0;
  R_[15] = vec & ~1u;
  next_pc_ = R_[15];
  cycles_ += 12;                                        // [TRM 3.3.2] 12-cycle latency (zero wait state)
  systick_tick(12);
}

void Core::exception_return(uint32_t exc_return) {
  exc_return_done_ = true;
  const unsigned returning = ipsr_;
  auto invpc = [&]() {
    cfsr_ |= 1u << 18;                                  // INVPC
    R_[14] = exc_return;
    if (trace_exceptions) emit("cpu_fault", {{"type", "INVPC"}, {"exc_return", hex(exc_return)}});
    raise_fault({kUsageFault, 0, 0, false}, pc_);      // CFSR already set
    next_pc_ = R_[15];
  };
  const bool bad_ones = cfg_.fpu ? ((exc_return | 0x1F) != 0xFFFFFFFFu) : ((exc_return | 0xF) != 0xFFFFFFFFu);
  if (bad_ones || !active_[returning]) { invpc(); return; }
  int nested = 0;
  for (unsigned e = 1; e < num_exc_; ++e) nested += active_[e];
  const unsigned low = exc_return & 0xF;
  bool to_thread, use_psp;
  if (low == 0x1) { if (nested == 1) { invpc(); return; } to_thread = false; use_psp = false; }
  else if (low == 0x9 || low == 0xD) {
    if (nested != 1 && !(ccr_ & 1)) { invpc(); return; }   // NONBASETHRDENA
    to_thread = true; use_psp = low == 0xD;
  } else { invpc(); return; }
  // DeActivate
  active_[returning] = 0;
  if (returning != kNMI) faultmask_ = 0;
  if (returning >= kIrq0 && level_[returning]) pending_[returning] = 1;   // level still asserted: re-pend
  pend_dirty_ = true;
  // PopStack
  const bool ext = cfg_.fpu && !(exc_return & 0x10);
  const uint32_t framesize = ext ? 0x68 : 0x20;
  const bool forcealign = ext || (ccr_ & 0x200);
  sp_main_ = R_[13];                                    // handler mode: current SP is MSP
  const uint32_t frame = use_psp ? sp_proc_ : sp_main_;
  MemAttrs a;
  a.privileged = true;
  uint32_t v[8];
  bool ok = true;
  for (unsigned i = 0; i < 8; ++i) {
    try {
      mpu_check(frame + 4 * i, false, !to_thread || !(control_ & 1), false);  // privilege of the target mode
      if (!raw_read(frame + 4 * i, 4, v[i], a)) { ok = false; cfsr_ |= 1u << 11; }   // UNSTKERR
    } catch (const FaultException&) { ok = false; cfsr_ |= 1u << 3; }               // MUNSTKERR
  }
  if (!ok) {
    // Unstacking failed: the fault is taken with the original exception's state lost.
    ipsr_ = to_thread ? 0 : ipsr_;
    raise_fault({cfsr_ & (1u << 11) ? kBusFault : kMemManage, 0, 0, false}, exc_return);
    next_pc_ = R_[15];
    return;
  }
  if (ext) {
    if (fpccr_ & 1) {
      fpccr_ &= ~1u;                                    // LSPACT: registers still hold the context
    } else {
      for (unsigned i = 0; i < 16; ++i) { uint32_t x = 0; raw_read(frame + 0x20 + 4 * i, 4, x, a); sreg_[i] = x; }
      uint32_t x = 0; raw_read(frame + 0x60, 4, x, a); fpscr_ = x & 0xF7C0009Fu;
    }
  }
  if (cfg_.fpu) control_ = ext ? (control_ | 4) : (control_ & ~4u);
  R_[0] = v[0]; R_[1] = v[1]; R_[2] = v[2]; R_[3] = v[3]; R_[12] = v[4]; R_[14] = v[5];
  const uint32_t psr = v[7];
  const uint32_t spmask = ((psr >> 9) & 1) && forcealign ? 4 : 0;
  const uint32_t newsp = (frame + framesize) | spmask;
  if (use_psp) sp_proc_ = newsp; else sp_main_ = newsp;
  apsr_n_ = psr >> 31; apsr_z_ = (psr >> 30) & 1; apsr_c_ = (psr >> 29) & 1; apsr_v_ = (psr >> 28) & 1; apsr_q_ = (psr >> 27) & 1;
  ge_ = (psr >> 16) & 0xF;
  ipsr_ = psr & 0x1FF;
  tbit_ = (psr >> 24) & 1;
  itstate_ = static_cast<uint8_t>(((psr >> 25) & 3) | (((psr >> 10) & 0x3F) << 2));
  control_ = use_psp ? (control_ | 2) : (control_ & ~2u);
  R_[13] = (to_thread && use_psp) ? sp_proc_ : sp_main_;
  R_[15] = v[6] & ~1u;
  next_pc_ = R_[15];
  excl_monitor_ = false;
  event_reg_ = true;
  icycles_ += 10;                                       // [TRM 3.3.2]
  if (trace_exceptions) emit("cpu_exception", {{"event", "return"}, {"exception", std::to_string(returning)}, {"to", hex(R_[15])}});
  // Integrity checks after the pop
  if ((to_thread && ipsr_ != 0) || (!to_thread && ipsr_ == 0)) {
    cfsr_ |= 1u << 18;
    raise_fault({kUsageFault, 0, 0, false}, R_[15]);
    next_pc_ = R_[15];
    return;
  }
  if (to_thread && nested == 1 && (scr_ & 2)) {         // SLEEPONEXIT
    sleep_req_ = true; sleep_is_wfe_ = false;
  }
}

// Synchronous exception (SVC, BKPT->HardFault): taken now or escalated.
void Core::synchronous_exception(unsigned exc, uint32_t ret) {
  if (exc != kHardFault && group_priority(exc_priority(exc)) < execution_priority()) {
    exception_entry(exc, ret);
    return;
  }
  if (exc != kHardFault) hfsr_ |= 1u << 30;             // FORCED
  if (execution_priority() <= -1) { lockup("fault while in HardFault/NMI or FAULTMASK"); return; }
  exception_entry(kHardFault, ret);
}

void Core::raise_fault(const Fault& f, uint32_t ret) {
  cfsr_ |= f.cfsr_bits;
  if (f.exc == kMemManage && f.addr_valid) { mmfar_ = f.addr; cfsr_ |= 1u << 7; }
  if (f.exc == kBusFault && f.addr_valid) { bfar_ = f.addr; cfsr_ |= 1u << 15; }
  if (trace_exceptions) {
    char b[16]; std::snprintf(b, sizeof b, "0x%08X", f.cfsr_bits);
    emit("cpu_fault", {{"exception", std::to_string(f.exc)}, {"cfsr_bits", b}, {"pc", hex(ret)}, {"addr", hex(f.addr)}});
  }
  unsigned exc = f.exc;
  if (exc != kHardFault && exc_enabled(exc) && group_priority(exc_priority(exc)) < execution_priority()) {
    exception_entry(exc, ret);
    return;
  }
  // Escalate [ARM B1.5.15]
  if (execution_priority() <= -1) { R_[15] = ret; lockup("fault while in HardFault/NMI or FAULTMASK"); return; }
  if (exc != kHardFault) hfsr_ |= 1u << 30;             // FORCED
  exception_entry(kHardFault, ret);
}

// ---- external inputs --------------------------------------------------------
void Core::set_irq(unsigned n, bool level) {
  const unsigned e = kIrq0 + n;
  if (e >= num_exc_) return;
  const bool rising = level && !level_[e];
  level_[e] = level;
  if (rising) {                                         // convention I2: latch rising edge
    pending_[e] = 1;
    pend_dirty_ = true;
    if (trace_exceptions) emit("irq_change", {{"irq", std::to_string(n)}, {"level", "1"}});
  }
  if (state_ == State::Sleeping && pending_[e] && enabled_[e] && wake_eligible()) wake();
}

void Core::set_nmi(bool level) {
  if (level && !nmi_level_) { pending_[kNMI] = 1; pend_dirty_ = true; if (state_ == State::Sleeping) wake(); }
  nmi_level_ = level;
}

// ---- SysTick [ARM B3.3] -------------------------------------------------------
void Core::systick_tick(uint64_t cycles) {
  if (!(st_ctrl_ & 1)) return;
  uint64_t ticks;
  if (st_ctrl_ & 4) ticks = cycles;                     // CLKSOURCE = processor clock
  else {
    st_ref_frac_ += static_cast<double>(cycles) * cfg_.systick_ref_hz / cpu_hz_;
    ticks = static_cast<uint64_t>(st_ref_frac_);
    st_ref_frac_ -= static_cast<double>(ticks);
  }
  while (ticks > 0) {
    if (st_current_ == 0) {                             // reload (counter at 0 when enabled)
      st_current_ = st_reload_ & 0xFFFFFF;
      --ticks;
      continue;
    }
    if (ticks < st_current_) { st_current_ -= static_cast<uint32_t>(ticks); break; }
    ticks -= st_current_;
    st_current_ = 0;
    // 1 -> 0 transition: COUNTFLAG, maybe interrupt
    st_ctrl_ |= 1u << 16;
    if (st_ctrl_ & 2) {
      pending_[kSysTick] = 1;
      pend_dirty_ = true;
      if (state_ == State::Sleeping && wake_eligible()) wake();
    }
    if ((st_reload_ & 0xFFFFFF) == 0) break;            // RELOAD 0: counter stays at 0
    if (ticks == 0) break;
    st_current_ = st_reload_ & 0xFFFFFF;                // reload on next clock
    --ticks;
  }
}

uint64_t Core::cycles_until_timer_event() const {
  if (!(st_ctrl_ & 1) || !(st_ctrl_ & 2) || (st_reload_ & 0xFFFFFF) == 0) return UINT64_MAX;
  const uint64_t ticks = st_current_ == 0 ? (st_reload_ & 0xFFFFFF) + 1 : st_current_;
  if (st_ctrl_ & 4) return ticks;
  const double c = (static_cast<double>(ticks) - st_ref_frac_) * cpu_hz_ / cfg_.systick_ref_hz;
  return c < 1 ? 1 : static_cast<uint64_t>(c + 0.999999);
}

void Core::advance_idle(uint64_t cycles) {
  cycles_ += cycles;
  if (dwt_ctrl_ & 1) dwt_cyccnt_ += static_cast<uint32_t>(cycles);
  systick_tick(cycles);
}

}  // namespace dt::cpu::cortex_m4f
