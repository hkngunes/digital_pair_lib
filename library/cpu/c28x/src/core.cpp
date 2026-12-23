// SPDX-License-Identifier: Apache-2.0
// C28x core: reset, fetch/decode loop, RPT, interrupts (SPRU430 ch.3).
#include <algorithm>
#include <cstdio>

#include "core_internal.hpp"

namespace dt::cpu::c28x {

Core::Core(MemoryPort& mem, Config cfg) : mem_(mem), cfg_(cfg) { reset_registers(); }

void Core::reset_registers() {
  r_ = Regs{};
  // SPRU430 table 2-? (reset values): ACC=P=XT=XARn=0, SP=0x400, DP=0, ST0=0,
  // ST1=0x080B (INTM, DBGM, VMAP, M0M1MAP), IER=IFR=DBGIER=0, RPC=0.
  r_.sp = 0x0400;
  r_.st1 = 0x080B;
  stop_ = StopReason::None;
  nmi_pending_ = false;
  bus_error_ = false;
  rpt_pending_ = false;
  rptc_ = 0;
  rptb_active_ = false;
  rptb_stack_.clear();
  ret_pending_ = false;   // a step never waits for a return that a reset took away
}

void Core::reset() {
  reset_registers();
  uint32_t v = 0;
  const uint32_t base = cfg_.vmap1_vector_base;   // VMAP=1 after reset
  if (!mem_.read32(base, v, Access{AccessKind::Vector, VEC_RESET})) {
    emit("cpu_bus_error", {{"what", "reset vector fetch"}});
    stop_ = StopReason::BusError;
  }
  r_.pc = v & kAddrMask;
}

void Core::reset_to(uint32_t entry) {
  reset_registers();
  r_.pc = entry & kAddrMask;
}

int Core::ovc() const {
  int v = (r_.st0 >> st0::OVC_SHIFT) & 0x3F;
  return v & 0x20 ? v - 64 : v;
}

void Core::emit(const std::string& type, std::map<std::string, std::string> data) {
  if (!sink_) return;
  char b[16];
  std::snprintf(b, sizeof b, "0x%06x", r_.pc);
  data.emplace("pc", b);
  if (sym_) {
    std::string s = sym_(r_.pc);
    if (!s.empty()) data.emplace("symbol", s);
  }
  dt::obs::Event e{now_ ? now_() : 0.0, "c28x", type, std::move(data)};
  sink_(e);
}

void Core::raise_int(unsigned n) {
  if (n >= 1 && n <= 16) r_.ifr |= uint16_t(1u << (n - 1));
}

void Core::raise_nmi() { nmi_pending_ = true; }

bool Core::interrupt_pending() const {
  return nmi_pending_ || (!(r_.st1 & st1::INTM) && (r_.ifr & r_.ier));
}

// Context save (SPRU430 3.4, "Standard Operation for Maskable Interrupts"):
//   SP = SP + 1 (alignment word), then 32-bit pushes of T:ST0, AH:AL, PH:PL,
//   AR1:AR0, DP:ST1, DBGSTAT:IER, PC; INTM=DBGM=1, EALLOW=LOOP=IDLESTAT=0;
//   PC = vector. For a hardware/INTR maskable interrupt the IFR and IER bits of the
//   taken interrupt are cleared (IER is restored by IRET).
void Core::take_interrupt(unsigned vec, bool clear_ier) {
  const uint32_t ret = r_.pc;
  r_.sp = uint16_t(r_.sp + 1);
  push32((uint32_t(r_.t()) << 16) | r_.st0);
  push32(r_.acc);
  push32(r_.p);
  push32((uint32_t(r_.ar(1)) << 16) | r_.ar(0));
  push32((uint32_t(r_.dp) << 16) | r_.st1);
  push32((uint32_t(r_.dbgstat) << 16) | r_.ier);
  push32(ret);
  if (vec >= VEC_INT1 && vec <= VEC_RTOSINT) {
    const uint16_t bit = uint16_t(1u << (vec - 1));
    r_.ifr &= uint16_t(~bit);
    if (clear_ier) r_.ier &= uint16_t(~bit);
  }
  r_.st1 |= st1::INTM | st1::DBGM;
  r_.st1 &= uint16_t(~(st1::EALLOW | st1::LOOP | st1::IDLESTAT));
  if (rptb_stack_.size() < 64) rptb_stack_.push_back({rptb_start_, rptb_end_, rptb_count_, rptb_active_});
  rptb_active_ = false;
  if (vec >= VEC_INT1 && vec <= VEC_INT14) mem_.interrupt_ack(vec);
  const uint32_t base = (r_.st1 & st1::VMAP) ? cfg_.vmap1_vector_base : cfg_.vmap0_vector_base;
  uint32_t target = 0;
  if (!mem_.read32((base + 2 * vec) & kAddrMask, target, Access{AccessKind::Vector, uint8_t(vec)})) {
    emit("cpu_bus_error", {{"what", "vector fetch"}, {"vector", std::to_string(vec)}});
    stop_ = StopReason::BusError;
  }
  r_.pc = target & kAddrMask;
  if (sink_) emit("cpu_exception", {{"vector", std::to_string(vec)}, {"return", std::to_string(ret)}});
}

void Core::push32(uint32_t v) {
  // 32-bit stack writes use the even-aligned address (bit 0 ignored).
  write32(r_.sp & ~1u, v);
  r_.sp = uint16_t(r_.sp + 2);
}
uint32_t Core::pop32() {
  r_.sp = uint16_t(r_.sp - 2);
  return read32(r_.sp & ~1u);
}
void Core::push16(uint16_t v) {
  write16(r_.sp, v);
  r_.sp = uint16_t(r_.sp + 1);
}
uint16_t Core::pop16() {
  r_.sp = uint16_t(r_.sp - 1);
  return read16(r_.sp);
}

uint16_t Core::read16(uint32_t a) {
  uint16_t v = 0;
  if (!mem_.read16(a, v, dacc())) bus_fault(a, false);
  return v;
}
uint32_t Core::read32(uint32_t a) {
  uint32_t v = 0;
  if (!mem_.read32(a & ~1u, v, dacc())) bus_fault(a, false);
  return v;
}
void Core::write16(uint32_t a, uint16_t v) {
  if (!mem_.write16(a, v, dacc())) bus_fault(a, true);
}
void Core::write32(uint32_t a, uint32_t v) {
  if (!mem_.write32(a & ~1u, v, dacc())) bus_fault(a, true);
}
uint16_t Core::fetch16(uint32_t a) {
  uint16_t v = 0;
  if (!mem_.read16(a & kAddrMask, v, Access{AccessKind::Fetch, 0})) bus_fault(a, false);
  return v;
}

void Core::bus_fault(uint32_t a, bool write) {
  // The C28x has no bus-fault exception; a read of an unmapped address returns
  // undefined data. We report it (once per address burst) and go on, which is
  // what software observes on the device. Board models can halt on the event.
  if (!sink_) return;
  char b[16];
  std::snprintf(b, sizeof b, "0x%06x", a & kAddrMask);
  emit("cpu_bus_error", {{"address", b}, {"write", write ? "1" : "0"}});
}

unsigned Core::service_interrupts() {
  if (nmi_pending_) {
    nmi_pending_ = false;
    if (stop_ == StopReason::Idle) stop_ = StopReason::None;
    take_interrupt(VEC_NMI, false);
    return 8;
  }
  const uint16_t pend = r_.ifr & r_.ier;
  if (!pend) return 0;
  if (stop_ == StopReason::Idle) stop_ = StopReason::None;   // an enabled interrupt wakes IDLE
  if (r_.st1 & st1::INTM) return 0;
  // Priority: RTOSINT (bit 15) > INT1 .. INT14 > DLOGINT (bit 14) (SPRU430 table 3-1).
  unsigned vec = 0;
  if (pend & 0x8000) vec = VEC_RTOSINT;
  else {
    for (unsigned i = 0; i < 14; ++i)
      if (pend & (1u << i)) { vec = VEC_INT1 + i; break; }
    if (!vec && (pend & 0x4000)) vec = VEC_DLOGINT;
  }
  if (!vec) return 0;
  take_interrupt(vec, true);
  return 8;   // interrupt latency (model)
}

unsigned Core::step() {
  if (stop_ == StopReason::Halted || stop_ == StopReason::Estop || stop_ == StopReason::BusError) return 0;
  unsigned cyc = 0;
  if (!rpt_pending_) {   // RPT and the repeated instruction are not interruptible
    cyc = service_interrupts();
    if (cyc) { cycles_ += cyc; return cyc; }
  }
  if (stop_ == StopReason::Idle) { cycles_ += 1; return 1; }

  const uint32_t pc = r_.pc;
  const uint16_t w1 = fetch16(pc);
  uint16_t w2 = 0;
  mem_.read16((pc + 1) & kAddrMask, w2, Access{AccessKind::Fetch, 0});
  Decoded d = decode(w1, w2, cfg_.fpu32, cfg_.fpu64);
  if (!d.len) {
    // Undefined opcode: the C28x takes the illegal-instruction trap (ITRAP).
    char b[16];
    std::snprintf(b, sizeof b, "0x%04x", w1);
    emit("cpu_illegal", {{"opcode", b}});
    r_.pc = pc;   // ITRAP returns to the address of the illegal instruction
    take_interrupt(VEC_ILLEGAL, false);
    cycles_ += 9;
    return 9;
  }
  if (cfg_.trace && sink_) emit("insn", {{"text", format(d, pc)}});
  r_.pc = (pc + d.len) & kAddrMask;
  ++insns_;

  if (rpt_pending_) {
    rpt_pending_ = false;
    const int fl = opcode_flags(d.op);
    uint32_t count = rptc_ + 1;
    if (!fl) {
      emit("cpu_unsupported", {{"what", "instruction after RPT is not repeatable"}, {"insn", format(d, pc)}});
      count = 1;
    }
    in_repeat_ = true;
    repeat_index_ = 0;
    for (uint32_t i = 0; i < count; ++i) {
      repeat_index_ = i;
      cyc += execute(d, pc);
      if (stop_ != StopReason::None && stop_ != StopReason::Idle) break;
    }
    in_repeat_ = false;
    rptc_ = 0;
    cycles_ += cyc;
    return cyc;
  }
  cyc = execute(d, pc);
  // RPTB (FPU repeat block): loop back at the block end.
  if (rptb_active_ && r_.pc == rptb_end_) {
    if (rptb_count_ > 0) { --rptb_count_; r_.pc = rptb_start_; }
    else rptb_active_ = false;
  }
  cycles_ += cyc;
  return cyc;
}

uint64_t Core::run(uint64_t max_cycles) {
  const uint64_t start = cycles_;
  if (dbg_on_) {   // debugger in use; its state only changes between run() calls
    while (cycles_ - start < max_cycles) {
      if (stop_ == StopReason::Idle && !(r_.ifr & r_.ier) && !interrupt_pending()) {
        if (!debug_take_halt()) cycles_ = start + max_cycles;
        break;
      }
      if (!debug_run_one()) break;
    }
    return cycles_ - start;
  }
  while (cycles_ - start < max_cycles) {
    if (stop_ == StopReason::Idle && !interrupt_pending() && !(r_.ifr & r_.ier)) {
      cycles_ = start + max_cycles;   // nothing to do until an interrupt arrives
      break;
    }
    if (stop_ != StopReason::None && stop_ != StopReason::Idle) break;
    if (!step()) break;
  }
  return cycles_ - start;
}

// ---- debugger ------------------------------------------------------------------------------
void Core::debug_update() {
  dbg_on_ = dbg_halted_ || dbg_req_halt_ || step_mode_ != StepMode::None || !bp_.empty();
}

void Core::debug_stop(HaltReason why) {
  dbg_reason_ = why;
  dbg_halted_ = true;
  dbg_req_halt_ = false;
  step_mode_ = StepMode::None;
  ret_pending_ = false;
  ++dbg_halts_;
  debug_update();
}

void Core::debug_halt() {
  if (!dbg_halted_) dbg_req_halt_ = true;
  debug_update();
}

void Core::debug_continue() {
  if (dbg_halted_) {
    dbg_skip_ = true;                        // leave a breakpoint we are standing on, once: also
    skip_pc_ = r_.pc;                        // when an interrupt is served before that instruction
    skip_sp_ = r_.sp;
    if (stop_ != StopReason::BusError) stop_ = StopReason::None;   // IDLE ends, ESTOP0/1 is left behind
  }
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
  range_hi_ = hi > lo ? hi : lo + 1;
  step_over_ = over;
  step_skip_isr_ = skip_isr;
  debug_update();
}

bool Core::debug_set_breakpoint(uint32_t addr, bool on) {
  addr &= kAddrMask;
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

bool Core::is_call(uint32_t pc) {
  uint16_t w1 = 0, w2 = 0;
  const Access dbg{AccessKind::Debug, 0};
  mem_.read16(pc, w1, dbg);
  mem_.read16((pc + 1) & kAddrMask, w2, dbg);
  const Decoded d = decode(w1, w2, cfg_.fpu32, cfg_.fpu64);
  if (!d.len) return false;
  switch (d.op) {
    case OP_LCR: case OP_LCR_XARN: case OP_LC: case OP_LC_XAR7: case OP_FFC:
    case OP_TRAP: case OP_INTR: case OP_INTR_NMI: case OP_INTR_EMUINT: return true;
    default: return false;
  }
}

bool Core::debug_should_stop(bool running) {
  if (stop_ == StopReason::BusError && (dbg_req_halt_ || step_mode_ != StepMode::None)) {
    debug_stop(dbg_req_halt_ ? HaltReason::Request : HaltReason::Step);   // it will never run again
    return true;
  }
  const uint32_t pc = r_.pc;
  // A breakpoint means "before this instruction runs": only checked when it is about to run.
  const bool skip = dbg_skip_ && pc == skip_pc_ && r_.sp == skip_sp_;
  if (running && !skip && !bp_.empty() && std::find(bp_.begin(), bp_.end(), pc) != bp_.end()) {
    debug_stop(HaltReason::Breakpoint);
    return true;
  }
  if (rpt_pending_) return false;            // RPT and its instruction belong together
  if (dbg_req_halt_) { debug_stop(HaltReason::Request); return true; }
  // The stack grows upwards: a deeper call or a nested interrupt has a larger SP.
  if (ret_pending_ && pc == ret_addr_ && r_.sp <= ret_sp_) ret_pending_ = false;
  if (ret_pending_) return false;
  if ((step_mode_ == StepMode::Count && steps_left_ == 0) ||
      (step_mode_ == StepMode::Range && (pc < range_lo_ || pc >= range_hi_))) {
    debug_stop(HaltReason::Step);
    return true;
  }
  return false;
}

bool Core::debug_take_halt() {
  if (!dbg_halted_ && dbg_on_) debug_should_stop(false);
  return dbg_halted_;
}

unsigned Core::debug_run_one() {
  if (dbg_halted_ || debug_should_stop(true)) return 0;
  const uint32_t pc0 = r_.pc;
  const uint16_t sp0 = r_.sp;
  const bool stepping = step_mode_ != StepMode::None && !ret_pending_;
  unsigned cyc = 0;
  if (!rpt_pending_) {                        // as step(): a pending interrupt goes first
    cyc = service_interrupts();
    if (cyc) {
      cycles_ += cyc;
      if (stepping && step_skip_isr_) { ret_pending_ = true; ret_addr_ = pc0; ret_sp_ = sp0; }
      else if (stepping && step_mode_ == StepMode::Count && steps_left_) --steps_left_;
      return cyc;
    }
  }
  const bool over = stepping && step_mode_ == StepMode::Range && step_over_ &&
                    pc0 >= range_lo_ && pc0 < range_hi_ && is_call(pc0);
  uint32_t next = 0;
  if (over) disassemble(mem_, pc0, &next, cfg_.fpu32, cfg_.fpu64);
  cyc = step();
  if (pc0 == skip_pc_ && sp0 == skip_sp_) dbg_skip_ = false;
  if (stop_ == StopReason::Estop || stop_ == StopReason::Halted) {   // ESTOP0/1: a software breakpoint
    stop_ = StopReason::None;
    debug_stop(HaltReason::Breakpoint);
    return cyc;
  }
  if (!stepping) return cyc;
  if (step_mode_ == StepMode::Count) {
    if (steps_left_ && !rpt_pending_) --steps_left_;
  } else if (over && (r_.pc < range_lo_ || r_.pc >= range_hi_)) {
    ret_pending_ = true;
    ret_addr_ = (pc0 + next) & kAddrMask;
    ret_sp_ = sp0;
  }
  return cyc;
}

}  // namespace dt::cpu::c28x
