// SPDX-License-Identifier: Apache-2.0
// C28x core: reset, fetch/decode loop, RPT, interrupts (SPRU430 ch.3).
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

}  // namespace dt::cpu::c28x
