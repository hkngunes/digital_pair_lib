// SPDX-License-Identifier: Apache-2.0
// TMS320C28x CPU core: instruction-set simulator (plain C++, no SystemC).
//
// Scope (see README.md / DOGRULAMA_NOTLARI.md):
//  - C28x object mode (OBJMODE=1) instruction set, AMODE=0 addressing (what the
//    TI C2000 compiler emits), incl. RPT, MAC family, 64-bit shifts, IQmath helpers.
//  - Interrupts: INT1..INT14, DLOGINT, RTOSINT, NMI, TRAP/INTR, illegal-instruction
//    trap (ITRAP), automatic context save/restore exactly as SPRU430 ch.3.
//  - Optional FPU32 (TMS320F2837x "FPU"): see fpu.cpp, enabled by Config::fpu32.
//  - Optional FPU64 (TMS320F2838x double precision): Config::fpu64 (implies FPU32).
//  - Not modelled (yet): AMODE=1 C2xLP addressing, VCU, TMU, the pipeline.
//
// Memory is WORD addressed (16-bit words). Program addresses are 22 bits, data
// addresses are 32 bits (XARn; e.g. EMIF1 CS0 at 0x80000000). 32-bit accesses
// ignore address bit 0 (the CPU aligns them to an even word address) and put the
// least significant word at the lower address.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "dt/obs/event.hpp"

namespace dt::cpu::c28x {

constexpr uint32_t kAddrMask = 0x3FFFFF;   // 22-bit address space

// What kind of access the core makes (memory systems may route on it).
enum class AccessKind : uint8_t {
  Data = 0,      // ordinary data read/write
  Fetch = 1,     // instruction fetch
  Vector = 2,    // interrupt vector fetch (32-bit); PIE intercepts when enabled
  Debug = 3,     // side-effect free (disassembler, debugger, loader)
};

struct Access {
  AccessKind kind = AccessKind::Data;
  uint8_t vector = 0;     // vector number for AccessKind::Vector (0..31)
  bool eallow = false;    // ST1.EALLOW at the time of the access (protected registers)
};

// Memory interface seen by the core. Return false = bus error (no response).
class MemoryPort {
 public:
  virtual ~MemoryPort() = default;
  virtual bool read16(uint32_t waddr, uint16_t& value, Access a) = 0;
  virtual bool write16(uint32_t waddr, uint16_t value, Access a) = 0;
  // 32-bit: waddr is already even. Default: two 16-bit accesses (LSW first).
  virtual bool read32(uint32_t waddr, uint32_t& value, Access a) {
    uint16_t lo = 0, hi = 0;
    if (!read16(waddr, lo, a) || !read16(waddr + 1, hi, a)) return false;
    value = (uint32_t(hi) << 16) | lo;
    return true;
  }
  virtual bool write32(uint32_t waddr, uint32_t value, Access a) {
    return write16(waddr, uint16_t(value), a) && write16(waddr + 1, uint16_t(value >> 16), a);
  }
  // Interrupt acknowledge for INT1..INT14 (n = 1..14), called right before the
  // vector fetch. A PIE model uses it; default does nothing.
  virtual void interrupt_ack(unsigned /*n*/) {}
};

// Status register bit positions (SPRU430 2.3/2.4).
namespace st0 {
constexpr uint16_t SXM = 1u << 0, OVM = 1u << 1, TC = 1u << 2, C = 1u << 3, Z = 1u << 4, N = 1u << 5, V = 1u << 6;
constexpr unsigned PM_SHIFT = 7, OVC_SHIFT = 10;
}  // namespace st0
namespace st1 {
constexpr uint16_t INTM = 1u << 0, DBGM = 1u << 1, PAGE0 = 1u << 2, VMAP = 1u << 3, SPA = 1u << 4, LOOP = 1u << 5,
                   EALLOW = 1u << 6, IDLESTAT = 1u << 7, AMODE = 1u << 8, OBJMODE = 1u << 9, M0M1MAP = 1u << 11,
                   XF = 1u << 12;
constexpr unsigned ARP_SHIFT = 13;
}  // namespace st1

// Architectural register file.
struct Regs {
  uint32_t acc = 0;        // AH:AL
  uint32_t p = 0;          // PH:PL
  uint32_t xt = 0;         // T:TL
  uint32_t xar[8] = {};    // XAR0..XAR7 (ARn = low 16 bits)
  uint32_t pc = 0;         // 22 bits
  uint32_t rpc = 0;        // 22 bits
  uint16_t sp = 0x0400;
  uint16_t dp = 0;
  uint16_t st0 = 0;
  uint16_t st1 = 0x080B;   // reset: INTM, DBGM, VMAP, M0M1MAP
  uint16_t ier = 0, ifr = 0, dbgier = 0;
  uint16_t dbgstat = 0;    // saved with IER on interrupts (debug status, model keeps 0)
  // FPU32 (only used when Config::fpu32)
  uint32_t rh[8] = {};     // R0H..R7H (IEEE single, raw bits; upper half of the FPU64 register)
  uint32_t rl[8] = {};     // R0L..R7L: lower half of the FPU64 register Rn = RnH:RnL (Config::fpu64)
  uint32_t stf = 0;        // FPU status
  uint32_t rb = 0;         // repeat block register (RPTB)
  // shadow set for SAVE/RESTORE (FPU fast context)
  uint32_t rh_shadow[8] = {};
  uint32_t stf_shadow = 0;

  uint16_t al() const { return uint16_t(acc); }
  uint16_t ah() const { return uint16_t(acc >> 16); }
  uint16_t ar(int n) const { return uint16_t(xar[n]); }
  uint16_t t() const { return uint16_t(xt >> 16); }
  uint16_t tl() const { return uint16_t(xt); }
};

struct Config {
  bool fpu32 = true;                 // F2837xD has FPU32 on both C28x cores
  bool fpu64 = false;                // F2838xD: FPU64 (double precision) on both C28x cores
  bool trace = false;                // emit an "insn" event per instruction (Trace level)
  uint32_t vmap1_vector_base = 0x3FFFC0;   // vector table when VMAP=1 (boot ROM)
  uint32_t vmap0_vector_base = 0x000000;   // vector table when VMAP=0
};

// Vector numbers (SPRU430 table 3-1).
enum Vec : uint8_t {
  VEC_RESET = 0, VEC_INT1 = 1, VEC_INT14 = 14, VEC_DLOGINT = 15, VEC_RTOSINT = 16, VEC_EMUINT = 17,
  VEC_NMI = 18, VEC_ILLEGAL = 19, VEC_USER1 = 20, VEC_USER12 = 31,
};

enum class StopReason : uint8_t { None, Idle, Estop, BusError, Halted };

// Decoded instruction (internal, but public so tools/tests can disassemble).
struct Decoded {
  uint16_t op = 0;          // index into the opcode table (see decode.cpp)
  uint8_t len = 0;          // 1 or 2 words (0 = undefined opcode)
  uint8_t loc = 0;          // loc16/loc32 field
  uint8_t ax = 0;           // 0 = AL, 1 = AH (or other 1-bit selector)
  uint8_t n = 0, m = 0;     // register numbers
  uint8_t shift = 0;        // shift / bit number / count
  uint8_t cond = 0;         // condition code
  uint32_t imm = 0;         // immediate (concatenated C bits)
  uint16_t w1 = 0, w2 = 0;  // raw words
  uint8_t fa = 0, fb = 0, fc = 0, fd = 0, fe = 0, ff = 0;   // FPU register fields
};

// Disassemble one instruction at word address (uses Debug reads). Returns the
// text and the length in words (1 or 2; 1 for undefined).
std::string disassemble(MemoryPort& mem, uint32_t waddr, unsigned* len_out = nullptr, bool fpu32 = true,
                        bool fpu64 = false);
// Decode from raw words (w2 may be anything if the instruction is 1 word).
Decoded decode(uint16_t w1, uint16_t w2, bool fpu32 = true, bool fpu64 = false);
std::string format(const Decoded& d, uint32_t addr);
const char* mnemonic_key(const Decoded& d);   // stable key, e.g. "ADD_ACC_LOC"

class Core {
 public:
  explicit Core(MemoryPort& mem, Config cfg = {});

  // Hardware reset (XRSn): registers to reset values, PC = vector 0 (RESET).
  void reset();
  // Reset registers but start at `entry` without fetching the reset vector
  // (used by the boot ROM model: "jump to flash entry point").
  void reset_to(uint32_t entry);

  // Execute one instruction (a repeated instruction counts as one step and
  // runs all its iterations). Takes a pending interrupt first if allowed.
  // Returns the number of CPU cycles consumed (model, see README).
  unsigned step();
  // Run until `max_cycles` are used, IDLE/ESTOP stops the core or halt().
  uint64_t run(uint64_t max_cycles);

  // Interrupt inputs. INT lines are latched into IFR (edge); the caller (PIE or
  // board) raises them. n = 1..14 (INT1..INT14), 15 DLOGINT, 16 RTOSINT.
  void raise_int(unsigned n);
  void raise_nmi();
  bool interrupt_pending() const;

  void halt() { stop_ = StopReason::Halted; }
  StopReason stop_reason() const { return stop_; }
  bool idle() const { return stop_ == StopReason::Idle; }
  void clear_stop() { stop_ = StopReason::None; }

  Regs& regs() { return r_; }
  const Regs& regs() const { return r_; }
  uint64_t cycles() const { return cycles_; }
  uint64_t instructions() const { return insns_; }
  const Config& config() const { return cfg_; }

  // Observability: events "cpu_exception", "cpu_illegal", "cpu_unsupported",
  // "cpu_bus_error", "cpu_estop", "insn" (trace).
  void set_event_sink(dt::obs::EventSink s) { sink_ = std::move(s); }
  void set_time_source(std::function<double()> f) { now_ = std::move(f); }
  // Optional symbol lookup for traces (address -> name), e.g. from the .out loader.
  void set_symbolizer(std::function<std::string(uint32_t)> f) { sym_ = std::move(f); }
  // Called after an ESTOP0/ESTOP1 (software breakpoint). Default: stop the core.
  void set_estop_handler(std::function<void(Core&)> f) { estop_ = std::move(f); }

  // ---- debugger: halt / step / breakpoints (added 2026-12-23) ----------------
  // The same run control as cortex_m4f's Core::debug_* (library/monitor/README.md "Debug"), at
  // instruction boundaries. The run loops (Core::run, c2000 DeviceBase::run_for, C28x wrapper) ask
  // debug_active() once and then call debug_run_one() instead of step(), so nothing is added to
  // the normal loop. RPT and the instruction it repeats run as one step.
  // Debug state survives a reset: a halt or a breakpoint set before it holds at the entry point.
  enum class HaltReason : uint8_t { None, Request, Breakpoint, Step };
  void debug_halt();                         // stop before the next instruction (also in IDLE)
  // Run on: the instruction at PC runs even if it has a breakpoint. Leaves IDLE and an
  // ESTOP0/ESTOP1 stop; a core stopped by a bus error stays stopped.
  void debug_continue();
  // Run n instructions, then stop. An interrupt entry counts as one step unless skip_isr: then
  // the handler runs to its IRET as part of the step.
  void debug_step(unsigned n = 1, bool skip_isr = true);
  // Run while lo <= PC < hi (word addresses). over: a call (LCR, LC, FFC, TRAP, INTR) out of the
  // range runs to its return; skip_isr: same for interrupts. Stops on the first PC outside.
  void debug_step_range(uint32_t lo, uint32_t hi, bool over, bool skip_isr = true);
  bool debug_set_breakpoint(uint32_t waddr, bool on);   // false: table full (kMaxBreakpoints)
  void debug_clear_breakpoints();
  const std::vector<uint32_t>& debug_breakpoints() const { return bp_; }
  bool debug_halted() const { return dbg_halted_; }
  bool debug_active() const { return dbg_on_; }   // any halt, step or breakpoint in use
  HaltReason debug_reason() const { return dbg_reason_; }
  uint64_t debug_halt_count() const { return dbg_halts_; }   // +1 on every halt (a GUI waits for it)
  // While no instruction is about to run (IDLE, core held): turns a pending halt request or a
  // finished step into "halted"; true if the core is halted now.
  bool debug_take_halt();
  // step() with the debugger's checks; 0 cycles = halted (or stopped), nothing ran.
  unsigned debug_run_one();
  static constexpr unsigned kMaxBreakpoints = 16;

  // Helpers for tests/tools.
  uint16_t st0_pm() const { return (r_.st0 >> st0::PM_SHIFT) & 7; }
  int ovc() const;   // signed 6-bit overflow counter

  // ---- internal (used by the execution units in src/) ----
  struct Ea;  // effective operand
  MemoryPort& mem() { return mem_; }
  void emit(const std::string& type, std::map<std::string, std::string> data);

 private:
  friend struct Exec;
  friend struct Fpu;
  void reset_registers();
  void take_interrupt(unsigned vec, bool clear_ier);
  unsigned service_interrupts();
  unsigned execute(const Decoded& d, uint32_t pc);
  // memory helpers (word addresses; 32-bit ones align to even)
  uint16_t read16(uint32_t a);
  uint32_t read32(uint32_t a);
  void write16(uint32_t a, uint16_t v);
  void write32(uint32_t a, uint32_t v);
  uint16_t fetch16(uint32_t a);
  Access dacc() const { return Access{AccessKind::Data, 0, (r_.st1 & st1::EALLOW) != 0}; }
  void push32(uint32_t v);
  uint32_t pop32();
  void push16(uint16_t v);
  uint16_t pop16();
  void bus_fault(uint32_t a, bool write);
  bool rpt_pending_ = false;
  bool in_repeat_ = false;
  uint32_t repeat_index_ = 0;

  MemoryPort& mem_;
  Config cfg_;
  Regs r_;
  uint64_t cycles_ = 0, insns_ = 0;
  StopReason stop_ = StopReason::None;
  bool nmi_pending_ = false;
  bool bus_error_ = false;
  uint32_t rptc_ = 0;           // RPT counter (hidden)
  dt::obs::EventSink sink_;
  std::function<double()> now_;
  std::function<std::string(uint32_t)> sym_;
  std::function<void(Core&)> estop_;
  unsigned unsupported_reports_ = 0;
  // RPTB (FPU repeat block) state
  uint32_t rptb_start_ = 0, rptb_end_ = 0;
  uint32_t rptb_count_ = 0;
  bool rptb_active_ = false;
  struct RptbState { uint32_t start, end, count; bool active; };
  std::vector<RptbState> rptb_stack_;   // saved on interrupt entry, restored by IRET
  // debugger state (debug_* above); at the end so the members the normal loop uses stay together
  enum class StepMode : uint8_t { None, Count, Range };
  bool dbg_on_ = false;            // anything below active
  bool dbg_halted_ = false, dbg_req_halt_ = false, dbg_skip_ = false;
  HaltReason dbg_reason_ = HaltReason::None;
  uint64_t dbg_halts_ = 0;
  StepMode step_mode_ = StepMode::None;
  uint64_t steps_left_ = 0;
  uint32_t range_lo_ = 0, range_hi_ = 0;
  bool step_over_ = false, step_skip_isr_ = true;
  bool ret_pending_ = false;       // a call or interrupt left the step: run until it returns
  uint32_t ret_addr_ = 0;
  uint16_t ret_sp_ = 0;
  uint32_t skip_pc_ = 0;           // dbg_skip_: where the breakpoint is passed over
  uint16_t skip_sp_ = 0;
  std::vector<uint32_t> bp_;
  void debug_update();
  void debug_stop(HaltReason why);
  bool debug_should_stop(bool running);
  bool is_call(uint32_t pc);       // the instruction at pc is a call or software interrupt
};

}  // namespace dt::cpu::c28x
