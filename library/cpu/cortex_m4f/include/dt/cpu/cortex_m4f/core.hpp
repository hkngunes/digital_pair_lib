// SPDX-License-Identifier: Apache-2.0
// Cortex-M4F instruction set simulator (ARMv7E-M + FPv4-SP-D16), plain C++.
//
// References (marked in comments as [ARM x.y] and [TM4C x.y]):
//   [ARM]  ARMv7-M Architecture Reference Manual, ARM DDI 0403E
//   [TRM]  Cortex-M4 Technical Reference Manual r0p1, ARM DDI 0439B (cycle counts, IDs)
//   [TM4C] TI Tiva TM4C123GH6PM Microcontroller Data Sheet, SPMS376E
//
// The core owns the Private Peripheral Bus (0xE0000000-0xE00FFFFF): SCS with
// NVIC, SCB, SysTick, MPU, FPU control, plus a minimal DWT cycle counter.
// Everything else goes through MemoryPort (the SystemC wrapper maps that onto a
// TLM-2.0 initiator socket). Bit-band aliases (0x22000000, 0x42000000) are
// translated here, because on Cortex-M4 they are implemented in the core's bus
// matrix [ARM B3.1, TRM 3.7].
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "dt/obs/event.hpp"

namespace dt::cpu::cortex_m4f {

struct MemAttrs {
  bool privileged = true;
  bool instruction = false;
  bool exclusive = false;
  bool debug = false;
};

// Bus seen by the core (everything outside the PPB).
class MemoryPort {
 public:
  virtual ~MemoryPort() = default;
  // size is 1, 2 or 4. Return false on a bus error (any non-OK TLM response).
  virtual bool read(uint32_t addr, unsigned size, uint32_t& value, const MemAttrs& a) = 0;
  virtual bool write(uint32_t addr, unsigned size, uint32_t value, const MemAttrs& a) = 0;
  // Optional fast path: pointer to host memory for [start,end] containing addr.
  // Return nullptr when not available. 'for_write' asks for a writable region.
  virtual uint8_t* direct(uint32_t /*addr*/, bool /*for_write*/, uint32_t& /*start*/, uint32_t& /*end*/) {
    return nullptr;
  }
};

struct Config {
  uint32_t cpuid = 0x410FC241;     // [TRM 3.2] r0p1; TM4C123GH6PM CPUID reads 0x410FC241 [TM4C 3.4]
  unsigned num_irq = 139;          // external interrupt inputs; TM4C123GH6PM vector table goes to IRQ 138 [TM4C 2.5.2 Table 2-9]
  unsigned prio_bits = 3;          // implemented priority bits [TM4C 3.4: 8 levels]
  bool fpu = true;                 // FPv4-SP-D16
  bool mpu = true;
  unsigned mpu_regions = 8;        // [TM4C 3.1.4]
  double systick_ref_hz = 4.0e6;   // CLKSOURCE=0: PIOSC/4 = 4 MHz [TM4C 3.1.1]
  uint32_t systick_calib = 0;      // STCALIB reads 0 on TM4C (no calibration value)? see README (unverified)
  uint32_t reset_vtor = 0;         // VTOR after reset
  bool bitband = true;
  bool semihosting = false;        // BKPT 0xAB semihosting (test aid; real chip -> HardFault)
  bool unaligned_trap_reset = false;  // CCR.UNALIGN_TRP reset value
};

// Lightweight result of one run() call.
enum class State { Running, Sleeping, Lockup, Halted };

class Core {
 public:
  Core(const Config& cfg, MemoryPort& mem);   // state is Halted until reset() is called

  // ---- control --------------------------------------------------------------
  void reset();                              // power-on / system reset: SP, PC from vector table
  // Execute until 'budget' cycles are spent, the core sleeps (WFI/WFE),
  // locks up or halts. Returns cycles consumed (>= 1 unless not Running).
  uint64_t run(uint64_t budget);
  uint64_t step() { return run(1); }         // exactly one instruction (or exception entry)
  // Ask run() to return after the instruction in progress (wrapper: sync after a peripheral
  // write so the peripheral's interrupt line update is seen before the next instruction).
  // Added 2026-12-18 by the board-integration thread.
  void end_run() { end_run_ = true; }
  State state() const { return state_; }
  void wake();                               // leave sleep (wrapper calls on event)
  // Sleeping core: cycles the wrapper may skip until SysTick would fire (UINT64_MAX = never).
  uint64_t cycles_until_timer_event() const;
  void advance_idle(uint64_t cycles);        // time passes while sleeping (SysTick keeps counting)

  // ---- environment ----------------------------------------------------------
  void set_irq(unsigned n, bool level);      // external interrupt input (convention I1/I2)
  void set_nmi(bool level);
  void set_cpu_hz(double hz) { cpu_hz_ = hz; }
  double cpu_hz() const { return cpu_hz_; }
  uint64_t cycle_count() const { return cycles_; }
  uint64_t instruction_count() const { return instret_; }

  // ---- observation / debug --------------------------------------------------
  uint32_t r(unsigned n) const;              // R0-R15 (R13 = current SP, R15 = PC of next instruction)
  void set_r(unsigned n, uint32_t v);
  uint32_t xpsr() const;
  uint32_t msp() const;
  uint32_t psp() const;
  uint32_t control() const { return control_; }
  uint32_t primask() const { return primask_; }
  uint32_t faultmask() const { return faultmask_; }
  uint32_t basepri() const { return basepri_; }
  float s(unsigned n) const;
  uint32_t s_bits(unsigned n) const { return sreg_[n]; }
  void set_s_bits(unsigned n, uint32_t v) { sreg_[n] = v; }
  uint32_t fpscr() const { return fpscr_; }
  unsigned current_exception() const { return ipsr_; }
  bool exception_pending(unsigned exc) const;
  bool exception_active(unsigned exc) const;
  // Debug memory access through the core's view (PPB + bit-band + bus).
  bool debug_read(uint32_t addr, unsigned size, uint32_t& v);
  bool debug_write(uint32_t addr, unsigned size, uint32_t v);
  void invalidate_dmi();                     // forget cached host pointers (wrapper calls on DMI invalidation)

  // ---- debugger: halt / step / breakpoints (added 2026-12-19) ----------------
  // Run control at instruction boundaries, like the core's halting debug. While nothing below
  // is in use run() pays one bool test per instruction. A halted core returns from run() at
  // once; the wrapper decides what "halted" means for the rest of the board (cortex_m4f_sc.hpp).
  // Debug state survives reset(), so a halt requested before reset stops at the reset vector.
  enum class HaltReason : uint8_t { None, Request, Breakpoint, Step };
  void debug_halt();                         // stop before the next instruction (also while sleeping)
  void debug_continue();                     // run on (the instruction at PC runs even if it has a breakpoint)
  // Run n instructions, then stop. An exception entry counts as one step unless skip_isr:
  // then the handler runs to its return as part of the step (OpenOCD "maskisr" behaviour).
  void debug_step(unsigned n = 1, bool skip_isr = true);
  // Run while lo <= PC < hi (source line stepping). over: a call (BL/BLX) out of the range
  // runs to its return; skip_isr: same for interrupts. Stops on the first PC outside the range.
  void debug_step_range(uint32_t lo, uint32_t hi, bool over, bool skip_isr = true);
  bool debug_set_breakpoint(uint32_t addr, bool on);   // false: table full (kMaxBreakpoints)
  void debug_clear_breakpoints();
  const std::vector<uint32_t>& debug_breakpoints() const { return bp_; }
  bool debug_halted() const { return dbg_halted_; }
  bool debug_active() const { return dbg_on_; }   // any halt, step or breakpoint in use
  bool debug_halt_pending() const { return dbg_req_halt_; }
  HaltReason debug_reason() const { return dbg_reason_; }
  uint64_t debug_halt_count() const { return dbg_halts_; }   // +1 on every halt (a GUI waits for it)
  // Wrapper: called while the core does not run (sleeping, lockup). Turns a pending halt
  // request or a finished step into "halted"; true if the core is halted now.
  bool debug_take_halt();
  static constexpr unsigned kMaxBreakpoints = 16;   // more than the 6 of the real FPB: the twin is not limited

  // Callbacks
  std::function<void(const dt::obs::Event&)> event_sink;     // cpu_exception, cpu_lockup, ...
  std::function<void()> on_sysresetreq;                       // AIRCR.SYSRESETREQ
  std::function<void(int)> on_semihost_exit;                  // semihosting SYS_EXIT
  std::function<void(const std::string&)> on_semihost_write;  // semihosting console output
  std::function<double()> time_now_s;                         // for event time stamps
  bool trace_exceptions = true;
  bool trace_instructions = false;                            // very slow; "insn" events

  // Exception numbers [ARM B1.5.2]
  enum Exc : unsigned {
    kReset = 1, kNMI = 2, kHardFault = 3, kMemManage = 4, kBusFault = 5, kUsageFault = 6,
    kSVCall = 11, kDebugMon = 12, kPendSV = 14, kSysTick = 15, kIrq0 = 16
  };

 private:
  // ---- types ----
  struct Fault {             // raised by memory/decode helpers, handled in run()
    unsigned exc = 0;        // kMemManage / kBusFault / kUsageFault / kHardFault
    uint32_t cfsr_bits = 0;  // bit(s) to set in CFSR
    uint32_t addr = 0;
    bool addr_valid = false;
  };
  struct FaultException { Fault f; };

  // ---- state ----
  Config cfg_;
  MemoryPort& mem_;
  State state_ = State::Running;
  double cpu_hz_ = 16e6;
  uint64_t cycles_ = 0, instret_ = 0;

  std::array<uint32_t, 16> R_{};   // R13 = current SP
  uint32_t sp_main_ = 0, sp_proc_ = 0;
  bool apsr_n_ = false, apsr_z_ = false, apsr_c_ = false, apsr_v_ = false, apsr_q_ = false;
  uint32_t ge_ = 0;
  uint32_t ipsr_ = 0;
  uint8_t itstate_ = 0;
  bool tbit_ = true;
  uint32_t control_ = 0, primask_ = 0, faultmask_ = 0, basepri_ = 0;
  bool event_reg_ = false;
  bool excl_monitor_ = false;
  uint32_t excl_addr_ = 0;

  // FPU
  std::array<uint32_t, 32> sreg_{};
  uint32_t fpscr_ = 0;
  uint32_t cpacr_ = 0, fpccr_ = 0xC0000000u, fpcar_ = 0, fpdscr_ = 0;

  // NVIC / SCB
  unsigned num_exc_ = 0;           // 16 + num_irq
  std::vector<uint8_t> pending_, active_, enabled_, prio_, level_;  // per exception number
  uint32_t vtor_ = 0, aircr_prigroup_ = 0, scr_ = 0, ccr_ = 0x200, shcsr_ = 0;
  uint32_t cfsr_ = 0, hfsr_ = 0, mmfar_ = 0, bfar_ = 0, afsr_ = 0, actlr_ = 0;
  bool nmi_level_ = false;
  bool pend_dirty_ = true;
  uint32_t demcr_ = 0, dwt_ctrl_ = 0x40000000, dwt_cyccnt_ = 0;

  // SysTick
  uint32_t st_ctrl_ = 0, st_reload_ = 0, st_current_ = 0;
  double st_ref_frac_ = 0.0;

  // MPU
  uint32_t mpu_ctrl_ = 0, mpu_rnr_ = 0;
  std::array<uint32_t, 16> mpu_rbar_{}, mpu_rasr_{};

  // current instruction
  uint32_t pc_ = 0;           // address of the executing instruction
  uint32_t next_pc_ = 0;
  bool pc_written_ = false;
  uint64_t icycles_ = 0;
  bool exc_return_done_ = false;   // exception return happened inside this instruction
  unsigned sync_exc_ = 0;          // SVC / BKPT-HardFault taken after the instruction completes
  bool sleep_req_ = false;         // WFI/WFE executed
  bool sleep_is_wfe_ = false;

  // ---- helpers (core.cpp) ----
  void execute_one();
  void exec16(uint16_t hw);
  void exec32(uint16_t hw1, uint16_t hw2);
  void exec32_dp_modimm(uint16_t hw1, uint16_t hw2);
  void exec32_dp_plainimm(uint16_t hw1, uint16_t hw2);
  void exec32_branch_misc(uint16_t hw1, uint16_t hw2);
  void exec32_ldst_multiple(uint16_t hw1, uint16_t hw2);
  void exec32_ldst_dual_excl(uint16_t hw1, uint16_t hw2);
  void exec32_dp_shiftreg(uint16_t hw1, uint16_t hw2);
  void exec32_ldst_single(uint16_t hw1, uint16_t hw2);
  void exec32_dp_reg(uint16_t hw1, uint16_t hw2);
  void exec32_mul(uint16_t hw1, uint16_t hw2);
  void exec32_long_mul(uint16_t hw1, uint16_t hw2);
  void exec32_coproc(uint16_t hw1, uint16_t hw2);     // fpu.cpp
  void exec_parallel_addsub(uint32_t op1, uint32_t op2, unsigned d, unsigned n, unsigned m);
  void exec_misc_ops(uint32_t op1, uint32_t op2, unsigned d, unsigned n, unsigned m);
  [[noreturn]] void undefined();
  [[noreturn]] void usage_fault(uint32_t bit);

  bool condition_passed(unsigned cond) const;
  unsigned current_cond() const;
  bool in_it_block() const { return (itstate_ & 0xF) != 0; }
  bool last_in_it_block() const { return (itstate_ & 0xF) == 0x8; }
  void it_advance();

  uint32_t reg(unsigned n) const { return n == 15 ? pc_ + 4 : R_[n]; }
  void set_reg(unsigned n, uint32_t v);        // R15 -> BranchWritePC
  void branch_to(uint32_t a) { next_pc_ = a & ~1u; pc_written_ = true; }
  void bx_write_pc(uint32_t a);
  void load_write_pc(uint32_t a) { bx_write_pc(a); }
  void alu_write_pc(uint32_t a) { branch_to(a); }
  void set_nzcv(uint32_t res, bool c, bool v) { apsr_n_ = res >> 31; apsr_z_ = res == 0; apsr_c_ = c; apsr_v_ = v; }
  void set_nzc(uint32_t res, bool c) { apsr_n_ = res >> 31; apsr_z_ = res == 0; apsr_c_ = c; }
  void set_nz(uint32_t res) { apsr_n_ = res >> 31; apsr_z_ = res == 0; }
  bool privileged() const { return ipsr_ != 0 || !(control_ & 1); }
  void write_sp_select(bool process);
  uint32_t read_special(unsigned sysm);
  void write_special(unsigned sysm, unsigned mask, uint32_t v);

  // memory (core.cpp)
  uint32_t mem_read(uint32_t addr, unsigned size, bool unpriv = false, bool excl = false);
  void mem_write(uint32_t addr, unsigned size, uint32_t v, bool unpriv = false);
  uint32_t mem_read_a(uint32_t addr, unsigned size, bool unpriv = false);  // MemA: alignment checked
  void mem_write_a(uint32_t addr, unsigned size, uint32_t v, bool unpriv = false);
  uint32_t mem_read_u(uint32_t addr, unsigned size, bool unpriv = false);  // MemU: UNALIGN_TRP
  void mem_write_u(uint32_t addr, unsigned size, uint32_t v, bool unpriv = false);
  bool raw_read(uint32_t addr, unsigned size, uint32_t& v, const MemAttrs& a);
  bool raw_write(uint32_t addr, unsigned size, uint32_t v, const MemAttrs& a);
  uint16_t fetch16(uint32_t addr);
  void mpu_check(uint32_t addr, bool write, bool priv, bool ifetch);
  bool default_xn(uint32_t addr) const;
  // fast instruction fetch cache (DMI)
  const uint8_t* fetch_base_ = nullptr;
  uint32_t fetch_start_ = 1, fetch_end_ = 0;
  uint8_t* dmi_rw_ = nullptr; uint32_t dmi_rw_start_ = 1, dmi_rw_end_ = 0;
  const uint8_t* dmi_ro_ = nullptr; uint32_t dmi_ro_start_ = 1, dmi_ro_end_ = 0;

  // PPB / SCS (scs.cpp)
  bool ppb_read(uint32_t addr, unsigned size, uint32_t& v, bool priv, bool debug);
  bool ppb_write(uint32_t addr, unsigned size, uint32_t v, bool priv, bool debug);
  uint32_t scs_read32(uint32_t off, bool& ok);
  void scs_write32(uint32_t off, uint32_t v, bool& ok);
  uint32_t icsr_read() const;

  // exceptions (exceptions.cpp)
  int exc_priority(unsigned exc) const;        // raw priority (negative for fixed)
  int group_priority(int raw) const;
  int execution_priority() const;
  bool exc_enabled(unsigned exc) const;
  unsigned pending_highest(int& prio) const;
  void set_pending(unsigned exc, bool v) { pending_[exc] = v; pend_dirty_ = true; }
  bool take_pending_exception();
  void exception_entry(unsigned exc, uint32_t return_address);
  void exception_return(uint32_t exc_return);
  void raise_fault(const Fault& f, uint32_t return_address);
  void synchronous_exception(unsigned exc, uint32_t return_address);
  bool wake_eligible() const;
  void lockup(const char* why);
  bool push_stack(uint32_t return_address, unsigned exc);
  void systick_tick(uint64_t cycles);
  void emit(const std::string& type, std::initializer_list<std::pair<const std::string, std::string>> kv);
  double now() const { return time_now_s ? time_now_s() : static_cast<double>(cycles_) / cpu_hz_; }
  void semihosting();

  // FPU (fpu.cpp)
  void fp_check_enabled();
  void fp_preserve_lazy();
  void fp_data_processing(uint16_t hw1, uint16_t hw2);
  void fp_ldst(uint16_t hw1, uint16_t hw2);
  void fp_xfer(uint16_t hw1, uint16_t hw2);
  friend struct FpOps;
  bool end_run_ = false;   // see end_run()

  // debugger state (debug_* above)
  enum class StepMode : uint8_t { None, Count, Range };
  bool dbg_on_ = false;            // anything below active: run() takes the slow path
  bool dbg_halted_ = false, dbg_req_halt_ = false, dbg_skip_ = false;
  HaltReason dbg_reason_ = HaltReason::None;
  uint64_t dbg_halts_ = 0;
  StepMode step_mode_ = StepMode::None;
  uint64_t steps_left_ = 0;
  uint32_t range_lo_ = 0, range_hi_ = 0;
  bool step_over_ = false, step_skip_isr_ = true;
  bool ret_pending_ = false;       // a call or interrupt left the step: run until it returns
  uint32_t ret_addr_ = 0, ret_sp_ = 0, ret_ipsr_ = 0;
  std::vector<uint32_t> bp_;
  void debug_update();
  bool debug_should_stop(bool running);
  bool debug_run_one();            // one instruction or exception entry with the checks; true = halted
  uint64_t run_debug(uint64_t budget);   // run() while the debugger is in use
};

}  // namespace dt::cpu::cortex_m4f
