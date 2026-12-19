// SPDX-License-Identifier: Apache-2.0
// SystemC/TLM-2.0 component around dt::cpu::cortex_m4f::Core.
//
// Ports (manifest.yaml is the reference; all optional except bus):
//   bus          TLM-2.0 initiator (convention B1..B8 in library/common); everything
//                outside 0xE0000000-0xE00FFFFF and the bit-band aliases goes here
//   irq[i]       IRQ inputs, i = 0..num_irq-1 (level, high = asserted; rising edge latched)
//   nmi          NMI input
//   clk_hz       processor clock frequency (Hz); if unbound the cpu_hz parameter is used
//   rst          reset input (true = held in reset)
//   sysresetreq  pulse when software writes AIRCR.SYSRESETREQ
//   lockup       true while the core is in lockup
//   sleeping     true while the core sleeps (WFI/WFE)
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/tlm_quantumkeeper.h>

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "dt/common/clock.hpp"
#include "dt/common/irq.hpp"
#include "dt/common/signal.hpp"
#include "dt/cpu/cortex_m4f/core.hpp"
#include "dt/obs/hub.hpp"

namespace dt::cpu::cortex_m4f {

struct Params {
  Config core;                    // see core.hpp; manifest params map 1:1
  double cpu_hz = 16.0e6;         // used when clk_hz is not bound (TM4C reset clock: PIOSC 16 MHz)
  double quantum_s = 1.0e-6;      // LT quantum (global quantum is used if larger)
  uint32_t master_id = 0;         // BusAttr.master_id
  bool reset_on_sysresetreq = true;   // reset the core itself on SYSRESETREQ
  bool trace_instructions = false;
  // Sync (end the quantum) after every write to the peripheral region 0x40000000-0x5FFFFFFF,
  // so an interrupt cleared by that write is not taken again on exception return. Added
  // 2026-12-18 (board integration: timer/GPIO/PWM ISRs ran twice per event without it).
  bool sync_on_periph_write = true;
};

class CortexM4F : public sc_core::sc_module {
 public:
  tlm_utils::simple_initiator_socket<CortexM4F> bus;
  sc_core::sc_vector<dt::common::IrqInPort> irq;
  dt::common::IrqInPort nmi;
  dt::common::ClockInPort clk_hz;
  dt::common::ResetInPort rst;
  dt::common::SignalOutPort sysresetreq;
  dt::common::SignalOutPort lockup;
  dt::common::SignalOutPort sleeping;

  SC_HAS_PROCESS(CortexM4F);
  CortexM4F(sc_core::sc_module_name name, const Params& p = Params{});
  ~CortexM4F() override;

  Core& core() { return *core_; }
  dt::obs::Publisher& publisher() { return pub_; }
  // Test hooks
  void request_reset() { reset_req_ = true; wake_ev_.notify(sc_core::SC_ZERO_TIME); }
  void set_irq(unsigned n, bool level) { core_->set_irq(n, level); wake_ev_.notify(sc_core::SC_ZERO_TIME); }
  const sc_core::sc_event& halted_event() const { return halted_ev_; }
  int exit_code() const { return exit_code_; }

  // Debugger (added 2026-12-19). Use core().debug_* for run control, then debug_kick() so a
  // sleeping or locked-up core sees the request. When the core halts (request, breakpoint,
  // finished step) the thread syncs its local time, publishes "cpu_debug_halt" and calls
  // debug_hold_hook. A hook that blocks (the live monitor's) freezes the whole simulation at
  // that instruction until the core is resumed; without a hook only the core waits and the
  // rest of the board keeps running, like a halted core on the real chip.
  std::function<void()> debug_hold_hook;
  void debug_kick() { wake_ev_.notify(sc_core::SC_ZERO_TIME); }

 private:
  class Port;
  void end_of_elaboration() override;
  void start_of_simulation() override;
  void run_thread();
  void debug_stop();
  void invalidate_direct_mem_ptr(sc_dt::uint64 s, sc_dt::uint64 e);
  double hz() const;

  Params p_;
  std::unique_ptr<Port> port_;
  std::unique_ptr<Core> core_;
  tlm_utils::tlm_quantumkeeper qk_;
  dt::obs::Publisher pub_;
  sc_core::sc_event wake_ev_, halted_ev_;
  std::vector<bool> irq_prev_;
  bool reset_req_ = false;
  bool sync_req_ = false;   // set by a peripheral write (Params::sync_on_periph_write)
  int exit_code_ = -1;
};

}  // namespace dt::cpu::cortex_m4f
