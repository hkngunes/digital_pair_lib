// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM QEI, SystemC/TLM-2.0 component (one instance = QEI0 or QEI1).
//
// Ports (all optional except bus):
//   bus        TLM target, 4 KiB register window (bus rules B1..B8)
//   irq        irq out, level: (QEIRIS & QEIINTEN) != 0  (NVIC 13 for QEI0, 38 for QEI1)
//   sysclk_hz  clock in (Hz): sysctl.sysclk_hz (velocity timer, input filter). Default Params::sysclk_hz
//   clk_en     signal in: RCGCQEI bit (C2). false -> register access = GENERIC_ERROR
//   reset      reset in (C3): SRQEI bit
//   pha, phb, idx  signal in: pin levels from the GPIO din outputs
//              (QEI0 on the LaunchPad: PhA0 PD6/PF0, PhB0 PD7/PF1, IDX0 PD3/PF4; QEI1: PC5, PC6, PC4)
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <string>

#include "dt/common/clock.hpp"
#include "dt/common/irq.hpp"
#include "dt/common/signal.hpp"
#include "dt/soc/tm4c123/qei/qei_core.hpp"

namespace dt::soc::tm4c123::qei {

struct Params {
  unsigned index = 0;                   // 0 = QEI0 (0x4002C000), 1 = QEI1 (0x4002D000)
  double sysclk_hz = 16e6;              // used while the sysclk_hz port is unbound
  std::string reserved_access = "raz";  // raz or fault (ADDRESS_ERROR)
};

class Qei : public sc_core::sc_module {
 public:
  tlm_utils::simple_target_socket<Qei> bus;
  dt::common::IrqOutPort irq;
  dt::common::ClockInPort sysclk_hz;
  dt::common::SignalInPort clk_en;
  dt::common::ResetInPort reset;
  dt::common::SignalInPort pha, phb, idx;

  SC_HAS_PROCESS(Qei);
  explicit Qei(sc_core::sc_module_name name, const Params& p = Params{});

  Core& core() { return core_; }
  void set_event_sink(dt::obs::EventSink sink) { core_.publisher().set_local_sink(std::move(sink)); }

 private:
  Ps now_ps(const sc_core::sc_time& delay = sc_core::SC_ZERO_TIME);
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned transport_dbg(tlm::tlm_generic_payload& gp);
  void timer_thread();
  void inputs_thread();
  void irq_method();
  void start_of_simulation() override;

  Params params_;
  Core core_;
  Ps last_ps_ = 0;
  bool irq_level_ = false;
  sc_core::sc_event kick_, irq_ev_;
};

}  // namespace dt::soc::tm4c123::qei
