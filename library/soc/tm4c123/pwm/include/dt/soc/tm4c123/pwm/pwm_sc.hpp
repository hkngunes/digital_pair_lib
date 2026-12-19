// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM PWM module, SystemC/TLM-2.0 component (one instance = PWM0 or PWM1).
//
// Ports (all optional except bus; bind only what the board uses):
//   bus          TLM target, 4 KiB register window (common bus rules B1..B8)
//   irq_gen[4]   irq out, level: generator n interrupt (PWM0: NVIC 10, 11, 12, 45; PWM1: 134..137)
//   irq_fault    irq out, level: fault interrupt (PWM0: NVIC 9; PWM1: 138)
//   pwm_clk_hz   clock in (Hz): sysctl.pwm_clk_hz (RCC.USEPWMDIV/PWMDIV). Default Params::pwm_clk_hz
//   clk_en       signal in: RCGCPWM bit (C2). false -> register access = GENERIC_ERROR
//   reset        reset in (C3): SRPWM bit
//   pwm[8]       signal out: MnPWM0..7 pin levels; bind to GPIO alternate functions
//                (e.g. gpiof.bind_alt(1, 5, pwm1.pwm[5]) for M1PWM5 on PF1, red LED)
//   duty[8]      analog out (fraction 0..1): steady-state duty of each pin (observation / plant models)
//   freq_hz[8]   analog out (Hz): pin toggle frequency, 0 when the pin is static
//   fault_in[2]  signal in: MnFAULT0 (pin) and MnFAULT1 (no pin on TM4C123GH6PM)
//   dcmp[8]      signal in: ADC0 digital comparator triggers (fault sources via PWMnFLTSRC1)
//   adc_trig[4]  signal out: pwmN trigger to the ADC (one PWM clock pulse per enabled event)
//
// Timing: register accesses use time = sc_time_stamp() + delay (LT annotated time).
// Outputs are delivered by an internal thread when the simulation reaches their time.
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <functional>
#include <map>
#include <string>

#include "dt/common/clock.hpp"
#include "dt/common/irq.hpp"
#include "dt/common/signal.hpp"
#include "dt/soc/tm4c123/pwm/pwm_core.hpp"

namespace dt::soc::tm4c123::pwm {

// One field per manifest parameter (manifest.yaml is the reference).
struct Params {
  unsigned index = 0;                   // 0 = PWM0 (0x40028000), 1 = PWM1 (0x40029000)
  double pwm_clk_hz = 16e6;             // used while the pwm_clk_hz port is unbound
  std::string output_mode = "edges";    // edges: pins toggle at every edge; summary: duty/freq ports only
  std::string reserved_access = "raz";  // raz: reserved offsets read 0 / ignore writes; fault: ADDRESS_ERROR
};

class Pwm : public sc_core::sc_module {
 public:
  tlm_utils::simple_target_socket<Pwm> bus;
  sc_core::sc_vector<dt::common::IrqOutPort> irq_gen;
  dt::common::IrqOutPort irq_fault;
  dt::common::ClockInPort pwm_clk_hz;
  dt::common::SignalInPort clk_en;
  dt::common::ResetInPort reset;
  sc_core::sc_vector<dt::common::SignalOutPort> pwm;
  sc_core::sc_vector<dt::common::AnalogOutPort> duty;
  sc_core::sc_vector<dt::common::AnalogOutPort> freq_hz;
  sc_core::sc_vector<dt::common::SignalInPort> fault_in;
  sc_core::sc_vector<dt::common::SignalInPort> dcmp;
  sc_core::sc_vector<dt::common::SignalOutPort> adc_trig;

  SC_HAS_PROCESS(Pwm);
  explicit Pwm(sc_core::sc_module_name name, const Params& p = Params{});

  // ---- Test-system hooks ------------------------------------------------------------
  Core& core() { return core_; }
  void set_event_sink(dt::obs::EventSink sink) { core_.publisher().set_local_sink(std::move(sink)); }

 private:
  Ps now_ps(const sc_core::sc_time& delay = sc_core::SC_ZERO_TIME);
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned transport_dbg(tlm::tlm_generic_payload& gp);
  void schedule(Ps at, std::function<void()> fn);
  void kick() { kick_.notify(sc_core::SC_ZERO_TIME); }
  void timer_thread();
  void output_thread();
  void inputs_thread();
  void start_of_simulation() override;

  Params params_;
  Core core_;
  bool summary_mode_ = false;
  Ps last_ps_ = 0;
  sc_core::sc_event kick_, out_kick_;
  std::multimap<Ps, std::function<void()>> outq_;
};

}  // namespace dt::soc::tm4c123::pwm
