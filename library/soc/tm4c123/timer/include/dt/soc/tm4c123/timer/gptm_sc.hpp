// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM GPTM, SystemC/TLM-2.0 component (one instance = one timer block).
//
// Ports (all optional except bus; bind only what the board uses):
//   bus            TLM target, 4 KiB register window (common bus rules B1..B8)
//   irq_a, irq_b   irq out, level: (GPTMRIS & GPTMIMR) of half A / B (NVIC inputs, see gptm_regs.hpp)
//   sysclk_hz      clock in (Hz, C1); default Params::sysclk_hz
//   rtc_clk_hz     clock in: RTC mode input (32.768 kHz on the even CCP pin) [T-7]
//   clk_en         signal in: RCGCTIMER / RCGCWTIMER bit (C2). false -> access = GENERIC_ERROR, counters frozen
//   reset          reset in (C3): SRTIMER / SRWTIMER bit or system reset
//   debug_halt     signal in: CPU halted by the debugger (TnSTALL, RTCEN)
//   ccp_in_a/b     signal in: CCP pins (from the GPIO din of the pin muxed to TnCCP0/1)
//   ccp_out_a/b    signal out: PWM output (to the GPIO alt input, PCTL code 7)
//   adc_trig_a/b   signal out: pulse on time-out (TnOTE) or RTC match
//   dma_req_a/b    signal out: pulse on each raw event of the half [T-12]
//   trig_in        signal in: daisy chain from the previous block (rising edge) [T-9]
//   trig_out       signal out: pulse on time-out towards the next block
//   sync_out       vector out (24 bits, GPTM0 only): GPTMSYNC write, a pulse of the written value
//   sync_in        vector in: bind all blocks except GPTM0 to timer0.sync_out
//
// Timing: register accesses use time = sc_time_stamp() + delay (LT annotated time). Outputs
// are delivered by an internal thread when the simulation reaches their time stamp.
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
#include "dt/soc/tm4c123/timer/gptm_core.hpp"

namespace dt::soc::tm4c123::timer {

// One field per manifest parameter (manifest.yaml is the reference).
struct Params {
  unsigned index = 0;                   // 0..5 timer0..5, 6..11 wtimer0..5
  double sysclk_hz = 16e6;              // used while the sysclk_hz port is unbound
  double rtc_clk_hz = 32768.0;          // used while the rtc_clk_hz port is unbound
  std::string reserved_access = "raz";  // raz: read 0 / ignore writes (+event); fault: ADDRESS_ERROR
  double access_latency_ns = 0;         // added to the TLM delay of every access (B6)
  double pulse_ns = 1;                  // width of trigger / request pulses (rising edge is the event)
};

class Gptm : public sc_core::sc_module {
 public:
  tlm_utils::simple_target_socket<Gptm> bus;
  dt::common::IrqOutPort irq_a, irq_b;
  dt::common::ClockInPort sysclk_hz, rtc_clk_hz;
  dt::common::SignalInPort clk_en;
  dt::common::ResetInPort reset;
  dt::common::SignalInPort debug_halt;
  dt::common::SignalInPort ccp_in_a, ccp_in_b;
  dt::common::SignalOutPort ccp_out_a, ccp_out_b;
  dt::common::SignalOutPort adc_trig_a, adc_trig_b, dma_req_a, dma_req_b;
  dt::common::SignalInPort trig_in;
  dt::common::SignalOutPort trig_out;
  dt::common::Vector32OutPort sync_out;
  dt::common::Vector32InPort sync_in;

  SC_HAS_PROCESS(Gptm);
  explicit Gptm(sc_core::sc_module_name name, const Params& p = Params{});

  Core& core() { return core_; }
  void set_event_sink(dt::obs::EventSink sink) { core_.publisher().set_local_sink(std::move(sink)); }

 private:
  Ps now_ps(const sc_core::sc_time& delay = sc_core::SC_ZERO_TIME);
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned transport_dbg(tlm::tlm_generic_payload& gp);
  void schedule(Ps at, std::function<void()> fn);
  void pulse(dt::common::SignalOutPort& port, Ps at);
  void kick() { kick_.notify(sc_core::SC_ZERO_TIME); }
  void timer_thread();
  void output_thread();
  void inputs_thread();
  void ccp_thread(unsigned half);
  void trig_thread();
  void sync_thread();
  void start_of_simulation() override;

  Params params_;
  Core core_;
  Ps last_ps_ = 0;
  sc_core::sc_event kick_, out_kick_;
  std::multimap<Ps, std::function<void()>> outq_;
};

}  // namespace dt::soc::tm4c123::timer
