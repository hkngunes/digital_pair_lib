// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM ADC module (ADC0 or ADC1) as a SystemC/TLM-2.0 component.
//
// Ports (all optional, bind what the board uses). Conventions: library/common
// COMMON_INTERFACES.md (bus B1..B8, irq I1/I2, analog A1, clock C1/C2, reset C3).
//   bus            TLM target, 4 KB window (ADC0 0x40038000, ADC1 0x40039000)
//   ain[0..11]     analog in (V): AIN0..AIN11. ADC0 and ADC1 bind the same signals.
//   die_temp       analog in (degC): die temperature for the internal sensor.
//                  Unbound = 25 degC (set_temperature() for tests).
//   cs0_clk_hz     clock in (Hz): ADCCC.CS = 0 source (PLL VCO / 25 = 16 MHz, or the
//                  system clock when the PLL is bypassed) [V-6]. Unbound = 16 MHz.
//   piosc_hz       clock in (Hz): ADCCC.CS = 1 source (sysctl 'piosc_hz'). Unbound = 16 MHz.
//   clk_en         signal in: RCGCADC bit (sysctl 'adc_clk_en[i]', C2). Unbound = on.
//   rst            reset in: sysctl 'adc_rst[i]' (C3).
//   irq[0..3]      irq out, level (I1): SS0..SS3 -> NVIC 14..17 (ADC0) / 48..51 (ADC1).
//   dma_req[0..3]  signal out, one-delta pulse per IE step (uDMA) [V-24].
//   dc_trig[0..7]  signal out, one-delta pulse per comparator trigger (to PWM fault/trigger).
//   comp_trig[0..2]   signal in, rising edge: analog comparator 0..2 (ADCEMUX 1..3).
//   gpio_trig[0..5]   signal in, rising edge: GPIO port A..F 'adc_trigger' (ADCEMUX 4).
//   timer_trig[0..11] signal in, rising edge: Timer0..5 and WideTimer0..5 ADC trigger
//                     (GPTMCTL.TnOTE) (ADCEMUX 5). Any of them triggers [V-26].
//   pwm0_trig[0..3], pwm1_trig[0..3]  signal in, rising edge: PWM module 0/1 generator
//                     0..3 ADC trigger (ADCEMUX 6..9, module chosen by ADCTSSEL).
//   gsync_out      signal out, one-delta pulse when software writes ADCPSSI.GSYNC.
//   gsync_in       signal in, rising edge: GSYNC from the other ADC [V-12].
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include "dt/common/bus.hpp"
#include "dt/common/clock.hpp"
#include "dt/common/irq.hpp"
#include "dt/common/signal.hpp"
#include "dt/soc/tm4c123/adc/adc_core.hpp"

namespace dt::soc::tm4c123::adc {

// One field per manifest parameter (manifest.yaml is the reference).
struct Params {
  Config core = Config::tm4c123(0);
  sc_core::sc_time access_latency = sc_core::SC_ZERO_TIME;   // added to the TLM delay (bus B6)
};

class Adc : public sc_core::sc_module {
 public:
  static constexpr unsigned kWindow = 0x1000;
  using SigInVec = sc_core::sc_vector<dt::common::SignalInPort>;
  using SigOutVec = sc_core::sc_vector<dt::common::SignalOutPort>;

  tlm_utils::simple_target_socket<Adc> bus;
  sc_core::sc_vector<dt::common::AnalogInPort> ain;
  dt::common::AnalogInPort die_temp;
  dt::common::ClockInPort cs0_clk_hz, piosc_hz;
  dt::common::SignalInPort clk_en;
  dt::common::ResetInPort rst;
  sc_core::sc_vector<dt::common::IrqOutPort> irq;
  SigOutVec dma_req, dc_trig;
  SigInVec comp_trig, gpio_trig, timer_trig, pwm0_trig, pwm1_trig;
  dt::common::SignalOutPort gsync_out;
  dt::common::SignalInPort gsync_in;

  SC_HAS_PROCESS(Adc);
  explicit Adc(sc_core::sc_module_name name, const Params& params = Params{});

  // ---- test-system hooks (same simulation time) ---------------------------------
  Core& core() { return core_; }
  void set_temperature(double degc) { core_.set_temperature(degc, now_s()); kick(); }
  void set_event_sink(dt::obs::EventSink sink) { core_.set_event_sink(std::move(sink)); }

 private:
  struct TrigIn { sc_core::sc_signal_in_if<bool>* sig; Event src; unsigned module; bool prev; };

  static double now_s() { return sc_core::sc_time_stamp().to_seconds(); }
  void kick() { changed_ev_.notify(sc_core::SC_ZERO_TIME); kick_ev_.notify(sc_core::SC_ZERO_TIME); }
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned transport_dbg(tlm::tlm_generic_payload& gp);
  unsigned access(tlm::tlm_generic_payload& gp, double t_s);
  void inputs_thread();
  void trigger_thread();
  void engine_thread();
  void drive_method();
  void clear_pulses();
  void sync_inputs(double t_s);

  Params params_;
  Core core_;
  sc_core::sc_event changed_ev_, kick_ev_, clear_ev_;
  std::vector<TrigIn> trig_;
  bool in_reset_ = false, rst_prev_ = false, gsync_prev_ = false;
  uint32_t dma_seen_[kNumSs] = {}, dc_seen_[kNumDc] = {}, gsync_seen_ = 0;
  bool dma_pulse_[kNumSs] = {}, dc_pulse_[kNumDc] = {}, gsync_pulse_ = false;
};

}  // namespace dt::soc::tm4c123::adc
