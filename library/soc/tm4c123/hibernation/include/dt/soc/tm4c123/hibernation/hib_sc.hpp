// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM Hibernation module, SystemC/TLM-2.0 component.
//
// Ports (all optional except bus):
//   bus          TLM target, 4 KiB window (map at 0x400FC000)
//   irq          irq out, level: HIBMIS != 0 -> NVIC 43
//   wake         net: the WAKE pin (LaunchPad: SW2 net, shared with PF0). Active low.
//                Params::wake_pullup drives a weak pull-up on it [H-10].
//   vbat         analog in (V): battery / VBAT pin (LaunchPad: 3.3 V rail) [H-6]
//   clk32_hz     clock in (Hz): 32.768 kHz oscillator (sysctl.hib_clk_hz); unbound: Params::osc_hz
//   clk_en       signal in: RCGCHIB (C2). false: register access = GENERIC_ERROR; the RTC keeps running
//   reset        reset in: SRHIB / sys_reset. Battery-backed state is NOT cleared (Params::reset_clears) [H-11]
//   vdd_on       signal out: main power present (false while hibernating, true = running)
//   sys_por      reset out: power-on reset of the rest of the chip: true while hibernating and
//                for por_hold_s after a wake -> sysctl / CPU / peripherals (board decides)
//   gpio_retain  signal out: VDD3ON hibernation, pads keep their state
// Test hooks: core(), power_on_vbat() (battery inserted), set_wake_pin(level).
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <functional>
#include <map>
#include <string>

#include "dt/common/clock.hpp"
#include "dt/common/irq.hpp"
#include "dt/common/net.hpp"
#include "dt/common/signal.hpp"
#include "dt/soc/tm4c123/hibernation/hib_core.hpp"

namespace dt::soc::tm4c123::hibernation {

struct Params {
  double osc_hz = 32768.0;
  unsigned wrc_cycles = 3;              // [H-2]
  bool drop_busy_writes = false;        // [H-2]
  double osc_startup_s = 0.0;           // [H-5]
  double bat_check_s = 0.0005;          // [H-6]
  double vbat_v = 3.3;                  // LaunchPad: VBAT on the 3.3 V rail (used while vbat is unbound)
  bool wake_pullup = true;              // [H-10]
  double por_hold_s = 10e-6;            // sys_por hold after a wake (MODEL)
  bool reset_clears = false;            // true: reset port acts like a VBAT power-on [H-11]
  std::string reserved_access = "raz";  // raz | fault
  double access_latency_ns = 0;
};

class Hibernation : public sc_core::sc_module {
 public:
  tlm_utils::simple_target_socket<Hibernation> bus;
  dt::common::IrqOutPort irq;
  dt::common::NetPort wake;
  dt::common::AnalogInPort vbat;
  dt::common::ClockInPort clk32_hz;
  dt::common::SignalInPort clk_en;
  dt::common::ResetInPort reset;
  dt::common::SignalOutPort vdd_on, gpio_retain;
  dt::common::ResetOutPort sys_por;

  SC_HAS_PROCESS(Hibernation);
  explicit Hibernation(sc_core::sc_module_name name, const Params& p = Params{});

  Core& core() { return core_; }
  void set_event_sink(dt::obs::EventSink sink) { core_.publisher().set_local_sink(std::move(sink)); }
  void power_on_vbat();                // battery inserted: everything to reset values
  void set_wake_pin(bool level);       // for boards without a Net on WAKE

 private:
  Ps now_ps(const sc_core::sc_time& delay = sc_core::SC_ZERO_TIME);
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned transport_dbg(tlm::tlm_generic_payload& gp);
  void schedule(Ps at, std::function<void()> fn);
  void timer_thread();
  void output_thread();
  void inputs_thread();
  void start_of_simulation() override;
  void end_of_elaboration() override;

  Params params_;
  Core core_;
  Ps last_ps_ = 0;
  int wake_drv_ = -1;
  sc_core::sc_event kick_, out_kick_;
  std::multimap<Ps, std::function<void()>> outq_;
};

}  // namespace dt::soc::tm4c123::hibernation
