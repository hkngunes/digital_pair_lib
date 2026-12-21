// SPDX-License-Identifier: Apache-2.0
// Generic clock oscillator SystemC component (defaults: Euroquartz XO32025UITA, 25 MHz).
//
// Ports (all optional, bind only what the board uses):
//   clk        clock out, Hz (C1): the frequency while the clock runs, 0 otherwise. Wire it
//              to a clock input such as fpga.clk_in
//   oe         net in: the enable pad. Low = output off; High or a wire nobody drives = on [O-2]
//   oe_assert  signal in: false = output off (polarity-free, for GPIO models)
//   vdd        analog in, V: supply; not bound -> vdd_v
//   running    signal out: true while the clock is present (for a "clock ok" check)
//
// The behaviour lives in Core (oscillator_core.hpp); this class only moves values across.
#pragma once

#include <systemc>

#include "dt/clocks/oscillator/oscillator_core.hpp"
#include "dt/common/clock.hpp"
#include "dt/common/net.hpp"
#include "dt/common/signal.hpp"
#include "dt/obs/hub.hpp"

namespace dt::clocks::oscillator {

// One field per manifest parameter (manifest.yaml is the reference).
struct Params {
  Config core;
};

class Oscillator : public sc_core::sc_module {
 public:
  dt::common::ClockOutPort clk;
  dt::common::NetPort oe;
  dt::common::SignalInPort oe_assert;
  dt::common::AnalogInPort vdd;
  dt::common::SignalOutPort running;

  SC_HAS_PROCESS(Oscillator);
  explicit Oscillator(sc_core::sc_module_name name, const Params& p = Params{});

  // ---- test-system hooks (same simulation clock) ------------------------------------------
  void set_enable(bool on) { en_hook_ = on; apply_enable(); }
  void set_vdd(double v) { core_.set_vdd(v, now_s()); changed(); }
  void set_ppm(double ppm) { core_.set_ppm(ppm, now_s()); changed(); }
  double clk_hz() { core_.advance(now_s()); return core_.clk_hz(); }
  Core& core() { return core_; }

  void set_event_sink(dt::obs::EventSink s) { core_.publisher().set_local_sink(std::move(s)); }
  dt::obs::Publisher& publisher() { return core_.publisher(); }

 private:
  static double now_s() { return sc_core::sc_time_stamp().to_seconds(); }
  void end_of_elaboration() override;
  void run();
  void oe_method();
  void vdd_method();
  void read_enable();
  void apply_enable();
  void changed();
  void drive();

  Params p_;
  Core core_;
  bool en_hook_ = true, en_pin_ = true, en_sig_ = true;
  double last_hz_ = -1;
  int last_run_ = -1;
  sc_core::sc_event kick_, out_ev_;
};

}  // namespace dt::clocks::oscillator
