// SPDX-License-Identifier: Apache-2.0
// Generic comparator SystemC component (defaults: TI TLV3011).
//
// Ports (all optional, bind only what the board uses):
//   in_p, in_n  analog in, V: the board nodes in front of IN+ / IN- (before in_*_scale)
//   vdd         analog in, V: supply; not bound -> vdd_v
//   out         net: the OUT pin. open_drain: Low or HiZ (+ out_pullup), push_pull: Low/High
//   out_level   signal out: true while OUT is high (released). For a GPIO or an irq input
//   ref         analog out, V: the REF pin (vref_v), for a board that uses it elsewhere
//
// The behaviour lives in Core (comparator_core.hpp); this class only moves values across.
#pragma once

#include <systemc>

#include "dt/analog/comparator/comparator_core.hpp"
#include "dt/common/net.hpp"
#include "dt/common/signal.hpp"
#include "dt/obs/hub.hpp"

namespace dt::analog::comparator {

// One field per manifest parameter (manifest.yaml is the reference).
struct Params {
  Config core;
  bool out_pullup = true;   // board pull-up on OUT is part of the model (open_drain only)
};

class Comparator : public sc_core::sc_module {
 public:
  dt::common::AnalogInPort in_p;
  dt::common::AnalogInPort in_n;
  dt::common::AnalogInPort vdd;
  dt::common::NetPort out;
  dt::common::SignalOutPort out_level;
  dt::common::AnalogOutPort ref;

  SC_HAS_PROCESS(Comparator);
  explicit Comparator(sc_core::sc_module_name name, const Params& p = Params{});

  // ---- test-system hooks (same simulation clock) ------------------------------------------
  void set_in_p(double v) { core_.set_in_p(v, now_s()); changed(); }
  void set_in_n(double v) { core_.set_in_n(v, now_s()); changed(); }
  void set_vdd(double v) { core_.set_vdd(v, now_s()); changed(); }
  bool out_high() { core_.advance(now_s()); return core_.out_high(); }
  Core& core() { return core_; }

  void set_event_sink(dt::obs::EventSink s) { core_.publisher().set_local_sink(std::move(s)); }
  dt::obs::Publisher& publisher() { return core_.publisher(); }

 private:
  static double now_s() { return sc_core::sc_time_stamp().to_seconds(); }
  void end_of_elaboration() override;
  void start_of_simulation() override;
  void run();
  void inputs_method();
  void changed();
  void drive();

  Params p_;
  Core core_;
  int out_drv_ = -1, pullup_drv_ = -1;
  int last_ = -1;
  sc_core::sc_event kick_, out_ev_;
};

}  // namespace dt::analog::comparator
