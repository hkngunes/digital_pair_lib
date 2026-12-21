// SPDX-License-Identifier: Apache-2.0
// Generic glue logic, SystemC component (gates, buffers, 3-state buffers, translators, mux).
//
// Ports (all optional, bind only the pins the board uses):
//   a[0..7]  net: input A of channel i; translator: A side I/O (driven when DIR selects B -> A)
//   b[0..7]  net: input B of channel i (gates, mux2); translator: B side I/O
//   y[0..7]  net, out: output of channel i (everything but translators)
//   oe[0..1] net, in: output enable pins (74LCX244: oe[0] = 1OE, oe[1] = 2OE). Unbound = enabled.
//   dir      net, in: translator direction (DIR, T/R). Unbound = A -> B.
//   sel      net, in: mux2 select. Unbound = low (a selected).
//   vcca     analog in, V: supply (VCC, or VCCA of a translator). Unbound: vcca_v parameter.
//   vccb     analog in, V: translator B supply. Unbound: vccb_v parameter.
// The behaviour lives in Core (glue_core.hpp).
#pragma once

#include <systemc>

#include <string>
#include <utility>

#include "dt/common/net.hpp"
#include "dt/common/signal.hpp"
#include "dt/logic/glue_logic/glue_core.hpp"
#include "dt/obs/hub.hpp"

namespace dt::logic::glue_logic {

struct Params {
  Config core;   // one field per manifest parameter (manifest.yaml is the reference)
};

class GlueLogic : public sc_core::sc_module {
 public:
  sc_core::sc_vector<dt::common::NetPort> a, b, y, oe;
  dt::common::NetPort dir;
  dt::common::NetPort sel;
  dt::common::AnalogInPort vcca, vccb;

  SC_HAS_PROCESS(GlueLogic);
  explicit GlueLogic(sc_core::sc_module_name name, const Params& p = Params{});

  // ---- test-system hooks (same simulation clock) ----------------------------------------
  Core& core() { return core_; }
  Out out(Side s, int i) { core_.advance(now_s()); return core_.out(s, i); }
  // Supply when vcca/vccb are not connected (power fault injection).
  void set_supply(double vcca_v, double vccb_v) { sup_a_ = vcca_v; sup_b_ = vccb_v; kick_.notify(sc_core::SC_ZERO_TIME); }

  void set_event_sink(dt::obs::EventSink s) { core_.publisher().set_local_sink(std::move(s)); }
  dt::obs::Publisher& publisher() { return core_.publisher(); }

 private:
  static double now_s() { return sc_core::sc_time_stamp().to_seconds(); }
  void end_of_elaboration() override;
  void run();
  void input_method();
  void sample();
  void drive_pins();

  Core core_;
  double sup_a_, sup_b_;
  int drv_[3][kMaxChannels];
  Out driven_[3][kMaxChannels];
  sc_core::sc_event kick_;
};

}  // namespace dt::logic::glue_logic
