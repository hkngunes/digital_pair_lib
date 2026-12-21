// SPDX-License-Identifier: Apache-2.0
// LTC6993 TimerBlox one shot, SystemC component.
//
// Ports (all optional, bind only what the board uses):
//   trig   net, in:  TRIG pin (1). A GPIO pin net; the edge sense depends on the variant.
//   out    net, out: OUT pin (6), push-pull CMOS: drives High/Low, Low during start-up.
//   vplus  analog in, V: supply (pin 5). Unbound: powered from t = 0 (powered_at_start).
// SET and DIV are parameters (resistors); the test system can change them at run time
// through set_rset() / set_div_ratio() / set_divcode(). The behaviour lives in Core.
//
// Watchdog use (LTC6993-2): the processor toggles a GPIO on TRIG. Every rising edge restarts
// tOUT; OUT stays active while the kicks keep coming and returns to idle tOUT after the last
// one. With POL = 1 (DIVCODE 8..15) the idle level is High and the timeout edge is a rising
// one, with POL = 0 idle is Low. Feed OUT to a reset input (e.g. TPS3808 MR) through the board
// file; the loader adapts net <-> reset signal.
#pragma once

#include <systemc>

#include <string>
#include <utility>

#include "dt/common/net.hpp"
#include "dt/common/signal.hpp"
#include "dt/obs/hub.hpp"
#include "dt/timers/ltc6993/ltc6993_core.hpp"

namespace dt::timers::ltc6993 {

struct Params {
  Config core;   // one field per manifest parameter (manifest.yaml is the reference)
};

class Ltc6993 : public sc_core::sc_module {
 public:
  dt::common::NetPort trig;
  dt::common::NetPort out;
  dt::common::AnalogInPort vplus;

  SC_HAS_PROCESS(Ltc6993);
  explicit Ltc6993(sc_core::sc_module_name name, const Params& p = Params{});

  // ---- test-system hooks (same simulation clock) ----------------------------------------
  Core& core() { return core_; }
  bool out_level() { core_.advance(now_s()); return core_.pin_level(); }
  bool active() { core_.advance(now_s()); return core_.active(); }
  bool started() { core_.advance(now_s()); return core_.started(); }
  void set_rset(double ohm) { core_.set_rset(ohm, now_s()); kick_.notify(sc_core::SC_ZERO_TIME); }
  void set_tout(double s) { core_.set_tout(s, now_s()); kick_.notify(sc_core::SC_ZERO_TIME); }
  void set_div_ratio(double r) { core_.set_div_ratio(r, now_s()); kick_.notify(sc_core::SC_ZERO_TIME); }
  void set_divcode(int c) { core_.set_divcode(c, now_s()); kick_.notify(sc_core::SC_ZERO_TIME); }
  void power(bool on) { core_.power(on, now_s()); kick_.notify(sc_core::SC_ZERO_TIME); }

  void set_event_sink(dt::obs::EventSink s) { core_.publisher().set_local_sink(std::move(s)); }
  dt::obs::Publisher& publisher() { return core_.publisher(); }

 private:
  static double now_s() { return sc_core::sc_time_stamp().to_seconds(); }
  void end_of_elaboration() override;
  void run();
  void trig_method();
  void vplus_method();
  void drive_pin();

  Core core_;
  int out_drv_ = -1;
  int driven_ = -1;          // last level driven on OUT (-1: nothing yet)
  bool trig_bad_ = false;    // TRIG net floating or in conflict
  sc_core::sc_event kick_;
};

}  // namespace dt::timers::ltc6993
