// SPDX-License-Identifier: Apache-2.0
#include "dt/timers/ltc6993/ltc6993_sc.hpp"

#include <cmath>

namespace dt::timers::ltc6993 {

using namespace sc_core;
using dt::common::Drive;
using dt::common::NetState;

Ltc6993::Ltc6993(sc_module_name name, const Params& p)
    : sc_module(name), trig("trig"), out("out"), vplus("vplus"), core_(p.core) {
  core_.publisher().set_source(basename());
  SC_THREAD(run);
}

void Ltc6993::end_of_elaboration() {
  if (out.size()) out_drv_ = out->register_driver(std::string(name()) + ".out");
  if (trig.size()) {
    SC_METHOD(trig_method);
    sensitive << trig->value_changed_event();
    dont_initialize();
  }
  if (vplus.size()) {
    core_.use_supply_input();
    SC_METHOD(vplus_method);
    sensitive << vplus->value_changed_event();
    dont_initialize();
  }
}

void Ltc6993::drive_pin() {
  const int lvl = core_.pin_level() ? 1 : 0;
  if (lvl == driven_) return;
  driven_ = lvl;
  if (out_drv_ >= 0) out->drive(out_drv_, lvl ? Drive::High : Drive::Low);
}

void Ltc6993::trig_method() {
  const NetState s = trig->state();
  const bool bad = s == NetState::Floating || s == NetState::Conflict;
  if (bad != trig_bad_) {
    trig_bad_ = bad;
    if (bad) core_.publisher().emit(now_s(), "trig_floating", {{"state", dt::common::to_string(s)}},
                                    dt::obs::Level::Warn);
  }
  core_.trig(trig->level(), now_s());
  drive_pin();
  kick_.notify(SC_ZERO_TIME);
}

void Ltc6993::vplus_method() {
  core_.set_supply_v(vplus->read(), now_s());
  drive_pin();
  kick_.notify(SC_ZERO_TIME);
}

// Wakes at every start-up end, pulse end, DIV change and delayed OUT edge.
void Ltc6993::run() {
  if (vplus.size()) core_.set_supply_v(vplus->read(), 0.0);
  core_.advance(0.0);
  if (trig.size()) core_.trig(trig->level(), 0.0);            // initial level, no edge [L-4]
  drive_pin();                                                // OUT low during start-up
  const double res = sc_get_time_resolution().to_seconds();
  for (;;) {
    const double next = core_.next_event_s();
    if (next < 0) {
      wait(kick_);
    } else {
      double dt = next - now_s();
      if (dt > 0) {
        dt = std::ceil(dt / res - 1e-6) * res;   // never wake before the event
        wait(sc_time(dt, SC_SEC), kick_);
      }
    }
    core_.advance(now_s());
    drive_pin();
  }
}

}  // namespace dt::timers::ltc6993
