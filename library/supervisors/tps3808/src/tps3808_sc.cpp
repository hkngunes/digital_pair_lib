// SPDX-License-Identifier: Apache-2.0
#include "dt/supervisors/tps3808/tps3808_sc.hpp"

#include <string>

#include "dt/common/clock.hpp"

namespace dt::supervisors::tps3808 {

using namespace sc_core;
using dt::common::Drive;

Tps3808::Tps3808(sc_module_name name, const Params& p)
    : sc_module(name), rst("rst"), reset_n("reset_n"), mr("mr"), mr_assert("mr_assert"),
      vmon("vmon"), sense("sense"), vdd("vdd"), p_(p), core_(p.core) {
  core_.publisher().set_source(basename());
  SC_THREAD(run);
  SC_METHOD(drive);   // the only writer of rst and reset_n (one driver per signal)
  sensitive << out_ev_;
  dont_initialize();
}

void Tps3808::end_of_elaboration() {
  if (vmon.size()) { SC_METHOD(vmon_method); sensitive << vmon->value_changed_event(); dont_initialize(); }
  if (sense.size()) { SC_METHOD(sense_method); sensitive << sense->value_changed_event(); dont_initialize(); }
  if (vdd.size()) { SC_METHOD(vdd_method); sensitive << vdd->value_changed_event(); dont_initialize(); }
  if (mr.size() || mr_assert.size()) {
    SC_METHOD(mr_method);
    if (mr.size()) sensitive << mr->value_changed_event();
    if (mr_assert.size()) sensitive << mr_assert->value_changed_event();
    dont_initialize();
  }
}

void Tps3808::start_of_simulation() {
  if (reset_n.size()) {
    rst_drv_ = reset_n->register_driver(std::string(name()) + ".reset_n");
    if (p_.reset_pullup) pullup_drv_ = reset_n->register_driver(std::string(name()) + ".reset_pullup");
  }
  if (mr.size()) {   // internal 90 kOhm pull-up to VDD [DS pin table]
    mr_drv_ = mr->register_driver(std::string(name()) + ".mr_pullup");
    mr->drive(mr_drv_, Drive::PullUp);
  }
}

// Supply is present at t = 0 [V-1]: power-on reset, then wake at every pending deadline.
void Tps3808::run() {
  if (vdd.size()) core_.set_vdd(vdd->read(), 0.0);
  if (sense.size()) core_.set_sense(sense->read(), 0.0);
  else if (vmon.size()) core_.set_vmon(vmon->read(), 0.0);
  core_.power_on(now_s());
  out_ev_.notify(SC_ZERO_TIME);
  for (;;) {
    const double next = core_.next_event_s();
    if (next < 0) {
      wait(kick_);
    } else {
      const sc_time d = dt::common::time_until(next, now_s());   // never rounds to 0 before the deadline
      if (d > SC_ZERO_TIME) wait(d, kick_);
    }
    core_.advance(now_s());
    out_ev_.notify(SC_ZERO_TIME);
  }
}

void Tps3808::vmon_method() {
  if (sense.size()) return;   // SENSE wired directly wins
  core_.set_vmon(vmon->read(), now_s());
  core_.publisher().emit(now_s(), "analog_in", {{"vmon_v", std::to_string(vmon->read())}}, dt::obs::Level::Trace);
  changed();
}

void Tps3808::sense_method() {
  core_.set_sense(sense->read(), now_s());
  core_.publisher().emit(now_s(), "analog_in", {{"sense_v", std::to_string(sense->read())}}, dt::obs::Level::Trace);
  changed();
}

void Tps3808::vdd_method() {
  core_.set_vdd(vdd->read(), now_s());
  core_.publisher().emit(now_s(), "analog_in", {{"vdd_v", std::to_string(vdd->read())}}, dt::obs::Level::Trace);
  changed();
}

void Tps3808::mr_method() {
  if (mr.size()) mr_net_low_ = mr->state() == dt::common::NetState::Low;   // [V-8]
  if (mr_assert.size()) mr_sig_ = mr_assert->read();
  apply_mr();
}

void Tps3808::apply_mr() {
  core_.set_mr(mr_hook_ || mr_net_low_ || mr_sig_, now_s());
  changed();
}

void Tps3808::changed() {
  out_ev_.notify(SC_ZERO_TIME);
  kick_.notify(SC_ZERO_TIME);   // a new deadline may have been set
}

void Tps3808::drive() {
  const int a = core_.reset_asserted() ? 1 : 0;
  if (a == last_) return;
  last_ = a;
  dt::common::write_if_bound(rst, a == 1);
  if (rst_drv_ >= 0) reset_n->drive(rst_drv_, a ? Drive::Low : Drive::HiZ);
  if (pullup_drv_ >= 0) reset_n->drive(pullup_drv_, Drive::PullUp);
}

}  // namespace dt::supervisors::tps3808
