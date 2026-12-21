// SPDX-License-Identifier: Apache-2.0
#include "dt/analog/comparator/comparator_sc.hpp"

#include <string>

#include "dt/common/clock.hpp"

namespace dt::analog::comparator {

using namespace sc_core;
using dt::common::Drive;

Comparator::Comparator(sc_module_name name, const Params& p)
    : sc_module(name), in_p("in_p"), in_n("in_n"), vdd("vdd"), out("out"), out_level("out_level"),
      ref("ref"), p_(p), core_(p.core) {
  core_.publisher().set_source(basename());
  SC_THREAD(run);
  SC_METHOD(drive);   // the only writer of out and out_level
  sensitive << out_ev_;
  dont_initialize();
}

void Comparator::end_of_elaboration() {
  if (in_p.size() || in_n.size() || vdd.size()) {
    SC_METHOD(inputs_method);
    if (in_p.size()) sensitive << in_p->value_changed_event();
    if (in_n.size()) sensitive << in_n->value_changed_event();
    if (vdd.size()) sensitive << vdd->value_changed_event();
    dont_initialize();
  }
}

void Comparator::start_of_simulation() {
  if (out.size()) {
    out_drv_ = out->register_driver(std::string(name()) + ".out");
    if (p_.out_pullup && p_.core.output == Output::OpenDrain)
      pullup_drv_ = out->register_driver(std::string(name()) + ".out_pullup");
  }
}

void Comparator::run() {
  if (vdd.size()) core_.set_vdd(vdd->read(), 0.0);
  if (in_p.size()) core_.set_in_p(in_p->read(), 0.0);
  if (in_n.size()) core_.set_in_n(in_n->read(), 0.0);
  core_.power_on(now_s());
  dt::common::write_if_bound(ref, core_.vref());
  out_ev_.notify(SC_ZERO_TIME);
  for (;;) {
    const double next = core_.next_event_s();
    if (next < 0) {
      wait(kick_);
    } else {
      const sc_time d = dt::common::time_until(next, now_s());
      if (d > SC_ZERO_TIME) wait(d, kick_);
    }
    core_.advance(now_s());
    out_ev_.notify(SC_ZERO_TIME);
  }
}

void Comparator::inputs_method() {
  const double t = now_s();
  if (vdd.size()) core_.set_vdd(vdd->read(), t);
  if (in_p.size()) core_.set_in_p(in_p->read(), t);
  if (in_n.size()) core_.set_in_n(in_n->read(), t);
  changed();
}

void Comparator::changed() {
  out_ev_.notify(SC_ZERO_TIME);
  kick_.notify(SC_ZERO_TIME);
}

void Comparator::drive() {
  const int h = core_.out_high() ? 1 : 0;
  if (h == last_) return;
  last_ = h;
  dt::common::write_if_bound(out_level, h == 1);
  if (out_drv_ >= 0) {
    if (p_.core.output == Output::OpenDrain) out->drive(out_drv_, h ? Drive::HiZ : Drive::Low);
    else out->drive(out_drv_, h ? Drive::High : Drive::Low);
  }
  if (pullup_drv_ >= 0) out->drive(pullup_drv_, Drive::PullUp);
}

}  // namespace dt::analog::comparator
