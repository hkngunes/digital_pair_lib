// SPDX-License-Identifier: Apache-2.0
#include "dt/logic/glue_logic/glue_sc.hpp"

#include <cmath>

namespace dt::logic::glue_logic {

using namespace sc_core;
using dt::common::Drive;
using dt::common::NetPort;
using dt::common::NetState;

namespace {
In to_in(NetState s) {
  switch (s) {
    case NetState::Low: return In::Low;
    case NetState::High: return In::High;
    case NetState::Floating: return In::Floating;
    case NetState::Conflict: return In::Conflict;
  }
  return In::Floating;
}
Drive to_drive(Out o) { return o == Out::High ? Drive::High : o == Out::Low ? Drive::Low : Drive::HiZ; }
}  // namespace

GlueLogic::GlueLogic(sc_module_name name, const Params& p)
    : sc_module(name), a("a", kMaxChannels), b("b", kMaxChannels), y("y", kMaxChannels),
      oe("oe", kMaxOeGroups), dir("dir"), sel("sel"), vcca("vcca"), vccb("vccb"), core_(p.core),
      sup_a_(core_.config().vcca_v), sup_b_(core_.config().vccb_v) {
  core_.publisher().set_source(basename());
  for (auto& r : drv_) for (int& d : r) d = -1;
  for (auto& r : driven_) for (Out& o : r) o = Out::HiZ;
  SC_THREAD(run);
}

void GlueLogic::end_of_elaboration() {
  sc_vector<NetPort>* sides[3] = {&a, &b, &y};
  for (int s = 0; s < 3; ++s) {
    if (!core_.drives(static_cast<Side>(s))) continue;
    for (int i = 0; i < core_.channels(); ++i) {
      NetPort& p = (*sides[s])[i];
      if (p.size()) drv_[s][i] = p->register_driver(std::string(name()) + "." + p.basename());
    }
  }
  bool any_input = dir.size() || sel.size() || vcca.size() || vccb.size();
  for (int i = 0; i < kMaxChannels; ++i) any_input = any_input || a[i].size() || b[i].size();
  for (int g = 0; g < kMaxOeGroups; ++g) any_input = any_input || oe[g].size();
  if (!any_input) return;   // a part on the board with no input wired (M7): nothing to follow
  SC_METHOD(input_method);
  for (int i = 0; i < kMaxChannels; ++i) {
    if (a[i].size()) sensitive << a[i]->value_changed_event();
    if (b[i].size()) sensitive << b[i]->value_changed_event();
  }
  for (int g = 0; g < kMaxOeGroups; ++g)
    if (oe[g].size()) sensitive << oe[g]->value_changed_event();
  if (dir.size()) sensitive << dir->value_changed_event();
  if (sel.size()) sensitive << sel->value_changed_event();
  if (vcca.size()) sensitive << vcca->value_changed_event();
  if (vccb.size()) sensitive << vccb->value_changed_event();
  dont_initialize();
}

// Reads every bound input pin into the core. Unbound pins keep the defaults in Inputs.
void GlueLogic::sample() {
  Inputs in;
  for (int i = 0; i < kMaxChannels; ++i) {
    // An unconnected input port counts as tied low (unused inputs are tied on real boards) [G-6].
    in.a[i] = a[i].size() ? to_in(a[i]->state()) : In::Low;
    in.b[i] = b[i].size() ? to_in(b[i]->state()) : In::Low;
  }
  for (int g = 0; g < kMaxOeGroups; ++g) in.oe[g] = oe[g].size() ? to_in(oe[g]->state()) : In::Low;
  if (!core_.config().oe_active_low)
    for (int g = 0; g < kMaxOeGroups; ++g) if (!oe[g].size()) in.oe[g] = In::High;
  in.dir = dir.size() ? to_in(dir->state()) : (core_.config().dir_high_a_to_b ? In::High : In::Low);
  in.sel = sel.size() ? to_in(sel->state()) : In::Low;
  in.vcca_v = vcca.size() ? vcca->read() : sup_a_;
  in.vccb_v = vccb.size() ? vccb->read() : sup_b_;
  core_.update(in, now_s());
}

void GlueLogic::drive_pins() {
  sc_vector<NetPort>* sides[3] = {&a, &b, &y};
  for (int s = 0; s < 3; ++s)
    for (int i = 0; i < core_.channels(); ++i) {
      if (drv_[s][i] < 0) continue;
      const Out o = core_.out(static_cast<Side>(s), i);
      if (o == driven_[s][i]) continue;
      driven_[s][i] = o;
      (*sides[s])[i]->drive(drv_[s][i], to_drive(o));
    }
}

void GlueLogic::input_method() {
  sample();
  drive_pins();
  kick_.notify(SC_ZERO_TIME);
}

void GlueLogic::run() {
  sample();
  drive_pins();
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
    if (!vcca.size() || !vccb.size()) sample();   // set_supply() changes reach the core here
    core_.advance(now_s());
    drive_pins();
  }
}

}  // namespace dt::logic::glue_logic
