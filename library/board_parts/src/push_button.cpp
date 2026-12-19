// SPDX-License-Identifier: Apache-2.0
#include "dt/board_parts/push_button.hpp"

namespace dt::board_parts {

using namespace sc_core;
using dt::obs::Level;
using dt::common::Drive;

PushButton::PushButton(sc_module_name name, const PushButtonParams& p)
    : sc_module(name), out("out"), p_(p), want_(p.start_pressed), contact_(p.start_pressed), rng_(p.seed),
      pub_(this->name()) {
  SC_THREAD(run);
  SC_METHOD(release_method);
  sensitive << release_ev_;
  dont_initialize();
}

void PushButton::end_of_elaboration() {
  if (out.size() > 0) driver_ = out->register_driver(name());
}

void PushButton::set_pressed(bool v) {
  if (v == want_) return;
  want_ = v;
  if (pub_.enabled(Level::Info))
    pub_.emit(sc_time_stamp().to_seconds(), "button", {{"state", v ? "pressed" : "released"}});
  req_ev_.notify(SC_ZERO_TIME);
}

void PushButton::click(double hold_s) {
  press();
  release_ev_.cancel();
  release_ev_.notify(sc_time(hold_s, SC_SEC));
}

void PushButton::release_method() { release(); }

void PushButton::apply(bool closed) {
  if (closed != contact_) ++edges_;
  contact_ = closed;
  if (driver_ >= 0) out->drive(driver_, closed ? (p_.active_low ? Drive::Low : Drive::High) : Drive::HiZ);
  if (pub_.enabled(Level::Debug))
    pub_.emit(sc_time_stamp().to_seconds(), "contact", {{"closed", closed ? "1" : "0"}}, Level::Debug);
}

void PushButton::run() {
  apply(contact_);
  edges_ = 0;
  for (;;) {
    wait(req_ev_);
    while (contact_ != want_) {
      const bool target = want_;
      if (p_.bounce_s > 0.0 && p_.bounce_edges > 0) {
        // [B-3] bounce: target state first, then bounce_edges toggles at random
        // points inside bounce_s, then the target state again.
        std::uniform_real_distribution<double> u(0.0, p_.bounce_s / p_.bounce_edges);
        bool c = target;
        apply(c);
        for (unsigned i = 0; i < p_.bounce_edges; ++i) {
          wait(sc_time(u(rng_) + 1e-9, SC_SEC));
          c = !c;
          apply(c);
        }
        wait(sc_time(1e-9, SC_SEC));
      }
      apply(target);
    }
  }
}

}  // namespace dt::board_parts
