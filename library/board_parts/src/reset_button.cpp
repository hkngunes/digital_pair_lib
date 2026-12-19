// SPDX-License-Identifier: Apache-2.0
#include "dt/board_parts/reset_button.hpp"

namespace dt::board_parts {

using namespace sc_core;

ResetButton::ResetButton(sc_module_name name) : sc_module(name), rst("rst"), pub_(this->name()) {
  SC_METHOD(drive);
  sensitive << changed_;
  SC_METHOD(release_method);
  sensitive << release_ev_;
  dont_initialize();
}

void ResetButton::set_pressed(bool v) {
  if (v == pressed_) return;
  pressed_ = v;
  if (v) ++presses_;
  if (pub_.enabled(dt::obs::Level::Info))
    pub_.emit(sc_time_stamp().to_seconds(), "button", {{"state", v ? "pressed" : "released"}});
  changed_.notify(SC_ZERO_TIME);
}

void ResetButton::click(double hold_s) {
  press();
  release_ev_.cancel();
  release_ev_.notify(sc_time(hold_s, SC_SEC));
}

void ResetButton::drive() { dt::common::write_if_bound(rst, pressed_); }

}  // namespace dt::board_parts
