// SPDX-License-Identifier: Apache-2.0
// Board RESET push button: drives a reset line (sc_signal<bool>, true = held in reset, C3)
// while pressed. EK-TM4C123GXL: SW0 "RESET" on the RST pin -> tm4c123_sysctl.ext_reset.
// Added 2026-12-19 (live monitor: the board view's reset button must really reset).
#pragma once

#include <systemc>

#include "dt/common/signal.hpp"
#include "dt/obs/hub.hpp"

namespace dt::board_parts {

class ResetButton : public sc_core::sc_module {
 public:
  dt::common::SignalOutPort rst;   // true while pressed

  SC_HAS_PROCESS(ResetButton);
  explicit ResetButton(sc_core::sc_module_name name);

  void press() { set_pressed(true); }
  void release() { set_pressed(false); }
  void set_pressed(bool v);
  void click(double hold_s);          // press now, release after hold_s
  bool pressed() const { return pressed_; }
  unsigned press_count() const { return presses_; }

 private:
  void drive();
  void release_method() { release(); }
  bool pressed_ = false;
  unsigned presses_ = 0;
  sc_core::sc_event changed_, release_ev_;
  dt::obs::Publisher pub_;
};

}  // namespace dt::board_parts
