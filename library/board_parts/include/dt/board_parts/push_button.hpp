// SPDX-License-Identifier: Apache-2.0
// Generic push button (momentary switch) on a dt::common::Net.
//
// The switch closes to one rail: with active_low = true (the usual case, and the
// EK-TM4C123GXL SW1/SW2 [S-5][B-2]) a pressed button drives Low and a released
// button is open (HiZ), so the MCU needs a pull-up (internal GPIOPUR or a board
// resistor modelled elsewhere). active_low = false closes to VDD.
//
// The test system presses the button on the simulation clock:
//   sw1.press();  sw1.release();  sw1.click(0.050);   // 50 ms press
// Optional contact bounce: bounce_edges extra make/break edges spread over
// bounce_s after each press and release (deterministic, seeded).
#pragma once

#include <systemc>

#include <cstdint>
#include <random>
#include <string>

#include "dt/common/net.hpp"
#include "dt/obs/hub.hpp"

namespace dt::board_parts {

struct PushButtonParams {
  bool active_low = true;
  double bounce_s = 0.0;       // bounce window after each change, 0 = clean contact
  unsigned bounce_edges = 0;   // extra edges inside the window (even number keeps the final state)
  uint32_t seed = 1;
  bool start_pressed = false;
};

class PushButton : public sc_core::sc_module {
 public:
  dt::common::NetPort out;

  SC_HAS_PROCESS(PushButton);
  explicit PushButton(sc_core::sc_module_name name, const PushButtonParams& p = PushButtonParams{});

  // ---- test hooks (call from sc_main between sc_start() calls or from a test thread)
  void press() { set_pressed(true); }
  void release() { set_pressed(false); }
  void set_pressed(bool v);
  void click(double hold_s);         // press now, release after hold_s
  bool pressed() const { return want_; }
  bool contact_closed() const { return contact_; }  // includes bounce
  unsigned contact_edges() const { return edges_; }
  void set_event_sink(dt::obs::EventSink s) { pub_.set_local_sink(std::move(s)); }

 private:
  void end_of_elaboration() override;
  void run();
  void release_method();
  void apply(bool closed);
  PushButtonParams p_;
  bool want_, contact_;
  unsigned edges_ = 0;
  int driver_ = -1;
  std::mt19937 rng_;
  sc_core::sc_event req_ev_, release_ev_;
  dt::obs::Publisher pub_;
};

}  // namespace dt::board_parts
