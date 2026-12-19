// SPDX-License-Identifier: Apache-2.0
// Generic board LEDs. An LED is a load on a dt::common::Net: it never drives the
// net, it only watches the resolved level and publishes its state.
//
//   Led     one LED (or one LED behind a transistor). active_high = lit when the
//           net is High. Floating or conflicting nets count as off [B-1].
//   RgbLed  three such channels (r, g, b) with one combined "rgb" event.
#pragma once

#include <systemc>

#include <array>
#include <string>

#include "dt/common/net.hpp"
#include "dt/obs/hub.hpp"

namespace dt::board_parts {

struct LedParams {
  bool active_high = true;     // true: lit while the net is High
  std::string color = "red";   // label only (event data)
};

// Lit/unlit decision for one channel (shared by Led and RgbLed).
inline bool led_lit(dt::common::NetState s, bool active_high) {
  if (s == dt::common::NetState::High) return active_high;
  if (s == dt::common::NetState::Low) return !active_high;
  return false;  // Floating / Conflict [B-1]
}

class Led : public sc_core::sc_module {
 public:
  dt::common::NetPort in;

  SC_HAS_PROCESS(Led);
  explicit Led(sc_core::sc_module_name name, const LedParams& p = LedParams{});

  bool on() const { return on_; }
  double on_time_s() const;          // total lit time up to now
  unsigned turn_on_count() const { return turn_ons_; }
  void set_event_sink(dt::obs::EventSink s) { pub_.set_local_sink(std::move(s)); }

 private:
  void watch();
  LedParams p_;
  bool on_ = false;
  double on_since_ = 0.0, on_total_ = 0.0;
  unsigned turn_ons_ = 0;
  dt::obs::Publisher pub_;
};

struct RgbLedParams {
  bool active_high = true;   // EK-TM4C123GXL: NPN transistors, lit when the GPIO is High [S-5]
};

class RgbLed : public sc_core::sc_module {
 public:
  dt::common::NetPort r, g, b;

  SC_HAS_PROCESS(RgbLed);
  explicit RgbLed(sc_core::sc_module_name name, const RgbLedParams& p = RgbLedParams{});

  bool red() const { return on_[0]; }
  bool green() const { return on_[1]; }
  bool blue() const { return on_[2]; }
  std::string color() const;            // off, red, green, blue, yellow, cyan, magenta, white
  double on_time_s(unsigned channel) const;  // 0 = r, 1 = g, 2 = b
  void set_event_sink(dt::obs::EventSink s) { pub_.set_local_sink(std::move(s)); }

 private:
  void watch();
  dt::common::NetPort& port(unsigned i) { return i == 0 ? r : i == 1 ? g : b; }
  RgbLedParams p_;
  std::array<bool, 3> on_{};
  std::array<double, 3> on_since_{}, on_total_{};
  dt::obs::Publisher pub_;
};

}  // namespace dt::board_parts
