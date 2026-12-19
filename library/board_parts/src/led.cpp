// SPDX-License-Identifier: Apache-2.0
#include "dt/board_parts/led.hpp"

namespace dt::board_parts {

using namespace sc_core;
using dt::obs::Level;

static double now_s() { return sc_time_stamp().to_seconds(); }

Led::Led(sc_module_name name, const LedParams& p) : sc_module(name), in("in"), p_(p), pub_(this->name()) {
  SC_THREAD(watch);
}

double Led::on_time_s() const { return on_total_ + (on_ ? now_s() - on_since_ : 0.0); }

void Led::watch() {
  if (in.size() == 0) return;
  for (;;) {
    const bool lit = led_lit(in->state(), p_.active_high);
    if (lit != on_) {
      const double t = now_s();
      if (lit) { on_since_ = t; ++turn_ons_; } else { on_total_ += t - on_since_; }
      on_ = lit;
      if (pub_.enabled(Level::Info)) pub_.emit(t, "led", {{"state", lit ? "on" : "off"}, {"color", p_.color}});
    }
    wait(in->value_changed_event());
  }
}

RgbLed::RgbLed(sc_module_name name, const RgbLedParams& p)
    : sc_module(name), r("r"), g("g"), b("b"), p_(p), pub_(this->name()) {
  SC_THREAD(watch);
}

std::string RgbLed::color() const {
  static const char* names[8] = {"off", "red", "green", "yellow", "blue", "magenta", "cyan", "white"};
  return names[(on_[0] ? 1 : 0) | (on_[1] ? 2 : 0) | (on_[2] ? 4 : 0)];
}

double RgbLed::on_time_s(unsigned c) const {
  return c > 2 ? 0.0 : on_total_[c] + (on_[c] ? now_s() - on_since_[c] : 0.0);
}

void RgbLed::watch() {
  sc_event_or_list any;
  bool have = false;
  for (unsigned i = 0; i < 3; ++i)
    if (port(i).size() > 0) { any |= port(i)->value_changed_event(); have = true; }
  if (!have) return;
  for (;;) {
    bool changed = false;
    const double t = now_s();
    for (unsigned i = 0; i < 3; ++i) {
      const bool lit = port(i).size() > 0 && led_lit(port(i)->state(), p_.active_high);
      if (lit == on_[i]) continue;
      if (lit) on_since_[i] = t; else on_total_[i] += t - on_since_[i];
      on_[i] = lit;
      changed = true;
    }
    if (changed && pub_.enabled(Level::Info))
      pub_.emit(t, "rgb", {{"color", color()}, {"r", on_[0] ? "1" : "0"}, {"g", on_[1] ? "1" : "0"},
                           {"b", on_[2] ? "1" : "0"}});
    wait(any);
  }
}

}  // namespace dt::board_parts
