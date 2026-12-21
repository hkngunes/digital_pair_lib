// SPDX-License-Identifier: Apache-2.0
#include "dt/clocks/oscillator/oscillator_core.hpp"

#include <stdexcept>

namespace dt::clocks::oscillator {

EnableMode enable_mode_from_string(const std::string& s) {
  if (s == "tristate" || s.empty()) return EnableMode::Tristate;
  if (s == "standby") return EnableMode::Standby;
  throw std::invalid_argument("oscillator: enable_mode must be tristate or standby, not " + s);
}

Corner corner_from_string(const std::string& s) {
  if (s == "nominal" || s.empty()) return Corner::Nominal;
  if (s == "min") return Corner::Min;
  if (s == "max") return Corner::Max;
  throw std::invalid_argument("oscillator: corner must be nominal, min or max, not " + s);
}

Core::Core(const Config& c) : c_(c), ppm_(c.ppm_offset), vdd_(c.vdd_v), en_(c.enabled), pub_("oscillator") {
  if (c_.freq_hz <= 0) throw std::invalid_argument("oscillator: freq_hz must be > 0");
  recompute_freq();
}

void Core::recompute_freq() {
  double ppm = ppm_;
  if (c_.corner == Corner::Min) ppm -= c_.stability_ppm;
  if (c_.corner == Corner::Max) ppm += c_.stability_ppm;
  freq_ = c_.freq_hz * (1.0 + ppm * 1e-6);
}

double Core::next_event_s() const {
  if (osc_due_ >= 0 && (out_due_ < 0 || osc_due_ < out_due_)) return osc_due_;
  return out_due_;
}

void Core::set_out(bool on, double t, const char* why) {
  if (on == out_on_) return;
  out_on_ = on;
  pub_.emit(t, "clock", {{"hz", std::to_string(clk_hz())}, {"cause", why}}, dt::obs::Level::Info);
}

// Brings the oscillator and the output in line with supply and enable.
void Core::reconsider(double t) {
  const bool osc_wanted = powered_ && (en_ || c_.enable_mode == EnableMode::Tristate);
  if (!osc_wanted) {
    osc_on_ = false;
    osc_due_ = out_due_ = -1;
    set_out(false, t, powered_ ? "standby" : "vdd_low");
    return;
  }
  if (!osc_on_ && osc_due_ < 0) {   // start the crystal
    osc_due_ = t + c_.startup_s;
    out_due_ = -1;
    set_out(false, t, "starting");
    return;
  }
  if (!osc_on_) return;             // still starting; advance() turns the output on
  if (en_ != out_on_) {
    if (out_due_ < 0) out_due_ = t + c_.enable_time_s;
  } else {
    out_due_ = -1;                  // a short enable glitch never reached the output
  }
}

void Core::power_on(double t) {
  powered_ = vdd_ >= c_.vdd_min_v;
  reconsider(t);
}

void Core::advance(double t) {
  for (;;) {
    const double n = next_event_s();
    if (n < 0 || n > t) return;
    if (n == osc_due_) {
      osc_due_ = -1;
      osc_on_ = true;
      ++starts_;
      pub_.emit(n, "started", {{"hz", std::to_string(freq_)}}, dt::obs::Level::Debug);
      if (en_) set_out(true, n, "started");
    } else {
      out_due_ = -1;
      set_out(en_, n, en_ ? "enable" : "disable");
    }
  }
}

void Core::set_enable(bool on, double t) {
  advance(t);
  en_ = on;
  reconsider(t);
}

void Core::set_vdd(double v, double t) {
  advance(t);
  vdd_ = v;
  const bool p = v >= c_.vdd_min_v;
  if (p == powered_) return;
  powered_ = p;
  if (!p) pub_.emit(t, "vdd_low", {{"vdd_v", std::to_string(v)}}, dt::obs::Level::Warn);
  reconsider(t);
}

void Core::set_ppm(double ppm, double t) {
  advance(t);
  ppm_ = ppm;
  const bool was = out_on_;
  recompute_freq();
  if (was) pub_.emit(t, "clock", {{"hz", std::to_string(clk_hz())}, {"cause", "ppm"}}, dt::obs::Level::Info);
}

}  // namespace dt::clocks::oscillator
