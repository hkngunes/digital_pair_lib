// SPDX-License-Identifier: Apache-2.0
#include "dt/analog/comparator/comparator_core.hpp"

#include <stdexcept>

namespace dt::analog::comparator {

Output output_from_string(const std::string& s) {
  if (s == "open_drain" || s.empty()) return Output::OpenDrain;
  if (s == "push_pull") return Output::PushPull;
  throw std::invalid_argument("comparator: output must be open_drain or push_pull, not " + s);
}

RefTo ref_to_from_string(const std::string& s) {
  if (s == "none" || s.empty()) return RefTo::None;
  if (s == "in_p") return RefTo::InP;
  if (s == "in_n") return RefTo::InN;
  throw std::invalid_argument("comparator: ref_to must be none, in_p or in_n, not " + s);
}

Core::Core(const Config& c)
    : c_(c), vref_eff_(c.vref_v * (1.0 + c.vref_error_pct / 100.0)), in_p_(c.in_p_v), in_n_(c.in_n_v),
      vdd_(c.vdd_v), pub_("comparator") {
  if (c_.ref_to != RefTo::None && c_.vref_v <= 0.0)
    throw std::invalid_argument("comparator: ref_to needs a part with a reference (vref_v > 0)");
}

double Core::v_plus() const { return c_.ref_to == RefTo::InP ? vref_eff_ : in_p_ * c_.in_p_scale; }

double Core::v_minus() const {
  return (c_.ref_to == RefTo::InN ? vref_eff_ : in_n_ * c_.in_n_scale) + c_.offset_v;
}

// With hysteresis the threshold moves by hysteresis_v / 2 away from the present output [C-4].
bool Core::wanted() const {
  const double d = v_plus() - v_minus();
  const double h = c_.hysteresis_v / 2.0;
  return target_ ? d > -h : d > h;
}

void Core::power_on(double t) {
  powered_ = vdd_ >= c_.vdd_min_v;
  target_ = false;
  out_ = powered_ ? wanted() : off_level();
  target_ = out_;
  due_s_ = -1;
  pub_.emit(t, "output", {{"level", out_ ? "high" : "low"}, {"cause", "power_on"}}, dt::obs::Level::Info);
}

void Core::advance(double t) {
  if (due_s_ >= 0 && t >= due_s_) {
    due_s_ = -1;
    if (out_ != target_) {
      out_ = target_;
      ++toggles_;
      pub_.emit(t, "output", {{"level", out_ ? "high" : "low"}, {"vp", std::to_string(v_plus())},
                              {"vn", std::to_string(v_minus())}}, dt::obs::Level::Debug);
    }
  }
}

// A new input value: the output follows after tpd. If the inputs go back before the delay ends
// the pending change is dropped (a pulse shorter than tpd does not reach OUT) [C-1].
void Core::evaluate(double t, bool immediate) {
  advance(t);
  if (!powered_) return;
  const bool w = wanted();
  if (w == target_ && (due_s_ >= 0 || w == out_)) return;
  target_ = w;
  if (target_ == out_) { due_s_ = -1; return; }
  if (immediate) { out_ = target_; ++toggles_; due_s_ = -1; return; }
  due_s_ = t + (target_ ? c_.tpd_lh_s : c_.tpd_hl_s);
}

void Core::set_in_p(double v, double t) { advance(t); in_p_ = v; evaluate(t, false); }
void Core::set_in_n(double v, double t) { advance(t); in_n_ = v; evaluate(t, false); }

void Core::set_vdd(double v, double t) {
  advance(t);
  vdd_ = v;
  const bool p = vdd_ >= c_.vdd_min_v;
  if (p == powered_) return;
  powered_ = p;
  if (!p) {
    due_s_ = -1;
    if (out_ != off_level()) ++toggles_;
    out_ = target_ = off_level();
    pub_.emit(t, "vdd_low", {{"vdd_v", std::to_string(v)}}, dt::obs::Level::Warn);
  } else {
    target_ = out_;
    evaluate(t, false);   // comes up like a normal input change [C-2]
  }
}

}  // namespace dt::analog::comparator
