// SPDX-License-Identifier: Apache-2.0
#include "dt/timers/ltc6993/ltc6993_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace dt::timers::ltc6993 {

namespace {
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kEps = 1e-15;   // events within this of t count as due (float rounding)
std::string num(double v) {
  char b[32];
  std::snprintf(b, sizeof b, "%.9g", v);
  return b;
}
}  // namespace

uint32_t ndiv_for(int divcode) {
  const int c = std::clamp(divcode, 0, 15);
  const int range = c < 8 ? c : 15 - c;   // DIVCODE 8..15 mirror 7..0 [DS Table 1]
  return 1u << (3 * range);
}

bool pol_for(int divcode) { return std::clamp(divcode, 0, 15) >= 8; }

int divcode_for_ratio(double ratio) {
  return std::clamp(static_cast<int>(std::floor(ratio * 16.0)), 0, 15);
}

Core::Core(const Config& c)
    : cfg_(c), rset_(c.rset_ohm), tout_override_(c.tout_s), pub_("ltc6993") {
  if (c.variant < 1 || c.variant > 4) throw std::invalid_argument("ltc6993: variant must be 1..4");
  if (c.divcode >= 0) {
    if (c.divcode > 15) throw std::invalid_argument("ltc6993: divcode must be 0..15 (or -1)");
    divcode_ = c.divcode;
  } else {
    if (c.div_r1_ohm < 0 || c.div_r2_ohm < 0 || (c.div_r1_ohm == 0 && c.div_r2_ohm == 0))
      throw std::invalid_argument("ltc6993: div_r1_ohm / div_r2_ohm invalid");
    divcode_ = divcode_for_ratio(c.div_r2_ohm / (c.div_r1_ohm + c.div_r2_ohm));
  }
  if (!(c.rset_ohm > 0) && !(c.tout_s > 0))
    throw std::invalid_argument("ltc6993: rset_ohm or tout_s must be > 0");
}

// ---- timing ---------------------------------------------------------------------------------

double Core::tmaster_s() const {
  if (tout_override_ > 0) return tout_override_ / ndiv();
  return 1e-6 * rset_ / 50e3;                       // [DS] tMASTER = 1 us * RSET / 50 kOhm
}

double Core::startup_time_s() const {
  return cfg_.startup_s >= 0 ? cfg_.startup_s : 500.0 * tmaster_s();   // [DS] tSTART typ
}

double Core::rate_() const {
  if (tout_override_ <= 0 && kVset_V / rset_ < kIsetStop_A) return 0.0;  // oscillator stopped [DS]
  const double t = tout_effective_s();
  return t > 0 ? 1.0 / t : 0.0;
}

double Core::next_internal_s() const {
  double n = kInf;
  if (powered_ && !started_) n = std::min(n, start_done_at_);
  if (pending_code_ >= 0) n = std::min(n, pending_at_);
  if (active_) {
    const double r = rate_();
    if (r > 0) n = std::min(n, last_t_ + (1.0 - progress_) / r);
  }
  return n;
}

double Core::next_event_s() const {
  double n = next_internal_s();
  if (!pin_q_.empty()) n = std::min(n, pin_q_.front().first);
  return n == kInf ? -1.0 : n;
}

void Core::step_to(double t) {
  if (t <= last_t_) return;
  if (active_) progress_ = std::min(1.0, progress_ + (t - last_t_) * rate_());
  last_t_ = t;
}

void Core::schedule_pin(double t) {
  const bool lvl = powered_ && started_ && (active_ != pol());   // POL=0: high while active
  const bool last = pin_q_.empty() ? pin_ : pin_q_.back().second;
  if (lvl != last) pin_q_.emplace_back(t + cfg_.tpd_s, lvl);
}

void Core::advance(double t) {
  if (!booted_) {
    booted_ = true;
    if (cfg_.powered_at_start) power(true, 0.0);
  }
  if (t < last_t_) t = last_t_;
  for (;;) {
    const double n = next_internal_s();
    if (n == kInf || n > t + kEps) break;
    // Which internal event fires at n? (pulse end checked before stepping changes progress)
    const double r = rate_();
    const bool pulse_end = active_ && r > 0 && n >= last_t_ + (1.0 - progress_) / r - kEps;
    const bool start_end = powered_ && !started_ && n >= start_done_at_ - kEps;
    const bool div_apply = pending_code_ >= 0 && n >= pending_at_ - kEps;
    step_to(n);
    if (start_end) {
      started_ = true;
      check_config(n);
      emit(n, "startup_done", {{"divcode", std::to_string(divcode_)}, {"ndiv", std::to_string(ndiv())},
                               {"pol", pol() ? "1" : "0"}, {"tout_s", num(tout_effective_s())}});
      schedule_pin(n);   // POL=1: OUT goes high now; POL=0: stays low [DS]
    }
    if (div_apply) {
      divcode_ = pending_code_;
      pending_code_ = -1;
      emit(n, "divcode_change", {{"divcode", std::to_string(divcode_)}, {"ndiv", std::to_string(ndiv())},
                                 {"pol", pol() ? "1" : "0"}, {"tout_s", num(tout_effective_s())}});
      schedule_pin(n);   // polarity may have changed
    }
    if (pulse_end) {
      progress_ = 1.0;
      active_ = false;
      last_width_ = n - pulse_start_;
      ++timeouts_;
      emit(n, "pulse", {{"state", "end"}, {"width_s", num(last_width_)}});
      schedule_pin(n);
    }
  }
  step_to(t);
  while (!pin_q_.empty() && pin_q_.front().first <= t + kEps) {
    pin_ = pin_q_.front().second;
    pin_q_.pop_front();
  }
}

bool Core::pin_level() { return pin_; }

// ---- inputs ---------------------------------------------------------------------------------

bool Core::edge_triggers(bool level) const {
  const bool rising = cfg_.variant == 1 || cfg_.variant == 2;
  return level == rising;
}

void Core::trig(bool level, double t) {
  advance(t);
  if (!have_trig_level_) {          // first sample only sets the level, no edge [L-4]
    have_trig_level_ = true;
    trig_level_ = level;
    return;
  }
  if (level == trig_level_) return;
  trig_level_ = level;
  const bool triggering = edge_triggers(level);
  // Releasing edge right after a triggering edge: the trigger pulse was shorter than
  // tWIDTH. The model keeps the trigger and only warns [L-5].
  if (!triggering && last_trig_edge_ == last_any_edge_ && t - last_trig_edge_ < cfg_.twidth_s)
    emit(t, "trig_too_short", {{"width_s", num(t - last_trig_edge_)}}, dt::obs::Level::Warn);
  last_any_edge_ = t;
  if (!triggering) return;

  if (!powered_ || !started_) {    // TRIG ignored during start-up [DS]
    ++ignored_;
    emit(t, "trigger_ignored", {{"reason", powered_ ? "startup" : "unpowered"}}, dt::obs::Level::Debug);
    return;
  }
  const bool retriggerable = cfg_.variant == 2 || cfg_.variant == 4;
  if (active_) {
    if (!retriggerable) {           // -1/-3 ignore edges during the pulse [DS]
      ++ignored_;
      emit(t, "trigger_ignored", {{"reason", "active"}}, dt::obs::Level::Debug);
      return;
    }
    const double tre = cfg_.tretrig_s >= 0 ? cfg_.tretrig_s : (ndiv() == 1 ? 10e-9 : 50e-9);
    if (t - last_trig_edge_ < tre) {   // closer than tRETRIG: not recognised [DS]
      ++ignored_;
      emit(t, "retrig_too_fast", {{"spacing_s", num(t - last_trig_edge_)}}, dt::obs::Level::Warn);
      return;
    }
    progress_ = 0.0;                // OUT stays active until tOUT after this edge [DS]
    last_trig_edge_ = t;
    ++retriggers_;
    emit(t, "retrigger", {}, dt::obs::Level::Debug);
    return;
  }
  active_ = true;
  progress_ = 0.0;
  pulse_start_ = t;
  last_trig_edge_ = t;
  ++pulses_;
  emit(t, "pulse", {{"state", "start"}, {"tout_s", num(tout_effective_s())}});
  if (rate_() <= 0)
    emit(t, "set_stalled", {{"rset_ohm", num(rset_)}}, dt::obs::Level::Warn);
  schedule_pin(t);
}

void Core::power(bool on, double t) {
  advance(t);
  if (on == powered_) return;
  powered_ = on;
  started_ = false;
  active_ = false;
  progress_ = 0.0;
  if (on) {
    if (pending_code_ >= 0) { divcode_ = pending_code_; pending_code_ = -1; }   // read at start-up end
    start_done_at_ = t + startup_time_s();
    emit(t, "power", {{"state", "on"}, {"startup_s", num(startup_time_s())}});
  } else {
    pending_code_ = -1;
    pin_q_.clear();
    pin_ = false;                   // OUT low while unpowered [L-9]
    emit(t, "power", {{"state", "off"}});
  }
}

void Core::set_supply_v(double v, double t) {
  advance(t);
  supply_v_ = v;
  const bool out_of_range = v >= kPorRising_V && (v < kVsupplyMin_V || v > kVsupplyMax_V);
  if (out_of_range != supply_bad_) {
    supply_bad_ = out_of_range;
    if (out_of_range) emit(t, "supply_out_of_range", {{"v", num(v)}}, dt::obs::Level::Warn);
  }
  power(v >= kPorRising_V, t);
}

void Core::check_config(double t) {
  if (tout_override_ > 0) {
    const double tm = tmaster_s();
    if (tm < 1e-6 - kEps || tm > 16e-6 + kEps)   // NDIV choice rule: tOUT/16us <= NDIV <= tOUT/1us [DS]
      emit(t, "tout_out_of_range", {{"tout_s", num(tout_override_)}, {"ndiv", std::to_string(ndiv())}},
           dt::obs::Level::Warn);
    return;
  }
  if (kVset_V / rset_ < kIsetStop_A)
    emit(t, "set_stalled", {{"rset_ohm", num(rset_)}}, dt::obs::Level::Warn);
  else if (rset_ < kRsetMin_ohm || rset_ > kRsetMax_ohm)
    emit(t, "rset_out_of_range", {{"rset_ohm", num(rset_)}}, dt::obs::Level::Warn);
  if (cfg_.divcode < 0 && !div_checked_) {
    div_checked_ = true;
    const double ratio = cfg_.div_r2_ohm / (cfg_.div_r1_ohm + cfg_.div_r2_ohm);
    if (std::fabs(ratio - nominal_ratio(divcode_)) > kDivTolerance)
      emit(t, "div_marginal", {{"ratio", num(ratio)}, {"divcode", std::to_string(divcode_)}},
           dt::obs::Level::Warn);
  }
}

void Core::set_rset(double ohm, double t) {
  advance(t);                       // progress so far at the old rate [L-6]
  if (!(ohm > 0)) throw std::invalid_argument("ltc6993: rset must be > 0");
  rset_ = ohm;
  emit(t, "rset_change", {{"rset_ohm", num(ohm)}, {"tout_s", num(tout_effective_s())}}, dt::obs::Level::Debug);
  if (started_) check_config(t);
}

void Core::set_tout(double s, double t) {
  advance(t);
  tout_override_ = s > 0 ? s : 0.0;
  if (started_) check_config(t);
}

void Core::set_div_ratio(double ratio, double t) {
  const int code = divcode_for_ratio(ratio);
  if (std::fabs(ratio - nominal_ratio(code)) > kDivTolerance)
    emit(t, "div_marginal", {{"ratio", num(ratio)}, {"divcode", std::to_string(code)}}, dt::obs::Level::Warn);
  set_divcode(code, t);
}

void Core::set_divcode(int code, double t) {
  advance(t);
  code = std::clamp(code, 0, 15);
  const int target = pending_code_ >= 0 ? pending_code_ : divcode_;
  if (code == target) return;
  if (!powered_ || !started_) {     // read at the end of start-up [DS]
    divcode_ = code;
    pending_code_ = -1;
    return;
  }
  if (code == divcode_) {           // back to the current code before the change landed
    pending_code_ = -1;
    return;
  }
  pending_code_ = code;             // tDIVCODE = 16 * (|delta| + 6) * tMASTER [DS]
  pending_at_ = t + 16.0 * (std::abs(code - divcode_) + 6) * tmaster_s();
  emit(t, "divcode_pending", {{"divcode", std::to_string(code)}, {"at_s", num(pending_at_)}},
       dt::obs::Level::Debug);
}

}  // namespace dt::timers::ltc6993
