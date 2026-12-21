// SPDX-License-Identifier: Apache-2.0
#include "dt/power/hot_swap/hot_swap_core.hpp"

#include <algorithm>
#include <stdexcept>

namespace dt::power::hot_swap {

FaultMode fault_mode_from_string(const std::string& s) {
  if (s == "latch" || s.empty()) return FaultMode::Latch;
  if (s == "retry") return FaultMode::Retry;
  throw std::invalid_argument("hot_swap: fault_mode must be latch or retry, not " + s);
}

const char* to_string(State s) {
  switch (s) {
    case State::Off: return "off";
    case State::Starting: return "starting";
    case State::On: return "on";
    case State::FaultOff: return "fault_off";
  }
  return "?";
}

Core::Core(const Config& c)
    : c_(c),
      t_fault_(c.fault_time_s > 0 ? c.fault_time_s : c.ct_nf * 1e-9 * 38.9e3),
      t_retry_(c.retry_time_s > 0 ? c.retry_time_s : c.ct_nf * 1e-9 * 1.0e6),
      vin_(c.vin_v), iload_(c.iload_a), en_(c.enabled), pub_("hot_swap") {
  if (c_.imax_a < c_.ifault_a) throw std::invalid_argument("hot_swap: imax_a must be >= ifault_a");
}

double Core::iout() const {
  if (!switch_on()) return 0.0;
  return std::min(iload_, c_.imax_a);   // the hard limit caps the current [DS]
}

double Core::vout() const {
  if (!switch_on()) return 0.0;
  if (st_ == State::Starting) return vin_ * 0.5;        // ramping; any value below PG [H-2]
  if (iload_ > c_.imax_a) return vin_ * c_.imax_a / iload_;   // in current limit the rail sags [H-3]
  return vin_ - c_.ron_ohm * iload_;                     // [DS eq. 5]
}

bool Core::power_good() const { return st_ == State::On && vin_ - vout() < c_.pg_threshold_v; }

double Core::imon_v() const {
  return std::min(iout() / c_.imon_ratio * c_.imon_r_ohm, c_.imon_clamp_v);
}

double Core::next_event_s() const {
  double n = -1;
  for (double d : {start_due_, timer_due_, retry_due_})
    if (d >= 0 && (n < 0 || d < n)) n = d;
  return n;
}

void Core::set_state(State s, double t, const char* why) {
  if (s == st_) return;
  st_ = s;
  pub_.emit(t, "state", {{"state", to_string(s)}, {"cause", why}}, dt::obs::Level::Info);
}

void Core::start(double t) {
  set_state(State::Starting, t, "enable");
  start_due_ = t + c_.start_time_s;
  timer_due_ = t + t_fault_;   // the timer runs while the inrush is limited [DS Startup]
}

void Core::trip(double t, const char* why) {
  ++faults_;
  flt_ = true;
  start_due_ = timer_due_ = -1;
  set_state(State::FaultOff, t, why);
  if (c_.fault_mode == FaultMode::Retry) retry_due_ = t + t_retry_;   // latch: stays until EN/VIN cycle
  pub_.emit(t, "fault", {{"cause", why}, {"mode", c_.fault_mode == FaultMode::Retry ? "retry" : "latch"}},
            dt::obs::Level::Warn);
}

// Brings the state in line with the inputs (EN, UVLO, temperature, load).
void Core::reconsider(double t) {
  const bool can_run = en_ && vin_ok_ && !hot_;
  if (!can_run) {
    if (st_ == State::Starting || st_ == State::On) set_state(State::Off, t, hot_ ? "thermal" : (en_ ? "uvlo" : "disable"));
    start_due_ = timer_due_ = -1;
    if (hot_ && en_ && vin_ok_ && st_ != State::FaultOff) { trip(t, "thermal"); return; }
    if (!en_ || !vin_ok_) {   // EN or VIN cycle clears a latched fault [DS LTCH]
      retry_due_ = -1;
      if (flt_) { flt_ = false; pub_.emit(t, "fault_cleared", {{"cause", en_ ? "vin" : "enable"}}, dt::obs::Level::Info); }
      set_state(State::Off, t, en_ ? "uvlo" : "disable");
    }
    return;
  }
  if (st_ == State::Off) { start(t); return; }
  if (st_ == State::On) {
    if (over() && timer_due_ < 0) {
      timer_due_ = t + t_fault_;
      pub_.emit(t, "overcurrent", {{"iload_a", std::to_string(iload_)}}, dt::obs::Level::Debug);
    } else if (!over() && timer_due_ >= 0) {
      timer_due_ = -1;   // load back under ifault: timer resets [H-4]
    }
  }
}

void Core::power_on(double t) {
  vin_ok_ = vin_ >= c_.uvlo_rise_v;
  reconsider(t);
}

void Core::advance(double t) {
  for (;;) {
    const double n = next_event_s();
    if (n < 0 || n > t) return;
    if (n == timer_due_) {
      trip(n, st_ == State::Starting ? "start_timeout" : "overcurrent");
    } else if (n == start_due_) {
      start_due_ = -1;
      if (!over()) timer_due_ = -1;   // a load still over ifault keeps the same timer running
      set_state(State::On, n, "started");
      reconsider(n);
    } else if (n == retry_due_) {
      retry_due_ = -1;
      flt_ = false;
      pub_.emit(n, "retry", {}, dt::obs::Level::Info);
      set_state(State::Off, n, "retry");
      reconsider(n);
    }
  }
}

void Core::set_enable(bool en, double t) { advance(t); en_ = en; reconsider(t); }

void Core::set_vin(double v, double t) {
  advance(t);
  vin_ = v;
  if (vin_ok_ && v < c_.uvlo_rise_v - c_.uvlo_hys_v) vin_ok_ = false;
  else if (!vin_ok_ && v >= c_.uvlo_rise_v) vin_ok_ = true;
  reconsider(t);
}

void Core::set_iload(double a, double t) { advance(t); iload_ = a; reconsider(t); }

void Core::set_overtemp(bool hot, double t) { advance(t); hot_ = hot; reconsider(t); }

}  // namespace dt::power::hot_swap
