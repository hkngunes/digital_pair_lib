// SPDX-License-Identifier: Apache-2.0
#include "dt/interfaces/rs485/rs485_core.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>

namespace dt::interfaces::rs485 {

using dt::obs::Level;
using dt::serial::SerialFrame;

namespace {
constexpr double kPast = -1e300;   // "before power-on" in a history
constexpr double kKeep_s = 1.0;    // history kept for frame look-back (slowest frame ~40 ms)

// Sources: VERI_SAYFASI_NOTLARI.md (R-1..R-3 tables). Enable/disable times are the datasheet
// maximums (only maximums are given); propagation delays are typical values [V-4].
const Variant kVariants[] = {
    // name       max_bps  drv_pd  rcv_pd  drv_en  drv_dis rcv_en  rcv_dis  te     te_dly  shdn   entry   wake   fs_term iso    vdd2
    {"LTC2855",   20e6,    10e-9,  50e-9,  70e-9,  70e-9,  50e-9,  50e-9,   true,  100e-6, true,  100e-9, 8e-6,  true,   false, false},
    {"ADM2682E",  16e6,    63e-9,  94e-9,  120e-9, 150e-9, 15e-9,  15e-9,   false, 0,      false, 0,      0,     true,   true,  false},
    {"ADM2491E",  16e6,    45e-9,  60e-9,  55e-9,  55e-9,  13e-9,  13e-9,   false, 0,      false, 0,      0,     false,  true,  true},
};

std::string upper(std::string s) {
  for (char& c : s) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  return s;
}
std::string num(double v) {
  char b[32];
  std::snprintf(b, sizeof b, "%g", v);
  return b;
}
std::string hex(unsigned v) {
  char b[16];
  std::snprintf(b, sizeof b, "0x%02X", v);
  return b;
}
}  // namespace

const Variant& variant(Part p) { return kVariants[static_cast<int>(p)]; }
const char* to_string(Part p) { return variant(p).name; }

bool parse_part(const std::string& s, Part& out) {
  const std::string u = upper(s);
  for (int i = 0; i < 3; ++i) {
    const std::string base = kVariants[i].name;
    if (u.compare(0, base.size(), base) == 0) { out = static_cast<Part>(i); return true; }
  }
  return false;
}

Core::Core(const Config& c)
    : cfg_(c), de_(c.de), re_n_(c.re_n), te_(c.te), vdd2_(c.bus_side_powered) {
  drv_ = {{kPast, de_}};
  rcv_ = {{kPast, !re_n_}};
  term_ = {{kPast, var().has_te && te_}};
  vdd2_hist_ = {{kPast, vdd2_}};
  if (!de_ && re_n_ && !te_) idle_since_ = kPast;   // power-on straight into shutdown
}

// ---- histories ------------------------------------------------------------------------

bool Core::at(const History& h, double t, bool dflt) {
  bool v = dflt;
  for (const auto& e : h) {
    if (e.first > t) break;
    v = e.second;
  }
  return v;
}

void Core::set_future(History& h, double t_change, double t_effect, bool v) {
  // A pin change cancels effects of earlier changes that have not happened yet.
  while (!h.empty() && h.back().first > t_change) h.pop_back();
  if (h.empty() || h.back().second != v) h.emplace_back(t_effect, v);
  // Forget old entries, keeping the one in force at t_change - kKeep_s.
  size_t first = 0;
  while (first + 1 < h.size() && h[first + 1].first <= t_change - kKeep_s) ++first;
  if (first) h.erase(h.begin(), h.begin() + static_cast<long>(first));
}

double Core::next_after(const History& h, double t) {
  for (const auto& e : h)
    if (e.first > t) return e.first;
  return -1;
}

// ---- pins -----------------------------------------------------------------------------

void Core::update_shutdown_tracking(double t) {
  const bool idle = !de_ && re_n_ && !te_;
  if (!idle) idle_since_ = -1;
  else if (idle_since_ == -1) idle_since_ = t;
}

bool Core::in_shutdown_at(double t) const {
  return var().has_shutdown && idle_since_ != -1 && t - idle_since_ >= var().shutdown_entry_s;
}

void Core::set_de(bool v, double t) {
  if (v == de_) return;
  const bool shut = in_shutdown_at(t);
  de_ = v;
  const double d = v ? (shut ? var().wake_s : var().driver_enable_s) : var().driver_disable_s;
  set_future(drv_, t, t + d, v);
  update_shutdown_tracking(t);
  pub_.emit(t, "pin", {{"pin", "de"}, {"value", v ? "1" : "0"}, {"effective_s", num(t + d)},
                       {"from_shutdown", shut ? "true" : "false"}}, Level::Debug);
}

void Core::set_re_n(bool v, double t) {
  if (v == re_n_) return;
  const bool shut = in_shutdown_at(t);
  re_n_ = v;
  const double d = !v ? (shut ? var().wake_s : var().receiver_enable_s) : var().receiver_disable_s;
  set_future(rcv_, t, t + d, !v);
  update_shutdown_tracking(t);
  pub_.emit(t, "pin", {{"pin", "re_n"}, {"value", v ? "1" : "0"}, {"effective_s", num(t + d)},
                       {"from_shutdown", shut ? "true" : "false"}}, Level::Debug);
}

void Core::set_te(bool v, double t) {
  if (v == te_) return;
  te_ = v;
  if (var().has_te) set_future(term_, t, t + var().te_delay_s, v);
  update_shutdown_tracking(t);
  pub_.emit(t, "pin", {{"pin", "te"}, {"value", v ? "1" : "0"},
                       {"has_te", var().has_te ? "true" : "false"}}, Level::Debug);
}

void Core::set_bus_power(bool on, double t) {
  if (on == vdd2_) return;
  vdd2_ = on;
  set_future(vdd2_hist_, t, t, on);
  if (var().has_vdd2)
    pub_.emit(t, "bus_power", {{"on", on ? "true" : "false"}}, on ? Level::Info : Level::Warn);
}

// ---- effective state ------------------------------------------------------------------

bool Core::driver_on_at(double t) const {
  if (var().has_vdd2 && !at(vdd2_hist_, t, vdd2_)) return false;   // DS-3 Table 10
  return at(drv_, t, de_);
}
bool Core::receiver_on_at(double t) const { return at(rcv_, t, !re_n_); }
bool Core::termination_on_at(double t) const { return cfg_.external_termination || at(term_, t, false); }

double Core::next_change_s(double t) const {
  double n = -1;
  auto take = [&](double x) { if (x > t && (n < 0 || x < n)) n = x; };
  take(next_after(drv_, t));
  take(next_after(rcv_, t));
  take(next_after(term_, t));
  return n;
}

RxOut Core::receiver_output(Line line, bool terminated, double t) const {
  if (!receiver_on_at(t)) return RxOut::HiZ;
  if (var().has_vdd2 && !at(vdd2_hist_, t, vdd2_)) return RxOut::High;   // DS-3 Table 11, VDD2 off
  switch (line) {
    case Line::High: return RxOut::High;
    case Line::Low: return RxOut::Low;
    case Line::Floating:   // open line: all three fail-safe high; terminated idle: part dependent
      return terminated && !var().failsafe_terminated ? RxOut::Indeterminate : RxOut::High;
    case Line::Conflict: return RxOut::Indeterminate;
  }
  return RxOut::Indeterminate;
}

// ---- frame level ----------------------------------------------------------------------

void Core::speed_check(const SerialFrame& f, double t) {
  if (speed_warned_ || f.bit_time_s <= 0) return;
  const double bps = 1.0 / f.bit_time_s;
  if (bps > var().max_bps * 1.0001) {
    speed_warned_ = true;
    pub_.emit(t, "overspeed", {{"bps", num(bps)}, {"max_bps", num(var().max_bps)}, {"part", var().name}},
              Level::Warn);
  }
}

TxResult Core::transmit(const SerialFrame& f, double t_end, SerialFrame& on_line) {
  speed_check(f, t_end);
  ++tx_count_;
  on_line = f;
  const double bt = f.bit_time_s;
  const double ts = t_end - f.duration_s();
  if (!driver_on_at(ts + 0.5 * bt)) {   // no start bit on the line [V-2]
    ++dropped_tx_;
    pub_.emit(t_end, "de_late", {{"data", hex(f.data)}, {"start_s", num(ts)},
                                 {"cause", var().has_vdd2 && !vdd2_ ? "no_bus_power" : "driver_off"}},
              Level::Warn);
    return TxResult::NotSent;
  }
  bool cut = false;
  if (f.is_break) {
    for (double x = ts + bt; x < t_end; x += bt)
      if (!driver_on_at(x)) { on_line.break_s = x - ts; cut = true; break; }
  } else {
    // Bits sent while the driver is off read as the idle level 1 (fail-safe) [V-1].
    for (unsigned i = 0; i < f.data_bits; ++i)
      if (!driver_on_at(ts + (1.5 + i) * bt)) { on_line.data |= static_cast<uint16_t>(1u << i); cut = true; }
    unsigned k = 1 + f.data_bits;
    if (f.has_parity) {
      if (!driver_on_at(ts + (k + 0.5) * bt)) { on_line.parity_bit = true; cut = true; }
      ++k;
    }
    for (unsigned s = 0; s < f.stop_bits; ++s, ++k)
      if (!driver_on_at(ts + (k + 0.5) * bt)) { on_line.stop_ok = true; cut = true; }
  }
  if (cut) {
    ++truncated_;
    pub_.emit(t_end, "de_early_release", {{"data", hex(f.data)}, {"on_line", hex(on_line.data)},
                                          {"break", f.is_break ? "true" : "false"}}, Level::Warn);
    return TxResult::Truncated;
  }
  pub_.emit(t_end, "tx_byte", {{"data", hex(f.data)}}, Level::Trace);
  return TxResult::Sent;
}

RxResult Core::receive(const SerialFrame& f, double t_end, const void* sender, SerialFrame& out) {
  out = f;
  const double ts = t_end - f.duration_s();
  const double eps = 1e-12;
  RxResult r = RxResult::Delivered;
  // Two characters overlapping on one line from different drivers: contention [V-3].
  if (sender != last_sender_ && last_rx_end_ > ts + eps && last_rx_start_ < t_end - eps) {
    ++collisions_;
    out.stop_ok = false;
    out.data = static_cast<uint16_t>(out.data & last_rx_data_);
    pub_.emit(t_end, "collision", {{"data", hex(f.data)}, {"overlap_s", num(last_rx_end_ - ts)}}, Level::Warn);
    r = RxResult::Collision;
  }
  if (t_end >= last_rx_end_) { last_rx_start_ = ts; last_rx_end_ = t_end; last_sender_ = sender; last_rx_data_ = f.data; }

  if (var().has_vdd2 && !at(vdd2_hist_, t_end, vdd2_)) return RxResult::NoBusPower;
  if (!receiver_on_at(ts + 0.5 * f.bit_time_s) || !receiver_on_at(t_end)) {
    pub_.emit(t_end, "rx_disabled", {{"data", hex(f.data)}}, Level::Debug);
    return RxResult::ReceiverOff;
  }
  ++rx_count_;
  pub_.emit(t_end, "rx_byte", {{"data", hex(out.data)}, {"echo", sender == this ? "true" : "false"}},
            Level::Trace);
  return r;
}

}  // namespace dt::interfaces::rs485
