// SPDX-License-Identifier: Apache-2.0
#include "dt/sensors/quadrature_encoder/encoder_core.hpp"

#include <cmath>

namespace dt::sensors::quadrature_encoder {

Core::Core(const Config& cfg) : cfg_(cfg) {
  if (cfg_.lines == 0) cfg_.lines = 1;
  c0_ = cfg_.angle0_deg * counts_per_deg();
  e_ = static_cast<int64_t>(std::floor(c0_ + 0.5 + 1e-9));  // band k = [k-0.5, k+0.5)
}

double Core::c_at(double t) const {
  if (t >= t_stop_) return c_stop_;
  return c0_ + v_ * (t - t0_);
}

void Core::anchor(double t) {
  c0_ = c_at(t);
  t0_ = t;
  if (t >= t_stop_) { v_ = 0; t_stop_ = kInf; }
}

void Core::set_speed_rpm(double rpm, double t) {
  anchor(t);
  t_stop_ = kInf;
  v_ = rpm / 60.0 * 4.0 * cfg_.lines;
}

void Core::set_angle_deg(double deg, double t) {
  anchor(t);
  c0_ = deg * counts_per_deg();
  if (t_stop_ != kInf) { v_ = 0; t_stop_ = kInf; }
  e_ = static_cast<int64_t>(std::floor(c0_ + 0.5 + 1e-9));  // band k = [k-0.5, k+0.5)
}

void Core::move_to_deg(double deg, double duration_s, double t) {
  anchor(t);
  const double target = deg * counts_per_deg();
  if (duration_s <= 0) { set_angle_deg(deg, t); return; }
  v_ = (target - c0_) / duration_s;
  t_stop_ = t + duration_s;
  c_stop_ = target;
}

double Core::angle_deg(double t) const { return c_at(t) / counts_per_deg(); }

double Core::speed_rpm(double t) const {
  if (t >= t_stop_) return 0.0;
  return v_ / (4.0 * cfg_.lines) * 60.0;
}

Outputs Core::outputs() const {
  Outputs o;
  const int64_t e = cfg_.reverse ? -e_ : e_;
  const int64_t m = ((e % 4) + 4) % 4;
  o.a = m == 1 || m == 2;
  o.b = m == 2 || m == 3;
  const int64_t rev = 4LL * cfg_.lines;
  o.idx = cfg_.index && (((e % rev) + rev) % rev) == 0;
  return o;
}

double Core::next_edge(double t) const {
  const double c_end = t_stop_ == kInf ? (v_ > 0 ? kInf : -kInf) : c_stop_;
  double tn = kInf;
  if (v_ > 0) {
    const double target = static_cast<double>(e_) + 0.5;   // upper band edge
    if (c_end + 1e-9 < target) return kInf;
    tn = t0_ + (target - c0_) / v_;
  } else if (v_ < 0) {
    const double target = static_cast<double>(e_) - 0.5;   // lower band edge
    if (c_end > target - 1e-9 && t_stop_ != kInf) return kInf;
    tn = t0_ + (target - c0_) / v_;
  } else {
    return kInf;
  }
  if (t_stop_ != kInf && tn > t_stop_) tn = t_stop_;
  return tn < t ? t : tn;
}

bool Core::advance(double t) {
  const double ne = next_edge(t);
  if (ne == kInf || ne > t + 1e-15) return false;
  e_ += v_ > 0 ? 1 : -1;
  return true;
}

}  // namespace dt::sensors::quadrature_encoder
