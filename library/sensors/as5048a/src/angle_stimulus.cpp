// SPDX-License-Identifier: Apache-2.0
#include "dt/sensors/as5048a/angle_stimulus.hpp"

#include <algorithm>
#include <stdexcept>

namespace dt::sensors::as5048a {

void AngleStimulus::set_static(double deg) {
  mode_ = Mode::Static;
  static_deg_ = deg;
}

void AngleStimulus::set_constant_speed(double start_deg, double speed_dps, double t0_s) {
  mode_ = Mode::ConstantSpeed;
  start_deg_ = start_deg;
  speed_dps_ = speed_dps;
  t0_s_ = t0_s;
}

void AngleStimulus::set_profile(std::vector<std::pair<double, double>> points) {
  if (points.empty()) throw std::invalid_argument("as5048a: angle profile needs at least one point");
  if (!std::is_sorted(points.begin(), points.end(),
                      [](const auto& a, const auto& b) { return a.first < b.first; }))
    throw std::invalid_argument("as5048a: angle profile points must be sorted by time");
  mode_ = Mode::Profile;
  profile_ = std::move(points);
}

double AngleStimulus::angle_deg(double t_s) const {
  switch (mode_) {
    case Mode::Static:
      return static_deg_;
    case Mode::ConstantSpeed:
      return start_deg_ + speed_dps_ * (t_s - t0_s_);
    case Mode::Profile: {
      if (t_s <= profile_.front().first) return profile_.front().second;
      if (t_s >= profile_.back().first) return profile_.back().second;
      auto hi = std::upper_bound(profile_.begin(), profile_.end(), t_s,
                                 [](double t, const auto& p) { return t < p.first; });
      auto lo = hi - 1;
      const double span = hi->first - lo->first;
      if (span <= 0.0) return hi->second;
      const double f = (t_s - lo->first) / span;
      return lo->second + f * (hi->second - lo->second);
    }
  }
  return 0.0;
}

}  // namespace dt::sensors::as5048a
