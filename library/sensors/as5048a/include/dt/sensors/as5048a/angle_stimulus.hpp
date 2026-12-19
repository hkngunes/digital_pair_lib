// SPDX-License-Identifier: Apache-2.0
// Mechanical angle stimulus driven by the test system.
// Pure C++ (no SystemC) so it can be unit-tested on its own.
#pragma once

#include <utility>
#include <vector>

namespace dt::sensors::as5048a {

class AngleStimulus {
 public:
  enum class Mode { Static, ConstantSpeed, Profile };

  // Fixed angle in degrees.
  void set_static(double deg);
  // angle(t) = start_deg + speed_dps * (t - t0_s)
  void set_constant_speed(double start_deg, double speed_dps, double t0_s = 0.0);
  // Piecewise-linear profile of (time_s, angle_deg) points, sorted by time.
  // Before the first point the first angle is held, after the last point the
  // last angle is held. Angles are not wrapped, so 350 -> 370 deg rotates
  // forward by 20 deg.
  void set_profile(std::vector<std::pair<double, double>> points);

  Mode mode() const { return mode_; }
  // Unwrapped mechanical angle in degrees at simulation time t_s.
  double angle_deg(double t_s) const;

 private:
  Mode mode_ = Mode::Static;
  double static_deg_ = 0.0;
  double start_deg_ = 0.0, speed_dps_ = 0.0, t0_s_ = 0.0;
  std::vector<std::pair<double, double>> profile_;
};

}  // namespace dt::sensors::as5048a
