// SPDX-License-Identifier: Apache-2.0
// Generic incremental (quadrature) encoder: A, B and index outputs from a shaft angle.
// Plain C++ (no SystemC). Time in seconds.
//
// Count model: the shaft position in quarter-cycles ("counts", 4 * lines per revolution)
// is a piecewise linear function of time c(t). The integer count is e = round(c): count k
// covers [k-0.5, k+0.5), so the start angle sits in the middle of a state and the first
// edge comes after half a count in either direction. Output state from e:
//   e mod 4 = 0 -> A=0 B=0, 1 -> A=1 B=0, 2 -> A=1 B=1, 3 -> A=0 B=1
// so a positive speed gives A leading B (the usual "forward" / clockwise convention).
// Index is high for one quarter-cycle per revolution, at e mod (4*lines) == 0 (A=0, B=0).
// Only one output changes per step, so a QEI never sees a phase error from normal
// motion. set_angle_deg() jumps and may (deliberately) produce one.
#pragma once

#include <cstdint>
#include <limits>

namespace dt::sensors::quadrature_encoder {

struct Config {
  uint32_t lines = 1024;      // pulses per revolution on each channel (PPR); counts = 4 * lines
  bool index = true;          // index (Z) channel present
  bool reverse = false;       // swap the direction convention (B leads A for positive speed)
  double angle0_deg = 0.0;    // initial shaft angle
};

struct Outputs { bool a = false, b = false, idx = false; };

class Core {
 public:
  static constexpr double kInf = std::numeric_limits<double>::infinity();
  explicit Core(const Config& cfg = Config{});

  // ---- Motion (all take the current time t) ------------------------------------------
  void set_speed_rpm(double rpm, double t);                   // constant speed from t
  void set_angle_deg(double deg, double t);                   // jump (outputs change at once)
  void move_to_deg(double deg, double duration_s, double t);  // ramp at constant speed, then stop

  // ---- Queries -------------------------------------------------------------------------
  double angle_deg(double t) const;     // continuous shaft angle
  double speed_rpm(double t) const;
  int64_t count() const { return e_; }  // integer quarter-cycle count of the current outputs
  Outputs outputs() const;
  double next_edge(double t) const;     // time of the next output change after t (kInf if none)
  bool advance(double t);               // move one count if due at t; true if outputs changed
  const Config& config() const { return cfg_; }

 private:
  double counts_per_deg() const { return 4.0 * cfg_.lines / 360.0; }
  double c_at(double t) const;          // continuous counts at t
  void anchor(double t);

  Config cfg_;
  double c0_ = 0, t0_ = 0, v_ = 0;      // counts, s, counts/s
  double t_stop_ = kInf, c_stop_ = 0;
  int64_t e_ = 0;
};

}  // namespace dt::sensors::quadrature_encoder
