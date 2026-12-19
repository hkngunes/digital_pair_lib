// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM QEI behaviour, plain C++ (no SystemC).
//
// Inputs PhA, PhB, IDX arrive as pin levels with a time stamp (set_inputs). The core
// applies the optional input filter, inversion and swap, decodes quadrature (x2 or x4)
// or clock/direction signals, keeps the position integrator, direction, phase error,
// index and the velocity capture (pre-divider, timer, COUNT -> SPEED).
// Time is in picoseconds. The core is lazy: the velocity timer and the input filter
// are evaluated in advance(now); next_deadline() names the next time the outside
// must call advance (a filter decision or a timer interrupt).
// Assumptions are tagged [Q-n] and listed in VERI_SAYFASI_NOTLARI.md.
#pragma once

#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <string>

#include "dt/obs/hub.hpp"
#include "dt/soc/tm4c123/qei/qei_regs.hpp"

namespace dt::soc::tm4c123::qei {

using Ps = uint64_t;  // picoseconds
constexpr Ps kNever = std::numeric_limits<Ps>::max();
inline Ps to_ps(double s) { return s <= 0 ? 0 : static_cast<Ps>(s * 1e12 + 0.5); }
inline double to_s(Ps p) { return static_cast<double>(p) * 1e-12; }

struct Config {
  unsigned index = 0;        // 0 = QEI0, 1 = QEI1
  double sysclk_hz = 16e6;   // system clock until set_sysclk_hz()
};

class Core {
 public:
  explicit Core(const Config& cfg = Config{});

  void reset(Ps now);
  void set_sysclk_hz(double hz, Ps now);
  double sysclk_hz() const { return hz_; }

  // ---- Bus side ----------------------------------------------------------------------
  bool has_register(uint32_t off) const;
  uint32_t read(uint32_t off, Ps now);
  uint32_t peek(uint32_t off) const;   // no side effects (TIME at the last advance)
  void write(uint32_t off, uint32_t value, Ps now);

  // ---- Pins: PhA, PhB, IDX levels (after the GPIO pad) --------------------------------
  void set_inputs(bool pha, bool phb, bool idx, Ps now);

  // ---- Time --------------------------------------------------------------------------
  Ps next_deadline() const;
  void advance(Ps now);

  // ---- Outputs -----------------------------------------------------------------------
  std::function<void(bool)> on_irq;    // level: (RIS & INTEN) != 0
  dt::obs::Publisher& publisher() { return pub_; }

  // ---- Introspection -----------------------------------------------------------------
  uint32_t position() const { return pos_; }
  bool backward() const { return stat_ & STAT_DIRECTION; }
  uint32_t speed() const { return speed_; }
  uint32_t raw_interrupts() const { return ris_; }
  bool irq_level() const { return irq_; }
  const Config& config() const { return cfg_; }

 private:
  bool enabled() const { return ctl_ & CTL_ENABLE; }
  bool vel_on() const { return (ctl_ & CTL_ENABLE) && (ctl_ & CTL_VELEN); }
  Ps vel_period_ps() const;
  Ps filter_delay_ps() const;
  void logical(bool& a, bool& b, bool& i) const;
  void accept(Ps t);                 // decode accepted levels at time t
  void step(bool forward, Ps t);
  void set_direction(bool backward, Ps t);
  void expire_velocity(Ps t);
  void update_irq(Ps t);
  void emit(Ps t, const std::string& type, std::map<std::string, std::string> d,
            dt::obs::Level l = dt::obs::Level::Info);

  Config cfg_;
  double hz_;
  Ps last_ = 0;
  // registers
  uint32_t ctl_ = 0, stat_ = 0, pos_ = 0, maxpos_ = 0, load_ = 0, count_ = 0, speed_ = 0, inten_ = 0, ris_ = 0;
  // velocity
  Ps vel_start_ = 0;
  uint32_t prediv_ = 0;
  // inputs: raw pin level, accepted (filtered) level, pending filter decision
  bool raw_[3] = {false, false, false};
  bool acc_[3] = {false, false, false};
  Ps due_[3] = {kNever, kNever, kNever};
  bool sa_ = false, sb_ = false, si_ = false;  // decoder view (after invert/swap)
  bool irq_ = false;
  dt::obs::Publisher pub_;
};

}  // namespace dt::soc::tm4c123::qei
