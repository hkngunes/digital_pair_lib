// SPDX-License-Identifier: Apache-2.0
// Generic crystal / MEMS clock oscillator (XO) with an enable pin, behavioural core (plain C++).
// Default values are the Euroquartz XO32025UITA: XO32 series, +-25 ppm, -40..85 C, 3.3 V,
// enable/disable on pad 1. The frequency is not in that part number; it is a parameter.
//
// [DS] = Euroquartz XO32 series datasheet (issue 5). [O-n] = model assumption, see
// VERI_SAYFASI_NOTLARI.md.
//
// The clock follows the library rule C1: the output is a frequency in Hz, 0 = no clock. The
// model only decides WHEN the clock is there (supply, start-up time, enable pin) and its exact
// frequency (nominal x (1 + ppm)); nobody toggles a wire every cycle.
//
// Time is passed in by the caller (seconds). advance(t) applies a start-up or enable that ended
// by t; next_event_s() tells a wrapper when to wake.
#pragma once

#include <cstdint>
#include <string>

#include "dt/obs/hub.hpp"

namespace dt::clocks::oscillator {

// What the enable pin does when it goes inactive.
enum class EnableMode : uint8_t {
  Tristate,   // output off, oscillator keeps running: back after enable_time_s [O-3]
  Standby,    // oscillator stops: back after the full start-up time
};
EnableMode enable_mode_from_string(const std::string& s);   // "tristate" | "standby"

enum class Corner : uint8_t { Nominal, Min, Max };
Corner corner_from_string(const std::string& s);           // "nominal" | "min" | "max"

// One field per manifest parameter (manifest.yaml is the reference).
struct Config {
  double freq_hz = 25e6;           // nominal frequency, from the part's frequency suffix [O-1]
  double stability_ppm = 25.0;     // XO32 "025" = +-25 ppm over temperature [DS]
  Corner corner = Corner::Nominal; // run at nominal, -stability or +stability
  double ppm_offset = 0.0;         // extra fixed error (ppm), e.g. measured on the board
  double startup_s = 5e-3;         // <= 32 MHz: 5 ms max, above: 10 ms max [DS]
  EnableMode enable_mode = EnableMode::Tristate;
  double enable_time_s = 100e-9;   // tri-state enable / disable delay [O-3]
  double vdd_min_v = 2.97;         // 3.3 V -10 % [DS supply code A]; below: no clock [O-4]
  // values used while the matching input is not driven
  bool enabled = true;             // pad 1 open = enabled [O-2]
  double vdd_v = 3.3;
};

class Core {
 public:
  explicit Core(const Config& c = Config{});

  void power_on(double t);   // supply comes up at t: clock after startup_s

  // ---- inputs (each first runs advance(t)) ------------------------------------------------
  void set_enable(bool on, double t);
  void set_vdd(double v, double t);
  void set_ppm(double ppm, double t);   // test hook: drift / measured error
  void advance(double t);

  // ---- outputs ------------------------------------------------------------------------------
  double clk_hz() const { return out_on_ ? freq_ : 0.0; }   // C1: 0 = no clock
  bool running() const { return out_on_; }
  bool oscillating() const { return osc_on_; }
  double frequency() const { return freq_; }                // what the output runs at when on
  double next_event_s() const;
  unsigned starts() const { return starts_; }
  const Config& config() const { return c_; }
  dt::obs::Publisher& publisher() { return pub_; }

 private:
  void recompute_freq();
  void reconsider(double t);
  void set_out(bool on, double t, const char* why);

  Config c_;
  double freq_ = 0, ppm_ = 0;
  double vdd_;
  bool en_, powered_ = false, osc_on_ = false, out_on_ = false;
  double osc_due_ = -1, out_due_ = -1;
  unsigned starts_ = 0;
  dt::obs::Publisher pub_;
};

}  // namespace dt::clocks::oscillator
