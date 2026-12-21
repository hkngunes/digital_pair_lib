// SPDX-License-Identifier: Apache-2.0
// Generic hot-swap controller / eFuse with an integrated switch, behavioural core (plain C++).
// Default values are the TI TPS2420: EN active low, PG and FLT active-low open-drain outputs,
// fault timer on CT, latch-off or auto-retry (LTCH pin).
//
// [DS] = TI SLUS903F (TPS2420, Jan 2014). [H-n] = model assumption, see VERI_SAYFASI_NOTLARI.md.
//
// What software sees of the part is digital: is the output rail on (PG), has it tripped (FLT),
// and what does IMON read. The model keeps the power side to a few numbers: VOUT follows VIN
// minus the switch drop, the load current is an input, and the current limit, fault timer and
// retry are times, not a circuit simulation.
//
// States:  Off (disabled or VIN under UVLO) -> Starting (inrush, start_time_s) -> On
//          On + load over ifault_a -> fault timer runs -> FaultOff (FLT) -> retry or latch
//
// Time is passed in by the caller (seconds). advance(t) applies every deadline that ended by
// t; next_event_s() tells a wrapper when to wake.
#pragma once

#include <cstdint>
#include <string>

#include "dt/obs/hub.hpp"

namespace dt::power::hot_swap {

enum class FaultMode : uint8_t { Latch, Retry };
FaultMode fault_mode_from_string(const std::string& s);   // "latch" | "retry"

enum class State : uint8_t { Off, Starting, On, FaultOff };
const char* to_string(State s);

// One field per manifest parameter (manifest.yaml is the reference).
struct Config {
  bool en_active_low = true;        // TPS2420: enabled while EN is low [DS pin description]
  FaultMode fault_mode = FaultMode::Latch;   // LTCH open/high = latch, low = retry [DS]
  double uvlo_rise_v = 2.85;        // VIN rising turn-on [DS EC, UVLO]
  double uvlo_hys_v = 0.15;
  double ron_ohm = 0.030;           // switch resistance [DS]
  double ifault_a = 2.0;            // fault timer starts above this; DS: 200 kOhm / R_IFLT
  double imax_a = 5.0;              // hard current limit; DS: 201 kOhm / R_IMAX
  double ct_nf = 100.0;             // CT capacitor
  double fault_time_s = 0.0;        // > 0 overrides CT x 38.9e3 s/F [DS eq. 1]
  double retry_time_s = 0.0;        // > 0 overrides CT x 1.0e6 s/F off time [DS eq. 2]
  double start_time_s = 0.001;      // inrush until PG [H-2]; longer than the fault time -> fails
  double pg_threshold_v = 0.5;      // PG true while VIN - VOUT below this [DS EC, POWERGOOD]
  double imon_ratio = 61000.0;      // I_load / I_imon [DS EC, 61 A/mA]
  double imon_r_ohm = 10000.0;      // board resistor on IMON [H-5]
  double imon_clamp_v = 2.5;        // [DS pin description]
  // values used while the matching input is not driven
  bool enabled = true;              // EN request at start (true = enabled)
  double vin_v = 12.0;
  double iload_a = 0.0;
};

class Core {
 public:
  explicit Core(const Config& c = Config{});

  void power_on(double t);

  // ---- inputs (each first runs advance(t)) ------------------------------------------------
  void set_enable(bool enabled, double t);   // logical request (pin polarity is the wrapper's)
  void set_vin(double v, double t);
  void set_iload(double a, double t);        // what the load draws (A) at the nominal rail
  void set_overtemp(bool hot, double t);     // test hook: thermal shutdown [DS 160 C] [H-6]
  void advance(double t);

  // ---- outputs ------------------------------------------------------------------------------
  State state() const { return st_; }
  bool switch_on() const { return st_ == State::Starting || st_ == State::On; }
  bool power_good() const;                   // true = PG pin asserted (low)
  bool fault() const { return flt_; }        // true = FLT pin asserted (low)
  double vout() const;                       // output rail
  double iout() const;                       // current through the switch
  double imon_v() const;
  unsigned fault_count() const { return faults_; }
  bool timer_running() const { return timer_due_ >= 0; }
  double next_event_s() const;

  // ---- derived values -----------------------------------------------------------------------
  double fault_time() const { return t_fault_; }
  double retry_time() const { return t_retry_; }
  const Config& config() const { return c_; }
  dt::obs::Publisher& publisher() { return pub_; }

 private:
  bool vin_ok() const { return vin_ok_; }
  bool over() const { return iload_ > c_.ifault_a; }
  void set_state(State s, double t, const char* why);
  void start(double t);
  void trip(double t, const char* why);
  void reconsider(double t);

  Config c_;
  double t_fault_, t_retry_;
  double vin_, iload_;
  bool en_, hot_ = false, vin_ok_ = false, flt_ = false;
  State st_ = State::Off;
  double start_due_ = -1, timer_due_ = -1, retry_due_ = -1;
  unsigned faults_ = 0;
  dt::obs::Publisher pub_;
};

}  // namespace dt::power::hot_swap
