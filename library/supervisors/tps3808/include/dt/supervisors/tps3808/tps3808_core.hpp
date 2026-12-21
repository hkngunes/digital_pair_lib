// SPDX-License-Identifier: Apache-2.0
// TI TPS3808G01 voltage supervisor / reset generator, behavioural core (plain C++, no SystemC).
//
// [DS] = TI SBVS103D (TPS3808-EP, Dec 2014), the datasheet of the TPS3808G01MDBVTEP.
// [DS-N] = TI SBVS050N (TPS3808 family, Aug 2026), used where it corrects SBVS103D.
// [V-n] = model assumption, listed in VERI_SAYFASI_NOTLARI.md.
//
// What the part does [DS Table 1, Figure 1]: RESET (open drain, active low) is asserted while
// SENSE < VIT, MR is low or VDD is below its operating range. When all three are clear it
// stays asserted for the delay tD set on the CT pin, then releases. G01 is the adjustable
// version: VIT = 0.405 V on the SENSE pin; the board sets the trip point of the monitored rail
// with a divider, Vtrip = 0.405 V x (1 + R1/R2) [DS 8.1].
//
// Time is passed in by the caller (seconds). Every input call first runs advance(t), which
// fires the pending propagation delays and the reset delay that ended by t, so the output is
// the same whether the core is polled often or rarely. next_event_s() tells a wrapper when
// to wake.
#pragma once

#include <cstdint>
#include <string>

#include "dt/obs/hub.hpp"

namespace dt::supervisors::tps3808 {

constexpr double kVitG01 = 0.405;   // SENSE threshold of the adjustable version [DS-N Table 4-1]

// CT pin connection [DS pin table, 8.1.2].
enum class Ct : uint8_t { Open, Vdd, Capacitor };
Ct ct_from_string(const std::string& s);          // "open" | "vdd" | "capacitor"
// Datasheet corner used for the reset delay.
enum class Corner : uint8_t { Min, Typ, Max };
Corner corner_from_string(const std::string& s);  // "min" | "typ" | "max"

// Why RESET is (or last was) asserted.
enum class Cause : uint8_t { None, PowerOn, Sense, ManualReset, VddLow };
const char* to_string(Cause c);

// Reset delay tD for a CT connection and corner [DS 6.6, DS-N 7.3.2 Equation 1] [V-4].
double delay_for(Ct ct, double ct_nf, Corner corner);

// One field per manifest parameter (manifest.yaml is the reference).
struct Config {
  // threshold
  double vit_v = kVitG01;          // SENSE falling threshold
  double vit_error_pct = 0.0;      // part-to-part error, DS: within +-1.7 % (+-0.5 % typ) [DS 6.5]
  double hysteresis_pct = 1.5;     // SENSE must rise above VIT x (1 + hys) to clear [DS 6.5] [V-2]
  double r1_ohm = 0.0;             // divider rail -> SENSE; 0 = vmon goes straight to SENSE
  double r2_ohm = 0.0;             // divider SENSE -> GND
  // reset delay
  Ct ct = Ct::Open;
  double ct_nf = 0.0;              // capacitor on CT, nF (ct = Capacitor)
  Corner delay_corner = Corner::Typ;
  double delay_s = 0.0;            // > 0 overrides the CT computation (measured board value)
  // timing [DS 6.6]
  double sense_delay_s = 20e-6;    // tpHL SENSE -> RESET; also the glitch filter [V-3]
  double mr_delay_s = 150e-9;      // MR -> RESET [V-3]
  // supply [DS 6.3, 8.2]
  double vdd_min_v = 1.7;          // below this RESET is asserted whatever SENSE does
  double vpor_v = 0.8;             // below this RESET is undefined (model: asserted) [V-6]
  // initial pin voltages, used while the matching input is not driven
  double vdd_v = 3.3;
  double vmon_v = 3.3;             // monitored rail (before the divider)
};

class Core {
 public:
  explicit Core(const Config& c = Config{});

  // Supply comes up at t: RESET asserted (cause power_on), released tD after all inputs are
  // good [DS Figure 1]. Called once by the wrapper at t = 0; also a power cycle in tests.
  void power_on(double t);

  // ---- inputs (each first runs advance(t)) ---------------------------------------------
  void set_vmon(double v, double t);     // monitored rail, through R1/R2
  void set_sense(double v, double t);    // SENSE pin voltage directly
  void set_vdd(double v, double t);
  void set_mr(bool asserted, double t);  // true = MR pin low
  void advance(double t);

  // ---- outputs --------------------------------------------------------------------------
  bool reset_asserted() const { return asserted_; }   // true = RESET pin low
  bool undefined() const { return undefined_; }       // VDD < VPOR: real output undefined
  Cause cause() const { return cause_; }              // cause of the current/last assertion
  unsigned reset_count() const { return count_; }     // assertions, power-on included
  double next_event_s() const;                        // earliest pending deadline, -1 = none
  double release_at_s() const { return release_s_; }  // pending release time, -1 = none

  // ---- derived values -------------------------------------------------------------------
  double vit() const { return vit_eff_; }                         // effective SENSE threshold
  double vit_rise() const { return vit_eff_ * (1.0 + c_.hysteresis_pct / 100.0); }
  double divider_ratio() const;                                   // SENSE / vmon
  double trip_falling_v() const { return vit() / divider_ratio(); }   // on the rail
  double trip_rising_v() const { return vit_rise() / divider_ratio(); }
  double delay_s() const { return td_; }
  double sense_v() const { return sense_v_; }
  double vdd() const { return vdd_v_; }
  const Config& config() const { return c_; }

  dt::obs::Publisher& publisher() { return pub_; }

 private:
  void on_sense(double t);
  void update(double t, Cause why);
  void assert_reset(double t, Cause why);

  Config c_;
  double vit_eff_, td_;
  double sense_v_, vdd_v_;
  bool mr_in_ = false;
  // filtered conditions
  bool sense_low_ = true, mr_active_ = false, vdd_bad_ = false;
  // pending deadlines (-1 = none)
  double sense_due_ = -1, mr_due_ = -1, release_s_ = -1;
  bool asserted_ = true, undefined_ = false, powered_ = false;
  Cause cause_ = Cause::None;
  unsigned count_ = 0;
  dt::obs::Publisher pub_;
};

}  // namespace dt::supervisors::tps3808
