// SPDX-License-Identifier: Apache-2.0
// Generic voltage comparator (one channel), behavioural core (plain C++, no SystemC).
// Default values are the TI TLV3011(-EP): open-drain output, integrated 1.242 V reference.
//
// [DS] = TI SGLS349A (TLV3011-EP / TLV3012-EP, May 2023). [C-n] = model assumption, see
// VERI_SAYFASI_NOTLARI.md.
//
// What the part does: OUT is high (released) while IN+ > IN-, low otherwise. The REF pin
// gives a fixed reference that the board wires to one of the inputs. The model is digital at
// the output: it only reports the logic state and when it changes; the inputs are voltages.
//
// Board wiring is described with three simple knobs:
//   ref_to   which input the REF pin is wired to (none | in_p | in_n)
//   in_p_scale / in_n_scale  divider ratio in front of an input (R2 / (R1 + R2)), 1 = none
//
// Time is passed in by the caller (seconds). advance(t) applies an output change whose
// propagation delay ended by t; next_event_s() tells a wrapper when to wake.
#pragma once

#include <cstdint>
#include <string>

#include "dt/obs/hub.hpp"

namespace dt::analog::comparator {

constexpr double kVrefTlv3011 = 1.242;   // [DS 6.7]

enum class Output : uint8_t { OpenDrain, PushPull };
Output output_from_string(const std::string& s);   // "open_drain" | "push_pull"
enum class RefTo : uint8_t { None, InP, InN };
RefTo ref_to_from_string(const std::string& s);    // "none" | "in_p" | "in_n"

// One field per manifest parameter (manifest.yaml is the reference).
struct Config {
  Output output = Output::OpenDrain;
  double vref_v = kVrefTlv3011;    // internal reference, 0 = part has none
  double vref_error_pct = 0.0;     // corner test: DS gives 1.208..1.276 V (about +-2.7 %)
  RefTo ref_to = RefTo::None;      // board: REF pin wired to IN+ or IN-
  double in_p_scale = 1.0;         // divider ratio in front of IN+
  double in_n_scale = 1.0;         // divider ratio in front of IN-
  double offset_v = 0.0;           // input offset (adds to IN-), DS 0.5 mV typ, 15 mV max
  double hysteresis_v = 0.0;       // TLV3011 has none [DS]; board hysteresis can be given here
  double tpd_lh_s = 12e-6;         // output low -> high, 10 mV overdrive [DS 6.7]
  double tpd_hl_s = 13.5e-6;       // output high -> low, 10 mV overdrive [DS 6.7]
  double vdd_min_v = 1.8;          // below: output off (open drain: released; push-pull: low) [C-3]
  // values used while the matching input is not driven
  double vdd_v = 3.3;
  double in_p_v = 0.0;
  double in_n_v = 0.0;
};

class Core {
 public:
  explicit Core(const Config& c = Config{});

  void power_on(double t);               // evaluates the inputs at t (no delay at start) [C-2]

  // ---- inputs (each first runs advance(t)) ------------------------------------------------
  void set_in_p(double v, double t);     // voltage at the board node in front of IN+
  void set_in_n(double v, double t);
  void set_vdd(double v, double t);
  void advance(double t);

  // ---- outputs ------------------------------------------------------------------------------
  bool out_high() const { return out_; }        // OUT: true = high (push-pull) / released (open drain)
  bool powered() const { return powered_; }
  unsigned toggles() const { return toggles_; }
  double next_event_s() const { return due_s_; }   // pending output change, -1 = none

  // ---- derived values -----------------------------------------------------------------------
  double vref() const { return vref_eff_; }
  double v_plus() const;     // effective IN+ (scale, REF)
  double v_minus() const;    // effective IN- (scale, REF, offset)
  const Config& config() const { return c_; }
  dt::obs::Publisher& publisher() { return pub_; }

 private:
  bool off_level() const { return c_.output == Output::OpenDrain; }   // unpowered: released / low [C-3]
  bool wanted() const;       // output the inputs ask for now (with hysteresis)
  void evaluate(double t, bool immediate);

  Config c_;
  double vref_eff_;
  double in_p_, in_n_, vdd_;
  bool powered_ = false, out_ = false, target_ = false;
  double due_s_ = -1;
  unsigned toggles_ = 0;
  dt::obs::Publisher pub_;
};

}  // namespace dt::analog::comparator
