// SPDX-License-Identifier: Apache-2.0
#include "dt/supervisors/tps3808/tps3808_core.hpp"

#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace dt::supervisors::tps3808 {

namespace {
std::string fmt(double v) {
  char b[32];
  std::snprintf(b, sizeof b, "%.6g", v);
  return b;
}
}  // namespace

Ct ct_from_string(const std::string& s) {
  if (s == "open") return Ct::Open;
  if (s == "vdd") return Ct::Vdd;
  if (s == "capacitor" || s == "cap") return Ct::Capacitor;
  throw std::invalid_argument("tps3808: ct must be open, vdd or capacitor (got '" + s + "')");
}

Corner corner_from_string(const std::string& s) {
  if (s == "min") return Corner::Min;
  if (s == "typ") return Corner::Typ;
  if (s == "max") return Corner::Max;
  throw std::invalid_argument("tps3808: delay_corner must be min, typ or max (got '" + s + "')");
}

const char* to_string(Cause c) {
  switch (c) {
    case Cause::None: return "none";
    case Cause::PowerOn: return "power_on";
    case Cause::Sense: return "sense";
    case Cause::ManualReset: return "manual_reset";
    case Cause::VddLow: return "vdd_low";
  }
  return "?";
}

double delay_for(Ct ct, double ct_nf, Corner corner) {
  const int i = static_cast<int>(corner);
  switch (ct) {
    case Ct::Open: {   // [DS 6.6] CT open: 12 / 20 / 29 ms
      static const double v[3] = {12e-3, 20e-3, 29e-3};
      return v[i];
    }
    case Ct::Vdd: {    // [DS 6.6] CT = VDD (40..200 kOhm pull-up): 180 / 300 / 440 ms
      static const double v[3] = {180e-3, 300e-3, 440e-3};
      return v[i];
    }
    case Ct::Capacitor: {
      // [DS-N 7.3.2 Equation 1]: CT(nF) = (tD(s) - 0.5e-3 s) x 175  ->  tD = CT/175 + 0.5 ms.
      // Corners scaled like the 180 nF row of [DS-N 6.6]: 0.62 / 1.03 / 1.44 s [V-4].
      const double typ = ct_nf / 175.0 + 0.5e-3;
      static const double k[3] = {0.62 / 1.03, 1.0, 1.44 / 1.03};
      return typ * k[i];
    }
  }
  return 0.0;
}

Core::Core(const Config& c) : c_(c) {
  if (c_.r1_ohm < 0 || c_.r2_ohm < 0) throw std::invalid_argument("tps3808: r1_ohm/r2_ohm must be >= 0");
  if (c_.r1_ohm > 0 && c_.r2_ohm <= 0) throw std::invalid_argument("tps3808: r1_ohm set but r2_ohm is 0");
  if (c_.hysteresis_pct < 0) throw std::invalid_argument("tps3808: hysteresis_pct must be >= 0");
  if (c_.vit_v <= 0) throw std::invalid_argument("tps3808: vit_v must be > 0");
  if (c_.ct == Ct::Capacitor && c_.delay_s <= 0 && c_.ct_nf < 0.1)
    throw std::invalid_argument("tps3808: ct = capacitor needs ct_nf >= 0.1 (100 pF, DS pin table)");
  if (c_.sense_delay_s < 0 || c_.mr_delay_s < 0) throw std::invalid_argument("tps3808: delays must be >= 0");
  if (c_.vpor_v > c_.vdd_min_v) throw std::invalid_argument("tps3808: vpor_v must be <= vdd_min_v");
  vit_eff_ = c_.vit_v * (1.0 + c_.vit_error_pct / 100.0);
  td_ = c_.delay_s > 0 ? c_.delay_s : delay_for(c_.ct, c_.ct_nf, c_.delay_corner);
  vdd_v_ = c_.vdd_v;
  sense_v_ = c_.vmon_v * divider_ratio();
}

double Core::divider_ratio() const {
  return c_.r1_ohm > 0 ? c_.r2_ohm / (c_.r1_ohm + c_.r2_ohm) : 1.0;
}

double Core::next_event_s() const {
  double n = -1;
  for (double d : {sense_due_, mr_due_, release_s_})
    if (d >= 0 && (n < 0 || d < n)) n = d;
  return n;
}

void Core::power_on(double t) {
  powered_ = true;
  sense_due_ = mr_due_ = release_s_ = -1;
  vdd_bad_ = vdd_v_ < c_.vdd_min_v;
  undefined_ = vdd_v_ < c_.vpor_v;
  sense_low_ = sense_v_ <= vit_rise();   // coming up from 0 V: must rise above VIT + VHYS [V-1]
  mr_active_ = mr_in_;
  asserted_ = false;
  if (pub_.enabled(dt::obs::Level::Debug))
    pub_.emit(t, "trip_point", {{"falling_v", fmt(trip_falling_v())}, {"rising_v", fmt(trip_rising_v())},
                                {"delay_s", fmt(td_)}}, dt::obs::Level::Debug);
  assert_reset(t, Cause::PowerOn);
  update(t, Cause::PowerOn);
}

void Core::assert_reset(double t, Cause why) {
  asserted_ = true;
  cause_ = why;
  ++count_;
  if (pub_.enabled(dt::obs::Level::Info))
    pub_.emit(t, "reset", {{"state", "asserted"}, {"cause", to_string(why)}, {"count", std::to_string(count_)}});
}

// Re-evaluates the output after a filtered condition changed at time t.
void Core::update(double t, Cause why) {
  const bool bad = sense_low_ || mr_active_ || vdd_bad_;
  if (bad) {
    if (release_s_ >= 0 && pub_.enabled(dt::obs::Level::Debug))
      pub_.emit(t, "delay_restart", {{"cause", to_string(why)}}, dt::obs::Level::Debug);
    release_s_ = -1;   // CT capacitor discharged; the delay starts again when all is clear
    if (!asserted_) assert_reset(t, why);
  } else if (asserted_ && release_s_ < 0) {
    release_s_ = t + td_;
    if (pub_.enabled(dt::obs::Level::Debug))
      pub_.emit(t, "delay_start", {{"release_at_s", fmt(release_s_)}}, dt::obs::Level::Debug);
  }
}

void Core::advance(double t) {
  if (!powered_) return;
  for (;;) {
    // Earliest deadline <= t; on a tie the assertions go before the release [V-5].
    double* pick = nullptr;
    for (double* d : {&sense_due_, &mr_due_, &release_s_})
      if (*d >= 0 && *d <= t && (!pick || *d < *pick)) pick = d;
    if (!pick) return;
    const double at = *pick;
    *pick = -1;
    if (pick == &sense_due_) {
      sense_low_ = true;
      update(at, Cause::Sense);
    } else if (pick == &mr_due_) {
      mr_active_ = true;
      update(at, Cause::ManualReset);
    } else {
      asserted_ = false;
      if (pub_.enabled(dt::obs::Level::Info))
        pub_.emit(at, "reset", {{"state", "released"}, {"cause", to_string(cause_)}});
    }
  }
}

void Core::on_sense(double t) {
  if (!powered_ || vdd_bad_) return;   // comparator state is re-read when VDD returns [V-7]
  if (!sense_low_) {
    if (sense_v_ < vit_eff_) {
      if (sense_due_ < 0) sense_due_ = t + c_.sense_delay_s;
    } else if (sense_due_ >= 0) {
      // Back above VIT before tpHL ran out: too short to reset [DS 6.6 tw] [V-3].
      if (pub_.enabled(dt::obs::Level::Debug))
        pub_.emit(t, "glitch_rejected", {{"input", "sense"},
                                         {"width_s", fmt(t - (sense_due_ - c_.sense_delay_s))}},
                  dt::obs::Level::Debug);
      sense_due_ = -1;
    }
  } else if (sense_v_ > vit_rise()) {
    sense_low_ = false;
    update(t, Cause::Sense);
  }
}

void Core::set_vmon(double v, double t) { set_sense(v * divider_ratio(), t); }

void Core::set_sense(double v, double t) {
  advance(t);
  sense_v_ = v;
  on_sense(t);
  advance(t);   // a zero sense_delay_s fires at once
}

void Core::set_mr(bool a, double t) {
  advance(t);
  if (a == mr_in_) return;
  mr_in_ = a;
  if (!powered_ || vdd_bad_) return;
  if (a) {
    if (!mr_active_ && mr_due_ < 0) mr_due_ = t + c_.mr_delay_s;
  } else {
    if (mr_due_ >= 0) {
      if (pub_.enabled(dt::obs::Level::Debug))
        pub_.emit(t, "glitch_rejected", {{"input", "mr"}, {"width_s", fmt(t - (mr_due_ - c_.mr_delay_s))}},
                  dt::obs::Level::Debug);
      mr_due_ = -1;
    }
    if (mr_active_) {
      mr_active_ = false;
      update(t, Cause::ManualReset);
    }
  }
  advance(t);
}

void Core::set_vdd(double v, double t) {
  advance(t);
  vdd_v_ = v;
  if (!powered_) return;
  const bool und = v < c_.vpor_v;
  if (und != undefined_) {
    undefined_ = und;
    if (und && pub_.enabled(dt::obs::Level::Warn))
      pub_.emit(t, "output_undefined", {{"vdd_v", fmt(v)}}, dt::obs::Level::Warn);
  }
  const bool bad = v < c_.vdd_min_v;
  if (bad && !vdd_bad_) {
    vdd_bad_ = true;
    sense_due_ = mr_due_ = -1;
    if (pub_.enabled(dt::obs::Level::Warn))
      pub_.emit(t, "vdd_low", {{"vdd_v", fmt(v)}, {"vdd_min_v", fmt(c_.vdd_min_v)}}, dt::obs::Level::Warn);
    update(t, Cause::VddLow);
  } else if (!bad && vdd_bad_) {
    vdd_bad_ = false;
    // Supply back in range: the part starts like a power-up [V-7].
    sense_low_ = sense_v_ <= vit_rise();
    mr_active_ = mr_in_;
    update(t, Cause::VddLow);
  }
  advance(t);
}

}  // namespace dt::supervisors::tps3808
