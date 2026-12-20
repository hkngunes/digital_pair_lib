// SPDX-License-Identifier: Apache-2.0
#include "dt/sensors/tmp100/tmp100_core.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace dt::sensors::tmp100 {

using dt::obs::Level;

namespace {
std::string hex(unsigned v, int digits) {
  static const char* d = "0123456789ABCDEF";
  std::string s = "0x";
  for (int i = digits - 1; i >= 0; --i) s += d[(v >> (4 * i)) & 0xF];
  return s;
}
std::string num(double v) {
  char b[32];
  std::snprintf(b, sizeof b, "%.4f", v);
  return b;
}
int signed12(uint16_t reg) { return static_cast<int16_t>(reg & 0xFFF0) / 16; }
}  // namespace

// ---- helpers ---------------------------------------------------------------------------------
Pin pin_from_string(const std::string& s) {
  if (s == "low" || s == "0" || s == "gnd") return Pin::Low;
  if (s == "high" || s == "1" || s == "vplus") return Pin::High;
  if (s == "float") return Pin::Float;
  throw std::invalid_argument("tmp100: address pin must be low, high or float, got '" + s + "'");
}

int address_for(Pin add1, Pin add0) {
  // [DS 7.3.2.2, Table 2] ADD1 ADD0 -> 1001 xxx
  static const int tab[3][3] = {
      /* ADD1=0     */ {0x48, 0x4A, 0x49},   // ADD0 = 0, 1, Float
      /* ADD1=1     */ {0x4C, 0x4E, 0x4D},
      /* ADD1=Float */ {0x4B, 0x4F, -1},
  };
  return tab[static_cast<int>(add1)][static_cast<int>(add0)];
}

uint16_t encode_c(double c) {
  double raw = std::floor(c / kLsb_c);
  raw = std::clamp(raw, -2048.0, 2047.0);
  return static_cast<uint16_t>(static_cast<int16_t>(static_cast<int>(raw) * 16));
}

double decode_c(uint16_t reg) { return signed12(reg) * kLsb_c; }

// ---- stimulus --------------------------------------------------------------------------------
void TemperatureStimulus::set_static(double c) { mode_ = Mode::Static; static_c_ = c; }
void TemperatureStimulus::set_ramp(double start_c, double rate, double t0_s) {
  mode_ = Mode::Ramp; start_c_ = start_c; rate_ = rate; t0_s_ = t0_s;
}
void TemperatureStimulus::set_profile(std::vector<std::pair<double, double>> pts) {
  std::sort(pts.begin(), pts.end());
  profile_ = std::move(pts);
  mode_ = profile_.empty() ? Mode::Static : Mode::Profile;
}
double TemperatureStimulus::temperature_c(double t) const {
  switch (mode_) {
    case Mode::Static: return static_c_;
    case Mode::Ramp: return start_c_ + rate_ * (t - t0_s_);
    case Mode::Profile: {
      if (t <= profile_.front().first) return profile_.front().second;
      if (t >= profile_.back().first) return profile_.back().second;
      for (size_t i = 1; i < profile_.size(); ++i) {
        const auto& [t1, c1] = profile_[i];
        if (t <= t1) {
          const auto& [t0, c0] = profile_[i - 1];
          return t1 == t0 ? c1 : c0 + (c1 - c0) * (t - t0) / (t1 - t0);
        }
      }
      return profile_.back().second;
    }
  }
  return static_c_;
}

// ---- core ------------------------------------------------------------------------------------
Core::Core(const Config& cfg) : cfg_(cfg), rng_(cfg.noise_seed) {
  const int a = address_for(cfg.add1, cfg.add0);
  if (a < 0) throw std::invalid_argument("tmp100: ADD1 and ADD0 cannot both float (DS Table 2)");
  addr_ = static_cast<uint8_t>(a);
  pub_.set_source("tmp100");
  reset(0.0);
}

void Core::set_noise(double c_rms, uint32_t seed) {
  cfg_.noise_c_rms = c_rms;
  rng_.seed(seed);
}

void Core::reset(double t_s) {
  ptr_ = 0;
  cfg_reg_ = 0;
  temp_ = 0;                       // reads 0 degC until the first conversion [DS 7.3.1]
  tlow_ = encode_c(75.0);          // [DS 7.5.4]
  thigh_ = encode_c(80.0);
  comp_active_ = int_active_ = int_wait_low_ = false;
  comp_count_ = int_count_ = 0;
  sel_ = Sel::None;
  converting_ = false;
  start_conversion(t_s, false);
}

double Core::conversion_time_s() const {
  const unsigned r = (cfg_reg_ & CFG_R_MASK) >> CFG_R_SHIFT;
  return cfg_.max_conversion_time ? kConvMax_s[r] : kConvTyp_s[r];
}

unsigned Core::fault_limit() const {
  static const unsigned n[4] = {1, 2, 4, 6};   // [DS Table 9]
  return n[(cfg_reg_ & CFG_F_MASK) >> CFG_F_SHIFT];
}

void Core::start_conversion(double t_s, bool one_shot) {
  converting_ = true;
  one_shot_ = one_shot;
  conv_res_ = resolution_bits();                 // [T-4] resolution latched at start
  conv_end_s_ = t_s + conversion_time_s();
  if (one_shot) pub_.emit(t_s, "one_shot", {{"end_s", num(conv_end_s_)}}, Level::Debug);
}

void Core::advance(double t_s) {
  while (converting_ && conv_end_s_ <= t_s + 1e-12) finish_conversion();
}

void Core::finish_conversion() {
  const double t = conv_end_s_;
  double c = stim_.temperature_c(t) + cfg_.offset_c;            // sampled at the end [T-2]
  if (cfg_.noise_c_rms > 0) c += cfg_.noise_c_rms * gauss_(rng_);
  if (c < -55.0 || c > 125.0)
    pub_.emit(t, "out_of_range", {{"temp_c", num(c)}}, Level::Warn);
  uint16_t r = encode_c(c);
  const unsigned drop = 12 - conv_res_;                          // [DS Table 10]
  r &= static_cast<uint16_t>(~((1u << (4 + drop)) - 1u));
  temp_ = r;
  ++conversions_;
  pub_.emit(t, "conversion", {{"temp_c", num(decode_c(r))}, {"raw", hex(r, 4)}, {"bits", std::to_string(conv_res_)}},
            Level::Debug);
  evaluate_limits(t);
  if (!(cfg_reg_ & CFG_SD))
    start_conversion(t, false);                                  // continuous mode
  else
    converting_ = false;                                         // shutdown / end of one-shot
}

void Core::set_int_active(bool on, bool cause_high, double t, const char* why) {
  if (int_active_ == on) return;
  int_active_ = on;
  if (on) int_cause_high_ = cause_high;
  pub_.emit(t, "alert", {{"active", on ? "1" : "0"}, {"mode", "interrupt"},
                         {"cause", on ? (cause_high ? "thigh" : "tlow") : why}});
}

void Core::evaluate_limits(double t) {
  // All 12 bits of the temperature and limit registers are compared [DS 7.5.4].
  const int T = signed12(temp_), H = signed12(thigh_), L = signed12(tlow_);
  const unsigned n = fault_limit();
  // Comparator state: drives OS/ALERT regardless of TM [DS 7.5.3.6], ALERT when TM=0.
  if (!comp_active_) {
    comp_count_ = T >= H ? comp_count_ + 1 : 0;
    if (comp_count_ >= n) {
      comp_active_ = true;
      comp_count_ = 0;
      if (!(cfg_reg_ & CFG_TM)) pub_.emit(t, "alert", {{"active", "1"}, {"mode", "comparator"}, {"cause", "thigh"}});
    }
  } else {
    comp_count_ = T < L ? comp_count_ + 1 : 0;                   // same fault count to clear [DS 7.5.4]
    if (comp_count_ >= n) {
      comp_active_ = false;
      comp_count_ = 0;
      if (!(cfg_reg_ & CFG_TM)) pub_.emit(t, "alert", {{"active", "0"}, {"mode", "comparator"}, {"cause", "tlow"}});
    }
  }
  // Interrupt mode: THIGH event, then TLOW event, alternating; latched until cleared [T-8].
  if ((cfg_reg_ & CFG_TM) && !int_active_) {
    const bool fault = int_wait_low_ ? T < L : T >= H;
    int_count_ = fault ? int_count_ + 1 : 0;
    if (int_count_ >= n) {
      int_count_ = 0;
      set_int_active(true, !int_wait_low_, t, "");
      int_wait_low_ = !int_wait_low_;
    }
  }
}

uint8_t Core::config() const {
  const bool pol = cfg_reg_ & CFG_POL;
  const bool os = pol ? comp_active_ : !comp_active_;           // [DS 7.5.3.6]
  return static_cast<uint8_t>((cfg_reg_ & 0x7F) | (os ? CFG_OS : 0));
}

uint16_t Core::reg(Reg r) const {
  switch (r) {
    case Reg::Temperature: return temp_;
    case Reg::Config: return config();
    case Reg::TLow: return tlow_;
    case Reg::THigh: return thigh_;
  }
  return 0;
}

void Core::write_config(uint8_t v, double t) {
  const uint8_t old = cfg_reg_;
  cfg_reg_ = v & 0x7F;                       // OS/ALERT is not stored
  pub_.emit(t, "register_write", {{"reg", "config"}, {"value", hex(v, 2)}}, Level::Debug);
  if ((old ^ cfg_reg_) & CFG_TM) {           // mode change restarts the interrupt logic [T-9]
    int_count_ = 0;
    int_wait_low_ = false;
    set_int_active(false, false, t, "mode_change");
  }
  const bool sd = cfg_reg_ & CFG_SD;
  if (sd && !(old & CFG_SD)) {
    // Shutdown after the running conversion [DS 7.4.1]; entering shutdown clears ALERT [DS 7.5.4].
    set_int_active(false, false, t, "shutdown");
    pub_.emit(t, "shutdown", {{"on", "1"}}, Level::Debug);
  } else if (!sd && (old & CFG_SD)) {
    pub_.emit(t, "shutdown", {{"on", "0"}}, Level::Debug);
    if (!converting_) start_conversion(t, false);
  }
  if (sd && (v & CFG_OS)) {
    if (!converting_)
      start_conversion(t, true);              // one-shot [DS 7.4.2]
    else
      pub_.emit(t, "one_shot_ignored", {{"reason", "conversion running"}}, Level::Debug);   // [T-5]
  }
}

void Core::on_register_read(double t) {
  if (!(cfg_reg_ & CFG_TM) || !int_active_) return;
  if (cfg_.interrupt_clear_any_read || ptr_ == static_cast<uint8_t>(Reg::Temperature))
    set_int_active(false, false, t, "read");
}

void Core::general_call_reset(double t) {
  pub_.emit(t, "general_call_reset", {});
  reset(t);
}

// ---- I2C -------------------------------------------------------------------------------------
bool Core::i2c_start(uint8_t addr7, bool read, double t, double scl_hz, bool high_speed) {
  advance(t);
  // A repeated START ends a half-written limit register like a STOP does.
  if (sel_ == Sel::Device && !reading_ && !ptr_pending_ && (byte_idx_ & 1) &&
      (ptr_ == static_cast<uint8_t>(Reg::TLow) || ptr_ == static_cast<uint8_t>(Reg::THigh)))
    pub_.emit(t, "partial_write", {{"reg", ptr_ == 2 ? "tlow" : "thigh"}}, Level::Warn);
  byte_idx_ = 0;
  cleared_this_read_ = false;
  reading_ = read;
  sel_ = Sel::None;
  if (addr7 == addr_) {
    sel_ = Sel::Device;
    ptr_pending_ = !read;
  } else if (addr7 == kGeneralCallAddress && !read && cfg_.general_call) {
    sel_ = Sel::GeneralCall;
  } else if (addr7 == kAlertResponseAddress && read && (cfg_reg_ & CFG_TM) && int_active_) {
    sel_ = Sel::AlertResponse;                   // TMP100 answers only in TM=1 [DS 7.3.2.5]
  } else {
    return false;
  }
  const double limit = high_speed ? cfg_.max_scl_hs_hz : cfg_.max_scl_hz;
  if (scl_hz > limit * 1.0001)
    pub_.emit(t, "scl_too_fast", {{"scl_hz", num(scl_hz)}, {"limit_hz", num(limit)}}, Level::Warn);
  return true;
}

bool Core::i2c_write(uint8_t b, double t) {
  advance(t);
  if (sel_ == Sel::None || sel_ == Sel::AlertResponse || reading_) return false;
  if (sel_ == Sel::GeneralCall) {
    if (byte_idx_++ == 0) {
      if (b == 0x06) general_call_reset(t);
      else if (b == 0x04) pub_.emit(t, "general_call_latch", {}, Level::Debug);   // pins are fixed [T-10]
      else pub_.emit(t, "general_call_ignored", {{"value", hex(b, 2)}}, Level::Debug);
    }
    return true;
  }
  if (ptr_pending_) {
    if (b & 0xFC) pub_.emit(t, "pointer_invalid", {{"value", hex(b, 2)}}, Level::Warn);   // [T-11]
    ptr_ = b & 0x03;
    ptr_pending_ = false;
    byte_idx_ = 0;
    return true;
  }
  switch (static_cast<Reg>(ptr_)) {
    case Reg::Temperature:
      pub_.emit(t, "write_read_only", {{"value", hex(b, 2)}}, Level::Warn);     // [T-12]
      break;
    case Reg::Config:
      write_config(b, t);
      break;
    case Reg::TLow:
    case Reg::THigh:
      if ((byte_idx_ & 1) == 0) {
        msb_ = b;
      } else {
        const uint16_t v = static_cast<uint16_t>((msb_ << 8) | (b & 0xF0));     // D3..D0 = 0 [DS Table 11-14]
        (ptr_ == static_cast<uint8_t>(Reg::TLow) ? tlow_ : thigh_) = v;
        pub_.emit(t, "register_write",
                  {{"reg", ptr_ == 2 ? "tlow" : "thigh"}, {"value", hex(v, 4)}, {"temp_c", num(decode_c(v))}},
                  Level::Debug);
      }
      break;
  }
  ++byte_idx_;
  return true;
}

uint8_t Core::i2c_read(bool master_ack, double t) {
  advance(t);
  uint8_t d = 0xFF;
  if (sel_ == Sel::AlertResponse) {
    if (byte_idx_ == 0) {
      // LSB = 0 for a THIGH alert with POL=0, inverted by POL [DS 7.3.2.5].
      bool lsb = !int_cause_high_;
      if (cfg_reg_ & CFG_POL) lsb = !lsb;
      d = static_cast<uint8_t>((addr_ << 1) | (lsb ? 1 : 0));
      pub_.emit(t, "smbus_alert_response", {{"byte", hex(d, 2)}});
      set_int_active(false, false, t, "alert_response");   // arbitration not modelled [T-13]
    }
  } else if (sel_ == Sel::Device && reading_) {
    if (!cleared_this_read_) {
      on_register_read(t);
      cleared_this_read_ = true;
    }
    const Reg r = static_cast<Reg>(ptr_);
    if (r == Reg::Config) {
      d = config();                                    // 1-byte register, repeats [T-14]
    } else {
      if ((byte_idx_ & 1) == 0) {
        const uint16_t v = reg(r);
        d = static_cast<uint8_t>(v >> 8);
        latch_lo_ = static_cast<uint8_t>(v & 0xFF);   // low byte latched with the high byte [T-15]
      } else {
        d = latch_lo_;
      }
    }
  }
  ++byte_idx_;
  (void)master_ack;   // the master's NACK ends the read; the next phase is STOP or repeated START
  return d;
}

void Core::i2c_stop(double t) {
  advance(t);
  if (sel_ == Sel::Device && !reading_ && !ptr_pending_ && (byte_idx_ & 1) &&
      (ptr_ == static_cast<uint8_t>(Reg::TLow) || ptr_ == static_cast<uint8_t>(Reg::THigh)))
    pub_.emit(t, "partial_write", {{"reg", ptr_ == 2 ? "tlow" : "thigh"}}, Level::Warn);
  sel_ = Sel::None;
  ptr_pending_ = false;
}

}  // namespace dt::sensors::tmp100
