// SPDX-License-Identifier: Apache-2.0
// TI TMP100 digital temperature sensor, behavioural core (plain C++, no SystemC).
//
// [DS] = TI SBOS231I (TMP100/TMP101 datasheet, Nov 2015), section numbers in brackets.
// [T-n] = model assumption, listed in VERI_SAYFASI_NOTLARI.md.
//
// Time is passed in by the caller (seconds). Conversions are evaluated lazily: every
// call first runs advance(t), which completes all conversions that ended by t. So the
// core gives the same register contents whether it is polled often or rarely.
//
// I2C is offered phase by phase (start / write / read / stop), matching the i2c_link
// interface of the library; the SystemC wrapper only forwards those calls.
#pragma once

#include <cstdint>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "dt/obs/hub.hpp"

namespace dt::sensors::tmp100 {

// Register pointer values P1:P0 [DS 7.5.1.2, Table 5].
enum class Reg : uint8_t { Temperature = 0, Config = 1, TLow = 2, THigh = 3 };

// Configuration register bits [DS 7.5.3, Table 7]: D7..D0 = OS/ALERT R1 R0 F1 F0 POL TM SD.
constexpr uint8_t CFG_SD = 1u << 0, CFG_TM = 1u << 1, CFG_POL = 1u << 2, CFG_F_SHIFT = 3,
                  CFG_F_MASK = 3u << 3, CFG_R_SHIFT = 5, CFG_R_MASK = 3u << 5, CFG_OS = 1u << 7;

// Address pin state [DS 7.3.2.2, Table 2].
enum class Pin : uint8_t { Low, High, Float };
Pin pin_from_string(const std::string& s);   // "low"|"0", "high"|"1", "float"
// 7-bit address for ADD1/ADD0, or -1 for the one invalid combination (both floating).
int address_for(Pin add1, Pin add0);

constexpr uint8_t kAlertResponseAddress = 0x0C;   // 0001 100, read [DS 7.3.2.5]
constexpr uint8_t kGeneralCallAddress = 0x00;     // [DS 7.3.2.6]

// Typical / maximum conversion times for R1:R0 = 0..3 [DS 6.5].
constexpr double kConvTyp_s[4] = {0.040, 0.080, 0.160, 0.320};
constexpr double kConvMax_s[4] = {0.075, 0.150, 0.300, 0.600};

// Register encodings: 12-bit two's complement, left justified in 16 bits [DS 7.5.2].
constexpr double kLsb_c = 0.0625;
uint16_t encode_c(double c);           // saturates to -128 .. +127.9375 degC, rounds down [T-3]
double decode_c(uint16_t reg);         // uses the upper 12 bits

// Temperature the test system applies to the die.
class TemperatureStimulus {
 public:
  enum class Mode { Static, Ramp, Profile };
  void set_static(double c);
  // c(t) = start_c + rate_c_per_s * (t - t0_s)
  void set_ramp(double start_c, double rate_c_per_s, double t0_s = 0.0);
  // Piecewise-linear (time_s, degC) points sorted by time; ends are held.
  void set_profile(std::vector<std::pair<double, double>> points);
  Mode mode() const { return mode_; }
  double temperature_c(double t_s) const;

 private:
  Mode mode_ = Mode::Static;
  double static_c_ = 25.0;
  double start_c_ = 0.0, rate_ = 0.0, t0_s_ = 0.0;
  std::vector<std::pair<double, double>> profile_;
};

struct Config {
  Pin add0 = Pin::Low;
  Pin add1 = Pin::Low;
  bool max_conversion_time = false;   // false: typical times, true: datasheet maximums [DS 6.5]
  bool interrupt_clear_any_read = true;  // [T-7]: true = DS 7.5.4, false = DS 7.4.3.2
  bool general_call = true;           // answer the general call address [DS 7.3.2.6]
  double offset_c = 0.0;              // accuracy error added to the die temperature [DS 6.5: ±2 degC max]
  double noise_c_rms = 0.0;           // Gaussian noise per conversion
  uint32_t noise_seed = 1;
  double max_scl_hz = 400e3;          // fast mode limit [DS 6.6]
  double max_scl_hs_hz = 2e6;         // high-speed mode limit [DS 6.6]
};

class Core {
 public:
  explicit Core(const Config& cfg = Config{});

  // Power-on reset at t_s [DS 7.3.2.8]: registers to defaults, first conversion starts.
  void reset(double t_s);

  // Completes every conversion that ended at or before t_s.
  void advance(double t_s);
  // Time the running conversion ends, or a negative value when idle (shutdown).
  double next_event_s() const { return converting_ ? conv_end_s_ : -1.0; }

  // ---- I2C, one call per bus phase (i2c_link I2C1..I2C4) -------------------------------
  // Start/repeated start with the address byte. Returns the ACK bit.
  bool i2c_start(uint8_t addr7, bool read, double t_s, double scl_hz = 100e3, bool high_speed = false);
  bool i2c_write(uint8_t byte, double t_s);                    // returns ACK
  uint8_t i2c_read(bool master_ack, double t_s);               // 0xFF when not selected
  void i2c_stop(double t_s);

  // ---- test-system hooks -------------------------------------------------------------------
  TemperatureStimulus& stimulus() { return stim_; }
  void set_temperature(double c, double t_s) { advance(t_s); stim_.set_static(c); }
  void set_offset(double c, double t_s) { advance(t_s); cfg_.offset_c = c; }
  void set_noise(double c_rms, uint32_t seed);

  // ---- inspection --------------------------------------------------------------------------
  uint8_t address() const { return addr_; }
  uint8_t pointer() const { return ptr_; }
  uint16_t reg(Reg r) const;            // register as the bus would read it (Config in the low byte)
  uint8_t config() const;               // includes the OS/ALERT read value
  double temperature_c() const { return decode_c(temp_); }
  unsigned resolution_bits() const { return 9 + ((cfg_reg_ & CFG_R_MASK) >> CFG_R_SHIFT); }
  double conversion_time_s() const;     // for the current resolution
  bool converting() const { return converting_; }
  bool shutdown() const { return cfg_reg_ & CFG_SD; }
  // State of the ALERT function (TMP100 has no pin: read it through OS/ALERT or the SMBus
  // alert response). TM=0: comparator state, TM=1: latched interrupt [DS 7.4.3].
  bool alert_active() const { return (cfg_reg_ & CFG_TM) ? int_active_ : comp_active_; }
  bool comparator_active() const { return comp_active_; }
  uint64_t conversions() const { return conversions_; }

  dt::obs::Publisher& publisher() { return pub_; }

 private:
  void start_conversion(double t_s, bool one_shot);
  void finish_conversion();
  void evaluate_limits(double t_s);
  void write_config(uint8_t v, double t_s);
  void on_register_read(double t_s);
  void set_int_active(bool on, bool cause_high, double t_s, const char* why);
  void general_call_reset(double t_s);
  unsigned fault_limit() const;

  Config cfg_;
  TemperatureStimulus stim_;
  std::mt19937 rng_;
  std::normal_distribution<double> gauss_{0.0, 1.0};
  dt::obs::Publisher pub_;
  uint8_t addr_ = 0x48;

  // registers
  uint8_t ptr_ = 0;
  uint8_t cfg_reg_ = 0;            // without OS/ALERT (read value is computed)
  uint16_t temp_ = 0, tlow_ = 0, thigh_ = 0;

  // conversion
  bool converting_ = false, one_shot_ = false;
  double conv_end_s_ = 0;
  unsigned conv_res_ = 9;
  uint64_t conversions_ = 0;

  // ALERT function
  bool comp_active_ = false;       // comparator state (OS/ALERT bit, TM=0 alert)
  unsigned comp_count_ = 0;
  bool int_active_ = false;        // TM=1 latched alert
  bool int_cause_high_ = false;
  bool int_wait_low_ = false;      // next interrupt event is "below TLOW" [T-8]
  unsigned int_count_ = 0;

  // I2C transfer state
  enum class Sel { None, Device, GeneralCall, AlertResponse } sel_ = Sel::None;
  bool reading_ = false;
  bool ptr_pending_ = false;       // next written byte is the pointer
  unsigned byte_idx_ = 0;          // data byte index within this transfer
  uint8_t msb_ = 0;                // first byte of a 2-byte limit write
  uint8_t latch_lo_ = 0;           // low byte of a 2-byte read
  bool cleared_this_read_ = false;
};

}  // namespace dt::sensors::tmp100
