// SPDX-License-Identifier: Apache-2.0
// AS5048A (ams/ams-OSRAM, now Infineon) 14-bit magnetic rotary position sensor
// - functional model core.
//
// The core has no SystemC dependency: it is driven with explicit simulation
// times (seconds) so that it can be unit-tested on its own and wrapped by the
// SystemC/TLM component in as5048a_sc.hpp.
//
// Every behaviour is tagged in comments:
//   [DS]  stated in the AS5048A/AS5048B datasheet (austriamicrosystems rev 1.3,
//         docs/AS5048A_datasheet_rev1.3.pdf; cross-checked with ams v1-11)
//   [A-n] model assumption, listed in VERI_SAYFASI_NOTLARI.md
#pragma once

#include <cstdint>
#include <random>
#include <string>

#include "dt/obs/event.hpp"
#include "dt/sensors/as5048a/angle_stimulus.hpp"

namespace dt::sensors::as5048a {

// ---- Register addresses [DS] ------------------------------------------------
namespace reg {
constexpr uint16_t kNop = 0x0000;  // NOP frame on MOSI is 0x0000 (dummy write) [DS]
constexpr uint16_t kClearErrorFlag = 0x0001;
constexpr uint16_t kProgrammingControl = 0x0003;
constexpr uint16_t kOtpZeroHi = 0x0016;  // Zero Position <13:6> in bits 7:0
constexpr uint16_t kOtpZeroLo = 0x0017;  // Zero Position <5:0>  in bits 5:0
constexpr uint16_t kDiagAgc = 0x3FFD;
constexpr uint16_t kMagnitude = 0x3FFE;
constexpr uint16_t kAngle = 0x3FFF;
}  // namespace reg

// ---- Bit definitions [DS] ---------------------------------------------------
namespace bits {
// 16-bit frame: bit15 PAR (even), bit14 RWn (command) / EF (read package) /
// R (write package, must be 0), bits 13:0 address or data.
constexpr uint16_t kPar = 1u << 15;
constexpr uint16_t kRwn = 1u << 14;  // command: 1 = read, 0 = write
constexpr uint16_t kEf = 1u << 14;   // read package: error flag
constexpr uint16_t kData = 0x3FFF;
// Clear Error Flag register content
constexpr uint16_t kErrFraming = 1u << 0;
constexpr uint16_t kErrCommandInvalid = 1u << 1;
constexpr uint16_t kErrParity = 1u << 2;
// Programming Control register
constexpr uint16_t kProgEnable = 1u << 0;
constexpr uint16_t kProgBurn = 1u << 3;
constexpr uint16_t kProgVerify = 1u << 6;
// Diagnostics + AGC register
constexpr uint16_t kAgcMask = 0x00FF;
constexpr uint16_t kOcf = 1u << 8;       // offset compensation finished
constexpr uint16_t kCof = 1u << 9;       // CORDIC overflow
constexpr uint16_t kCompLow = 1u << 10;  // high (strong) magnetic field
constexpr uint16_t kCompHigh = 1u << 11; // weak magnetic field
}  // namespace bits

constexpr unsigned kFrameBits = 16;          // [DS] 16-bit SPI frame
constexpr unsigned kAngleCounts = 16384;     // [DS] 14 bit
constexpr unsigned kPwmFrameClocks = 4119;   // [DS] 12 + 4 + 4095 + 8
constexpr unsigned kPwmInitClocks = 12;      // [DS] Init; Figure 14 "zero degree 16 clocks" = Init + Error_n
constexpr unsigned kPwmErrorClocks = 4;      // [DS]
constexpr unsigned kPwmDataClocks = 4095;    // [DS]
constexpr unsigned kPwmExitClocks = 8;       // [DS]

// ---- Frame helpers ------------------------------------------------------------
// [DS] PAR is an EVEN parity bit. The datasheet figure shows 0xFFFF as the
// "read angle" command (0x7FFF + PAR=1), which is what even parity over the
// whole 16-bit word gives, so: total number of ones in the 16-bit word is even.
bool has_even_parity(uint16_t word);
uint16_t with_even_parity(uint16_t word);           // sets/clears bit 15
uint16_t make_command(uint16_t address, bool read);  // PAR | RWn | ADDR
uint16_t make_write_data(uint16_t data);            // PAR | R=0 | DATA
uint16_t make_read_package(uint16_t data, bool ef);  // PAR | EF | DATA

enum class FieldState { Normal, Weak, Strong };
enum class Direction { Cw, Ccw };

struct Config {
  double startup_s = 0.010;          // [DS] tstartup 10 ms. 0 disables. [A-6]
  Direction direction = Direction::Cw;  // [A-8] model convention
  bool otp_burned = false;           // OTP already programmed at power-up
  uint16_t otp_zero_position = 0;    // 14-bit value burned in OTP (if otp_burned)
  double noise_lsb_rms = 0.0;        // Gaussian angle noise, in LSB (model feature)
  uint32_t noise_seed = 1;
  uint8_t agc = 128;                 // [DS] reset default column: bit 7 = 1, bit 0 = 0 [A-9]
  uint16_t magnitude = 4000;         // [A-9] model default, not from datasheet
  double pwm_freq_hz = 1000.0;       // [DS] 1 kHz nominal (0.907..1.102 kHz)
};

struct PwmTiming {
  double period_s = 0.0;
  double clock_s = 0.0;
  unsigned high_clocks = 0;  // clocks PWM is high from the start of the period
  double high_s() const { return high_clocks * clock_s; }
};

class Core {
 public:
  explicit Core(Config cfg = {});

  // ---- Test system / stimulus -----------------------------------------------
  AngleStimulus& stimulus() { return stimulus_; }
  void set_field_state(FieldState s, double t_s = 0.0);
  void set_agc(uint8_t agc, double t_s = 0.0);
  void set_magnitude(uint16_t magnitude, double t_s = 0.0);
  // CORDIC overflow: angle and magnitude freeze at the last valid value [DS].
  void set_cordic_overflow(bool on, double t_s = 0.0);
  void set_noise(double lsb_rms, uint32_t seed);

  // ---- SPI frame interface ----------------------------------------------------
  // Call at chip-select falling edge. Returns the 16-bit word the device shifts
  // out on MISO during this frame (= response to the previous frame) [DS].
  uint16_t begin_frame(double t_s);
  // Call at chip-select rising edge with the MOSI bits that were clocked in,
  // right-aligned (first bit = MSB), and the number of SCLK cycles.
  void end_frame(uint32_t mosi_bits, unsigned bit_count, double t_s);
  // begin_frame + end_frame. Returns the MISO bits, right-aligned.
  uint32_t transfer(uint32_t mosi_bits, unsigned bit_count, double t_s);

  // ---- Observation (no protocol side effects) ---------------------------------
  uint16_t error_register() const { return error_reg_; }
  bool error_flag() const { return error_reg_ != 0; }
  uint16_t zero_position() const;  // 14-bit value from 0x0016/0x0017
  bool otp_burned() const { return otp_burned_; }
  uint16_t otp_value() const { return otp_value_; }
  uint16_t programming_control() const { return prog_ctrl_; }
  // Register content as the device would return it now (samples the angle).
  uint16_t read_register(uint16_t address, double t_s);
  bool system_error(double t_s) const;  // [A-7]
  PwmTiming pwm_timing(double t_s);

  // ---- Observability ------------------------------------------------------------
  void set_event_sink(dt::obs::EventSink sink, std::string source_id);

 private:
  bool ocf(double t_s) const { return t_s >= cfg_.startup_s; }
  void sample(double t_s);  // updates angle_/magnitude_ unless COF frozen
  uint16_t diag_register(double t_s) const;
  bool is_readable(uint16_t a) const;
  bool is_writable(uint16_t a) const;
  void write_register(uint16_t a, uint16_t data, double t_s);
  void flag_error(uint16_t err_bit, const char* kind, uint32_t mosi, unsigned bits, double t_s);
  void publish(double t_s, const std::string& type,
               std::map<std::string, std::string> data) const;

  Config cfg_;
  AngleStimulus stimulus_;
  std::mt19937 rng_;
  std::normal_distribution<double> gauss_{0.0, 1.0};

  // Device state
  uint16_t response_latch_ = 0x0000;  // [DS] Figure 4: first transmission returns 0x00
  bool write_pending_ = false;
  uint16_t write_address_ = 0;
  uint16_t error_reg_ = 0;
  uint16_t prog_ctrl_ = 0;
  uint16_t zero_hi_ = 0, zero_lo_ = 0;
  bool otp_burned_ = false;
  uint16_t otp_value_ = 0;
  FieldState field_ = FieldState::Normal;
  bool cof_ = false;
  uint8_t agc_;
  uint16_t magnitude_set_;
  uint16_t raw_angle_ = 0;     // last valid raw 14-bit angle (before zero correction)
  uint16_t magnitude_ = 0;     // last valid magnitude

  dt::obs::EventSink sink_;
  std::string source_id_ = "as5048a";
};

}  // namespace dt::sensors::as5048a
