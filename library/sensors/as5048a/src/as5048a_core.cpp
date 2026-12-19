// SPDX-License-Identifier: Apache-2.0
#include "dt/sensors/as5048a/as5048a_core.hpp"

#include <cmath>
#include <cstdio>

namespace dt::sensors::as5048a {

namespace {
std::string hex16(uint32_t v) {
  char buf[16];
  std::snprintf(buf, sizeof buf, "0x%04X", static_cast<unsigned>(v));
  return buf;
}
}  // namespace

// ---------------------------------------------------------------- helpers ----
bool has_even_parity(uint16_t word) { return (__builtin_popcount(word) & 1) == 0; }

uint16_t with_even_parity(uint16_t word) {
  word &= static_cast<uint16_t>(~bits::kPar);
  if (__builtin_popcount(word) & 1) word |= bits::kPar;
  return word;
}

uint16_t make_command(uint16_t address, bool read) {
  return with_even_parity(static_cast<uint16_t>((read ? bits::kRwn : 0) | (address & bits::kData)));
}

uint16_t make_write_data(uint16_t data) { return with_even_parity(data & bits::kData); }

uint16_t make_read_package(uint16_t data, bool ef) {
  return with_even_parity(static_cast<uint16_t>((ef ? bits::kEf : 0) | (data & bits::kData)));
}

// ------------------------------------------------------------------- core ----
Core::Core(Config cfg)
    : cfg_(cfg), rng_(cfg.noise_seed), agc_(cfg.agc), magnitude_set_(cfg.magnitude & bits::kData) {
  otp_burned_ = cfg.otp_burned;
  otp_value_ = cfg.otp_burned ? (cfg.otp_zero_position & bits::kData) : 0;
  // [A-4] At power-up the zero-position registers hold the OTP content.
  zero_hi_ = static_cast<uint16_t>((otp_value_ >> 6) & 0xFF);
  zero_lo_ = static_cast<uint16_t>(otp_value_ & 0x3F);
}

void Core::set_event_sink(dt::obs::EventSink sink, std::string source_id) {
  sink_ = std::move(sink);
  source_id_ = std::move(source_id);
}

void Core::publish(double t_s, const std::string& type,
                   std::map<std::string, std::string> data) const {
  if (!sink_) return;
  sink_(dt::obs::Event{t_s, source_id_, type, std::move(data)});
}

void Core::set_field_state(FieldState s, double t_s) {
  field_ = s;
  publish(t_s, "fault", {{"kind", "field"},
                         {"state", s == FieldState::Normal ? "normal"
                                   : s == FieldState::Weak ? "weak" : "strong"}});
}

void Core::set_agc(uint8_t agc, double t_s) {
  agc_ = agc;
  publish(t_s, "fault", {{"kind", "agc"}, {"value", std::to_string(agc)}});
}

void Core::set_magnitude(uint16_t magnitude, double t_s) {
  magnitude_set_ = magnitude & bits::kData;
  publish(t_s, "fault", {{"kind", "magnitude"}, {"value", std::to_string(magnitude_set_)}});
}

void Core::set_cordic_overflow(bool on, double t_s) {
  if (on && !cof_) sample(t_s);  // freeze the value valid right now
  cof_ = on;
  publish(t_s, "fault", {{"kind", "cordic_overflow"}, {"on", on ? "1" : "0"}});
}

void Core::set_noise(double lsb_rms, uint32_t seed) {
  cfg_.noise_lsb_rms = lsb_rms;
  rng_.seed(seed);
  gauss_.reset();
}

uint16_t Core::zero_position() const {
  return static_cast<uint16_t>(((zero_hi_ & 0xFF) << 6) | (zero_lo_ & 0x3F));
}

void Core::sample(double t_s) {
  if (cof_) return;  // [DS] absolute output maintains the last valid value
  double deg = stimulus_.angle_deg(t_s);
  if (cfg_.direction == Direction::Ccw) deg = -deg;  // [A-8]
  double counts = deg / 360.0 * kAngleCounts;
  if (cfg_.noise_lsb_rms > 0.0) counts += cfg_.noise_lsb_rms * gauss_(rng_);
  long long c = std::llround(counts);
  c %= static_cast<long long>(kAngleCounts);
  if (c < 0) c += kAngleCounts;
  raw_angle_ = static_cast<uint16_t>(c);
  magnitude_ = magnitude_set_;
}

uint16_t Core::diag_register(double t_s) const {
  uint16_t v = agc_;
  if (ocf(t_s)) v |= bits::kOcf;
  if (cof_) v |= bits::kCof;
  if (field_ == FieldState::Strong) v |= bits::kCompLow;   // [DS] COMP low: high field
  if (field_ == FieldState::Weak) v |= bits::kCompHigh;    // [DS] COMP high: weak field
  return v;
}

bool Core::system_error(double t_s) const {
  // [A-7] The datasheet does not define "system_error" for the PWM Error_n
  // field. The model treats CORDIC overflow, a field outside the range
  // (COMP high/low) and "offset compensation not finished" as system errors.
  return cof_ || field_ != FieldState::Normal || !ocf(t_s);
}

bool Core::is_readable(uint16_t a) const {
  switch (a) {
    case reg::kNop: case reg::kClearErrorFlag: case reg::kProgrammingControl:
    case reg::kOtpZeroHi: case reg::kOtpZeroLo: case reg::kDiagAgc:
    case reg::kMagnitude: case reg::kAngle:
      return true;
    default:
      return false;  // [A-3]
  }
}

bool Core::is_writable(uint16_t a) const {
  // [DS] only these three registers are R/W; [A-3] writes elsewhere are invalid.
  return a == reg::kProgrammingControl || a == reg::kOtpZeroHi || a == reg::kOtpZeroLo;
}

uint16_t Core::read_register(uint16_t a, double t_s) {
  switch (a) {
    case reg::kNop: return 0;  // [DS] NOP response is 0x0000 if no error happens
    case reg::kClearErrorFlag: return error_reg_;
    case reg::kProgrammingControl: return prog_ctrl_;
    case reg::kOtpZeroHi: return zero_hi_;
    case reg::kOtpZeroLo: return zero_lo_;
    case reg::kDiagAgc: return diag_register(t_s);
    case reg::kMagnitude:
      if (!ocf(t_s)) return 0;  // [A-6]
      sample(t_s);
      return magnitude_;
    case reg::kAngle:
      if (!ocf(t_s)) return 0;  // [A-6]
      sample(t_s);
      // [A-2] Angle "including zero position correction" = raw - zero (mod 2^14)
      return static_cast<uint16_t>((raw_angle_ - zero_position()) & bits::kData);
    default:
      return 0;
  }
}

void Core::write_register(uint16_t a, uint16_t data, double t_s) {
  const uint16_t old = read_register(a, t_s);
  switch (a) {
    case reg::kOtpZeroHi: zero_hi_ = data & 0xFF; break;  // Zero Position <13:6>
    case reg::kOtpZeroLo: zero_lo_ = data & 0x3F; break;  // Zero Position <5:0>
    case reg::kProgrammingControl: {
      const bool enabled = ((prog_ctrl_ | data) & bits::kProgEnable) != 0;
      if (data & bits::kProgBurn) {
        if (!enabled) {
          publish(t_s, "otp_burn_ignored", {{"reason", "programming_enable_not_set"}});
        } else if (otp_burned_) {
          // [DS] OTP programming can be performed only once.
          publish(t_s, "otp_burn_ignored", {{"reason", "already_burned"}});
        } else {
          otp_burned_ = true;
          otp_value_ = zero_position();
          publish(t_s, "otp_burn", {{"zero_position", std::to_string(otp_value_)}});
        }
      }
      if (data & bits::kProgVerify) {
        // [DS] Verify reloads the OTP data. [A-5] unburned OTP reads as 0.
        zero_hi_ = static_cast<uint16_t>((otp_value_ >> 6) & 0xFF);
        zero_lo_ = static_cast<uint16_t>(otp_value_ & 0x3F);
        publish(t_s, "otp_verify", {{"zero_position", std::to_string(otp_value_)}});
      }
      // [A-5] Burn and Verify act immediately and read back as 0.
      prog_ctrl_ = data & bits::kProgEnable;
      break;
    }
    default: break;
  }
  publish(t_s, "register_write", {{"address", hex16(a)}, {"old", hex16(old)},
                                   {"new", hex16(read_register(a, t_s))}});
}

void Core::flag_error(uint16_t err_bit, const char* kind, uint32_t mosi, unsigned n, double t_s) {
  error_reg_ |= err_bit;
  // [A-1] After a rejected frame the next response carries EF=1 and data 0.
  response_latch_ = make_read_package(0, true);
  write_pending_ = false;
  publish(t_s, "spi_error", {{"kind", kind}, {"mosi", hex16(mosi)}, {"bits", std::to_string(n)}});
}

uint16_t Core::begin_frame(double /*t_s*/) { return response_latch_; }

void Core::end_frame(uint32_t mosi_bits, unsigned n, double t_s) {
  const uint16_t miso = response_latch_;
  if (n != kFrameBits) {
    // [DS] "Wrong number of clocks (no full transmission cycle or too many
    // clocks)" sets the error flag. [A-3] reported as Framing Error (bit 0).
    flag_error(bits::kErrFraming, "framing", mosi_bits, n, t_s);
    return;
  }
  const uint16_t w = static_cast<uint16_t>(mosi_bits & 0xFFFF);
  publish(t_s, "spi_frame", {{"mosi", hex16(w)}, {"miso", hex16(miso)}});
  if (!has_even_parity(w)) {
    flag_error(bits::kErrParity, "parity", w, n, t_s);
    return;
  }
  if (write_pending_) {
    // Second frame of a WRITE: data package. [DS] bit 14 (R) has to be 0.
    write_pending_ = false;
    if (w & bits::kRwn) {
      flag_error(bits::kErrCommandInvalid, "write_data_r_bit_set", w, n, t_s);  // [A-3]
      return;
    }
    write_register(write_address_, w & bits::kData, t_s);
    // [DS] new register content is sent back during the following frame.
    response_latch_ = make_read_package(read_register(write_address_, t_s), error_flag());
    return;
  }
  const uint16_t addr = w & bits::kData;
  const bool is_read = (w & bits::kRwn) != 0;
  if (is_read) {
    if (!is_readable(addr)) {
      flag_error(bits::kErrCommandInvalid, "command_invalid", w, n, t_s);
      return;
    }
    if (addr == reg::kClearErrorFlag) {
      // [DS] Before the error flag is cleared the error register content comes back.
      response_latch_ = make_read_package(error_reg_, error_flag());  // [DS] Fig. 11: "Error register content + EF"
      error_reg_ = 0;
      return;
    }
    response_latch_ = make_read_package(read_register(addr, t_s), error_flag());
    return;
  }
  // WRITE command
  if (addr == reg::kNop) {
    // [DS] The NOP command frame is 0x0000 ("dummy write"); consecutive NOPs
    // each return 0x0000 (Figure 12), so no data package follows.
    response_latch_ = make_read_package(0, error_flag());
    return;
  }
  if (!is_writable(addr)) {
    flag_error(bits::kErrCommandInvalid, "command_invalid", w, n, t_s);
    return;
  }
  // [DS] During the data package frame the old register content comes back.
  response_latch_ = make_read_package(read_register(addr, t_s), error_flag());
  write_pending_ = true;
  write_address_ = addr;
}

uint32_t Core::transfer(uint32_t mosi_bits, unsigned n, double t_s) {
  const uint16_t out = begin_frame(t_s);
  uint32_t miso = 0;
  for (unsigned i = 0; i < n && i < 32; ++i) {
    const unsigned bit = i < kFrameBits ? ((out >> (kFrameBits - 1 - i)) & 1u) : 0u;  // [A-3]
    miso = (miso << 1) | bit;
  }
  end_frame(mosi_bits, n, t_s);
  return miso;
}

PwmTiming Core::pwm_timing(double t_s) {
  PwmTiming p;
  p.period_s = 1.0 / cfg_.pwm_freq_hz;
  p.clock_s = p.period_s / kPwmFrameClocks;
  // [DS] Init 12 clocks high; Error_n 4 clocks = not(system_error);
  // Data 4095 clocks = angle, low on error; Exit 8 clocks low.
  if (system_error(t_s)) {
    p.high_clocks = kPwmInitClocks;
    return p;
  }
  // [DS] Fig. 14: zero degree = 16 clocks high (Init + Error_n).
  // [A-7] 12-bit data = angle register >> 2, high for that many data clocks.
  const uint16_t angle14 = read_register(reg::kAngle, t_s);
  p.high_clocks = kPwmInitClocks + kPwmErrorClocks + (angle14 >> 2);
  return p;
}

}  // namespace dt::sensors::as5048a
