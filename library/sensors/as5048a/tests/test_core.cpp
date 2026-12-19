// Unit tests for the AS5048A model core (no SystemC needed).
// Frame values come from the datasheet (rev 1.3, docs/): 16-bit frame,
// PAR = even parity over the whole word (MSB), RWn = 1 for read (MSB-1),
// response in the next frame. Figure/table numbers refer to rev 1.3.
#include <cmath>
#include <vector>

#include "dt/sensors/as5048a/as5048a_core.hpp"
#include "mini_test.hpp"

using namespace dt::sensors::as5048a;

namespace {
constexpr double T = 0.020;  // after the 10 ms start-up time
constexpr uint16_t kReadAngle = 0xFFFF;  // datasheet figure: MOSI 0xFFFF reads the angle
constexpr uint16_t kNopCmd = 0x0000;     // datasheet NOP frame (Table 13)
constexpr uint16_t kReadNop = 0xC000;    // READ of register 0x0000 also returns 0
constexpr uint16_t kClearErr = 0x4001;   // read 0x0001, PAR = 0
uint16_t xfer(Core& c, uint16_t w, double t = T) { return static_cast<uint16_t>(c.transfer(w, 16, t)); }
// Two-frame read: command, then NOP to fetch the response.
uint16_t read_reg(Core& c, uint16_t addr, double t = T) {
  xfer(c, make_command(addr, true), t);
  return xfer(c, kNopCmd, t);
}
void write_reg(Core& c, uint16_t addr, uint16_t data, double t = T) {
  xfer(c, make_command(addr, false), t);
  xfer(c, make_write_data(data), t);
}
}  // namespace

TEST(parity_and_command_words) {
  CHECK_EQ(make_command(reg::kAngle, true), 0xFFFF);  // datasheet figure
  CHECK_EQ(make_command(reg::kClearErrorFlag, true), 0x4001);
  CHECK_EQ(make_command(reg::kNop, true), 0xC000);
  CHECK_EQ(make_command(reg::kMagnitude, true), 0x7FFE);
  CHECK_EQ(make_command(reg::kDiagAgc, true), 0x7FFD);
  CHECK_EQ(make_command(reg::kOtpZeroHi, false), 0x8016);
  CHECK_EQ(make_command(reg::kProgrammingControl, false), 0x0003);
  CHECK(has_even_parity(0xFFFF));
  CHECK(!has_even_parity(0xFFFE));
  CHECK(has_even_parity(make_read_package(0x1234, true)));
}

TEST(angle_read_arrives_in_next_frame) {
  Core c;
  c.stimulus().set_static(90.0);                 // 90 deg = 4096 counts
  CHECK_EQ(xfer(c, kReadAngle), 0x0000);         // [A-1] power-up response
  CHECK_EQ(xfer(c, kNopCmd), 0x9000);            // 0x1000 + PAR
  CHECK_EQ(xfer(c, kNopCmd), 0x0000);            // NOP response is 0x0000 [DS]
  c.stimulus().set_static(45.0);                 // 2048 = 0x0800
  xfer(c, kReadAngle);
  CHECK_EQ(xfer(c, kReadAngle), 0x8800);         // back-to-back reads also work
  CHECK_EQ(xfer(c, kNopCmd), 0x8800);
}

TEST(nop_frames_figure_12) {
  Core c;
  CHECK_EQ(xfer(c, 0x0000), 0x0000);   // Figure 4: first transmission returns 0x00
  CHECK_EQ(xfer(c, 0x0000), 0x0000);   // Figure 12: NOP, NOP -> 0x0000, 0x0000
  CHECK_EQ(xfer(c, 0x0000), 0x0000);
  CHECK_EQ(c.error_register(), 0);     // NOP is not an invalid write
  c.stimulus().set_static(90.0);
  xfer(c, kReadAngle);
  CHECK_EQ(xfer(c, kReadNop), 0x9000); // READ 0x0000 works as "next command" too
  CHECK_EQ(xfer(c, 0x0000), 0x0000);
}

TEST(clear_error_flag_command_word_table_12) {
  // Table 12: PAR, bit14 = 1, bits 13..1 = 0, LSB = 1 -> two ones, PAR = 0.
  CHECK_EQ(make_command(reg::kClearErrorFlag, true), 0x4001);
}

TEST(angle_quantisation_and_wrap) {
  Core c;
  c.stimulus().set_static(360.0 / 16384.0 * 1234);
  CHECK_EQ(read_reg(c, reg::kAngle) & bits::kData, 1234);
  c.stimulus().set_static(-90.0);  // wraps to 270 deg
  CHECK_EQ(read_reg(c, reg::kAngle) & bits::kData, 12288);
  c.stimulus().set_static(720.0 + 180.0);
  CHECK_EQ(read_reg(c, reg::kAngle) & bits::kData, 8192);
}

TEST(parity_error_sets_ef_and_clear_returns_error_register) {
  Core c;
  c.stimulus().set_static(90.0);
  xfer(c, 0xFFFE);                                // odd parity -> rejected
  CHECK_EQ(c.error_register(), bits::kErrParity);
  CHECK_EQ(xfer(c, kNopCmd), 0xC000);             // EF=1, data 0 [A-1]
  CHECK_EQ(xfer(c, kReadAngle), 0xC000);          // NOP reply, EF still set
  CHECK_EQ(xfer(c, kClearErr), 0x5000);           // angle 0x1000 with EF=1, PAR=0
  CHECK_EQ(xfer(c, kNopCmd), 0x4004);             // error register: parity bit, EF
  CHECK_EQ(c.error_register(), 0);
  CHECK_EQ(xfer(c, kReadAngle), 0x0000);          // EF cleared
  CHECK_EQ(xfer(c, kNopCmd), 0x9000);
}

TEST(framing_error_on_wrong_clock_count) {
  Core c;
  c.stimulus().set_static(90.0);
  xfer(c, kReadAngle);
  // 15 clocks: MISO gives the first 15 bits of the pending reply (0x9000 >> 1).
  CHECK_EQ(c.transfer(0x7FFF, 15, T), 0x9000u >> 1);
  CHECK_EQ(c.error_register(), bits::kErrFraming);
  // 17 clocks: the 17th MISO bit reads 0 [A-3].
  Core d;
  d.stimulus().set_static(90.0);
  xfer(d, kReadAngle);
  CHECK_EQ(d.transfer(0x1FFFF, 17, T), 0x9000u << 1);
  CHECK_EQ(d.error_register(), bits::kErrFraming);
  xfer(d, kClearErr);
  CHECK_EQ(xfer(d, kNopCmd), 0x4001);             // framing bit, EF
}

TEST(command_invalid) {
  Core c;
  xfer(c, make_command(0x0005, true));            // unknown register [A-3]
  CHECK_EQ(c.error_register(), bits::kErrCommandInvalid);
  Core d;
  xfer(d, make_command(reg::kAngle, false));      // write to read-only register
  CHECK_EQ(d.error_register(), bits::kErrCommandInvalid);
  Core e;
  xfer(e, make_command(reg::kOtpZeroHi, false));
  xfer(e, with_even_parity(bits::kRwn | 0x0040)); // write package with R=1 [A-3]
  CHECK_EQ(e.error_register(), bits::kErrCommandInvalid);
  CHECK_EQ(e.zero_position(), 0);                 // not written
}

TEST(write_returns_old_then_new_content) {
  Core c;
  CHECK_EQ(xfer(c, make_command(reg::kOtpZeroHi, false)), 0x0000);
  CHECK_EQ(xfer(c, make_write_data(0x0040)), 0x0000);  // old content
  CHECK_EQ(xfer(c, kNopCmd), 0x8040);                    // new content + PAR
  CHECK_EQ(c.zero_position(), 0x0040 << 6);
}

TEST(zero_position_correction) {
  Core c;
  c.stimulus().set_static(90.0);                  // raw 4096
  write_reg(c, reg::kOtpZeroHi, 4096 >> 6);
  write_reg(c, reg::kOtpZeroLo, 4096 & 0x3F);
  CHECK_EQ(read_reg(c, reg::kAngle), 0x0000);     // [A-2] raw - zero
  c.stimulus().set_static(80.0);                  // raw 3641 -> 3641-4096 wraps
  CHECK_EQ(read_reg(c, reg::kAngle) & bits::kData, (3641 - 4096 + 16384) & 0x3FFF);
  CHECK_EQ(read_reg(c, reg::kOtpZeroHi) & bits::kData, 4096 >> 6);
}

TEST(otp_burn_once_and_verify) {
  // Datasheet procedure: clear, read angle, write it as zero, enable, burn, verify.
  Core c;
  c.stimulus().set_static(30.0);
  write_reg(c, reg::kOtpZeroHi, 0);
  write_reg(c, reg::kOtpZeroLo, 0);
  const uint16_t a = read_reg(c, reg::kAngle) & bits::kData;
  write_reg(c, reg::kOtpZeroHi, a >> 6);
  write_reg(c, reg::kOtpZeroLo, a & 0x3F);
  write_reg(c, reg::kProgrammingControl, bits::kProgEnable);
  write_reg(c, reg::kProgrammingControl, bits::kProgEnable | bits::kProgBurn);
  CHECK(c.otp_burned());
  CHECK_EQ(c.otp_value(), a);
  CHECK_EQ(read_reg(c, reg::kAngle) & bits::kData, 0);
  write_reg(c, reg::kProgrammingControl, bits::kProgVerify);
  CHECK_EQ(read_reg(c, reg::kAngle) & bits::kData, 0);
  // Second burn is ignored: OTP keeps the first value.
  write_reg(c, reg::kOtpZeroHi, 0);
  write_reg(c, reg::kOtpZeroLo, 0);
  write_reg(c, reg::kProgrammingControl, bits::kProgEnable | bits::kProgBurn);
  CHECK_EQ(c.otp_value(), a);
  write_reg(c, reg::kProgrammingControl, bits::kProgVerify);  // reload OTP
  CHECK_EQ(c.zero_position(), a);
  // Burn without Programming Enable is ignored.
  Core d;
  write_reg(d, reg::kProgrammingControl, bits::kProgBurn);
  CHECK(!d.otp_burned());
}

TEST(otp_programming_sequence_rev_1_3) {
  // Section 6.1.2: read angle, set PE, write angle to zero register, read back,
  // burn, read angle (= 0), verify, read angle (= 0).
  Core c;
  c.stimulus().set_static(123.0);
  const uint16_t a = read_reg(c, reg::kAngle) & bits::kData;
  write_reg(c, reg::kProgrammingControl, bits::kProgEnable);
  write_reg(c, reg::kOtpZeroHi, a >> 6);
  write_reg(c, reg::kOtpZeroLo, a & 0x3F);
  CHECK_EQ(read_reg(c, reg::kOtpZeroHi) & bits::kData, a >> 6);
  CHECK_EQ(read_reg(c, reg::kOtpZeroLo) & bits::kData, a & 0x3F);
  write_reg(c, reg::kProgrammingControl, bits::kProgEnable | bits::kProgBurn);
  CHECK(c.otp_burned());
  CHECK_EQ(read_reg(c, reg::kAngle) & bits::kData, 0);
  write_reg(c, reg::kProgrammingControl, bits::kProgVerify);
  CHECK_EQ(read_reg(c, reg::kAngle) & bits::kData, 0);
  CHECK_EQ(c.error_register(), 0);
}

TEST(otp_burned_at_power_up) {
  Config cfg;
  cfg.otp_burned = true;
  cfg.otp_zero_position = 4096;
  Core c(cfg);
  c.stimulus().set_static(90.0);
  CHECK_EQ(read_reg(c, reg::kAngle) & bits::kData, 0);
}

TEST(diagnostics_and_cordic_overflow) {
  Core c;
  c.stimulus().set_static(90.0);
  CHECK_EQ(read_reg(c, reg::kDiagAgc) & bits::kData, bits::kOcf | 128);
  read_reg(c, reg::kAngle);
  c.set_cordic_overflow(true);
  c.stimulus().set_static(180.0);
  CHECK_EQ(read_reg(c, reg::kAngle) & bits::kData, 4096);  // last valid value [DS]
  CHECK_EQ(read_reg(c, reg::kDiagAgc) & bits::kData, bits::kOcf | bits::kCof | 128);
  c.set_cordic_overflow(false);
  CHECK_EQ(read_reg(c, reg::kAngle) & bits::kData, 8192);
  c.set_field_state(FieldState::Weak);
  c.set_agc(255);
  CHECK_EQ(read_reg(c, reg::kDiagAgc) & bits::kData, bits::kOcf | bits::kCompHigh | 255);
  c.set_field_state(FieldState::Strong);
  c.set_agc(0);
  CHECK_EQ(read_reg(c, reg::kDiagAgc) & bits::kData, bits::kOcf | bits::kCompLow);
  c.set_magnitude(0x1ABC);
  CHECK_EQ(read_reg(c, reg::kMagnitude) & bits::kData, 0x1ABC);
}

TEST(startup_ocf) {
  Core c;  // startup 10 ms
  c.stimulus().set_static(90.0);
  CHECK_EQ(read_reg(c, reg::kDiagAgc, 0.005) & bits::kOcf, 0);
  CHECK_EQ(read_reg(c, reg::kAngle, 0.005) & bits::kData, 0);  // [A-6]
  CHECK_EQ(read_reg(c, reg::kAngle, 0.011) & bits::kData, 4096);
}

TEST(direction_ccw) {
  Config cfg;
  cfg.direction = Direction::Ccw;
  Core c(cfg);
  c.stimulus().set_static(90.0);
  CHECK_EQ(read_reg(c, reg::kAngle) & bits::kData, 12288);
}

TEST(stimulus_modes) {
  Core c;
  c.stimulus().set_constant_speed(0.0, 360.0);  // 1 rev/s
  CHECK_EQ(read_reg(c, reg::kAngle, 0.25) & bits::kData, 4096);
  CHECK_EQ(read_reg(c, reg::kAngle, 1.50) & bits::kData, 8192);
  c.stimulus().set_profile({{0.0, 0.0}, {1.0, 360.0}, {2.0, 360.0}});
  CHECK_EQ(read_reg(c, reg::kAngle, 0.5) & bits::kData, 8192);
  CHECK_EQ(read_reg(c, reg::kAngle, 5.0) & bits::kData, 0);
}

TEST(noise_is_seeded_and_has_requested_rms) {
  Config cfg;
  cfg.noise_lsb_rms = 2.0;
  cfg.noise_seed = 42;
  Core a(cfg), b(cfg);
  a.stimulus().set_static(180.0);
  b.stimulus().set_static(180.0);
  double sum2 = 0;
  const int n = 20000;
  bool same = true;
  for (int i = 0; i < n; ++i) {
    const int va = a.read_register(reg::kAngle, T);
    const int vb = b.read_register(reg::kAngle, T);
    same = same && va == vb;
    sum2 += double(va - 8192) * (va - 8192);
  }
  CHECK(same);
  CHECK_NEAR(std::sqrt(sum2 / n), 2.0, 0.15);
}

TEST(pwm_timing) {
  Core c;
  c.stimulus().set_static(180.0);  // angle 8192 -> 12-bit 2048
  PwmTiming p = c.pwm_timing(T);
  CHECK_NEAR(p.period_s, 1e-3, 1e-12);
  CHECK_EQ(p.high_clocks, 12u + 4u + 2048u);
  CHECK_NEAR(p.high_s(), 2064.0 / 4119.0 * 1e-3, 1e-12);
  c.stimulus().set_static(0.0);
  CHECK_EQ(c.pwm_timing(T).high_clocks, 16u);  // Figure 14: "zero degree 16 clocks"
  c.stimulus().set_static(360.0 * 16383 / 16384);
  CHECK_EQ(c.pwm_timing(T).high_clocks, 16u + 4095u);  // full data section, then 8 exit clocks low
  c.set_field_state(FieldState::Weak);
  CHECK_EQ(c.pwm_timing(T).high_clocks, 12u);  // error: Error_n low, data low
  Core d;
  CHECK_EQ(d.pwm_timing(0.001).high_clocks, 12u);  // before start-up [A-7]
}

TEST(events_are_published) {
  Core c;
  std::vector<dt::obs::Event> ev;
  c.set_event_sink([&](const dt::obs::Event& e) { ev.push_back(e); }, "enc");
  xfer(c, kReadAngle);
  xfer(c, 0xFFFE);
  CHECK(ev.size() >= 3);
  CHECK(ev[0].type == "spi_frame" && ev[0].source == "enc" && ev[0].data["mosi"] == "0xFFFF");
  bool saw_parity = false;
  for (auto& e : ev) saw_parity |= (e.type == "spi_error" && e.data["kind"] == "parity");
  CHECK(saw_parity);
}

int main() { return mt::run_all(); }
