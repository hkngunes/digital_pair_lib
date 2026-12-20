// SPDX-License-Identifier: Apache-2.0
// TMP100 core tests (no SystemC). Times are in seconds; the test plays the I2C master.
#include <string>
#include <vector>

#include "dt/sensors/tmp100/tmp100_core.hpp"
#include "mini_test.hpp"

using namespace dt::sensors::tmp100;

namespace {
// Pointer write, then the data bytes (one transfer, like I2CMasterBurstSend).
bool write_reg(Core& c, uint8_t ptr, std::vector<uint8_t> data, double t) {
  bool ok = c.i2c_start(c.address(), false, t);
  ok &= c.i2c_write(ptr, t);
  for (uint8_t b : data) ok &= c.i2c_write(b, t);
  c.i2c_stop(t);
  return ok;
}
// Pointer write, repeated START, n bytes read.
std::vector<uint8_t> read_reg(Core& c, uint8_t ptr, unsigned n, double t) {
  c.i2c_start(c.address(), false, t);
  c.i2c_write(ptr, t);
  c.i2c_start(c.address(), true, t);
  std::vector<uint8_t> v;
  for (unsigned i = 0; i < n; ++i) v.push_back(c.i2c_read(i + 1 < n, t));
  c.i2c_stop(t);
  return v;
}
uint16_t read16(Core& c, uint8_t ptr, double t) {
  auto v = read_reg(c, ptr, 2, t);
  return static_cast<uint16_t>((v[0] << 8) | v[1]);
}
struct Events {
  std::vector<std::string> types;
  void attach(Core& c) {
    dt::obs::Hub::instance().set_level(c.publisher().source(), dt::obs::Level::Trace);
    c.publisher().set_local_sink([this](const dt::obs::Event& e) { types.push_back(e.type); });
  }
  bool saw(const std::string& s) const { for (auto& t : types) if (t == s) return true; return false; }
};
}  // namespace

TEST(address_table) {
  // [DS Table 2]
  CHECK_EQ(address_for(Pin::Low, Pin::Low), 0x48);
  CHECK_EQ(address_for(Pin::Low, Pin::Float), 0x49);
  CHECK_EQ(address_for(Pin::Low, Pin::High), 0x4A);
  CHECK_EQ(address_for(Pin::High, Pin::Low), 0x4C);
  CHECK_EQ(address_for(Pin::High, Pin::Float), 0x4D);
  CHECK_EQ(address_for(Pin::High, Pin::High), 0x4E);
  CHECK_EQ(address_for(Pin::Float, Pin::Low), 0x4B);
  CHECK_EQ(address_for(Pin::Float, Pin::High), 0x4F);
  CHECK_EQ(address_for(Pin::Float, Pin::Float), -1);
  bool threw = false;
  try { Config k; k.add0 = k.add1 = Pin::Float; Core c(k); } catch (const std::exception&) { threw = true; }
  CHECK(threw);
  Config k; k.add1 = Pin::High; k.add0 = Pin::Float;
  CHECK_EQ(Core(k).address(), 0x4D);
  CHECK(pin_from_string("float") == Pin::Float);
}

TEST(data_format) {
  // [DS Table 1], register value left-justified in 16 bits
  CHECK_EQ(encode_c(128.0), 0x7FF0);
  CHECK_EQ(encode_c(127.9375), 0x7FF0);
  CHECK_EQ(encode_c(100.0), 0x6400);
  CHECK_EQ(encode_c(80.0), 0x5000);
  CHECK_EQ(encode_c(75.0), 0x4B00);
  CHECK_EQ(encode_c(25.0), 0x1900);
  CHECK_EQ(encode_c(0.25), 0x0040);
  CHECK_EQ(encode_c(0.0), 0x0000);
  CHECK_EQ(encode_c(-0.25), 0xFFC0);
  CHECK_EQ(encode_c(-25.0), 0xE700);
  CHECK_EQ(encode_c(-55.0), 0xC900);
  CHECK_EQ(encode_c(-128.0), 0x8000);
  CHECK_EQ(encode_c(-200.0), 0x8000);   // saturates
  CHECK_NEAR(decode_c(0xFFC0), -0.25, 1e-9);
  CHECK_NEAR(decode_c(0x7FF0), 127.9375, 1e-9);
}

TEST(power_up_defaults) {
  Core c;
  CHECK_EQ(c.pointer(), 0);
  CHECK_EQ(c.config(), 0x80);                 // all 0, OS/ALERT reads 1 [DS 7.5.3]
  CHECK_EQ(c.reg(Reg::TLow), 0x4B00);         // 75 degC
  CHECK_EQ(c.reg(Reg::THigh), 0x5000);        // 80 degC
  CHECK_EQ(read16(c, 0, 0.0), 0x0000);        // 0 degC until the first conversion
  CHECK_EQ(read16(c, 0, 0.0399), 0x0000);
  CHECK_EQ(read16(c, 0, 0.0401), 0x1900);     // 9-bit, 40 ms typical, 25 degC default stimulus
  CHECK_EQ(c.resolution_bits(), 9u);
}

TEST(resolution_and_conversion_time) {
  Core c;
  c.set_temperature(25.3, 0.0);
  c.advance(0.041);
  CHECK_EQ(c.reg(Reg::Temperature), 0x1900);  // 9 bit: 25.0
  // 12 bit: R1R0 = 11 [DS Table 10]
  CHECK(write_reg(c, 1, {0x60}, 0.050));
  CHECK_EQ(c.config() & 0x60, 0x60);
  CHECK_NEAR(c.conversion_time_s(), 0.320, 1e-12);
  // the running 9-bit conversion (started at 40 ms) ends at 80 ms with 9 bits [T-4]
  c.advance(0.081);
  CHECK_EQ(c.reg(Reg::Temperature), 0x1900);
  c.advance(0.080 + 0.319);
  CHECK_EQ(c.reg(Reg::Temperature), 0x1900);
  c.advance(0.080 + 0.321);
  CHECK_EQ(c.reg(Reg::Temperature), 0x1940);  // floor(25.3 / 0.0625) = 404 -> 25.25
  // 10 and 11 bit
  write_reg(c, 1, {0x20}, 0.5);
  c.advance(2.0);
  CHECK_EQ(c.reg(Reg::Temperature), 0x1940);  // 25.25 in 0.25 steps
  write_reg(c, 1, {0x40}, 2.0);
  c.advance(4.0);
  CHECK_EQ(c.reg(Reg::Temperature), 0x1940);  // 25.25 in 0.125 steps
  // maximum conversion times
  Config k; k.max_conversion_time = true;
  Core m(k);
  CHECK_NEAR(m.next_event_s(), 0.075, 1e-12);
}

TEST(pointer_is_remembered) {
  Core c;
  c.set_temperature(-25.0, 0.0);
  CHECK_EQ(read16(c, 0, 0.1), 0xE700);
  // later reads without a pointer write read the same register [DS 7.3.2.3]
  c.i2c_start(c.address(), true, 0.2);
  CHECK_EQ(c.i2c_read(true, 0.2), 0xE7);
  CHECK_EQ(c.i2c_read(false, 0.2), 0x00);
  c.i2c_stop(0.2);
  CHECK_EQ(c.pointer(), 0);
  // configuration is one byte; further bytes repeat it [T-14]
  auto v = read_reg(c, 1, 2, 0.3);
  CHECK_EQ(v[0], 0x80);
  CHECK_EQ(v[1], 0x80);
}

TEST(limit_registers) {
  Core c;
  CHECK(write_reg(c, 3, {0x1E, 0x8F}, 0.0));  // THIGH 30.5, D3..D0 forced to 0
  CHECK_EQ(c.reg(Reg::THigh), 0x1E80);
  CHECK(write_reg(c, 2, {0x1C, 0x00}, 0.0));  // TLOW 28
  CHECK_EQ(read16(c, 2, 0.0), 0x1C00);
  CHECK_EQ(read16(c, 3, 0.0), 0x1E80);
  // a half write is not committed [T-16]
  Events ev; ev.attach(c);
  CHECK(write_reg(c, 2, {0x10}, 0.0));
  CHECK_EQ(c.reg(Reg::TLow), 0x1C00);
  CHECK(ev.saw("partial_write"));
}

TEST(comparator_mode_fault_queue) {
  Core c;
  write_reg(c, 3, {0x1E, 0x00}, 0.0);          // THIGH 30
  write_reg(c, 2, {0x1C, 0x00}, 0.0);          // TLOW 28
  write_reg(c, 1, {0x10}, 0.0);                // F1F0 = 10: 4 faults
  c.set_temperature(31.0, 0.0);
  c.advance(0.041 + 0.040 * 2);                // 3 conversions over THIGH
  CHECK_EQ(c.conversions(), 3u);
  CHECK(!c.alert_active());
  CHECK_EQ(read_reg(c, 1, 1, c.next_event_s() - 0.001)[0] & CFG_OS, CFG_OS);
  c.advance(0.041 + 0.040 * 3);                // 4th
  CHECK(c.alert_active());
  CHECK_EQ(read_reg(c, 1, 1, 0.2)[0] & CFG_OS, 0);   // POL=0: reads 0 while active [DS 7.5.3.6]
  // between the limits the comparator stays active (hysteresis)
  c.set_temperature(29.0, 0.2);
  c.advance(0.6);
  CHECK(c.alert_active());
  // below TLOW: needs 4 faults again
  c.set_temperature(27.0, 0.6);
  const auto n0 = c.conversions();
  while (c.conversions() < n0 + 3) c.advance(c.next_event_s());
  CHECK(c.alert_active());
  c.advance(c.next_event_s());
  CHECK(!c.alert_active());
  // a reading may not clear the comparator
  read16(c, 0, c.next_event_s());
  CHECK(!c.alert_active());
}

TEST(polarity_inverts_os_bit) {
  Core c;
  write_reg(c, 1, {CFG_POL}, 0.0);
  CHECK_EQ(c.config() & CFG_OS, 0);            // POL=1, inactive reads 0
  c.set_temperature(90.0, 0.0);
  c.advance(0.05);
  CHECK(c.comparator_active());
  CHECK_EQ(c.config() & CFG_OS, CFG_OS);
}

TEST(interrupt_mode_and_alert_response) {
  Core c;
  Events ev; ev.attach(c);
  write_reg(c, 1, {CFG_TM}, 0.0);              // TM=1, 1 fault
  // no alert yet: nobody answers the alert response address
  CHECK(!c.i2c_start(kAlertResponseAddress, true, 0.0));
  c.i2c_stop(0.0);
  c.set_temperature(85.0, 0.0);
  c.advance(0.05);
  CHECK(c.alert_active());
  // stays latched until read, also when the temperature goes back
  c.set_temperature(77.0, 0.05);
  c.advance(0.2);
  CHECK(c.alert_active());
  // SMBus alert response: address byte, LSB 0 = THIGH (POL=0) [DS 7.3.2.5]
  CHECK(c.i2c_start(kAlertResponseAddress, true, 0.2));
  CHECK_EQ(c.i2c_read(false, 0.2), (0x48 << 1) | 0);
  c.i2c_stop(0.2);
  CHECK(!c.alert_active());
  CHECK(ev.saw("smbus_alert_response"));
  // the next event is "below TLOW"; 77 degC is not one
  c.advance(0.5);
  CHECK(!c.alert_active());
  c.set_temperature(70.0, 0.5);
  c.advance(0.55);
  CHECK(c.alert_active());
  // a read of any register clears it [DS 7.5.4]
  read_reg(c, 1, 1, 0.6);
  CHECK(!c.alert_active());
  // the next event is THIGH again; LSB 1 for a TLOW alert
  c.set_temperature(85.0, 0.6);
  c.advance(0.65);
  CHECK(c.alert_active());
  c.set_temperature(70.0, 0.65);
  read16(c, 0, 0.66);
  c.advance(0.75);
  CHECK(c.i2c_start(kAlertResponseAddress, true, 0.75));
  CHECK_EQ(c.i2c_read(false, 0.75), (0x48 << 1) | 1);
  c.i2c_stop(0.75);
  // comparator mode never answers the alert response
  Core d;
  d.set_temperature(90.0, 0.0);
  d.advance(0.1);
  CHECK(d.alert_active());
  CHECK(!d.i2c_start(kAlertResponseAddress, true, 0.1));
}

TEST(interrupt_cleared_only_by_temperature_read) {
  Config k; k.interrupt_clear_any_read = false;   // DS 7.4.3.2 reading [T-7]
  Core c(k);
  write_reg(c, 1, {CFG_TM}, 0.0);
  c.set_temperature(85.0, 0.0);
  c.advance(0.05);
  CHECK(c.alert_active());
  read_reg(c, 1, 1, 0.06);
  CHECK(c.alert_active());
  read16(c, 0, 0.07);
  CHECK(!c.alert_active());
}

TEST(shutdown_and_one_shot) {
  Core c;
  Events ev; ev.attach(c);
  c.set_temperature(30.0, 0.0);
  write_reg(c, 1, {CFG_SD}, 0.010);            // shutdown after the running conversion [DS 7.4.1]
  CHECK(c.converting());
  c.advance(0.041);
  CHECK(!c.converting());
  CHECK_EQ(c.reg(Reg::Temperature), encode_c(30.0));
  c.set_temperature(40.0, 0.1);
  c.advance(1.0);
  CHECK_EQ(c.conversions(), 1u);
  CHECK_EQ(c.reg(Reg::Temperature), encode_c(30.0));
  // one-shot: OS=1 while SD=1 [DS 7.4.2]
  write_reg(c, 1, {CFG_OS | CFG_SD}, 1.0);
  CHECK(c.converting());
  CHECK(ev.saw("one_shot"));
  c.advance(1.039);
  CHECK_EQ(c.reg(Reg::Temperature), encode_c(30.0));
  c.advance(1.041);
  CHECK_EQ(c.reg(Reg::Temperature), encode_c(40.0));
  CHECK(!c.converting());
  CHECK(c.shutdown());
  CHECK_EQ(c.config() & CFG_SD, CFG_SD);
  // OS=1 without SD does nothing special
  write_reg(c, 1, {CFG_OS}, 2.0);              // also leaves shutdown -> continuous
  CHECK(c.converting());
  c.advance(2.5);
  CHECK(c.conversions() > 5);
}

TEST(shutdown_clears_interrupt_alert) {
  Core c;
  write_reg(c, 1, {CFG_TM}, 0.0);
  c.set_temperature(85.0, 0.0);
  c.advance(0.05);
  CHECK(c.alert_active());
  write_reg(c, 1, {CFG_TM | CFG_SD}, 0.06);
  CHECK(!c.alert_active());
}

TEST(general_call_reset) {
  Core c;
  write_reg(c, 1, {0x7E}, 0.0);
  write_reg(c, 3, {0x20, 0x00}, 0.0);
  c.advance(1.0);
  CHECK(c.i2c_start(kGeneralCallAddress, false, 1.0));
  CHECK(c.i2c_write(0x06, 1.0));
  c.i2c_stop(1.0);
  CHECK_EQ(c.config(), 0x80);
  CHECK_EQ(c.reg(Reg::THigh), 0x5000);
  CHECK_EQ(c.reg(Reg::Temperature), 0x0000);
  CHECK(c.converting());
  Config k; k.general_call = false;
  Core d(k);
  CHECK(!d.i2c_start(kGeneralCallAddress, false, 0.0));
}

TEST(bus_errors_and_warnings) {
  Core c;
  Events ev; ev.attach(c);
  CHECK(!c.i2c_start(0x49, false, 0.0));       // other address: NACK
  CHECK(!c.i2c_write(0x00, 0.0));
  CHECK_EQ(c.i2c_read(false, 0.0), 0xFF);
  c.i2c_stop(0.0);
  CHECK(write_reg(c, 0x05, {}, 0.0));          // P7..P2 must be 0 [DS Table 4]
  CHECK(ev.saw("pointer_invalid"));
  CHECK_EQ(c.pointer(), 1);
  CHECK(write_reg(c, 0, {0x12, 0x34}, 0.1));   // temperature is read-only
  CHECK(ev.saw("write_read_only"));
  CHECK_EQ(c.reg(Reg::Temperature), 0x1900);
  c.i2c_start(c.address(), true, 0.2, 1e6, false);   // 1 MHz without Hs-mode
  c.i2c_stop(0.2);
  CHECK(ev.saw("scl_too_fast"));
  ev.types.clear();
  c.i2c_start(c.address(), true, 0.2, 1.7e6, true);  // Hs-mode up to 2 MHz is fine
  c.i2c_stop(0.2);
  CHECK(!ev.saw("scl_too_fast"));
}

TEST(stimulus_offset_noise_range) {
  TemperatureStimulus s;
  s.set_ramp(20.0, 2.0, 1.0);
  CHECK_NEAR(s.temperature_c(3.0), 24.0, 1e-9);
  s.set_profile({{0.0, 10.0}, {10.0, 30.0}});
  CHECK_NEAR(s.temperature_c(5.0), 20.0, 1e-9);
  CHECK_NEAR(s.temperature_c(20.0), 30.0, 1e-9);
  Config k; k.offset_c = 1.5;
  Core c(k);
  c.advance(0.05);
  CHECK_EQ(c.reg(Reg::Temperature), encode_c(26.5));
  // same seed, same noise
  Config n; n.noise_c_rms = 0.5; n.noise_seed = 7;
  Core a(n), b(n);
  write_reg(a, 1, {0x60}, 0.0); write_reg(b, 1, {0x60}, 0.0);
  a.advance(2.0); b.advance(2.0);
  CHECK_EQ(a.reg(Reg::Temperature), b.reg(Reg::Temperature));
  // out of the specified range: still converts, saturates at the register limit
  Core h;
  Events ev; ev.attach(h);
  h.set_temperature(150.0, 0.0);
  h.advance(0.05);
  CHECK(ev.saw("out_of_range"));
  CHECK_EQ(h.reg(Reg::Temperature), 0x7F80);   // 9 bit: 127.5
}

int main() { return mt::run_all(); }
