// SPDX-License-Identifier: Apache-2.0
// Cyclone V core (no SystemC): part decoding, MSEL, checker limits, resource conversion,
// bitstream format, JTAG TAP state machine and instructions.
#include <cstring>
#include <stdexcept>
#include <string>

#include "dt/fpga/cyclone5/bitstream.hpp"
#include "dt/fpga/cyclone5/config.hpp"
#include "dt/fpga/cyclone5/device.hpp"
#include "dt/fpga/cyclone5/jtag_tap.hpp"
#include "mini_test.hpp"

using namespace dt::fpga::cyclone5;

static bool has(const std::vector<std::string>& v, const std::string& s) {
  for (auto& x : v)
    if (x.find(s) != std::string::npos) return true;
  return false;
}
static bool throws(const std::string& part) {
  try { decode_part(part); } catch (const std::invalid_argument&) { return true; }
  return false;
}

TEST(device_data_5cea7) {
  const DeviceInfo* d = DeviceRegistry::instance().find("5CEA7");
  CHECK(d != nullptr);
  CHECK_EQ(d->alms, 56480u);
  CHECK_EQ(d->les, 149500u);
  CHECK_EQ(d->m10k_blocks, 686u);
  CHECK_EQ(d->dsp_blocks, 156u);
  CHECK_EQ(d->mult18, 312u);
  CHECK_EQ(d->plls, 7u);
  CHECK_EQ(d->idcode, 0x02B130DDu);
  CHECK_EQ(d->config_bytes(), 7005008ull);
  CHECK(DeviceRegistry::instance().find_idcode(0x02B130DDu) == d);
}

TEST(decode_5cefa7u19i7n) {
  PartInfo p = decode_part("5CEFA7U19I7N");
  CHECK(p.device->name == std::string("5CEA7"));
  CHECK(p.package->code == std::string("U19"));
  CHECK_EQ(p.package->gpio, 240u);
  CHECK_EQ(p.option, 'F');
  CHECK_EQ(p.temperature, 'I');
  CHECK_EQ(p.speed, 7u);
  CHECK(p.suffix == std::string("N"));
  CHECK_EQ(decode_part("5cebA7f31c6").package->gpio, 480u);   // case, B option, no suffix
  CHECK(throws("5CEFA7U19I8N"));    // industrial only in speed grade 7
  CHECK(throws("5CEFA7U23I7N"));    // no such package
  CHECK(throws("5CGXFC7C7F23C8N")); // GX variant not modelled
  CHECK(throws("5CEXA7U19I7N"));    // option X
  CHECK(throws("5CEFA9U19I7N"));    // A9 has no device.yaml
  CHECK(throws("5CEFA7U19I7Q"));    // suffix
}

TEST(msel_table) {
  CHECK(decode_msel(0x12).scheme == Scheme::AS && decode_msel(0x12).fast_por);
  CHECK(decode_msel(0x13).scheme == Scheme::AS && !decode_msel(0x13).fast_por);
  CHECK(decode_msel(0x10).scheme == Scheme::PS);
  CHECK(decode_msel(0x14).scheme == Scheme::FPP8);
  CHECK(decode_msel(0x04).scheme == Scheme::FPP16 && !decode_msel(0x04).fast_por);
  CHECK(decode_msel(0x1F).scheme == Scheme::Invalid);
}

static Cv5Config base() {
  Cv5Config c;
  c.images[0].blocks = {{"regs", "ip_regbank", 0x0, {}, 0}, {"uart0", "ip_avalon_uart", 0x100, {{"baud", "115200"}}, 1}};
  c.images[0].pins = {{"PIN_AA1", "uart0", "txd"}, {"PIN_AA2", "uart0", "rxd"}};
  return c;
}

TEST(check_default_fits) {
  CheckReport r = check(base());
  CHECK(r.ok());
  if (!r.ok()) std::printf("%s", r.text().c_str());
  CHECK_NEAR(r.por_delay_s, 12e-3, 1e-12);
  // x4 @ 12.5 MHz: 40 command/address/dummy clocks + 7005008 bytes * 2 clocks
  CHECK_NEAR(r.as_time_uncompressed_s, 40 / 12.5e6 + 7005008.0 * 2 / 12.5e6, 1e-9);
  CHECK_EQ(r.io_pins.size(), size_t(2));
  CHECK(r.usage[0].total.alms > 0);
  Cv5Config c = base();
  c.msel = 0x13;
  c.as_width = 1;
  r = check(c);
  CHECK(r.ok());
  CHECK_NEAR(r.por_delay_s, 0.3, 1e-12);
  CHECK_NEAR(r.as_time_uncompressed_s, 40 / 12.5e6 + 7005008.0 * 8 / 12.5e6, 1e-9);
}

TEST(resource_conversion) {
  Usage u;
  CHECK(estimate("ip_avalon_uart", {}, u));
  CHECK_EQ(u.alms, 76u);                                  // 200 LE / 2.65
  CHECK(estimate("ip_scratch_ram", {{"size_bytes", "65536"}}, u));
  CHECK_EQ(u.m10k, 64u);
  CHECK(estimate("ip_fft", {{"res_alm", "4000"}, {"res_m10k", "40"}, {"res_dsp", "24"}}, u));
  CHECK_EQ(u.alms, 4000u);
  CHECK_EQ(u.dsp, 24u);
  CHECK(estimate("ip_fir", {{"res_le", "1000"}, {"res_mult", "9"}}, u));   // MAX 10 style overrides convert
  CHECK_EQ(u.alms, 378u);
  CHECK_EQ(u.dsp, 5u);
  CHECK(!estimate("ip_unknown", {}, u));
}

TEST(check_refuses) {
  Cv5Config c = base();
  for (int i = 0; i < 6; ++i)   // 6 x 128 M10K > 686
    c.images[0].blocks.push_back({"ram" + std::to_string(i), "ip_scratch_ram", 0x10000ull * (i + 1), {{"size_bytes", "131072"}}, -1});
  c.addr_space = 0x100000;
  CheckReport r = check(c);
  CHECK(has(r.errors, "M10K blocks 768 > 5CEA7"));
  c = base();
  c.images[0].blocks.push_back({"ufm", "ip_max10_onchip_flash", 0x8000, {}, -1});
  CHECK(has(check(c).errors, "MAX 10 hard block"));
  c = base();
  c.msel = 0x1F;
  CHECK(has(check(c).errors, "not a valid configuration scheme"));
  c = base();
  c.msel = 0x10;
  r = check(c);
  CHECK(r.ok() && has(r.warnings, "only over JTAG"));
  c = base();
  c.as_width = 2;
  CHECK(has(check(c).errors, "as_width"));
  c = base();
  c.images[0].blocks.push_back({"pio", "ip_avalon_pio", 0x200, {{"width", "32"}}, -1});
  for (int i = 0; i < 32; ++i) c.images[0].pins.push_back({"P" + std::to_string(i), "pio", "d" + std::to_string(i)});
  Cv5Config big = c;
  CHECK(check(c).ok());
  // 8 images with 32 distinct pins each = 256 pins > 240 on U19
  big.images.resize(8, big.images[0]);
  for (int im = 1; im < 8; ++im)
    for (int i = 0; i < 32; ++i) big.images[im].pins[2 + i].pin = "Q" + std::to_string(im) + "_" + std::to_string(i);
  CHECK(has(check(big).errors, "package U19 of 5CEA7 has 240"));
  c = base();
  c.plls = {{"pll1", {100e6}, 1e-3}};
  c.fabric_clock = "pll1.c0";
  r = check(c);
  CHECK(r.ok());
  CHECK_NEAR(r.fabric_ratio, 2.0, 1e-12);
  c.plls[0].out_hz = {600e6};
  CHECK(has(check(c).errors, "outside (0, 550 MHz]"));
  c = base();
  c.plls.assign(8, PllReq{});
  for (int i = 0; i < 8; ++i) { c.plls[i].id = "p" + std::to_string(i); c.plls[i].out_hz = {50e6}; }
  CHECK(has(check(c).errors, "8 PLLs"));
  c = base();
  c.images.resize(17);
  CHECK(has(check(c).errors, "1..16 project images"));
  c = base();
  c.part = "10M16SAU169C8G";
  CHECK(has(check(c).errors, "not a Cyclone V ordering code"));
}

TEST(bitstream_roundtrip) {
  auto f = make_bitstream("5CEA7", 2, 0x12345678u, false, 0.5, "motor_ctrl");
  CHECK_EQ(f.size(), size_t(7005008));
  BitstreamInfo i;
  std::string why;
  CHECK(verify_bitstream(f, i, &why));
  CHECK_EQ(i.image, 2u);
  CHECK_EQ(i.usercode, 0x12345678u);
  CHECK_EQ(i.idcode, 0x02B130DDu);
  CHECK(!i.compressed);
  CHECK(i.design == std::string("motor_ctrl"));
  auto g = make_bitstream("5CEA7", 0, 0xFFFFFFFFu, true, 0.5);
  CHECK_EQ(g.size(), size_t(3502504));
  CHECK(verify_bitstream(g, i, &why) && i.compressed);
  g[100000] ^= 0x10;
  CHECK(!verify_bitstream(g, i, &why));
  CHECK(why == std::string("CRC error"));
  g.resize(1000);
  CHECK(!verify_bitstream(g, i, &why));
  CHECK(why.find("truncated") == 0);
  std::vector<uint8_t> erased(64, 0xFF);
  CHECK(!parse_header(erased.data(), erased.size(), i, &why));
  CHECK(why.find("magic") != std::string::npos);
  // payload pattern is fixed (other tools may write the same file)
  CHECK_EQ(f[64], 0x5A);
  CHECK_EQ(f[65], uint8_t(0x5A + 167));
  CHECK_EQ(crc32_ieee(reinterpret_cast<const uint8_t*>("123456789"), 9), 0xCBF43926u);
}

struct FakeDev : JtagTap::Device {
  uint32_t uc = 0xA5A5F00Du, status = 0x55;
  std::vector<uint16_t> irs;
  std::vector<uint8_t> prog;
  unsigned idle_startup = 0, idle_pulse = 0, resets = 0;
  uint32_t jtag_usercode() override { return uc; }
  uint32_t jtag_status() override { return status; }
  void jtag_instruction(uint16_t ir) override { irs.push_back(ir); }
  void jtag_idle(uint16_t ir) override {
    if (ir == jtag::STARTUP) ++idle_startup;
    if (ir == jtag::PULSE_NCONFIG) ++idle_pulse;
  }
  void jtag_program_byte(uint8_t b) override { prog.push_back(b); }
  void jtag_reset() override { ++resets; }
};

static std::vector<uint8_t> run(JtagTap& t, const JtagSeq& s) {
  std::vector<bool> tdo;
  for (size_t i = 0; i < s.size(); ++i) tdo.push_back(t.clock(s.tms[i], s.tdi[i]));
  return JtagSeq::pack(tdo);
}

TEST(jtag_idcode_and_ir_capture) {
  FakeDev dev;
  JtagTap t(0x02B130DDu, &dev);
  JtagSeq s;
  s.reset();
  const size_t a = s.dr(0, 32);              // IDCODE selected by Test-Logic-Reset
  const size_t b = s.ir(jtag::IDCODE);
  const size_t c = s.dr(0, 32);
  auto tdo = run(t, s);
  CHECK_EQ(JtagSeq::take(tdo, a, 32), 0x02B130DDull);
  CHECK_EQ(JtagSeq::take(tdo, b, 10), uint64_t(jtag::kIrCapture));
  CHECK_EQ(JtagSeq::take(tdo, c, 32), 0x02B130DDull);
  CHECK(t.state() == TapState::RunTestIdle);
  CHECK(dev.irs.size() == 1 && dev.irs[0] == jtag::IDCODE);
}

TEST(jtag_bypass_usercode_status) {
  FakeDev dev;
  JtagTap t(0x02B130DDu, &dev);
  JtagSeq s;
  s.reset();
  s.ir(jtag::BYPASS);
  const size_t a = s.dr(0b1011, 4);          // 1-bit register: TDO = 0 then TDI delayed by one
  s.ir(jtag::USERCODE);
  const size_t u = s.dr(0, 32);
  s.ir(jtag::CHECK_STATUS);
  const size_t st = s.dr(0, 32);
  s.ir(0x2D0);                                // not modelled -> bypass
  const size_t x = s.dr(0b1, 2);
  auto tdo = run(t, s);
  CHECK_EQ(JtagSeq::take(tdo, a, 4), uint64_t(0b0110));
  CHECK_EQ(JtagSeq::take(tdo, u, 32), uint64_t(0xA5A5F00Du));
  CHECK_EQ(JtagSeq::take(tdo, st, 32), uint64_t(0x55));
  CHECK_EQ(JtagSeq::take(tdo, x, 2), uint64_t(0b10));
  CHECK(!t.supported(0x2D0));
}

TEST(jtag_program_startup_pulse) {
  FakeDev dev;
  JtagTap t(0x02B130DDu, &dev);
  JtagSeq s;
  s.reset();
  s.ir(jtag::PROGRAM);
  const uint8_t data[3] = {0x44, 0x54, 0xC3};
  s.dr_bytes(data, 3);
  s.ir(jtag::STARTUP);
  s.idle(4);
  s.ir(jtag::PULSE_NCONFIG);
  s.idle(2);
  for (int i = 0; i < 5; ++i) s.clk(true);   // Test-Logic-Reset from Run-Test/Idle
  run(t, s);
  CHECK(dev.prog == std::vector<uint8_t>(data, data + 3));
  CHECK(dev.idle_startup >= 4);
  CHECK(dev.idle_pulse >= 2);
  CHECK(t.state() == TapState::TestLogicReset);
  CHECK_EQ(t.ir(), uint16_t(jtag::IDCODE));
  CHECK(dev.resets >= 1);
}

TEST(tap_state_machine) {
  // From every state five TMS=1 clocks reach Test-Logic-Reset.
  for (unsigned st = 0; st < 16; ++st) {
    TapState s = static_cast<TapState>(st);
    for (int i = 0; i < 5; ++i) s = tap_next(s, true);
    CHECK(s == TapState::TestLogicReset);
  }
  CHECK(tap_next(TapState::Exit2DR, false) == TapState::ShiftDR);
  CHECK(tap_next(TapState::UpdateIR, true) == TapState::SelectDR);
}

int main() { return mt::run_all(); }
