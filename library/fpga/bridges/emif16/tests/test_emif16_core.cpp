// SPDX-License-Identifier: Apache-2.0
// Core (plain C++) tests of the EMIF16 bridge: address/data mapping, splitting, byte
// enables, timing (setup/strobe/hold, turnaround, extended wait, timeout), errors.
#include <cstring>
#include <map>
#include <stdexcept>
#include <vector>

#include "dt/fpga/bridges/emif16/emif16_core.hpp"
#include "mini_test.hpp"

using namespace dt::fpga;
using namespace dt::fpga::emif16;

namespace {
// Fake FPGA: 16-bit words keyed by FPGA address, records every cycle.
struct FakeFpga {
  std::map<uint64_t, uint16_t> mem;
  std::vector<FpgaCycle> log;
  double latency_s = 0.0;
  bool fail = false;
  FpgaPort port() {
    return [this](FpgaCycle& c) {
      c.latency_s = latency_s;
      log.push_back(c);
      if (fail) return Status::FpgaError;
      uint16_t& w = mem[c.addr];
      if (c.write) {
        uint16_t m = static_cast<uint16_t>(((c.be & 1) ? 0x00FF : 0) | ((c.be & 2) ? 0xFF00 : 0));
        w = static_cast<uint16_t>((w & ~m) | (c.data & m));
      } else {
        c.data = w;
      }
      return Status::Ok;
    };
  }
};
// Fast timing: read 2+5+1 = 8, write 1+3+2 = 6, turnaround 2 EMxCLK cycles.
uint32_t fast_cr(bool ew = false) {
  emif::AsyncCsConfig c;
  c.asize = emif::DataWidth::Bits16;
  c.r_setup = 1; c.r_strobe = 4; c.r_hold = 0;
  c.w_setup = 0; c.w_strobe = 2; c.w_hold = 1;
  c.ta = 1; c.ew = ew;
  return c.encode();
}
Config fast_cfg() { Config c; c.cs_cr = fast_cr(); return c; }
uint8_t* u8(void* p) { return static_cast<uint8_t*>(p); }
}  // namespace

TEST(cs_cr_encode_decode_roundtrip) {
  const uint32_t cr = fast_cr(true) | emif::CR_SS;
  const auto c = emif::AsyncCsConfig::decode(cr);
  CHECK_EQ(c.encode(), cr);
  CHECK_EQ(c.read_cycles(), 8u);
  CHECK_EQ(c.write_cycles(), 6u);
  CHECK_EQ(c.turnaround_cycles(), 2u);
  CHECK(c.ew); CHECK(c.ss);
  // Reset value: every timing at maximum, 16-bit (assumption E-3).
  const auto r = emif::AsyncCsConfig::decode(emif::kCsCrReset);
  CHECK(r.asize == emif::DataWidth::Bits16);
  CHECK_EQ(r.read_cycles(), 16u + 64u + 8u);
  CHECK_EQ(r.write_cycles(), 16u + 64u + 8u);
  CHECK(!r.ew); CHECK(!r.ss);
  CHECK_EQ(emif::WaitConfig::decode(emif::kWccrReset).timeout_cycles(), (0x80u + 1) * 16);
  CHECK(emif::WaitConfig::decode(emif::WCCR_WP0).wp_high);
}

TEST(cs_windows) {
  CHECK_EQ(emif::cs_window(1, 2).base_word, 0x100000u);
  CHECK_EQ(emif::cs_window(1, 3).base_word, 0x300000u);
  CHECK_EQ(emif::cs_window(1, 4).base_word, 0x380000u);
  CHECK_EQ(emif::cs_window(2, 2).base_word, 0x2000u);
  CHECK_EQ(emif::cs_window(2, 3).size_words, 0u);
  bool threw = false;
  try { Config c; c.emif = 2; c.cs = 3; Core core(c); } catch (const std::invalid_argument&) { threw = true; }
  CHECK(threw);
}

TEST(write_read_16bit_mapping) {
  Config cfg = fast_cfg();
  cfg.fpga_base = 0x1000;
  Core core(cfg);
  FakeFpga f;
  uint16_t v = 0xBEEF;
  auto r = core.access(true, 0x20, u8(&v), 2, nullptr, 0, 100e6, f.port());  // byte offset 0x20 = word 0x10
  CHECK(r.status == Status::Ok);
  CHECK_EQ(r.bus_cycles, 1u);
  CHECK_EQ(r.emif_cycles, 6u);
  CHECK_EQ(f.log.back().addr, 0x1000u + 0x10 * 2);
  CHECK_EQ(f.log.back().data, 0xBEEFu);
  CHECK_EQ(f.log.back().be, 3u);
  uint16_t rd = 0;
  r = core.access(false, 0x20, u8(&rd), 2, nullptr, 0, 100e6, f.port());
  CHECK_EQ(rd, 0xBEEFu);
  CHECK_EQ(r.emif_cycles, 8u + 2u);  // read after write: + turnaround
}

TEST(split_32bit_low_first_and_high_first) {
  for (int order = 0; order < 2; ++order) {
    Config cfg = fast_cfg();
    cfg.split_order = order ? Config::SplitOrder::HighFirst : Config::SplitOrder::LowFirst;
    Core core(cfg);
    FakeFpga f;
    uint32_t v = 0x12345678;
    auto r = core.access(true, 0x8, u8(&v), 4, nullptr, 0, 100e6, f.port());
    CHECK_EQ(r.bus_cycles, 2u);
    CHECK_EQ(r.emif_cycles, 12u);
    CHECK_EQ(f.mem[0x8], 0x5678u);   // low half at the lower word address (C28x)
    CHECK_EQ(f.mem[0xA], 0x1234u);
    CHECK_EQ(f.log[0].addr, order ? 0xAu : 0x8u);
    uint32_t rd = 0;
    core.access(false, 0x8, u8(&rd), 4, nullptr, 0, 100e6, f.port());
    CHECK_EQ(rd, 0x12345678u);
  }
}

TEST(word_swap_32bit) {
  Config cfg = fast_cfg();
  cfg.word_swap = true;
  Core core(cfg);
  FakeFpga f;
  uint32_t v = 0x12345678;
  core.access(true, 0x8, u8(&v), 4, nullptr, 0, 100e6, f.port());
  CHECK_EQ(f.mem[0x8], 0x1234u);
  CHECK_EQ(f.mem[0xA], 0x5678u);
  uint32_t rd = 0;
  core.access(false, 0x8, u8(&rd), 4, nullptr, 0, 100e6, f.port());
  CHECK_EQ(rd, 0x12345678u);
}

TEST(byte_access_and_byte_enables) {
  Core core(fast_cfg());
  FakeFpga f;
  f.mem[0x10] = 0x1122;
  uint8_t b = 0xAB;
  core.access(true, 0x11, &b, 1, nullptr, 0, 100e6, f.port());  // upper byte of word 8
  CHECK_EQ(f.log.back().be, 2u);
  CHECK_EQ(f.mem[0x10], 0xAB22u);
  uint8_t rb = 0;
  core.access(false, 0x10, &rb, 1, nullptr, 0, 100e6, f.port());
  CHECK_EQ(rb, 0x22u);
  // TLM byte enables on a 32-bit write: only bytes 0 and 3.
  f.mem[0x20] = 0; f.mem[0x22] = 0;
  uint32_t v = 0xA1B2C3D4;
  uint8_t be[4] = {0xFF, 0, 0, 0xFF};
  auto r = core.access(true, 0x20, u8(&v), 4, be, 4, 100e6, f.port());
  CHECK_EQ(r.bus_cycles, 2u);
  CHECK_EQ(f.mem[0x20], 0x00D4u);
  CHECK_EQ(f.mem[0x22], 0xA100u);
  // No byte enabled in a half: that half issues no bus cycle.
  uint8_t be2[4] = {0, 0, 0xFF, 0xFF};
  f.log.clear();
  r = core.access(true, 0x20, u8(&v), 4, be2, 4, 100e6, f.port());
  CHECK_EQ(r.bus_cycles, 1u);
  CHECK_EQ(f.log.size(), 1u);
}

TEST(swap_bytes) {
  Config cfg = fast_cfg();
  cfg.swap_bytes = true;
  Core core(cfg);
  FakeFpga f;
  uint16_t v = 0xBEEF;
  core.access(true, 0, u8(&v), 2, nullptr, 0, 100e6, f.port());
  CHECK_EQ(f.mem[0], 0xEFBEu);
  uint8_t b = 0x55;
  core.access(true, 1, &b, 1, nullptr, 0, 100e6, f.port());  // CPU upper byte -> FPGA lower lane
  CHECK_EQ(f.log.back().be, 1u);
  CHECK_EQ(f.mem[0], 0xEF55u);
  uint16_t rd = 0;
  core.access(false, 0, u8(&rd), 2, nullptr, 0, 100e6, f.port());
  CHECK_EQ(rd, 0x55EFu);
}

TEST(addr_shift_and_alias) {
  Config cfg = fast_cfg();
  cfg.emif = 2; cfg.cs = 2;      // 4K words, 13 ext address bits
  cfg.addr_shift = 0;            // word-indexed FPGA map
  cfg.ext_addr_bits = 4;         // FPGA decodes only 4 address lines: alias every 16 words
  Core core(cfg);
  FakeFpga f;
  uint16_t v = 1;
  core.access(true, 0x24 * 2, u8(&v), 2, nullptr, 0, 100e6, f.port());  // word 0x24 -> 0x4
  CHECK_EQ(f.log.back().addr, 0x4u);
  CHECK_EQ(core.window_size_cpu_units(), 0x2000u);
}

TEST(word16_cpu_addressing) {
  Config cfg = fast_cfg();
  cfg.cpu_addressing = Config::CpuAddressing::Word16;
  Core core(cfg);
  FakeFpga f;
  uint32_t v = 0xCAFEF00D;
  core.access(true, 0x7FE, u8(&v), 4, nullptr, 0, 100e6, f.port());  // word offset
  CHECK_EQ(f.mem[0xFFC], 0xF00Du);
  CHECK_EQ(f.mem[0xFFE], 0xCAFEu);
  CHECK_EQ(core.window_size_cpu_units(), 0x200000u);
}

TEST(window_and_alignment_errors) {
  Config cfg = fast_cfg();
  cfg.window_words = 0x100;
  Core core(cfg);
  FakeFpga f;
  uint32_t v = 0;
  CHECK(core.access(true, 0x1FE, u8(&v), 4, nullptr, 0, 100e6, f.port()).status == Status::AddressError);
  CHECK(core.access(true, 0x1, u8(&v), 2, nullptr, 0, 100e6, f.port()).status == Status::BurstError);
  CHECK(core.access(true, 0x0, u8(&v), 3, nullptr, 0, 100e6, f.port()).status == Status::BurstError);
  CHECK(f.log.empty());
}

TEST(turnaround_only_on_direction_change) {
  Core core(fast_cfg());
  FakeFpga f;
  uint16_t v = 0;
  CHECK_EQ(core.access(false, 0, u8(&v), 2, nullptr, 0, 100e6, f.port()).emif_cycles, 8u);
  CHECK_EQ(core.access(false, 0, u8(&v), 2, nullptr, 0, 100e6, f.port()).emif_cycles, 8u);
  CHECK_EQ(core.access(true, 0, u8(&v), 2, nullptr, 0, 100e6, f.port()).emif_cycles, 6u + 2u);
  CHECK_EQ(core.access(true, 0, u8(&v), 2, nullptr, 0, 100e6, f.port()).emif_cycles, 6u);
  core.reset();
  CHECK_EQ(core.access(false, 0, u8(&v), 2, nullptr, 0, 100e6, f.port()).emif_cycles, 8u);
  CHECK_EQ(core.stats().reads, 1u);
}

TEST(extended_wait_and_timeout) {
  Config cfg = fast_cfg();
  cfg.cs_cr = fast_cr(true);
  cfg.wccr = 0;            // MAX_EXT_WAIT = 0 -> timeout after 16 cycles
  cfg.fpga_wait_cycles = 3;
  Core core(cfg);
  FakeFpga f;
  f.mem[0] = 0x1234;
  uint16_t rd = 0;
  auto r = core.access(false, 0, u8(&rd), 2, nullptr, 0, 100e6, f.port());
  CHECK_EQ(r.emif_cycles, 8u + 3u);
  CHECK(!r.timeout);
  CHECK_EQ(rd, 0x1234u);
  // FPGA latency 250 ns at 100 MHz = 25 cycles (+3 fixed) > 16 -> timeout.
  f.latency_s = 250e-9;
  r = core.access(false, 0, u8(&rd), 2, nullptr, 0, 100e6, f.port());
  CHECK(r.timeout);
  CHECK_EQ(r.emif_cycles, 8u + 16u);
  CHECK_EQ(rd, 0xFFFFu);  // float value
  CHECK_EQ(core.stats().timeouts, 1u);
  // Same latency with EW = 0: no extension, but a timing violation is reported.
  Config c2 = fast_cfg();
  Core core2(c2);
  r = core2.access(false, 0, u8(&rd), 2, nullptr, 0, 100e6, f.port());
  CHECK(r.timing_violation);
  CHECK_EQ(r.emif_cycles, 8u);
  CHECK_EQ(rd, 0x1234u);
}

TEST(fpga_error_float_or_propagate) {
  Config cfg = fast_cfg();
  cfg.float_value = 0xDEAD;
  Core core(cfg);
  FakeFpga f;
  f.fail = true;
  uint16_t rd = 0;
  auto r = core.access(false, 0, u8(&rd), 2, nullptr, 0, 100e6, f.port());
  CHECK(r.status == Status::Ok);
  CHECK(r.fpga_error);
  CHECK_EQ(rd, 0xDEADu);
  cfg.on_fpga_error = Config::OnFpgaError::Propagate;
  Core core2(cfg);
  r = core2.access(false, 0, u8(&rd), 2, nullptr, 0, 100e6, f.port());
  CHECK(r.status == Status::FpgaError);
}

TEST(width_mismatch_flag) {
  Config cfg = fast_cfg();
  auto c = emif::AsyncCsConfig::decode(cfg.cs_cr);
  c.asize = emif::DataWidth::Bits32;
  cfg.cs_cr = c.encode();
  Core core(cfg);
  FakeFpga f;
  uint16_t v = 0;
  CHECK(core.access(false, 0, u8(&v), 2, nullptr, 0, 100e6, f.port()).width_mismatch);
}

TEST(parse_helpers) {
  CHECK(parse_cpu_addressing("word16") == Config::CpuAddressing::Word16);
  CHECK(parse_split_order("high_first") == Config::SplitOrder::HighFirst);
  CHECK(parse_on_fpga_error("propagate") == Config::OnFpgaError::Propagate);
  bool threw = false;
  try { parse_split_order("x"); } catch (const std::invalid_argument&) { threw = true; }
  CHECK(threw);
}

TEST(config_from_board_params) {
  // Architecture doc example: { base: 0x100000, width: 16 } -> EMIF1 CS2.
  double hz = 0;
  Config c = config_from_params({{"base", "0x100000"}, {"width", "16"}}, &hz);
  CHECK_EQ(c.emif, 1u);
  CHECK_EQ(c.cs, 2u);
  CHECK_NEAR(hz, 100e6, 1);
  c = config_from_params({{"emif", "2"}, {"base", "0x2000"}, {"split_order", "high_first"}, {"emif_clk_hz", "5e7"}}, &hz);
  CHECK_EQ(c.emif, 2u);
  CHECK(c.split_order == Config::SplitOrder::HighFirst);
  CHECK_NEAR(hz, 50e6, 1);
  c = config_from_params({{"base", "0x380000"}, {"cs_cr", "0x0"}});
  CHECK_EQ(c.cs, 4u);
  CHECK_EQ(c.cs_cr, 0u);
  auto bad = [](std::map<std::string, std::string> p) {
    try { config_from_params(p); } catch (const std::invalid_argument& e) { std::printf("  expected: %s\n", e.what()); return true; }
    return false;
  };
  CHECK(bad({{"width", "32"}}));
  CHECK(bad({{"base", "0x123456"}}));
  CHECK(bad({{"base", "0x100000"}, {"cs", "3"}}));
  CHECK(bad({{"colour", "red"}}));
  CHECK(bad({{"addr_shift", "9"}}));
  CHECK(bad({{"emif", "2"}, {"cs", "4"}}));
}

int main() { return mt::run_all(); }
