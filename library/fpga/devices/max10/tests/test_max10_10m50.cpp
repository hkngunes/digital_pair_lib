// SPDX-License-Identifier: Apache-2.0
// MAX 10 10M50 core tests (no SystemC): device data from 10m50/device.yaml, part numbers,
// flash map with 64 Kb pages, per-package ADC blocks/channels, and a configuration that fits
// the 10M50 but not the 10M16.
#include <stdexcept>
#include <string>

#include "dt/fpga/max10/config.hpp"
#include "mini_test.hpp"

using namespace dt::fpga::max10;

static bool has(const std::vector<std::string>& v, const std::string& part) {
  for (auto& s : v)
    if (s.find(part) != std::string::npos) return true;
  return false;
}
static bool throws_part(const char* p) {
  try { decode_part(p); } catch (const std::invalid_argument&) { return true; }
  return false;
}

TEST(device_10m50_data) {
  const DeviceInfo* d = DeviceRegistry::instance().find("10M50");
  CHECK(d != nullptr);
  if (!d) return;
  CHECK_EQ(d->les, 49760u);
  CHECK_EQ(d->m9k_blocks, 182u);         // 1638 Kb / 9 Kb
  CHECK_EQ(d->mult18, 144u);
  CHECK_EQ(d->plls, 4u);
  CHECK_EQ(d->gpio_max, 500u);
  CHECK_EQ(d->adc_blocks, 2u);
  CHECK_EQ(d->config_images, 2u);
  CHECK_EQ(d->flash.page_bytes, 8192u);  // 64 Kb
  CHECK_NEAR(d->cfg_ms_max, 6.9, 1e-12);
  CHECK_NEAR(d->cfg_meminit_ms_max, 9.8, 1e-12);
  CHECK_EQ(d->packages.size(), size_t(5));
  CHECK_EQ(d->packages.at("E144").gpio, 101u);
  CHECK_EQ(d->packages.at("F484").gpio, 360u);
  CHECK_EQ(d->packages.at("F672").gpio, 500u);
  CHECK_EQ(d->packages.at("B610").gpio, 485u);
  // UFM UG: configuration memory 10752 Kb = CFM0+CFM1+CFM2, max UFM 5888 Kb.
  CHECK_EQ((d->flash.cfm0_pages + d->flash.cfm1_pages + d->flash.cfm2_pages) * 64u, 10752u);
  CHECK_EQ((d->flash.ufm0_pages + d->flash.ufm1_pages + d->flash.cfm1_pages + d->flash.cfm2_pages) * 64u, 5888u);
  // Both devices registered from their device.yaml files.
  CHECK(DeviceRegistry::instance().find("10M16") != nullptr);
}

TEST(part_numbers_10m50) {
  PartInfo p = decode_part("10M50DAF484C7G");    // DE10-Lite
  CHECK(!p.single_supply);
  CHECK(p.analog());
  CHECK(p.package->code == "F484");
  CHECK_EQ(p.adc_blocks, 2u);
  CHECK_EQ(p.adc_dual_function_per_block(), 8u);
  PartInfo e = decode_part("10M50SAE144C8G");
  CHECK_EQ(e.adc_blocks, 1u);                    // ADC UG: E144 has one ADC block, 8 dual-function pins
  CHECK_EQ(e.adc_dual_function_per_block(), 8u);
  PartInfo bs = decode_part("10M50SAB610I7");
  PartInfo bd = decode_part("10M50DAB610I7");
  CHECK_EQ(bs.adc_blocks, 1u);                   // B610 single supply: 1 + 8
  CHECK_EQ(bd.adc_blocks, 2u);                   // B610 dual supply: 2 + 16
  CHECK_EQ(bd.adc_dual_function_per_block(), 8u);
  CHECK(throws_part("10M50SAU169C8G"));          // U169 is not a 10M50 package
  CHECK(throws_part("10M50SAF484C8G"));          // F484 is dual supply only
  CHECK(throws_part("10M50DAE144C8G"));          // E144 is single supply only
  // Unchanged for the 10M16: one ADC, 16 dual-function inputs on F484, 8 on U169.
  CHECK_EQ(decode_part("10M16DAF484C8G").adc_dual_function_per_block(), 16u);
  CHECK_EQ(decode_part("10M16SAU169C8G").adc_dual_function_per_block(), 8u);
}

TEST(flash_map_10m50) {
  const DeviceInfo& d = *DeviceRegistry::instance().find("10M50");
  auto s = flash_sectors(d, ConfigMode::SingleCompressed);
  CHECK_EQ(s.size(), size_t(5));
  CHECK_EQ(s[1].start, 0x8000ull);     // UFM0 (UFM1 = 4 pages x 8 KiB)
  CHECK_EQ(s[2].start, 0x10000ull);    // CFM2
  CHECK_EQ(s[3].start, 0x70000ull);    // CFM1
  CHECK_EQ(s[4].start, 0xB8000ull);    // CFM0
  CHECK_EQ(s[4].start + s[4].size, 0x160000ull);
  CHECK_EQ(ufm_bytes(s), 0xB8000ull);                                                    // 5888 Kb = 736 KiB
  CHECK_EQ(ufm_bytes(flash_sectors(d, ConfigMode::SingleUncompressed)), 0x70000ull);      // 448 KiB
  CHECK_EQ(ufm_bytes(flash_sectors(d, ConfigMode::SingleCompressedMemInit)), 0x70000ull);
  CHECK_EQ(ufm_bytes(flash_sectors(d, ConfigMode::DualCompressed)), 0x10000ull);          // 64 KiB
  CHECK_EQ(ufm_bytes(flash_sectors(d, ConfigMode::SingleCompressed, true)), 0x0ull);
}

// A DSP-style image: an FFT project block (estimate from a Quartus report via res_*), a 64 KiB
// buffer, both ADCs. Fits the 10M50 (LE 21K/49.7K, M9K 160/182, mult 64/144), not the 10M16.
static Max10Config dsp_cfg(const char* part) {
  Max10Config c;
  c.part = part;
  c.addr_space = 0x40000;
  c.images[0].blocks = {
      {"regs", "ip_regbank", 0x00000, {}, 0},
      {"fft", "ip_fft", 0x10000, {{"res_le", "20000"}, {"res_m9k", "80"}, {"res_mult", "64"}}, 1},
      {"buf", "ip_scratch_ram", 0x20000, {{"size_bytes", "0x10000"}}, -1},
      {"seq1", "ip_max10_adc_sequencer", 0x00100, {{"adc", "0"}, {"slots", "0,1,8,17"}, {"sample_store", "st1"}}, -1},
      {"st1", "ip_max10_adc_sample_store", 0x00200, {}, 2},
      {"seq2", "ip_max10_adc_sequencer", 0x00400, {{"adc", "1"}, {"slots", "0,1,8"}, {"sample_store", "st2"}}, -1},
      {"st2", "ip_max10_adc_sample_store", 0x00600, {}, 3}};
  c.irq_count = 4;
  return c;
}

TEST(fits_10m50_not_10m16) {
  CheckReport r = check(dsp_cfg("10M50DAF484C7G"));
  if (!r.ok()) std::printf("%s", r.text().c_str());
  CHECK(r.ok());
  CHECK_EQ(r.usage[0].total.m9k, 80u + 64u + 2u);
  CHECK_EQ(r.usage[0].total.mult, 64u);
  CHECK_NEAR(r.config_time_s, 6.9e-3, 1e-12);
  CHECK_EQ(r.ufm_bytes, 0xB8000ull);
  CheckReport q = check(dsp_cfg("10M16DAF484C7G"));
  CHECK(!q.ok());
  CHECK(has(q.errors, "logic elements"));
  CHECK(has(q.errors, "M9K blocks 146 > 10M16"));
  CHECK(has(q.errors, "18x18 multipliers 64 > 10M16"));
  CHECK(has(q.errors, "adc 1 does not exist; 10M16 package F484 (D) has 1 ADC block(s)"));
}

TEST(refuses_over_10m50) {
  Max10Config c = dsp_cfg("10M50DAF484C7G");
  c.images[0].blocks[1].params["res_le"] = "50000";          // > 49760
  c.images[0].blocks[1].params["res_mult"] = "150";          // > 144
  c.images[0].blocks[2].params["size_bytes"] = "0x20000";    // 128 M9K + 80 + 2 > 182
  CheckReport r = check(c);
  CHECK(has(r.errors, "logic elements"));
  CHECK(has(r.errors, "M9K blocks 210 > 10M50 (10M50DAF484C7G) limit 182"));
  CHECK(has(r.errors, "18x18 multipliers 150 > 10M50"));
}

TEST(adc_per_package_10m50) {
  Max10Config c = dsp_cfg("10M50DAF484C7G");
  c.images[0].blocks[5].params["slots"] = "0,9";              // ADC2 has ADCIN 1..8 only
  CHECK(has(check(c).errors, "adc 1 channel 9 not available on 10M50DAF484C7G; ADC2 has 0 (ANAIN), 1..8 (ADCIN)"));
  c.images[0].blocks[5].params["slots"] = "17";               // temperature sensor is on ADC1 (M-18)
  CHECK(has(check(c).errors, "adc 1 channel 17 not available"));
  c = dsp_cfg("10M50SAE144C8G");                               // E144: one ADC
  CHECK(has(check(c).errors, "adc 1 does not exist; 10M50 package E144 (S) has 1 ADC block(s)"));
  c = dsp_cfg("10M50DAB610C8G");
  CHECK(check(c).ok());
  c.part = "10M50SAB610C8G";                                   // B610 single supply: one ADC
  CHECK(has(check(c).errors, "package B610 (S) has 1 ADC block(s)"));
  c = dsp_cfg("10M50DFF484C7G");                               // flash part, no analog
  CHECK(has(check(c).errors, "not an analog (A) part"));
}

TEST(pins_10m50) {
  Max10Config c;
  c.part = "10M50DAF672C7G";
  c.images[0].blocks = {{"pio", "ip_avalon_pio", 0x0, {{"width", "32"}}, -1}};
  for (int k = 0; k < 15; ++k) c.images[0].blocks.push_back({"p" + std::to_string(k), "ip_avalon_pio", 0x100 + 0x20ull * k, {{"width", "32"}}, -1});
  for (int b = 0; b < 16; ++b)
    for (int k = 0; k < 31; ++k) {
      const std::string id = b == 0 ? "pio" : "p" + std::to_string(b - 1);
      c.images[0].pins.push_back({"P" + std::to_string(b) + "_" + std::to_string(k), id, "d" + std::to_string(k)});
    }
  CheckReport r = check(c);                                    // 496 pins <= 500 on F672
  if (!r.ok()) std::printf("%s", r.text().c_str());
  CHECK(r.ok());
  c.part = "10M50DAF484C7G";                                   // 496 > 360
  CHECK(has(check(c).errors, "496 user I/O pins assigned, package F484 of 10M50 has 360"));
  c.part = "10M16DAF484C7G";                                   // 496 > 320
  CHECK(has(check(c).errors, "package F484 of 10M16 has 320"));
}

int main() { return mt::run_all(); }
