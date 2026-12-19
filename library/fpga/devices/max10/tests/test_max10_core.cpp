// SPDX-License-Identifier: Apache-2.0
// MAX 10 family core tests (no SystemC): device data, part numbers, flash map, PLL solver,
// resource checker.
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

TEST(device_10m16_data) {
  const DeviceInfo* d = DeviceRegistry::instance().find("10M16");
  CHECK(d != nullptr);
  if (!d) return;
  CHECK_EQ(d->les, 15840u);
  CHECK_EQ(d->m9k_blocks, 61u);
  CHECK_EQ(d->mult18, 45u);
  CHECK_EQ(d->plls, 4u);
  CHECK_EQ(d->adc_blocks, 1u);
  CHECK_EQ(d->config_images, 2u);
  CHECK_EQ(d->flash.page_bytes, 4096u);
  CHECK_EQ(d->packages.at("U169").gpio, 130u);
  CHECK_EQ(d->packages.at("F484").gpio, 320u);
  // UFM UG: total configuration memory 4224 Kb = CFM0+CFM1+CFM2, max UFM 2368 Kb.
  CHECK_EQ((d->flash.cfm0_pages + d->flash.cfm1_pages + d->flash.cfm2_pages) * 32u, 4224u);
  CHECK_EQ((d->flash.ufm0_pages + d->flash.ufm1_pages + d->flash.cfm1_pages + d->flash.cfm2_pages) * 32u, 2368u);
}

TEST(part_numbers) {
  PartInfo p = decode_part("10M16SAU169C8G");
  CHECK(p.single_supply);
  CHECK(p.analog());
  CHECK(p.has_flash_features());
  CHECK(p.package->code == "U169");
  CHECK_EQ(p.temperature, 'C');
  CHECK_EQ(p.speed, 8u);
  PartInfo q = decode_part("10m16dcf484i7");
  CHECK(!q.single_supply);
  CHECK(q.compact());
  CHECK(!q.analog());
  CHECK(throws_part("10M99SAU169C8G"));   // unknown device
  CHECK(throws_part("10M16SFU169C8G"));   // SF is not an option
  CHECK(throws_part("10M16SAF484C8G"));   // F484 is dual supply only
  CHECK(throws_part("10M16DAE144C8G"));   // E144 is single supply only
  CHECK(throws_part("10M16SAU999C8G"));   // unknown package
  CHECK(throws_part("10M16SAU169X8G"));   // temperature grade
}

TEST(flash_map_10m16) {
  const DeviceInfo& d = *DeviceRegistry::instance().find("10M16");
  auto s = flash_sectors(d, ConfigMode::SingleCompressed);
  CHECK_EQ(s.size(), size_t(5));
  CHECK(s[0].name == "UFM1");
  CHECK_EQ(s[0].start, 0x0ull);
  CHECK_EQ(s[1].start, 0x4000ull);    // UFM0
  CHECK_EQ(s[2].start, 0x8000ull);    // CFM2
  CHECK_EQ(s[3].start, 0x2E000ull);   // CFM1
  CHECK_EQ(s[4].start, 0x4A000ull);   // CFM0
  CHECK_EQ(s[4].start + s[4].size, 0x8C000ull);
  CHECK_EQ(ufm_bytes(s), 0x4A000ull);                                                   // 2368 Kb
  CHECK_EQ(ufm_bytes(flash_sectors(d, ConfigMode::SingleUncompressed)), 0x2E000ull);     // UFM1+UFM0+CFM2
  CHECK_EQ(ufm_bytes(flash_sectors(d, ConfigMode::DualCompressed)), 0x8000ull);          // UFM only
  CHECK_EQ(ufm_bytes(flash_sectors(d, ConfigMode::SingleUncompressedMemInit)), 0x8000ull);
  CHECK_EQ(ufm_bytes(flash_sectors(d, ConfigMode::SingleCompressed, true)), 0x0ull);     // compact: no UFM
  CHECK_EQ(sector_at(s, 0x8000)->id, 3u);
  CHECK(sector_by_id(s, 5)->use == SectorUse::Image0);
}

TEST(pll_solver) {
  PllSolution a = solve_pll(50e6, {100e6, 25e6});
  CHECK(a.ok);
  CHECK_NEAR(a.out_hz[0], 100e6, 1e-3);
  CHECK_NEAR(a.out_hz[1], 25e6, 1e-3);
  CHECK(a.fvco >= 600e6 && a.fvco <= 1300e6);
  PllSolution b = solve_pll(50e6, {33.333e6});
  CHECK(!b.ok);                                  // not exact, tolerance 0
  CHECK(b.error.find("ppm") != std::string::npos);
  CHECK(solve_pll(50e6, {33.333e6}, 50).ok);     // within 50 ppm
  CHECK(!solve_pll(2e6, {100e6}).ok);            // input below 5 MHz
  CHECK(!solve_pll(50e6, {1e6, 2e6, 3e6, 4e6, 5e6, 6e6}).ok);   // 6 outputs
}

static Max10Config base_cfg() {
  Max10Config c;
  c.part = "10M16SAU169C8G";
  c.images[0].blocks = {
      {"regs", "ip_regbank", 0x0000, {}, 0},
      {"uart0", "ip_avalon_uart", 0x0100, {}, 1},
      {"ram", "ip_scratch_ram", 0x1000, {{"size_bytes", "4096"}}, -1},
  };
  c.images[0].pins = {{"PIN_A2", "uart0", "txd"}, {"PIN_B2", "uart0", "rxd"}};
  return c;
}

TEST(check_ok) {
  CheckReport r = check(base_cfg());
  CHECK(r.ok());
  if (!r.ok()) std::printf("%s", r.text().c_str());
  CHECK_EQ(r.usage[0].total.m9k, 4u);
  CHECK_EQ(r.io_pins.size(), size_t(2));
  CHECK_NEAR(r.config_time_s, 3.7e-3, 1e-12);
}

TEST(check_refuses_over_10m16) {
  Max10Config c = base_cfg();
  // 4 + 2 * 32 KiB RAM = 68 M9K > 61
  c.addr_space = 0x20000;
  c.images[0].blocks.push_back({"big1", "ip_scratch_ram", 0x2000, {{"size_bytes", "0x8000"}}, -1});
  c.images[0].blocks.push_back({"big2", "ip_scratch_ram", 0xA000, {{"size_bytes", "0x8000"}}, -1});
  CheckReport r = check(c);
  CHECK(!r.ok());
  CHECK(has(r.errors, "M9K blocks 68 > 10M16 (10M16SAU169C8G) limit 61 (ram 4, big1 32, big2 32)"));
  c = base_cfg();
  c.images[0].blocks.push_back({"fft", "ip_fft", 0x2000, {{"res_le", "16000"}, {"res_mult", "50"}}, 2});
  r = check(c);
  CHECK(has(r.errors, "logic elements"));
  CHECK(has(r.errors, "18x18 multipliers 50 > 10M16"));
  c = base_cfg();
  c.images[0].blocks.push_back({"fft", "ip_fft", 0x2000, {}, -1});   // no estimate
  CHECK(has(check(c).errors, "no resource estimate for type 'ip_fft'"));
  c.unknown_cost = "warn";
  CHECK(check(c).ok());
}

TEST(check_feature_rules) {
  Max10Config c = base_cfg();
  c.images[0].blocks.push_back({"seq", "ip_max10_adc_sequencer", 0x0200, {}, -1});
  CHECK(check(c).ok());
  c.part = "10M16SCU169C8G";                                         // compact: no ADC, no UFM
  c.images[0].blocks.push_back({"ufm", "ip_max10_onchip_flash", 0x10000, {}, -1});
  c.addr_space = 0x100000;
  CheckReport r = check(c);
  CHECK(has(r.errors, "not an analog (A) part"));
  CHECK(has(r.errors, "user flash needs a flash (F) or analog (A) part"));
  c = base_cfg();
  c.images.push_back(ImageConfig{});
  CHECK(has(check(c).errors, "needs config_mode dual_compressed"));
  c.config_mode = "dual_compressed";
  CHECK(check(c).ok());
  c.part = "10M16SCU169C8G";
  CHECK(has(check(c).errors, "dual_compressed needs a flash"));
  c = base_cfg();
  c.images[0].blocks.push_back({"ufm", "ip_max10_onchip_flash", 0x10000, {}, -1});
  CHECK(has(check(c).errors, "exceeds addr_space"));                 // 0x4A000 window
  c.addr_space = 0x100000;
  CHECK(check(c).ok());
}

TEST(check_pins_and_plls) {
  Max10Config c = base_cfg();
  c.images[0].pins.push_back({"PIN_A2", "regs", "x"});
  CheckReport r = check(c);
  CHECK(has(r.errors, "assigned twice"));
  CHECK(has(r.errors, "has no pin signals"));
  c = base_cfg();
  c.images[0].pins.push_back({"PIN_C1", "uart0", "cts"});
  CHECK(has(check(c).errors, "has no pin signal 'cts'"));
  c = base_cfg();
  c.images[0].blocks.push_back({"pio", "ip_avalon_pio", 0x0200, {{"width", "32"}}, -1});
  for (int k = 0; k < 32; ++k) c.images[0].pins.push_back({"P" + std::to_string(k), "pio", "d" + std::to_string(k)});
  CHECK(check(c).ok());
  for (int k = 0; k < 120; ++k) {            // 2 + 32 + 120 > 130 pins of U169
    c.images[0].blocks.push_back({"p" + std::to_string(k), "ip_avalon_pio", 0x400 + 0x20ull * k, {{"width", "1"}}, -1});
    c.images[0].pins.push_back({"Q" + std::to_string(k), "p" + std::to_string(k), "d0"});
  }
  CHECK(has(check(c).errors, "user I/O pins assigned, package U169 of 10M16 has 130"));
  c = base_cfg();
  c.plls = {{"pll1", {100e6}, 0, 1e-3}};
  c.fabric_clock = "pll1.c0";
  r = check(c);
  CHECK(r.ok());
  CHECK_NEAR(r.fabric_ratio, 2.0, 1e-12);
  c.fabric_clock = "pll2.c0";
  CHECK(has(check(c).errors, "fabric_clock"));
  c.fabric_clock = "clk_in";
  for (int k = 2; k <= 5; ++k) c.plls.push_back({"pll" + std::to_string(k), {50e6}, 0, 1e-3});
  CHECK(has(check(c).errors, "5 PLLs"));
}

int main() { return mt::run_all(); }
