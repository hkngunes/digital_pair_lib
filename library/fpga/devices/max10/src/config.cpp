// SPDX-License-Identifier: Apache-2.0
#include "dt/fpga/max10/config.hpp"

#include <algorithm>
#include <cstdio>
#include <map>
#include <set>
#include <stdexcept>

namespace dt::fpga::max10 {

namespace {
std::string hex(uint64_t v) { char b[24]; std::snprintf(b, sizeof b, "0x%llX", (unsigned long long)v); return b; }
bool valid_id(const std::string& s) {
  return !s.empty() && s.find_first_not_of("abcdefghijklmnopqrstuvwxyz0123456789_") == std::string::npos;
}
}  // namespace

CheckReport check(const Max10Config& c) {
  CheckReport r;
  auto err = [&](const std::string& s) { r.errors.push_back(s); };
  auto warn = [&](const std::string& s) { r.warnings.push_back(s); };

  try {
    r.part = decode_part(c.part);
  } catch (const std::invalid_argument& e) {
    err(e.what());
    return r;   // nothing else can be checked without the device
  }
  const DeviceInfo& d = *r.part.device;
  const PackageInfo& pk = *r.part.package;
  const std::string dn = d.name + " (" + c.part + ")";

  try {
    r.mode = parse_config_mode(c.config_mode);
  } catch (const std::invalid_argument& e) {
    err(e.what());
    r.mode = ConfigMode::SingleCompressed;
  }
  if (is_dual(r.mode) && d.config_images < 2) err("config_mode dual_compressed: " + d.name + " has one configuration image");
  if (is_dual(r.mode) && r.part.compact())
    err("config_mode dual_compressed needs a flash (F) or analog (A) part; " + c.part + " is compact (C)");
  r.sectors = flash_sectors(d, r.mode, r.part.compact());
  r.ufm_bytes = ufm_bytes(r.sectors);
  if (c.config_time_s >= 0) r.config_time_s = c.config_time_s;
  else r.config_time_s = (has_meminit(r.mode) ? d.cfg_meminit_ms_max : d.cfg_ms_max) * 1e-3;
  if (c.config_sel != 0 && c.config_sel != 1) err("config_sel must be 0 or 1");
  if (c.unmapped != "error" && c.unmapped != "raz") err("unmapped must be error|raz, got '" + c.unmapped + "'");
  if (c.unknown_cost != "error" && c.unknown_cost != "warn") err("unknown_cost must be error|warn");
  if (c.irq_count > 64) err("irq_count must be <= 64");
  if (c.clock_hz < 0) err("clock_hz must be >= 0");

  // ---- images
  if (c.images.empty() || c.images.size() > 2) err("images: 1 or 2 configuration images, got " + std::to_string(c.images.size()));
  if (c.images.size() == 2 && !is_dual(r.mode))
    err("images: a second configuration image needs config_mode dual_compressed (now " + c.config_mode + ")");
  if (is_dual(r.mode) && c.images.size() == 1)
    r.warnings.push_back("config_mode dual_compressed with one image: image 1 is empty, CONFIG_SEL=1 falls back to image 0");

  std::set<std::string> all_pins;
  for (size_t im = 0; im < c.images.size() && im < 2; ++im) {
    const ImageConfig& img = c.images[im];
    const std::string ip = "image " + std::to_string(im) + ": ";
    ImageUsage iu;
    std::map<std::string, const BlockReq*> by_id;
    std::vector<std::pair<std::pair<uint64_t, uint64_t>, std::string>> wins;
    std::map<int, std::string> adc_users;
    int flash_data = 0, flash_csr = 0, dual_boot = 0;
    for (const BlockReq& b : img.blocks) {
      const std::string bp = ip + "block '" + b.id + "': ";
      if (!valid_id(b.id)) err(bp + "id must match [a-z0-9_]+");
      if (by_id.count(b.id)) err(bp + "duplicate id");
      by_id[b.id] = &b;
      if (b.irq >= static_cast<int>(c.irq_count))
        err(bp + "irq " + std::to_string(b.irq) + " out of range; device has irq0..irq" + std::to_string(int(c.irq_count) - 1));
      Usage u;
      bool known = false;
      try {
        known = estimate(b.type, b.params, u);
      } catch (const std::invalid_argument& e) {
        err(bp + e.what());
      }
      if (!known) {
        const std::string m = bp + "no resource estimate for type '" + b.type +
                              "'; give params res_le (and res_m9k, res_mult) or register BlockTraits";
        if (c.unknown_cost == "warn") warn(m); else err(m);
      }
      iu.per_block.push_back({b.id, u});
      iu.total += u;
      if (u.adc_block >= 0) {
        if (!r.part.analog()) err(bp + "uses the ADC; " + c.part + " is not an analog (A) part");
        else if (u.adc_block >= static_cast<int>(r.part.adc_blocks))
          err(bp + "adc " + std::to_string(u.adc_block) + " does not exist; " + d.name + " package " + pk.code +
              (r.part.single_supply ? " (S)" : " (D)") + " has " + std::to_string(r.part.adc_blocks) + " ADC block(s)");
        else {
          // Channels bonded out for this ADC: 0 ANAIN, 1..n ADCIN (n = package dual-function inputs per
          // block, ADC UG), 17 temperature sensor on ADC1 only (M-18).
          const unsigned n = r.part.adc_dual_function_per_block();
          for (unsigned ch : u.adc_channels)
            if (!(ch == 0 || (ch >= 1 && ch <= n) || (ch == 17 && u.adc_block == 0)))
              err(bp + "adc " + std::to_string(u.adc_block) + " channel " + std::to_string(ch) + " not available on " +
                  c.part + "; ADC" + std::to_string(u.adc_block + 1) + " has 0 (ANAIN), 1.." + std::to_string(n) +
                  " (ADCIN)" + (u.adc_block == 0 ? ", 17 (TSD)" : ""));
        }
        if (adc_users.count(u.adc_block)) err(bp + "ADC " + std::to_string(u.adc_block) + " already used by '" + adc_users[u.adc_block] + "'");
        adc_users[u.adc_block] = b.id;
      }
      if (u.flash) {
        if (b.type == "ip_max10_onchip_flash") ++flash_data; else ++flash_csr;
        if (!r.part.has_flash_features()) err(bp + "user flash needs a flash (F) or analog (A) part; " + c.part + " is compact");
        else if (r.ufm_bytes == 0) err(bp + "config_mode " + c.config_mode + " leaves no user flash");
      }
      if (u.dual_boot) {
        ++dual_boot;
        if (!r.part.has_flash_features()) err(bp + "dual configuration IP needs a flash (F) or analog (A) part");
        else if (!is_dual(r.mode)) warn(bp + "dual configuration IP without config_mode dual_compressed: only image 0 can load");
      }
      if (const BlockTraits* t = BlockTraitsRegistry::instance().find(b.type)) {
        if (t->window) {
          uint64_t w = 0;
          try { w = t->window(b.params, r.ufm_bytes); } catch (const std::invalid_argument& e) { err(bp + e.what()); }
          if (w == 0) err(bp + "window size is 0");
          else if (b.base + w > c.addr_space)
            err(bp + "window " + hex(b.base) + ".." + hex(b.base + w - 1) + " exceeds addr_space " + hex(c.addr_space));
          else {
            for (auto& [rg, other] : wins)
              if (b.base < rg.first + rg.second && rg.first < b.base + w)
                err(bp + "window " + hex(b.base) + ".." + hex(b.base + w - 1) + " overlaps '" + other + "'");
            wins.push_back({{b.base, w}, b.id});
          }
        }
      }
    }
    if (flash_data > 1 || flash_csr > 1) err(ip + "only one ip_max10_onchip_flash and one ip_max10_onchip_flash_csr per image");
    if (dual_boot > 1) err(ip + "only one ip_max10_dual_boot per image");

    auto over = [&](const char* what, unsigned used, unsigned lim, auto field) {
      if (used <= lim) return;
      std::string who;
      for (auto& [id, u] : iu.per_block)
        if (field(u)) who += (who.empty() ? "" : ", ") + id + " " + std::to_string(field(u));
      err(ip + what + " " + std::to_string(used) + " > " + dn + " limit " + std::to_string(lim) + " (" + who + ")");
    };
    over("logic elements", iu.total.les, d.les, [](const Usage& u) { return u.les; });
    over("M9K blocks", iu.total.m9k, d.m9k_blocks, [](const Usage& u) { return u.m9k; });
    over("18x18 multipliers", iu.total.mult, d.mult18, [](const Usage& u) { return u.mult; });

    // pins
    std::map<std::string, std::string> pin_owner;
    std::set<std::string> sig_used;
    for (const PinReq& p : img.pins) {
      const std::string pp = ip + "pin " + p.pin + ": ";
      if (p.pin.empty()) { err(ip + "pin with empty name"); continue; }
      if (pin_owner.count(p.pin)) err(pp + "assigned twice (" + pin_owner[p.pin] + ", " + p.block + "." + p.signal + ")");
      pin_owner[p.pin] = p.block + "." + p.signal;
      all_pins.insert(p.pin);
      auto it = by_id.find(p.block);
      if (it == by_id.end()) { err(pp + "block '" + p.block + "' not in this image"); continue; }
      if (sig_used.count(p.block + "." + p.signal)) err(pp + "signal " + p.block + "." + p.signal + " already on another pin");
      sig_used.insert(p.block + "." + p.signal);
      const BlockTraits* t = BlockTraitsRegistry::instance().find(it->second->type);
      if (t && t->pins) {
        auto sigs = t->pins(it->second->params);
        if (std::find(sigs.begin(), sigs.end(), p.signal) == sigs.end()) {
          std::string k;
          for (auto& s : sigs) k += (k.empty() ? "" : ", ") + s;
          err(pp + it->second->type + " '" + p.block + "' has no pin signal '" + p.signal + "'; it has: " + (k.empty() ? "none" : k));
        }
      } else if (t) {
        err(pp + it->second->type + " '" + p.block + "' has no pin signals");
      }
    }
    r.usage.push_back(iu);
  }
  r.io_pins.assign(all_pins.begin(), all_pins.end());
  if (r.io_pins.size() > pk.gpio)
    err("pins: " + std::to_string(r.io_pins.size()) + " user I/O pins assigned, package " + pk.code + " of " + d.name +
        " has " + std::to_string(pk.gpio));

  // ---- PLLs and fabric clock
  if (c.plls.size() > pk.plls)
    err("plls: " + std::to_string(c.plls.size()) + " PLLs, package " + pk.code + " of " + d.name + " has " + std::to_string(pk.plls));
  std::set<std::string> pids;
  for (const PllReq& p : c.plls) {
    if (!valid_id(p.id) || pids.count(p.id)) err("pll '" + p.id + "': id must be unique [a-z0-9_]+");
    pids.insert(p.id);
    PllSolution s = solve_pll(c.clock_hz, p.out_hz, p.tolerance_ppm);
    if (!s.ok) err("pll '" + p.id + "': " + s.error);
    r.plls.push_back(s);
  }
  if (c.fabric_clock != "clk_in") {
    const auto dot = c.fabric_clock.find(".c");
    bool found = false;
    if (dot != std::string::npos) {
      const std::string id = c.fabric_clock.substr(0, dot);
      unsigned k = 99;
      try { k = static_cast<unsigned>(std::stoul(c.fabric_clock.substr(dot + 2))); } catch (...) {}
      for (size_t i = 0; i < c.plls.size(); ++i)
        if (c.plls[i].id == id && k < c.plls[i].out_hz.size()) {
          found = true;
          r.fabric_pll = static_cast<int>(i);
          if (r.plls[i].ok && c.clock_hz > 0) r.fabric_ratio = r.plls[i].out_hz[k] / c.clock_hz;
        }
    }
    if (!found) err("fabric_clock '" + c.fabric_clock + "': use clk_in or <pll id>.c<k> of a configured PLL output");
  }
  return r;
}

std::string CheckReport::text() const {
  std::string s;
  char b[256];
  if (part.device) {
    std::snprintf(b, sizeof b, "%s: %s, package %s (%u I/O), %s supply, %s, mode %s, UFM %llu bytes, config %.2f ms\n",
                  part.part.c_str(), part.device->name.c_str(), part.package->code.c_str(), part.package->gpio,
                  part.single_supply ? "single" : "dual",
                  part.analog() ? "analog+flash" : part.compact() ? "compact" : "flash", to_string(mode),
                  (unsigned long long)ufm_bytes, config_time_s * 1e3);
    s += b;
    for (size_t i = 0; i < usage.size(); ++i) {
      std::snprintf(b, sizeof b, "  image %zu: LE %u/%u, M9K %u/%u, mult %u/%u\n", i, usage[i].total.les, part.device->les,
                    usage[i].total.m9k, part.device->m9k_blocks, usage[i].total.mult, part.device->mult18);
      s += b;
    }
    std::snprintf(b, sizeof b, "  pins %zu/%u\n", io_pins.size(), part.package->gpio);
    s += b;
  }
  for (auto& w : warnings) s += "warning: " + w + "\n";
  for (auto& e : errors) s += "error: " + e + "\n";
  s += errors.empty() ? "OK\n" : "FAILED\n";
  return s;
}

}  // namespace dt::fpga::max10
