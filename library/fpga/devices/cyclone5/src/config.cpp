// SPDX-License-Identifier: Apache-2.0
#include "dt/fpga/cyclone5/config.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <set>
#include <stdexcept>

#include "dt/fpga/max10/resources.hpp"

namespace dt::fpga::cyclone5 {

namespace {
std::string hex(uint64_t v) { char b[24]; std::snprintf(b, sizeof b, "0x%llX", (unsigned long long)v); return b; }
bool valid_id(const std::string& s) {
  return !s.empty() && s.find_first_not_of("abcdefghijklmnopqrstuvwxyz0123456789_") == std::string::npos;
}
constexpr double kPllFinMin = 5e6, kPllFinMax = 800e6, kPllOutMax = 550e6;   // C-7
}  // namespace

const char* to_string(Scheme s) {
  switch (s) {
    case Scheme::AS: return "AS";
    case Scheme::PS: return "PS";
    case Scheme::FPP8: return "FPP x8";
    case Scheme::FPP16: return "FPP x16";
    case Scheme::Invalid: return "invalid";
  }
  return "?";
}

MselInfo decode_msel(unsigned m) {
  MselInfo i;
  switch (m & 0x1F) {
    case 0x12: i.scheme = Scheme::AS; i.fast_por = true; break;          // 10010
    case 0x13: i.scheme = Scheme::AS; i.fast_por = false; break;         // 10011
    case 0x10: i.scheme = Scheme::PS; i.fast_por = true; break;          // 10000
    case 0x11: i.scheme = Scheme::PS; i.fast_por = false; break;         // 10001
    case 0x14: i.scheme = Scheme::FPP8; i.fast_por = true; break;        // 10100
    case 0x18: i.scheme = Scheme::FPP8; i.fast_por = false; break;       // 11000
    case 0x15: case 0x16: i.scheme = Scheme::FPP8; i.fast_por = true; i.decompression_or_aes = true; break;
    case 0x19: case 0x1A: i.scheme = Scheme::FPP8; i.fast_por = false; i.decompression_or_aes = true; break;
    case 0x00: i.scheme = Scheme::FPP16; i.fast_por = true; break;       // 00000
    case 0x04: i.scheme = Scheme::FPP16; i.fast_por = false; break;      // 00100
    case 0x01: case 0x02: i.scheme = Scheme::FPP16; i.fast_por = true; i.decompression_or_aes = true; break;
    case 0x05: case 0x06: i.scheme = Scheme::FPP16; i.fast_por = false; i.decompression_or_aes = true; break;
    default: i.scheme = Scheme::Invalid; break;
  }
  return i;
}

bool estimate(const std::string& type, const Params& p, Usage& out) {
  max10::Usage m;
  const bool own = p.count("res_alm") != 0;
  bool known = false;
  if (dt::fpga::max10::BlockTraitsRegistry::instance().find(type) || p.count("res_le")) known = max10::estimate(type, p, m);
  if (!known && !own) return false;
  out = Usage{};
  out.alms = static_cast<unsigned>(std::ceil(m.les / 2.65));
  out.m10k = m.m9k;
  out.dsp = (m.mult + 1) / 2;
  if (own) out.alms = unsigned(max10::p_u64(p, "res_alm", 0));
  if (p.count("res_m10k")) out.m10k = unsigned(max10::p_u64(p, "res_m10k", 0));
  if (p.count("res_dsp")) out.dsp = unsigned(max10::p_u64(p, "res_dsp", 0));
  return true;
}

double as_read_time_s(const Cv5Config& c, uint64_t bytes) {
  if (c.as_dclk_hz <= 0 || c.as_width == 0) return 0;
  const double head = (bytes > (1ull << 24) ? 8 + 32 : 8 + 24) + (c.as_read == "read" ? 0 : 8);
  return head / c.as_dclk_hz + static_cast<double>(bytes) * 8.0 / (c.as_width * c.as_dclk_hz);
}

CheckReport check(const Cv5Config& c) {
  CheckReport r;
  auto err = [&](const std::string& s) { r.errors.push_back(s); };
  auto warn = [&](const std::string& s) { r.warnings.push_back(s); };
  try {
    r.part = decode_part(c.part);
  } catch (const std::invalid_argument& e) {
    err(e.what());
    return r;
  }
  const DeviceInfo& d = *r.part.device;
  const PackageInfo& pk = *r.part.package;
  const std::string dn = d.name + " (" + c.part + ")";

  r.msel = decode_msel(c.msel);
  if (c.msel > 0x1F) err("msel must be 0..31 (MSEL[4:0])");
  if (r.msel.scheme == Scheme::Invalid)
    err("msel " + hex(c.msel) + " is not a valid configuration scheme; AS 0x12/0x13, PS 0x10/0x11, FPP x8 0x14/0x18, FPP x16 0x00/0x04");
  else if (r.msel.scheme != Scheme::AS)
    warn(std::string("msel selects ") + to_string(r.msel.scheme) +
         ": the host-driven data path is not modelled, the device configures only over JTAG");
  if (c.as_width != 1 && c.as_width != 4) err("as_width must be 1 or 4");
  if (!(c.as_dclk_hz > 0) || c.as_dclk_hz > 100e6) err("as_dclk_hz must be in (0, 100 MHz]");
  if (c.as_read != "fast_read" && c.as_read != "read") err("as_read must be fast_read|read, got '" + c.as_read + "'");
  if (c.as_read == "read" && c.as_dclk_hz > 50e6)
    warn("as_read read (0x03) above 50 MHz DCLK: serial flashes specify plain READ only up to ~50 MHz");
  r.por_delay_s = c.por_delay_s >= 0 ? c.por_delay_s : (r.msel.fast_por ? 12e-3 : 300e-3);
  r.as_time_uncompressed_s = as_read_time_s(c, d.config_bytes());
  if (c.init_time_s < 0) err("init_time_s must be >= 0");
  if (c.error_pulse_s <= 0) err("error_pulse_s must be > 0");
  if (c.unmapped != "error" && c.unmapped != "raz") err("unmapped must be error|raz, got '" + c.unmapped + "'");
  if (c.unknown_cost != "error" && c.unknown_cost != "warn") err("unknown_cost must be error|warn");
  if (c.irq_count > 64) err("irq_count must be <= 64");
  if (c.clock_hz < 0) err("clock_hz must be >= 0");

  if (c.images.empty() || c.images.size() > 16) err("images: 1..16 project images, got " + std::to_string(c.images.size()));
  std::set<std::string> all_pins;
  for (size_t im = 0; im < c.images.size() && im < 16; ++im) {
    const ImageConfig& img = c.images[im];
    const std::string ip = "image " + std::to_string(im) + ": ";
    ImageUsage iu;
    std::map<std::string, const BlockReq*> by_id;
    std::vector<std::pair<std::pair<uint64_t, uint64_t>, std::string>> wins;
    for (const BlockReq& b : img.blocks) {
      const std::string bp = ip + "block '" + b.id + "': ";
      if (!valid_id(b.id)) err(bp + "id must match [a-z0-9_]+");
      if (by_id.count(b.id)) err(bp + "duplicate id");
      by_id[b.id] = &b;
      if (b.irq >= static_cast<int>(c.irq_count))
        err(bp + "irq " + std::to_string(b.irq) + " out of range; device has irq0..irq" + std::to_string(int(c.irq_count) - 1));
      if (b.type.rfind("ip_max10_", 0) == 0) {
        err(bp + b.type + " is a MAX 10 hard block (user flash, ADC, dual configuration); Cyclone V has none");
        continue;
      }
      Usage u;
      bool known = false;
      try {
        known = estimate(b.type, b.params, u);
      } catch (const std::invalid_argument& e) {
        err(bp + e.what());
      }
      if (!known) {
        const std::string m = bp + "no resource estimate for type '" + b.type + "'; give params res_alm (and res_m10k, res_dsp)";
        if (c.unknown_cost == "warn") warn(m); else err(m);
      }
      iu.per_block.push_back({b.id, u});
      iu.total += u;
      if (const auto* t = max10::BlockTraitsRegistry::instance().find(b.type)) {
        if (t->window) {
          uint64_t w = 0;
          try { w = t->window(b.params, 0); } catch (const std::invalid_argument& e) { err(bp + e.what()); }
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
    auto over = [&](const char* what, unsigned used, unsigned lim, auto field) {
      if (used <= lim) return;
      std::string who;
      for (auto& [id, u] : iu.per_block)
        if (field(u)) who += (who.empty() ? "" : ", ") + id + " " + std::to_string(field(u));
      err(ip + what + " " + std::to_string(used) + " > " + dn + " limit " + std::to_string(lim) + " (" + who + ")");
    };
    over("ALMs", iu.total.alms, d.alms, [](const Usage& u) { return u.alms; });
    over("M10K blocks", iu.total.m10k, d.m10k_blocks, [](const Usage& u) { return u.m10k; });
    over("DSP blocks", iu.total.dsp, d.dsp_blocks, [](const Usage& u) { return u.dsp; });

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
      const auto* t = max10::BlockTraitsRegistry::instance().find(it->second->type);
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

  if (c.plls.size() > pk.plls)
    err("plls: " + std::to_string(c.plls.size()) + " PLLs, package " + pk.code + " of " + d.name + " has " + std::to_string(pk.plls));
  std::set<std::string> pids;
  for (const PllReq& p : c.plls) {
    const std::string pp = "pll '" + p.id + "': ";
    if (!valid_id(p.id) || pids.count(p.id)) err(pp + "id must be unique [a-z0-9_]+");
    pids.insert(p.id);
    if (p.out_hz.empty() || p.out_hz.size() > d.pll_outputs)
      err(pp + "1.." + std::to_string(d.pll_outputs) + " outputs, got " + std::to_string(p.out_hz.size()));
    if (c.clock_hz < kPllFinMin || c.clock_hz > kPllFinMax) err(pp + "reference clock_hz outside 5..800 MHz");
    for (double f : p.out_hz)
      if (!(f > 0) || f > kPllOutMax) err(pp + "output " + std::to_string(f) + " Hz outside (0, 550 MHz]");
    if (p.lock_time_s < 0) err(pp + "lock_time_s must be >= 0");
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
          if (c.clock_hz > 0) r.fabric_ratio = c.plls[i].out_hz[k] / c.clock_hz;
        }
    }
    if (!found) err("fabric_clock '" + c.fabric_clock + "': use clk_in or <pll id>.c<k> of a configured PLL output");
  }
  return r;
}

std::string CheckReport::text() const {
  std::string s;
  char b[320];
  if (part.device) {
    std::snprintf(b, sizeof b,
                  "%s: %s (Cyclone V %s), package %s (%u I/O), option %c, grade %c%u, MSEL %s %s POR %.0f ms, "
                  "AS read %.1f ms uncompressed\n",
                  part.part.c_str(), part.device->name.c_str(), part.device->variant.c_str(), part.package->code.c_str(),
                  part.package->gpio, part.option, part.temperature, part.speed, to_string(msel.scheme),
                  msel.fast_por ? "fast" : "standard", por_delay_s * 1e3, as_time_uncompressed_s * 1e3);
    s += b;
    for (size_t i = 0; i < usage.size(); ++i) {
      std::snprintf(b, sizeof b, "  image %zu: ALM %u/%u, M10K %u/%u, DSP %u/%u\n", i, usage[i].total.alms, part.device->alms,
                    usage[i].total.m10k, part.device->m10k_blocks, usage[i].total.dsp, part.device->dsp_blocks);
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

}  // namespace dt::fpga::cyclone5
