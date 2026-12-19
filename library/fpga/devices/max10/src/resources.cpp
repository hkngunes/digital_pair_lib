// SPDX-License-Identifier: Apache-2.0
// Resource estimates (MODEL, rough; see MAX10_NOTLARI.md "Kaynak tahminleri").
#include "dt/fpga/max10/resources.hpp"

#include <stdexcept>

namespace dt::fpga::max10 {

uint64_t p_u64(const Params& p, const std::string& k, uint64_t d) {
  auto it = p.find(k);
  if (it == p.end()) return d;
  try {
    size_t pos = 0;
    uint64_t v = std::stoull(it->second, &pos, 0);
    if (pos == it->second.size()) return v;
  } catch (const std::exception&) {
  }
  throw std::invalid_argument("param '" + k + "': '" + it->second + "' is not an integer");
}
double p_f64(const Params& p, const std::string& k, double d) {
  auto it = p.find(k);
  if (it == p.end()) return d;
  try {
    size_t pos = 0;
    double v = std::stod(it->second, &pos);
    if (pos == it->second.size()) return v;
  } catch (const std::exception&) {
  }
  throw std::invalid_argument("param '" + k + "': '" + it->second + "' is not a number");
}
std::string p_str(const Params& p, const std::string& k, const std::string& d) {
  auto it = p.find(k);
  return it == p.end() ? d : it->second;
}

BlockTraitsRegistry& BlockTraitsRegistry::instance() {
  static BlockTraitsRegistry r;
  return r;
}
void BlockTraitsRegistry::add(const std::string& t, BlockTraits b) { t_[t] = std::move(b); }
const BlockTraits* BlockTraitsRegistry::find(const std::string& t) const {
  auto it = t_.find(t);
  return it == t_.end() ? nullptr : &it->second;
}

namespace {
Usage U(unsigned les, unsigned m9k = 0, unsigned mult = 0) { Usage u; u.les = les; u.m9k = m9k; u.mult = mult; return u; }
uint64_t fixed(uint64_t w) { return w; }
}  // namespace

BlockTraitsRegistry::BlockTraitsRegistry() {
  // Built-in container blocks (library/fpga/container).
  add("ip_regbank", {[](const Params& p) { return U(100 + 20 * unsigned(p_u64(p, "scratch_count", 8))); },
                     nullptr, [](const Params& p, uint64_t) { return p_u64(p, "window_size", 0x100); }});
  add("ip_scratch_ram", {[](const Params& p) { return U(30, m9k_for_bits(p_u64(p, "size_bytes", 4096) * 8)); },
                         nullptr, [](const Params& p, uint64_t) { return p_u64(p, "size_bytes", 4096); }});
  // Intel soft IP shipped with this family layer.
  add("ip_avalon_pio", {[](const Params& p) { return U(30 + 8 * unsigned(p_u64(p, "width", 8))); },
                        [](const Params& p) {
                          std::vector<std::string> v;
                          for (uint64_t i = 0; i < p_u64(p, "width", 8); ++i) v.push_back("d" + std::to_string(i));
                          return v;
                        },
                        [](const Params&, uint64_t) { return fixed(0x20); }});
  add("ip_avalon_uart", {[](const Params&) { return U(200); },
                         [](const Params&) { return std::vector<std::string>{"txd", "rxd"}; },
                         [](const Params&, uint64_t) { return fixed(0x20); }});
  // MAX 10 hard-block front ends.
  add("ip_max10_onchip_flash", {[](const Params&) { Usage u = U(350); u.flash = true; return u; }, nullptr,
                                [](const Params&, uint64_t ufm) { return ufm; }});
  add("ip_max10_onchip_flash_csr", {[](const Params&) { Usage u = U(40); u.flash = true; return u; }, nullptr,
                                    [](const Params&, uint64_t) { return fixed(0x8); }});
  add("ip_max10_adc_sequencer", {[](const Params& p) {
                                   Usage u = U(300);
                                   u.adc_block = int(p_u64(p, "adc", 0));
                                   const std::string sl = p_str(p, "slots", "0");   // same rule as the block
                                   size_t a = 0;
                                   while (a <= sl.size()) {
                                     size_t b = sl.find(',', a);
                                     if (b == std::string::npos) b = sl.size();
                                     const std::string it = sl.substr(a, b - a);
                                     if (!it.empty()) {
                                       try { u.adc_channels.push_back(unsigned(std::stoul(it, nullptr, 0))); }
                                       catch (...) { throw std::invalid_argument("slots must be channel numbers, e.g. \"0,1,17\""); }
                                     }
                                     a = b + 1;
                                   }
                                   return u; },
                                 nullptr, [](const Params&, uint64_t) { return fixed(0x8); }});
  add("ip_max10_adc_sample_store", {[](const Params&) { return U(60, 1); }, nullptr,
                                    [](const Params&, uint64_t) { return fixed(0x200); }});
  add("ip_max10_dual_boot", {[](const Params&) { Usage u = U(200); u.dual_boot = true; return u; }, nullptr,
                             [](const Params&, uint64_t) { return fixed(0x20); }});
}

bool estimate(const std::string& type, const Params& p, Usage& out) {
  const BlockTraits* t = BlockTraitsRegistry::instance().find(type);
  const bool override_le = p.count("res_le") != 0;
  if (!t && !override_le) return false;
  out = t ? t->cost(p) : Usage{};
  if (override_le) out.les = unsigned(p_u64(p, "res_le", 0));
  if (p.count("res_m9k")) out.m9k = unsigned(p_u64(p, "res_m9k", 0));
  if (p.count("res_mult")) out.mult = unsigned(p_u64(p, "res_mult", 0));
  return true;
}

}  // namespace dt::fpga::max10
