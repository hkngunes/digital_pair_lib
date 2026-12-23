// SPDX-License-Identifier: Apache-2.0
#include "dt/fpga/bridges/emif16/emif16_core.hpp"

#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace dt::fpga::emif16 {

const char* status_name(Status s) {
  switch (s) {
    case Status::Ok: return "ok";
    case Status::AddressError: return "address_error";
    case Status::BurstError: return "burst_error";
    case Status::ByteEnableError: return "byte_enable_error";
    case Status::FpgaError: return "fpga_error";
  }
  return "?";
}

Core::Core(Config cfg) : cfg_(cfg) {
  const emif::CsWindow w = emif::cs_window(cfg_.emif, cfg_.cs);
  if (w.size_words == 0)
    throw std::invalid_argument("emif16: invalid emif/cs combination (EMIF1: CS2..CS4, EMIF2: CS2)");
  if (cfg_.addr_shift > 3) throw std::invalid_argument("emif16: addr_shift must be 0..3");
  window_words_ = cfg_.window_words ? cfg_.window_words : w.size_words;
  if (window_words_ > w.size_words)
    throw std::invalid_argument("emif16: window_words larger than the chip-select window");
  ext_bits_ = cfg_.ext_addr_bits ? cfg_.ext_addr_bits : w.ext_addr_bits;
  if (ext_bits_ > 32) throw std::invalid_argument("emif16: ext_addr_bits must be <= 32");
}

uint64_t Core::window_size_cpu_units() const {
  return cfg_.cpu_addressing == Config::CpuAddressing::Byte ? uint64_t(window_words_) * 2 : window_words_;
}

uint32_t Core::ext_word(uint64_t cpu_off_bytes) const {
  const uint64_t w = cpu_off_bytes >> 1;
  const uint64_t mask = ext_bits_ >= 32 ? 0xFFFFFFFFull : ((1ull << ext_bits_) - 1);
  return static_cast<uint32_t>(w & mask);
}

void Core::reset() {
  last_dir_ = -1;
  stats_ = Stats{};
}

namespace {
inline uint16_t swap16(uint16_t v) { return static_cast<uint16_t>((v >> 8) | (v << 8)); }
inline uint8_t swap_be(uint8_t be) { return static_cast<uint8_t>(((be & 1) << 1) | ((be >> 1) & 1)); }
}  // namespace

AccessResult Core::access(bool write, uint64_t cpu_off, uint8_t* data, unsigned len, const uint8_t* be,
                          unsigned be_len, double emif_clk_hz, const FpgaPort& fpga) {
  AccessResult r;
  const uint64_t off_b = cfg_.cpu_addressing == Config::CpuAddressing::Byte ? cpu_off : cpu_off * 2;
  if (len == 0 || (len > 1 && ((len & 1) || (off_b & 1)))) { r.status = Status::BurstError; return r; }
  if (off_b + len > uint64_t(window_words_) * 2) { r.status = Status::AddressError; return r; }

  const emif::AsyncCsConfig cr = emif::AsyncCsConfig::decode(cfg_.cs_cr);
  const emif::WaitConfig wc = emif::WaitConfig::decode(cfg_.wccr);
  r.width_mismatch = cr.asize != emif::DataWidth::Bits16;

  auto byte_on = [&](unsigned i) -> bool {
    if (!be || be_len == 0) return true;
    return be[i % be_len] != 0;  // TLM_BYTE_ENABLED = 0xFF, disabled = 0x00
  };

  // Build the list of 16-bit halves: data byte index of D[7:0], word offset, enables.
  struct Half { unsigned byte_idx; uint32_t word; uint8_t be; bool single; unsigned lane; };
  Half halves[64];
  unsigned n = 0;
  if (len == 1) {
    const unsigned lane = static_cast<unsigned>(off_b & 1);
    halves[n++] = {0, static_cast<uint32_t>(off_b >> 1), static_cast<uint8_t>((byte_on(0) ? 1u : 0u) << lane),
                   true, lane};
  } else {
    const unsigned halves_n = len / 2;
    if (halves_n > 64) { r.status = Status::BurstError; return r; }
    for (unsigned k = 0; k < halves_n; ++k) {
      uint32_t word = static_cast<uint32_t>(off_b >> 1) + k;
      if (len == 4 && cfg_.word_swap) word = static_cast<uint32_t>(off_b >> 1) + (1 - k);
      const uint8_t hb = static_cast<uint8_t>((byte_on(2 * k) ? 1 : 0) | (byte_on(2 * k + 1) ? 2 : 0));
      halves[n++] = {2 * k, word, hb, false, 0};
    }
  }

  const bool high_first = cfg_.split_order == Config::SplitOrder::HighFirst;
  for (unsigned i = 0; i < n; ++i) {
    Half& h = halves[high_first ? n - 1 - i : i];
    if (h.be == 0) continue;  // nothing enabled: no bus cycle (C28x never issues one)

    FpgaCycle c;
    c.write = write;
    c.addr = fpga_addr(h.word & (ext_bits_ >= 32 ? 0xFFFFFFFFu : ((1u << ext_bits_) - 1)));
    c.be = h.be;
    uint16_t v = 0;
    if (write) {
      if (h.single) v = static_cast<uint16_t>(uint16_t(data[0]) << (8 * h.lane));
      else v = static_cast<uint16_t>(data[h.byte_idx] | (uint16_t(data[h.byte_idx + 1]) << 8));
    }
    if (cfg_.swap_bytes) { v = swap16(v); c.be = swap_be(c.be); }
    c.data = v;

    Status s = fpga ? fpga(c) : Status::FpgaError;

    // ---- timing of this bus cycle ----
    const int dir = write ? 1 : 0;
    uint64_t cyc = write ? cr.write_cycles() : cr.read_cycles();
    if (last_dir_ >= 0 && last_dir_ != dir) cyc += cr.turnaround_cycles();
    last_dir_ = dir;
    uint64_t wait = cfg_.fpga_wait_cycles;
    if (cfg_.latency_as_wait && c.latency_s > 0.0 && emif_clk_hz > 0.0)
      wait += static_cast<uint64_t>(std::ceil(c.latency_s * emif_clk_hz - 1e-9));
    r.wait_cycles += wait;
    bool this_timeout = false;
    if (wait > 0) {
      if (cr.ew) {
        if (wait > wc.timeout_cycles()) { this_timeout = true; wait = wc.timeout_cycles(); }
        cyc += wait;
      } else {
        r.timing_violation = true;
        ++stats_.timing_violations;
      }
    }
    if (this_timeout) { r.timeout = true; ++stats_.timeouts; }
    r.emif_cycles += cyc;
    ++r.bus_cycles;

    // ---- data / error handling ----
    if (s != Status::Ok) {
      r.fpga_error = true;
      ++stats_.fpga_errors;
      if (cfg_.on_fpga_error == Config::OnFpgaError::Propagate) {
        r.status = s == Status::FpgaError ? Status::FpgaError : s;
        break;
      }
      c.data = cfg_.swap_bytes ? swap16(cfg_.float_value) : cfg_.float_value;
    }
    if (!write) {
      uint16_t rv = this_timeout ? (cfg_.swap_bytes ? swap16(cfg_.float_value) : cfg_.float_value) : c.data;
      if (cfg_.swap_bytes) rv = swap16(rv);
      if (h.single) {
        if (h.be) data[0] = static_cast<uint8_t>(rv >> (8 * h.lane));
      } else {
        if (h.be & 1) data[h.byte_idx] = static_cast<uint8_t>(rv);
        if (h.be & 2) data[h.byte_idx + 1] = static_cast<uint8_t>(rv >> 8);
      }
    }
  }

  stats_.bus_cycles += r.bus_cycles;
  stats_.emif_cycles += r.emif_cycles;
  (write ? stats_.writes : stats_.reads)++;
  return r;
}

namespace {
uint64_t num(const std::map<std::string, std::string>& p, const char* k, uint64_t dflt) {
  auto it = p.find(k);
  if (it == p.end()) return dflt;
  try {
    size_t pos = 0;
    const uint64_t v = std::stoull(it->second, &pos, 0);
    if (pos == it->second.size()) return v;
  } catch (const std::exception&) {
  }
  throw std::invalid_argument(std::string("emif_bridge: param '") + k + "': '" + it->second + "' is not an integer");
}
bool flag(const std::map<std::string, std::string>& p, const char* k, bool dflt) {
  auto it = p.find(k);
  if (it == p.end()) return dflt;
  if (it->second == "true" || it->second == "1") return true;
  if (it->second == "false" || it->second == "0") return false;
  throw std::invalid_argument(std::string("emif_bridge: param '") + k + "' must be true|false");
}
std::string str(const std::map<std::string, std::string>& p, const char* k, const char* dflt) {
  auto it = p.find(k);
  return it == p.end() ? dflt : it->second;
}
}  // namespace

Config config_from_params(const std::map<std::string, std::string>& p, double* emif_clk_hz) {
  static const char* known[] = {"emif", "cs", "base", "width", "window_words", "ext_addr_bits",
                                "cpu_addressing", "fpga_base", "addr_shift", "split_order", "word_swap",
                                "swap_bytes", "on_fpga_error", "float_value", "cs_cr", "wccr",
                                "fpga_wait_cycles", "latency_as_wait", "emif_clk_hz"};
  for (auto& [k, v] : p) {
    bool ok = false;
    for (const char* n : known) ok = ok || k == n;
    if (!ok) throw std::invalid_argument("emif_bridge: unknown param '" + k + "'");
  }
  Config c;
  c.emif = static_cast<unsigned>(num(p, "emif", 1));
  if (num(p, "width", 16) != 16)
    throw std::invalid_argument("emif_bridge: param 'width': only 16 is implemented (EMIF16 bridge)");
  const bool has_cs = p.count("cs") != 0;
  c.cs = static_cast<unsigned>(num(p, "cs", 2));
  if (p.count("base")) {
    const uint64_t base = num(p, "base", 0);
    unsigned found = 0;
    for (unsigned cs = 2; cs <= 4; ++cs)
      if (emif::cs_window(c.emif, cs).size_words && emif::cs_window(c.emif, cs).base_word == base) found = cs;
    if (!found)
      throw std::invalid_argument("emif_bridge: param 'base': 0x" + [&] { char b[20]; std::snprintf(b, sizeof b, "%llX", (unsigned long long)base); return std::string(b); }() +
                                  " is not a chip-select window start of EMIF" + std::to_string(c.emif) +
                                  " (EMIF1: CS2 0x100000, CS3 0x300000, CS4 0x380000; EMIF2: CS2 0x2000)");
    if (has_cs && found != c.cs)
      throw std::invalid_argument("emif_bridge: params 'base' and 'cs' disagree");
    c.cs = found;
  }
  c.window_words = static_cast<uint32_t>(num(p, "window_words", 0));
  c.ext_addr_bits = static_cast<uint8_t>(num(p, "ext_addr_bits", 0));
  c.cpu_addressing = parse_cpu_addressing(str(p, "cpu_addressing", "byte"));
  c.fpga_base = num(p, "fpga_base", 0);
  c.addr_shift = static_cast<unsigned>(num(p, "addr_shift", 1));
  c.split_order = parse_split_order(str(p, "split_order", "low_first"));
  c.word_swap = flag(p, "word_swap", false);
  c.swap_bytes = flag(p, "swap_bytes", false);
  c.on_fpga_error = parse_on_fpga_error(str(p, "on_fpga_error", "float"));
  c.float_value = static_cast<uint16_t>(num(p, "float_value", 0xFFFF));
  c.cs_cr = static_cast<uint32_t>(num(p, "cs_cr", emif::kCsCrReset));
  c.wccr = static_cast<uint32_t>(num(p, "wccr", emif::kWccrReset));
  c.fpga_wait_cycles = static_cast<uint32_t>(num(p, "fpga_wait_cycles", 0));
  c.latency_as_wait = flag(p, "latency_as_wait", true);
  if (emif_clk_hz) {
    auto it = p.find("emif_clk_hz");
    *emif_clk_hz = 100e6;
    if (it != p.end()) {
      try { *emif_clk_hz = std::stod(it->second); } catch (const std::exception&) {
        throw std::invalid_argument("emif_bridge: param 'emif_clk_hz' is not a number");
      }
    }
  }
  Core check(c);  // validates emif/cs/window/addr_shift
  (void)check;
  return c;
}

Config::CpuAddressing parse_cpu_addressing(const std::string& s) {
  if (s == "byte") return Config::CpuAddressing::Byte;
  if (s == "word16") return Config::CpuAddressing::Word16;
  throw std::invalid_argument("emif16: cpu_addressing must be byte|word16, got '" + s + "'");
}
Config::SplitOrder parse_split_order(const std::string& s) {
  if (s == "low_first") return Config::SplitOrder::LowFirst;
  if (s == "high_first") return Config::SplitOrder::HighFirst;
  throw std::invalid_argument("emif16: split_order must be low_first|high_first, got '" + s + "'");
}
Config::OnFpgaError parse_on_fpga_error(const std::string& s) {
  if (s == "float") return Config::OnFpgaError::Float;
  if (s == "propagate") return Config::OnFpgaError::Propagate;
  throw std::invalid_argument("emif16: on_fpga_error must be float|propagate, got '" + s + "'");
}

}  // namespace dt::fpga::emif16
