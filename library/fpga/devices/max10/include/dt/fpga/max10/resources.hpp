// SPDX-License-Identifier: Apache-2.0
// Resource estimates of IP blocks placed in a MAX 10 device, and the per-type traits the
// configuration checker needs without building SystemC objects. Plain C++.
//
// The FPGA is not modelled gate by gate, so these are ROUGH estimates (MODEL), good enough to
// refuse a configuration that clearly cannot fit (e.g. 20 FFT cores in a 10M16). Any block can
// override its estimate with params res_le / res_m9k / res_mult (e.g. from a Quartus report).
//
// A project block type (ip_fft, ip_custom ...) registers its traits once:
//   BlockTraitsRegistry::instance().add("ip_fft", {
//       [](const Params& p) { Usage u; u.les = 900; u.m9k = ...; u.mult = 8; return u; },
//       nullptr /*pins*/, nullptr /*window(params, ufm_bytes)*/});
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace dt::fpga::max10 {

using Params = std::map<std::string, std::string>;   // same type as dt::fpga::Params

// Same parsing rules as the container's param_u64/param_f64 (decimal or 0x-hex).
uint64_t p_u64(const Params& p, const std::string& k, uint64_t dflt);
double p_f64(const Params& p, const std::string& k, double dflt);
std::string p_str(const Params& p, const std::string& k, const std::string& dflt);

struct Usage {
  unsigned les = 0, m9k = 0, mult = 0;
  int adc_block = -1;           // >= 0: uses the hard ADC with this index (sequencer side)
  bool flash = false;           // needs user flash (On-Chip Flash IP)
  bool dual_boot = false;       // Dual Configuration IP
  std::vector<unsigned> adc_channels;   // sequencer slots (0 ANAIN, 1-16 ADCIN, 17 TSD); checked per package
  Usage& operator+=(const Usage& o) { les += o.les; m9k += o.m9k; mult += o.mult; return *this; }
};

struct BlockTraits {
  std::function<Usage(const Params&)> cost;                           // required
  std::function<std::vector<std::string>(const Params&)> pins;        // pin signal names, may be null
  std::function<uint64_t(const Params&, uint64_t ufm_bytes)> window;  // window size, may be null
};

class BlockTraitsRegistry {
 public:
  static BlockTraitsRegistry& instance();
  void add(const std::string& type, BlockTraits t);
  const BlockTraits* find(const std::string& type) const;
 private:
  BlockTraitsRegistry();
  std::map<std::string, BlockTraits> t_;
};

// M9K blocks for a RAM of `bits` data bits (8192 data bits per block in x8/x16/x32 modes).
inline unsigned m9k_for_bits(uint64_t bits) { return static_cast<unsigned>((bits + 8191) / 8192); }

// Estimate with res_* overrides applied. false if the type has no traits and no res_le given.
bool estimate(const std::string& type, const Params& p, Usage& out);

}  // namespace dt::fpga::max10
