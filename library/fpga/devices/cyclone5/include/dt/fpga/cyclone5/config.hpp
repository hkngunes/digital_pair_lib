// SPDX-License-Identifier: Apache-2.0
// Project configuration of a Cyclone V device and its checker. Plain C++ (no SystemC), so the
// same rules run in the SystemC model (Cyclone5Fpga throws on errors), in the command-line
// checker (tools/cv5_check) and in tests.
//
// What a project chooses (architecture doc section 5: "same FPGA, different jobs"):
//   part      ordering code, e.g. 5CEFA7U19I7N
//   msel      MSEL[4:0] strap: configuration scheme (AS from flash, PS, FPP) and POR delay
//   as_*      Active Serial: width (x1/x4), DCLK, read command
//   images[]  the project's FPGA designs. Which one runs is decided by the bitstream that is
//             loaded (header field `image`, see bitstream.hpp), from flash or over JTAG.
//   pins      FPGA pin -> block signal, per image
//   plls      fractional PLL outputs from clk_in; fabric_clock picks clk_in or pllN.cK
//
// Resource estimates reuse the MAX 10 layer's per-type estimates (LE, M9K, 18x18) and convert
// them: ALM = ceil(LE / 2.65), M10K = M9K, DSP = ceil(mult / 2) (C-11). Any block may give
// res_alm / res_m10k / res_dsp directly (e.g. from a Quartus fit report).
#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "dt/fpga/cyclone5/device.hpp"

namespace dt::fpga::cyclone5 {

using Params = std::map<std::string, std::string>;   // same type as dt::fpga::Params

struct BlockReq {
  std::string id, type;
  uint64_t base = 0;
  Params params;
  int irq = -1;
};

struct PinReq {
  std::string pin;      // device pin name, e.g. PIN_AA1 (free text, C-12)
  std::string block;    // block id in this image
  std::string signal;   // block pin signal, e.g. txd, d3
};

struct ImageConfig {
  std::string name;     // optional, information (shown in events)
  std::vector<BlockReq> blocks;
  std::vector<PinReq> pins;
};

struct PllReq {
  std::string id = "pll1";
  std::vector<double> out_hz;   // c0..c8
  double lock_time_s = 1e-3;    // C-7
};

enum class Scheme { AS, PS, FPP8, FPP16, Invalid };

struct MselInfo {
  Scheme scheme = Scheme::Invalid;
  bool fast_por = true;
  bool decompression_or_aes = false;   // FPP only: MSEL setting that allows compression / AES
};
MselInfo decode_msel(unsigned msel);   // C-5
const char* to_string(Scheme s);

struct Cv5Config {
  std::string part = "5CEFA7U19I7N";
  unsigned msel = 0x12;                // 10010: AS (x1/x4), fast POR
  unsigned as_width = 4;               // 1 | 4 (Quartus setting, carried in the option bits)
  double as_dclk_hz = 12.5e6;          // AS DCLK from the internal oscillator (C-5)
  std::string as_read = "fast_read";   // fast_read (0x0B) | read (0x03); 4-byte variants above 16 MiB
  bool auto_restart = true;            // restart configuration after an error (C-13)
  double por_delay_s = -1;             // < 0: MSEL table maximum (fast 12 ms, standard 300 ms)
  double init_time_s = 1e-3;           // CONF_DONE -> INIT_DONE (C-14)
  double error_pulse_s = 10e-6;        // nSTATUS low before an automatic restart (C-13)
  double clock_hz = 50e6;              // clk_in pin frequency when the port is unbound
  std::string fabric_clock = "clk_in"; // clk_in | <pll id>.c<k>
  unsigned irq_count = 4;
  uint64_t addr_space = 0x10000;
  std::string unmapped = "error";      // error | raz
  std::string unknown_cost = "error";  // error | warn
  std::vector<ImageConfig> images = {ImageConfig{}};
  std::vector<PllReq> plls;
};

struct Usage {
  unsigned alms = 0, m10k = 0, dsp = 0;
  Usage& operator+=(const Usage& o) { alms += o.alms; m10k += o.m10k; dsp += o.dsp; return *this; }
};

// Estimate for one block (MAX 10 traits converted, res_alm/res_m10k/res_dsp applied).
// false if the type has no traits and no res_alm. Throws std::invalid_argument on bad params.
bool estimate(const std::string& type, const Params& p, Usage& out);

struct ImageUsage {
  Usage total;
  std::vector<std::pair<std::string, Usage>> per_block;
};

struct CheckReport {
  std::vector<std::string> errors, warnings;
  PartInfo part;
  MselInfo msel;
  std::vector<ImageUsage> usage;          // per image
  std::vector<std::string> io_pins;       // union of assigned pins, sorted (Cyclone5Fpga io[] order)
  double por_delay_s = 0;
  double as_time_uncompressed_s = 0;      // AS read time of an uncompressed bitstream
  double fabric_ratio = 1.0;              // fabric clock = clk_in * ratio (after PLL lock)
  int fabric_pll = -1;                    // index into plls, -1 = clk_in directly
  bool ok() const { return errors.empty(); }
  std::string text() const;
};

CheckReport check(const Cv5Config& c);

// AS read time of `bytes` bitstream bytes: command + address + dummy at x1, data at as_width.
double as_read_time_s(const Cv5Config& c, uint64_t bytes);

}  // namespace dt::fpga::cyclone5
