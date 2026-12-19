// SPDX-License-Identifier: Apache-2.0
// Project configuration of a MAX 10 device and its checker. Plain C++ (no SystemC), so the
// same rules run in the SystemC model (Max10Fpga throws on errors), in the command-line
// checker (tools/max10_check) and in tests.
//
// What a project chooses (architecture doc section 5: "same FPGA, different jobs"):
//   part         ordering code, e.g. 10M16SAU169C8G (device, supply, features, package, grade)
//   config_mode  internal configuration mode (flash split between images and UFM)
//   images[0/1]  blocks placed in each configuration image (dual boot: image 1 may differ)
//   pins         FPGA pin -> block signal, per image
//   plls         PLL outputs from the clk_in pin; fabric_clock picks clk_in or pllN.cK
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "dt/fpga/max10/device.hpp"
#include "dt/fpga/max10/flash_map.hpp"
#include "dt/fpga/max10/pll.hpp"
#include "dt/fpga/max10/resources.hpp"

namespace dt::fpga::max10 {

struct BlockReq {                 // mirrors dt::fpga::BlockSpec
  std::string id, type;
  uint64_t base = 0;
  Params params;
  int irq = -1;
};

struct PinReq {
  std::string pin;                // device pin name, e.g. PIN_A2 (free text, see notes)
  std::string block;              // block id in this image
  std::string signal;             // block pin signal, e.g. txd, d3
};

struct ImageConfig {
  bool valid = true;              // false: image is corrupt -> configuration falls back / fails
  std::vector<BlockReq> blocks;
  std::vector<PinReq> pins;
};

struct PllReq {
  std::string id = "pll1";        // referred to as pll1.c0 ...
  std::vector<double> out_hz;     // c0..c4
  double tolerance_ppm = 0;
  double lock_time_s = 1e-3;      // M-8
};

struct Max10Config {
  std::string part = "10M16SAU169C8G";
  std::string config_mode = "single_compressed";
  int config_sel = 0;             // CONFIG_SEL level when the pin port is unbound
  double config_time_s = -1;      // < 0: device table maximum for the mode (unencrypted)
  double por_delay_s = 0;         // power-on reset hold before configuration starts (M-9)
  double clock_hz = 50e6;         // clk_in pin frequency when the port is unbound
  std::string fabric_clock = "clk_in";   // clk_in | <pll id>.c<k>
  unsigned irq_count = 4;
  uint64_t addr_space = 0x10000;
  std::string unmapped = "error"; // error | raz
  std::string unknown_cost = "error";    // error | warn: block type without resource estimate
  double die_temp_c = 25.0;       // ADC temperature sensor value when die_temp is unbound
  double adc_vref = 2.5;          // ADC reference voltage (internal 2.5 V, M-10)
  std::string ufm_init_file;      // optional raw binary loaded at flash address 0
  std::string ufm_persist_file;   // optional: loaded at start if it exists, saved at end
  std::vector<ImageConfig> images = {ImageConfig{}};
  std::vector<PllReq> plls;
};

struct ImageUsage {
  Usage total;
  std::vector<std::pair<std::string, Usage>> per_block;
};

struct CheckReport {
  std::vector<std::string> errors, warnings;
  PartInfo part;
  ConfigMode mode = ConfigMode::SingleCompressed;
  std::vector<Sector> sectors;
  uint64_t ufm_bytes = 0;
  std::vector<ImageUsage> usage;          // per image
  std::vector<std::string> io_pins;       // union of assigned pins, sorted (Max10Fpga io[] order)
  std::vector<PllSolution> plls;          // per PllReq
  double fabric_ratio = 1.0;              // fabric clock = clk_in * ratio (after PLL lock)
  int fabric_pll = -1;                    // index into plls, -1 = clk_in directly
  double config_time_s = 0;
  bool ok() const { return errors.empty(); }
  std::string text() const;               // human readable summary + errors
};

CheckReport check(const Max10Config& c);

}  // namespace dt::fpga::max10
