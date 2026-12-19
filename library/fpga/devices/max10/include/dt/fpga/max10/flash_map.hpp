// SPDX-License-Identifier: Apache-2.0
// MAX 10 on-chip flash: sectors and how the internal configuration mode splits them between
// configuration images (CFM) and user flash (UFM). Plain C++.
//
// Flash address order (byte addresses of the On-Chip Flash IP data interface):
//   sector id 1 UFM1, 2 UFM0, 3 CFM2, 4 CFM1, 5 CFM0   (M-6: order and ids from the UFM UG
//   sector tables, start addresses computed from the page counts of device.yaml)
// UFM is always the contiguous range [0, ufm_bytes): UFM1, UFM0 and the CFM sectors the mode frees.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "dt/fpga/max10/device.hpp"

namespace dt::fpga::max10 {

enum class ConfigMode { SingleCompressed, SingleUncompressed, SingleCompressedMemInit,
                        SingleUncompressedMemInit, DualCompressed };

ConfigMode parse_config_mode(const std::string& s);   // single_compressed | ... | dual_compressed
const char* to_string(ConfigMode m);
inline bool is_dual(ConfigMode m) { return m == ConfigMode::DualCompressed; }
inline bool has_meminit(ConfigMode m) {
  return m == ConfigMode::SingleCompressedMemInit || m == ConfigMode::SingleUncompressedMemInit;
}

enum class SectorUse { Ufm, Image0, Image1 };

struct Sector {
  std::string name;   // UFM1 UFM0 CFM2 CFM1 CFM0
  unsigned id = 0;    // 1..5 (CSR sector-erase / protection bit number)
  uint64_t start = 0, size = 0;
  unsigned pages = 0;
  SectorUse use = SectorUse::Ufm;
};

// Sectors with at least one page, in address order. `compact` parts have no UFM (M-5):
// their UFM sectors are still listed but marked Image0 (inaccessible).
std::vector<Sector> flash_sectors(const DeviceInfo& d, ConfigMode m, bool compact = false);
uint64_t ufm_bytes(const std::vector<Sector>& s);       // size of the user-flash window
const Sector* sector_at(const std::vector<Sector>& s, uint64_t addr);
const Sector* sector_by_id(const std::vector<Sector>& s, unsigned id);

}  // namespace dt::fpga::max10
