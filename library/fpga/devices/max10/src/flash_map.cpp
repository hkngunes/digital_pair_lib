// SPDX-License-Identifier: Apache-2.0
#include "dt/fpga/max10/flash_map.hpp"

#include <stdexcept>

namespace dt::fpga::max10 {

ConfigMode parse_config_mode(const std::string& s) {
  if (s == "single_compressed") return ConfigMode::SingleCompressed;
  if (s == "single_uncompressed") return ConfigMode::SingleUncompressed;
  if (s == "single_compressed_meminit") return ConfigMode::SingleCompressedMemInit;
  if (s == "single_uncompressed_meminit") return ConfigMode::SingleUncompressedMemInit;
  if (s == "dual_compressed") return ConfigMode::DualCompressed;
  throw std::invalid_argument("max10: config_mode '" + s +
                              "' unknown; use single_compressed, single_uncompressed, single_compressed_meminit, "
                              "single_uncompressed_meminit or dual_compressed");
}

const char* to_string(ConfigMode m) {
  switch (m) {
    case ConfigMode::SingleCompressed: return "single_compressed";
    case ConfigMode::SingleUncompressed: return "single_uncompressed";
    case ConfigMode::SingleCompressedMemInit: return "single_compressed_meminit";
    case ConfigMode::SingleUncompressedMemInit: return "single_uncompressed_meminit";
    case ConfigMode::DualCompressed: return "dual_compressed";
  }
  return "?";
}

std::vector<Sector> flash_sectors(const DeviceInfo& d, ConfigMode m, bool compact) {
  // CFM1/CFM2 use per mode (UFM UG "On-Chip Flash parameters": single uncompressed frees CFM2,
  // single compressed frees CFM1+CFM2; meminit and dual rows are M-6 assumptions).
  SectorUse cfm1 = SectorUse::Image0, cfm2 = SectorUse::Image0;
  switch (m) {
    case ConfigMode::SingleCompressed: cfm1 = SectorUse::Ufm; cfm2 = SectorUse::Ufm; break;
    case ConfigMode::SingleUncompressed: cfm1 = SectorUse::Image0; cfm2 = SectorUse::Ufm; break;
    case ConfigMode::SingleCompressedMemInit: cfm1 = SectorUse::Image0; cfm2 = SectorUse::Ufm; break;
    case ConfigMode::SingleUncompressedMemInit: cfm1 = SectorUse::Image0; cfm2 = SectorUse::Image0; break;
    case ConfigMode::DualCompressed: cfm1 = SectorUse::Image1; cfm2 = SectorUse::Image1; break;
  }
  const SectorUse ufm = compact ? SectorUse::Image0 : SectorUse::Ufm;
  if (compact) {
    if (cfm1 == SectorUse::Ufm) cfm1 = SectorUse::Image0;
    if (cfm2 == SectorUse::Ufm) cfm2 = SectorUse::Image0;
  }
  const struct { const char* n; unsigned id; unsigned pages; SectorUse use; } t[] = {
      {"UFM1", 1, d.flash.ufm1_pages, ufm}, {"UFM0", 2, d.flash.ufm0_pages, ufm},
      {"CFM2", 3, d.flash.cfm2_pages, cfm2}, {"CFM1", 4, d.flash.cfm1_pages, cfm1},
      {"CFM0", 5, d.flash.cfm0_pages, SectorUse::Image0}};
  std::vector<Sector> v;
  uint64_t a = 0;
  for (auto& e : t) {
    if (e.pages == 0) continue;
    Sector s;
    s.name = e.n; s.id = e.id; s.pages = e.pages; s.use = e.use;
    s.start = a; s.size = uint64_t(e.pages) * d.flash.page_bytes;
    a += s.size;
    v.push_back(s);
  }
  return v;
}

uint64_t ufm_bytes(const std::vector<Sector>& s) {
  uint64_t end = 0;
  for (auto& x : s) {
    if (x.use != SectorUse::Ufm) break;   // UFM is the leading run of sectors
    end = x.start + x.size;
  }
  return end;
}

const Sector* sector_at(const std::vector<Sector>& s, uint64_t a) {
  for (auto& x : s)
    if (a >= x.start && a < x.start + x.size) return &x;
  return nullptr;
}
const Sector* sector_by_id(const std::vector<Sector>& s, unsigned id) {
  for (auto& x : s)
    if (x.id == id) return &x;
  return nullptr;
}

}  // namespace dt::fpga::max10
