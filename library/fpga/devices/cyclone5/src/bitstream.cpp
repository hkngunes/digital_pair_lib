// SPDX-License-Identifier: Apache-2.0
#include "dt/fpga/cyclone5/bitstream.hpp"

#include <cmath>
#include <cstring>
#include <stdexcept>

#include "dt/fpga/cyclone5/device.hpp"

namespace dt::fpga::cyclone5 {

namespace {
const char kMagic[8] = {'D', 'T', 'C', 'V', '5', 'B', 'S', '1'};
uint32_t ld32(const uint8_t* p) { return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24; }
void st32(uint8_t* p, uint32_t v) { for (int i = 0; i < 4; ++i) p[i] = uint8_t(v >> (8 * i)); }
const uint32_t* table() {
  static uint32_t t[256];
  static bool init = false;
  if (!init) {
    for (uint32_t i = 0; i < 256; ++i) {
      uint32_t c = i;
      for (int k = 0; k < 8; ++k) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
      t[i] = c;
    }
    init = true;
  }
  return t;
}
}  // namespace

uint32_t crc32_ieee(const uint8_t* p, size_t n, uint32_t crc) {
  const uint32_t* t = table();
  crc = ~crc;
  for (size_t i = 0; i < n; ++i) crc = t[(crc ^ p[i]) & 0xFF] ^ (crc >> 8);
  return ~crc;
}

std::vector<uint8_t> make_bitstream(const std::string& device, uint32_t image, uint32_t usercode, bool compressed,
                                    double ratio, const std::string& design) {
  const DeviceInfo* d = DeviceRegistry::instance().find(device);
  if (!d) throw std::invalid_argument("make_bitstream: unknown device '" + device + "'");
  if (compressed && !(ratio > 0.0 && ratio <= 1.0)) throw std::invalid_argument("make_bitstream: ratio must be in (0, 1]");
  uint64_t n = d->config_bytes();
  if (compressed) n = static_cast<uint64_t>(std::llround(static_cast<double>(n) * ratio));
  if (n < kBitstreamHeaderBytes) n = kBitstreamHeaderBytes;
  if (n > 0xFFFFFFFFull) throw std::invalid_argument("make_bitstream: too large");
  std::vector<uint8_t> f(n);
  for (uint64_t k = kBitstreamHeaderBytes; k < n; ++k) f[k] = uint8_t(((k - kBitstreamHeaderBytes) * 167u + 0x5Au) & 0xFFu);
  std::memcpy(f.data(), kMagic, 8);
  st32(&f[8], kBitstreamHeaderBytes);
  st32(&f[12], d->idcode);
  st32(&f[16], image);
  st32(&f[20], usercode);
  st32(&f[24], compressed ? 1u : 0u);
  st32(&f[28], static_cast<uint32_t>(n));
  st32(&f[32], 0);
  for (size_t i = 0; i < 28 && i < design.size(); ++i) f[36 + i] = static_cast<uint8_t>(design[i]);
  st32(&f[32], crc32_ieee(f.data(), f.size()));
  return f;
}

bool parse_header(const uint8_t* p, size_t n, BitstreamInfo& o, std::string* why) {
  auto no = [&](const char* w) { if (why) *why = w; return false; };
  if (n < kBitstreamHeaderBytes) return no("shorter than the 64-byte header");
  if (std::memcmp(p, kMagic, 8) != 0) return no("no bitstream header (magic DTCV5BS1 missing; erased flash reads 0xFF)");
  if (ld32(p + 8) != kBitstreamHeaderBytes) return no("unsupported header size");
  o.idcode = ld32(p + 12);
  o.image = ld32(p + 16);
  o.usercode = ld32(p + 20);
  o.compressed = (ld32(p + 24) & 1u) != 0;
  o.total_bytes = ld32(p + 28);
  o.crc32 = ld32(p + 32);
  o.design.clear();
  for (size_t i = 36; i < 64 && p[i]; ++i) o.design += static_cast<char>(p[i]);
  if (o.total_bytes < kBitstreamHeaderBytes) return no("total_bytes smaller than the header");
  return true;
}

bool verify_bitstream(const std::vector<uint8_t>& f, BitstreamInfo& o, std::string* why) {
  if (!parse_header(f.data(), f.size(), o, why)) return false;
  if (f.size() < o.total_bytes) {
    if (why) *why = "truncated: " + std::to_string(f.size()) + " of " + std::to_string(o.total_bytes) + " bytes";
    return false;
  }
  uint8_t zero[4] = {0, 0, 0, 0};
  uint32_t c = crc32_ieee(f.data(), 32);
  c = crc32_ieee(zero, 4, c);
  c = crc32_ieee(f.data() + 36, o.total_bytes - 36, c);
  if (c != o.crc32) {
    if (why) *why = "CRC error";
    return false;
  }
  return true;
}

}  // namespace dt::fpga::cyclone5
