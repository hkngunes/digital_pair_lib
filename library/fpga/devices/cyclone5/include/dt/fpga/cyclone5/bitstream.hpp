// SPDX-License-Identifier: Apache-2.0
// Configuration bitstream of the digital twin (MODEL, C-8). A real .rbf/.pof cannot be
// interpreted without the fabric, so the twin uses its own file with the size of the real
// one (configuration time follows from it) and a header that says which project image
// (set of IP blocks) it carries:
//
//   off  size  field (little endian)
//     0     8  magic "DTCV5BS1"
//     8     4  header_bytes = 64
//    12     4  idcode       JTAG IDCODE of the target device (wrong device -> configuration error)
//    16     4  image        index into the project's images[] (which blocks the fabric holds)
//    20     4  usercode     JTAG USERCODE after configuration
//    24     4  flags        bit 0 compressed
//    28     4  total_bytes  whole file including the header
//    32     4  crc32        IEEE CRC-32 of the whole file with this field read as 0
//    36    28  design name  ASCII, NUL padded
//    64     .  payload      deterministic filler (byte k = (k * 167 + 0x5A) & 0xFF, k from 0)
//
// Size: uncompressed = device config_bits / 8; compressed = that * ratio (default 0.5, C-9).
// Bytes are stored in flash in file order; over JTAG every byte is shifted LSB first (C-10).
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace dt::fpga::cyclone5 {

constexpr unsigned kBitstreamHeaderBytes = 64;

struct BitstreamInfo {
  uint32_t idcode = 0;
  uint32_t image = 0;
  uint32_t usercode = 0xFFFFFFFFu;
  bool compressed = false;
  uint32_t total_bytes = 0;
  uint32_t crc32 = 0;
  std::string design;
};

uint32_t crc32_ieee(const uint8_t* p, size_t n, uint32_t crc = 0);

// Builds a bitstream for `device` (DeviceRegistry name, e.g. "5CEA7"). Throws std::invalid_argument.
std::vector<uint8_t> make_bitstream(const std::string& device, uint32_t image, uint32_t usercode = 0xFFFFFFFFu,
                                    bool compressed = false, double ratio = 0.5, const std::string& design = "");

// Header only (first 64 bytes). false + why when the magic or header size is wrong.
bool parse_header(const uint8_t* p, size_t n, BitstreamInfo& out, std::string* why = nullptr);

// Whole file: header, size and CRC. false + why on any error.
bool verify_bitstream(const std::vector<uint8_t>& f, BitstreamInfo& out, std::string* why = nullptr);

}  // namespace dt::fpga::cyclone5
