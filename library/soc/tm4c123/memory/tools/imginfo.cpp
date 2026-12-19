// SPDX-License-Identifier: Apache-2.0
// tm4c123_imginfo <file>: show what the loader sees in a firmware file
// (format, segments, entry, vector table, symbol count). Useful before putting
// a file in the flash folder.
#include <cstdio>
#include <cstring>

#include "dt/soc/tm4c123/memory/flash_dir.hpp"
#include "dt/soc/tm4c123/memory/image.hpp"

using namespace dt::soc::tm4c123::memory;

int main(int argc, char** argv) {
  if (argc < 2) { std::fprintf(stderr, "usage: %s <firmware file> [bin_base]\n", argv[0]); return 2; }
  const uint32_t base = argc > 2 ? static_cast<uint32_t>(std::strtoul(argv[2], nullptr, 0)) : 0;
  Image img;
  std::string err;
  if (!load_image(argv[1], img, &err, base)) { std::fprintf(stderr, "error: %s\n", err.c_str()); return 1; }
  std::printf("format : %s\n", format_name(img.format));
  if (img.entry) std::printf("entry  : 0x%08X %s\n", *img.entry, img.symbols.describe(*img.entry & ~1u).c_str());
  for (auto& s : img.segments)
    std::printf("segment: 0x%08X..0x%08X %6zu bytes %s\n", s.addr,
                static_cast<uint32_t>(s.addr + s.data.size() - 1), s.data.size(), s.name.c_str());
  for (auto& s : img.segments)
    if (s.addr == 0 && s.data.size() >= 8) {
      uint32_t sp, pc;
      std::memcpy(&sp, s.data.data(), 4);
      std::memcpy(&pc, s.data.data() + 4, 4);
      std::printf("vectors: SP=0x%08X reset=0x%08X %s\n", sp, pc, img.symbols.describe(pc & ~1u).c_str());
    }
  std::printf("symbols: %zu\n", img.symbols.all().size());
  Flash f;
  std::vector<Segment> sram;
  if (!program_image(f, img, "sectors", false, &sram, &err)) { std::printf("fit    : NO - %s\n", err.c_str()); return 1; }
  std::printf("fit    : OK for TM4C123GH6PM%s\n", sram.empty() ? "" : " (has SRAM segments)");
  return 0;
}
