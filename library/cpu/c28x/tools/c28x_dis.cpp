// SPDX-License-Identifier: Apache-2.0
// c28x_dis: disassemble raw little-endian 16-bit words.
//   c28x_dis [--fpu64] file.bin [start_word_addr]      (binary, LE words)
//   c28x_dis [--fpu64] -w 0x2828 0x1234 ...            (words on the command line)
// --fpu64: also decode the FPU64 (double precision, F2838x) instructions.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "dt/cpu/c28x/core.hpp"

using namespace dt::cpu::c28x;

struct VecMem : MemoryPort {
  std::vector<uint16_t> w;
  uint32_t base = 0;
  bool read16(uint32_t a, uint16_t& v, Access) override {
    v = (a >= base && a - base < w.size()) ? w[a - base] : 0;
    return true;
  }
  bool write16(uint32_t, uint16_t, Access) override { return false; }
};

int main(int argc, char** argv) {
  VecMem m;
  bool fpu64 = false;
  if (argc >= 2 && std::strcmp(argv[1], "--fpu64") == 0) { fpu64 = true; --argc; ++argv; }
  if (argc >= 2 && std::strcmp(argv[1], "-w") == 0) {
    for (int i = 2; i < argc; ++i) m.w.push_back(uint16_t(std::strtoul(argv[i], nullptr, 0)));
  } else if (argc >= 2) {
    FILE* f = std::fopen(argv[1], "rb");
    if (!f) { std::perror(argv[1]); return 1; }
    unsigned char b[2];
    while (std::fread(b, 1, 2, f) == 2) m.w.push_back(uint16_t(b[0] | (b[1] << 8)));
    std::fclose(f);
    if (argc >= 3) m.base = uint32_t(std::strtoul(argv[2], nullptr, 0));
  } else {
    std::fprintf(stderr, "usage: c28x_dis [--fpu64] file.bin [base] | [--fpu64] -w words...\n");
    return 2;
  }
  uint32_t a = m.base;
  while (a < m.base + m.w.size()) {
    unsigned len = 1;
    std::string t = disassemble(m, a, &len, true, fpu64);
    std::printf("%06x\t", a);
    for (unsigned i = 0; i < 2; ++i)
      if (i < len) std::printf("%04x ", m.w[a - m.base + i]); else std::printf("     ");
    std::printf("\t%s\n", t.c_str());
    a += len;
  }
  return 0;
}
