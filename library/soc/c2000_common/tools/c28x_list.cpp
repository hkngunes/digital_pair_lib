// SPDX-License-Identifier: Apache-2.0
// c28x_list: code listing of a C28x program file for the debugger window
// (library/monitor/gui/dt_monitor.py, /api/code). There is no public objdump for the C28x; this
// uses the model's own loader (TI ELF, COFF, hex, S-record, TI-TXT, bin) and disassembler.
//
//   c28x_list [--fpu64] file.out
// Output, one record per line, word addresses in hex:
//   F <format>                          elf | coff | hex | ...
//   E <addr>                            entry point, if the file has one
//   S <addr> <size in words> <F|O> <name>   symbol: function or data
//   I <addr> <length in words> <text>   instruction (".word" for what is not one)
// ELF code is listed at its run address (p_vaddr): functions that start-up code copies to RAM
// appear where they execute. Where the file marks code sections only those are listed; other
// formats do not tell code from constants, so tables appear as instructions there.
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "dt/cpu/c28x/core.hpp"
#include "dt/soc/c2000/loader.hpp"

using namespace dt::cpu::c28x;
using namespace dt::soc::c2000;

namespace {

struct Region { uint32_t base; std::vector<uint16_t> w; bool marked; };   // marked: a code section

struct Mem : MemoryPort {
  std::vector<Region> regions;
  const Region* find(uint32_t a) const {
    for (auto& r : regions) if (a >= r.base && a - r.base < r.w.size()) return &r;
    return nullptr;
  }
  bool read16(uint32_t a, uint16_t& v, Access) override {
    const Region* r = find(a);
    v = r ? r->w[a - r->base] : 0;
    return r != nullptr;
  }
  bool write16(uint32_t, uint16_t, Access) override { return false; }
};

uint32_t rd(const std::vector<uint8_t>& d, size_t o, int n) {
  uint32_t v = 0;
  for (int i = 0; i < n && o + size_t(i) < d.size(); ++i) v |= uint32_t(d[o + size_t(i)]) << (8 * i);
  return v;
}

// Code of an ELF at its run address: the executable sections, or every segment if none is marked.
void elf_regions(const std::vector<uint8_t>& d, std::vector<Region>& out) {
  auto take = [&](uint32_t base, size_t off, size_t bytes, bool marked) {
    if (!bytes || off > d.size() || bytes > d.size() - off) return;
    Region r{base, {}, marked};
    for (size_t k = 0; k + 1 < bytes; k += 2) r.w.push_back(uint16_t(rd(d, off + k, 2)));
    out.push_back(std::move(r));
  };
  const uint32_t shoff = rd(d, 32, 4), shsz = rd(d, 46, 2), shn = rd(d, 48, 2);
  if (shoff && shsz >= 40)
    for (uint32_t i = 0; i < shn; ++i) {
      const size_t s = shoff + size_t(i) * shsz;
      const uint32_t type = rd(d, s + 4, 4), flags = rd(d, s + 8, 4);
      if (type == 1 && (flags & 4)) take(rd(d, s + 12, 4), rd(d, s + 16, 4), rd(d, s + 20, 4), true);   // PROGBITS, EXECINSTR
    }
  if (!out.empty()) return;
  const uint32_t phoff = rd(d, 28, 4), phsz = rd(d, 42, 2), phn = rd(d, 44, 2);
  for (uint32_t i = 0; i < phn; ++i) {
    const size_t p = phoff + size_t(i) * phsz;
    if (rd(d, p, 4) == 1) take(rd(d, p + 8, 4), rd(d, p + 4, 4), rd(d, p + 16, 4), false);
  }
}

bool starts(const char* k, const char* p) { return std::strncmp(k, p, std::strlen(p)) == 0; }

// Where an instruction can go next: branch target (if fixed) and whether the next one follows.
void flow(const Decoded& d, uint32_t a, std::vector<uint32_t>& to) {
  const std::string k = mnemonic_key(d);
  auto rel = [&](int32_t o) { to.push_back((a + uint32_t(o)) & kAddrMask); };
  bool falls = true;
  if (k == "SB") { rel(int8_t(d.imm)); falls = d.cond != 15; }
  else if (starts(k.c_str(), "SBF_")) rel(int8_t(d.imm));
  else if (k == "B" || k == "BF") { rel(int16_t(d.imm)); falls = d.cond != 15; }
  else if (k == "BANZ" || k == "BAR") rel(int16_t(d.imm));
  else if (k == "LB") { to.push_back(d.imm & kAddrMask); falls = false; }
  else if (k == "LCR" || k == "LC" || k == "FFC") to.push_back(d.imm & kAddrMask);
  else if (k == "LB_XAR7" || k == "LRETR" || k == "LRET" || k == "LRETE" || k == "IRET" || starts(k.c_str(), "ITRAP")) falls = false;
  if (falls) to.push_back((a + d.len) & kAddrMask);
}

}  // namespace

int main(int argc, char** argv) {
  bool fpu64 = false;
  std::string path;
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--fpu64")) fpu64 = true;
    else path = argv[i];
  }
  if (path.empty()) { std::fprintf(stderr, "usage: c28x_list [--fpu64] file.out|.hex|.bin\n"); return 2; }
  Image img;
  std::string err;
  if (!load_image_file(path, img, err)) { std::fprintf(stderr, "c28x_list: %s: %s\n", path.c_str(), err.c_str()); return 1; }

  Mem m;
  if (img.format == ImageFormat::Elf) {
    std::ifstream f(path, std::ios::binary);
    const std::vector<uint8_t> d((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    elf_regions(d, m.regions);
  }
  if (m.regions.empty()) for (auto& c : img.chunks) m.regions.push_back({c.addr, c.words, false});
  std::sort(m.regions.begin(), m.regions.end(), [](const Region& a, const Region& b) { return a.base < b.base; });

  std::printf("F %s\n", format_name(img.format));
  if (img.has_entry) std::printf("E %x\n", img.entry);
  std::vector<uint32_t> work;
  if (img.has_entry) work.push_back(img.entry);
  std::vector<Symbol> syms = img.symbols;
  std::stable_sort(syms.begin(), syms.end(), [](const Symbol& a, const Symbol& b) { return a.addr < b.addr; });
  for (auto& s : syms) {
    if (s.name.empty() || s.name.find_first_of(" \n\t") != std::string::npos) continue;
    std::printf("S %x %x %c %s\n", s.addr, s.size, s.is_func ? 'F' : 'O', s.name.c_str());
    if (s.is_func) work.push_back(s.addr);
  }
  for (auto& r : m.regions) if (r.marked || !img.has_entry) work.push_back(r.base);

  // 1. Follow the program from its entry and functions: these are instruction starts for certain.
  std::map<uint32_t, Decoded> sure;
  std::set<uint32_t> second;   // second words of sure instructions
  while (!work.empty()) {
    const uint32_t a = work.back();
    work.pop_back();
    if (sure.count(a) || second.count(a) || !m.find(a)) continue;
    uint16_t w1 = 0, w2 = 0;
    m.read16(a, w1, {});
    m.read16(a + 1, w2, {});
    const Decoded d = decode(w1, w2, true, fpu64);
    if (!d.len || (d.len == 2 && sure.count(a + 1))) continue;
    sure[a] = d;
    if (d.len == 2) second.insert(a + 1);
    flow(d, a, work);
  }
  // 2. The rest (code reached through pointers, interrupt handlers) front to back in between.
  for (auto& r : m.regions) {
    const uint32_t end = r.base + uint32_t(r.w.size());
    for (uint32_t a = r.base; a < end;) {
      auto it = sure.find(a);
      Decoded d;
      if (it != sure.end()) d = it->second;
      else {
        const uint16_t w1 = r.w[a - r.base], w2 = a + 1 < end ? r.w[a + 1 - r.base] : 0;
        d = decode(w1, w2, true, fpu64);
        d.w1 = w1;
        if (d.len == 2 && (a + 1 >= end || sure.count(a + 1))) d.len = 0;   // runs into certain code: data
      }
      std::printf("I %x %u %s\n", a, d.len ? d.len : 1u, format(d, a).c_str());
      a += d.len ? d.len : 1;
    }
  }
  return 0;
}
