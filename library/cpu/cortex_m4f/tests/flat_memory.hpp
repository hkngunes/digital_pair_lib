// SPDX-License-Identifier: Apache-2.0
// Test/runner helper: sparse flat memory implementing MemoryPort, plus a minimal
// ELF32 loader (PT_LOAD segments). NOT the board's memory model (the memory/flash
// component owns that); only for unit tests and tools/m4f_run.
#pragma once

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "dt/cpu/cortex_m4f/core.hpp"

namespace dt::cpu::cortex_m4f::test {

class FlatMemory : public MemoryPort {
 public:
  struct Region { uint32_t base; std::vector<uint8_t> data; bool writable; std::string name; };
  void add(uint32_t base, uint32_t size, bool writable, std::string name) {
    regions_.push_back({base, std::vector<uint8_t>(size, 0), writable, std::move(name)});
  }
  Region* find(uint32_t a) {
    for (auto& r : regions_) if (a >= r.base && a - r.base < r.data.size()) return &r;
    return nullptr;
  }
  bool read(uint32_t addr, unsigned size, uint32_t& v, const MemAttrs&) override {
    ++reads;
    Region* r = find(addr);
    if (!r || addr - r->base + size > r->data.size()) return false;
    const uint8_t* p = &r->data[addr - r->base];
    v = 0;
    for (unsigned i = 0; i < size; ++i) v |= static_cast<uint32_t>(p[i]) << (8 * i);
    return true;
  }
  bool write(uint32_t addr, unsigned size, uint32_t v, const MemAttrs& a) override {
    ++writes;
    Region* r = find(addr);
    if (!r || addr - r->base + size > r->data.size()) return false;
    if (!r->writable && !a.debug) return false;
    uint8_t* p = &r->data[addr - r->base];
    for (unsigned i = 0; i < size; ++i) p[i] = static_cast<uint8_t>(v >> (8 * i));
    return true;
  }
  uint8_t* direct(uint32_t addr, bool for_write, uint32_t& s, uint32_t& e) override {
    if (!dmi) return nullptr;
    Region* r = find(addr);
    if (!r || (for_write && !r->writable)) return nullptr;
    s = r->base; e = r->base + static_cast<uint32_t>(r->data.size()) - 1;
    return r->data.data();
  }
  void poke(uint32_t addr, const void* src, size_t n) {
    const uint8_t* p = static_cast<const uint8_t*>(src);
    for (size_t i = 0; i < n; ++i) { Region* r = find(addr + static_cast<uint32_t>(i)); if (r) r->data[addr + i - r->base] = p[i]; }
  }
  uint32_t peek32(uint32_t addr) { uint32_t v = 0; MemAttrs a; a.debug = true; read(addr, 4, v, a); return v; }
  void poke32(uint32_t addr, uint32_t v) { poke(addr, &v, 4); }
  void poke16(uint32_t addr, uint16_t v) { poke(addr, &v, 2); }

  // Load PT_LOAD segments of an ELF32 little-endian file. Returns entry or 0 on failure.
  uint32_t load_elf(const std::string& path, std::map<std::string, uint32_t>* symbols = nullptr) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return 0;
    std::vector<uint8_t> b((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    auto u16 = [&](size_t o) { return static_cast<uint32_t>(b[o] | (b[o + 1] << 8)); };
    auto u32 = [&](size_t o) { return static_cast<uint32_t>(b[o] | (b[o + 1] << 8) | (b[o + 2] << 16) | (static_cast<uint32_t>(b[o + 3]) << 24)); };
    if (b.size() < 52 || std::memcmp(b.data(), "\x7f" "ELF", 4) != 0 || b[4] != 1 || b[5] != 1) return 0;
    const uint32_t phoff = u32(28), phnum = u16(44), phent = u16(42);
    for (uint32_t i = 0; i < phnum; ++i) {
      const size_t ph = phoff + i * phent;
      if (u32(ph) != 1) continue;                     // PT_LOAD
      const uint32_t off = u32(ph + 4), paddr = u32(ph + 12), filesz = u32(ph + 16);
      poke(paddr, &b[off], filesz);
    }
    if (symbols) {
      const uint32_t shoff = u32(32), shnum = u16(48), shent = u16(46);
      for (uint32_t i = 0; i < shnum; ++i) {
        const size_t sh = shoff + i * shent;
        if (u32(sh + 4) != 2) continue;               // SHT_SYMTAB
        const uint32_t off = u32(sh + 16), size = u32(sh + 20), link = u32(sh + 24);
        const size_t strsh = shoff + link * shent;
        const uint32_t stroff = u32(strsh + 16);
        for (uint32_t s = off; s + 16 <= off + size; s += 16) {
          const char* nm = reinterpret_cast<const char*>(&b[stroff + u32(s)]);
          if (*nm) (*symbols)[nm] = u32(s + 4);
        }
      }
    }
    return u32(24);
  }

  bool dmi = true;
  uint64_t reads = 0, writes = 0;
  std::vector<Region> regions_;
};

}  // namespace dt::cpu::cortex_m4f::test
