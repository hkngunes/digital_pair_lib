// SPDX-License-Identifier: Apache-2.0
// Host shim that lets TI C2000Ware f2838x driverlib sources (can.c, emif.h, mcan.c)
// run against the models: HWREG/HWREGH/HWREG_BP/HWREGB and HW_RD/WR_REG32 become
// calls into a small address map. C28x word addresses are used as in driverlib.
//
//  - byte peripherals (DCAN, MCAN): word offset = byte offset (byte_peripheral.hpp);
//    HWREG/HWREG_BP = one 4-byte access, HWREGH = 2 bytes, HWREGB = 1 byte.
//  - word peripherals (EMIF, EMIFxCONFIG): 16-bit words; a 32-bit access is two
//    16-bit accesses, low word first (C28x peripheral bus).
//  - external memory windows (EMIF chip selects): a DeviceBase-style ExtMem hook,
//    16-bit words, a 32-bit access is two of them.
//  - anything else: plain RAM (a map of words), e.g. CLKSRCCTL2.
// Every access lets `access_ps` of simulated time pass and calls `run_until`, so
// driverlib polling loops (BUSY bits, status waits) see time move.
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <vector>

#include "dt/soc/c2000/periph.hpp"
#include "dt/soc/f28388d/byte_peripheral.hpp"

namespace dtshim {

using Ps = uint64_t;

using ExtMem = std::function<bool(uint32_t waddr, uint16_t& v, bool write)>;

struct Region {
  uint32_t base = 0, words = 0;
  dt::soc::f28388d::BytePeripheral* bp = nullptr;
  dt::soc::c2000::Peripheral* wp = nullptr;
  ExtMem ext;
};

struct World {
  std::vector<Region> regions;
  std::map<uint32_t, uint16_t> ram;
  Ps now = 0;
  Ps access_ps = 50000;                // 50 ns per CPU access
  std::function<void(Ps)> run_until;   // advance models and buses to `now`
  uint64_t accesses = 0;
  bool eallow = true;

  void map_bytes(uint32_t base, uint32_t words, dt::soc::f28388d::BytePeripheral& p) { regions.push_back({base, words, &p, nullptr}); }
  void map_words(uint32_t base, uint32_t words, dt::soc::c2000::Peripheral& p) { regions.push_back({base, words, nullptr, &p}); }
  void map_ext(uint32_t base, uint32_t words, ExtMem fn) { regions.push_back({base, words, nullptr, nullptr, std::move(fn)}); }
  const Region* find(uint32_t a) const {
    for (const auto& r : regions) if (a - r.base < r.words) return &r;
    return nullptr;
  }
  void tick() {
    ++accesses;
    now += access_ps;
    if (run_until) run_until(now);
  }
  uint16_t w16(const Region* r, uint32_t a, bool write, uint16_t v) {
    if (r && r->ext) {
      uint16_t x = v;
      r->ext(a, x, write);
      return write ? 0 : x;
    }
    if (r && r->wp) {
      dt::soc::c2000::BusCtx c; c.eallow = eallow;
      if (write) { r->wp->write(a - r->base, v, c); return 0; }
      return r->wp->read(a - r->base, c);
    }
    if (write) { ram[a] = v; return 0; }
    auto it = ram.find(a);
    return it == ram.end() ? 0 : it->second;
  }
  // size in bytes: 4, 2 or 1
  uint32_t read(uint32_t a, unsigned size) {
    tick();
    const Region* r = find(a);
    if (r && r->bp) return r->bp->read(a - r->base, size, now);
    if (size == 4) return uint32_t(w16(r, a, false, 0)) | uint32_t(w16(r, a + 1, false, 0)) << 16;
    const uint16_t v = w16(r, a, false, 0);
    return size == 1 ? (v & 0xFFu) : v;
  }
  void write(uint32_t a, uint32_t v, unsigned size) {
    tick();
    const Region* r = find(a);
    if (r && r->bp) { r->bp->write(a - r->base, v, size, now); return; }
    if (size == 4) { w16(r, a, true, uint16_t(v)); w16(r, a + 1, true, uint16_t(v >> 16)); return; }
    if (size == 1) v = (w16(r, a, false, 0) & 0xFF00u) | (v & 0xFFu);  // __byte on a word location
    w16(r, a, true, uint16_t(v));
  }
};

inline World& world() { static World w; return w; }

template <unsigned N>
struct Reg {
  uint32_t a;
  operator uint32_t() const { return world().read(a, N); }
  uint32_t get() const { return world().read(a, N); }
  Reg& operator=(uint32_t v) { world().write(a, v, N); return *this; }
  Reg& operator=(const Reg& o) { world().write(a, o.get(), N); return *this; }
  Reg& operator|=(uint32_t v) { world().write(a, get() | v, N); return *this; }
  Reg& operator&=(uint32_t v) { world().write(a, get() & v, N); return *this; }
  Reg& operator^=(uint32_t v) { world().write(a, get() ^ v, N); return *this; }
};

}  // namespace dtshim
