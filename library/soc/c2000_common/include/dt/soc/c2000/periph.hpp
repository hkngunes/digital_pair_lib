// SPDX-License-Identifier: Apache-2.0
// C2000 peripheral building blocks (plain C++, no SystemC), shared by every C28x
// device model (F28379D, F28388D ...).
//
// The C28x data bus is 16-bit word addressed. Every peripheral here sees WORD
// offsets from the start of its frame and 16-bit accesses; a 32-bit CPU access is
// two 16-bit accesses (low word first), as on the device's peripheral bus.
// Time is handed to peripherals in picoseconds (`advance`), so each one can run
// from its own clock (SYSCLK, LSPCLK, oscillators) as on the device.
#pragma once

#include <algorithm>
#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace dt::soc::c2000 {

constexpr uint64_t kPsPerS = 1000000000000ull;

struct BusCtx {
  bool eallow = false;   // CPU ST1.EALLOW at the time of the write
  bool debug = false;    // debugger/loader access: no side effects, protection ignored
};

class Peripheral {
 public:
  virtual ~Peripheral() = default;
  virtual const char* kind() const = 0;
  virtual uint16_t read(uint32_t off, const BusCtx& c) = 0;
  virtual void write(uint32_t off, uint16_t v, const BusCtx& c) = 0;
  virtual void reset() {}
  // Let `ps` picoseconds of simulated time pass.
  virtual void advance(uint64_t /*ps*/) {}
  // Picoseconds until the next internal event (interrupt, end of a frame), or ~0.
  virtual uint64_t ps_to_event() const { return ~uint64_t(0); }
};

// Generic 16-bit register bank with reset values, writable masks, EALLOW
// protection and optional hooks. Unlisted offsets read 0 and ignore writes
// (the device returns 0 for reserved locations; reported as an event by Device).
class RegBank16 : public Peripheral {
 public:
  struct Reg {
    std::string name;
    uint16_t value = 0, reset = 0;
    uint16_t wmask = 0xFFFF;
    bool eallow = false;            // write needs EALLOW
    std::function<uint16_t(uint16_t stored)> on_read;     // value seen by software
    std::function<void(uint16_t& stored, uint16_t v)> on_write;  // default: masked store
  };
  explicit RegBank16(const char* kind, bool eallow_default = false) : kind_(kind), eallow_default_(eallow_default) {}
  const char* kind() const override { return kind_; }
  Reg& add(uint32_t off, std::string name, uint16_t reset = 0, uint16_t wmask = 0xFFFF) {
    Reg& r = regs_[off];
    r.name = std::move(name);
    r.value = r.reset = reset;
    r.wmask = wmask;
    r.eallow = eallow_default_;
    return r;
  }
  // 32-bit register as two words (LSW at off).
  void add32(uint32_t off, const std::string& name, uint32_t reset = 0, uint32_t wmask = 0xFFFFFFFFu) {
    add(off, name + "_L", uint16_t(reset), uint16_t(wmask));
    add(off + 1, name + "_H", uint16_t(reset >> 16), uint16_t(wmask >> 16));
  }
  Reg* find(uint32_t off) { auto it = regs_.find(off); return it == regs_.end() ? nullptr : &it->second; }
  uint16_t& value(uint32_t off) { return regs_.at(off).value; }
  uint16_t get(uint32_t off) const { auto it = regs_.find(off); return it == regs_.end() ? 0 : it->second.value; }
  bool has(uint32_t off) const { return regs_.count(off) != 0; }
  void reset() override { for (auto& [o, r] : regs_) r.value = r.reset; }
  uint16_t read(uint32_t off, const BusCtx&) override {
    auto it = regs_.find(off);
    if (it == regs_.end()) return 0;
    return it->second.on_read ? it->second.on_read(it->second.value) : it->second.value;
  }
  void write(uint32_t off, uint16_t v, const BusCtx& c) override {
    auto it = regs_.find(off);
    if (it == regs_.end()) return;
    Reg& r = it->second;
    if (r.eallow && !c.eallow && !c.debug) {
      if (on_protected_write) on_protected_write(r.name);
      return;
    }
    if (r.on_write && !c.debug) r.on_write(r.value, v);
    else r.value = uint16_t((r.value & ~r.wmask) | (v & r.wmask));
  }
  std::function<void(const std::string&)> on_protected_write;   // EALLOW violation hook

 private:
  const char* kind_;
  bool eallow_default_;
  std::map<uint32_t, Reg> regs_;
};

// Simple storage frame for peripherals that are not modelled yet: writes read back.
// `reported` lets the device report the first access once ("unmodelled_peripheral").
// `always_on` frames stay usable when the device runs with unmodelled_as_storage=false
// (the device models part of them itself, e.g. the flash pump semaphore).
class StorageFrame : public Peripheral {
 public:
  StorageFrame(std::string name, uint32_t words) : name_(std::move(name)), mem_(words, 0) {}
  const char* kind() const override { return name_.c_str(); }
  uint16_t read(uint32_t off, const BusCtx&) override { return off < mem_.size() ? mem_[off] : 0; }
  void write(uint32_t off, uint16_t v, const BusCtx&) override { if (off < mem_.size()) mem_[off] = v; }
  void reset() override { std::fill(mem_.begin(), mem_.end(), 0); for (auto& [o, v] : resets_) mem_[o] = v; }
  void set_reset(uint32_t off, uint16_t v) { resets_[off] = v; if (off < mem_.size()) mem_[off] = v; }
  std::vector<uint16_t>& mem() { return mem_; }
  bool reported = false;
  bool always_on = false;
 private:
  std::string name_;
  std::vector<uint16_t> mem_;
  std::map<uint32_t, uint16_t> resets_;
};

// Interrupt request towards the PIE: (pie group 1..12, index 1..16) or a direct
// CPU line (group 0, index = CPU INT number 13/14).
struct IrqId {
  uint8_t group = 0;
  uint8_t index = 0;
};
using IrqRaise = std::function<void(IrqId)>;

}  // namespace dt::soc::c2000
