// SPDX-License-Identifier: Apache-2.0
// Helper for memory-mapped peripherals: a register bank behind a TLM target socket.
//
//   class Uart : public sc_core::sc_module {
//     dt::common::RegTarget regs{"regs"};            // exposes regs.socket
//     Uart(...) {
//       regs.add(0x000, "DR",  {.read=[this]{return pop();}, .write=[this](uint32_t v){push(v);},
//                               .peek=[this]{return peek_rx();}});
//       regs.add_storage(0x030, "CTL", 0x300, /*writable mask*/ 0xFFFF);
//     }
//   };
//
// Rules implemented (see bus.hpp B1..B8):
//  - Registers are 32-bit words at 4-byte aligned offsets. 8/16-bit accesses are
//    allowed by default (read: lane extracted; write: read-modify-write with the
//    unaffected lanes kept) unless the register sets word_only = true.
//  - An access to an offset with no register -> TLM_ADDRESS_ERROR_RESPONSE,
//    unless set_reserved_reads_zero(true) (RAZ/WI).
//  - transport_dbg uses .peek (never .read) so it has no side effects.
//  - Latency per access is added to the delay (set_access_latency).
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <utility>

#include "dt/common/bus.hpp"

namespace dt::common {

struct RegHooks {
  std::function<uint32_t()> read;            // side-effecting read; default: stored value
  std::function<void(uint32_t)> write;       // full new 32-bit value after lane merge; default: store (masked)
  std::function<uint32_t()> peek;            // side-effect-free read for debug; default: read if no hook, else stored
  bool word_only = false;                    // reject 8/16-bit accesses with BURST_ERROR
};

class RegTarget : public sc_core::sc_module {
 public:
  tlm_utils::simple_target_socket<RegTarget> socket;

  explicit RegTarget(sc_core::sc_module_name n) : sc_core::sc_module(n), socket("socket") {
    socket.register_b_transport(this, &RegTarget::b_transport);
    socket.register_transport_dbg(this, &RegTarget::transport_dbg);
  }

  struct Reg {
    std::string name;
    uint32_t value = 0;
    uint32_t reset = 0;
    uint32_t write_mask = 0xFFFFFFFFu;
    RegHooks hooks;
  };

  // Plain storage register (value kept here). write_mask: bits software can change.
  Reg& add_storage(uint32_t offset, std::string name, uint32_t reset = 0, uint32_t write_mask = 0xFFFFFFFFu) {
    Reg& r = regs_[offset];
    r.name = std::move(name); r.value = r.reset = reset; r.write_mask = write_mask;
    return r;
  }
  // Register with behaviour.
  Reg& add(uint32_t offset, std::string name, RegHooks hooks, uint32_t reset = 0) {
    Reg& r = add_storage(offset, std::move(name), reset);
    r.hooks = std::move(hooks);
    return r;
  }
  Reg* find(uint32_t offset) { auto it = regs_.find(offset); return it == regs_.end() ? nullptr : &it->second; }
  uint32_t& value(uint32_t offset) { return regs_.at(offset).value; }
  void reset_all() { for (auto& [o, r] : regs_) r.value = r.reset; }
  void set_reserved_reads_zero(bool raz) { raz_wi_ = raz; }
  void set_access_latency(sc_core::sc_time t) { latency_ = t; }

 private:
  uint32_t do_read(Reg& r, bool debug) {
    if (debug) return r.hooks.peek ? r.hooks.peek() : r.value;  // never calls .read
    return r.hooks.read ? r.hooks.read() : r.value;
  }
  void do_write(Reg& r, uint32_t v) {
    if (r.hooks.write) r.hooks.write(v);
    else r.value = (r.value & ~r.write_mask) | (v & r.write_mask);
  }

  unsigned access(tlm::tlm_generic_payload& gp, bool debug) {
    const uint64_t addr = gp.get_address();
    const unsigned len = gp.get_data_length();
    unsigned char* p = gp.get_data_ptr();
    if (gp.get_byte_enable_ptr()) { gp.set_response_status(tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE); return 0; }
    if (!(len == 1 || len == 2 || len == 4) || (addr & (len - 1)) || gp.get_streaming_width() < len) {
      gp.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE); return 0;
    }
    const uint32_t word = static_cast<uint32_t>(addr & ~3ull);
    const unsigned shift = static_cast<unsigned>(addr & 3) * 8;
    const uint32_t lane = len == 4 ? 0xFFFFFFFFu : ((1u << (len * 8)) - 1) << shift;
    auto it = regs_.find(word);
    if (it == regs_.end()) {
      if (!raz_wi_) { gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return 0; }
      if (gp.is_read()) std::memset(p, 0, len);
      gp.set_response_status(tlm::TLM_OK_RESPONSE);
      return len;
    }
    Reg& r = it->second;
    if (len != 4 && r.hooks.word_only) { gp.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE); return 0; }
    if (gp.is_read()) {
      const uint32_t v = do_read(r, debug);
      store_le(p, len, (v & lane) >> shift);
    } else if (gp.is_write()) {
      const uint32_t in = static_cast<uint32_t>(load_le(p, len)) << shift;
      const uint32_t old = len == 4 ? 0 : (r.hooks.peek ? r.hooks.peek() : r.value);
      const uint32_t v = (old & ~lane) | (in & lane);
      if (debug) r.value = (r.value & ~r.write_mask) | (v & r.write_mask);  // debug write: plain store
      else do_write(r, v);
    }
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
    return len;
  }

  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay) {
    access(gp, false);
    delay += latency_;
  }
  unsigned transport_dbg(tlm::tlm_generic_payload& gp) { return access(gp, true); }

  std::map<uint32_t, Reg> regs_;
  bool raz_wi_ = false;
  sc_core::sc_time latency_ = sc_core::SC_ZERO_TIME;
};

}  // namespace dt::common
