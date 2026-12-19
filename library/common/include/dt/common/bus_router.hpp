// SPDX-License-Identifier: Apache-2.0
// Address decoder / interconnect for the "bus" interface.
//
//   dt::common::BusRouter bus{"bus"};
//   cpu.bus.bind(bus.target);                     // any number of initiators
//   bus.map(0x00000000, 0x40000, flash.socket, "flash");
//   bus.map(0x20000000, 0x8000,  sram.socket,  "sram");
//
// - Targets see offsets (bus.hpp B2). Overlapping windows are rejected at map().
// - Unmapped address -> TLM_ADDRESS_ERROR_RESPONSE (bus fault in the CPU).
// - DMI and transport_dbg are forwarded with address translation; DMI
//   invalidations from targets are translated back and sent to all initiators.
// - Optional per-window latency is added to the delay.
// - Every transaction can be published as an observability event ("bus_access")
//   at Level::Trace (off by default because it is very verbose).
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/multi_passthrough_initiator_socket.h>
#include <tlm_utils/multi_passthrough_target_socket.h>

#include <cstdint>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

#include "dt/common/bus.hpp"
#include "dt/obs/hub.hpp"

namespace dt::common {

class BusRouter : public sc_core::sc_module {
 public:
  tlm_utils::multi_passthrough_target_socket<BusRouter> target;      // initiators bind here
  tlm_utils::multi_passthrough_initiator_socket<BusRouter> initiator; // used by map()

  struct Window {
    uint64_t base, size;
    unsigned port;
    std::string name;
    sc_core::sc_time latency;
  };

  explicit BusRouter(sc_core::sc_module_name n)
      : sc_core::sc_module(n), target("target"), initiator("initiator"), pub_(name()) {
    target.register_b_transport(this, &BusRouter::b_transport);
    target.register_transport_dbg(this, &BusRouter::transport_dbg);
    target.register_get_direct_mem_ptr(this, &BusRouter::get_direct_mem_ptr);
    initiator.register_invalidate_direct_mem_ptr(this, &BusRouter::invalidate_direct_mem_ptr);
  }

  // Bind a target socket to a window. Call before simulation starts.
  template <typename SOCKET>
  void map(uint64_t base, uint64_t size, SOCKET& tgt, const std::string& name,
           sc_core::sc_time latency = sc_core::SC_ZERO_TIME) {
    for (auto& w : windows_)
      if (base < w.base + w.size && w.base < base + size)
        throw std::runtime_error("BusRouter " + std::string(this->name()) + ": window '" + name +
                                 "' overlaps '" + w.name + "'");
    initiator.bind(tgt);
    windows_.push_back({base, size, static_cast<unsigned>(windows_.size()), name, latency});
  }

  const std::vector<Window>& windows() const { return windows_; }
  const Window* decode(uint64_t addr) const {
    for (auto& w : windows_) if (addr >= w.base && addr - w.base < w.size) return &w;
    return nullptr;
  }
  dt::obs::Publisher& publisher() { return pub_; }

 private:
  void b_transport(int, tlm::tlm_generic_payload& gp, sc_core::sc_time& delay) {
    const uint64_t a = gp.get_address();
    const Window* w = decode(a);
    if (!w || a - w->base + gp.get_data_length() > w->size) {
      gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE);
      trace(gp, a, "unmapped", delay);
      return;
    }
    gp.set_address(a - w->base);
    initiator[w->port]->b_transport(gp, delay);
    gp.set_address(a);
    delay += w->latency;
    trace(gp, a, w->name.c_str(), delay);
  }

  unsigned transport_dbg(int, tlm::tlm_generic_payload& gp) {
    const uint64_t a = gp.get_address();
    const Window* w = decode(a);
    if (!w) { gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return 0; }
    gp.set_address(a - w->base);
    unsigned n = initiator[w->port]->transport_dbg(gp);
    gp.set_address(a);
    return n;
  }

  bool get_direct_mem_ptr(int, tlm::tlm_generic_payload& gp, tlm::tlm_dmi& dmi) {
    const uint64_t a = gp.get_address();
    const Window* w = decode(a);
    if (!w) return false;
    gp.set_address(a - w->base);
    bool ok = initiator[w->port]->get_direct_mem_ptr(gp, dmi);
    gp.set_address(a);
    // Translate back to global addresses and clip to the window.
    uint64_t s = dmi.get_start_address() + w->base, e = dmi.get_end_address() + w->base;
    if (e > w->base + w->size - 1) e = w->base + w->size - 1;
    dmi.set_start_address(s);
    dmi.set_end_address(e);
    return ok;
  }

  void invalidate_direct_mem_ptr(int port, sc_dt::uint64 s, sc_dt::uint64 e) {
    for (auto& w : windows_)
      if (static_cast<int>(w.port) == port) {
        const uint64_t gs = w.base + s;
        const uint64_t ge = (e >= w.size - 1) ? w.base + w.size - 1 : w.base + e;
        for (unsigned i = 0; i < target.size(); ++i) target[i]->invalidate_direct_mem_ptr(gs, ge);
      }
  }

  void trace(tlm::tlm_generic_payload& gp, uint64_t a, const char* where, const sc_core::sc_time& d) {
    if (!pub_.enabled(dt::obs::Level::Trace)) return;
    char buf[32];
    std::snprintf(buf, sizeof buf, "0x%08llX", static_cast<unsigned long long>(a));
    pub_.emit((sc_core::sc_time_stamp() + d).to_seconds(), "bus_access",
              {{"addr", buf}, {"cmd", gp.is_read() ? "read" : "write"},
               {"len", std::to_string(gp.get_data_length())}, {"target", where},
               {"status", gp.get_response_string()}},
              dt::obs::Level::Trace);
  }

  std::vector<Window> windows_;
  dt::obs::Publisher pub_;
};

}  // namespace dt::common
