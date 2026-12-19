// SPDX-License-Identifier: Apache-2.0
// Transaction-level stand-in for the C28x CPU + its EMIF controller, used until the
// F28379D model exists (and by the test system). It issues accesses the way the CPU
// model is expected to: C28x 16-bit WORD addresses converted to TLM byte addresses
// (byte = word * 2), 16-bit and 32-bit (even word address) accesses, into a CPU-side
// BusRouter on which the bridge is mapped at its chip-select window.
//
//   EmifMasterStim cpu{"cpu"};
//   dt::common::BusRouter cpu_bus{"cpu_bus"};
//   cpu.sock.bind(cpu_bus.target);
//   cpu_bus.map(bridge.cpu_window_base(), bridge.cpu_window_size(), bridge.cpu, "emif1_cs2");
//   ... in an SC_THREAD: uint16_t id = cpu.rd16(0x100000);
//
// Each access waits for its own delay (simple LT sync), so sc_time_stamp() advances by
// the EMIF bus time.
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include <cstdint>

#include "dt/common/bus.hpp"

namespace dt::fpga::emif16 {

class EmifMasterStim : public sc_core::sc_module {
 public:
  tlm_utils::simple_initiator_socket<EmifMasterStim> sock;
  explicit EmifMasterStim(sc_core::sc_module_name n) : sc_core::sc_module(n), sock("sock") {}

  tlm::tlm_response_status last_status() const { return last_; }
  sc_core::sc_time last_delay() const { return last_delay_; }

  // C28x word address `wa`; len in bytes (1, 2, 4). For len 1, `hi` picks the upper byte.
  tlm::tlm_response_status access(bool write, uint32_t wa, void* data, unsigned len, bool hi = false) {
    tlm::tlm_generic_payload gp;
    dt::common::BusAttr attr;
    gp.set_extension(&attr);
    dt::common::make_access(gp, write ? tlm::TLM_WRITE_COMMAND : tlm::TLM_READ_COMMAND,
                            uint64_t(wa) * 2 + (len == 1 && hi ? 1 : 0), static_cast<unsigned char*>(data), len);
    sc_core::sc_time d = sc_core::SC_ZERO_TIME;
    sock->b_transport(gp, d);
    gp.clear_extension(&attr);
    last_delay_ = d;
    wait(d);
    last_ = gp.get_response_status();
    return last_;
  }
  uint16_t rd16(uint32_t wa) { uint16_t v = 0; access(false, wa, &v, 2); return v; }
  void wr16(uint32_t wa, uint16_t v) { access(true, wa, &v, 2); }
  uint32_t rd32(uint32_t wa) { uint32_t v = 0; access(false, wa, &v, 4); return v; }
  void wr32(uint32_t wa, uint32_t v) { access(true, wa, &v, 4); }
  // Debug (loader/debugger) read, no time, no side effects.
  uint16_t dbg_rd16(uint32_t wa) {
    uint16_t v = 0;
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, tlm::TLM_READ_COMMAND, uint64_t(wa) * 2, reinterpret_cast<unsigned char*>(&v), 2);
    sock->transport_dbg(gp);
    return v;
  }

 private:
  tlm::tlm_response_status last_ = tlm::TLM_INCOMPLETE_RESPONSE;
  sc_core::sc_time last_delay_;
};

}  // namespace dt::fpga::emif16
