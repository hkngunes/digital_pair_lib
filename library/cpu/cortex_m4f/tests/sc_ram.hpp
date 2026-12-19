// Test-only TLM RAM with DMI (the board's memory models live in the memory/flash component).
#pragma once
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>
#include <cstring>
#include <vector>

struct ScRam : sc_core::sc_module {
  tlm_utils::simple_target_socket<ScRam> socket{"socket"};
  std::vector<uint8_t> mem;
  bool allow_dmi = true;
  sc_core::sc_time latency = sc_core::SC_ZERO_TIME;
  uint64_t accesses = 0;
  ScRam(sc_core::sc_module_name n, size_t size) : sc_module(n), mem(size, 0) {
    socket.register_b_transport(this, &ScRam::b_transport);
    socket.register_transport_dbg(this, &ScRam::dbg);
    socket.register_get_direct_mem_ptr(this, &ScRam::dmi);
  }
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& d) { ++accesses; dbg(gp); d += latency; gp.set_dmi_allowed(allow_dmi); }
  unsigned dbg(tlm::tlm_generic_payload& gp) {
    const uint64_t a = gp.get_address(); const unsigned n = gp.get_data_length();
    if (a + n > mem.size()) { gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return 0; }
    if (gp.is_read()) std::memcpy(gp.get_data_ptr(), &mem[a], n); else std::memcpy(&mem[a], gp.get_data_ptr(), n);
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
    return n;
  }
  bool dmi(tlm::tlm_generic_payload&, tlm::tlm_dmi& d) {
    if (!allow_dmi) return false;
    d.set_dmi_ptr(mem.data()); d.set_start_address(0); d.set_end_address(mem.size() - 1);
    d.allow_read_write(); return true;
  }
};
