// SPDX-License-Identifier: Apache-2.0
// SystemC test of the bare C28x: program in a TLM RAM (byte address = word x 2),
// INT1 through int_in[0].
#include <cstdio>
#include <cstring>
#include <vector>

#include <systemc>
#include <tlm_utils/simple_target_socket.h>

#include "dt/common/bus.hpp"
#include "dt/cpu/c28x/c28x_sc.hpp"

using namespace sc_core;
#include "core_progs.inc"

struct Ram : sc_module {
  tlm_utils::simple_target_socket<Ram> bus{"bus"};
  std::vector<uint8_t> m = std::vector<uint8_t>(0x800000, 0);
  SC_CTOR(Ram) {
    bus.register_b_transport(this, &Ram::bt);
    bus.register_transport_dbg(this, &Ram::dbg);
  }
  void bt(tlm::tlm_generic_payload& gp, sc_time& d) { dbg(gp); d += sc_time(5, SC_NS); gp.set_response_status(tlm::TLM_OK_RESPONSE); }
  unsigned dbg(tlm::tlm_generic_payload& gp) {
    const uint64_t a = gp.get_address();
    if (gp.is_write()) std::memcpy(&m[a], gp.get_data_ptr(), gp.get_data_length());
    else std::memcpy(gp.get_data_ptr(), &m[a], gp.get_data_length());
    return gp.get_data_length();
  }
  void w16(uint32_t wa, uint16_t v) { m[wa * 2] = uint8_t(v); m[wa * 2 + 1] = uint8_t(v >> 8); }
};

int sc_main(int, char**) {
  int fail = 0;
  Ram ram("ram");
  dt::cpu::c28x::C28x cpu("cpu", 100e6, {}, sc_time(1, SC_US), 0x8000);
  sc_signal<bool> int1("int1");
  cpu.bus.bind(ram.bus);
  cpu.int_in[0].bind(int1);
  for (size_t i = 0; i < P_irq.size(); ++i) ram.w16(0x8000 + uint32_t(i), P_irq[i]);
  ram.w16(0x3FFFC2, 0x8005);   // INT1 vector -> isr
  sc_start(sc_time(5, SC_US));
  int1.write(true);
  sc_start(sc_time(5, SC_US));
  const auto& r = cpu.core().regs();
  std::printf("PC=0x%x XAR6=0x%x ACC=0x%x\n", r.pc, r.xar[6], r.acc);
  if (r.xar[6] != 0x42 || r.acc != 7 || r.pc != 0x8004) { std::printf("FAIL\n"); ++fail; }
  std::printf("%s\n", fail ? "FAILED" : "all passed");
  return fail ? 1 : 0;
}
