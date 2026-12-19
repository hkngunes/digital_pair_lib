// SPDX-License-Identifier: Apache-2.0
// nv_forward: flash non-volatile register offsets go to the bound target with the
// offset unchanged; other offsets stay in the sysctl model.
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include "dt/common/reg_target.hpp"
#include "dt/soc/tm4c123/sysctl/sysctl_sc.hpp"
#include "mini_test.hpp"

using namespace sc_core;

struct Tester : sc_module {
  tlm_utils::simple_initiator_socket<Tester> bus{"bus"};
  std::function<void(Tester&)> body;
  SC_HAS_PROCESS(Tester);
  explicit Tester(sc_module_name n) : sc_module(n) { SC_THREAD(run); }
  void run() { if (body) body(*this); }
  tlm::tlm_response_status acc(tlm::tlm_command c, uint32_t a, uint32_t& v) {
    uint8_t b[4];
    dt::common::store_le(b, 4, v);
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, c, a, b, 4);
    sc_time d = SC_ZERO_TIME;
    bus->b_transport(gp, d);
    v = static_cast<uint32_t>(dt::common::load_le(b, 4));
    return gp.get_response_status();
  }
};

int sc_main(int, char**) {
  dt::soc::tm4c123::sysctl::Sysctl sys("sysctl");
  dt::common::RegTarget nv("nv");                 // stands in for tm4c123_memory.sysctl_nv
  nv.add_storage(0x1D0, "BOOTCFG", 0xFFFFFFFE);
  nv.add_storage(0x0F0, "RMCTL", 1);
  nv.add_storage(0x200, "FMPRE0", 0xFFFFFFFF);
  nv.add_storage(0x40C, "FMPPE3", 0xFFFFFFFF);
  Tester t("t");
  t.bus.bind(sys.bus);
  sys.nv_forward.bind(nv.socket);
  t.body = [&](Tester& c) {
    uint32_t v = 0;
    CHECK(c.acc(tlm::TLM_READ_COMMAND, 0x1D0, v) == tlm::TLM_OK_RESPONSE);
    CHECK_EQ(v, 0xFFFFFFFEu);
    CHECK(c.acc(tlm::TLM_READ_COMMAND, 0x0F0, v) == tlm::TLM_OK_RESPONSE);
    CHECK_EQ(v, 1u);
    v = 0x0000FFFF;
    CHECK(c.acc(tlm::TLM_WRITE_COMMAND, 0x40C, v) == tlm::TLM_OK_RESPONSE);
    CHECK_EQ(nv.value(0x40C), 0x0000FFFFu);
    // an NV offset the target does not implement keeps its error
    CHECK(c.acc(tlm::TLM_READ_COMMAND, 0x204, v) == tlm::TLM_ADDRESS_ERROR_RESPONSE);
    // ordinary sysctl registers are not forwarded (RCC at 0x060 has a non-zero reset value)
    v = 0;
    CHECK(c.acc(tlm::TLM_READ_COMMAND, 0x060, v) == tlm::TLM_OK_RESPONSE);
    CHECK(v != 0u);
    // debug access is forwarded too
    uint8_t b[4];
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, tlm::TLM_READ_COMMAND, 0x200, b, 4);
    CHECK_EQ(c.bus->transport_dbg(gp), 4u);
    CHECK_EQ(static_cast<uint32_t>(dt::common::load_le(b, 4)), 0xFFFFFFFFu);
    sc_stop();
  };
  sc_start();
  return mt::run_all_already_run();
}
