// SPDX-License-Identifier: Apache-2.0
// SystemC/TLM-2.0 wrapper of the bare C28x core (for boards that build their own memory
// map; the complete TMS320F28379D is dt::soc::f28379d::F28379D).
//   bus        TLM initiator. Byte address = C28x word address x 2, 16/32-bit little-endian
//              accesses. dt::common::BusAttr: instruction = fetch, debug = disassembler.
//              The C28x access kind is also attached as C28xAccess (vector fetch, EALLOW).
//   int_in[n]  CPU interrupt lines INT1..INT14, DLOGINT, RTOSINT (n = 0..15), rising edge -> IFR
//   nmi        rising edge -> NMI
// Loosely timed: the core runs `quantum` worth of cycles at clk_hz, then waits.
#pragma once

#include <memory>

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include "dt/common/irq.hpp"
#include "dt/cpu/c28x/core.hpp"
#include "dt/obs/hub.hpp"

namespace dt::cpu::c28x {

// TLM extension carrying the C28x-specific access attributes (PROPOSALS_c28x.md P2).
struct C28xAccess : tlm::tlm_extension<C28xAccess> {
  Access access;
  tlm::tlm_extension_base* clone() const override { return new C28xAccess(*this); }
  void copy_from(const tlm::tlm_extension_base& o) override { access = static_cast<const C28xAccess&>(o).access; }
};

class C28x : public sc_core::sc_module, private MemoryPort {
 public:
  SC_HAS_PROCESS(C28x);
  tlm_utils::simple_initiator_socket<C28x> bus;
  dt::common::IrqInPort int_in[16];
  dt::common::IrqInPort nmi;

  C28x(sc_core::sc_module_name name, double clk_hz = 200e6, Config cfg = {},
       const sc_core::sc_time& quantum = sc_core::sc_time(1, sc_core::SC_US), uint32_t reset_pc = 0);
  Core& core() { return *core_; }

 private:
  bool read16(uint32_t waddr, uint16_t& v, Access a) override;
  bool write16(uint32_t waddr, uint16_t v, Access a) override;
  bool read32(uint32_t waddr, uint32_t& v, Access a) override;
  bool write32(uint32_t waddr, uint32_t v, Access a) override;
  bool xfer(bool write, uint32_t waddr, unsigned char* data, unsigned len, Access a);
  void run();
  void poll_irqs();

  std::unique_ptr<Core> core_;
  double clk_hz_;
  sc_core::sc_time quantum_;
  sc_core::sc_time local_;   // time consumed inside the current quantum
  uint32_t reset_pc_;
  bool last_[17] = {};
  dt::obs::Publisher pub_;
};

}  // namespace dt::cpu::c28x
