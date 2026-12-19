// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM I2C, SystemC/TLM-2.0 component (one instance = one I2Cn module,
// master and slave together, as on the chip).
//
// Ports (all optional except bus):
//   bus        TLM target, 4 KiB register window (bus rules B1..B8)
//   irq        irq out, level: (MRIS & MIMR) | (SRIS & SIMR) != 0 (NVIC 8 / 37 / 68 / 69)
//   sysclk_hz  clock in (Hz, C1); SCL = sysclk / (2 * (1 + TPR) * 10)
//   clk_en     signal in, RCGCI2C bit (C2); false -> register access = GENERIC_ERROR
//   reset      reset in (C3), SRI2C bit
//   i2c        i2c_link initiator: the master side (bind to I2cBus.masters or a slave)
//   i2c_slave  i2c_link target: the slave side (bind from I2cBus.slaves)
//   bus_busy   signal in: I2cBus.busy, gives I2CMCS.BUSBSY for other masters
//   scl_ok, sda_ok  signal in: true when GPIO routes SCL/SDA to the pins (AFSEL, PCTL 3,
//              SDA open drain). Unbound = routed. false -> the master sees no ACK [I-11]
//
// With I2CMCR.LPBK = 1 the master talks to this module's own slave, nothing
// leaves the module.
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include <map>
#include <string>

#include "dt/common/clock.hpp"
#include "dt/common/irq.hpp"
#include "dt/common/signal.hpp"
#include "dt/iface/i2c_link.hpp"
#include "dt/soc/tm4c123/i2c/i2c_core.hpp"

namespace dt::soc::tm4c123::i2c {

struct Params {
  unsigned index = 0;                   // 0..3 -> I2C0..I2C3
  double sysclk_hz = 16e6;
  std::string reserved_access = "raz";  // raz | fault
};

class I2c : public sc_core::sc_module {
 public:
  tlm_utils::simple_target_socket<I2c> bus;
  dt::common::IrqOutPort irq;
  dt::common::ClockInPort sysclk_hz;
  dt::common::SignalInPort clk_en;
  dt::common::ResetInPort reset;
  tlm_utils::simple_initiator_socket_optional<I2c> i2c;
  tlm_utils::simple_target_socket_optional<I2c> i2c_slave;
  dt::common::SignalInPort bus_busy;
  dt::common::SignalInPort scl_ok, sda_ok;

  SC_HAS_PROCESS(I2c);
  explicit I2c(sc_core::sc_module_name name, const Params& p = Params{});

  Core& core() { return core_; }
  void set_event_sink(dt::obs::EventSink sink) { core_.publisher().set_local_sink(std::move(sink)); }

 private:
  Ps now_ps(const sc_core::sc_time& delay = sc_core::SC_ZERO_TIME);
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned transport_dbg(tlm::tlm_generic_payload& gp);
  void slave_b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  void slave_phase(dt::iface::I2cExtension& e);   // shared by the link and loopback
  bool stretch(bool (Core::*pending)() const, double limit_s);
  BusResult run_op(const BusOp& op);
  void master_thread();
  void irq_thread();
  void inputs_thread();
  void start_of_simulation() override;

  Params params_;
  Core core_;
  Ps last_ps_ = 0;
  sc_core::sc_event job_ev_, svc_ev_, irq_ev_;
  bool irq_val_ = false;
};

}  // namespace dt::soc::tm4c123::i2c
