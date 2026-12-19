// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM CAN controller, SystemC/TLM-2.0 component (one instance = CAN0 or CAN1).
//
// Ports (all optional except bus):
//   bus        TLM target, 4 KiB register window (common bus rules B1..B8); 32-bit
//              accesses; 8/16-bit accesses are lane-merged like other TM4C peripherals
//   irq        irq out, level: CTL.IE && CANINT != 0  (NVIC 39 = CAN0, 40 = CAN1)
//   sysclk_hz  clock in (C1): CAN module clock = system clock
//   clk_en     signal in, RCGCCAN bit (C2): false -> register access = GENERIC_ERROR
//   reset      reset in (C3), SRCAN bit
//   can_tx     can_frame initiator (Offer / Withdraw) -> dt::can::CanBus.nodes
//   can_rx     can_frame target (Query / FrameStart / FrameEnd) <- CanBus.to_nodes
// Signal-level CANnTX/CANnRX pins are not modelled (frame level only, K6).
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include <functional>
#include <map>
#include <string>

#include "dt/can/can_frame_tlm.hpp"
#include "dt/common/clock.hpp"
#include "dt/common/irq.hpp"
#include "dt/common/signal.hpp"
#include "dt/soc/tm4c123/can/can_core.hpp"

namespace dt::soc::tm4c123::can {

struct Params {
  unsigned index = 0;                   // 0 = CAN0, 1 = CAN1
  double sysclk_hz = 16e6;              // used while the sysclk_hz port is unbound
  double bitrate_tolerance = 0.01;      // [C-3]
  std::string reserved_access = "raz";  // raz | fault
};

class Can : public sc_core::sc_module {
 public:
  tlm_utils::simple_target_socket<Can> bus;
  dt::common::IrqOutPort irq;
  dt::common::ClockInPort sysclk_hz;
  dt::common::SignalInPort clk_en;
  dt::common::ResetInPort reset;
  tlm_utils::simple_initiator_socket_optional<Can> can_tx;
  tlm_utils::simple_target_socket_optional<Can> can_rx;

  SC_HAS_PROCESS(Can);
  explicit Can(sc_core::sc_module_name name, const Params& p = Params{});

  Core& core() { return core_; }
  void set_event_sink(dt::obs::EventSink sink) { core_.publisher().set_local_sink(std::move(sink)); }

 private:
  Ps now_ps(const sc_core::sc_time& delay = sc_core::SC_ZERO_TIME);
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned transport_dbg(tlm::tlm_generic_payload& gp);
  void rx_b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  void send_link(dt::can::CanFrameExtension& ext);
  void schedule(Ps at, std::function<void()> fn);
  void kick() { kick_.notify(sc_core::SC_ZERO_TIME); }
  void timer_thread();
  void output_thread();
  void inputs_thread();
  void start_of_simulation() override;

  Params params_;
  Core core_;
  Ps last_ps_ = 0;
  sc_core::sc_event kick_, out_kick_;
  std::multimap<Ps, std::function<void()>> outq_;
};

}  // namespace dt::soc::tm4c123::can
