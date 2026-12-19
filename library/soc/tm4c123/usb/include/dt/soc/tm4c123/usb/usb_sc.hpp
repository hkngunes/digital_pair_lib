// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM USB0 (device mode), SystemC/TLM-2.0 component.
//
// Ports (all optional except bus):
//   bus            TLM target, 4 KiB window; 8/16/32-bit accesses at byte offsets
//                  (registers are 8/16 bit; FIFOn accesses move 1, 2 or 4 bytes)
//   irq            irq out, level (NVIC 44)
//   clk_en         signal in, RCGCUSB bit (C2): false -> register access = GENERIC_ERROR
//   reset          reset in (C3), SRUSB bit
//   usbclk_hz      clock in: USB PLL output (60 MHz expected); 0 = PLL off -> the
//                  device does not answer on USB. Unbound = running [B-8]
//   vbus           signal in: VBUS present (USB0VBUS/PB1). Unbound = present
//   usb            usb_txn target (host side: dt::usb::UsbHost or another host model)
//   attach         signal out: D+ pull-up (soft connect)
//   remote_wakeup  signal out: device drives resume signalling
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <string>

#include "dt/common/clock.hpp"
#include "dt/common/irq.hpp"
#include "dt/common/signal.hpp"
#include "dt/soc/tm4c123/usb/usb_core.hpp"
#include "dt/usb/usb_txn_tlm.hpp"

namespace dt::soc::tm4c123::usb {

struct Params {
  std::string reserved_access = "raz";  // raz | fault
};

class Usb : public sc_core::sc_module {
 public:
  tlm_utils::simple_target_socket<Usb> bus;
  dt::common::IrqOutPort irq;
  dt::common::SignalInPort clk_en;
  dt::common::ResetInPort reset;
  dt::common::ClockInPort usbclk_hz;
  dt::common::SignalInPort vbus;
  tlm_utils::simple_target_socket_optional<Usb> usb;
  dt::common::SignalOutPort attach;
  dt::common::SignalOutPort remote_wakeup;

  SC_HAS_PROCESS(Usb);
  explicit Usb(sc_core::sc_module_name name, const Params& p = Params{});

  Core& core() { return core_; }
  void set_event_sink(dt::obs::EventSink sink) { core_.publisher().set_local_sink(std::move(sink)); }

 private:
  Ps now_ps(const sc_core::sc_time& delay = sc_core::SC_ZERO_TIME);
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned transport_dbg(tlm::tlm_generic_payload& gp);
  void usb_b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  void inputs_thread();
  void start_of_simulation() override;

  Params params_;
  Core core_;
  sc_core::sc_signal<bool, sc_core::SC_MANY_WRITERS> irq_q_{"irq_q"}, attach_q_{"attach_q"}, wake_q_{"wake_q"};
  void out_method();
};

}  // namespace dt::soc::tm4c123::usb
