// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM GPIO port as a SystemC/TLM-2.0 component (one instance per port A..F).
//
// Ports (all optional, bind what the board uses):
//   apb, ahb      TLM-2.0 target sockets, 4 KB window each (bus B1..B8). The board
//                 maps apb at PortConfig::apb_base and ahb at ahb_base; only the
//                 aperture selected by ahb_sel answers [G-6].
//   pad[0..7]     dt::common::Net, one per pin (PF1 = gpiof.pad[1]).
//   din[0..7]     sc_signal<bool> out: digital input after DEN, for peripherals (U0RX ...).
//   irq           sc_signal<bool> out: GPIOMIS != 0 (level, irq I1). NVIC input = PortConfig::irq.
//   adc_trigger, dma_req   sc_signal<bool> out [G-9].
//   clk_en        sc_signal<bool> in: RCGCGPIO bit (clock C2). Unbound = clock on.
//   ahb_sel       sc_signal<bool> in: GPIOHBCTL bit of this port. Unbound = APB.
//   hbctl         sc_signal<uint32_t> in: whole GPIOHBCTL (sysctl 'gpiohbctl' port);
//                 bit (port - 'A') is used. Bind ahb_sel or hbctl, not both.
//   alt[pin]      peripheral outputs for alternate functions; bind with bind_alt().
//   reset         sc_signal<bool> in (true = in reset, C3): sysctl gpio_rst[n]. On the rising
//                 edge every register returns to its reset value (as the real chip does after a
//                 system/external reset). Unbound = never reset. Added 2026-12-19 (S-09).
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <vector>

#include "dt/common/bus.hpp"
#include "dt/common/irq.hpp"
#include "dt/common/net.hpp"
#include "dt/common/signal.hpp"
#include "dt/soc/tm4c123/gpio/gpio_core.hpp"

namespace dt::soc::tm4c123::gpio {

struct Params {
  PortConfig port = PortConfig::tm4c123('A');
  sc_core::sc_time access_latency = sc_core::SC_ZERO_TIME;  // added to the TLM delay (bus B6)
};

class GpioPort : public sc_core::sc_module {
 public:
  static constexpr unsigned kWindow = 0x1000;

  tlm_utils::simple_target_socket_tagged_optional<GpioPort> apb;
  tlm_utils::simple_target_socket_tagged_optional<GpioPort> ahb;
  sc_core::sc_vector<dt::common::NetPort> pad;
  sc_core::sc_vector<dt::common::SignalOutPort> din;
  dt::common::IrqOutPort irq;
  dt::common::SignalOutPort adc_trigger;
  dt::common::SignalOutPort dma_req;
  dt::common::SignalInPort clk_en;
  dt::common::SignalInPort ahb_sel;
  dt::common::Vector32InPort hbctl;
  dt::common::SignalInPort reset;
  sc_core::sc_vector<sc_core::sc_port<sc_core::sc_signal_in_if<bool>, 0, sc_core::SC_ZERO_OR_MORE_BOUND>> alt;

  SC_HAS_PROCESS(GpioPort);
  explicit GpioPort(sc_core::sc_module_name name, const Params& params = Params{});

  // Connect a peripheral output (e.g. U0TX) to pin with PCTL code pmc. Call
  // during elaboration. Optional oe: output enable (false = peripheral releases the pin).
  void bind_alt(unsigned pin, uint8_t pmc, sc_core::sc_signal_in_if<bool>& level,
                sc_core::sc_signal_in_if<bool>* oe = nullptr);

  Port& core() { return core_; }
  void set_event_sink(dt::obs::EventSink sink) { core_.set_event_sink(std::move(sink)); }

 private:
  struct AltBinding { unsigned pin; uint8_t pmc; int level_idx; int oe_idx; };

  void b_transport(int id, tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned transport_dbg(int id, tlm::tlm_generic_payload& gp);
  unsigned access(Aperture ap, tlm::tlm_generic_payload& gp, double t_s);
  void end_of_elaboration() override;
  void drive_method();
  void pad_thread();
  void alt_thread();
  void reset_method();
  void refresh_inputs();   // pads and alternate outputs from their current sources
  bool reset_prev_ = false;
  static double now_s() { return sc_core::sc_time_stamp().to_seconds(); }

  Params params_;
  Port core_;
  sc_core::sc_event changed_ev_;
  std::vector<int> driver_id_;
  std::vector<std::vector<sc_core::sc_signal_in_if<bool>*>> alt_if_;  // per pin, in bind order
  std::vector<AltBinding> alt_bind_;
};

}  // namespace dt::soc::tm4c123::gpio
