// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM UART, SystemC/TLM-2.0 component (one instance = one UARTn).
//
// Ports (all optional except bus; bind only what the board uses):
//   bus        TLM target, 4 KiB register window (common bus rules B1..B8)
//   irq        irq out, level, true while (UARTRIS & UARTIM) != 0  (NVIC input 5 for UART0)
//   sysclk_hz  clock in (Hz, functional clock C1); default Params::sysclk_hz
//   piosc_hz   clock in, PIOSC (used when UARTCC = 0x5); default 16 MHz
//   clk_en     signal in, RCGCUART bit (C2); false -> register access = GENERIC_ERROR
//   reset      reset in (C3), true = held in reset (SRUART bit)
//   tx_frame   uart_frame initiator: characters this UART sends (frame level)
//   rx_frame   uart_frame target: characters arriving on the RX line (frame level)
//   tx, rx     signal out/in: the same line at signal level (bit toggling); use with GPIO pins
//   cts_n      signal in  (UART1 only: U1CTS pin, low = asserted)
//   rts_n      signal out (UART1 only: U1RTS pin, low = asserted)
//   dma_rx_req, dma_tx_req  signal out, simplified uDMA requests [U-13] (single requests -> udma.sreq)
//   dma_rx_burst, dma_tx_burst  signal out, burst requests at the IFLS levels -> udma.req (2026-12-18)
//
// Timing: register accesses use time = sc_time_stamp() + delay (LT annotated
// time). Line, IRQ and pin outputs are delivered by an internal thread when the
// simulation reaches their time stamp.
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include <functional>
#include <map>
#include <string>

#include "dt/common/clock.hpp"
#include "dt/common/irq.hpp"
#include "dt/common/signal.hpp"
#include "dt/serial/serial_frame_tlm.hpp"
#include "dt/soc/tm4c123/uart/uart_core.hpp"

namespace dt::soc::tm4c123::uart {

// One field per manifest parameter (manifest.yaml is the reference).
struct Params {
  unsigned index = 0;                   // 0..7 -> UART0..UART7
  double sysclk_hz = 16e6;              // used while the sysclk_hz port is unbound
  int flow_control = -1;                // -1: auto (UART1 only), 0: off, 1: on
  std::string reserved_access = "raz";  // raz: reserved offsets read 0 / ignore writes; fault: ADDRESS_ERROR
  unsigned rx_timeout_bits = 32;        // [U-7]
};

class Uart : public sc_core::sc_module {
 public:
  tlm_utils::simple_target_socket<Uart> bus;
  dt::common::IrqOutPort irq;
  dt::common::ClockInPort sysclk_hz;
  dt::common::ClockInPort piosc_hz;
  dt::common::SignalInPort clk_en;
  dt::common::ResetInPort reset;
  tlm_utils::simple_initiator_socket_optional<Uart> tx_frame;
  tlm_utils::simple_target_socket_optional<Uart> rx_frame;
  dt::common::SignalOutPort tx;
  dt::common::SignalInPort rx;
  dt::common::SignalInPort cts_n;
  dt::common::SignalOutPort rts_n;
  dt::common::SignalOutPort dma_rx_req;
  dt::common::SignalOutPort dma_tx_req;
  dt::common::SignalOutPort dma_rx_burst;
  dt::common::SignalOutPort dma_tx_burst;

  SC_HAS_PROCESS(Uart);
  explicit Uart(sc_core::sc_module_name name, const Params& p = Params{});

  // ---- Test-system hooks ------------------------------------------------------------
  Core& core() { return core_; }
  void set_event_sink(dt::obs::EventSink sink) { core_.publisher().set_local_sink(std::move(sink)); }

 private:
  Ps now_ps(const sc_core::sc_time& delay = sc_core::SC_ZERO_TIME);
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned transport_dbg(tlm::tlm_generic_payload& gp);
  void rx_frame_b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  void schedule(Ps at, std::function<void()> fn);
  void kick() { kick_.notify(sc_core::SC_ZERO_TIME); }
  void timer_thread();
  void output_thread();
  void rx_pin_thread();
  void inputs_thread();
  void start_of_simulation() override;

  Params params_;
  Core core_;
  Ps last_ps_ = 0;
  sc_core::sc_event kick_, out_kick_;
  std::multimap<Ps, std::function<void()>> outq_;
};

}  // namespace dt::soc::tm4c123::uart
