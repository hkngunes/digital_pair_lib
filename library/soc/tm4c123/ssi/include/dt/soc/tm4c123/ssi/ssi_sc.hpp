// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM SSI, SystemC/TLM-2.0 component (one instance = one SSIn).
//
// Ports (all optional except bus; bind only what the board uses):
//   bus        TLM target, 4 KiB register window (common bus rules B1..B8)
//   irq        irq out, level, true while (SSIRIS & SSIIM) != 0 (NVIC 7 / 34 / 57 / 58)
//   sysclk_hz  clock in (Hz, C1); default Params::sysclk_hz
//   piosc_hz   clock in, PIOSC (used when SSICC = 0x5); default 16 MHz
//   clk_en     signal in, RCGCSSI bit (C2); false -> register access = GENERIC_ERROR
//   reset      reset in (C3), SRSSI bit
//   spi_out    spi_frame initiator (master): one b_transport per word at its end
//              (rules SP1..SP5 in dt/iface/spi_link.hpp). AS5048A binds here.
//   spi_in     spi_frame target (slave mode, MS = 1)
//   clk_out, fss_out, tx   signal out: SSInClk, SSInFss, SSInTx pins (bit-level timing)
//   clk_oe, fss_oe, tx_oe  signal out: true while the SSI drives that pin (gpio bind_alt oe)
//   clk_in, fss_in, rx     signal in: SSInClk/SSInFss (slave) and SSInRx (MISO as master,
//                          MOSI as slave)
//   dma_rx_req, dma_tx_req signal out, simplified uDMA requests [S-13] (single -> udma.sreq)
//   dma_rx_burst, dma_tx_burst signal out, burst requests (FIFO half full / half empty) -> udma.req (2026-12-18)
//
// Master MISO source, first that applies: loopback (LBM), spi_out if bound, rx pin
// if bound, otherwise all ones (line not driven, SP4).
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include <functional>
#include <map>
#include <memory>
#include <string>

#include "dt/common/clock.hpp"
#include "dt/common/irq.hpp"
#include "dt/common/signal.hpp"
#include "dt/iface/spi_frame.hpp"
#include "dt/iface/spi_link.hpp"
#include "dt/soc/tm4c123/ssi/ssi_core.hpp"

namespace dt::soc::tm4c123::ssi {

// One field per manifest parameter (manifest.yaml is the reference).
struct Params {
  unsigned index = 0;                   // 0..3 -> SSI0..SSI3
  double sysclk_hz = 16e6;              // used while the sysclk_hz port is unbound
  std::string reserved_access = "raz";  // raz | fault
  unsigned rx_timeout_clocks = 32;      // [S-6]
  unsigned frame_gap_clocks = 1;        // [S-8]
};

class Ssi : public sc_core::sc_module {
 public:
  tlm_utils::simple_target_socket<Ssi> bus;
  dt::common::IrqOutPort irq;
  dt::common::ClockInPort sysclk_hz;
  dt::common::ClockInPort piosc_hz;
  dt::common::SignalInPort clk_en;
  dt::common::ResetInPort reset;
  tlm_utils::simple_initiator_socket_optional<Ssi> spi_out;
  tlm_utils::simple_target_socket_optional<Ssi> spi_in;
  dt::common::SignalOutPort clk_out, fss_out, tx;
  dt::common::SignalOutPort clk_oe, fss_oe, tx_oe;
  dt::common::SignalInPort clk_in, fss_in, rx;
  dt::common::SignalOutPort dma_rx_req, dma_tx_req;
  dt::common::SignalOutPort dma_rx_burst, dma_tx_burst;   // 2026-12-18

  SC_HAS_PROCESS(Ssi);
  explicit Ssi(sc_core::sc_module_name name, const Params& p = Params{});

  Core& core() { return core_; }
  void set_event_sink(dt::obs::EventSink sink) { core_.publisher().set_local_sink(std::move(sink)); }

 private:
  Ps now_ps(const sc_core::sc_time& delay = sc_core::SC_ZERO_TIME);
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned transport_dbg(tlm::tlm_generic_payload& gp);
  void spi_in_b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  void word_started(const Word& w);
  void schedule_pins(const Word& w, std::shared_ptr<uint32_t> sampled);
  uint16_t link_exchange(const Word& w, bool cs_end);
  void schedule(Ps at, std::function<void()> fn);
  void refresh_idle_pins();
  void kick() { kick_.notify(sc_core::SC_ZERO_TIME); }
  void timer_thread();
  void output_thread();
  void slave_pin_thread();
  void inputs_thread();
  void start_of_simulation() override;

  Params params_;
  Core core_;
  Ps last_ps_ = 0;
  sc_core::sc_event kick_, out_kick_;
  std::multimap<Ps, std::function<void()>> outq_;
};

}  // namespace dt::soc::tm4c123::ssi
