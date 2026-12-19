// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM uDMA, SystemC/TLM-2.0 component.
//
// Ports (all optional except bus and master):
//   bus        TLM target, 4 KiB register window (map at 0x400FF000)
//   master     TLM initiator: control table + data. Bind to the system BusRouter target
//              (the same router the CPU uses). BusAttr.master_id = Params::master_id.
//   req[i], sreq[i]  signal in, burst / single request of source i (udma_regs.hpp Source,
//              e.g. req[UART0_RX]); level or pulse (R1, R2). Lookup by name: req_port("adc0_ss3").
//   done[i]    signal out, pulse when the channel serving source i completes (R3)
//   irq_sw     irq out, pulse: software channel complete -> NVIC 46
//   irq_err    irq out, level: bus error until ERRCLR -> NVIC 47
//   clk_hz     clock in (system clock); clk_en signal in (RCGCDMA, C2); reset in (SRDMA / sys_reset)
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
#include "dt/dma/dma_request.hpp"
#include "dt/soc/tm4c123/udma/udma_core.hpp"

namespace dt::soc::tm4c123::udma {

struct Params {
  double clk_hz = 16e6;                 // used while clk_hz is unbound
  unsigned arb_overhead_cycles = 4;     // [D-9]
  unsigned element_cycles = 1;          // [D-9]
  unsigned master_id = 1;               // BusAttr.master_id of the uDMA's accesses
  std::string reserved_access = "raz";  // raz | fault
  double access_latency_ns = 0;         // register access latency
  double pulse_ns = 12.5;               // width of done / irq_sw pulses
};

class Udma : public sc_core::sc_module {
 public:
  tlm_utils::simple_target_socket<Udma> bus;
  tlm_utils::simple_initiator_socket<Udma> master;
  sc_core::sc_vector<dt::dma::ReqInPort> req, sreq;
  sc_core::sc_vector<dt::dma::DoneOutPort> done;
  dt::common::IrqOutPort irq_sw, irq_err;
  dt::common::ClockInPort clk_hz;
  dt::common::SignalInPort clk_en;
  dt::common::ResetInPort reset;

  SC_HAS_PROCESS(Udma);
  explicit Udma(sc_core::sc_module_name name, const Params& p = Params{});

  dt::dma::ReqInPort& req_port(const std::string& source);    // throws on unknown name
  dt::dma::ReqInPort& sreq_port(const std::string& source);
  dt::dma::DoneOutPort& done_port(const std::string& source);

  Core& core() { return core_; }
  void set_event_sink(dt::obs::EventSink sink) { core_.publisher().set_local_sink(std::move(sink)); }

 private:
  Ps now_ps(const sc_core::sc_time& delay = sc_core::SC_ZERO_TIME);
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned transport_dbg(tlm::tlm_generic_payload& gp);
  bool mem_access(bool write, uint32_t addr, unsigned size, uint32_t& v, Ps& delay);
  void pulse(dt::common::SignalOutPort& port, Ps at);
  void schedule(Ps at, std::function<void()> fn);
  void engine_thread();
  void output_thread();
  void inputs_thread();
  void start_of_simulation() override;
  bool runnable() const;

  Params params_;
  Core core_;
  Ps last_ps_ = 0, step_base_ = 0;
  bool in_reset_ = false;
  sc_core::sc_event kick_, out_kick_;
  std::multimap<Ps, std::function<void()>> outq_;
};

}  // namespace dt::soc::tm4c123::udma
