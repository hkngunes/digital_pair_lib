// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM watchdog, SystemC/TLM-2.0 component (one instance = WDT0 or WDT1),
// plus IrqOr2: WDT0 and WDT1 share NVIC input 18, and a line has one driver (I3).
//
// Ports (all optional except bus):
//   bus         TLM target, 4 KiB window (WDT0 0x40000000, WDT1 0x40001000)
//   irq         irq out, level: RIS && INTEN && INTTYPE = 0  -> IrqOr2 -> NVIC 18
//   nmi         signal out, level: RIS && INTEN && INTTYPE = 1 -> CPU NMI input [W-5]
//   clk_hz      clock in: WDT0 <- sysctl.sysclk_hz, WDT1 <- sysctl.piosc_hz
//   clk_en      signal in: RCGCWD bit (C2); false -> access = GENERIC_ERROR, counter frozen
//   reset       reset in (C3): SRWD bit or system reset
//   debug_halt  signal in: CPU halted by the debugger (WDTTEST.STALL)
//   reset_req   signal out: pulse on the second time-out with RESEN -> sysctl.wdt0_reset / wdt1_reset
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <functional>
#include <map>
#include <string>

#include "dt/common/clock.hpp"
#include "dt/common/irq.hpp"
#include "dt/common/signal.hpp"
#include "dt/soc/tm4c123/watchdog/wdt_core.hpp"

namespace dt::soc::tm4c123::watchdog {

struct Params {
  unsigned index = 0;                   // 0 = WDT0, 1 = WDT1
  double clk_hz = 16e6;                 // used while clk_hz is unbound
  unsigned wrc_cycles = 4;              // WDT1 write synchronisation [W-6]
  bool drop_busy_writes = false;        // WDT1: drop writes made while WRC = 0 [W-6]
  std::string reserved_access = "raz";  // raz | fault
  double access_latency_ns = 0;
  double pulse_ns = 1;                  // reset_req pulse width
};

class Watchdog : public sc_core::sc_module {
 public:
  tlm_utils::simple_target_socket<Watchdog> bus;
  dt::common::IrqOutPort irq;
  dt::common::SignalOutPort nmi;
  dt::common::ClockInPort clk_hz;
  dt::common::SignalInPort clk_en;
  dt::common::ResetInPort reset;
  dt::common::SignalInPort debug_halt;
  dt::common::SignalOutPort reset_req;

  SC_HAS_PROCESS(Watchdog);
  explicit Watchdog(sc_core::sc_module_name name, const Params& p = Params{});
  Core& core() { return core_; }
  void set_event_sink(dt::obs::EventSink sink) { core_.publisher().set_local_sink(std::move(sink)); }

 private:
  Ps now_ps(const sc_core::sc_time& delay = sc_core::SC_ZERO_TIME);
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned transport_dbg(tlm::tlm_generic_payload& gp);
  void schedule(Ps at, std::function<void()> fn);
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

// OR of two level interrupt lines (WDT0 + WDT1 -> NVIC 18).
class IrqOr2 : public sc_core::sc_module {
 public:
  dt::common::IrqInPort in0, in1;
  dt::common::IrqOutPort out;
  SC_HAS_PROCESS(IrqOr2);
  explicit IrqOr2(sc_core::sc_module_name n) : sc_core::sc_module(n), in0("in0"), in1("in1"), out("out") {
    SC_THREAD(run);
  }

 private:
  void run() {
    sc_core::sc_event_or_list evs;
    bool any = false;
    if (in0.size()) { evs |= in0->value_changed_event(); any = true; }
    if (in1.size()) { evs |= in1->value_changed_event(); any = true; }
    while (true) {
      dt::common::write_if_bound(out, dt::common::read_or(in0, false) || dt::common::read_or(in1, false));
      if (!any) return;
      wait(evs);
    }
  }
};

}  // namespace dt::soc::tm4c123::watchdog
