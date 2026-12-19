// SPDX-License-Identifier: Apache-2.0
// LOCAL ADAPTER for the proposed common "dma request" convention
// (library/common/PROPOSALS_udma_hib.md, P-1). Namespace dt::dma so that the common
// version (dt/common/dma.hpp) can later replace it with type aliases and no ODR clash.
//
// R1  A peripheral offers, per DMA request source, two outputs of type sc_signal<bool>:
//       dma_req  "burst request"  (true = request; e.g. RX FIFO at/above its trigger level)
//       dma_sreq "single request" (true = request; e.g. RX FIFO not empty). Optional.
//     Names in a peripheral with several sources: dma_rx_req / dma_rx_sreq, dma_req[n] ...
// R2  Either a level or a pulse may be used. The controller latches a rising edge as one
//     pending request and also treats a high level as a request at every arbitration
//     (same idea as the NVIC rule I2). A level source must drop the line as soon as the
//     transfer it asked for has been made (sampled after the access, so the uDMA sees the
//     new level at its next arbitration). A pulse source asks for exactly one burst.
// R3  The controller drives, per source, dma_done: sc_signal<bool>, a short pulse when the
//     channel serving that source completes (basic/auto end, each ping-pong half, end of a
//     scatter-gather list). On TM4C123 this raises the PERIPHERAL's interrupt vector: the
//     board ORs it into the peripheral's NVIC line (dt::dma::IrqMerge below), or a
//     peripheral model may take it as an input and set a status bit of its own.
// R4  Data moves only over the bus: the controller is a TLM initiator on the same
//     BusRouter as the CPU (BusAttr.master_id = 1 for the uDMA). Peripherals need no
//     extra data path; FIFO registers are read/written as by the CPU.
// R5  Software requests (no peripheral) are registers of the controller, not signals.
// R6  The manifest of a peripheral lists its request ports with iface: signal, dir: out,
//     protocol: dma_req | dma_sreq, and the controller's ports with protocol dma_req |
//     dma_sreq | dma_done.
#pragma once

#include <systemc>
#include <string>

#include "dt/common/irq.hpp"
#include "dt/common/signal.hpp"

namespace dt::dma {

using ReqLine = sc_core::sc_signal<bool>;
using ReqOutPort = dt::common::SignalOutPort;   // peripheral side
using ReqInPort = dt::common::SignalInPort;     // controller side
using DoneOutPort = dt::common::SignalOutPort;  // controller side
using DoneInPort = dt::common::SignalInPort;    // peripheral side (optional)

// OR of N interrupt/request lines: peripheral irq + uDMA done -> one NVIC input (I3).
class IrqMerge : public sc_core::sc_module {
 public:
  sc_core::sc_vector<dt::common::IrqInPort> in;
  dt::common::IrqOutPort out;
  SC_HAS_PROCESS(IrqMerge);
  IrqMerge(sc_core::sc_module_name n, unsigned inputs = 2) : sc_core::sc_module(n), in("in", inputs), out("out") {
    SC_THREAD(run);
  }

 private:
  void run() {
    sc_core::sc_event_or_list evs;
    bool any = false;
    for (auto& p : in)
      if (p.size()) { evs |= p->value_changed_event(); any = true; }
    while (true) {
      bool v = false;
      for (auto& p : in) v = v || dt::common::read_or(p, false);
      dt::common::write_if_bound(out, v);
      if (!any) return;
      wait(evs);
    }
  }
};

}  // namespace dt::dma
