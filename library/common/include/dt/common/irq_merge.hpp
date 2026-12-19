// SPDX-License-Identifier: Apache-2.0
// IrqMerge: N-input OR gate for interrupt / request lines (rule I3 says one source per
// controller input; when the chip ORs several sources into one NVIC line, e.g. WDT0 + WDT1 on
// TM4C123 IRQ 18, the board puts an IrqMerge in between). Generalises watchdog's IrqOr2.
// Added 2026-12-18 by the board-integration thread (PROPOSALS_udma_hib.md P-1, additive).
#pragma once

#include <systemc>

#include "dt/common/irq.hpp"

namespace dt::common {

class IrqMerge : public sc_core::sc_module {
 public:
  sc_core::sc_vector<IrqInPort> in;
  IrqOutPort out;

  SC_HAS_PROCESS(IrqMerge);
  // Every input must be bound (static sensitivity).
  IrqMerge(sc_core::sc_module_name n, unsigned inputs)
      : sc_core::sc_module(n), in("in", inputs), out("out") {
    SC_METHOD(eval);
    for (auto& p : in) sensitive << p;
  }

 private:
  void eval() {
    bool v = false;
    for (auto& p : in) v = v || (p.size() > 0 && p->read());
    write_if_bound(out, v);
  }
};

}  // namespace dt::common
