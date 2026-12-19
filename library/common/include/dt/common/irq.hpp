// SPDX-License-Identifier: Apache-2.0
// "irq" interface (architecture doc section 3).
//
// Convention I1: an IRQ line is an sc_core::sc_signal<bool>; true = asserted.
//   Peripherals hold the line high while their (masked) interrupt status is set
//   and drop it when software clears the cause (level). This matches the
//   TM4C123 peripherals and most MCUs.
// Convention I2: a source that only pulses (event-type) drives true for at least
//   one delta cycle; interrupt controllers MUST latch the rising edge as pending
//   (the Cortex-M NVIC does: a rising edge sets pending, a high level keeps
//   re-pending after the handler returns).
// Convention I3: the "source id" of the architecture doc is the controller input
//   index the line is bound to (e.g. NVIC irq[5] = UART0 on TM4C123). Several
//   sources must not share one line; use an OR gate component if a board needs it.
//
// Port typedefs (optional binding, so unused lines can stay open):
#pragma once

#include <systemc>

namespace dt::common {

template <typename IF>
using OptionalPort = sc_core::sc_port<IF, 1, sc_core::SC_ZERO_OR_MORE_BOUND>;

using IrqLine = sc_core::sc_signal<bool>;
using IrqOutPort = OptionalPort<sc_core::sc_signal_inout_if<bool>>;   // peripheral side
using IrqInPort = OptionalPort<sc_core::sc_signal_in_if<bool>>;       // controller side

// Write only if the port is bound (helper for optional ports).
template <typename P, typename T>
inline void write_if_bound(P& port, const T& v) {
  if (port.size() > 0) port->write(v);
}
template <typename P, typename T>
inline T read_or(P& port, const T& dflt) {
  return port.size() > 0 ? port->read() : dflt;
}

}  // namespace dt::common
