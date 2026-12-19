// SPDX-License-Identifier: Apache-2.0
// Clock and reset conventions.
//
// C1  Clocks are FUNCTIONAL: a clock is an sc_signal<double> carrying its
//     frequency in Hz (0 = stopped / gated). Nobody toggles a clock signal
//     every cycle (too slow for LT). A consumer converts cycles to time with
//     the current rate and re-reads the rate when value_changed_event() fires.
//     Example: the system-control model drives "sysclk_hz" = 80e6 after the PLL
//     locks; the CPU and timers read it.
// C2  Per-peripheral clock gating (e.g. TM4C RCGCx registers) is a separate
//     bool signal "clk_en" (true = clock running) OR is folded into a rate of 0.
//     The manifest states which.
// C3  Reset is sc_signal<bool>, true = held in reset (active high in the model,
//     whatever the pin polarity is on the real chip). Components return to
//     their reset state on the rising edge and stay idle while it is true.
//     A component may also offer a C++ reset() method for the test system.
// C4  A software-requested system reset (e.g. Cortex-M AIRCR.SYSRESETREQ) is an
//     output signal "sysresetreq" (pulse true); the reset controller decides
//     what it resets.
#pragma once

#include <systemc>
#include <cmath>
#include <cstdint>

#include "dt/common/irq.hpp"

namespace dt::common {

using ClockRate = sc_core::sc_signal<double>;
using ClockInPort = OptionalPort<sc_core::sc_signal_in_if<double>>;
using ClockOutPort = OptionalPort<sc_core::sc_signal_inout_if<double>>;

using ResetLine = sc_core::sc_signal<bool>;
using ResetInPort = OptionalPort<sc_core::sc_signal_in_if<bool>>;
using ResetOutPort = OptionalPort<sc_core::sc_signal_inout_if<bool>>;

// Time for n cycles at hz (hz <= 0 -> SC_ZERO_TIME; caller must handle a stopped clock).
inline sc_core::sc_time cycles_to_time(uint64_t n, double hz) {
  if (hz <= 0.0) return sc_core::SC_ZERO_TIME;
  return sc_core::sc_time(static_cast<double>(n) / hz, sc_core::SC_SEC);
}
// Whole cycles elapsed in t at hz (rounded down).
// Delay from "now" to an absolute deadline in seconds, for event.notify(). A deadline that is
// in the future but closer than the time resolution rounds up to one resolution step, so a
// method that re-arms itself until the deadline is reached cannot spin in one instant.
// (Added 2026-12-18 by the board integration: sysctl and memory looped forever after a reset.)
inline sc_core::sc_time time_until(double deadline_s, double now_s) {
  if (!(deadline_s > now_s)) return sc_core::SC_ZERO_TIME;
  sc_core::sc_time t(deadline_s - now_s, sc_core::SC_SEC);
  return t == sc_core::SC_ZERO_TIME ? sc_core::sc_get_time_resolution() : t;
}
inline uint64_t time_to_cycles(const sc_core::sc_time& t, double hz) {
  if (hz <= 0.0) return 0;
  return static_cast<uint64_t>(std::floor(t.to_seconds() * hz + 1e-9));
}

}  // namespace dt::common
