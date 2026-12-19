// SPDX-License-Identifier: Apache-2.0
// "signal" and "analog" interfaces (architecture doc section 3).
//
// S1  A point-to-point digital signal with one driver is sc_core::sc_signal<bool>
//     (true = logic 1 / high). Multi-bit vectors use sc_signal<uint32_t> (or
//     uint64_t) and state their width in the manifest ("width": n).
// S2  A board wire with several possible drivers, pull resistors or open-drain
//     outputs (GPIO pins, buttons, LEDs, I2C lines) is a dt::common::Net
//     (net.hpp), not an sc_signal.
// S3  Change time is the SystemC time of the write; serial protocol lines at
//     signal level (UART TX/RX, SPI) are ordinary signals toggled at bit times.
// A1  An analog value is sc_core::sc_signal<double>; the unit is fixed per port
//     in the manifest ("unit": V, degC, deg, A, ...). SI base units unless the
//     manifest says otherwise. Time stamp = SystemC time of the write.
#pragma once

#include <systemc>
#include <cstdint>

#include "dt/common/irq.hpp"  // OptionalPort, write_if_bound, read_or

namespace dt::common {

using Signal = sc_core::sc_signal<bool>;
using SignalInPort = OptionalPort<sc_core::sc_signal_in_if<bool>>;
using SignalOutPort = OptionalPort<sc_core::sc_signal_inout_if<bool>>;

using Vector32 = sc_core::sc_signal<uint32_t>;
using Vector32InPort = OptionalPort<sc_core::sc_signal_in_if<uint32_t>>;
using Vector32OutPort = OptionalPort<sc_core::sc_signal_inout_if<uint32_t>>;

using Analog = sc_core::sc_signal<double>;
using AnalogInPort = OptionalPort<sc_core::sc_signal_in_if<double>>;
using AnalogOutPort = OptionalPort<sc_core::sc_signal_inout_if<double>>;

}  // namespace dt::common
