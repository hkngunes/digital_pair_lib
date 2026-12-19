// SPDX-License-Identifier: Apache-2.0
// TLM-2.0 carrier for SerialFrame (uart_frame convention U1..U4 in serial_frame.hpp).
// Separate header so that the plain C++ core models do not need SystemC.
#pragma once

#include <tlm>

#include "dt/serial/serial_frame.hpp"

namespace dt::serial {

struct SerialFrameExtension : tlm::tlm_extension<SerialFrameExtension> {
  SerialFrame frame;
  tlm::tlm_extension_base* clone() const override { return new SerialFrameExtension(*this); }
  void copy_from(const tlm::tlm_extension_base& o) override {
    frame = static_cast<const SerialFrameExtension&>(o).frame;
  }
};

}  // namespace dt::serial
