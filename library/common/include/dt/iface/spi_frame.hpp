// SPDX-License-Identifier: Apache-2.0
// Frame-level SPI transport on top of TLM-2.0 generic payload.
//
// ASSUMPTION: The architecture document (section 3) leaves open whether SPI is
// connected at signal level or at frame level. Until the library defines a
// common SPI protocol, this component offers both:
//   * signal level: cs_n / sclk / mosi / miso "signal" ports, and
//   * frame level: a TLM-2.0 target socket using the convention below.
//
// Frame-level convention (proposal for library/common):
//   - One b_transport call == one chip-select-low period (one SPI frame).
//   - data_ptr holds the MOSI bits, MSB first, left-aligned in the bytes;
//     data_length = ceil(bits / 8).
//   - The slave overwrites data_ptr in place with the MISO bits (full duplex).
//   - The command field is ignored (TLM_IGNORE_COMMAND recommended).
//   - SpiFrameExtension (optional) gives the exact bit count and SCLK rate.
//     Without it, bits = data_length * 8.
#pragma once

#include <cstdint>
#include <tlm>

namespace dt::iface {

struct SpiFrameExtension : tlm::tlm_extension<SpiFrameExtension> {
  unsigned bits = 0;       // number of SCLK cycles in this frame (0 = use data_length*8)
  double sclk_hz = 0.0;    // 0 = unknown; used for timing annotation and checks
  unsigned cs_index = 0;   // chip-select index for multi-CS masters (informational)

  tlm::tlm_extension_base* clone() const override { return new SpiFrameExtension(*this); }
  void copy_from(const tlm::tlm_extension_base& other) override {
    *this = static_cast<const SpiFrameExtension&>(other);
  }
};

}  // namespace dt::iface
