// SPDX-License-Identifier: Apache-2.0
// SPI link conventions on top of dt/iface/spi_frame.hpp (PROPOSAL for library/common,
// see library/common/PROPOSALS_ssi_i2c.md P-1). Kept here as a local copy until the
// common layer owner accepts it; it only ADDS a header and never changes spi_frame.hpp.
//
// Protocol name in manifests: spi_frame (unchanged). The rules below refine it:
//   SP1  Data layout is spi_frame's: data_ptr = MOSI bits MSB first, left aligned;
//        the slave overwrites them in place with MISO bits (full duplex).
//        SpiFrameExtension::bits = number of SCLK cycles, sclk_hz = clock rate.
//   SP2  A master that knows where its chip select toggles adds SpiLinkExtension.
//        cs_begin = this call starts a chip-select-low period; cs_end = chip select
//        goes high right after it. A slave that ignores the extension treats every
//        call as one whole CS-low period, which is exact whenever cs_begin && cs_end.
//   SP3  A master calls b_transport when the frame has been shifted (end of its last
//        clock) with delay = 0; the frame began bits/sclk_hz earlier. A slave may add
//        the frame duration to delay (the AS5048A does); the master ignores the
//        returned delay because it owns the timing.
//   SP4  Not driven MISO (no slave selected, slave output disabled) reads as all ones.
//   SP5  Microwire (format = Microwire): bits = 8 + 1 + n. The first 8 bits are the
//        command, then one turnaround clock, then n reply bits from the slave.
//        TI synchronous serial (format = TiSsf): one word per call, frame pulse
//        before each word, cs_begin = cs_end = true.
#pragma once

#include <cstdint>
#include <tlm>

namespace dt::iface {

enum class SpiFormat : uint8_t { Motorola = 0, TiSsf = 1, Microwire = 2 };

struct SpiLinkExtension : tlm::tlm_extension<SpiLinkExtension> {
  uint8_t mode = 0;                 // Motorola SPI mode: (CPOL << 1) | CPHA
  SpiFormat format = SpiFormat::Motorola;
  bool cs_begin = true;             // SP2
  bool cs_end = true;               // SP2
  bool lsb_first = false;           // TM4C SSI is always MSB first
  unsigned master_id = 0;           // informational (instance number)

  tlm::tlm_extension_base* clone() const override { return new SpiLinkExtension(*this); }
  void copy_from(const tlm::tlm_extension_base& o) override {
    *this = static_cast<const SpiLinkExtension&>(o);
  }
};

// Detaches a stack-allocated extension when the payload goes out of scope, also
// when SystemC unwinds a blocked thread at the end of the simulation.
template <typename E>
struct SpiExtensionGuard {
  tlm::tlm_generic_payload& gp;
  E* ext;
  ~SpiExtensionGuard() { if (gp.get_extension<E>() == ext) gp.clear_extension(ext); }
};

}  // namespace dt::iface
