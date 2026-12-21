// SPDX-License-Identifier: Apache-2.0
// Multi-lane (dual/quad) and DTR SPI on top of spi_frame + spi_link.
// PROPOSAL for library/common (see library/memory/mt25ql256/README.md, "Ortak katmana öneri").
// Kept next to the MT25QL256 model until the common layer owner accepts it; it only ADDS a
// header and changes neither spi_frame.hpp nor spi_link.hpp.
//
// Protocol name in manifests: spi_frame (unchanged). Rules:
//   QS1  No SpiLanesExtension, or lanes = 1 and dtr = false: the call is plain spi_frame
//        (full duplex, MOSI on DQ0, MISO on DQ1; the slave overwrites data_ptr with MISO).
//   QS2  lanes = 2 or 4: half duplex on DQ[lanes-1:0]. data_ptr is the bit stream in time
//        order, MSB first; each SCLK edge used for data carries `lanes` bits, the first
//        (most significant) of them on DQ[lanes-1]. So a byte goes out as 8/lanes groups and
//        the byte stream reads the same as on a single line.
//        The master fills the bits it drives. The slave overwrites the bits it drives and
//        leaves every other bit as the master wrote it; the master knows which part of the
//        call it reads back (data phase) and which it wrote (command, address).
//   QS3  dtr = true: two groups of `lanes` bits per SCLK period (rising, then falling edge).
//        SpiFrameExtension::bits counts data bits, so SCLK periods = bits / (lanes * (dtr ? 2 : 1)).
//   QS4  Dummy clocks are sent as bits like any other clock (lanes * (dtr ? 2 : 1) bits each);
//        the slave reads only what it needs from them (e.g. the XIP confirmation bit on DQ0
//        of the first dummy clock).
//   QS5  One chip-select-low period may span several calls (SpiLinkExtension cs_begin /
//        cs_end, rule SP2), each with its own lane width: e.g. QUAD I/O FAST READ (EBh) in
//        extended SPI = one call of 8 bits on 1 lane, then one call on 4 lanes with the
//        address, the dummy clocks and the data. A call must not change width mid-way.
//   QS6  A slave that does not know the extension treats every call as single lane. A
//        multi-lane master must therefore only be bound to slaves that implement QS1..QS5.
#pragma once

#include <cstdint>
#include <tlm>

namespace dt::iface {

struct SpiLanesExtension : tlm::tlm_extension<SpiLanesExtension> {
  uint8_t lanes = 1;  // 1, 2 or 4 data lines used in this call
  bool dtr = false;   // double transfer rate (QS3)

  tlm::tlm_extension_base* clone() const override { return new SpiLanesExtension(*this); }
  void copy_from(const tlm::tlm_extension_base& o) override {
    *this = static_cast<const SpiLanesExtension&>(o);
  }
};

}  // namespace dt::iface
