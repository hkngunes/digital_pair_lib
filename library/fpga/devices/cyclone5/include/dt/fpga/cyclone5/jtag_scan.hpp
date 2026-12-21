// SPDX-License-Identifier: Apache-2.0
// Frame-level JTAG on top of TLM-2.0 generic payload (protocol name in manifests: jtag_scan).
// PROPOSAL for library/common (see CYCLONE5_NOTLARI.md "Ortak katman önerileri"); kept in this
// folder and namespace until the common layer owner accepts it. Same spirit as spi_frame:
//   JS1 One b_transport = a run of TCK cycles. data_ptr = TDI bits, bit i of cycle i is bit (i % 8)
//       of byte i / 8 (LSB first); data_length = ceil(bits / 8).
//   JS2 JtagScanExtension (required): bits = number of TCK cycles, tms = TMS bits in the same
//       layout (pointer valid during the call), tck_hz = TCK rate (0 = unknown).
//   JS3 The TAP overwrites data_ptr in place with TDO bits: TDO sampled by the master at the
//       rising edge of each cycle (see jtag_tap.hpp). Not driven TDO reads as 1.
//   JS4 The master calls at the end of its last TCK cycle with delay = 0 and owns the timing
//       (bits / tck_hz); the TAP does not add delay. Missing extension -> GENERIC_ERROR.
#pragma once

#include <cstdint>
#include <tlm>

namespace dt::fpga::cyclone5 {

struct JtagScanExtension : tlm::tlm_extension<JtagScanExtension> {
  unsigned bits = 0;
  const uint8_t* tms = nullptr;
  double tck_hz = 0.0;
  tlm::tlm_extension_base* clone() const override { return new JtagScanExtension(*this); }
  void copy_from(const tlm::tlm_extension_base& o) override { *this = static_cast<const JtagScanExtension&>(o); }
};

}  // namespace dt::fpga::cyclone5
