// SPDX-License-Identifier: Apache-2.0
// TLM extension of one asynchronous EMIF bus cycle, from a CPU-side EMIF controller model that
// times the cycle itself (F28388D: dt::soc::f28388d::emif::Emif) to what sits on the chip select.
//
//   controller -> device : the live registers (ASYNC_CSx_CR, ASYNC_WCCR) and EMxCLK
//   device -> controller : handled = true and the EMxWAIT cycles it asks for (wait_cycles)
//
// With this extension the EMIF16 bridge uses the live register values for this access (no
// cs_cr / wccr / emif_clk wiring), adds nothing to the TLM delay (setup, strobe, hold,
// turnaround, the wait cycles and the timeout are the controller's, INT_RAW.AT included) and
// does not pulse at_pulse. A target that does not know the extension leaves handled = false; the
// controller then turns the delay the target added into wait cycles. Initiators without a
// controller model (F28379D, EmifMasterStim) do not attach it: the bridge times the cycle.
#pragma once

#include <cstdint>
#include <tlm>

#include "dt/fpga/bridges/emif16/emif_async.hpp"

namespace dt::fpga::emif {

struct EmifCycleExtension : tlm::tlm_extension<EmifCycleExtension> {
  unsigned emif = 1, cs = 2;
  uint32_t cs_cr = kCsCrReset, wccr = kWccrReset;
  double emif_clk_hz = 0;
  bool handled = false;        // set by the device
  uint64_t wait_cycles = 0;    // set by the device: EMxCLK cycles it holds EMxWAIT

  tlm::tlm_extension_base* clone() const override { return new EmifCycleExtension(*this); }
  void copy_from(const tlm::tlm_extension_base& o) override { *this = static_cast<const EmifCycleExtension&>(o); }
};

}  // namespace dt::fpga::emif
