// SPDX-License-Identifier: Apache-2.0
// Dual Configuration IP (Configuration UG 683865, Avalon-MM address map). Offsets are bytes.
//   0x00 W  bit0 trigger reconfiguration, bit1 reset user watchdog
//   0x04 W  bit0 config_sel_overwrite, bit1 config_sel (applied by the next trigger)
//   0x08 W  read triggers: bit0 watchdog/current state, bit1 prev state 1, bit2 prev state 2, bit3 input reg
//   0x0C R  bit0 busy (<= busy_cycles clocks after each operation)
//   0x10 R  [11:0] watchdog value (0, not modelled), [12] watchdog enable (0), [16:13] msm_cs
//   0x14 R  previous state application 1   0x18 R previous state application 2 (M-12 field layout)
//   0x1C R  [0] config_sel_overwrite, [1] config_sel of the input register
#include "dt/fpga/max10/blocks.hpp"

namespace dt::fpga::max10 {

using namespace sc_core;

IpMax10DualBoot::IpMax10DualBoot(sc_module_name n, const Params& p)
    : RegBlock32(n, 0x20, p_f64(p, "latency_ns", 0.0)),
      busy_cycles_(static_cast<unsigned>(p_u64(p, "busy_cycles", 531))) {}

void IpMax10DualBoot::set_busy() {
  const double clk = clock_hz();
  busy_until_ = now_s() + (clk > 0 ? busy_cycles_ / clk : 0.0);
}

bool IpMax10DualBoot::reg_read(uint32_t off, uint32_t& v, bool) {
  switch (off) {
    case 0x0C: v = busy() ? 1u : 0u; return true;
    case 0x10: v = snap_wd_; return true;
    case 0x14: v = snap_prev1_; return true;
    case 0x18: v = snap_prev2_; return true;
    case 0x1C: v = snap_input_; return true;
    default: v = 0; return true;    // write-only registers and reserved read 0
  }
}

bool IpMax10DualBoot::reg_write(uint32_t off, uint32_t v, uint8_t be) {
  if (!(be & 1u)) return true;
  if (busy()) return true;          // writes are ignored while busy
  DualBootState& d = dev_->dual_boot();
  switch (off) {
    case 0x00:
      if (v & 3u) set_busy();
      if (v & 1u) dev_->request_reconfig(kSrcRunConfig, d.overwrite ? d.sel : -1);
      break;
    case 0x04:
      d.overwrite = v & 1u;
      d.sel = (v >> 1) & 1u;
      set_busy();
      break;
    case 0x08:
      if (v & 1u) snap_wd_ = (dev_->msm_cs() & 0xFu) << 13;
      if (v & 2u) snap_prev1_ = d.prev1;
      if (v & 4u) snap_prev2_ = d.prev2;
      if (v & 8u) snap_input_ = (d.overwrite ? 1u : 0u) | (uint32_t(d.sel) << 1);
      if (v & 0xFu) set_busy();
      break;
    default: break;
  }
  return true;
}

}  // namespace dt::fpga::max10
