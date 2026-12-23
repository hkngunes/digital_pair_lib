// SPDX-License-Identifier: Apache-2.0
// SystemC/TLM-2.0 wrapper of the EMIF16 bridge (manifest type: emif_bridge, width 16).
//
//   CPU side  : `cpu` target socket. The CPU model's EMIF chip-select window is mapped
//               onto it with a BusRouter, so the bridge sees OFFSETS (bus.hpp B2).
//               Default unit is bytes (C28x word address * 2), see README "CPU tarafı".
//   FPGA side : `fpga` initiator socket -> FpgaContainer::bridge (16-bit LE accesses).
//   Timing    : delay += EMxCLK cycles of the access / emif_clk (B6, no wait()).
//   Live EMIF : optional `cs_cr` / `wccr` inputs carry the firmware-written ASYNC_CSx_CR /
//               ASYNC_WCCR values from the CPU-side EMIF controller model; unbound -> params.
//               An initiator with its own EMIF controller model sends EmifCycleExtension with
//               the access instead (emif_cycle_tlm.hpp): live registers and clock per access,
//               and the controller, not the bridge, times the cycle.
//   Timeout   : `at_pulse` goes high for one delta when an extended wait times out; the
//               CPU-side EMIF controller latches it into INT_RAW.AT.
//   Warnings  : emif_fpga_error, emif_timing_violation and emif_config_mismatch are reported on
//               the first access of a series (firmware polling an FPGA that is not configured
//               yet would flood the log); a good access, or a new ASYNC_CSx_CR, arms them again.
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include <cstdint>

#include "dt/common/bus.hpp"
#include "dt/common/clock.hpp"
#include "dt/common/irq.hpp"
#include "dt/fpga/bridges/emif16/emif16_core.hpp"
#include "dt/obs/hub.hpp"

namespace dt::fpga::emif16 {

class Emif16Bridge : public sc_core::sc_module {
 public:
  tlm_utils::simple_target_socket<Emif16Bridge> cpu;
  tlm_utils::simple_initiator_socket<Emif16Bridge> fpga;
  dt::common::ClockInPort emif_clk;                                          // Hz (C1)
  dt::common::OptionalPort<sc_core::sc_signal_in_if<uint32_t>> cs_cr;        // live ASYNC_CSx_CR
  dt::common::OptionalPort<sc_core::sc_signal_in_if<uint32_t>> wccr;         // live ASYNC_WCCR
  dt::common::IrqOutPort at_pulse;                                           // async timeout pulse
  dt::common::ResetInPort reset;                                             // C3

  SC_HAS_PROCESS(Emif16Bridge);
  Emif16Bridge(sc_core::sc_module_name n, Config cfg = {}, double emif_clk_hz = 100e6);

  Core& core() { return core_; }
  const Core& core() const { return core_; }
  void set_emif_clk_hz(double hz) { emif_clk_hz_ = hz; }
  double emif_clk_hz() const;

  // Where to map `cpu` in the CPU's address space (CPU units, see Config::cpu_addressing).
  uint64_t cpu_window_base() const;
  uint64_t cpu_window_size() const { return core_.window_size_cpu_units(); }

  dt::obs::Publisher& publisher() { return pub_; }

 private:
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned transport_dbg(tlm::tlm_generic_payload& gp);
  Status fpga_cycle(FpgaCycle& c);
  bool dbg_half(bool write, uint64_t addr, uint8_t* two);
  void on_reset();
  void end_of_elaboration() override;
  void clear_at();
  void emit_access(bool write, uint64_t off, unsigned len, const AccessResult& r, double t);

  Core core_;
  double emif_clk_hz_;
  sc_core::sc_event at_clear_ev_;
  bool at_pending_ = false;
  bool fpga_err_reported_ = false, violation_reported_ = false, mismatch_reported_ = false;
  uint32_t reported_cr_ = 0;
  dt::obs::Publisher pub_;
};

}  // namespace dt::fpga::emif16
