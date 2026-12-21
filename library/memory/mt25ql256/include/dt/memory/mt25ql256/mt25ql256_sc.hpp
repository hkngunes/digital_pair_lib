// SPDX-License-Identifier: Apache-2.0
// Micron MT25QL256ABA SystemC/TLM-2.0 component.
//
// Ports (all optional, bind only what the board uses):
//   spi      TLM-2.0 target socket, frame-level SPI: spi_frame + spi_link (SP1..SP6) and, for
//            dual/quad/DTR masters, SpiLanesExtension (QS1..QS6, dt/iface/spi_lanes.hpp).
//            Bind it to an SSI master, to spi_cs_demux.spi_out (with end_marker set, SP6) or
//            to an FPGA's active-serial / QSPI controller.
//   mem      TLM-2.0 target socket, BACK DOOR: byte address 0..32 MiB-1, read with
//            b_transport, read and write with transport_dbg. No timing, no protection, no
//            command protocol. For loaders, monitors and test systems, not for firmware.
//   reset_n  RESET# pin (low = reset)            wp_n  W#/DQ2 (extended SPI only)
//   hold_n   HOLD#/DQ3 (only reported, [F-20])
//
// The behaviour lives in Core (mt25ql256_core.hpp); this class maps simulation time and
// ports onto it, wakes up when a PROGRAM/ERASE ends (so events appear on time) and loads /
// saves the array.
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <string>

#include "dt/common/signal.hpp"
#include "dt/iface/spi_frame.hpp"
#include "dt/iface/spi_lanes.hpp"
#include "dt/iface/spi_link.hpp"
#include "dt/memory/mt25ql256/mt25ql256_core.hpp"
#include "dt/obs/hub.hpp"

namespace dt::memory::mt25ql256 {

// One field per manifest parameter (manifest.yaml is the reference).
struct Params {
  Config core;                 // timing, nvcr, status_nv, uid, check_clock
  std::string image_file;      // raw binary loaded at image_offset (rest erased)
  uint32_t image_offset = 0;
  std::string state_file;      // loaded at start if present (wins over image_file), saved at end
};

class Mt25ql256 : public sc_core::sc_module {
 public:
  tlm_utils::simple_target_socket_optional<Mt25ql256> spi;
  tlm_utils::simple_target_socket_optional<Mt25ql256> mem;
  dt::common::SignalInPort reset_n;
  dt::common::SignalInPort wp_n;
  dt::common::SignalInPort hold_n;

  SC_HAS_PROCESS(Mt25ql256);
  explicit Mt25ql256(sc_core::sc_module_name name, const Params& p = Params{});

  // ---- test-system hooks (same simulation clock) ----------------------------------------
  Core& core() { return core_; }
  uint8_t status() { core_.advance(now_s()); return core_.status(); }
  uint8_t flag_status() { core_.advance(now_s()); return core_.flag_status(); }
  bool busy() { core_.advance(now_s()); return core_.busy(); }
  void power_cycle() { core_.power_on(now_s()); kick_.notify(); }
  void fail_next_operation() { core_.fail_next_operation(); }
  void save_state(const std::string& path) const { core_.save_state(path); }

  void set_event_sink(dt::obs::EventSink s) { core_.publisher().set_local_sink(std::move(s)); }
  dt::obs::Publisher& publisher() { return core_.publisher(); }

 private:
  static double now_s() { return sc_core::sc_time_stamp().to_seconds(); }
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  void mem_b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  unsigned int mem_dbg(tlm::tlm_generic_payload& gp);
  void op_thread();
  void pins_method();
  void end_of_elaboration() override;
  void end_of_simulation() override;

  Params params_;
  Core core_;
  sc_core::sc_event kick_;
};

}  // namespace dt::memory::mt25ql256
