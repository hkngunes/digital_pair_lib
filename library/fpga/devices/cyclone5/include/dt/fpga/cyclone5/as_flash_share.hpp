// SPDX-License-Identifier: Apache-2.0
// Shared serial configuration flash (manifest type cyclone5_as_flash_share). On a board the
// FPGA's AS pins and a host SPI port (e.g. the C2000 that updates the FPGA image) reach the
// same flash; the FPGA tri-states its AS pins in user mode. This part joins both frame-level
// SPI masters (spi_frame / spi_link) to one flash:
//   fpga   target: bind Cyclone5Fpga::as_spi here
//   host   target: the host SPI master (or its chip-select demux output)
//   flash  initiator: the flash model's SPI target (e.g. the MT25QL256 model)
//   fpga_active  in: Cyclone5Fpga::as_active. A host frame while it is high is a bus conflict:
//          not forwarded, MISO reads all ones, Warn event as_bus_conflict (on the board the
//          host would corrupt the configuration). Unbound: never a conflict.
// Frames pass through unchanged (data, extensions, delay).
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include "dt/common/signal.hpp"
#include "dt/obs/hub.hpp"

namespace dt::fpga::cyclone5 {

class AsFlashShare : public sc_core::sc_module {
 public:
  tlm_utils::simple_target_socket<AsFlashShare> fpga, host;
  tlm_utils::simple_initiator_socket<AsFlashShare> flash;
  dt::common::SignalInPort fpga_active;

  explicit AsFlashShare(sc_core::sc_module_name n);
  uint64_t fpga_frames() const { return nf_; }
  uint64_t host_frames() const { return nh_; }
  uint64_t conflicts() const { return nc_; }

 private:
  void from_fpga(tlm::tlm_generic_payload& gp, sc_core::sc_time& d);
  void from_host(tlm::tlm_generic_payload& gp, sc_core::sc_time& d);
  uint64_t nf_ = 0, nh_ = 0, nc_ = 0;
  dt::obs::Publisher pub_;
};

}  // namespace dt::fpga::cyclone5
