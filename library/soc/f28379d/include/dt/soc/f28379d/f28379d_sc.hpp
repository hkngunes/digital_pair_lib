// SPDX-License-Identifier: Apache-2.0
// SystemC/TLM-2.0 wrapper of the TMS320F28379D CPU1 subsystem (dt::soc::f28379d::Device).
//
// Loosely timed: the device runs `quantum` of its own time, then waits that long in
// SystemC (the CPU and its peripherals stay exactly in step with each other; the board
// sees them at most one quantum late). Ports:
//   sci_tx[i] / sci_rx[i]  character frames (dt::serial::SerialFrameExtension, the same
//                          protocol as the TM4C UART and its SerialEndpoint), i = 0..3 = SCI A..D
//   emif1 / emif2          TLM initiators for the EMIF chip-select windows. TLM byte address =
//                          C28x word address x 2, 16-bit little-endian accesses (EMIF16 bridge rule)
//   events                 every device event goes to dt::obs::Hub (source = module name)
// Power on (flash folder load + boot ROM) happens at time 0.
#pragma once

#include <memory>
#include <string>

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include "dt/obs/hub.hpp"
#include "dt/serial/serial_frame_tlm.hpp"
#include "dt/soc/f28379d/device.hpp"

namespace dt::soc::f28379d {

class F28379D : public sc_core::sc_module {
 public:
  SC_HAS_PROCESS(F28379D);
  tlm_utils::simple_initiator_socket_optional<F28379D> sci_tx[4];
  tlm_utils::simple_target_socket_tagged_optional<F28379D> sci_rx[4];
  tlm_utils::simple_initiator_socket_optional<F28379D> emif1;
  tlm_utils::simple_initiator_socket_optional<F28379D> emif2;

  F28379D(sc_core::sc_module_name name, const DeviceConfig& cfg,
          const sc_core::sc_time& quantum = sc_core::sc_time(10, sc_core::SC_US));

  Device& device() { return *dev_; }
  bool powered() const { return powered_; }
  const std::string& power_error() const { return power_err_; }
  dt::obs::Publisher& publisher() { return pub_; }

 private:
  void run();
  void sci_rx_b_transport(int id, tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  bool emif_access(tlm_utils::simple_initiator_socket_optional<F28379D>& s, uint32_t waddr, uint16_t& v, bool write);
  sc_core::sc_time offset() const;   // device time ahead of SystemC time

  std::unique_ptr<Device> dev_;
  sc_core::sc_time quantum_;
  dt::obs::Publisher pub_;
  bool powered_ = false;
  std::string power_err_;
};

}  // namespace dt::soc::f28379d
