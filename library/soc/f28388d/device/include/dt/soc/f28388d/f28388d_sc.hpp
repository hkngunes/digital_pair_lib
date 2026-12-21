// SPDX-License-Identifier: Apache-2.0
// SystemC/TLM-2.0 wrapper of the TMS320F28388D (dt::soc::f28388d::F28388d: CPU1 + CPU2 + CM).
// Plan step M5.
//
// Loosely timed, as the F28379D wrapper: the device runs `quantum` of its own time (the three
// cores meet every `sync_ps` inside it), then waits that long in SystemC; the board sees the
// device at most one quantum late. Ports:
//   sci_tx[i] / sci_rx[i]  SCI A..D character frames (dt::serial::SerialFrameExtension, the same
//                          protocol as the TM4C UART and the F28379D). An SCI belongs to CPU1 or
//                          CPU2 by CPUSEL5; the pins and so the ports are the same either way.
//   uart0_tx / uart0_rx    the CM's UART0 character frames (same protocol)
//   events                 device events go to dt::obs::Hub with source "<name>.cpu1",
//                          "<name>.cpu2", "<name>.cm" (and ".cpu1_c28x", ".cpu2_c28x", ".cm_m4",
//                          ".cm_uart0" for the cores and the UART)
// Debugger: device().debug_halt(CoreId) / debug_continue(CoreId) stop one core while the other
// two and the board run on. Power on (flash folders, boot ROM) happens at time 0.
// No EMIF ports: the plan connects nothing to EMIF1/EMIF2 on Hakan's board.
#pragma once

#include <map>
#include <memory>
#include <string>

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include "dt/obs/hub.hpp"
#include "dt/serial/serial_frame_tlm.hpp"
#include "dt/soc/f28388d/device.hpp"

namespace dt::soc::f28388d {

class F28388D : public sc_core::sc_module {
 public:
  SC_HAS_PROCESS(F28388D);
  tlm_utils::simple_initiator_socket_optional<F28388D> sci_tx[4];
  tlm_utils::simple_target_socket_tagged_optional<F28388D> sci_rx[4];
  tlm_utils::simple_initiator_socket_optional<F28388D> uart0_tx;
  tlm_utils::simple_target_socket_optional<F28388D> uart0_rx;

  F28388D(sc_core::sc_module_name name, const F28388dConfig& cfg,
          const sc_core::sc_time& quantum = sc_core::sc_time(10, sc_core::SC_US));

  F28388d& device() { return *dev_; }
  bool powered() const { return powered_; }
  const PowerOnReport& power_report() const { return report_; }

 private:
  void run();
  void sci_rx_b_transport(int id, tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  void uart0_rx_b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  void send(tlm_utils::simple_initiator_socket_optional<F28388D>& s, const dt::serial::SerialFrame& f);
  sc_core::sc_time offset() const;   // device time ahead of SystemC time
  dt::obs::Publisher& pub(const std::string& source);

  std::unique_ptr<F28388d> dev_;
  sc_core::sc_time quantum_;
  std::map<std::string, std::unique_ptr<dt::obs::Publisher>> pubs_;
  bool powered_ = false;
  PowerOnReport report_;
};

}  // namespace dt::soc::f28388d
