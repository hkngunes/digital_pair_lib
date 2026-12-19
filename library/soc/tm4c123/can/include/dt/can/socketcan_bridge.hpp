// SPDX-License-Identifier: Apache-2.0
// Bridge between the simulated CAN bus and a Linux SocketCAN interface (vcan0,
// can0 with a USB adapter, ...). Behaves as one more node on dt::can::CanBus:
//   - every valid frame on the simulated bus is written to the socket;
//   - frames read from the socket are queued and sent on the simulated bus
//     (arbitrating like a real node, at the configured bit rate);
//   - it ACKs frames (stands in for the real nodes behind the socket) unless ack=false.
// Host tools: `candump vcan0`, `cansend vcan0 123#DEADBEEF` (can-utils).
// Not real-time: the socket is polled every poll_s of SIMULATION time.
// If the socket cannot be opened (no AF_CAN, no interface) the bridge reports
// `socket_error` and stays on the bus as a plain ACKing node (test hooks still work).
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include <deque>
#include <functional>
#include <string>

#include "dt/can/can_frame_tlm.hpp"
#include "dt/obs/hub.hpp"

struct can_frame;  // <linux/can.h>

namespace dt::can {

struct SocketCanParams {
  std::string ifname = "vcan0";
  double bitrate = 500e3;   // bit rate of frames injected from the host side
  double poll_s = 100e-6;   // socket poll period (simulation time)
  bool ack = true;          // ACK frames on behalf of the host side
};

class SocketCanBridge : public sc_core::sc_module {
 public:
  tlm_utils::simple_initiator_socket_optional<SocketCanBridge> can_tx;
  tlm_utils::simple_target_socket_optional<SocketCanBridge> can_rx;

  SC_HAS_PROCESS(SocketCanBridge);
  SocketCanBridge(sc_core::sc_module_name name, const SocketCanParams& p = SocketCanParams{});
  ~SocketCanBridge() override;

  bool socket_open() const { return fd_ >= 0; }
  // Conversion helpers (unit-testable without a socket). Returns false for frames
  // the other side cannot represent (never for valid classic CAN frames).
  static bool to_linux(const CanFrame& f, ::can_frame& out);
  static bool from_linux(const ::can_frame& in, double bit_time_s, CanFrame& out);

  // Test hooks: inject as if read from the socket (bit time = 1 / bitrate) / observe writes.
  void host_inject(const CanFrame& f);
  std::function<void(const CanFrame&)> on_host_write;
  uint64_t to_host() const { return n_to_host_; }
  uint64_t from_host() const { return n_from_host_; }

 private:
  void rx_b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  void send_link(CanFrameExtension& e);
  void offer_head(Ps at);
  void poll_thread();
  void end_of_elaboration() override;

  SocketCanParams p_;
  int fd_ = -1;
  std::deque<CanFrame> queue_;
  bool offered_ = false;
  uint64_t n_to_host_ = 0, n_from_host_ = 0;
  dt::obs::Publisher pub_;
};

}  // namespace dt::can
