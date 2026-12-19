// SPDX-License-Identifier: Apache-2.0
// SystemC frame-level CAN bus (interconnect) around dt::can::BusCore.
//
//   dt::can::CanBus bus{"can_bus"};
//   can0.can_tx.bind(bus.nodes);  bus.to_nodes.bind(can0.can_rx);   // K8: same order
//   can1.can_tx.bind(bus.nodes);  bus.to_nodes.bind(can1.can_rx);
//
// Test system (same simulation time, no SystemC sockets needed):
//   int t = bus.add_test_node("tester", /*ack=*/true);
//   bus.send(t, frame);                       // queued, arbitrates like a real node
//   bus.on_frame = [](const CanFrame&, const FrameOutcome&) { ... };   // monitor
//   bus.core().inject_error(FrameError::Crc); // fault injection
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/multi_passthrough_initiator_socket.h>
#include <tlm_utils/multi_passthrough_target_socket.h>

#include <deque>
#include <functional>
#include <string>
#include <vector>

#include "dt/can/can_bus_core.hpp"
#include "dt/can/can_frame_tlm.hpp"

namespace dt::can {

class CanBus : public sc_core::sc_module {
 public:
  tlm_utils::multi_passthrough_target_socket<CanBus, 32, tlm::tlm_base_protocol_types, 0,
                                             sc_core::SC_ZERO_OR_MORE_BOUND> nodes;
  tlm_utils::multi_passthrough_initiator_socket<CanBus, 32, tlm::tlm_base_protocol_types, 0,
                                                sc_core::SC_ZERO_OR_MORE_BOUND> to_nodes;

  SC_HAS_PROCESS(CanBus);
  explicit CanBus(sc_core::sc_module_name name);

  // ---- Test-system hooks ------------------------------------------------------------
  struct TestNode { std::string name; bool ack = true; std::deque<CanFrame> queue; int id = -1;
                    uint64_t sent = 0; std::vector<CanFrame> received; };
  int add_test_node(const std::string& name, bool ack = true);
  void send(int test_node, const CanFrame& f);            // f.bit_time_s = sender's bit time
  void set_test_node_ack(int test_node, bool ack) { tests_.at(static_cast<size_t>(test_node)).ack = ack; }
  const TestNode& test_node(int i) const { return tests_.at(static_cast<size_t>(i)); }
  std::function<void(const CanFrame&, const FrameOutcome&)> on_frame;  // every frame
  BusCore& core() { return core_; }
  void kick() { kick_.notify(sc_core::SC_ZERO_TIME); }

 private:
  void b_transport(int id, tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  void before_end_of_elaboration() override;
  void run();
  void deliver(int socket, CanFrameExtension& ext);
  void offer_test(int i, Ps at);

  BusCore core_;
  std::vector<int> socket_to_core_;
  std::vector<TestNode> tests_;
  sc_core::sc_event kick_;
};

inline Ps sc_now_ps(const sc_core::sc_time& delay = sc_core::SC_ZERO_TIME) {
  return to_ps((sc_core::sc_time_stamp() + delay).to_seconds());
}

}  // namespace dt::can
