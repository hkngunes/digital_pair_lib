// SPDX-License-Identifier: Apache-2.0
// TLM transport for the frame-level CAN link (protocol "can_frame", rules K1..K6
// in can_frame.hpp, socket rules K7..K8 below). Proposed for library/common.
//
//  K7  A node has two sockets: can_tx (initiator, node -> bus: Offer / Withdraw)
//      and can_rx (target, bus -> node: Query, FrameStart, FrameEnd). Every
//      b_transport carries a CanFrameExtension (mandatory) and uses delay = 0;
//      an Offer's earliest start time is ext.at_ps (simulation time in ps).
//  K8  The bus (dt::can::CanBus) pairs sockets by binding order: the k-th
//      initiator bound to bus.nodes and the k-th target bound from bus.to_nodes
//      are the same node. A board file lists each node once; the loader binds both.
#pragma once

#include <tlm>

#include "dt/can/can_frame.hpp"

namespace dt::can {

struct CanFrameExtension : tlm::tlm_extension<CanFrameExtension> {
  enum class Op { Offer, Withdraw, Query, FrameStart, FrameEnd };
  Op op = Op::Offer;
  CanFrame frame;
  Ps at_ps = 0;               // Offer: earliest SOF
  bool error_passive = false; // Offer: transmitter state (error frame length)
  NodeReply reply;            // Query: filled by the node
  FrameOutcome outcome;       // FrameEnd
  bool own = false;           // FrameStart / FrameEnd: this node transmitted it
  bool lost = false;          // FrameStart: this node's offer lost arbitration

  tlm::tlm_extension_base* clone() const override { return new CanFrameExtension(*this); }
  void copy_from(const tlm::tlm_extension_base& e) override { *this = static_cast<const CanFrameExtension&>(e); }
};

}  // namespace dt::can
