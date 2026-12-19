// SPDX-License-Identifier: Apache-2.0
#include "dt/can/can_bus.hpp"

#include "dt/common/bus.hpp"

namespace dt::can {

using namespace sc_core;

CanBus::CanBus(sc_module_name name)
    : sc_module(name), nodes("nodes"), to_nodes("to_nodes"), core_(basename()) {
  nodes.register_b_transport(this, &CanBus::b_transport);
  core_.on_frame = [this](const CanFrame& f, const FrameOutcome& o) { if (on_frame) on_frame(f, o); };
  SC_THREAD(run);
}

void CanBus::before_end_of_elaboration() {
  // Attach SystemC nodes (K8 pairing) before any test node offers.
  const unsigned n = static_cast<unsigned>(nodes.size());
  if (n != to_nodes.size())
    SC_REPORT_ERROR(name(), "nodes and to_nodes must be bound the same number of times, in the same order (K8)");
  for (unsigned i = 0; i < n; ++i) {
    NodeHooks h;
    h.name = std::string(name()) + ".node" + std::to_string(i);
    h.query = [this, i](const CanFrame& f, Ps) {
      CanFrameExtension e; e.op = CanFrameExtension::Op::Query; e.frame = f;
      deliver(static_cast<int>(i), e);
      return e.reply;
    };
    h.frame_start = [this, i](const CanFrame& f, bool own, bool lost, Ps) {
      CanFrameExtension e; e.op = CanFrameExtension::Op::FrameStart; e.frame = f; e.own = own; e.lost = lost;
      deliver(static_cast<int>(i), e);
    };
    h.frame_end = [this, i](const CanFrame& f, const FrameOutcome& o, bool own) {
      CanFrameExtension e; e.op = CanFrameExtension::Op::FrameEnd; e.frame = f; e.outcome = o; e.own = own;
      deliver(static_cast<int>(i), e);
    };
    socket_to_core_.push_back(core_.attach(h));
  }
}

void CanBus::deliver(int socket, CanFrameExtension& ext) {
  tlm::tlm_generic_payload gp;
  uint8_t dummy[8] = {};
  dt::common::make_access(gp, tlm::TLM_WRITE_COMMAND, 0, dummy, 8);
  gp.set_extension(&ext);
  sc_time d = SC_ZERO_TIME;
  to_nodes[socket]->b_transport(gp, d);
  gp.clear_extension(&ext);
}

void CanBus::b_transport(int id, tlm::tlm_generic_payload& gp, sc_time& delay) {
  auto* ext = gp.get_extension<CanFrameExtension>();
  if (!ext || id < 0 || static_cast<size_t>(id) >= socket_to_core_.size()) {
    gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
    return;
  }
  const int node = socket_to_core_[static_cast<size_t>(id)];
  if (ext->op == CanFrameExtension::Op::Offer)
    core_.offer(node, ext->frame, std::max(ext->at_ps, sc_now_ps(delay)), ext->error_passive);
  else if (ext->op == CanFrameExtension::Op::Withdraw)
    core_.withdraw(node);
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  kick();
}

int CanBus::add_test_node(const std::string& name, bool ack) {
  const int i = static_cast<int>(tests_.size());
  tests_.push_back(TestNode{name, ack, {}, -1, 0, {}});
  NodeHooks h;
  h.name = name;
  h.query = [this, i](const CanFrame&, Ps) {
    NodeReply r; r.ack = tests_[static_cast<size_t>(i)].ack; return r;
  };
  h.frame_end = [this, i](const CanFrame& f, const FrameOutcome& o, bool own) {
    TestNode& t = tests_[static_cast<size_t>(i)];
    if (own) {
      if (o.ok) { ++t.sent; t.queue.pop_front(); }  // retried on error, like a real node
      if (!t.queue.empty()) offer_test(i, o.end);
    } else if (o.ok) {
      t.received.push_back(f);
    }
  };
  tests_.back().id = core_.attach(h);
  return i;
}

void CanBus::offer_test(int i, Ps at) {
  TestNode& t = tests_[static_cast<size_t>(i)];
  if (!t.queue.empty()) core_.offer(t.id, t.queue.front(), at);
}

void CanBus::send(int test_node, const CanFrame& f) {
  TestNode& t = tests_.at(static_cast<size_t>(test_node));
  t.queue.push_back(f);
  if (t.queue.size() == 1) offer_test(test_node, sc_now_ps());
  kick();
}

void CanBus::run() {
  while (true) {
    const Ps d = core_.next_deadline();
    const Ps now = sc_now_ps();
    if (d == kNever) wait(kick_);
    else if (d > now) wait(sc_time(static_cast<double>(d - now), SC_PS), kick_);
    core_.advance(sc_now_ps());
  }
}

}  // namespace dt::can
