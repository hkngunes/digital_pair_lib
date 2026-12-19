// SPDX-License-Identifier: Apache-2.0
// Frame-level CAN bus, plain C++ (no SystemC). See can_frame.hpp for rules K1..K6.
//
// Event driven like the peripheral cores: after any call the owner asks
// next_deadline() and calls advance(t) when the simulation reaches t.
//
//   dt::can::BusCore bus;
//   int a = bus.attach({"can0", query_fn, end_fn, start_fn});
//   bus.offer(a, frame, now, /*error_passive=*/false);   // node wants to send
//   ... advance(next_deadline()) ...
//
// Order at a frame (start time S, end time E):
//   S: arbitration among offers made at or before S; frame_start(f, own, lost)
//      to every node; query(f) to every node except the transmitter (ACK decision).
//   E: the winner's offer is removed, then frame_end(f, outcome, own) to every
//      node (nodes re-offer from inside frame_end if they still want the bus).
#pragma once

#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <string>
#include <vector>

#include "dt/can/can_frame.hpp"
#include "dt/obs/hub.hpp"

namespace dt::can {

constexpr Ps kNever = std::numeric_limits<Ps>::max();
inline Ps to_ps(double s) { return s <= 0 ? 0 : static_cast<Ps>(s * 1e12 + 0.5); }
inline double to_s(Ps p) { return static_cast<double>(p) * 1e-12; }

struct NodeHooks {
  std::string name;
  std::function<NodeReply(const CanFrame&, Ps start)> query;                       // receivers at SOF
  std::function<void(const CanFrame&, const FrameOutcome&, bool own)> frame_end;  // everybody at E
  std::function<void(const CanFrame&, bool own, bool lost_arbitration, Ps start)> frame_start;  // optional
};

class BusCore {
 public:
  explicit BusCore(std::string name = "can_bus") : pub_(std::move(name)) {}

  int attach(NodeHooks h);
  size_t node_count() const { return nodes_.size(); }
  const std::string& node_name(int n) const { return nodes_.at(static_cast<size_t>(n)).name; }

  // A node wants the bus from time `at` with this frame (replaces its previous offer).
  void offer(int node, const CanFrame& f, Ps at, bool error_passive = false);
  void withdraw(int node);
  bool has_offer(int node) const { return offers_.count(node) != 0; }

  // Test hook: the next `frames` frames are destroyed with this error (K4).
  void inject_error(FrameError e, unsigned frames = 1) { inject_ = e; inject_count_ = frames; }

  Ps next_deadline() const;
  void advance(Ps now);

  bool busy() const { return active_; }
  Ps idle_since() const { return idle_at_; }
  uint64_t frames_ok() const { return frames_ok_; }
  uint64_t frames_error() const { return frames_err_; }
  double busy_time_s() const { return to_s(busy_ps_); }

  // Bus monitor (test system, logger, SocketCAN bridge): every frame at its end.
  std::function<void(const CanFrame&, const FrameOutcome&)> on_frame;
  dt::obs::Publisher& publisher() { return pub_; }

 private:
  struct Offer { CanFrame f; Ps at; bool passive; };
  void start_frame(Ps start);
  void finish_frame();

  std::vector<NodeHooks> nodes_;
  std::map<int, Offer> offers_;
  bool active_ = false;
  CanFrame cur_;
  FrameOutcome out_;
  Ps idle_at_ = 0, busy_ps_ = 0;
  FrameError inject_ = FrameError::None;
  unsigned inject_count_ = 0;
  uint64_t frames_ok_ = 0, frames_err_ = 0;
  dt::obs::Publisher pub_;
};

}  // namespace dt::can
