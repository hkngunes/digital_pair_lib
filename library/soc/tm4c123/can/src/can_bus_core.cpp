// SPDX-License-Identifier: Apache-2.0
#include "dt/can/can_bus_core.hpp"

#include <algorithm>

namespace dt::can {

int BusCore::attach(NodeHooks h) {
  nodes_.push_back(std::move(h));
  return static_cast<int>(nodes_.size()) - 1;
}

void BusCore::offer(int node, const CanFrame& f, Ps at, bool error_passive) {
  offers_[node] = Offer{f, at, error_passive};
}

void BusCore::withdraw(int node) { offers_.erase(node); }

Ps BusCore::next_deadline() const {
  if (active_) return out_.end;
  if (offers_.empty()) return kNever;
  Ps first = kNever;
  for (auto& [n, o] : offers_) first = std::min(first, o.at);
  return std::max(first, idle_at_);
}

void BusCore::advance(Ps now) {
  for (int guard = 0; guard < 1000; ++guard) {
    if (active_) {
      if (now < out_.end) return;
      finish_frame();
      continue;
    }
    const Ps start = next_deadline();
    if (start == kNever || start > now) return;
    start_frame(start);
  }
}

void BusCore::start_frame(Ps start) {
  // K3: lowest arbitration key among the offers present at SOF; ties -> lowest node.
  int win = -1;
  uint32_t best = 0;
  for (auto& [n, o] : offers_) {
    if (o.at > start) continue;
    const uint32_t k = o.f.arbitration_key();
    if (win < 0 || k < best) { win = n; best = k; }
  }
  if (win < 0) return;
  const Offer& w = offers_.at(win);
  cur_ = w.f;
  FrameOutcome o;
  o.tx_node = win;
  o.start = start;

  // K4: ACK slot. Receivers decide at SOF in this model (see header).
  bool any_ack = false, active_flag = false;
  for (size_t i = 0; i < nodes_.size(); ++i) {
    if (static_cast<int>(i) == win || !nodes_[i].query) continue;
    const NodeReply r = nodes_[i].query(cur_, start);
    any_ack |= r.ack;
    active_flag |= r.error && r.error_active;
  }
  o.acked = any_ack;
  const unsigned until_crc = cur_.fdf ? 0u : cur_.stuffed_bits_until_crc();
  if (inject_count_ > 0 && inject_ != FrameError::None) {
    --inject_count_;
    o.ok = false;
    switch (inject_) {
      case FrameError::Crc:  // receivers do not ACK and flag after the ACK delimiter
        o.acked = false; o.tx_error = FrameError::Ack; o.rx_error = FrameError::Crc; break;
      case FrameError::Ack:
        o.acked = false; o.tx_error = FrameError::Ack; o.rx_error = FrameError::Form; break;
      case FrameError::Bit0: case FrameError::Bit1:
        o.tx_error = inject_; o.rx_error = FrameError::Stuff; break;
      default:
        o.tx_error = FrameError::Bit1; o.rx_error = inject_; break;
    }
  } else if (active_flag) {
    o.ok = false; o.tx_error = FrameError::Bit1; o.rx_error = FrameError::Stuff;
  } else if (!any_ack) {
    o.ok = false; o.tx_error = FrameError::Ack; o.rx_error = FrameError::Form;
  } else {
    o.ok = true;
  }
  unsigned tail = 0;  // nominal-rate bits after the CRC sequence
  if (o.ok) {
    tail = 13;
  } else if (o.tx_error == FrameError::Ack) {
    // CRC delim + ACK slot, error flag 6, delimiter 8, intermission 3 (+8 suspend if passive).
    tail = 2 + 6 + 8 + 3 + (w.passive ? 8 : 0);
  } else {
    // Other errors: detected at the CRC delimiter (simplification, K6).
    tail = 1 + 6 + 8 + 3 + (w.passive ? 8 : 0);
  }
  if (!cur_.fdf) {
    o.bits = until_crc + tail;
    o.end = start + to_ps(o.bits * cur_.bit_time_s);
  } else {  // K9: two bit rates
    o.bits = cur_.bits_until_crc_any() + tail;
    o.end = start + to_ps(cur_.time_until_crc_s() + tail * cur_.bit_time_s);
  }
  out_ = o;
  active_ = true;

  for (size_t i = 0; i < nodes_.size(); ++i) {
    if (!nodes_[i].frame_start) continue;
    const int n = static_cast<int>(i);
    const bool lost = n != win && offers_.count(n) && offers_.at(n).at <= start;
    nodes_[i].frame_start(cur_, n == win, lost, start);
  }
  if (pub_.enabled(dt::obs::Level::Debug))
    pub_.emit(to_s(start), "frame_start",
              {{"frame", cur_.to_string()}, {"node", nodes_[static_cast<size_t>(win)].name}},
              dt::obs::Level::Debug);
}

void BusCore::finish_frame() {
  active_ = false;
  idle_at_ = out_.end;
  busy_ps_ += out_.end - out_.start;
  offers_.erase(out_.tx_node);
  if (out_.ok) ++frames_ok_; else ++frames_err_;
  const CanFrame f = cur_;
  const FrameOutcome o = out_;
  if (pub_.enabled(dt::obs::Level::Info))
    pub_.emit(to_s(o.end), o.ok ? "frame" : "frame_error",
              {{"frame", f.to_string()},
               {"node", nodes_[static_cast<size_t>(o.tx_node)].name},
               {"tx_error", error_name(o.tx_error)},
               {"rx_error", error_name(o.rx_error)},
               {"bits", std::to_string(o.bits)}},
              o.ok ? dt::obs::Level::Info : dt::obs::Level::Warn);
  const size_t n = nodes_.size();
  for (size_t i = 0; i < n; ++i)
    if (nodes_[i].frame_end) nodes_[i].frame_end(f, o, static_cast<int>(i) == o.tx_node);
  if (on_frame) on_frame(f, o);
}

}  // namespace dt::can
