// SPDX-License-Identifier: Apache-2.0
// dt::common::Net - a resolved board wire for pins (signal convention S2).
//
// Each party that can drive the wire registers once and then sets its drive:
//   int id = net.register_driver("gpiof.pin1");
//   net.drive(id, dt::common::Drive::High);
// Resolution: strong drivers (Low/High) beat weak ones (PullDown/PullUp), weak
// beats HiZ. Low and High at the same time -> Conflict (level reads false and a
// "net_conflict" event is published). Pull-up and pull-down together -> Floating.
// Nothing driving -> Floating; level() then returns floating_level() (false by
// default). A pin reads with level(); value_changed_event() fires on any change
// of the resolved state ("net_change" event at Level::Debug).
//
// Example LaunchPad button SW1 on PF4: the button drives Low when pressed and
// HiZ when released; the GPIO model drives PullUp when GPIOPUR bit 4 is set.
#pragma once

#include <systemc>

#include <cstdint>
#include <string>
#include <vector>

#include "dt/obs/hub.hpp"

namespace dt::common {

enum class Drive : uint8_t { HiZ = 0, PullDown, PullUp, Low, High };
enum class NetState : uint8_t { Low = 0, High, Floating, Conflict };

inline const char* to_string(NetState s) {
  switch (s) { case NetState::Low: return "low"; case NetState::High: return "high";
               case NetState::Floating: return "floating"; case NetState::Conflict: return "conflict"; }
  return "?";
}

class net_if : public virtual sc_core::sc_interface {
 public:
  virtual int register_driver(const std::string& who) = 0;
  virtual void drive(int driver_id, Drive d) = 0;
  virtual NetState state() const = 0;
  virtual bool level() const = 0;          // resolved logic level
  virtual double voltage() const = 0;      // level * vdd (Floating -> floating level)
  virtual const sc_core::sc_event& value_changed_event() const = 0;
  const sc_core::sc_event& default_event() const override { return value_changed_event(); }
};

using NetPort = sc_core::sc_port<net_if, 1, sc_core::SC_ZERO_OR_MORE_BOUND>;

class Net : public sc_core::sc_prim_channel, public net_if {
 public:
  explicit Net(const char* name, double vdd = 3.3)
      : sc_core::sc_prim_channel(name), vdd_(vdd), pub_(name) {}

  int register_driver(const std::string& who) override {
    names_.push_back(who); cur_.push_back(Drive::HiZ); next_.push_back(Drive::HiZ);
    return static_cast<int>(cur_.size()) - 1;
  }
  void drive(int id, Drive d) override {
    if (id < 0 || id >= static_cast<int>(next_.size())) return;
    next_[id] = d;
    request_update();
  }
  NetState state() const override { return state_; }
  bool level() const override {
    return state_ == NetState::High || (state_ == NetState::Floating && floating_level_);
  }
  double voltage() const override { return level() ? vdd_ : 0.0; }
  const sc_core::sc_event& value_changed_event() const override { return changed_; }
  void set_floating_level(bool v) { floating_level_ = v; }
  bool floating_level() const { return floating_level_; }
  Drive driver_state(int id) const { return cur_.at(id); }
  const std::string& driver_name(int id) const { return names_.at(id); }

  static NetState resolve(const std::vector<Drive>& ds) {
    bool hi = false, lo = false, pu = false, pd = false;
    for (Drive d : ds) {
      hi |= d == Drive::High; lo |= d == Drive::Low; pu |= d == Drive::PullUp; pd |= d == Drive::PullDown;
    }
    if (hi && lo) return NetState::Conflict;
    if (hi) return NetState::High;
    if (lo) return NetState::Low;
    if (pu && !pd) return NetState::High;
    if (pd && !pu) return NetState::Low;
    return NetState::Floating;
  }

 protected:
  void update() override {
    cur_ = next_;
    const NetState s = resolve(cur_);
    if (s != state_) {
      state_ = s;
      changed_.notify(sc_core::SC_ZERO_TIME);
      const auto lvl = s == NetState::Conflict ? dt::obs::Level::Warn : dt::obs::Level::Debug;
      if (pub_.enabled(lvl))
        pub_.emit(sc_core::sc_time_stamp().to_seconds(), s == NetState::Conflict ? "net_conflict" : "net_change",
                  {{"state", to_string(s)}}, lvl);
    }
  }

 private:
  std::vector<std::string> names_;
  std::vector<Drive> cur_, next_;
  NetState state_ = NetState::Floating;
  bool floating_level_ = false;
  double vdd_;
  sc_core::sc_event changed_;
  dt::obs::Publisher pub_;
};

}  // namespace dt::common
