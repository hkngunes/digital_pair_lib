// SPDX-License-Identifier: Apache-2.0
// Event hub and per-component log levels (architecture doc section 8).
//
// Usage in a component:
//   dt::obs::Publisher pub_{"uart0"};              // instance id
//   if (pub_.enabled(dt::obs::Level::Info)) pub_.emit(t_s, "tx_byte", {{"value","0x41"}});
// The board/test system attaches sinks once:
//   dt::obs::Hub::instance().add_sink([](const dt::obs::Event& e){ ... });
//   dt::obs::Hub::instance().set_level("uart0", dt::obs::Level::Debug);
// Components may additionally keep their own set_event_sink(EventSink) hook;
// Publisher forwards to both the local sink (if set) and the hub.
#pragma once

#include <map>
#include <string>
#include <utility>
#include <vector>

#include "dt/obs/event.hpp"

namespace dt::obs {

enum class Level : int { Off = 0, Error = 1, Warn = 2, Info = 3, Debug = 4, Trace = 5 };

inline const char* level_name(Level l) {
  switch (l) {
    case Level::Off: return "off";
    case Level::Error: return "error";
    case Level::Warn: return "warn";
    case Level::Info: return "info";
    case Level::Debug: return "debug";
    case Level::Trace: return "trace";
  }
  return "?";
}

class Hub {
 public:
  static Hub& instance() { static Hub h; return h; }
  void add_sink(EventSink s) { sinks_.push_back(std::move(s)); }
  void clear_sinks() { sinks_.clear(); }
  void set_default_level(Level l) { default_level_ = l; ++gen_; }
  void set_level(const std::string& source, Level l) { levels_[source] = l; ++gen_; }
  // Changes whenever a level changes; Publisher caches its level against it (2026-12-19: with
  // per-component levels set, the map lookup in every enabled() call cost ~15 % of a run).
  uint64_t generation() const { return gen_; }
  Level level(const std::string& source) const {
    auto it = levels_.find(source);
    return it == levels_.end() ? default_level_ : it->second;
  }
  bool has_sinks() const { return !sinks_.empty(); }
  void publish(const Event& e) const { for (auto& s : sinks_) s(e); }

 private:
  std::vector<EventSink> sinks_;
  std::map<std::string, Level> levels_;
  Level default_level_ = Level::Info;
  uint64_t gen_ = 1;
};

// Each event carries its level in data["level"] (added by Publisher).
class Publisher {
 public:
  explicit Publisher(std::string source = {}) : source_(std::move(source)) {}
  void set_source(std::string s) { source_ = std::move(s); gen_ = 0; }
  const std::string& source() const { return source_; }
  void set_local_sink(EventSink s) { local_ = std::move(s); }
  bool enabled(Level l) const {
    if (l == Level::Off) return false;
    const Hub& h = Hub::instance();
    if (!local_ && !h.has_sinks()) return false;
    if (gen_ != h.generation()) { level_ = h.level(source_); gen_ = h.generation(); }
    return static_cast<int>(l) <= static_cast<int>(level_);
  }
  void emit(double time_s, const std::string& type, std::map<std::string, std::string> data = {},
            Level l = Level::Info) const {
    if (!enabled(l)) return;
    Event e{time_s, source_, type, std::move(data)};
    e.data["level"] = level_name(l);
    if (local_) local_(e);
    Hub::instance().publish(e);
  }

 private:
  std::string source_;
  EventSink local_;
  mutable Level level_ = Level::Off;   // cached Hub::level(source_)
  mutable uint64_t gen_ = 0;           // Hub generation of level_
};

}  // namespace dt::obs
