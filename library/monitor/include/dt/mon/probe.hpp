// SPDX-License-Identifier: Apache-2.0
// Probes: how the monitor reads the values of one component, without touching the model.
//
// Every unit keeps its monitoring knowledge next to its manifest, in <unit>/monitor/:
//   monitor.yaml   the contract: values the unit exposes (name, type, group, fmt, unit, doc,
//                  count, enum, fields) and the actions it accepts (press, release ...)
//   probe.cpp      how to read them from the C++ model (registered with DT_MON_PROBE)
//   view.js        optional GUI plugin (e.g. the CPU monitor tool of a processor model)
// The monitor core checks that the probe implements exactly the values of monitor.yaml.
//
// Two generic probes need no per-unit code (src/generic_probes.cpp):
//   registers  every register of the manifest 'registers.list', read side-effect free through
//              the bus router's debug path at the window address of the board file
//   signals    every bound signal/irq/clock/reset/analog port of the manifest (sc_signal read)
//
// Example (library/board_parts/monitor/probe.cpp):
//   DT_MON_PROBE(push_button, [](dt::mon::ProbeContext& c) {
//     auto* b = c.model<dt::board_parts::PushButton>();
//     c.u("pressed", [b] { return b->pressed(); });
//     c.action("press", [b](const dt::mon::Args&) { b->press(); });
//   });
#pragma once

#include <systemc>

#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace dt::sim { class Board; struct Component; }

namespace dt::mon {

using Args = std::vector<std::string>;

enum class VType : uint8_t { U32, U64, F64 };

struct Field { std::string name; unsigned lsb = 0, width = 1; std::string doc; };

struct ValueMeta {
  std::string name, group, fmt, unit, doc;
  VType type = VType::U32;
  uint64_t addr = 0;            // bus address (registers), 0 = none
  std::vector<std::string> enums;
  std::vector<Field> fields;
};

struct Channel {
  std::string comp;
  ValueMeta meta;
  // exactly one is set; return false from 'ok' to mark the sample invalid
  std::function<uint64_t()> get_u;
  std::function<double()> get_f;
  std::function<bool(uint64_t&)> get_u_ok;
  uint32_t offset = 0;   // in the data area
  uint32_t index = 0;    // channel number (valid byte)
  // optional: called once at start of simulation; false drops the channel (unbound port)
  std::function<bool()> resolve;
};

class Monitor;

class ProbeContext {
 public:
  ProbeContext(Monitor& m, dt::sim::Board& b, dt::sim::Component& c, const YAML::Node& contract);

  dt::sim::Board& board() { return board_; }
  dt::sim::Component& component() { return comp_; }
  const std::string& id() const;
  template <typename M> M* model() { return static_cast<M*>(handle()); }
  void* handle() const;
  sc_core::sc_module* module() const;

  // Values (name must be in the unit's monitor.yaml; 'count: n' values are "name[i]").
  void u(const std::string& name, std::function<uint64_t()> f);
  void f(const std::string& name, std::function<double()> f);
  void u_n(const std::string& name, std::function<uint64_t(unsigned)> f);   // all name[i]
  void f_n(const std::string& name, std::function<double(unsigned)> f);
  void u_ok(const std::string& name, std::function<bool(uint64_t&)> f);
  // Actions the GUI can send ("<id> <action> args...").
  void action(const std::string& name, std::function<void(const Args&)> fn);
  // A byte ring (serial console ...) shown by the GUI; returns a writer.
  std::function<void(const char*, size_t)> ring(const std::string& name);
  // Debugger support for processor probes (README "Debug"): hold(cond) freezes the whole
  // simulation while cond() is true, still serving the GUI's commands and sampling. Call it
  // from the processor's thread when its core halts. start_halted(): dt_board_sim --debug-halt.
  std::function<void(std::function<bool()>)> holder();
  bool start_halted() const;

  // Values declared in monitor.yaml but not implemented -> error at start.
  std::vector<std::string> missing() const;

 private:
  const ValueMeta& meta_of(const std::string& name, unsigned* count) const;
  void add(const std::string& name, std::function<uint64_t()> fu, std::function<double()> ff,
           std::function<bool(uint64_t&)> fo);
  Monitor& mon_;
  dt::sim::Board& board_;
  dt::sim::Component& comp_;
  std::map<std::string, std::pair<ValueMeta, unsigned>> contract_;  // name -> meta, count
  std::map<std::string, bool> done_;
};

using ProbeFactory = std::function<void(ProbeContext&)>;
std::map<std::string, ProbeFactory>& probe_factories();   // component type -> probe

struct ProbeRegistrar {
  ProbeRegistrar(const char* type, ProbeFactory f) { probe_factories()[type] = std::move(f); }
};

ValueMeta parse_meta(const YAML::Node& v);

}  // namespace dt::mon

#define DT_MON_CAT2(a, b) a##b
#define DT_MON_CAT(a, b) DT_MON_CAT2(a, b)
#define DT_MON_PROBE(type, ...) \
  static ::dt::mon::ProbeRegistrar DT_MON_CAT(dt_mon_probe_, __LINE__)(#type, __VA_ARGS__)
