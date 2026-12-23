// SPDX-License-Identifier: Apache-2.0
// Board file (boards/<name>.yaml) -> running SystemC netlist.
//
// Board file sections: board, components, connections, flash (see library/sim/README.md and
// library/common/board.schema.json). Ports are found by name in the SystemC object tree of each
// component (manifest port name == SystemC basename, port arrays = sc_vector elements), and bound
// by their C++ type:
//   sc_port<sc_signal_inout_if<T>>  -> driver of a signal (T = bool, uint32_t, double)
//   sc_port<sc_signal_in_if<T>>     -> reader of that signal
//   NetPort (dt::common::net_if)    -> all ports of one connected group share one dt::common::Net
//   TLM initiator / target sockets  -> bound directly, through a bus_router (at:/size:), or from an
//                                      EMIF to an FPGA through a bridge (via: emif_bridge, params:)
#pragma once

#include <systemc>
#include <tlm>

#include <yaml-cpp/yaml.h>

#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "dt/sim/manifest.hpp"

namespace dt::common { class BusRouter; }

namespace dt::sim {

struct Endpoint {
  std::string comp, port;  // port empty: the component itself (bus_router)
  int index = -1;          // name[i]
  std::string text;
};
Endpoint parse_endpoint(const std::string& s);

class Board;

struct Component {
  std::string id, type;
  const Manifest* manifest = nullptr;
  sc_core::sc_module* mod = nullptr;
  // Optional: bind a bool signal to a port that needs more than a plain bind (GPIO alt + pmc).
  std::function<bool(const Endpoint& to, sc_core::sc_signal_in_if<bool>& sig, const YAML::Node& conn)> bind_special;
  // Optional: called by the runner (buttons, serial endpoint ...).
  void* handle = nullptr;
};

using Factory = std::function<void(Board&, Component&, const Params&)>;
std::map<std::string, Factory>& factories();  // type -> factory

class Board {
 public:
  struct Options {
    std::string library_dir;   // library root (manifests)
    std::string flash_dir;     // overrides flash.dir from the board file ("" = keep)
    std::string base_dir;      // relative paths in the board file are relative to this
    bool verbose = false;
    // Parameter overrides "id.param" -> YAML scalar text (dt_board_sim --set id.param=value).
    std::map<std::string, std::string> overrides;
  };

  explicit Board(const Options& o);
  void load(const std::string& board_yaml);   // parse + instantiate + connect (elaboration)
  void load_node(const YAML::Node& root);

  const std::string& name() const { return name_; }
  Component* component(const std::string& id);
  const std::vector<std::unique_ptr<Component>>& components() const { return comps_; }
  std::string resolve_path(const std::string& p) const;   // relative to base_dir
  const Options& options() const { return opt_; }
  const YAML::Node& flash_node() const { return flash_; }
  const std::string& flash_dir() const { return flash_dir_; }
  void dump_ports(std::ostream& os) const;                // every bindable object per component
  std::vector<std::string> connection_report() const { return report_; }
  // The SystemC object of an endpoint text ("gpiof.pad[1]", "uart0.irq"). Throws SimError.
  // Added 2026-12-19 for library/monitor (generic signal probe).
  sc_core::sc_object* object(const std::string& endpoint) const { return find(parse_endpoint(endpoint)); }

  // Ownership of helper objects created while binding (signals, nets, adapters).
  template <typename T, typename... A>
  T* make(A&&... a) {
    auto p = std::make_shared<T>(std::forward<A>(a)...);
    owned_.push_back(p);
    return p.get();
  }
  template <typename M>
  M* own_module(M* m) { owned_.push_back(std::shared_ptr<M>(m)); return m; }

 private:
  void make_component(const YAML::Node& c);
  void connect(const YAML::Node& c, size_t idx);
  void connect_emif(const YAML::Node& c, const Endpoint& from, const Endpoint& to, const std::string& what);
  void finish_nets();
  sc_core::sc_object* find(const Endpoint& e) const;
  std::string where(size_t idx) const { return "connections[" + std::to_string(idx) + "]"; }

  Options opt_;
  ManifestLibrary lib_;
  std::string name_, flash_dir_;
  YAML::Node flash_;
  std::vector<std::unique_ptr<Component>> comps_;
  std::map<std::string, Component*> by_id_;
  std::vector<std::shared_ptr<void>> owned_;
  std::map<sc_core::sc_object*, sc_core::sc_object*> driver_signal_;  // out port -> signal
  std::map<sc_core::sc_object*, std::string> bound_in_;               // in port -> who drives it
  // Net groups: union-find over NetPort objects
  std::map<sc_core::sc_object*, sc_core::sc_object*> net_parent_;
  std::map<sc_core::sc_object*, std::string> net_name_;
  sc_core::sc_object* net_root(sc_core::sc_object* o);
  void net_union(sc_core::sc_object* a, sc_core::sc_object* b);
  std::map<sc_core::sc_object*, dt::common::BusRouter*> emif_router_;   // initiator -> router its bridges are mapped on
  std::vector<std::string> report_;
};

}  // namespace dt::sim
