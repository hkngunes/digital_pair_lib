// SPDX-License-Identifier: Apache-2.0
#include "dt/sim/board.hpp"

#include <filesystem>
#include <iostream>
#include <set>
#include <sstream>

#include "dt/common/bus_router.hpp"
#include "dt/common/irq_merge.hpp"
#include "dt/common/net.hpp"
#include "dt/common/signal.hpp"
#include "dt/fpga/bridges/emif16/emif16_bridge_sc.hpp"

namespace fs = std::filesystem;
using namespace sc_core;

namespace dt::sim {

using FW = tlm::tlm_fw_transport_if<>;
using BW = tlm::tlm_bw_transport_if<>;
using InitB = tlm::tlm_base_initiator_socket_b<32, FW, BW>;
using TgtB = tlm::tlm_base_target_socket_b<32, FW, BW>;
template <typename T> using OutP = sc_port_b<sc_signal_inout_if<T>>;
template <typename T> using InP = sc_port_b<sc_signal_in_if<T>>;
using NetP = sc_port_b<dt::common::net_if>;

std::map<std::string, Factory>& factories() {
  static std::map<std::string, Factory> f;
  return f;
}

Endpoint parse_endpoint(const std::string& s) {
  Endpoint e;
  e.text = s;
  const auto dot = s.find('.');
  e.comp = s.substr(0, dot);
  if (dot == std::string::npos) return e;
  std::string p = s.substr(dot + 1);
  const auto br = p.find('[');
  if (br != std::string::npos) {
    const auto cl = p.find(']', br);
    if (cl == std::string::npos || cl != p.size() - 1) throw SimError("bad endpoint '" + s + "'");
    e.index = std::stoi(p.substr(br + 1, cl - br - 1), nullptr, 0);
    p = p.substr(0, br);
  }
  e.port = p;
  return e;
}

// ---------------------------------------------------------------------------------------------
// Port kinds
enum class Kind { None, OutB, InB, OutU, InU, OutD, InD, Net, Init, Tgt, Module };

static Kind kind_of(sc_object* o) {
  if (!o) return Kind::None;
  if (dynamic_cast<OutP<bool>*>(o)) return Kind::OutB;
  if (dynamic_cast<InP<bool>*>(o)) return Kind::InB;
  if (dynamic_cast<OutP<uint32_t>*>(o)) return Kind::OutU;
  if (dynamic_cast<InP<uint32_t>*>(o)) return Kind::InU;
  if (dynamic_cast<OutP<double>*>(o)) return Kind::OutD;
  if (dynamic_cast<InP<double>*>(o)) return Kind::InD;
  if (dynamic_cast<NetP*>(o)) return Kind::Net;
  if (dynamic_cast<InitB*>(o)) return Kind::Init;
  if (dynamic_cast<TgtB*>(o)) return Kind::Tgt;
  if (dynamic_cast<sc_module*>(o)) return Kind::Module;
  return Kind::None;
}
static const char* kind_name(Kind k) {
  switch (k) {
    case Kind::OutB: return "signal<bool> out"; case Kind::InB: return "signal<bool> in";
    case Kind::OutU: return "signal<uint32> out"; case Kind::InU: return "signal<uint32> in";
    case Kind::OutD: return "signal<double> out"; case Kind::InD: return "signal<double> in";
    case Kind::Net: return "net"; case Kind::Init: return "bus initiator"; case Kind::Tgt: return "bus target";
    case Kind::Module: return "component"; default: return "?";
  }
}

static bool is_out(Kind k) { return k == Kind::OutB || k == Kind::OutU || k == Kind::OutD; }
static bool same_type(Kind o, Kind i) {
  return (o == Kind::OutB && i == Kind::InB) || (o == Kind::OutU && i == Kind::InU) ||
         (o == Kind::OutD && i == Kind::InD);
}

template <int N, sc_port_policy P>
static bool try_bind_init(sc_object* i, TgtB& t) {
  if (auto* s = dynamic_cast<tlm::tlm_base_initiator_socket<32, FW, BW, N, P>*>(i)) { s->bind(t); return true; }
  return false;
}
static void bind_init(sc_object* i, TgtB& t, const std::string& what) {
  if (try_bind_init<1, SC_ONE_OR_MORE_BOUND>(i, t) || try_bind_init<1, SC_ZERO_OR_MORE_BOUND>(i, t) ||
      try_bind_init<0, SC_ONE_OR_MORE_BOUND>(i, t) || try_bind_init<0, SC_ZERO_OR_MORE_BOUND>(i, t))
    return;
  throw SimError(what + ": initiator socket of an unsupported kind (bus width must be 32)");
}

// Adapters between a bool signal and a pin net (S2).
class SignalToNet : public sc_module {
 public:
  dt::common::SignalInPort in;
  dt::common::NetPort out;
  SC_HAS_PROCESS(SignalToNet);
  explicit SignalToNet(sc_module_name n) : sc_module(n), in("in"), out("out") {
    SC_METHOD(drive);
    sensitive << in;
  }
 private:
  int id_ = -1;
  void start_of_simulation() override { id_ = out->register_driver(name()); }
  void drive() { out->drive(id_, in->read() ? dt::common::Drive::High : dt::common::Drive::Low); }
};
class NetToSignal : public sc_module {
 public:
  dt::common::NetPort in;
  dt::common::SignalOutPort out;
  SC_HAS_PROCESS(NetToSignal);
  explicit NetToSignal(sc_module_name n) : sc_module(n), in("in"), out("out") {
    SC_METHOD(follow);
    sensitive << in;
  }
 private:
  void follow() { out->write(in->level()); }
};

// ---------------------------------------------------------------------------------------------
Board::Board(const Options& o) : opt_(o) {
  if (opt_.library_dir.empty()) throw SimError("library directory not set");
  lib_.scan(opt_.library_dir);
}

std::string Board::resolve_path(const std::string& p) const {
  if (p.empty() || fs::path(p).is_absolute()) return p;
  return (fs::path(opt_.base_dir.empty() ? "." : opt_.base_dir) / p).lexically_normal().string();
}

Component* Board::component(const std::string& id) {
  auto it = by_id_.find(id);
  return it == by_id_.end() ? nullptr : it->second;
}

void Board::load(const std::string& path) {
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const std::exception& e) {
    throw SimError(path + ": " + e.what());
  }
  if (opt_.base_dir.empty()) opt_.base_dir = fs::path(path).parent_path().string();
  load_node(root);
}

void Board::load_node(const YAML::Node& root) {
  static const std::set<std::string> top = {"board", "components", "connections", "flash"};
  for (auto kv : root)
    if (!top.count(kv.first.as<std::string>()))
      throw SimError("unknown top-level key '" + kv.first.as<std::string>() + "' (board, components, connections, flash)");
  if (!root["board"] || !root["board"]["name"]) throw SimError("board.name missing");
  name_ = root["board"]["name"].as<std::string>();
  if (root["flash"]) flash_ = root["flash"];
  if (flash_ && flash_["dir"]) flash_dir_ = resolve_path(flash_["dir"].as<std::string>());
  if (!opt_.flash_dir.empty()) flash_dir_ = opt_.flash_dir;
  if (!root["components"] || !root["components"].IsSequence()) throw SimError("components: list missing");
  for (auto c : root["components"]) make_component(c);
  if (root["connections"]) {
    if (!root["connections"].IsSequence()) throw SimError("connections: must be a list");
    size_t i = 0;
    for (auto c : root["connections"]) connect(c, i++);
  }
  finish_nets();
}

void Board::make_component(const YAML::Node& c) {
  if (!c["id"] || !c["type"]) throw SimError("component without id or type");
  // blocks, pins, images, plls: the design of an FPGA, written beside params (the same keys inside
  // params mean the same); only for a type whose manifest has them.
  static const std::set<std::string> keys = {"id", "type", "params"}, design = {"blocks", "pins", "images", "plls"};
  const std::string id = c["id"].as<std::string>(), type = c["type"].as<std::string>();
  for (auto kv : c)
    if (!keys.count(kv.first.as<std::string>()) && !design.count(kv.first.as<std::string>()))
      throw SimError("components." + id + ": unknown key '" + kv.first.as<std::string>() + "'");
  if (by_id_.count(id)) throw SimError("components: duplicate id '" + id + "'");
  const Manifest* m = lib_.find(type);
  if (!m) throw SimError("components." + id + ": no manifest for type '" + type + "' in " + opt_.library_dir);
  auto fit = factories().find(type);
  if (fit == factories().end())
    throw SimError("components." + id + ": type '" + type + "' has a manifest but no simulator factory yet");
  auto comp = std::make_unique<Component>();
  comp->id = id;
  comp->type = type;
  comp->manifest = m;
  YAML::Node given = c["params"] ? YAML::Clone(c["params"]) : YAML::Node(YAML::NodeType::Map);
  for (const std::string& k : design) {
    if (!c[k]) continue;
    if (!m->params.count(k)) throw SimError("components." + id + ": type '" + type + "' has no '" + k + "'");
    if (given[k]) throw SimError("components." + id + ": '" + k + "' is given twice (beside params and inside it)");
    given[k] = YAML::Clone(c[k]);
  }
  for (auto& [k, v] : opt_.overrides)
    if (k.rfind(id + ".", 0) == 0) given[k.substr(id.size() + 1)] = YAML::Load(v);
  Params p("components." + id, m, given);
  fit->second(*this, *comp, p);
  if (!comp->mod) throw SimError("components." + id + ": factory made no module");
  by_id_[id] = comp.get();
  comps_.push_back(std::move(comp));
}

sc_object* Board::find(const Endpoint& e) const {
  auto it = by_id_.find(e.comp);
  if (it == by_id_.end()) throw SimError("'" + e.text + "': no component '" + e.comp + "'");
  Component* c = it->second;
  if (e.port.empty()) return c->mod;
  if (c->manifest && !c->manifest->ports.count(e.port))
    throw SimError("'" + e.text + "': type '" + c->type + "' has no port '" + e.port + "' in its manifest");
  if (c->manifest) {
    const PortInfo& pi = c->manifest->ports.at(e.port);
    if (pi.count && e.index < 0) throw SimError("'" + e.text + "': port array, give an index [0.." + std::to_string(pi.count - 1) + "]");
    if (pi.count && e.index >= static_cast<int>(pi.count))
      throw SimError("'" + e.text + "': index out of range (count " + std::to_string(pi.count) + ")");
    if (!pi.count && e.index >= 0) throw SimError("'" + e.text + "': port is not an array");
  }
  for (sc_object* ch : c->mod->get_child_objects()) {
    if (std::string(ch->basename()) != e.port) continue;
    if (e.index < 0) return ch;
    if (auto* v = dynamic_cast<sc_vector_base*>(ch)) {
      const auto& el = v->get_elements();
      if (e.index < static_cast<int>(el.size())) return el[e.index];
    }
  }
  if (e.index >= 0) {
    const std::string n = e.port + "_" + std::to_string(e.index);
    for (sc_object* ch : c->mod->get_child_objects())
      if (n == ch->basename()) return ch;
  }
  throw SimError("'" + e.text + "': port is in the manifest but the C++ model has no object named '" + e.port +
                 "' (use --list-ports)");
}

sc_object* Board::net_root(sc_object* o) {
  if (!net_parent_.count(o)) net_parent_[o] = o;
  while (net_parent_[o] != o) o = net_parent_[o] = net_parent_[net_parent_[o]];
  return o;
}
void Board::net_union(sc_object* a, sc_object* b) {
  a = net_root(a);
  b = net_root(b);
  if (a != b) net_parent_[b] = a;
}

static std::string sanitize(const std::string& s) {
  std::string r;
  for (char ch : s) r += (std::isalnum(static_cast<unsigned char>(ch)) ? ch : '_');
  return r;
}

void Board::connect(const YAML::Node& c, size_t idx) {
  static const std::set<std::string> keys = {"from", "to", "at", "size", "pmc", "via", "params", "name"};
  for (auto kv : c)
    if (!keys.count(kv.first.as<std::string>()))
      throw SimError(where(idx) + ": unknown key '" + kv.first.as<std::string>() + "'");
  if (!c["from"] || !c["to"]) throw SimError(where(idx) + ": needs from and to");
  auto list = [&](const YAML::Node& n) {
    std::vector<Endpoint> v;
    if (n.IsSequence()) for (auto x : n) v.push_back(parse_endpoint(x.as<std::string>()));
    else v.push_back(parse_endpoint(n.as<std::string>()));
    return v;
  };
  std::vector<Endpoint> from = list(c["from"]), to = list(c["to"]);
  const std::string w = where(idx) + " (" + from[0].text + " -> " + to[0].text + ")";
  try {
    // ---- bus window: { from: <bus_router>, to: x.socket, at: base, size: n }
    if (c["at"]) {
      if (from.size() != 1 || to.size() != 1) throw SimError("at: needs one from and one to");
      Component* rc = component(from[0].comp);
      if (!rc || rc->type != "bus_router" || !from[0].port.empty())
        throw SimError("at: 'from' must be a bus_router component id");
      sc_object* t = find(to[0]);
      auto* tg = dynamic_cast<TgtB*>(t);
      if (!tg) throw SimError(to[0].text + " is a " + kind_name(kind_of(t)) + ", not a bus target");
      uint64_t size = 0;
      if (c["size"]) size = c["size"].as<uint64_t>();
      else {
        const Component* tc = by_id_.at(to[0].comp);
        if (tc->manifest && tc->manifest->ports.count(to[0].port))
          size = tc->manifest->ports.at(to[0].port).window_size;
        if (!size && tc->manifest) size = tc->manifest->window_size;
      }
      if (!size) throw SimError("size: not given and the manifest has no window_size for " + to[0].text);
      static_cast<dt::common::BusRouter*>(rc->handle)
          ->map(c["at"].as<uint64_t>(), size, *tg, to[0].text);
      std::ostringstream os;
      os << std::hex << "map 0x" << c["at"].as<uint64_t>() << " +0x" << size << " -> " << to[0].text;
      report_.push_back(os.str());
      return;
    }
    if (c["params"] && (!c["via"] || c["via"].as<std::string>() != "emif_bridge"))
      throw SimError("params: only with via: emif_bridge");
    // ---- EMIF chip select -> FPGA: { from: mcu.emif1, to: fpga.bridge, via: emif_bridge,
    //      params: { base: 0x100000 } } (params of the emif_bridge manifest)
    if (c["via"] && c["via"].as<std::string>() == "emif_bridge") {
      if (from.size() != 1 || to.size() != 1) throw SimError("via emif_bridge: one 'from' and one 'to'");
      connect_emif(c, from[0], to[0], w);
      return;
    }
    // ---- OR gate: { from: [a, b, ...], to: x, via: irq_or }
    if (c["via"]) {
      const std::string via = c["via"].as<std::string>();
      if (via != "irq_or" && via != "IrqOr2") throw SimError("via: unknown '" + via + "' (known: irq_or, emif_bridge)");
      if (to.size() != 1) throw SimError("via irq_or: one 'to'");
      auto* g = own_module(new dt::common::IrqMerge(sc_gen_unique_name(("or_" + sanitize(to[0].text)).c_str()),
                                                    static_cast<unsigned>(from.size())));
      for (size_t i = 0; i < from.size(); ++i) {
        sc_object* o = find(from[i]);
        if (kind_of(o) != Kind::OutB) throw SimError(from[i].text + " is not a bool output");
        auto* sig = make<sc_signal<bool>>(sc_gen_unique_name(("s_" + sanitize(from[i].text)).c_str()));
        if (driver_signal_.count(o)) throw SimError(from[i].text + " already drives another connection; irq_or input must be exclusive");
        dynamic_cast<OutP<bool>*>(o)->bind(*sig);
        driver_signal_[o] = sig;
        g->in[i].bind(*sig);
      }
      sc_object* t = find(to[0]);
      if (kind_of(t) != Kind::InB) throw SimError(to[0].text + " is not a bool input");
      if (bound_in_.count(t)) throw SimError(to[0].text + " already driven by " + bound_in_[t]);
      auto* out = make<sc_signal<bool>>(sc_gen_unique_name(("s_or_" + sanitize(to[0].text)).c_str()));
      g->out.bind(*out);
      dynamic_cast<InP<bool>*>(t)->bind(*out);
      bound_in_[t] = "irq_or";
      report_.push_back("irq_or -> " + to[0].text);
      return;
    }
    if (from.size() != 1) {
      // several 'from' only makes sense for nets
      for (auto& f : from)
        if (kind_of(find(f)) != Kind::Net) throw SimError("several 'from' endpoints need via: irq_or (or must all be nets)");
    }
    sc_object* fo = find(from[0]);
    const Kind fk = kind_of(fo);
    // ---- bus initiator
    if (fk == Kind::Init) {
      for (auto& t : to) {
        Component* tc = component(t.comp);
        if (tc && tc->type == "bus_router" && t.port.empty()) {
          auto* r = static_cast<dt::common::BusRouter*>(tc->handle);
          if (emif_router_.count(fo))
            throw SimError(from[0].text + " already goes through an emif_bridge; write its bus_router connection first");
          emif_router_[fo] = r;
          bind_init(fo, r->target, w);
          report_.push_back(from[0].text + " -> bus_router " + t.comp);
          continue;
        }
        sc_object* to_o = find(t);
        auto* tg = dynamic_cast<TgtB*>(to_o);
        if (!tg) throw SimError(t.text + " is a " + kind_name(kind_of(to_o)) + ", expected a bus target or a bus_router");
        bind_init(fo, *tg, w);
        report_.push_back(from[0].text + " -> " + t.text);
      }
      return;
    }
    if (fk == Kind::Tgt) throw SimError(from[0].text + " is a bus target: write the initiator as 'from'");
    // ---- nets (and bool <-> net adapters)
    bool any_net = fk == Kind::Net;
    for (auto& t : to) any_net |= kind_of(find(t)) == Kind::Net;
    for (size_t i = 1; i < from.size(); ++i) any_net = true;
    if (any_net) {
      std::vector<sc_object*> nets;
      std::vector<std::pair<sc_object*, Endpoint>> outs, ins;
      for (auto& e : from) {
        sc_object* o = find(e);
        Kind k = kind_of(o);
        if (k == Kind::Net) nets.push_back(o);
        else if (k == Kind::OutB) outs.push_back({o, e});
        else throw SimError(e.text + " (" + kind_name(k) + ") cannot drive a net");
      }
      for (auto& e : to) {
        sc_object* o = find(e);
        Kind k = kind_of(o);
        if (k == Kind::Net) nets.push_back(o);
        else if (k == Kind::InB) ins.push_back({o, e});
        else throw SimError(e.text + " (" + kind_name(k) + ") cannot read a net");
      }
      if (nets.empty()) throw SimError("internal: no net");
      for (auto* n : nets) { net_union(nets[0], n); }
      for (auto& [o, e] : outs) {
        auto* a = own_module(new SignalToNet(sc_gen_unique_name(("drv_" + sanitize(e.text)).c_str())));
        sc_signal<bool>* sig;
        if (driver_signal_.count(o)) sig = static_cast<sc_signal<bool>*>(driver_signal_[o]);
        else {
          sig = make<sc_signal<bool>>(sc_gen_unique_name(("s_" + sanitize(e.text)).c_str()));
          dynamic_cast<OutP<bool>*>(o)->bind(*sig);
          driver_signal_[o] = sig;
        }
        a->in.bind(*sig);
        net_union(nets[0], &a->out);
      }
      for (auto& [o, e] : ins) {
        if (bound_in_.count(o)) throw SimError(e.text + " already driven by " + bound_in_[o]);
        auto* a = own_module(new NetToSignal(sc_gen_unique_name(("rd_" + sanitize(e.text)).c_str())));
        auto* sig = make<sc_signal<bool>>(sc_gen_unique_name(("s_" + sanitize(e.text)).c_str()));
        a->out.bind(*sig);
        dynamic_cast<InP<bool>*>(o)->bind(*sig);
        bound_in_[o] = "net";
        net_union(nets[0], &a->in);
      }
      for (auto& e : from) net_name_[net_root(nets[0])] = net_name_.count(net_root(nets[0])) ? net_name_[net_root(nets[0])] : e.text;
      report_.push_back("net " + from[0].text + " ~ " + to[0].text + (to.size() > 1 ? " ..." : ""));
      return;
    }
    // ---- plain signals
    if (!is_out(fk)) throw SimError(from[0].text + " is a " + kind_name(fk) + "; 'from' must be an output");
    sc_object*& sig = driver_signal_[fo];
    if (!sig) {
      const std::string sn = sc_gen_unique_name(("s_" + sanitize(from[0].text)).c_str());
      if (fk == Kind::OutB) { auto* s = make<sc_signal<bool>>(sn.c_str()); dynamic_cast<OutP<bool>*>(fo)->bind(*s); sig = s; }
      if (fk == Kind::OutU) { auto* s = make<sc_signal<uint32_t>>(sn.c_str()); dynamic_cast<OutP<uint32_t>*>(fo)->bind(*s); sig = s; }
      if (fk == Kind::OutD) { auto* s = make<sc_signal<double>>(sn.c_str()); dynamic_cast<OutP<double>*>(fo)->bind(*s); sig = s; }
    }
    for (auto& t : to) {
      Component* tc = component(t.comp);
      sc_object* to_o = find(t);
      const Kind tk = kind_of(to_o);
      if (c["pmc"]) {
        if (fk != Kind::OutB || !tc || !tc->bind_special)
          throw SimError("pmc: only for a bool output to a GPIO alt[] input");
        if (bound_in_.count(to_o) && bound_in_[to_o] != "alt")
          throw SimError(t.text + " already driven by " + bound_in_[to_o]);
        if (!tc->bind_special(t, *static_cast<sc_signal<bool>*>(sig), c))
          throw SimError(t.text + ": special bind refused");
        bound_in_[to_o] = "alt";
        report_.push_back(from[0].text + " -> " + t.text + " pmc " + c["pmc"].as<std::string>());
        continue;
      }
      if (!same_type(fk, tk))
        throw SimError(from[0].text + " (" + kind_name(fk) + ") cannot drive " + t.text + " (" + kind_name(tk) + ")");
      if (bound_in_.count(to_o)) throw SimError(t.text + " already driven by " + bound_in_[to_o]);
      if (tk == Kind::InB) dynamic_cast<InP<bool>*>(to_o)->bind(*static_cast<sc_signal<bool>*>(sig));
      if (tk == Kind::InU) dynamic_cast<InP<uint32_t>*>(to_o)->bind(*static_cast<sc_signal<uint32_t>*>(sig));
      if (tk == Kind::InD) dynamic_cast<InP<double>*>(to_o)->bind(*static_cast<sc_signal<double>*>(sig));
      bound_in_[to_o] = from[0].text;
      report_.push_back(from[0].text + " -> " + t.text);
    }
  } catch (const SimError& e) {
    throw SimError(w + ": " + e.what());
  }
}

// One Emif16Bridge per connection (one chip select each). The initiator sees them through a bus
// router at the chip selects' own addresses: several bridges can hang on one EMIF, and a
// bus_router the board file already put on it is used as it is.
void Board::connect_emif(const YAML::Node& c, const Endpoint& from, const Endpoint& to, const std::string& what) {
  sc_object* fo = find(from);
  if (kind_of(fo) != Kind::Init) throw SimError(from.text + " is a " + kind_name(kind_of(fo)) + ", expected a bus initiator (an EMIF)");
  sc_object* t = find(to);
  auto* tg = dynamic_cast<TgtB*>(t);
  if (!tg) throw SimError(to.text + " is a " + kind_name(kind_of(t)) + ", not a bus target");
  const Manifest* m = lib_.find("emif_bridge");
  if (!m) throw SimError("no manifest for type 'emif_bridge' in " + opt_.library_dir);
  const YAML::Node given = c["params"] ? c["params"] : YAML::Node(YAML::NodeType::Map);
  Params check(what + ".params", m, given);          // names (ranges: config_from_params)
  std::map<std::string, std::string> p;
  for (auto kv : given) p[kv.first.as<std::string>()] = kv.second.as<std::string>();
  namespace e16 = dt::fpga::emif16;
  double hz = 100e6;
  e16::Config cfg;
  try {
    cfg = e16::config_from_params(p, &hz);
  } catch (const std::invalid_argument& e) {
    throw SimError(e.what());
  }
  const std::string n = sanitize(from.text) + "_cs" + std::to_string(cfg.cs);
  auto* br = own_module(new e16::Emif16Bridge(sc_gen_unique_name(n.c_str()), cfg, hz));
  auto*& r = emif_router_[fo];
  if (!r) {
    r = own_module(new dt::common::BusRouter(sc_gen_unique_name((sanitize(from.text) + "_bus").c_str())));
    bind_init(fo, r->target, what);
  }
  try {
    r->map(br->cpu_window_base(), br->cpu_window_size(), br->cpu, to.text);
  } catch (const std::runtime_error& e) {            // e.g. two bridges on one chip select
    throw SimError(e.what());
  }
  bind_init(&br->fpga, *tg, what);
  std::ostringstream os;
  os << from.text << " CS" << cfg.cs << " (0x" << std::hex << br->cpu_window_base() << " +0x" << br->cpu_window_size()
     << ") -> emif_bridge -> " << to.text;
  report_.push_back(os.str());
}

void Board::finish_nets() {
  std::map<sc_object*, std::vector<sc_object*>> groups;
  for (auto& kv : net_parent_) groups[net_root(kv.first)].push_back(kv.first);
  for (auto& [root, members] : groups) {
    const std::string nm = net_name_.count(root) ? net_name_[root] : std::string(root->name());
    auto* n = make<dt::common::Net>(sc_gen_unique_name(("net_" + sanitize(nm)).c_str()));
    for (auto* o : members) dynamic_cast<NetP*>(o)->bind(*n);
  }
}

void Board::dump_ports(std::ostream& os) const {
  for (auto& c : comps_) {
    os << c->id << " (" << c->type << ")\n";
    for (sc_object* ch : c->mod->get_child_objects()) {
      Kind k = kind_of(ch);
      if (auto* v = dynamic_cast<sc_vector_base*>(ch)) {
        const auto& el = v->get_elements();
        os << "  " << ch->basename() << "[" << el.size() << "]  "
           << (el.empty() ? "?" : kind_name(kind_of(el[0]))) << "\n";
        continue;
      }
      if (k == Kind::None || k == Kind::Module) continue;
      os << "  " << ch->basename() << "  " << kind_name(k) << "\n";
    }
  }
}

}  // namespace dt::sim
