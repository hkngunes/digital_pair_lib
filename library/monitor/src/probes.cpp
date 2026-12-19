// SPDX-License-Identifier: Apache-2.0
// ProbeContext and the two generic probes (registers, signals).
#include <cstdlib>
#include <cstring>
#include <regex>
#include <stdexcept>

#include "dt/mon/monitor.hpp"
#include "dt/sim/board.hpp"

using namespace sc_core;

namespace dt::mon {

std::map<std::string, ProbeFactory>& probe_factories() {
  static std::map<std::string, ProbeFactory> m;
  return m;
}

ValueMeta parse_meta(const YAML::Node& v) {
  ValueMeta m;
  m.name = v["name"].as<std::string>();
  m.group = v["group"] ? v["group"].as<std::string>() : "values";
  m.fmt = v["fmt"] ? v["fmt"].as<std::string>() : "";
  m.unit = v["unit"] ? v["unit"].as<std::string>() : "";
  m.doc = v["doc"] ? v["doc"].as<std::string>() : "";
  const std::string t = v["type"] ? v["type"].as<std::string>() : "u32";
  if (t == "u32" || t == "bool") m.type = VType::U32;
  else if (t == "u64") m.type = VType::U64;
  else if (t == "f64") m.type = VType::F64;
  else throw std::runtime_error("monitor.yaml value '" + m.name + "': type must be u32|u64|f64|bool");
  if (t == "bool" && m.fmt.empty()) m.fmt = "bool";
  if (v["enum"]) for (auto e : v["enum"]) m.enums.push_back(e.as<std::string>());
  if (v["fields"])
    for (auto f : v["fields"]) {
      Field x;
      x.name = f["name"].as<std::string>();
      x.lsb = f["lsb"].as<unsigned>();
      x.width = f["width"] ? f["width"].as<unsigned>() : 1;
      if (f["doc"]) x.doc = f["doc"].as<std::string>();
      m.fields.push_back(x);
    }
  return m;
}

// ---------------------------------------------------------------------------------------------
ProbeContext::ProbeContext(Monitor& m, dt::sim::Board& b, dt::sim::Component& c, const YAML::Node& contract)
    : mon_(m), board_(b), comp_(c) {
  if (contract["values"])
    for (auto v : contract["values"]) {
      ValueMeta meta = parse_meta(v);
      const unsigned count = v["count"] ? v["count"].as<unsigned>() : 0;
      contract_[meta.name] = {meta, count};
    }
}

const std::string& ProbeContext::id() const { return comp_.id; }
void* ProbeContext::handle() const { return comp_.handle; }
sc_module* ProbeContext::module() const { return comp_.mod; }

const ValueMeta& ProbeContext::meta_of(const std::string& name, unsigned* count) const {
  auto it = contract_.find(name);
  if (it == contract_.end())
    throw std::runtime_error("monitor: probe '" + comp_.type + "' implements '" + name + "', which its monitor.yaml does not declare");
  if (count) *count = it->second.second;
  return it->second.first;
}

void ProbeContext::add(const std::string& name, std::function<uint64_t()> fu, std::function<double()> ff,
                       std::function<bool(uint64_t&)> fo) {
  Channel c;
  c.comp = comp_.id;
  const std::string base = name.substr(0, name.find('['));
  c.meta = meta_of(base, nullptr);
  c.meta.name = name;
  if (ff && c.meta.type != VType::F64) throw std::runtime_error("monitor: '" + name + "' is declared integer but probed as f64");
  if (!ff && c.meta.type == VType::F64) throw std::runtime_error("monitor: '" + name + "' is declared f64 but probed as integer");
  c.get_u = std::move(fu); c.get_f = std::move(ff); c.get_u_ok = std::move(fo);
  mon_.add_channel(std::move(c));
  done_[base] = true;
}

void ProbeContext::u(const std::string& n, std::function<uint64_t()> f) { add(n, std::move(f), nullptr, nullptr); }
void ProbeContext::f(const std::string& n, std::function<double()> f) { add(n, nullptr, std::move(f), nullptr); }
void ProbeContext::u_ok(const std::string& n, std::function<bool(uint64_t&)> f) { add(n, nullptr, nullptr, std::move(f)); }
void ProbeContext::u_n(const std::string& n, std::function<uint64_t(unsigned)> f) {
  unsigned count = 0;
  meta_of(n, &count);
  if (!count) throw std::runtime_error("monitor: '" + n + "' has no count in monitor.yaml");
  for (unsigned i = 0; i < count; ++i) add(n + "[" + std::to_string(i) + "]", [f, i] { return f(i); }, nullptr, nullptr);
}
void ProbeContext::f_n(const std::string& n, std::function<double(unsigned)> f) {
  unsigned count = 0;
  meta_of(n, &count);
  if (!count) throw std::runtime_error("monitor: '" + n + "' has no count in monitor.yaml");
  for (unsigned i = 0; i < count; ++i) add(n + "[" + std::to_string(i) + "]", nullptr, [f, i] { return f(i); }, nullptr);
}

void ProbeContext::action(const std::string& name, std::function<void(const Args&)> fn) {
  mon_.add_action(comp_.id, name, std::move(fn));
}

std::function<void(const char*, size_t)> ProbeContext::ring(const std::string& name) {
  const int r = mon_.add_ring(comp_.id, name);
  Monitor* m = &mon_;
  return [m, r](const char* p, size_t n) { m->ring_write(r, p, n); };
}

std::function<void(std::function<bool()>)> ProbeContext::holder() {
  Monitor* m = &mon_;
  return [m](std::function<bool()> cond) { m->hold(cond); };
}
bool ProbeContext::start_halted() const { return mon_.start_halted(); }

std::vector<std::string> ProbeContext::missing() const {
  std::vector<std::string> r;
  for (auto& [n, v] : contract_) if (!done_.count(n)) r.push_back(n);
  return r;
}

// ---------------------------------------------------------------------------------------------
namespace {

// "TXFE 7, RXFF 6, WLEN 6:5" -> fields (best effort: the manifests describe bits this way).
std::vector<Field> fields_from_doc(const std::string& doc) {
  std::vector<Field> r;
  static const std::regex re(R"(([A-Z][A-Z0-9_]*)\s+(\d+)(?::(\d+))?(?=\s*(,|\.|;|\)|$)))");
  for (auto it = std::sregex_iterator(doc.begin(), doc.end(), re); it != std::sregex_iterator(); ++it) {
    Field f;
    f.name = (*it)[1];
    unsigned hi = std::stoul((*it)[2]);
    unsigned lo = (*it)[3].matched ? std::stoul((*it)[3]) : hi;
    if (lo > hi) std::swap(lo, hi);
    if (hi > 31) continue;
    f.lsb = lo; f.width = hi - lo + 1;
    r.push_back(f);
  }
  return r;
}

template <typename T>
bool try_signal(Monitor& m, const std::string& comp, const std::string& name, sc_object* o, const std::string& unit,
                const std::string& doc) {
  auto* in = dynamic_cast<sc_port_b<sc_signal_in_if<T>>*>(o);
  auto* io = dynamic_cast<sc_port_b<sc_signal_inout_if<T>>*>(o);
  if (!in && !io) return false;
  Channel c;
  c.comp = comp;
  c.meta.name = name;
  c.meta.group = "signals";
  c.meta.unit = unit;
  c.meta.doc = doc;
  auto iface = std::make_shared<const sc_signal_in_if<T>*>(nullptr);
  c.resolve = [in, io, iface]() {
    if (in && in->size() > 0) *iface = in->get_interface(0) ? dynamic_cast<const sc_signal_in_if<T>*>(in->get_interface(0)) : nullptr;
    if (io && io->size() > 0) *iface = dynamic_cast<const sc_signal_in_if<T>*>(io->get_interface(0));
    return *iface != nullptr;
  };
  if constexpr (std::is_same_v<T, double>) {
    c.meta.type = VType::F64;
    c.get_f = [iface] { return (*iface)->read(); };
  } else {
    c.meta.type = std::is_same_v<T, uint64_t> ? VType::U64 : VType::U32;
    c.meta.fmt = std::is_same_v<T, bool> ? "bool" : "hex";
    c.get_u = [iface] { return static_cast<uint64_t>((*iface)->read()); };
  }
  m.add_channel(std::move(c));
  return true;
}

}  // namespace

void add_generic_probes(Monitor& m, dt::sim::Board& b, const std::vector<std::string>& ids,
                        const std::map<std::string, std::pair<std::string, uint64_t>>& windows) {
  for (const auto& id : ids) {
    dt::sim::Component* c = b.component(id);
    if (!c || !c->manifest || !c->mod) continue;

    // registers
    auto w = windows.find(id);
    if (w != windows.end()) {
      YAML::Node man = YAML::LoadFile(c->manifest->path);
      YAML::Node list = man["registers"] && man["registers"]["list"] ? man["registers"]["list"] : YAML::Node();
      if (list && list.IsSequence())
        for (auto r : list) {
          if (!r["name"] || !r["offset"] || !r["offset"].IsScalar()) continue;
          uint64_t off = 0;
          try { off = r["offset"].as<uint64_t>(); } catch (...) { continue; }
          Channel ch;
          ch.comp = id;
          ch.meta.name = "reg." + r["name"].as<std::string>();
          ch.meta.group = "registers";
          ch.meta.fmt = "hex";
          ch.meta.doc = r["doc"] ? r["doc"].as<std::string>() : "";
          if (r["access"]) ch.meta.unit = r["access"].as<std::string>();   // shown as access (rw/ro/wo)
          ch.meta.fields = fields_from_doc(ch.meta.doc);
          const std::string router = w->second.first;
          const uint64_t addr = w->second.second + off;
          ch.meta.addr = addr;
          Monitor* mp = &m;
          ch.get_u_ok = [mp, router, addr](uint64_t& v) {
            uint32_t x = 0;
            if (!mp->debug_read32(router, addr, x)) return false;
            v = x;
            return true;
          };
          m.add_channel(std::move(ch));
        }
    }

    // signals (every bound signal-like port of the manifest)
    for (const auto& [pname, pi] : c->manifest->ports) {
      if (pi.iface != "signal" && pi.iface != "irq" && pi.iface != "clock" && pi.iface != "reset" && pi.iface != "analog")
        continue;
      const unsigned n = pi.count ? pi.count : 1;
      for (unsigned i = 0; i < n; ++i) {
        const std::string ep = id + "." + pname + (pi.count ? "[" + std::to_string(i) + "]" : "");
        sc_object* o = nullptr;
        try { o = b.object(ep); } catch (...) { continue; }
        const std::string name = "sig." + pname + (pi.count ? "[" + std::to_string(i) + "]" : "");
        const std::string unit = pi.iface == "clock" ? "Hz" : "";
        const std::string doc = pi.iface + " " + pi.dir;
        try_signal<bool>(m, id, name, o, unit, doc) || try_signal<uint32_t>(m, id, name, o, unit, doc) ||
            try_signal<double>(m, id, name, o, unit, doc) || try_signal<uint64_t>(m, id, name, o, unit, doc);
      }
    }
  }
}

}  // namespace dt::mon
