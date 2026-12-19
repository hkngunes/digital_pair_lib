// SPDX-License-Identifier: Apache-2.0
#include "dt/mon/monitor.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>
#include <thread>

#include "dt/obs/hub.hpp"
#include "dt/sim/board.hpp"

#ifdef _WIN32
#include <process.h>
#define DT_GETPID _getpid
#else
#include <unistd.h>
#define DT_GETPID getpid
#endif

using namespace sc_core;

namespace dt::mon {

void add_generic_probes(Monitor& m, dt::sim::Board& b, const std::vector<std::string>& ids,
                        const std::map<std::string, std::pair<std::string, uint64_t>>& windows);

namespace {

constexpr uint32_t kCmdSlots = 64, kCmdSlotSize = 256, kRingSize = 64 * 1024;

std::string dirname(const std::string& p) {
  auto s = p.find_last_of("/\\");
  return s == std::string::npos ? "." : p.substr(0, s);
}
bool file_exists(const std::string& p) { std::ifstream f(p); return f.good(); }
std::string join(const std::string& dir, const std::string& rel) {
  if (rel.empty() || rel[0] == '/' || (rel.size() > 1 && rel[1] == ':')) return rel;
  return dir + "/" + rel;
}

std::string jesc(const std::string& s) {
  std::string r = "\"";
  for (unsigned char c : s) {
    if (c == '"' || c == '\\') { r += '\\'; r += static_cast<char>(c); }
    else if (c == '\n') r += "\\n";
    else if (c < 0x20) { char b[8]; std::snprintf(b, sizeof b, "\\u%04x", c); r += b; }
    else r += static_cast<char>(c);
  }
  return r + "\"";
}

bool looks_number(const std::string& s) {
  if (s.empty()) return false;
  char* end = nullptr;
  if (s.size() > 2 && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) { std::strtoull(s.c_str(), &end, 16); return *end == 0; }
  std::strtod(s.c_str(), &end);
  return *end == 0 && s != "." && s != "-";
}

void to_json(const YAML::Node& n, std::ostream& os) {
  switch (n.Type()) {
    case YAML::NodeType::Map: {
      os << "{"; bool first = true;
      for (auto it : n) { if (!first) os << ","; first = false; os << jesc(it.first.Scalar()) << ":"; to_json(it.second, os); }
      os << "}"; break;
    }
    case YAML::NodeType::Sequence: {
      os << "["; bool first = true;
      for (auto e : n) { if (!first) os << ","; first = false; to_json(e, os); }
      os << "]"; break;
    }
    case YAML::NodeType::Scalar: {
      const std::string& s = n.Scalar();
      if (n.Tag() == "!") { os << jesc(s); break; }   // quoted in the YAML: keep as text
      if (s == "true" || s == "false") os << s;
      else if (s == "null" || s == "~") os << "null";
      else if (looks_number(s)) {
        if (s.size() > 2 && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) os << std::strtoull(s.c_str(), nullptr, 16);
        else os << s;
      } else os << jesc(s);
      break;
    }
    default: os << "null";
  }
}

const char* vtname(VType t) { return t == VType::U32 ? "u32" : t == VType::U64 ? "u64" : "f64"; }

}  // namespace

// ---------------------------------------------------------------------------------------------
Monitor::Monitor(sc_module_name n, dt::sim::Board& b, const Options& o) : sc_module(n), board_(b), opt_(o) {
  SC_THREAD(run);
  board_doc_ = YAML::LoadFile(opt_.board_yaml);
  // Bus windows from the board file: component -> (router id, base address of its first window).
  if (board_doc_["connections"])
    for (auto c : board_doc_["connections"]) {
      if (!c["at"] || !c["from"] || !c["to"] || !c["from"].IsScalar() || !c["to"].IsScalar()) continue;
      const std::string from = c["from"].as<std::string>(), to = c["to"].as<std::string>();
      dt::sim::Component* r = board_.component(from);
      if (!r || r->type != "bus_router") continue;
      const std::string comp = to.substr(0, to.find('.'));
      if (!windows_.count(comp)) windows_[comp] = {from, c["at"].as<uint64_t>()};
    }
  // Debug sockets (created here: SystemC wants ports inside the module constructor), one per
  // router used, bound to the router's target side.
  for (auto& [comp, w] : windows_) {
    if (dbg_.count(w.first)) continue;
    dt::sim::Component* r = board_.component(w.first);
    sc_object* tgt = nullptr;
    for (sc_object* ch : r->mod->get_child_objects()) if (std::string(ch->basename()) == "target") tgt = ch;
    auto* ts = dynamic_cast<tlm::tlm_base_target_socket_b<32, tlm::tlm_fw_transport_if<>, tlm::tlm_bw_transport_if<>>*>(tgt);
    if (!ts) continue;
    auto s = std::make_unique<tlm_utils::simple_initiator_socket<Monitor>>(("dbg_" + w.first).c_str());
    s->bind(*ts);
    dbg_[w.first] = std::move(s);
  }
}

Monitor::~Monitor() = default;

void Monitor::load_contract(const std::string& type, const std::string& unit_dir, YAML::Node& out, std::string& plugin) {
  const std::string p = unit_dir + "/monitor/monitor.yaml";
  if (!file_exists(p)) return;
  YAML::Node doc = YAML::LoadFile(p);
  if (doc["type"] && doc["type"].as<std::string>() != type)
    throw std::runtime_error(p + ": type '" + doc["type"].as<std::string>() + "' but the manifest says '" + type + "'");
  out = doc;
  if (doc["plugin"]) plugin = unit_dir + "/monitor/" + doc["plugin"].as<std::string>();
}

void Monitor::setup() {
  if (!opt_.monitor_yaml.empty()) cfg_ = YAML::LoadFile(opt_.monitor_yaml);
  YAML::Node m = cfg_["monitor"];
  sample_hz_ = opt_.sample_hz >= 0 ? opt_.sample_hz : (m && m["sample_hz"] ? m["sample_hz"].as<double>() : 30.0);
  speed_ = opt_.speed >= 0 ? opt_.speed : (m && m["speed"] ? m["speed"].as<double>() : 1.0);
  tick_s_ = (m && m["tick_ms"] ? m["tick_ms"].as<double>() : 1.0) * 1e-3;
  paused_ = opt_.start_paused;
  if (sample_hz_ <= 0) sample_hz_ = 30;

  // Event levels for the event ring (on top of what dt_board_sim set).
  if (m && m["levels"])
    for (auto it : m["levels"]) {
      const std::string l = it.second.as<std::string>();
      using L = dt::obs::Level;
      L lv = l == "off" ? L::Off : l == "error" ? L::Error : l == "warn" ? L::Warn : l == "info" ? L::Info
           : l == "debug" ? L::Debug : L::Trace;
      dt::obs::Hub::instance().set_level(it.first.as<std::string>(), lv);
    }

  // Which components are sampled.
  std::set<std::string> include, exclude;
  if (cfg_["sample"]) {
    if (cfg_["sample"]["only"]) for (auto e : cfg_["sample"]["only"]) include.insert(e.as<std::string>());
    if (cfg_["sample"]["exclude"]) for (auto e : cfg_["sample"]["exclude"]) exclude.insert(e.as<std::string>());
  }

  auto& windows = windows_;
  std::vector<std::string> ids;
  for (auto& c : board_.components()) {
    if (!include.empty() && !include.count(c->id)) continue;
    if (exclude.count(c->id)) continue;
    CompInfo ci;
    ci.id = c->id; ci.type = c->type;
    if (c->manifest) ci.unit_dir = dirname(c->manifest->path);
    if (windows.count(c->id)) { ci.router = windows[c->id].first; ci.base = windows[c->id].second; }
    if (!ci.unit_dir.empty()) load_contract(c->type, ci.unit_dir, ci.contract, ci.plugin);
    comps_.push_back(ci);
    ids.push_back(c->id);
  }

  // Unit probes (contract + probe code), then the generic ones.
  for (auto& ci : comps_) {
    auto f = probe_factories().find(ci.type);
    if (f == probe_factories().end()) {
      if (ci.contract.IsMap()) std::cerr << "[monitor] " << ci.type << ": monitor.yaml present but no probe compiled in\n";
      continue;
    }
    if (!ci.contract.IsMap()) throw std::runtime_error("monitor: probe for '" + ci.type + "' but no " + ci.unit_dir + "/monitor/monitor.yaml");
    ProbeContext ctx(*this, board_, *board_.component(ci.id), ci.contract);
    f->second(ctx);
    auto miss = ctx.missing();
    if (!miss.empty()) {
      std::string s;
      for (auto& x : miss) s += " " + x;
      throw std::runtime_error("monitor: probe '" + ci.type + "' does not implement:" + s);
    }
  }
  add_generic_probes(*this, board_, ids, windows);

  // Event lines (everything the hub publishes at the configured levels).
  const int ev = add_ring("", "events");
  dt::obs::Hub::instance().add_sink([this, ev](const dt::obs::Event& e) {
    if (!ready_) return;
    std::ostringstream os;
    char t[32]; std::snprintf(t, sizeof t, "%.6f", e.time_s);
    os << t << " " << e.source << " " << e.type;
    for (auto& [k, v] : e.data) if (k != "level") os << " " << k << "=" << v;
    os << "\n";
    const std::string s = os.str();
    ring_write(ev, s.data(), s.size());
  });
}

void Monitor::add_channel(Channel c) { ch_.push_back(std::move(c)); }

void Monitor::add_action(const std::string& comp, const std::string& name, std::function<void(const Args&)> fn) {
  actions_[comp][name] = std::move(fn);
}

int Monitor::add_ring(const std::string& comp, const std::string& name) {
  rings_.push_back({comp, name, 0, {}});
  return static_cast<int>(rings_.size()) - 1;
}

void Monitor::ring_write(int ring, const char* p, size_t n) {
  if (!ready_ || ring < 0) return;
  Header& h = shm_.hdr();
  uint8_t* r = shm_.base() + h.ring_off + static_cast<size_t>(ring) * (8 + kRingSize);
  auto* wpos = reinterpret_cast<uint64_t*>(r);
  uint64_t w = *wpos;
  for (size_t i = 0; i < n; ++i) r[8 + (w + i) % kRingSize] = static_cast<uint8_t>(p[i]);
  store_release(wpos, w + n);
}

bool Monitor::debug_read32(const std::string& router, uint64_t addr, uint32_t& v) {
  auto it = dbg_.find(router);
  if (it == dbg_.end()) return false;
  tlm::tlm_generic_payload gp;
  unsigned char buf[4] = {0, 0, 0, 0};
  gp.set_command(tlm::TLM_READ_COMMAND);
  gp.set_address(addr);
  gp.set_data_ptr(buf);
  gp.set_data_length(4);
  gp.set_streaming_width(4);
  gp.set_byte_enable_ptr(nullptr);
  gp.set_response_status(tlm::TLM_INCOMPLETE_RESPONSE);
  const unsigned n = (*it->second)->transport_dbg(gp);
  if (n != 4 || gp.get_response_status() != tlm::TLM_OK_RESPONSE) return false;
  v = static_cast<uint32_t>(buf[0]) | (static_cast<uint32_t>(buf[1]) << 8) | (static_cast<uint32_t>(buf[2]) << 16) |
      (static_cast<uint32_t>(buf[3]) << 24);
  return true;
}

// ---------------------------------------------------------------------------------------------
void Monitor::start_of_simulation() {
  // Resolve channels (unbound ports drop out), give them offsets.
  std::vector<Channel> kept;
  for (auto& c : ch_) if (!c.resolve || c.resolve()) kept.push_back(std::move(c));
  ch_ = std::move(kept);
  uint32_t off = 0;
  for (size_t i = 0; i < ch_.size(); ++i) {
    const unsigned sz = ch_[i].meta.type == VType::U32 ? 4 : 8;
    off = (off + sz - 1) / sz * sz;
    ch_[i].offset = off;
    ch_[i].index = static_cast<uint32_t>(i);
    off += sz;
  }
  data_len_ = (off + 7) / 8 * 8;

  const std::string layout = layout_json();
  auto up = [](size_t x) { return static_cast<uint32_t>((x + 4095) / 4096 * 4096); };
  const uint32_t layout_off = kHeaderSize;
  const uint32_t data_off = layout_off + up(layout.size() + 1);
  const uint32_t valid_off = data_off + up(data_len_ ? data_len_ : 8);
  const uint32_t cmd_off = valid_off + up(ch_.size() + 1);
  const uint32_t ring_off = cmd_off + up(kCmdSlots * kCmdSlotSize);
  const uint32_t total = ring_off + static_cast<uint32_t>(rings_.size()) * (8 + kRingSize);

  std::string name = opt_.shm_name;
  if (name.empty() && cfg_["monitor"] && cfg_["monitor"]["shm"]) name = cfg_["monitor"]["shm"].as<std::string>();
  if (name.empty()) name = "dt_monitor_" + board_.name() + ".shm";
  shm_.create(name, total);
  std::memcpy(shm_.base() + layout_off, layout.data(), layout.size());
  Header& h = shm_.hdr();
  h.version = kVersion; h.header_size = kHeaderSize; h.total_size = total;
  h.layout_off = layout_off; h.layout_len = static_cast<uint32_t>(layout.size());
  h.data_off = data_off; h.data_len = data_len_; h.valid_off = valid_off;
  h.cmd_off = cmd_off; h.cmd_slots = kCmdSlots; h.cmd_slot_size = kCmdSlotSize;
  h.ring_off = ring_off; h.ring_count = static_cast<uint32_t>(rings_.size()); h.ring_size = kRingSize;
  h.sim_pid = static_cast<uint32_t>(DT_GETPID());
  h.speed = speed_;
  h.status = kRunning | (paused_ ? static_cast<uint32_t>(kPaused) : 0u);
  store_release(&h.magic, kMagic);   // last: the reader waits for the magic
  ready_ = true;
  for (size_t i = 0; i < rings_.size(); ++i)
    if (!rings_[i].pending.empty()) ring_write(static_cast<int>(i), rings_[i].pending.data(), rings_[i].pending.size());
  std::cerr << "[monitor] " << ch_.size() << " values, " << rings_.size() << " text rings, shared memory "
            << shm_.path() << " (" << total / 1024 << " KB)\n";
}

std::string Monitor::layout_json() {
  std::ostringstream os;
  os << "{\"version\":" << kVersion << ",\"board\":" << jesc(board_.name())
     << ",\"board_file\":" << jesc(opt_.board_yaml) << ",\"monitor_file\":" << jesc(opt_.monitor_yaml)
     << ",\"library_dir\":" << jesc(opt_.library_dir) << ",\"flash_dir\":" << jesc(board_.flash_dir())
     << ",\"sample_hz\":" << sample_hz_ << ",\"tick_s\":" << tick_s_;
  os << ",\"components\":[";
  for (size_t i = 0; i < comps_.size(); ++i) {
    auto& c = comps_[i];
    if (i) os << ",";
    os << "{\"id\":" << jesc(c.id) << ",\"type\":" << jesc(c.type) << ",\"unit_dir\":" << jesc(c.unit_dir)
       << ",\"plugin\":" << jesc(c.plugin) << ",\"base\":" << c.base;
    dt::sim::Component* bc = board_.component(c.id);
    if (bc && bc->manifest) os << ",\"manifest\":" << jesc(bc->manifest->path) << ",\"kind\":" << jesc(bc->manifest->kind);
    if (c.contract.IsMap() && c.contract["tool"]) os << ",\"tool\":" << jesc(c.contract["tool"].as<std::string>());
    os << ",\"actions\":[";
    bool first = true;
    for (auto& [n, f] : actions_[c.id]) { if (!first) os << ","; first = false; os << jesc(n); }
    os << "]}";
  }
  os << "],\"channels\":[";
  for (size_t i = 0; i < ch_.size(); ++i) {
    auto& c = ch_[i];
    if (i) os << ",\n";
    os << "{\"c\":" << jesc(c.comp) << ",\"n\":" << jesc(c.meta.name) << ",\"g\":" << jesc(c.meta.group)
       << ",\"t\":\"" << vtname(c.meta.type) << "\",\"o\":" << c.offset;
    if (!c.meta.fmt.empty()) os << ",\"f\":" << jesc(c.meta.fmt);
    if (!c.meta.unit.empty()) os << ",\"u\":" << jesc(c.meta.unit);
    if (!c.meta.doc.empty()) os << ",\"d\":" << jesc(c.meta.doc);
    if (c.meta.addr) os << ",\"a\":" << c.meta.addr;
    if (!c.meta.enums.empty()) {
      os << ",\"e\":[";
      for (size_t k = 0; k < c.meta.enums.size(); ++k) os << (k ? "," : "") << jesc(c.meta.enums[k]);
      os << "]";
    }
    if (!c.meta.fields.empty()) {
      os << ",\"fl\":[";
      for (size_t k = 0; k < c.meta.fields.size(); ++k) {
        auto& f = c.meta.fields[k];
        os << (k ? "," : "") << "{\"n\":" << jesc(f.name) << ",\"l\":" << f.lsb << ",\"w\":" << f.width;
        if (!f.doc.empty()) os << ",\"d\":" << jesc(f.doc);
        os << "}";
      }
      os << "]";
    }
    os << "}";
  }
  os << "],\"rings\":[";
  for (size_t i = 0; i < rings_.size(); ++i)
    os << (i ? "," : "") << "{\"c\":" << jesc(rings_[i].comp) << ",\"n\":" << jesc(rings_[i].name) << "}";
  os << "],\"connections\":";
  if (board_doc_["connections"]) to_json(board_doc_["connections"], os); else os << "[]";
  os << ",\"view\":";
  if (cfg_) to_json(cfg_, os); else os << "{}";
  // Package (pin) description referenced by cpu_view.package.
  os << ",\"package\":";
  if (cfg_["cpu_view"] && cfg_["cpu_view"]["package"]) {
    const std::string p = join(opt_.library_dir, cfg_["cpu_view"]["package"].as<std::string>());
    to_json(YAML::LoadFile(p), os);
  } else os << "null";
  os << ",\"contracts\":{";
  bool first = true;
  std::set<std::string> done;
  for (auto& c : comps_) {
    if (!c.contract.IsMap() || done.count(c.type)) continue;
    done.insert(c.type);
    if (!first) os << ",";
    first = false;
    os << jesc(c.type) << ":";
    to_json(c.contract, os);
  }
  os << "}}";
  return os.str();
}

// ---------------------------------------------------------------------------------------------
void Monitor::run() {
  wall0_ = clock::now();
  last_sample_ = rate_wall_ = pace_wall0_ = wall0_;
  pace_sim0_ = rate_sim_ = 0;
  sample();
  for (;;) {
    // Adaptive tick: about one check per wall-clock millisecond. When the simulation runs faster
    // than real time (sleeping firmware, speed 0) the tick grows, so it costs nothing extra.
    double tick = tick_s_;
    if (rt_factor_ > 1.0) tick = std::min(0.05, tick_s_ * rt_factor_);
    wait(sc_time(tick, SC_SEC));
    commands();
    while (paused_) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      commands();
      if (clock::now() - last_sample_ >= std::chrono::duration<double>(1.0 / sample_hz_)) sample();
      if (!paused_) { pace_wall0_ = clock::now(); pace_sim0_ = sc_time_stamp().to_seconds(); }
    }
    if (clock::now() - last_sample_ >= std::chrono::duration<double>(1.0 / sample_hz_)) sample();
    if (speed_ > 0) pace();
  }
}

void Monitor::pace() {
  const double sim = sc_time_stamp().to_seconds();
  const double target = (sim - pace_sim0_) / speed_;
  const double wall = std::chrono::duration<double>(clock::now() - pace_wall0_).count();
  if (wall < target - 0.002) {
    std::this_thread::sleep_for(std::chrono::duration<double>(target - wall));
  } else if (wall > target + 0.25) {   // far behind (slower than real time): do not try to catch up
    pace_wall0_ = clock::now();
    pace_sim0_ = sim;
  }
}

void Monitor::sample() {
  if (!ready_) return;
  const auto t0 = clock::now();
  Header& h = shm_.hdr();
  uint8_t* data = shm_.base() + h.data_off;
  uint8_t* valid = shm_.base() + h.valid_off;
  const uint32_t seq = h.seq;
  store_release(&h.seq, seq + 1);
  std::atomic_thread_fence(std::memory_order_release);
  for (auto& c : ch_) {
    bool ok = true;
    if (c.meta.type == VType::F64) {
      double v = c.get_f();
      std::memcpy(data + c.offset, &v, 8);
    } else {
      uint64_t v = 0;
      if (c.get_u_ok) ok = c.get_u_ok(v); else v = c.get_u();
      if (c.meta.type == VType::U32) { uint32_t w = static_cast<uint32_t>(v); std::memcpy(data + c.offset, &w, 4); }
      else std::memcpy(data + c.offset, &v, 8);
    }
    valid[c.index] = ok ? 1 : 0;
  }
  const double sim = sc_time_stamp().to_seconds();
  const double wall = std::chrono::duration<double>(t0 - wall0_).count();
  const double dw = std::chrono::duration<double>(t0 - rate_wall_).count();
  if (dw >= 0.5) { rt_factor_ = (sim - rate_sim_) / dw; rate_wall_ = t0; rate_sim_ = sim; }
  h.sim_time_s = sim;
  h.wall_time_s = wall;
  h.rt_factor = rt_factor_;
  h.speed = speed_;
  h.sample_count = ++samples_;
  h.status = kRunning | (paused_ ? static_cast<uint32_t>(kPaused) : 0u) | (halted_ ? static_cast<uint32_t>(kHalted) : 0u);
  const auto t1 = clock::now();
  sample_ns_ += static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count());
  h.monitor_ns = sample_ns_;
  std::atomic_thread_fence(std::memory_order_release);
  store_release(&h.seq, seq + 2);
  last_sample_ = t1;
}

void Monitor::commands() {
  if (!ready_) return;
  Header& h = shm_.hdr();
  const uint32_t head = load_acquire(&h.cmd_head);
  while (h.cmd_tail != head) {
    const char* slot = reinterpret_cast<const char*>(shm_.base() + h.cmd_off + (h.cmd_tail % h.cmd_slots) * h.cmd_slot_size);
    std::string line(slot, strnlen(slot, h.cmd_slot_size));
    store_release(&h.cmd_tail, h.cmd_tail + 1);
    try { exec(line); } catch (const std::exception& e) { std::cerr << "[monitor] command '" << line << "': " << e.what() << "\n"; }
  }
}

void Monitor::exec(const std::string& line) {
  std::istringstream is(line);
  std::string who, what;
  is >> who >> what;
  Args args;
  for (std::string a; is >> a;) args.push_back(a);
  if (who == "sim") {
    if (what == "pause") paused_ = true;
    else if (what == "resume") paused_ = false;
    else if (what == "speed" && !args.empty()) {
      speed_ = std::stod(args[0]);
      pace_wall0_ = clock::now(); pace_sim0_ = sc_time_stamp().to_seconds();
    } else if (what == "stop") { paused_ = false; stopping_ = true; sc_stop(); }
    else throw std::runtime_error("unknown sim command");
    sample();
    return;
  }
  auto c = actions_.find(who);
  if (c == actions_.end()) throw std::runtime_error("no component '" + who + "' with actions");
  auto a = c->second.find(what);
  if (a == c->second.end()) throw std::runtime_error("'" + who + "' has no action '" + what + "'");
  std::cerr << "[monitor] " << sc_time_stamp().to_seconds() << " s: " << line << "\n";
  a->second(args);
}

void Monitor::hold(const std::function<bool()>& cond) {
  if (!ready_) return;           // no shared memory yet: the caller falls back to waiting in SystemC
  halted_ = true;
  paused_ = false;               // a debug halt replaces a pause
  sample();
  while (cond() && !stopping_) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    commands();
    if (clock::now() - last_sample_ >= std::chrono::duration<double>(1.0 / sample_hz_)) sample();
  }
  halted_ = false;
  pace_wall0_ = clock::now();    // do not try to catch up the time spent halted
  pace_sim0_ = sc_time_stamp().to_seconds();
  sample();
}

void Monitor::finish() {
  if (!ready_) return;
  sample();
  shm_.hdr().status = kFinished;
}

}  // namespace dt::mon
