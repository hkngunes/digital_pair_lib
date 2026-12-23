// SPDX-License-Identifier: Apache-2.0
// Debugger side of a processor's monitor probe (README "Debug sözleşmesi"): the dbg_* values, the
// "debug" ring and the actions halt / continue / step / step_range / bp_set / bp_clear / mem for
// one or several cores that offer the Core::debug_* functions (cortex_m4f, c28x).
//
// One core (name ""):   values "dbg_halted" ..., ring "debug", actions "mcu step 1".
// Several cores:        values "cpu1_dbg_halted" ..., ring "cpu1_debug", the core is the first
//                       argument: "mcu step cpu1 1"; "mcu continue all" resumes every halted core.
//                       monitor.yaml lists them under debug: cores: (README).
//
//   dt::mon::DebugCores dbg(c);
//   dbg.add("cpu1", core1, { .halt = ..., .resume = ..., .mem = ... });
//   dbg.actions();
#pragma once

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "dt/mon/probe.hpp"

namespace dt::mon {

struct DebugCoreOps {
  std::function<void()> halt;       // core->debug_halt() plus what its wrapper needs
  std::function<void()> resume;     // after continue / step: wake the wrapper, end a freeze
  std::function<std::string(uint32_t addr, uint32_t n)> mem;   // n units as hex ("--": unreadable)
  std::function<std::string(uint32_t addr, uint32_t n)> dis;   // optional: "dis 0xADDR LEN TEXT" lines
  std::function<bool()> idle;       // optional: waiting for an interrupt (value "dbg_idle")
  std::function<bool()> held;       // optional: in reset, a step cannot run yet (value "dbg_held")
};

class DebugCores {
 public:
  explicit DebugCores(ProbeContext& c) : c_(c), cores_(std::make_shared<std::vector<Entry>>()) {}

  template <class Core>
  void add(const std::string& name, Core* k, DebugCoreOps ops) {
    const std::string p = name.empty() ? "" : name + "_";
    c_.u(p + "dbg_halted", [k] { return k->debug_halted() ? 1 : 0; });
    c_.u(p + "dbg_reason", [k] { return k->debug_halted() ? static_cast<uint64_t>(k->debug_reason()) : 0; });
    c_.u(p + "dbg_halt_count", [k] { return k->debug_halt_count(); });
    c_.u(p + "dbg_bp_count", [k] { return k->debug_breakpoints().size(); });
    c_.u_n(p + "dbg_bp", [k](unsigned i) -> uint64_t {
      const auto& b = k->debug_breakpoints();
      return i < b.size() ? b[i] : 0;
    });
    if (ops.idle) c_.u(p + "dbg_idle", [f = ops.idle] { return f() ? 1 : 0; });
    if (ops.held) c_.u(p + "dbg_held", [f = ops.held] { return f() ? 1 : 0; });
    auto w = c_.ring(p + "debug");
    Entry e;
    e.name = name;
    e.ops = std::move(ops);
    e.say = [w](const std::string& s) { w(s.data(), s.size()); };
    e.halted = [k] { return k->debug_halted(); };
    e.cont = [k] { k->debug_continue(); };
    e.step = [k](unsigned n, bool skip_isr) { k->debug_step(n, skip_isr); };
    e.range = [k](uint32_t lo, uint32_t hi, bool over, bool skip_isr) { k->debug_step_range(lo, hi, over, skip_isr); };
    e.bp = [k](uint32_t a, bool on) { return k->debug_set_breakpoint(a, on); };
    e.bp_clear = [k] { k->debug_clear_breakpoints(); };
    cores_->push_back(std::move(e));
  }

  // Register the actions, after the last add().
  void actions() {
    auto cs = cores_;
    // the core an action is for; with several cores its name is taken off the arguments
    auto pick = [cs](Args& a) -> Entry& {
      if (cs->size() == 1 && (*cs)[0].name.empty()) return (*cs)[0];
      const std::string s = a.empty() ? (*cs)[0].name : a[0];
      std::string all;
      for (auto& e : *cs) {
        if (e.name == s) { if (!a.empty()) a.erase(a.begin()); return e; }
        all += (all.empty() ? "" : ", ") + e.name;
      }
      throw std::runtime_error("çekirdek: " + all);
    };
    auto num = [](const std::string& s) { return static_cast<uint32_t>(std::stoul(s, nullptr, 0)); };
    auto has = [](const Args& a, const char* w) { return std::find(a.begin(), a.end(), w) != a.end(); };
    c_.action("halt", [pick](const Args& x) { Args a = x; pick(a).ops.halt(); });
    c_.action("continue", [pick, cs](const Args& x) {
      if (!x.empty() && x[0] == "all") {
        for (auto& e : *cs) if (e.halted()) e.cont();
        for (auto& e : *cs) e.ops.resume();
        return;
      }
      Args a = x;
      Entry& e = pick(a);
      e.cont();
      e.ops.resume();
    });
    c_.action("step", [pick, num, has](const Args& x) {
      Args a = x;
      Entry& e = pick(a);
      e.step(!a.empty() && std::isdigit(static_cast<unsigned char>(a[0][0])) ? num(a[0]) : 1, !has(a, "isr"));
      e.ops.resume();
    });
    c_.action("step_range", [pick, num, has](const Args& x) {
      Args a = x;
      Entry& e = pick(a);
      if (a.size() < 2) throw std::runtime_error("step_range LO HI [over] [isr]");
      e.range(num(a[0]), num(a[1]), has(a, "over"), !has(a, "isr"));
      e.ops.resume();
    });
    c_.action("bp_set", [pick, num](const Args& x) {
      Args a = x;
      Entry& e = pick(a);
      if (a.empty()) throw std::runtime_error("bp_set ADDR");
      if (!e.bp(num(a[0]), true)) e.say("error kesme noktası tablosu dolu (16)\n");
    });
    c_.action("bp_clear", [pick, num](const Args& x) {
      Args a = x;
      Entry& e = pick(a);
      if (a.empty() || a[0] == "all") e.bp_clear();
      else e.bp(num(a[0]), false);
    });
    c_.action("mem", [pick, num](const Args& x) {
      Args a = x;
      Entry& e = pick(a);
      if (a.size() < 2) throw std::runtime_error("mem ADDR N");
      const uint32_t addr = num(a[0]);
      char b[24];
      std::snprintf(b, sizeof b, "mem 0x%08X ", addr);
      e.say(b + e.ops.mem(addr, std::min<uint32_t>(num(a[1]), 1024)) + "\n");
    });
    if (std::any_of(cs->begin(), cs->end(), [](const Entry& e) { return bool(e.ops.dis); }))
      c_.action("dis", [pick, num](const Args& x) {
        Args a = x;
        Entry& e = pick(a);
        if (a.size() < 2) throw std::runtime_error("dis ADDR N");
        if (e.ops.dis) e.say(e.ops.dis(num(a[0]), std::min<uint32_t>(num(a[1]), 256)));
      });
  }

  // ops.mem for a byte-addressed core with debug_read(addr, size, value) (cortex_m4f)
  template <class Core>
  static std::function<std::string(uint32_t, uint32_t)> byte_mem(Core* k) {
    return [k](uint32_t addr, uint32_t n) {
      std::string out;
      char b[12];
      for (uint32_t i = 0; i < n;) {
        uint32_t v = 0;
        if ((addr + i) % 4 == 0 && i + 4 <= n && k->debug_read(addr + i, 4, v)) {   // word reads: registers too
          for (unsigned j = 0; j < 4; ++j) { std::snprintf(b, sizeof b, "%02x", (v >> (8 * j)) & 0xFF); out += b; }
          i += 4;
          continue;
        }
        if (k->debug_read(addr + i, 1, v)) { std::snprintf(b, sizeof b, "%02x", v & 0xFF); out += b; }
        else out += "--";   // unreadable byte
        ++i;
      }
      return out;
    };
  }

 private:
  struct Entry {
    std::string name;
    DebugCoreOps ops;
    std::function<void(const std::string&)> say;
    std::function<bool()> halted;
    std::function<void()> cont, bp_clear;
    std::function<void(unsigned, bool)> step;
    std::function<void(uint32_t, uint32_t, bool, bool)> range;
    std::function<bool(uint32_t, bool)> bp;
  };
  ProbeContext& c_;
  std::shared_ptr<std::vector<Entry>> cores_;
};

}  // namespace dt::mon
