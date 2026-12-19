// SPDX-License-Identifier: Apache-2.0
// CPU monitor probe of cortex_m4f: reads the values of monitor.yaml through the core's
// observation API (core.hpp "observation / debug"). Side-effect free: PPB registers are read
// with Core::debug_read, which never pops, clears or counts anything.
#include "dt/cpu/cortex_m4f/cortex_m4f_sc.hpp"
#include "dt/mon/probe.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <stdexcept>

using dt::cpu::cortex_m4f::Core;
using dt::cpu::cortex_m4f::CortexM4F;

DT_MON_PROBE(cortex_m4f, [](dt::mon::ProbeContext& c) {
  Core* k = &c.model<CortexM4F>()->core();
  for (unsigned i = 0; i < 13; ++i) c.u("r" + std::to_string(i), [k, i] { return k->r(i); });
  c.u("sp", [k] { return k->r(13); });
  c.u("lr", [k] { return k->r(14); });
  c.u("pc", [k] { return k->r(15); });
  c.u("xpsr", [k] { return k->xpsr(); });
  c.u("msp", [k] { return k->msp(); });
  c.u("psp", [k] { return k->psp(); });
  c.u("control", [k] { return k->control(); });
  c.u("primask", [k] { return k->primask(); });
  c.u("basepri", [k] { return k->basepri(); });
  c.u("faultmask", [k] { return k->faultmask(); });
  c.u("state", [k] { return static_cast<uint64_t>(k->state()); });
  c.u("exception", [k] { return k->current_exception(); });
  c.u("cycles", [k] { return k->cycle_count(); });
  c.u("instructions", [k] { return k->instruction_count(); });
  c.f("cpu_hz", [k] { return k->cpu_hz(); });
  auto bits = [](bool (Core::*f)(unsigned) const, Core* k, unsigned w) {
    uint32_t v = 0;
    for (unsigned b = 0; b < 32; ++b) if ((k->*f)(w * 32 + b)) v |= 1u << b;
    return v;
  };
  c.u_n("pending", [k, bits](unsigned w) { return bits(&Core::exception_pending, k, w); });
  c.u_n("active", [k, bits](unsigned w) { return bits(&Core::exception_active, k, w); });
  auto ppb = [k](uint32_t a) {
    return [k, a](uint64_t& v) { uint32_t x = 0; if (!k->debug_read(a, 4, x)) return false; v = x; return true; };
  };
  for (unsigned i = 0; i < 8; ++i) c.u_ok("enabled[" + std::to_string(i) + "]", ppb(0xE000E100 + 4 * i));
  c.u_ok("icsr", ppb(0xE000ED04));
  c.u_ok("vtor", ppb(0xE000ED08));
  c.u_ok("cfsr", ppb(0xE000ED28));
  c.u_ok("hfsr", ppb(0xE000ED2C));
  c.u_ok("mmfar", ppb(0xE000ED34));
  c.u_ok("bfar", ppb(0xE000ED38));
  c.u_ok("systick_ctrl", ppb(0xE000E010));
  c.u_ok("systick_load", ppb(0xE000E014));
  c.u_ok("systick_val", ppb(0xE000E018));
  c.u_n("s", [k](unsigned i) { return k->s_bits(i); });
  c.u("fpscr", [k] { return k->fpscr(); });

  // ---- debugger (monitor.yaml "debug"; library/monitor/README.md "Debug") ----
  CortexM4F* cpu = c.model<CortexM4F>();
  auto hold = c.holder();
  // When the core halts, the CPU thread freezes the whole simulation here until a command resumes it.
  cpu->debug_hold_hook = [hold, k] { hold([k] { return k->debug_halted(); }); };
  if (c.start_halted()) k->debug_halt();   // dt_board_sim --debug-halt: stop at the reset vector
  c.u("dbg_halted", [k] { return k->debug_halted() ? 1 : 0; });
  c.u("dbg_reason", [k] { return k->debug_halted() ? static_cast<uint64_t>(k->debug_reason()) : 0; });
  c.u("dbg_halt_count", [k] { return k->debug_halt_count(); });
  c.u("dbg_bp_count", [k] { return k->debug_breakpoints().size(); });
  c.u_n("dbg_bp", [k](unsigned i) -> uint64_t {
    const auto& b = k->debug_breakpoints();
    return i < b.size() ? b[i] : 0;
  });
  auto reply = c.ring("debug");
  auto say = [reply](const std::string& s) { reply(s.data(), s.size()); };
  auto num = [](const std::string& s) { return static_cast<uint32_t>(std::stoul(s, nullptr, 0)); };
  auto has = [](const dt::mon::Args& a, const char* w) {
    for (auto& x : a) if (x == w) return true;
    return false;
  };
  c.action("halt", [k, cpu](const dt::mon::Args&) { k->debug_halt(); cpu->debug_kick(); });
  c.action("continue", [k, cpu](const dt::mon::Args&) { k->debug_continue(); cpu->debug_kick(); });
  c.action("step", [k, cpu, num, has](const dt::mon::Args& a) {
    const unsigned n = !a.empty() && std::isdigit(static_cast<unsigned char>(a[0][0])) ? num(a[0]) : 1;
    k->debug_step(n, !has(a, "isr"));
    cpu->debug_kick();
  });
  c.action("step_range", [k, cpu, num, has](const dt::mon::Args& a) {
    if (a.size() < 2) throw std::runtime_error("step_range LO HI [over] [isr]");
    k->debug_step_range(num(a[0]), num(a[1]), has(a, "over"), !has(a, "isr"));
    cpu->debug_kick();
  });
  c.action("bp_set", [k, num, say](const dt::mon::Args& a) {
    if (a.empty()) throw std::runtime_error("bp_set ADDR");
    if (!k->debug_set_breakpoint(num(a[0]), true)) say("error kesme noktası tablosu dolu (16)\n");
  });
  c.action("bp_clear", [k, num](const dt::mon::Args& a) {
    if (a.empty() || a[0] == "all") k->debug_clear_breakpoints();
    else k->debug_set_breakpoint(num(a[0]), false);
  });
  c.action("mem", [k, num, say](const dt::mon::Args& a) {
    if (a.size() < 2) throw std::runtime_error("mem ADDR N");
    const uint32_t addr = num(a[0]);
    const uint32_t n = std::min<uint32_t>(num(a[1]), 1024);
    std::string out;
    char b[24];
    std::snprintf(b, sizeof b, "mem 0x%08X ", addr);
    out = b;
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
    say(out + "\n");
  });
});
