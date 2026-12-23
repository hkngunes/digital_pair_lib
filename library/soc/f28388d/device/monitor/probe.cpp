// SPDX-License-Identifier: Apache-2.0
// Monitor probe of ti_f28388d (M7): the registers and states of the three cores, read through the
// device's observation API, and the debugger on each of them (halt, step, breakpoints; the same
// actions as the cortex_m4f probe, the core is the first argument).
#include "dt/mon/debug_cores.hpp"
#include "dt/mon/probe.hpp"
#include "dt/soc/f28388d/f28388d_sc.hpp"

#include <cstdio>
#include <memory>
#include <stdexcept>

using dt::soc::f28388d::CoreId;
using dt::soc::f28388d::F28388D;

namespace {

void c28_values(dt::mon::ProbeContext& c, const std::string& n, dt::cpu::c28x::Core& k) {
  auto* r = &k.regs();
  c.u(n + "_pc", [r] { return r->pc; });
  c.u(n + "_rpc", [r] { return r->rpc; });
  c.u(n + "_sp", [r] { return r->sp; });
  c.u(n + "_dp", [r] { return r->dp; });
  c.u(n + "_acc", [r] { return r->acc; });
  c.u(n + "_p", [r] { return r->p; });
  c.u(n + "_xt", [r] { return r->xt; });
  c.u_n(n + "_xar", [r](unsigned i) { return r->xar[i]; });
  c.u(n + "_st0", [r] { return r->st0; });
  c.u(n + "_st1", [r] { return r->st1; });
  c.u(n + "_ier", [r] { return r->ier; });
  c.u(n + "_ifr", [r] { return r->ifr; });
  c.u_n(n + "_rh", [r](unsigned i) { return r->rh[i]; });
  c.u_n(n + "_rl", [r](unsigned i) { return r->rl[i]; });
  c.u(n + "_stf", [r] { return r->stf; });
  c.u(n + "_rb", [r] { return r->rb; });
  c.u(n + "_stop", [&k] { return static_cast<uint64_t>(k.stop_reason()); });
  c.u(n + "_halted", [&k] { return k.debug_halted() ? 1 : 0; });
  c.u(n + "_cycles", [&k] { return k.cycles(); });
  c.u(n + "_instructions", [&k] { return k.instructions(); });
}

// C28x memory is word addressed: four hex digits per 16-bit word, side-effect free.
std::function<std::string(uint32_t, uint32_t)> word_mem(dt::soc::c2000::DeviceBase* u) {
  return [u](uint32_t a, uint32_t n) {
    std::string out;
    char b[8];
    for (uint32_t i = 0; i < n; ++i) { std::snprintf(b, sizeof b, "%04x", u->peek(a + i)); out += b; }
    return out;
  };
}

// Disassembly of what is in memory now (code copied to RAM, boot ROM area, a file without symbols).
std::function<std::string(uint32_t, uint32_t)> live_dis(dt::soc::c2000::DeviceBase* u) {
  return [u](uint32_t a, uint32_t n) {
    std::string out;
    char b[40];
    const auto& cfg = u->cpu().config();
    for (uint32_t i = 0; i < n; ++i) {
      unsigned len = 1;
      const std::string t = dt::cpu::c28x::disassemble(*u, a, &len, cfg.fpu32, cfg.fpu64);
      std::snprintf(b, sizeof b, "dis 0x%06X %u ", a, len);
      out += b + t + "\n";
      a += len;
    }
    return out;
  };
}

}  // namespace

DT_MON_PROBE(ti_f28388d, [](dt::mon::ProbeContext& c) {
  F28388D* m = c.model<F28388D>();
  auto* d = &m->device();
  c.u("in_reset", [m] { return m->in_reset() ? 1 : 0; });
  c.f("sysclk_hz", [d] { return d->cpu1().clocks().clocks().sysclk_hz; });
  c.f("cmclk_hz", [d] { return d->cpu1().clocks().clocks().cmclk_hz; });
  c28_values(c, "cpu1", d->cpu1().cpu());
  c28_values(c, "cpu2", d->cpu2().cpu());
  c.u("cpu2_running", [d] { return d->cpu2_running() ? 1 : 0; });
  auto* km = &d->cm().core();
  c.u("cm_state", [d] { return static_cast<uint64_t>(d->cm().state()); });
  c.u("cm_pc", [km] { return km->r(15); });
  c.u("cm_lr", [km] { return km->r(14); });
  c.u("cm_sp", [km] { return km->r(13); });
  c.u_n("cm_r", [km](unsigned i) { return km->r(i); });
  c.u("cm_xpsr", [km] { return km->xpsr(); });
  c.u("cm_exception", [km] { return km->current_exception(); });
  c.u_n("cm_s", [km](unsigned i) { return km->s_bits(i); });
  c.u("cm_halted", [km] { return km->debug_halted() ? 1 : 0; });
  c.u("cm_instructions", [km] { return km->instruction_count(); });

  // ---- debugger ----
  // hold all (default): when a core halts, the whole simulation stands still at that instruction,
  // as with the Tiva, until a run command. hold core: only that core stops [A-DBG1].
  struct Hold { bool all = true, frozen = false; };
  auto st = std::make_shared<Hold>();
  auto hold = c.holder();
  m->debug_hold_hook = [st, hold](CoreId) {
    if (!st->all) return;
    st->frozen = true;
    hold([st] { return st->frozen; });
    st->frozen = false;
  };
  c.u("dbg_hold_all", [st] { return st->all ? 1 : 0; });
  c.action("hold", [st](const dt::mon::Args& a) {
    if (a.empty() || (a[0] != "all" && a[0] != "core")) throw std::runtime_error("hold all|core");
    st->all = a[0] == "all";
    if (!st->all) st->frozen = false;
  });
  dt::mon::DebugCores dbg(c);
  auto ops = [d, st](CoreId id) {
    dt::mon::DebugCoreOps o;
    // While frozen the core stands between two instructions already: halted without a new freeze.
    o.halt = [d, st, id] { d->debug_halt(id, !st->frozen); };
    o.resume = [st] { st->frozen = false; };
    return o;
  };
  auto c28 = [&](const char* name, CoreId id, dt::soc::c2000::DeviceBase* u, std::function<bool()> held) {
    auto o = ops(id);
    o.mem = word_mem(u);
    o.dis = live_dis(u);
    o.idle = [u] { return u->cpu().idle(); };
    o.held = std::move(held);
    dbg.add(name, &u->cpu(), o);
  };
  c28("cpu1", CoreId::Cpu1, &d->cpu1(), [m] { return m->in_reset(); });
  c28("cpu2", CoreId::Cpu2, &d->cpu2(), [m, d] { return m->in_reset() || !d->cpu2_running(); });
  auto o = ops(CoreId::Cm);
  o.mem = dt::mon::DebugCores::byte_mem(km);
  o.idle = [km] { return km->state() == dt::cpu::cortex_m4f::State::Sleeping; };
  o.held = [d] { return !d->cm().running(); };
  dbg.add("cm", km, o);
  dbg.actions();
  if (c.start_halted()) d->debug_halt(CoreId::Cpu1);   // --debug-halt: CPU1 runs first, stop at its entry point
});
