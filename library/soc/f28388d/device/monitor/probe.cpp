// SPDX-License-Identifier: Apache-2.0
// Monitor probe of ti_f28388d (M7): the three cores' main registers and states, read through the
// device's observation API, and per-core halt / continue (the other two cores and the board run on).
#include "dt/mon/probe.hpp"
#include "dt/soc/f28388d/f28388d_sc.hpp"

#include <stdexcept>

using dt::soc::f28388d::CoreId;
using dt::soc::f28388d::F28388D;

DT_MON_PROBE(ti_f28388d, [](dt::mon::ProbeContext& c) {
  F28388D* m = c.model<F28388D>();
  auto& d = m->device();
  c.u("in_reset", [m] { return m->in_reset() ? 1 : 0; });
  c.f("sysclk_hz", [&d] { return d.cpu1().clocks().clocks().sysclk_hz; });
  c.f("cmclk_hz", [&d] { return d.cpu1().clocks().clocks().cmclk_hz; });
  auto c28 = [&c, &d](const std::string& n, dt::cpu::c28x::Core& k, CoreId id, bool full) {
    c.u(n + "_pc", [&k] { return k.regs().pc; });
    c.u(n + "_sp", [&k] { return k.regs().sp; });
    c.u(n + "_acc", [&k] { return k.regs().acc; });
    if (full) {
      c.u(n + "_st0", [&k] { return k.regs().st0; });
      c.u(n + "_st1", [&k] { return k.regs().st1; });
      c.u(n + "_ier", [&k] { return k.regs().ier; });
      c.u(n + "_ifr", [&k] { return k.regs().ifr; });
    }
    c.u(n + "_stop", [&k] { return static_cast<uint64_t>(k.stop_reason()); });
    c.u(n + "_halted", [&d, id] { return d.debug_halted(id) ? 1 : 0; });
    c.u(n + "_cycles", [&k] { return k.cycles(); });
  };
  c28("cpu1", d.cpu1().cpu(), CoreId::Cpu1, true);
  c28("cpu2", d.cpu2().cpu(), CoreId::Cpu2, false);
  c.u("cpu2_running", [&d] { return d.cpu2_running() ? 1 : 0; });
  c.u("cm_state", [&d] { return static_cast<uint64_t>(d.cm().state()); });
  c.u("cm_pc", [&d] { return d.cm().core().r(15); });
  c.u("cm_sp", [&d] { return d.cm().core().r(13); });
  c.u("cm_halted", [&d] { return d.debug_halted(CoreId::Cm) ? 1 : 0; });
  auto core_of = [](const dt::mon::Args& a) {
    const std::string s = a.empty() ? "cpu1" : a[0];
    if (s == "cpu1") return CoreId::Cpu1;
    if (s == "cpu2") return CoreId::Cpu2;
    if (s == "cm") return CoreId::Cm;
    throw std::runtime_error("çekirdek: cpu1, cpu2 ya da cm");
  };
  c.action("halt", [&d, core_of](const dt::mon::Args& a) { d.debug_halt(core_of(a)); });
  c.action("continue", [&d, core_of](const dt::mon::Args& a) { d.debug_continue(core_of(a)); });
});
