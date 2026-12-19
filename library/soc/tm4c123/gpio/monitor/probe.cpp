// SPDX-License-Identifier: Apache-2.0
// Monitor probe of tm4c123_gpio_port (contract: monitor.yaml). Reads Port's observation API
// and peek() (the debug path), never the side-effecting bus path.
#include "dt/mon/probe.hpp"
#include "dt/soc/tm4c123/gpio/gpio_sc.hpp"

using namespace dt::soc::tm4c123::gpio;

DT_MON_PROBE(tm4c123_gpio_port, [](dt::mon::ProbeContext& c) {
  Port* p = &c.model<GpioPort>()->core();
  c.u_n("pad", [p](unsigned i) { return static_cast<uint64_t>(p->pad(i)); });
  c.u_n("drive", [p](unsigned i) { return static_cast<uint64_t>(p->drive(i)); });
  c.u_n("mode", [p](unsigned i) -> uint64_t {
    const uint32_t bit = 1u << i;
    if (p->peek(0x528) & bit) return 4;          // AMSEL
    if (!(p->peek(0x51C) & bit)) return 0;       // DEN
    if (p->peek(0x420) & bit) return 3;          // AFSEL
    return (p->peek(0x400) & bit) ? 2 : 1;       // DIR
  });
  c.u_n("pmc", [p](unsigned i) { return p->pctl_of(i); });
  c.u("clock", [p] { return p->clock_enabled(); });
  c.u("data", [p] { return p->peek(0x3FC) & 0xFF; });
  c.u("din", [p] { return p->digital_input(); });
  c.u("ris", [p] { return p->ris(); });
  c.u("mis", [p] { return p->mis(); });
});
