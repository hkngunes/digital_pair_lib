// SPDX-License-Identifier: Apache-2.0
// Monitor probes of the board parts (contracts: <part>/monitor/monitor.yaml).
#include "dt/board_parts/led.hpp"
#include "dt/board_parts/push_button.hpp"
#include "dt/board_parts/reset_button.hpp"
#include "dt/mon/probe.hpp"

namespace {
using dt::mon::Args;
using dt::mon::ProbeContext;
double arg_or(const Args& a, double d) { return a.empty() ? d : std::stod(a[0]); }
}  // namespace

DT_MON_PROBE(led, [](ProbeContext& c) {
  auto* m = c.model<dt::board_parts::Led>();
  c.u("on", [m] { return m->on(); });
  c.f("on_time_s", [m] { return m->on_time_s(); });
  c.u("turn_ons", [m] { return m->turn_on_count(); });
});

DT_MON_PROBE(rgb_led, [](ProbeContext& c) {
  auto* m = c.model<dt::board_parts::RgbLed>();
  c.u_n("on", [m](unsigned i) { return i == 0 ? m->red() : i == 1 ? m->green() : m->blue(); });
  c.f_n("on_time_s", [m](unsigned i) { return m->on_time_s(i); });
});

DT_MON_PROBE(push_button, [](ProbeContext& c) {
  auto* m = c.model<dt::board_parts::PushButton>();
  c.u("pressed", [m] { return m->pressed(); });
  c.u("contact", [m] { return m->contact_closed(); });
  c.u("edges", [m] { return m->contact_edges(); });
  c.action("press", [m](const Args&) { m->press(); });
  c.action("release", [m](const Args&) { m->release(); });
  c.action("click", [m](const Args& a) { m->click(arg_or(a, 0.2)); });
});

DT_MON_PROBE(reset_button, [](ProbeContext& c) {
  auto* m = c.model<dt::board_parts::ResetButton>();
  c.u("pressed", [m] { return m->pressed(); });
  c.u("presses", [m] { return m->press_count(); });
  c.action("press", [m](const Args&) { m->press(); });
  c.action("release", [m](const Args&) { m->release(); });
  c.action("click", [m](const Args& a) { m->click(arg_or(a, 0.1)); });
});
