// SPDX-License-Identifier: Apache-2.0
#include "dt/clocks/oscillator/oscillator_sc.hpp"

namespace dt::clocks::oscillator {

using namespace sc_core;
using dt::common::NetState;

Oscillator::Oscillator(sc_module_name name, const Params& p)
    : sc_module(name), clk("clk"), oe("oe"), oe_assert("oe_assert"), vdd("vdd"), running("running"),
      p_(p), core_(p.core), en_hook_(p.core.enabled) {
  core_.publisher().set_source(basename());
  SC_THREAD(run);
  SC_METHOD(drive);   // the only writer of clk and running
  sensitive << out_ev_;
  dont_initialize();
}

void Oscillator::end_of_elaboration() {
  if (oe.size() || oe_assert.size()) {
    SC_METHOD(oe_method);
    if (oe.size()) sensitive << oe->value_changed_event();
    if (oe_assert.size()) sensitive << oe_assert->value_changed_event();
    dont_initialize();
  }
  if (vdd.size()) { SC_METHOD(vdd_method); sensitive << vdd->value_changed_event(); dont_initialize(); }
}

void Oscillator::read_enable() {
  if (oe.size()) en_pin_ = oe->state() != NetState::Low;   // floating pad = enabled [O-2]
  if (oe_assert.size()) en_sig_ = oe_assert->read();
}

void Oscillator::oe_method() { read_enable(); apply_enable(); }

void Oscillator::apply_enable() {
  core_.set_enable(en_hook_ && en_pin_ && en_sig_, now_s());
  changed();
}

void Oscillator::vdd_method() { core_.set_vdd(vdd->read(), now_s()); changed(); }

void Oscillator::run() {
  read_enable();
  core_.set_enable(en_hook_ && en_pin_ && en_sig_, 0.0);
  if (vdd.size()) core_.set_vdd(vdd->read(), 0.0);
  core_.power_on(now_s());
  out_ev_.notify(SC_ZERO_TIME);
  for (;;) {
    const double next = core_.next_event_s();
    if (next < 0) {
      wait(kick_);
    } else {
      const sc_time d = dt::common::time_until(next, now_s());
      if (d > SC_ZERO_TIME) wait(d, kick_);
    }
    core_.advance(now_s());
    out_ev_.notify(SC_ZERO_TIME);
  }
}

void Oscillator::changed() {
  out_ev_.notify(SC_ZERO_TIME);
  kick_.notify(SC_ZERO_TIME);
}

void Oscillator::drive() {
  const double hz = core_.clk_hz();
  if (hz != last_hz_) { last_hz_ = hz; dt::common::write_if_bound(clk, hz); }
  const int r = core_.running() ? 1 : 0;
  if (r != last_run_) { last_run_ = r; dt::common::write_if_bound(running, r == 1); }
}

}  // namespace dt::clocks::oscillator
