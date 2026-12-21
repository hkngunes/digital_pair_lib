// SPDX-License-Identifier: Apache-2.0
#include "dt/power/hot_swap/hot_swap_sc.hpp"

#include <string>

#include "dt/common/clock.hpp"

namespace dt::power::hot_swap {

using namespace sc_core;
using dt::common::Drive;
using dt::common::NetState;

HotSwap::HotSwap(sc_module_name name, const Params& p)
    : sc_module(name), en("en"), en_assert("en_assert"), vin("vin"), iload("iload"), vout("vout"),
      imon("imon"), pg_n("pg_n"), flt_n("flt_n"), power_good("power_good"), fault("fault"), p_(p),
      core_(p.core), en_hook_(p.core.enabled) {
  core_.publisher().set_source(basename());
  SC_THREAD(run);
  SC_METHOD(drive);   // the only writer of the outputs
  sensitive << out_ev_;
  dont_initialize();
}

void HotSwap::end_of_elaboration() {
  if (en.size() || en_assert.size()) {
    SC_METHOD(en_method);
    if (en.size()) sensitive << en->value_changed_event();
    if (en_assert.size()) sensitive << en_assert->value_changed_event();
    dont_initialize();
  }
  if (vin.size() || iload.size()) {
    SC_METHOD(analog_method);
    if (vin.size()) sensitive << vin->value_changed_event();
    if (iload.size()) sensitive << iload->value_changed_event();
    dont_initialize();
  }
}

void HotSwap::start_of_simulation() {
  const std::string n = name();
  if (pg_n.size()) {
    pg_drv_ = pg_n->register_driver(n + ".pg");
    if (p_.pg_pullup) pg_pu_ = pg_n->register_driver(n + ".pg_pullup");
  }
  if (flt_n.size()) {
    flt_drv_ = flt_n->register_driver(n + ".flt");
    if (p_.flt_pullup) flt_pu_ = flt_n->register_driver(n + ".flt_pullup");
  }
}

// EN pin: active-low part enabled by a Low wire; a floating wire reads as disabled [H-1].
void HotSwap::en_method() {
  if (en.size()) {
    const NetState s = en->state();
    en_pin_ok_ = p_.core.en_active_low ? s == NetState::Low : s == NetState::High;
  }
  if (en_assert.size()) en_sig_ok_ = en_assert->read();
  apply_enable();
}

bool HotSwap::enable_request() const { return en_hook_ && en_pin_ok_ && en_sig_ok_; }

void HotSwap::apply_enable() {
  core_.set_enable(enable_request(), now_s());
  changed();
}

void HotSwap::analog_method() {
  const double t = now_s();
  if (vin.size()) core_.set_vin(vin->read(), t);
  if (iload.size()) core_.set_iload(iload->read(), t);
  changed();
}

void HotSwap::run() {
  if (en.size()) {
    const NetState s = en->state();
    en_pin_ok_ = p_.core.en_active_low ? s == NetState::Low : s == NetState::High;
  }
  if (en_assert.size()) en_sig_ok_ = en_assert->read();
  core_.set_enable(enable_request(), 0.0);
  if (vin.size()) core_.set_vin(vin->read(), 0.0);
  if (iload.size()) core_.set_iload(iload->read(), 0.0);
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

void HotSwap::changed() {
  out_ev_.notify(SC_ZERO_TIME);
  kick_.notify(SC_ZERO_TIME);
}

void HotSwap::drive() {
  const int pg = core_.power_good() ? 1 : 0;
  const int flt = core_.fault() ? 1 : 0;
  const double vo = core_.vout(), im = core_.imon_v();
  if (vo != last_vout_) { last_vout_ = vo; dt::common::write_if_bound(vout, vo); }
  if (im != last_imon_) { last_imon_ = im; dt::common::write_if_bound(imon, im); }
  if (pg != last_pg_) {
    last_pg_ = pg;
    dt::common::write_if_bound(power_good, pg == 1);
    const bool low = (pg == 1) == p_.pg_active_low;
    if (pg_drv_ >= 0) pg_n->drive(pg_drv_, low ? Drive::Low : Drive::HiZ);
    if (pg_pu_ >= 0) pg_n->drive(pg_pu_, Drive::PullUp);
  }
  if (flt != last_flt_) {
    last_flt_ = flt;
    dt::common::write_if_bound(fault, flt == 1);
    const bool low = (flt == 1) == p_.flt_active_low;
    if (flt_drv_ >= 0) flt_n->drive(flt_drv_, low ? Drive::Low : Drive::HiZ);
    if (flt_pu_ >= 0) flt_n->drive(flt_pu_, Drive::PullUp);
  }
}

}  // namespace dt::power::hot_swap
