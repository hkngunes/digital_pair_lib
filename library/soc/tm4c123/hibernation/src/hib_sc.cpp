// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/hibernation/hib_sc.hpp"

#include <algorithm>
#include <cstring>

#include "dt/common/bus.hpp"

namespace dt::soc::tm4c123::hibernation {

using namespace sc_core;

namespace {
Config make_config(const Params& p) {
  Config c;
  c.osc_hz = p.osc_hz;
  c.wrc_cycles = p.wrc_cycles;
  c.drop_busy_writes = p.drop_busy_writes;
  c.osc_startup_s = p.osc_startup_s;
  c.bat_check_s = p.bat_check_s;
  c.vbat_v = p.vbat_v;
  return c;
}
sc_time ps_time(Ps p) { return sc_time(static_cast<double>(p), SC_PS); }
}  // namespace

Hibernation::Hibernation(sc_module_name name, const Params& p)
    : sc_module(name), bus("bus"), irq("irq"), wake("wake"), vbat("vbat"), clk32_hz("clk32_hz"),
      clk_en("clk_en"), reset("reset"), vdd_on("vdd_on"), gpio_retain("gpio_retain"), sys_por("sys_por"),
      params_(p), core_(make_config(p)) {
  core_.publisher().set_source(basename());
  bus.register_b_transport(this, &Hibernation::b_transport);
  bus.register_transport_dbg(this, &Hibernation::transport_dbg);
  core_.on_irq = [this](bool v) { schedule(core_.now(), [this, v] { dt::common::write_if_bound(irq, v); }); };
  core_.on_power = [this](Power pw) {
    const Ps t = core_.now();
    const bool on = pw == Power::On;
    const bool retain = core_.retain_gpio();
    schedule(t, [this, on, retain] {
      dt::common::write_if_bound(vdd_on, on);
      dt::common::write_if_bound(gpio_retain, retain);
      if (!on) dt::common::write_if_bound(sys_por, true);
    });
    if (on) schedule(t + to_ps(params_.por_hold_s), [this] {
      if (core_.power() == Power::On) dt::common::write_if_bound(sys_por, false);
    });
  };
  SC_THREAD(timer_thread);
  SC_THREAD(output_thread);
  SC_THREAD(inputs_thread);
}

void Hibernation::end_of_elaboration() {
  if (wake.size() > 0 && params_.wake_pullup) wake_drv_ = wake->register_driver(std::string(name()) + ".wake_pu");
}

void Hibernation::start_of_simulation() {
  dt::common::write_if_bound(irq, false);
  dt::common::write_if_bound(vdd_on, true);
  dt::common::write_if_bound(gpio_retain, false);
  dt::common::write_if_bound(sys_por, false);
  if (wake_drv_ >= 0) wake->drive(wake_drv_, dt::common::Drive::PullUp);
}

Ps Hibernation::now_ps(const sc_time& delay) {
  const Ps t = to_ps((sc_time_stamp() + delay).to_seconds());
  last_ps_ = std::max(last_ps_, t);
  return last_ps_;
}

void Hibernation::schedule(Ps at, std::function<void()> fn) {
  outq_.emplace(at, std::move(fn));
  out_kick_.notify(SC_ZERO_TIME);
}

void Hibernation::power_on_vbat() {
  core_.por(now_ps());
  kick_.notify(SC_ZERO_TIME);
}

void Hibernation::set_wake_pin(bool level) {
  core_.set_wake_pin(level, now_ps());
  kick_.notify(SC_ZERO_TIME);
}

void Hibernation::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  const uint64_t addr = gp.get_address();
  const unsigned len = gp.get_data_length();
  unsigned char* p = gp.get_data_ptr();
  delay += sc_time(params_.access_latency_ns, SC_NS);
  if (gp.get_byte_enable_ptr()) { gp.set_response_status(tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE); return; }
  if (!(len == 1 || len == 2 || len == 4) || (addr & (len - 1)) || addr >= kWindowSize ||
      gp.get_streaming_width() < len) {
    gp.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE);
    return;
  }
  const Ps now = now_ps(delay);
  if (clk_en.size() > 0 && !clk_en->read()) {
    core_.publisher().emit(to_s(now), "bus_error", {{"reason", "clock_gated"}, {"offset", std::to_string(addr)}},
                           dt::obs::Level::Error);
    gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
    return;
  }
  const uint32_t word = static_cast<uint32_t>(addr & ~3ull);
  const unsigned shift = static_cast<unsigned>(addr & 3) * 8;
  const uint32_t lane = len == 4 ? 0xFFFFFFFFu : ((1u << (len * 8)) - 1) << shift;
  if (!core_.has_register(word)) {
    core_.publisher().emit(to_s(now), "reserved_access",
                           {{"offset", std::to_string(word)}, {"write", gp.is_write() ? "1" : "0"}},
                           dt::obs::Level::Warn);
    if (params_.reserved_access == "fault") { gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return; }
    if (gp.is_read()) std::memset(p, 0, len);
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
    return;
  }
  if (gp.is_read()) {
    dt::common::store_le(p, len, (core_.read(word, now) & lane) >> shift);
  } else if (gp.is_write()) {
    const uint32_t in = static_cast<uint32_t>(dt::common::load_le(p, len)) << shift;
    const uint32_t old = len == 4 ? 0 : (core_.peek(word) & ~bits::CTL_WRC);
    core_.write(word, (old & ~lane) | (in & lane), now);
  }
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  kick_.notify(SC_ZERO_TIME);
}

unsigned Hibernation::transport_dbg(tlm::tlm_generic_payload& gp) {
  if (!gp.is_read()) return 0;
  const uint64_t addr = gp.get_address();
  const unsigned len = gp.get_data_length();
  unsigned char* p = gp.get_data_ptr();
  unsigned n = 0;
  for (; n < len && addr + n < kWindowSize; ++n) {
    const uint64_t a = addr + n;
    const uint32_t word = static_cast<uint32_t>(a & ~3ull);
    p[n] = static_cast<unsigned char>(core_.peek(word) >> ((a & 3) * 8));
  }
  return n;
}

void Hibernation::timer_thread() {
  while (true) {
    const Ps d = core_.next_deadline();
    if (d == kNever) {
      wait(kick_);
    } else {
      const Ps now = to_ps(sc_time_stamp().to_seconds());
      if (d > now) wait(ps_time(d - now), kick_);
    }
    core_.advance(now_ps());
  }
}

void Hibernation::output_thread() {
  while (true) {
    if (outq_.empty()) { wait(out_kick_); continue; }
    const Ps t = outq_.begin()->first;
    const Ps now = to_ps(sc_time_stamp().to_seconds());
    if (t > now) { wait(ps_time(t - now), out_kick_); continue; }
    auto fn = std::move(outq_.begin()->second);
    outq_.erase(outq_.begin());
    fn();
  }
}

void Hibernation::inputs_thread() {
  auto apply = [this] {
    const Ps now = now_ps();
    if (clk32_hz.size() > 0) core_.set_osc_hz(clk32_hz->read(), now);
    if (vbat.size() > 0) core_.set_vbat(vbat->read(), now);
    if (wake.size() > 0) core_.set_wake_pin(wake->level(), now);
  };
  sc_event_or_list evs;
  bool any = false;
  auto add = [&](const sc_event& e) { evs |= e; any = true; };
  if (clk32_hz.size() > 0) add(clk32_hz->value_changed_event());
  if (vbat.size() > 0) add(vbat->value_changed_event());
  if (wake.size() > 0) add(wake->value_changed_event());
  if (reset.size() > 0) add(reset->value_changed_event());
  bool rst = false;
  wait(SC_ZERO_TIME);  // let the pull-up on WAKE settle before sampling it
  apply();
  kick_.notify(SC_ZERO_TIME);
  if (!any) return;
  while (true) {
    wait(evs);
    apply();
    if (reset.size() > 0) {
      const bool r = reset->read();
      if (r && !rst) {
        core_.publisher().emit(to_s(now_ps()), "reset", {{"clears", params_.reset_clears ? "1" : "0"}});
        if (params_.reset_clears) core_.por(now_ps());
      }
      rst = r;
    }
    kick_.notify(SC_ZERO_TIME);
  }
}

}  // namespace dt::soc::tm4c123::hibernation
