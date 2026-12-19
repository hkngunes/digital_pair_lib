// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/watchdog/wdt_sc.hpp"

#include <algorithm>
#include <cstring>

#include "dt/common/bus.hpp"

namespace dt::soc::tm4c123::watchdog {

using namespace sc_core;

namespace {
Config make_config(const Params& p) {
  Config c;
  c.index = p.index;
  c.clk_hz = p.clk_hz;
  c.wrc_cycles = p.wrc_cycles;
  c.drop_busy_writes = p.drop_busy_writes;
  return c;
}
}  // namespace

Watchdog::Watchdog(sc_module_name name, const Params& p)
    : sc_module(name), bus("bus"), irq("irq"), nmi("nmi"), clk_hz("clk_hz"), clk_en("clk_en"),
      reset("reset"), debug_halt("debug_halt"), reset_req("reset_req"), params_(p), core_(make_config(p)) {
  if (p.index > 1) SC_REPORT_ERROR(this->name(), "Params::index must be 0 or 1");
  core_.publisher().set_source(basename());
  bus.register_b_transport(this, &Watchdog::b_transport);
  bus.register_transport_dbg(this, &Watchdog::transport_dbg);
  core_.on_irq = [this](bool v) { schedule(core_.now(), [this, v] { dt::common::write_if_bound(irq, v); }); };
  core_.on_nmi = [this](bool v) { schedule(core_.now(), [this, v] { dt::common::write_if_bound(nmi, v); }); };
  core_.on_reset_request = [this] {
    if (reset_req.size() == 0) return;
    const Ps t = core_.now();
    schedule(t, [this] { reset_req->write(true); });
    schedule(t + to_ps(params_.pulse_ns * 1e-9), [this] { reset_req->write(false); });
  };
  SC_THREAD(timer_thread);
  SC_THREAD(output_thread);
  SC_THREAD(inputs_thread);
}

void Watchdog::start_of_simulation() {
  dt::common::write_if_bound(irq, false);
  dt::common::write_if_bound(nmi, false);
  dt::common::write_if_bound(reset_req, false);
}

Ps Watchdog::now_ps(const sc_time& delay) {
  const Ps t = to_ps((sc_time_stamp() + delay).to_seconds());
  last_ps_ = std::max(last_ps_, t);
  return last_ps_;
}

void Watchdog::schedule(Ps at, std::function<void()> fn) {
  outq_.emplace(at, std::move(fn));
  out_kick_.notify(SC_ZERO_TIME);
}

void Watchdog::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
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
    const uint32_t old = len == 4 ? 0 : core_.peek(word);
    core_.write(word, (old & ~lane) | (in & lane), now);
  }
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  kick_.notify(SC_ZERO_TIME);
}

unsigned Watchdog::transport_dbg(tlm::tlm_generic_payload& gp) {
  if (!gp.is_read()) return 0;
  const uint64_t addr = gp.get_address();
  const unsigned len = gp.get_data_length();
  unsigned char* p = gp.get_data_ptr();
  unsigned done = 0;
  for (; done < len && addr + done < kWindowSize; ++done) {
    const uint64_t a = addr + done;
    const uint32_t word = static_cast<uint32_t>(a & ~3ull);
    const uint32_t v = core_.has_register(word) ? core_.peek(word) : 0;
    p[done] = static_cast<unsigned char>(v >> ((a & 3) * 8));
  }
  return done;
}

void Watchdog::timer_thread() {
  while (true) {
    const Ps d = core_.next_deadline();
    if (d == kNever) {
      wait(kick_);
    } else {
      const Ps now = to_ps(sc_time_stamp().to_seconds());
      if (d > now) wait(sc_time(static_cast<double>(d - now), SC_PS), kick_);
    }
    core_.advance(now_ps());
  }
}

void Watchdog::output_thread() {
  while (true) {
    if (outq_.empty()) { wait(out_kick_); continue; }
    const Ps t = outq_.begin()->first;
    const Ps now = to_ps(sc_time_stamp().to_seconds());
    if (t > now) { wait(sc_time(static_cast<double>(t - now), SC_PS), out_kick_); continue; }
    auto fn = std::move(outq_.begin()->second);
    outq_.erase(outq_.begin());
    fn();
  }
}

void Watchdog::inputs_thread() {
  auto apply = [this] {
    const Ps now = now_ps();
    if (clk_hz.size() > 0) core_.set_clk_hz(clk_hz->read(), now);
    if (clk_en.size() > 0) core_.set_clock_enabled(clk_en->read(), now);
    if (debug_halt.size() > 0) core_.set_debug_halt(debug_halt->read(), now);
  };
  apply();
  bool rst = reset.size() > 0 && reset->read();
  if (rst) core_.reset(now_ps());
  sc_event_or_list evs;
  bool any = false;
  if (clk_hz.size() > 0) { evs |= clk_hz->value_changed_event(); any = true; }
  for (auto* p : {&clk_en, &debug_halt}) if (p->size() > 0) { evs |= (*p)->value_changed_event(); any = true; }
  if (reset.size() > 0) { evs |= reset->value_changed_event(); any = true; }
  kick_.notify(SC_ZERO_TIME);
  if (!any) return;
  while (true) {
    wait(evs);
    apply();
    if (reset.size() > 0) {
      const bool r = reset->read();
      if (r && !rst) core_.reset(now_ps());
      rst = r;
    }
    kick_.notify(SC_ZERO_TIME);
  }
}

}  // namespace dt::soc::tm4c123::watchdog
