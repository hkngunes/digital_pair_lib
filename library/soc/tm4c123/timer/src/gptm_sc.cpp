// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/timer/gptm_sc.hpp"

#include <algorithm>
#include <cstring>

#include "dt/common/bus.hpp"

namespace dt::soc::tm4c123::timer {

using namespace sc_core;

namespace {
Config make_config(const Params& p) {
  Config c;
  c.index = p.index;
  c.sysclk_hz = p.sysclk_hz;
  c.rtc_clk_hz = p.rtc_clk_hz;
  c.reserved_faults = p.reserved_access == "fault";
  return c;
}
}  // namespace

Gptm::Gptm(sc_module_name name, const Params& p)
    : sc_module(name), bus("bus"), irq_a("irq_a"), irq_b("irq_b"), sysclk_hz("sysclk_hz"),
      rtc_clk_hz("rtc_clk_hz"), clk_en("clk_en"), reset("reset"), debug_halt("debug_halt"),
      ccp_in_a("ccp_in_a"), ccp_in_b("ccp_in_b"), ccp_out_a("ccp_out_a"), ccp_out_b("ccp_out_b"),
      adc_trig_a("adc_trig_a"), adc_trig_b("adc_trig_b"), dma_req_a("dma_req_a"), dma_req_b("dma_req_b"),
      trig_in("trig_in"), trig_out("trig_out"), sync_out("sync_out"), sync_in("sync_in"),
      params_(p), core_(make_config(p)) {
  if (p.index > 11) SC_REPORT_ERROR(this->name(), "Params::index must be 0..11");
  core_.publisher().set_source(basename());
  bus.register_b_transport(this, &Gptm::b_transport);
  bus.register_transport_dbg(this, &Gptm::transport_dbg);

  core_.on_irq = [this](unsigned h, bool v) {
    schedule(core_.now(), [this, h, v] { dt::common::write_if_bound(h ? irq_b : irq_a, v); });
  };
  core_.on_ccp_out = [this](unsigned h, bool v) {
    schedule(core_.now(), [this, h, v] { dt::common::write_if_bound(h ? ccp_out_b : ccp_out_a, v); });
  };
  core_.on_adc_trigger = [this](unsigned h) { pulse(h ? adc_trig_b : adc_trig_a, core_.now()); };
  core_.on_dma_req = [this](unsigned h) { pulse(h ? dma_req_b : dma_req_a, core_.now()); };
  core_.on_daisy_out = [this] { pulse(trig_out, core_.now()); };
  core_.on_sync = [this](uint32_t bits) {
    if (sync_out.size() == 0) return;
    const Ps t = core_.now();
    schedule(t, [this, bits] { sync_out->write(bits); });
    schedule(t + to_ps(1e-9), [this] { sync_out->write(0); });
  };

  SC_THREAD(timer_thread);
  SC_THREAD(output_thread);
  SC_THREAD(inputs_thread);
  sc_spawn([this] { ccp_thread(0); }, sc_gen_unique_name("ccp_a"));
  sc_spawn([this] { ccp_thread(1); }, sc_gen_unique_name("ccp_b"));
  SC_THREAD(trig_thread);
  SC_THREAD(sync_thread);
}

void Gptm::start_of_simulation() {
  dt::common::write_if_bound(irq_a, false);
  dt::common::write_if_bound(irq_b, false);
  dt::common::write_if_bound(ccp_out_a, false);
  dt::common::write_if_bound(ccp_out_b, false);
}

Ps Gptm::now_ps(const sc_time& delay) {
  const Ps t = to_ps((sc_time_stamp() + delay).to_seconds());
  last_ps_ = std::max(last_ps_, t);  // core time never goes backwards
  return last_ps_;
}

void Gptm::schedule(Ps at, std::function<void()> fn) {
  outq_.emplace(at, std::move(fn));
  out_kick_.notify(SC_ZERO_TIME);
}

void Gptm::pulse(dt::common::SignalOutPort& port, Ps at) {
  if (port.size() == 0) return;
  const double w = params_.pulse_ns > 0 ? params_.pulse_ns * 1e-9 : 1e-9;
  dt::common::SignalOutPort* pp = &port;
  schedule(at, [pp] { (*pp)->write(true); });
  schedule(at + to_ps(w), [pp] { (*pp)->write(false); });
}

// ---------------------------------------------------------------------------------
void Gptm::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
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
    gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);  // [T-14]
    return;
  }
  const uint32_t word = static_cast<uint32_t>(addr & ~3ull);
  const unsigned shift = static_cast<unsigned>(addr & 3) * 8;
  const uint32_t lane = len == 4 ? 0xFFFFFFFFu : ((1u << (len * 8)) - 1) << shift;
  if (!core_.has_register(word)) {
    core_.publisher().emit(to_s(now), "reserved_access",
                           {{"offset", std::to_string(word)}, {"write", gp.is_write() ? "1" : "0"}},
                           dt::obs::Level::Warn);
    if (params_.reserved_access == "fault") {
      gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE);
      return;
    }
    if (gp.is_read()) std::memset(p, 0, len);
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
    return;
  }
  if (gp.is_read()) {
    const uint32_t v = core_.read(word, now);
    dt::common::store_le(p, len, (v & lane) >> shift);
  } else if (gp.is_write()) {
    const uint32_t in = static_cast<uint32_t>(dt::common::load_le(p, len)) << shift;
    const uint32_t old = len == 4 ? 0 : core_.peek(word);
    // ICR is write-1-to-clear: sub-word writes must not clear the other lanes
    const uint32_t merged = word == reg::ICR ? (in & lane) : ((old & ~lane) | (in & lane));
    core_.write(word, merged, now);
  }
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  kick();
}

unsigned Gptm::transport_dbg(tlm::tlm_generic_payload& gp) {
  if (!gp.is_read()) return 0;  // debug writes are not supported (side effects)
  const uint64_t addr = gp.get_address();
  const unsigned len = gp.get_data_length();
  unsigned char* p = gp.get_data_ptr();
  unsigned done = 0;
  while (done < len) {
    const uint64_t a = addr + done;
    if (a >= kWindowSize) break;
    const uint32_t word = static_cast<uint32_t>(a & ~3ull);
    const uint32_t v = core_.has_register(word) ? core_.peek(word) : 0;
    p[done] = static_cast<unsigned char>(v >> ((a & 3) * 8));
    ++done;
  }
  return done;
}

// ---------------------------------------------------------------------------------
void Gptm::timer_thread() {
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

void Gptm::output_thread() {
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

void Gptm::inputs_thread() {
  auto apply = [this](bool) {
    const Ps now = now_ps();
    if (sysclk_hz.size() > 0) core_.set_sysclk_hz(sysclk_hz->read(), now);
    if (rtc_clk_hz.size() > 0) core_.set_rtc_clk_hz(rtc_clk_hz->read(), now);
    if (clk_en.size() > 0) core_.set_clock_enabled(clk_en->read(), now);
    if (debug_halt.size() > 0) core_.set_debug_halt(debug_halt->read(), now);
  };
  apply(true);
  bool rst = reset.size() > 0 && reset->read();
  if (rst) core_.reset(now_ps());
  sc_event_or_list evs;
  bool any = false;
  for (auto* p : {&sysclk_hz, &rtc_clk_hz}) if (p->size() > 0) { evs |= (*p)->value_changed_event(); any = true; }
  for (auto* p : {&clk_en, &debug_halt}) if (p->size() > 0) { evs |= (*p)->value_changed_event(); any = true; }
  if (reset.size() > 0) { evs |= reset->value_changed_event(); any = true; }
  kick();
  if (!any) return;
  while (true) {
    wait(evs);
    apply(false);
    if (reset.size() > 0) {
      const bool r = reset->read();
      if (r && !rst) core_.reset(now_ps());  // C3: reset state on the rising edge
      rst = r;
    }
    kick();
  }
}

void Gptm::ccp_thread(unsigned half) {
  auto& port = half ? ccp_in_b : ccp_in_a;
  if (port.size() == 0) return;
  core_.ccp_input(half, port->read(), now_ps());
  while (true) {
    wait(port->value_changed_event());
    core_.ccp_input(half, port->read(), now_ps());
    kick();
  }
}

void Gptm::trig_thread() {
  if (trig_in.size() == 0) return;
  while (true) {
    wait(trig_in->posedge_event());
    core_.daisy_trigger(now_ps());
    kick();
  }
}

void Gptm::sync_thread() {
  if (sync_in.size() == 0 || params_.index == 0) return;  // GPTM0 applies its own bits directly
  while (true) {
    wait(sync_in->value_changed_event());
    const uint32_t v = sync_in->read();
    const unsigned bits = (v >> sync_shift(params_.index)) & 3;
    if (bits) { core_.sync_event(bits, now_ps()); kick(); }
  }
}

}  // namespace dt::soc::tm4c123::timer
