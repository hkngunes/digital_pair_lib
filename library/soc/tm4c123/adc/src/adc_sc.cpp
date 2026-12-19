// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/adc/adc_sc.hpp"

#include <cmath>

namespace dt::soc::tm4c123::adc {

using namespace sc_core;
using dt::common::read_or;
using dt::common::write_if_bound;

Adc::Adc(sc_module_name name, const Params& params)
    : sc_module(name), bus("bus"), ain("ain", kNumAin), die_temp("die_temp"), cs0_clk_hz("cs0_clk_hz"),
      piosc_hz("piosc_hz"), clk_en("clk_en"), rst("rst"), irq("irq", kNumSs), dma_req("dma_req", kNumSs),
      dc_trig("dc_trig", kNumDc), comp_trig("comp_trig", 3), gpio_trig("gpio_trig", 6), timer_trig("timer_trig", 12),
      pwm0_trig("pwm0_trig", 4), pwm1_trig("pwm1_trig", 4), gsync_out("gsync_out"), gsync_in("gsync_in"),
      params_(params), core_(params.core, this->name()) {
  bus.register_b_transport(this, &Adc::b_transport);
  bus.register_transport_dbg(this, &Adc::transport_dbg);
  core_.set_change_callback([this] { kick(); });
  SC_THREAD(inputs_thread);
  SC_THREAD(trigger_thread);
  SC_THREAD(engine_thread);
  SC_METHOD(drive_method);   // one writer per output signal (sc_signal single-driver rule)
  sensitive << changed_ev_ << clear_ev_;
}

// ---- inputs ------------------------------------------------------------------------

void Adc::sync_inputs(double t) {
  const bool r = read_or(rst, false);
  if (r && !rst_prev_) core_.reset(t);
  if (!r && rst_prev_) core_.reset(t);   // leave reset in the reset state (C3)
  rst_prev_ = r;
  in_reset_ = r;
  core_.set_clock_enabled(read_or(clk_en, true), t);
  core_.set_clock_rates(read_or(cs0_clk_hz, params_.core.default_clk_hz), read_or(piosc_hz, params_.core.default_clk_hz), t);
  for (unsigned i = 0; i < kNumAin; ++i)
    if (ain[i].size() > 0) core_.set_ain(i, ain[i]->read(), t);
  if (die_temp.size() > 0) core_.set_temperature(die_temp->read(), t);
}

void Adc::inputs_thread() {
  sc_event_or_list any;
  bool have = false;
  auto add = [&](auto& p) { if (p.size() > 0) { any |= p->value_changed_event(); have = true; } };
  for (auto& p : ain) add(p);
  add(die_temp); add(cs0_clk_hz); add(piosc_hz); add(clk_en); add(rst);
  for (;;) {
    sync_inputs(now_s());
    if (!have) return;
    wait(any);
  }
}

void Adc::trigger_thread() {
  auto add = [&](SigInVec& v, Event src, unsigned module, bool by_index) {
    for (unsigned i = 0; i < v.size(); ++i)
      if (v[i].size() > 0) {
        const Event e = by_index ? static_cast<Event>(static_cast<unsigned>(src) + i) : src;
        trig_.push_back({v[i].operator->(), e, module, v[i]->read()});
      }
  };
  add(comp_trig, Event::Comp0, 0, true);
  add(gpio_trig, Event::External, 0, false);
  add(timer_trig, Event::Timer, 0, false);
  add(pwm0_trig, Event::Pwm0, 0, true);
  add(pwm1_trig, Event::Pwm0, 1, true);
  sc_event_or_list any;
  for (auto& t : trig_) any |= t.sig->value_changed_event();
  if (gsync_in.size() > 0) { any |= gsync_in->value_changed_event(); gsync_prev_ = gsync_in->read(); }
  if (trig_.empty() && gsync_in.size() == 0) return;
  for (;;) {
    wait(any);
    const double t = now_s();
    for (auto& tr : trig_) {
      const bool v = tr.sig->read();
      if (v && !tr.prev && !in_reset_) core_.trigger(tr.src, t, tr.module);   // rising edge
      tr.prev = v;
    }
    if (gsync_in.size() > 0) {
      const bool g = gsync_in->read();
      if (g && !gsync_prev_ && !in_reset_) core_.global_sync(t);
      gsync_prev_ = g;
    }
  }
}

// ---- engine ------------------------------------------------------------------------

void Adc::engine_thread() {
  const double res = sc_get_time_resolution().to_seconds();
  for (;;) {
    const double now = now_s();
    core_.advance(now);
    const double tn = core_.next_event_time();
    if (tn >= kNever) {
      wait(kick_ev_);
    } else {
      // round up to the time resolution so that the wake-up is never before tn
      const double ticks = std::max(1.0, std::ceil((tn - now) / res - 1e-6));
      wait(sc_time(ticks * res, SC_SEC), kick_ev_);
    }
  }
}

// ---- outputs -----------------------------------------------------------------------

void Adc::drive_method() {
  clear_pulses();   // pulses written in an earlier delta end now
  bool pulsed = false;
  for (unsigned s = 0; s < kNumSs; ++s) {
    write_if_bound(irq[s], core_.irq(s));
    if (core_.dma_pulses(s) != dma_seen_[s]) {
      dma_seen_[s] = core_.dma_pulses(s);
      write_if_bound(dma_req[s], true);
      dma_pulse_[s] = pulsed = true;
    }
  }
  for (unsigned d = 0; d < kNumDc; ++d)
    if (core_.dc_trigger_pulses(d) != dc_seen_[d]) {
      dc_seen_[d] = core_.dc_trigger_pulses(d);
      write_if_bound(dc_trig[d], true);
      dc_pulse_[d] = pulsed = true;
    }
  if (core_.gsync_pulses() != gsync_seen_) {
    gsync_seen_ = core_.gsync_pulses();
    write_if_bound(gsync_out, true);
    gsync_pulse_ = pulsed = true;
  }
  if (pulsed) clear_ev_.notify(SC_ZERO_TIME);   // high for one delta (I2)
}

void Adc::clear_pulses() {
  for (unsigned s = 0; s < kNumSs; ++s)
    if (dma_pulse_[s]) { write_if_bound(dma_req[s], false); dma_pulse_[s] = false; }
  for (unsigned d = 0; d < kNumDc; ++d)
    if (dc_pulse_[d]) { write_if_bound(dc_trig[d], false); dc_pulse_[d] = false; }
  if (gsync_pulse_) { write_if_bound(gsync_out, false); gsync_pulse_ = false; }
}

// ---- bus ---------------------------------------------------------------------------

unsigned Adc::access(tlm::tlm_generic_payload& gp, double t_s) {
  const uint64_t addr = gp.get_address();
  const unsigned len = gp.get_data_length();
  unsigned char* p = gp.get_data_ptr();
  if (gp.get_byte_enable_ptr()) { gp.set_response_status(tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE); return 0; }  // B4
  if (!(len == 1 || len == 2 || len == 4) || (addr & (len - 1)) || gp.get_streaming_width() < len) {
    gp.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE); return 0;
  }
  if (addr >= kWindow) { gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return 0; }
  if (in_reset_) { gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE); return 0; }   // [V-9]
  core_.set_clock_enabled(read_or(clk_en, true), t_s);
  const uint32_t word = static_cast<uint32_t>(addr & ~3ull);
  const unsigned shift = static_cast<unsigned>(addr & 3) * 8;
  const uint32_t lane = len == 4 ? 0xFFFFFFFFu : ((1u << (len * 8)) - 1) << shift;
  BusResult r = BusResult::Ok;
  if (gp.is_read()) {
    uint32_t v = 0;
    r = core_.read(word, v, t_s);
    if (r == BusResult::Ok) dt::common::store_le(p, len, (v & lane) >> shift);
  } else if (gp.is_write()) {
    const uint32_t in = static_cast<uint32_t>(dt::common::load_le(p, len)) << shift;
    r = core_.write(word, in, lane, t_s);
  }
  switch (r) {
    case BusResult::Ok: gp.set_response_status(tlm::TLM_OK_RESPONSE); return len;
    case BusResult::Reserved: gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return 0;
    default: gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE); return 0;   // B5 slave error
  }
}

void Adc::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  access(gp, (sc_time_stamp() + delay).to_seconds());
  delay += params_.access_latency;   // B6: no wait()
}

unsigned Adc::transport_dbg(tlm::tlm_generic_payload& gp) {
  if (gp.is_read()) {   // side-effect free (B1): no FIFO pop
    const uint64_t addr = gp.get_address();
    const unsigned len = gp.get_data_length();
    unsigned char* p = gp.get_data_ptr();
    for (unsigned i = 0; i < len; ++i) {
      const uint64_t a = addr + i;
      p[i] = a < kWindow ? static_cast<unsigned char>(core_.peek(static_cast<uint32_t>(a & ~3ull)) >> (8 * (a & 3))) : 0;
    }
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
    return len;
  }
  return access(gp, now_s());
}

}  // namespace dt::soc::tm4c123::adc
