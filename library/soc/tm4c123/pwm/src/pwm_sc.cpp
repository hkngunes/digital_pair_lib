// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/pwm/pwm_sc.hpp"

#include <algorithm>
#include <cstring>

#include "dt/common/bus.hpp"

namespace dt::soc::tm4c123::pwm {

using namespace sc_core;

Pwm::Pwm(sc_module_name name, const Params& p)
    : sc_module(name),
      bus("bus"), irq_gen("irq_gen", kGenerators), irq_fault("irq_fault"), pwm_clk_hz("pwm_clk_hz"),
      clk_en("clk_en"), reset("reset"), pwm("pwm", kOutputs), duty("duty", kOutputs), freq_hz("freq_hz", kOutputs),
      fault_in("fault_in", kFaultInputs), dcmp("dcmp", kDigitalComparators), adc_trig("adc_trig", kGenerators),
      params_(p), core_(Config{p.index, p.pwm_clk_hz, p.output_mode != "summary"}) {
  if (p.index > 1) SC_REPORT_ERROR(this->name(), "Params::index must be 0 or 1");
  if (p.output_mode != "edges" && p.output_mode != "summary")
    SC_REPORT_ERROR(this->name(), "Params::output_mode must be 'edges' or 'summary'");
  summary_mode_ = p.output_mode == "summary";
  core_.publisher().set_source(basename());
  bus.register_b_transport(this, &Pwm::b_transport);
  bus.register_transport_dbg(this, &Pwm::transport_dbg);

  core_.on_pin = [this](unsigned o, bool l, Ps t) {
    if (summary_mode_) return;
    schedule(t, [this, o, l] { dt::common::write_if_bound(pwm[o], l); });
  };
  core_.on_summary = [this](unsigned o, const OutputSummary& s, Ps t) {
    schedule(t, [this, o, s] {
      dt::common::write_if_bound(duty[o], s.duty);
      dt::common::write_if_bound(freq_hz[o], s.freq_hz);
      if (summary_mode_ && (s.duty <= 0.0 || s.duty >= 1.0)) dt::common::write_if_bound(pwm[o], s.duty >= 1.0);
    });
  };
  core_.on_gen_irq = [this](unsigned g, bool l, Ps t) {
    schedule(t, [this, g, l] { dt::common::write_if_bound(irq_gen[g], l); });
  };
  core_.on_fault_irq = [this](bool l, Ps t) { schedule(t, [this, l] { dt::common::write_if_bound(irq_fault, l); }); };
  core_.on_trigger = [this](unsigned g, Ps t) {
    if (adc_trig[g].size() == 0) return;
    const double hz = core_.pwm_clk_hz();
    const Ps width = hz > 0 ? to_ps(1.0 / hz) : 1000;  // one PWM clock
    schedule(t, [this, g] { adc_trig[g]->write(true); });
    schedule(t + width, [this, g] { adc_trig[g]->write(false); });
  };

  SC_THREAD(timer_thread);
  SC_THREAD(output_thread);
  SC_THREAD(inputs_thread);
}

void Pwm::start_of_simulation() {
  // Edge deadlines are only useful if somebody looks at the pins.
  bool any_pin = false;
  for (auto& port : pwm) any_pin |= port.size() > 0;
  core_.set_edge_outputs(!summary_mode_ && any_pin);
  for (unsigned i = 0; i < kOutputs; ++i) {
    dt::common::write_if_bound(pwm[i], core_.pin(i));
    dt::common::write_if_bound(duty[i], core_.summary(i).duty);
    dt::common::write_if_bound(freq_hz[i], core_.summary(i).freq_hz);
  }
  for (unsigned g = 0; g < kGenerators; ++g) {
    dt::common::write_if_bound(irq_gen[g], false);
    dt::common::write_if_bound(adc_trig[g], false);
  }
  dt::common::write_if_bound(irq_fault, false);
}

Ps Pwm::now_ps(const sc_time& delay) {
  const Ps t = to_ps((sc_time_stamp() + delay).to_seconds());
  last_ps_ = std::max(last_ps_, t);  // core time never goes backwards
  return last_ps_;
}

void Pwm::schedule(Ps at, std::function<void()> fn) {
  outq_.emplace(at, std::move(fn));
  out_kick_.notify(SC_ZERO_TIME);
}

void Pwm::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  const uint64_t addr = gp.get_address();
  const unsigned len = gp.get_data_length();
  unsigned char* p = gp.get_data_ptr();
  if (gp.get_byte_enable_ptr()) { gp.set_response_status(tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE); return; }
  if (!(len == 1 || len == 2 || len == 4) || (addr & (len - 1)) || addr >= kWindowSize ||
      gp.get_streaming_width() < len) {
    gp.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE);
    return;
  }
  if (clk_en.size() > 0 && !clk_en->read()) {
    core_.publisher().emit(sc_time_stamp().to_seconds(), "access_clock_gated",
                           {{"offset", std::to_string(addr)}}, dt::obs::Level::Warn);
    gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);  // B5: clock gated
    return;
  }
  const uint32_t word = static_cast<uint32_t>(addr & ~3ull);
  const unsigned shift = static_cast<unsigned>(addr & 3) * 8;
  const uint32_t lane = len == 4 ? 0xFFFFFFFFu : ((1u << (len * 8)) - 1) << shift;
  if (!core_.has_register(word)) {
    if (params_.reserved_access == "fault") { gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return; }
    if (gp.is_read()) std::memset(p, 0, len);
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
    return;
  }
  const Ps t = now_ps(delay);
  if (gp.is_read()) {
    const uint32_t v = core_.read(word, t);
    dt::common::store_le(p, len, (v & lane) >> shift);
  } else if (gp.is_write()) {
    const uint32_t in = static_cast<uint32_t>(dt::common::load_le(p, len)) << shift;
    const uint32_t old = len == 4 ? 0 : core_.peek(word);
    core_.write(word, (old & ~lane) | (in & lane), t);
  }
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  kick();
}

unsigned Pwm::transport_dbg(tlm::tlm_generic_payload& gp) {
  const uint64_t addr = gp.get_address();
  const unsigned len = gp.get_data_length();
  if (!gp.is_read() || addr + len > kWindowSize) { gp.set_response_status(tlm::TLM_COMMAND_ERROR_RESPONSE); return 0; }
  for (unsigned i = 0; i < len; ++i) {
    const uint32_t a = static_cast<uint32_t>(addr + i);
    gp.get_data_ptr()[i] = static_cast<unsigned char>(core_.peek(a & ~3u) >> ((a & 3) * 8));
  }
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  return len;
}

void Pwm::timer_thread() {
  while (true) {
    const Ps d = core_.next_deadline();
    const Ps now = to_ps(sc_time_stamp().to_seconds());
    if (d == kNever) wait(kick_);
    else if (d > now) wait(sc_time(static_cast<double>(d - now), SC_PS), kick_);
    core_.advance(now_ps());
  }
}

void Pwm::output_thread() {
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

void Pwm::inputs_thread() {
  auto sample = [this]() {
    const Ps t = now_ps();
    if (pwm_clk_hz.size() > 0) core_.set_pwm_clk_hz(pwm_clk_hz->read(), t);
    for (unsigned n = 0; n < kFaultInputs; ++n)
      if (fault_in[n].size() > 0) core_.set_fault_input(n, fault_in[n]->read(), t);
    for (unsigned n = 0; n < kDigitalComparators; ++n)
      if (dcmp[n].size() > 0) core_.set_dcmp(n, dcmp[n]->read(), t);
  };
  sample();
  bool rst = reset.size() > 0 && reset->read();
  if (rst) core_.reset(now_ps());
  sc_event_or_list evs;
  bool any = false;
  auto add = [&](auto& port) { if (port.size() > 0) { evs |= port->value_changed_event(); any = true; } };
  add(pwm_clk_hz);
  add(reset);
  for (auto& f : fault_in) add(f);
  for (auto& d : dcmp) add(d);
  if (!any) return;
  while (true) {
    wait(evs);
    if (reset.size() > 0) {
      const bool r = reset->read();
      if (r && !rst) core_.reset(now_ps());
      rst = r;
    }
    sample();
    kick();
  }
}

}  // namespace dt::soc::tm4c123::pwm
