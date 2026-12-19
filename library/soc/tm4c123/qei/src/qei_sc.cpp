// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/qei/qei_sc.hpp"

#include <algorithm>
#include <cstring>

#include "dt/common/bus.hpp"

namespace dt::soc::tm4c123::qei {

using namespace sc_core;

Qei::Qei(sc_module_name name, const Params& p)
    : sc_module(name), bus("bus"), irq("irq"), sysclk_hz("sysclk_hz"), clk_en("clk_en"), reset("reset"),
      pha("pha"), phb("phb"), idx("idx"), params_(p), core_(Config{p.index, p.sysclk_hz}) {
  if (p.index > 1) SC_REPORT_ERROR(this->name(), "Params::index must be 0 or 1");
  core_.publisher().set_source(basename());
  bus.register_b_transport(this, &Qei::b_transport);
  bus.register_transport_dbg(this, &Qei::transport_dbg);
  // The core is only advanced at the current simulation time (or the LT annotated time of
  // a bus access), so the IRQ level can be written at once via a method.
  core_.on_irq = [this](bool l) { irq_level_ = l; irq_ev_.notify(SC_ZERO_TIME); };
  SC_THREAD(timer_thread);
  SC_THREAD(inputs_thread);
  SC_METHOD(irq_method);
  sensitive << irq_ev_;
  dont_initialize();
}

void Qei::start_of_simulation() { dt::common::write_if_bound(irq, false); }

void Qei::irq_method() { dt::common::write_if_bound(irq, irq_level_); }

Ps Qei::now_ps(const sc_time& delay) {
  const Ps t = to_ps((sc_time_stamp() + delay).to_seconds());
  last_ps_ = std::max(last_ps_, t);
  return last_ps_;
}

void Qei::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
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
    gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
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
    dt::common::store_le(p, len, (core_.read(word, t) & lane) >> shift);
  } else if (gp.is_write()) {
    const uint32_t in = static_cast<uint32_t>(dt::common::load_le(p, len)) << shift;
    const uint32_t old = len == 4 ? 0 : core_.peek(word);
    core_.write(word, (old & ~lane) | (in & lane), t);
  }
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  kick_.notify(SC_ZERO_TIME);
}

unsigned Qei::transport_dbg(tlm::tlm_generic_payload& gp) {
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

void Qei::timer_thread() {
  while (true) {
    const Ps d = core_.next_deadline();
    const Ps now = to_ps(sc_time_stamp().to_seconds());
    if (d == kNever) wait(kick_);
    else if (d > now) wait(sc_time(static_cast<double>(d - now), SC_PS), kick_);
    core_.advance(now_ps());
  }
}

void Qei::inputs_thread() {
  auto rd = [](dt::common::SignalInPort& p) { return p.size() > 0 && p->read(); };
  auto sample = [&] {
    const Ps t = now_ps();
    if (sysclk_hz.size() > 0) core_.set_sysclk_hz(sysclk_hz->read(), t);
    core_.set_inputs(rd(pha), rd(phb), rd(idx), t);
  };
  sample();
  bool rst = reset.size() > 0 && reset->read();
  if (rst) core_.reset(now_ps());
  sc_event_or_list evs;
  bool any = false;
  auto add = [&](auto& port) { if (port.size() > 0) { evs |= port->value_changed_event(); any = true; } };
  add(sysclk_hz); add(reset); add(pha); add(phb); add(idx);
  if (!any) return;
  while (true) {
    wait(evs);
    if (reset.size() > 0) {
      const bool r = reset->read();
      if (r && !rst) core_.reset(now_ps());
      rst = r;
    }
    sample();
    kick_.notify(SC_ZERO_TIME);
  }
}

}  // namespace dt::soc::tm4c123::qei
