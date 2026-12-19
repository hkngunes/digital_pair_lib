// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/can/can_sc.hpp"

#include <algorithm>
#include <cstring>

#include "dt/common/bus.hpp"

namespace dt::soc::tm4c123::can {

using namespace sc_core;
using dt::can::CanFrameExtension;

namespace {
Config make_config(const Params& p) {
  Config c;
  c.index = p.index;
  c.sysclk_hz = p.sysclk_hz;
  c.bitrate_tolerance = p.bitrate_tolerance;
  return c;
}
}  // namespace

Can::Can(sc_module_name name, const Params& p)
    : sc_module(name), bus("bus"), irq("irq"), sysclk_hz("sysclk_hz"), clk_en("clk_en"), reset("reset"),
      can_tx("can_tx"), can_rx("can_rx"), params_(p), core_(make_config(p)) {
  if (p.index > 1) SC_REPORT_ERROR(this->name(), "Params::index must be 0 or 1");
  core_.publisher().set_source(basename());
  bus.register_b_transport(this, &Can::b_transport);
  bus.register_transport_dbg(this, &Can::transport_dbg);
  can_rx.register_b_transport(this, &Can::rx_b_transport);

  core_.on_irq = [this](bool v) { schedule(last_ps_, [this, v] { dt::common::write_if_bound(irq, v); }); };
  core_.on_offer = [this](bool has, const CanFrame& f, bool passive, Ps at) {
    CanFrameExtension e;
    e.op = has ? CanFrameExtension::Op::Offer : CanFrameExtension::Op::Withdraw;
    e.frame = f; e.at_ps = at; e.error_passive = passive;
    send_link(e);
  };
  SC_THREAD(timer_thread);
  SC_THREAD(output_thread);
  SC_THREAD(inputs_thread);
}

void Can::start_of_simulation() { dt::common::write_if_bound(irq, false); }

Ps Can::now_ps(const sc_time& delay) {
  const Ps t = to_ps((sc_time_stamp() + delay).to_seconds());
  last_ps_ = std::max(last_ps_, t);
  return last_ps_;
}

void Can::schedule(Ps at, std::function<void()> fn) {
  outq_.emplace(at, std::move(fn));
  out_kick_.notify(SC_ZERO_TIME);
}

void Can::send_link(CanFrameExtension& ext) {
  if (can_tx.size() == 0) return;  // not connected to a bus: frames never leave
  tlm::tlm_generic_payload gp;
  uint8_t dummy[8] = {};
  dt::common::make_access(gp, tlm::TLM_WRITE_COMMAND, 0, dummy, 8);
  gp.set_extension(&ext);
  sc_time d = SC_ZERO_TIME;
  can_tx->b_transport(gp, d);
  gp.clear_extension(&ext);
}

void Can::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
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

unsigned Can::transport_dbg(tlm::tlm_generic_payload& gp) {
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

void Can::rx_b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  auto* e = gp.get_extension<CanFrameExtension>();
  if (!e) { gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE); return; }
  const Ps t = now_ps(delay);
  switch (e->op) {
    case CanFrameExtension::Op::Query: e->reply = core_.query(e->frame, t); break;
    case CanFrameExtension::Op::FrameStart: core_.frame_start(e->frame, e->own, e->lost, t); break;
    case CanFrameExtension::Op::FrameEnd: core_.frame_end(e->frame, e->outcome, e->own, t); break;
    default: gp.set_response_status(tlm::TLM_COMMAND_ERROR_RESPONSE); return;
  }
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  kick();
}

void Can::timer_thread() {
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

void Can::output_thread() {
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

void Can::inputs_thread() {
  if (sysclk_hz.size() > 0) core_.set_sysclk_hz(sysclk_hz->read(), now_ps());
  bool rst = reset.size() > 0 && reset->read();
  if (rst) core_.reset(now_ps());
  sc_event_or_list evs;
  bool any = false;
  if (sysclk_hz.size() > 0) { evs |= sysclk_hz->value_changed_event(); any = true; }
  if (reset.size() > 0) { evs |= reset->value_changed_event(); any = true; }
  if (!any) return;
  while (true) {
    wait(evs);
    if (sysclk_hz.size() > 0) core_.set_sysclk_hz(sysclk_hz->read(), now_ps());
    if (reset.size() > 0) {
      const bool r = reset->read();
      if (r && !rst) core_.reset(now_ps());
      rst = r;
    }
    kick();
  }
}

}  // namespace dt::soc::tm4c123::can
