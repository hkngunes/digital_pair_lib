// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/usb/usb_sc.hpp"

#include <cstring>

#include "dt/common/bus.hpp"

namespace dt::soc::tm4c123::usb {

using namespace sc_core;
using dt::usb::UsbTxnExtension;

Usb::Usb(sc_module_name name, const Params& p)
    : sc_module(name), bus("bus"), irq("irq"), clk_en("clk_en"), reset("reset"), usbclk_hz("usbclk_hz"),
      vbus("vbus"), usb("usb"), attach("attach"), remote_wakeup("remote_wakeup"), params_(p) {
  core_.publisher().set_source(basename());
  bus.register_b_transport(this, &Usb::b_transport);
  bus.register_transport_dbg(this, &Usb::transport_dbg);
  usb.register_b_transport(this, &Usb::usb_b_transport);
  // Core outputs go through internal signals (delta-cycle delivery, any calling process).
  core_.on_irq = [this](bool v) { irq_q_.write(v); };
  core_.on_attach = [this](bool v) { attach_q_.write(v); };
  core_.on_remote_wakeup = [this](bool v) { wake_q_.write(v); };
  SC_METHOD(out_method);
  sensitive << irq_q_ << attach_q_ << wake_q_;
  dont_initialize();
  SC_THREAD(inputs_thread);
}

void Usb::start_of_simulation() {
  dt::common::write_if_bound(irq, false);
  dt::common::write_if_bound(attach, false);
  dt::common::write_if_bound(remote_wakeup, false);
}

void Usb::out_method() {
  dt::common::write_if_bound(irq, irq_q_.read());
  dt::common::write_if_bound(attach, attach_q_.read());
  dt::common::write_if_bound(remote_wakeup, wake_q_.read());
}

Ps Usb::now_ps(const sc_time& delay) {
  const double s = (sc_time_stamp() + delay).to_seconds();
  return static_cast<Ps>(s * 1e12 + 0.5);
}

void Usb::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  const uint64_t addr = gp.get_address();
  const unsigned len = gp.get_data_length();
  unsigned char* p = gp.get_data_ptr();
  if (gp.get_byte_enable_ptr()) { gp.set_response_status(tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE); return; }
  if (!(len == 1 || len == 2 || len == 4) || (addr & (len - 1)) || addr + len > kWindowSize ||
      gp.get_streaming_width() < len) {
    gp.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE);
    return;
  }
  if (clk_en.size() > 0 && !clk_en->read()) {
    core_.publisher().emit(sc_time_stamp().to_seconds(), "access_clock_gated", {{"offset", std::to_string(addr)}},
                           dt::obs::Level::Warn);
    gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
    return;
  }
  const uint32_t off = static_cast<uint32_t>(addr);
  if (!core_.has_register(off)) {
    if (params_.reserved_access == "fault") { gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return; }
    if (gp.is_read()) std::memset(p, 0, len);
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
    return;
  }
  const Ps t = now_ps(delay);
  if (gp.is_read()) dt::common::store_le(p, len, core_.read(off, len, t));
  else if (gp.is_write()) core_.write(off, len, static_cast<uint32_t>(dt::common::load_le(p, len)), t);
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
}

unsigned Usb::transport_dbg(tlm::tlm_generic_payload& gp) {
  const uint64_t addr = gp.get_address();
  const unsigned len = gp.get_data_length();
  if (!gp.is_read() || addr + len > kWindowSize) { gp.set_response_status(tlm::TLM_COMMAND_ERROR_RESPONSE); return 0; }
  for (unsigned i = 0; i < len; ++i)
    gp.get_data_ptr()[i] = static_cast<unsigned char>(core_.peek(static_cast<uint32_t>(addr + i), 1));
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  return len;
}

void Usb::usb_b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  auto* e = gp.get_extension<UsbTxnExtension>();
  if (!e) { gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE); return; }
  if (e->is_event) core_.bus_event(e->event, e->frame, now_ps(delay));
  else core_.transaction(e->txn, now_ps(delay));
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
}

void Usb::inputs_thread() {
  auto sample = [this] {
    if (vbus.size() > 0) core_.set_vbus(vbus->read(), now_ps());
    if (usbclk_hz.size() > 0) core_.set_clock_ok(usbclk_hz->read() > 0, now_ps());
  };
  sample();
  bool rst = reset.size() > 0 && reset->read();
  if (rst) core_.reset(now_ps());
  sc_event_or_list evs;
  bool any = false;
  if (vbus.size() > 0) { evs |= vbus->value_changed_event(); any = true; }
  if (usbclk_hz.size() > 0) { evs |= usbclk_hz->value_changed_event(); any = true; }
  if (reset.size() > 0) { evs |= reset->value_changed_event(); any = true; }
  if (!any) return;
  while (true) {
    wait(evs);
    sample();
    if (reset.size() > 0) {
      const bool r = reset->read();
      if (r && !rst) core_.reset(now_ps());
      rst = r;
    }
  }
}

}  // namespace dt::soc::tm4c123::usb
