// SPDX-License-Identifier: Apache-2.0
// On-Chip Flash IP front ends (UFM UG 683180): data interface + CSR. The flash array and the
// controller state live in the device (FlashCtrl), so contents survive reconfiguration.
#include "dt/fpga/max10/blocks.hpp"

#include <stdexcept>

namespace dt::fpga::max10 {

using namespace sc_core;

IpMax10OnchipFlash::IpMax10OnchipFlash(sc_module_name n, const Params& p)
    : IpBlock(n), socket("socket"),
      window_(p_u64(p, "__ufm_bytes", p_u64(p, "size_bytes", 0))),
      read_latency_(p_f64(p, "latency_ns", 0.0), SC_NS) {
  if (window_ == 0)
    throw std::invalid_argument("ip_max10_onchip_flash: no user flash (place it in a Max10Fpga whose part and "
                                "config_mode give user flash)");
  socket.register_b_transport(this, &IpMax10OnchipFlash::b_transport);
  socket.register_transport_dbg(this, &IpMax10OnchipFlash::transport_dbg);
}

void IpMax10OnchipFlash::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  const uint64_t a = gp.get_address();
  const unsigned len = gp.get_data_length();
  if (!dev_) { gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE); return; }
  if (len == 0 || gp.get_streaming_width() < len) { gp.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE); return; }
  if (a + len > window_) { gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return; }
  const double now = (sc_time_stamp() + delay).to_seconds();
  double t = 0;
  if (gp.is_read()) t = dev_->flash().read(a, gp.get_data_ptr(), len, now);
  else if (gp.is_write())
    t = dev_->flash().program(a, gp.get_data_ptr(), gp.get_byte_enable_ptr(), gp.get_byte_enable_length(), len, now);
  delay += sc_time(t, SC_SEC) + read_latency_;
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
}

unsigned IpMax10OnchipFlash::transport_dbg(tlm::tlm_generic_payload& gp) {
  const uint64_t a = gp.get_address();
  const unsigned len = gp.get_data_length();
  if (!dev_ || a + len > window_) return 0;
  auto& mem = dev_->flash().memory();
  if (gp.is_read()) dev_->flash().peek(a, gp.get_data_ptr(), len);
  else if (gp.is_write())   // loader/debugger: store bytes as given (no erase/program rules)
    for (unsigned i = 0; i < len; ++i) mem[a + i] = gp.get_data_ptr()[i];
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  return len;
}

IpMax10OnchipFlashCsr::IpMax10OnchipFlashCsr(sc_module_name n, const Params& p)
    : RegBlock32(n, 0x8, p_f64(p, "latency_ns", 0.0)) {}

double IpMax10OnchipFlashCsr::extra_delay_s(bool, uint32_t) { return 0.0; }

bool IpMax10OnchipFlashCsr::reg_read(uint32_t off, uint32_t& v, bool) {
  if (off == 0x0) v = dev_->flash().status(now_s());
  else if (off == 0x4) v = dev_->flash().control();
  else return false;
  return true;
}

bool IpMax10OnchipFlashCsr::reg_write(uint32_t off, uint32_t v, uint8_t be) {
  if (off == 0x0) return true;                         // status is read-only
  if (off != 0x4) return false;
  // Collect byte lanes; the control register takes effect when its top byte is written
  // (a 32-bit write, or the second half of two 16-bit EMIF writes). M-15.
  for (unsigned l = 0; l < 4; ++l)
    if (be & (1u << l)) pending_ = (pending_ & ~(0xFFu << (8 * l))) | (v & (0xFFu << (8 * l)));
  pending_be_ |= be;
  if (be & 0x8u) {
    if (pending_be_ != 0xF)   // lanes not written in this sequence keep the current control value
      for (unsigned l = 0; l < 4; ++l)
        if (!(pending_be_ & (1u << l)))
          pending_ = (pending_ & ~(0xFFu << (8 * l))) | (dev_->flash().control() & (0xFFu << (8 * l)));
    dev_->flash().write_control(pending_, now_s());
    if (dev_->publisher().enabled(dt::obs::Level::Debug))
      dev_->publisher().emit(now_s(), "ufm_control", {{"value", std::to_string(pending_)}}, dt::obs::Level::Debug);
    pending_ = 0xFFFFFFFFu;
    pending_be_ = 0;
  }
  return true;
}

}  // namespace dt::fpga::max10
