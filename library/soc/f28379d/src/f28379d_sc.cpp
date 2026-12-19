// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/f28379d/f28379d_sc.hpp"

#include "dt/common/bus.hpp"

namespace dt::soc::f28379d {

using namespace sc_core;

static dt::serial::SerialFrame to_serial(const SciFrame& f) {
  dt::serial::SerialFrame s;
  s.data = f.data;
  s.data_bits = f.data_bits;
  s.has_parity = f.parity_en;
  if (f.parity_en) s.parity_bit = dt::serial::parity_for(f.data, f.data_bits, f.parity_even ? 'E' : 'O');
  s.stop_bits = f.stop_bits;
  s.stop_ok = f.stop_ok;
  s.is_break = f.is_break;
  s.bit_time_s = f.bit_time_s;
  s.break_s = f.is_break ? f.bit_time_s * 13 : 0.0;
  return s;
}

F28379D::F28379D(sc_module_name name, const DeviceConfig& cfg, const sc_time& quantum)
    : sc_module(name), emif1("emif1"), emif2("emif2"), quantum_(quantum), pub_(std::string(this->name())) {
  dev_ = std::make_unique<Device>(cfg);
  dev_->set_event_sink([this](const dt::obs::Event& e) {
    if (e.type == "insn") pub_.emit(e.time_s, e.type, e.data, dt::obs::Level::Trace);
    else pub_.emit(e.time_s, e.type, e.data, e.type == "sci_tx" || e.type == "gpio_out" ? dt::obs::Level::Debug : dt::obs::Level::Info);
  });
  for (int i = 0; i < 4; ++i) sci_rx[i].register_b_transport(this, &F28379D::sci_rx_b_transport, i);
  dev_->on_sci_tx = [this](unsigned i, const SciFrame& f) {
    if (sci_tx[i].size() == 0) return;
    dt::serial::SerialFrameExtension ext;
    ext.frame = to_serial(f);
    tlm::tlm_generic_payload gp;
    unsigned char b[2] = {uint8_t(f.data), uint8_t(f.data >> 8)};
    dt::common::make_access(gp, tlm::TLM_WRITE_COMMAND, 0, b, 1);
    gp.set_extension(&ext);
    sc_time d = offset();
    sci_tx[i]->b_transport(gp, d);
    gp.clear_extension(&ext);
  };
  dev_->emif1 = [this](uint32_t a, uint16_t& v, bool w) { return emif_access(emif1, a, v, w); };
  dev_->emif2 = [this](uint32_t a, uint16_t& v, bool w) { return emif_access(emif2, a, v, w); };
  SC_THREAD(run);
}

sc_time F28379D::offset() const {
  const double ahead = dev_->now_s() - sc_time_stamp().to_seconds();
  return ahead > 0 ? sc_time(ahead, SC_SEC) : SC_ZERO_TIME;
}

bool F28379D::emif_access(tlm_utils::simple_initiator_socket_optional<F28379D>& s, uint32_t waddr, uint16_t& v,
                          bool write) {
  if (s.size() == 0) {
    if (!write) v = 0xFFFF;
    return true;   // nothing connected: open bus, the device reports it once
  }
  unsigned char b[2] = {uint8_t(v), uint8_t(v >> 8)};
  tlm::tlm_generic_payload gp;
  dt::common::make_access(gp, write ? tlm::TLM_WRITE_COMMAND : tlm::TLM_READ_COMMAND, uint64_t(waddr) * 2, b, 2);
  dt::common::BusAttr attr;
  attr.master_id = 0;
  gp.set_extension(&attr);
  sc_time d = offset();
  s->b_transport(gp, d);
  gp.clear_extension(&attr);
  if (!write) v = uint16_t(b[0] | (b[1] << 8));
  return gp.get_response_status() == tlm::TLM_OK_RESPONSE;
}

void F28379D::sci_rx_b_transport(int id, tlm::tlm_generic_payload& gp, sc_time& delay) {
  auto* ext = gp.get_extension<dt::serial::SerialFrameExtension>();
  SciFrame f;
  if (ext) {
    const auto& s = ext->frame;
    f.data = s.data;
    f.data_bits = s.data_bits;
    f.parity_en = s.has_parity;
    f.stop_bits = s.stop_bits;
    f.stop_ok = s.stop_ok;
    f.is_break = s.is_break;
    f.bit_time_s = s.bit_time_s;
    if (s.has_parity) {   // the receiver checks parity with its own setting
      const bool even_ok = dt::serial::parity_for(s.data, s.data_bits, 'E') == s.parity_bit;
      f.parity_even = even_ok;
      f.parity_ok = true;
    }
  } else if (gp.get_data_length() > 0) {
    f.data = gp.get_data_ptr()[0];
  }
  dev_->sci_receive(unsigned(id), f);
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  (void)delay;
}

void F28379D::run() {
  powered_ = dev_->power_on(&power_err_);
  if (!powered_) pub_.emit(0.0, "power_on_failed", {{"error", power_err_}}, dt::obs::Level::Error);
  const uint64_t q = uint64_t(quantum_.to_seconds() * double(kPsPerS));
  for (;;) {
    const uint64_t target = uint64_t(sc_time_stamp().to_seconds() * double(kPsPerS)) + q;
    if (dev_->now_ps() < target) dev_->run_for(target - dev_->now_ps());
    wait(quantum_);
  }
}

}  // namespace dt::soc::f28379d
