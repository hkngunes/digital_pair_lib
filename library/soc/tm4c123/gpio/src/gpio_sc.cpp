// SPDX-License-Identifier: Apache-2.0
#define SC_INCLUDE_DYNAMIC_PROCESSES  // sc_spawn for the optional reset input
#include "dt/soc/tm4c123/gpio/gpio_sc.hpp"

#include <cstring>

namespace dt::soc::tm4c123::gpio {

using namespace sc_core;
using dt::common::Drive;
using dt::common::NetState;

static Drive to_net(PadDrive d) { return static_cast<Drive>(static_cast<uint8_t>(d)); }      // same order
static PadState from_net(NetState s) { return static_cast<PadState>(static_cast<uint8_t>(s)); }

GpioPort::GpioPort(sc_module_name name, const Params& params)
    : sc_module(name), apb("apb"), ahb("ahb"), pad("pad", 8), din("din", 8), irq("irq"),
      adc_trigger("adc_trigger"), dma_req("dma_req"), clk_en("clk_en"), ahb_sel("ahb_sel"), hbctl("hbctl"), reset("reset"), alt("alt", 8),
      params_(params), core_(params.port, this->name()), driver_id_(8, -1), alt_if_(8) {
  apb.register_b_transport(this, &GpioPort::b_transport, 0);
  ahb.register_b_transport(this, &GpioPort::b_transport, 1);
  apb.register_transport_dbg(this, &GpioPort::transport_dbg, 0);
  ahb.register_transport_dbg(this, &GpioPort::transport_dbg, 1);
  core_.set_change_callback([this] { changed_ev_.notify(SC_ZERO_TIME); });
  SC_METHOD(drive_method);
  sensitive << changed_ev_;
  SC_THREAD(pad_thread);
  SC_THREAD(alt_thread);
}

void GpioPort::bind_alt(unsigned pin, uint8_t pmc, sc_signal_in_if<bool>& level, sc_signal_in_if<bool>* oe) {
  if (pin >= 8 || pmc == 0 || pmc > 15)
    SC_REPORT_ERROR(name(), "bind_alt: pin must be 0..7 and pmc 1..15");
  AltBinding b{pin, pmc, static_cast<int>(alt_if_[pin].size()), -1};
  alt[pin].bind(level);
  alt_if_[pin].push_back(&level);
  if (oe) {
    b.oe_idx = static_cast<int>(alt_if_[pin].size());
    alt[pin].bind(*oe);
    alt_if_[pin].push_back(oe);
  }
  alt_bind_.push_back(b);
}

void GpioPort::end_of_elaboration() {
  for (unsigned p = 0; p < 8; ++p)
    if (pad[p].size() > 0)
      driver_id_[p] = pad[p]->register_driver(std::string(name()) + ".pad" + std::to_string(p));
  if (reset.size() > 0) {
    sc_spawn_options o;
    o.spawn_method();
    o.set_sensitivity(&reset->value_changed_event());
    o.dont_initialize();
    sc_spawn([this] { reset_method(); }, (std::string(basename()) + "_reset_m").c_str(), &o);
  }
}

void GpioPort::reset_method() {
  const bool r = reset->read();
  if (r && !reset_prev_) {
    core_.reset(now_s());
    refresh_inputs();
    changed_ev_.notify(SC_ZERO_TIME);   // reset() clears the drives without a change callback
  }
  reset_prev_ = r;
}

void GpioPort::refresh_inputs() {
  for (unsigned p = 0; p < 8; ++p)
    if (pad[p].size() > 0) core_.set_pad(p, from_net(pad[p]->state()), now_s());
  for (const AltBinding& b : alt_bind_) {
    const bool lvl = alt_if_[b.pin][b.level_idx]->read();
    const bool en = b.oe_idx < 0 || alt_if_[b.pin][b.oe_idx]->read();
    core_.set_alt_output(b.pin, b.pmc, en ? (lvl ? PadDrive::High : PadDrive::Low) : PadDrive::HiZ, now_s());
  }
}

void GpioPort::drive_method() {
  const double t = now_s();
  for (unsigned p = 0; p < 8; ++p) {
    if (driver_id_[p] >= 0) {
      pad[p]->drive(driver_id_[p], to_net(core_.drive(p)));
    } else {
      core_.set_pad(p, resolve(core_.drive(p), PadDrive::HiZ), t);  // no board net: pin sees only itself
    }
    dt::common::write_if_bound(din[p], ((core_.digital_input() >> p) & 1u) != 0);
  }
  dt::common::write_if_bound(irq, core_.irq());
  dt::common::write_if_bound(adc_trigger, core_.adc_trigger());
  dt::common::write_if_bound(dma_req, core_.dma_request());
}

void GpioPort::pad_thread() {
  sc_event_or_list any;
  bool have = false;
  for (unsigned p = 0; p < 8; ++p)
    if (pad[p].size() > 0) { any |= pad[p]->value_changed_event(); have = true; }
  if (!have) return;
  for (;;) {
    for (unsigned p = 0; p < 8; ++p)
      if (pad[p].size() > 0) core_.set_pad(p, from_net(pad[p]->state()), now_s());
    wait(any);
  }
}

void GpioPort::alt_thread() {
  if (alt_bind_.empty()) return;
  sc_event_or_list any;
  for (auto& v : alt_if_)
    for (auto* i : v) any |= i->value_changed_event();
  for (;;) {
    for (const AltBinding& b : alt_bind_) {
      const bool lvl = alt_if_[b.pin][b.level_idx]->read();
      const bool en = b.oe_idx < 0 || alt_if_[b.pin][b.oe_idx]->read();
      core_.set_alt_output(b.pin, b.pmc, en ? (lvl ? PadDrive::High : PadDrive::Low) : PadDrive::HiZ, now_s());
    }
    wait(any);
  }
}

unsigned GpioPort::access(Aperture ap, tlm::tlm_generic_payload& gp, double t_s) {
  const uint64_t addr = gp.get_address();
  const unsigned len = gp.get_data_length();
  unsigned char* p = gp.get_data_ptr();
  if (gp.get_byte_enable_ptr()) { gp.set_response_status(tlm::TLM_BYTE_ENABLE_ERROR_RESPONSE); return 0; }  // B4
  if (!(len == 1 || len == 2 || len == 4) || (addr & (len - 1)) || gp.get_streaming_width() < len) {
    gp.set_response_status(tlm::TLM_BURST_ERROR_RESPONSE); return 0;
  }
  if (addr >= kWindow) { gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return 0; }  // B2: offsets
  core_.set_clock_enabled(dt::common::read_or(clk_en, true));
  bool ahb_on = dt::common::read_or(ahb_sel, false);
  if (hbctl.size() > 0) ahb_on = (hbctl->read() >> (core_.config().port - 'A')) & 1u;
  core_.set_ahb_selected(ahb_on);
  const uint32_t word = static_cast<uint32_t>(addr & ~3ull);
  const unsigned shift = static_cast<unsigned>(addr & 3) * 8;
  const uint32_t lane = len == 4 ? 0xFFFFFFFFu : ((1u << (len * 8)) - 1) << shift;
  BusResult r = BusResult::Ok;
  if (gp.is_read()) {
    uint32_t v = 0;
    r = core_.read(word, v, t_s, ap);
    if (r == BusResult::Ok) dt::common::store_le(p, len, (v & lane) >> shift);
  } else if (gp.is_write()) {
    const uint32_t in = static_cast<uint32_t>(dt::common::load_le(p, len)) << shift;
    r = core_.write(word, in, lane, t_s, ap);
  }
  switch (r) {
    case BusResult::Ok: gp.set_response_status(tlm::TLM_OK_RESPONSE); return len;
    case BusResult::Reserved: gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE); return 0;
    default: gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE); return 0;  // B5 slave error
  }
}

void GpioPort::b_transport(int id, tlm::tlm_generic_payload& gp, sc_time& delay) {
  access(id == 0 ? Aperture::Apb : Aperture::Ahb, gp, (sc_time_stamp() + delay).to_seconds());
  delay += params_.access_latency;  // B6: no wait()
}

unsigned GpioPort::transport_dbg(int, tlm::tlm_generic_payload& gp) {
  if (gp.is_read()) {  // side-effect free (B1)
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
  return access(Aperture::Debug, gp, now_s());
}

}  // namespace dt::soc::tm4c123::gpio
