// SPDX-License-Identifier: Apache-2.0
#include "dt/memory/mt25ql256/mt25ql256_sc.hpp"

#include <cstring>
#include <stdexcept>

namespace dt::memory::mt25ql256 {

using namespace sc_core;
using dt::iface::SpiFrameExtension;
using dt::iface::SpiLanesExtension;
using dt::iface::SpiLinkExtension;

Mt25ql256::Mt25ql256(sc_module_name name, const Params& p)
    : sc_module(name), spi("spi"), mem("mem"), reset_n("reset_n"), wp_n("wp_n"), hold_n("hold_n"),
      params_(p), core_(p.core) {
  core_.publisher().set_source(basename());
  if (!p.state_file.empty() && core_.load_state(p.state_file)) {
    // persistent state from an earlier run
  } else if (!p.image_file.empty()) {
    core_.load_image(p.image_file, p.image_offset);
  }
  spi.register_b_transport(this, &Mt25ql256::b_transport);
  mem.register_b_transport(this, &Mt25ql256::mem_b_transport);
  mem.register_transport_dbg(this, &Mt25ql256::mem_dbg);
  SC_THREAD(op_thread);
}

void Mt25ql256::end_of_elaboration() {
  if (reset_n.size() || wp_n.size() || hold_n.size()) {
    SC_METHOD(pins_method);
    if (reset_n.size()) sensitive << reset_n->value_changed_event();
    if (wp_n.size()) sensitive << wp_n->value_changed_event();
    if (hold_n.size()) sensitive << hold_n->value_changed_event();
  }
}

void Mt25ql256::end_of_simulation() {
  if (!params_.state_file.empty()) core_.save_state(params_.state_file);
}

void Mt25ql256::pins_method() {
  const double t = now_s();
  if (wp_n.size()) core_.set_wp_n(wp_n->read());
  if (hold_n.size()) core_.set_hold_n(hold_n->read(), t);
  if (reset_n.size()) core_.set_reset_n(reset_n->read(), t);
  kick_.notify();
}

// Wakes when an operation ends, a suspend takes effect or deep power-down changes, so the
// completion events carry the right time even when nobody polls.
void Mt25ql256::op_thread() {
  for (;;) {
    const double next = core_.next_event_s();
    if (next < 0.0) {
      wait(kick_);
    } else {
      const double dt = next - now_s();
      if (dt > 0.0) wait(sc_time(dt, SC_SEC), kick_);
    }
    core_.advance(now_s());
  }
}

// Rules SP1..SP6 (spi_link.hpp) and QS1..QS6 (spi_lanes.hpp). Following SP3, the call comes at
// the end of the shifted bits; like the AS5048A the model takes now + delay as the start of
// this part and adds its duration to delay when SCLK is known.
void Mt25ql256::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  auto* fe = gp.get_extension<SpiFrameExtension>();
  auto* le = gp.get_extension<SpiLinkExtension>();
  auto* qe = gp.get_extension<SpiLanesExtension>();
  unsigned char* data = gp.get_data_ptr();
  const unsigned len = gp.get_data_length();
  const unsigned bits = (fe && fe->bits) ? fe->bits : len * 8;
  if ((bits + 7) / 8 > len || (bits && data == nullptr)) {
    gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
    return;
  }
  const bool cs_begin = le ? le->cs_begin : true;
  const bool cs_end = le ? le->cs_end : true;
  const unsigned lanes = qe ? qe->lanes : 1;
  const bool dtr = qe ? qe->dtr : false;
  const double sclk = fe ? fe->sclk_hz : 0.0;
  if (le && le->lsb_first)
    core_.publisher().emit(now_s(), "lsb_first_ignored", {}, dt::obs::Level::Warn);

  const double t0 = (sc_time_stamp() + delay).to_seconds();
  if (cs_begin) {
    if (core_.selected()) core_.deselect(t0);  // missing cs_end: close the previous frame
    core_.select(t0);
  }
  if (bits) core_.shift(data, bits, lanes, dtr, sclk, t0);
  if (sclk > 0.0 && bits) delay += sc_time(bits / (lanes * (dtr ? 2.0 : 1.0)) / sclk, SC_SEC);
  if (cs_end) core_.deselect((sc_time_stamp() + delay).to_seconds());
  kick_.notify();
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
}

// ---- back door --------------------------------------------------------------------------
void Mt25ql256::mem_b_transport(tlm::tlm_generic_payload& gp, sc_time&) {
  if (gp.get_command() == tlm::TLM_WRITE_COMMAND) {
    gp.set_response_status(tlm::TLM_COMMAND_ERROR_RESPONSE);  // writes only through transport_dbg
    return;
  }
  const unsigned n = mem_dbg(gp);
  if (n != gp.get_data_length()) gp.set_response_status(tlm::TLM_ADDRESS_ERROR_RESPONSE);
}

unsigned int Mt25ql256::mem_dbg(tlm::tlm_generic_payload& gp) {
  const uint64_t a = gp.get_address();
  const unsigned len = gp.get_data_length();
  if (a >= kSizeBytes) return 0;
  const unsigned n = static_cast<unsigned>(std::min<uint64_t>(len, kSizeBytes - a));
  if (gp.get_command() == tlm::TLM_WRITE_COMMAND) {
    core_.poke(static_cast<uint32_t>(a), gp.get_data_ptr(), n);
  } else if (gp.get_command() == tlm::TLM_READ_COMMAND) {
    std::memcpy(gp.get_data_ptr(), core_.array().data() + a, n);
  }
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  return n;
}

}  // namespace dt::memory::mt25ql256
