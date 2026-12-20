// SPDX-License-Identifier: Apache-2.0
#include "dt/sensors/tmp100/tmp100_sc.hpp"

#include <stdexcept>

namespace dt::sensors::tmp100 {

using namespace sc_core;
using dt::iface::I2cExtension;
using dt::iface::I2cOp;

Tmp100::Tmp100(sc_module_name name, const Params& p)
    : sc_module(name), i2c("i2c"), temp_in("temp_in"), core_(p.core) {
  core_.publisher().set_source(basename());
  if (p.temp_mode == "static") core_.stimulus().set_static(p.temp_c);
  else if (p.temp_mode == "ramp") core_.stimulus().set_ramp(p.temp_c, p.ramp_c_per_s, 0.0);
  else if (p.temp_mode == "profile") core_.stimulus().set_profile(p.profile);
  else throw std::invalid_argument("tmp100: temp_mode must be static, ramp or profile");
  i2c.register_b_transport(this, &Tmp100::b_transport);
  SC_THREAD(conversion_thread);
}

void Tmp100::end_of_elaboration() {
  if (temp_in.size()) {
    SC_METHOD(temp_in_method);
    sensitive << temp_in->value_changed_event();
    dont_initialize();
  }
}

void Tmp100::temp_in_method() {
  core_.set_temperature(temp_in->read(), now_s());
  core_.publisher().emit(now_s(), "analog_in", {{"temp_c", std::to_string(temp_in->read())}},
                         dt::obs::Level::Trace);
}

// Wakes at the end of every conversion so events and the ALERT state appear on time.
void Tmp100::conversion_thread() {
  for (;;) {
    const double next = core_.next_event_s();
    if (next < 0) {
      wait(kick_);
    } else {
      const double dt = next - now_s();
      if (dt > 0) wait(sc_time(dt, SC_SEC), kick_);
    }
    core_.advance(now_s());
  }
}

void Tmp100::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  auto* e = gp.get_extension<I2cExtension>();
  if (!e) { gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE); return; }
  const double t = (sc_time_stamp() + delay).to_seconds();
  switch (e->op) {
    case I2cOp::Start: e->ack = core_.i2c_start(e->addr, e->read, t, e->scl_hz, e->high_speed); break;
    case I2cOp::Write: e->ack = core_.i2c_write(e->data, t); break;
    case I2cOp::Read: e->data = core_.i2c_read(e->ack, t); break;
    case I2cOp::Stop: core_.i2c_stop(t); break;
  }
  if (gp.get_data_ptr()) *gp.get_data_ptr() = e->data;
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  kick_.notify(SC_ZERO_TIME);   // a config write may have started or stopped conversions
}

}  // namespace dt::sensors::tmp100
