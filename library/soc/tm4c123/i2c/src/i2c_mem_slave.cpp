// SPDX-License-Identifier: Apache-2.0
#include "dt/i2c/i2c_mem_slave.hpp"

namespace dt::i2c {

using namespace sc_core;
using dt::iface::I2cExtension;
using dt::iface::I2cOp;

I2cMemSlave::I2cMemSlave(sc_module_name name, const Params& p)
    : sc_module(name), i2c("i2c"), params_(p), mem_(p.size ? p.size : 1, 0xFF) {
  pub_.set_source(basename());
  i2c.register_b_transport(this, &I2cMemSlave::b_transport);
}

void I2cMemSlave::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  auto* e = gp.get_extension<I2cExtension>();
  if (!e) { gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE); return; }
  const double t = (sc_time_stamp() + delay).to_seconds();
  const auto stretch = [&] {
    if (params_.stretch_s <= 0) return;
    if (e->stretch_limit_s > 0 && params_.stretch_s > e->stretch_limit_s) {
      wait(sc_time(e->stretch_limit_s, SC_SEC));
      e->timed_out = true;
      active_ = false;
      return;
    }
    wait(sc_time(params_.stretch_s, SC_SEC));
  };
  switch (e->op) {
    case I2cOp::Start:
      active_ = e->addr == params_.address;
      reading_ = e->read;
      if (active_ && !e->read) ptr_bytes_seen_ = 0;
      e->ack = active_;
      if (active_ && e->scl_hz > params_.max_scl_hz * 1.0001)
        pub_.emit(t, "scl_too_fast", {{"scl_hz", std::to_string(e->scl_hz)}}, dt::obs::Level::Warn);
      break;
    case I2cOp::Write:
      if (!active_ || reading_) { e->ack = false; break; }
      stretch();
      if (e->timed_out) break;
      if (ptr_bytes_seen_ < params_.pointer_bytes) {
        ptr_ = ((ptr_bytes_seen_ == 0 ? 0u : ptr_ << 8) | e->data) % mem_.size();
        ++ptr_bytes_seen_;
      } else {
        mem_[ptr_] = e->data;
        pub_.emit(t, "mem_write", {{"offset", std::to_string(ptr_)}, {"value", std::to_string(e->data)}},
                  dt::obs::Level::Debug);
        ptr_ = (ptr_ + 1) % mem_.size();
      }
      e->ack = true;
      break;
    case I2cOp::Read:
      if (!active_ || !reading_) { e->data = 0xFF; break; }
      stretch();
      if (e->timed_out) break;
      e->data = mem_[ptr_];
      ptr_ = (ptr_ + 1) % mem_.size();
      if (!e->ack) active_ = false;  // master NACK ends the read
      break;
    case I2cOp::Stop:
      active_ = false;
      break;
  }
  *gp.get_data_ptr() = e->data;
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
}

}  // namespace dt::i2c
