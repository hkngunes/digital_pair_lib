// SPDX-License-Identifier: Apache-2.0
#include "dt/i2c/i2c_bus.hpp"

#include <cstdio>

namespace dt::i2c {

using namespace sc_core;
using dt::iface::I2cExtension;
using dt::iface::I2cOp;

namespace {
std::string hex2(unsigned v) {
  char b[8];
  std::snprintf(b, sizeof b, "0x%02X", v & 0xFF);
  return b;
}
}  // namespace

I2cBus::I2cBus(sc_module_name name) : sc_module(name), masters("masters"), slaves("slaves"), busy("busy") {
  pub_.set_source(basename());
  masters.register_b_transport(this, &I2cBus::b_transport);
  SC_METHOD(busy_method);
  sensitive << busy_ev_;
  dont_initialize();
}

void I2cBus::busy_method() { dt::common::write_if_bound(busy, busy_val_); }

void I2cBus::start_of_simulation() { dt::common::write_if_bound(busy, false); }

void I2cBus::set_busy(bool b) {
  busy_val_ = b;
  busy_ev_.notify(SC_ZERO_TIME);
}

bool I2cBus::call(unsigned slave, I2cExtension& ext, sc_time& delay) {
  unsigned char byte = 0;
  tlm::tlm_generic_payload gp;
  I2cExtension e = ext;
  dt::iface::make_i2c_payload(gp, e, &byte);
  dt::iface::ExtensionGuard<I2cExtension> guard{gp, &e};
  slaves[slave]->b_transport(gp, delay);
  if (gp.get_response_status() != tlm::TLM_OK_RESPONSE) return false;
  ext.ack = e.ack;
  ext.data = e.data;
  ext.timed_out = ext.timed_out || e.timed_out;
  return true;
}

void I2cBus::b_transport(int id, tlm::tlm_generic_payload& gp, sc_time& delay) {
  auto* ext = gp.get_extension<I2cExtension>();
  if (!ext) { gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE); return; }
  const double t = (sc_time_stamp() + delay).to_seconds();
  const unsigned n = static_cast<unsigned>(slaves.size());
  switch (ext->op) {
    case I2cOp::Start: {
      if (owner_ >= 0 && owner_ != id) {
        ext->arb_lost = true;
        ext->ack = false;
        pub_.emit(t, "arbitration_lost", {{"master", std::to_string(id)}, {"owner", std::to_string(owner_)}},
                  dt::obs::Level::Warn);
        break;
      }
      owner_ = id;
      set_busy(true);
      selected_.clear();
      for (unsigned i = 0; i < n; ++i) {  // every slave sees every START (I2C6)
        I2cExtension e = *ext;
        e.ack = false;
        if (call(i, e, delay) && e.ack) selected_.push_back(i);
      }
      ext->ack = !selected_.empty();
      if (selected_.size() > 1)
        pub_.emit(t, "address_conflict", {{"address", hex2(ext->addr)}, {"count", std::to_string(selected_.size())}},
                  dt::obs::Level::Warn);
      pub_.emit(t, "start", {{"address", hex2(ext->addr)}, {"rw", ext->read ? "r" : "w"}, {"ack", ext->ack ? "1" : "0"}},
                dt::obs::Level::Debug);
      break;
    }
    case I2cOp::Write:
    case I2cOp::Read: {
      if (owner_ != id) {
        pub_.emit(t, "protocol_error", {{"reason", "data phase without owning the bus"}}, dt::obs::Level::Warn);
        ext->ack = false;
        ext->data = 0xFF;
        break;
      }
      const bool is_read = ext->op == I2cOp::Read;
      bool any_ack = false;
      uint8_t data = 0xFF;
      for (unsigned i : selected_) {
        I2cExtension e = *ext;
        if (!is_read) e.ack = false;
        if (call(i, e, delay)) {
          any_ack |= e.ack;
          data &= e.data;
        }
        ext->timed_out |= e.timed_out;
      }
      if (is_read) ext->data = data;  // undriven = 0xFF (I2C4)
      else ext->ack = any_ack;
      pub_.emit(t, is_read ? "read" : "write", {{"value", hex2(is_read ? data : ext->data)}}, dt::obs::Level::Trace);
      break;
    }
    case I2cOp::Stop: {
      if (owner_ != id) {
        pub_.emit(t, "protocol_error", {{"reason", "STOP without owning the bus"}}, dt::obs::Level::Warn);
        break;
      }
      for (unsigned i = 0; i < n; ++i) {  // every slave sees the STOP
        I2cExtension e = *ext;
        call(i, e, delay);
      }
      selected_.clear();
      owner_ = -1;
      set_busy(false);
      pub_.emit(t, "stop", {}, dt::obs::Level::Debug);
      break;
    }
  }
  if (ext->timed_out) {  // the master gives up and releases the bus [I-6]
    selected_.clear();
    owner_ = -1;
    set_busy(false);
  }
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
}

}  // namespace dt::i2c
