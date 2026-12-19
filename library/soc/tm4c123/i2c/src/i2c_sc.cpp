// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/i2c/i2c_sc.hpp"

#include <algorithm>
#include <cstring>

#include "dt/common/bus.hpp"

namespace dt::soc::tm4c123::i2c {

using namespace sc_core;
using dt::common::write_if_bound;
using dt::iface::I2cExtension;
using dt::iface::I2cOp;

I2c::I2c(sc_module_name name, const Params& p)
    : sc_module(name), bus("bus"), irq("irq"), sysclk_hz("sysclk_hz"), clk_en("clk_en"), reset("reset"),
      i2c("i2c"), i2c_slave("i2c_slave"), bus_busy("bus_busy"), scl_ok("scl_ok"), sda_ok("sda_ok"),
      params_(p), core_(Config{p.index, p.sysclk_hz}) {
  if (p.index > 3) SC_REPORT_ERROR(this->name(), "Params::index must be 0..3");
  core_.publisher().set_source(basename());
  bus.register_b_transport(this, &I2c::b_transport);
  bus.register_transport_dbg(this, &I2c::transport_dbg);
  i2c_slave.register_b_transport(this, &I2c::slave_b_transport);
  core_.on_master_job = [this] { job_ev_.notify(SC_ZERO_TIME); };
  core_.on_slave_service = [this] { svc_ev_.notify(SC_ZERO_TIME); };
  core_.on_irq = [this](bool v) {
    irq_val_ = v;
    irq_ev_.notify(SC_ZERO_TIME);
  };
  SC_THREAD(master_thread);
  SC_THREAD(irq_thread);
  SC_THREAD(inputs_thread);
}

void I2c::start_of_simulation() { write_if_bound(irq, false); }

Ps I2c::now_ps(const sc_time& delay) {
  const Ps t = to_ps((sc_time_stamp() + delay).to_seconds());
  last_ps_ = std::max(last_ps_, t);
  return last_ps_;
}

// ------------------------------------------------------------------ register bus
void I2c::b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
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
    core_.publisher().emit(sc_time_stamp().to_seconds(), "access_clock_gated", {{"offset", std::to_string(addr)}},
                           dt::obs::Level::Warn);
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
    // Sub-word writes to I2CMCS/ICR keep the other lanes 0 (no read-modify-write of status).
    const bool rmw = len != 4 && word != I2CMCS && word != I2CMICR && word != I2CSICR;
    const uint32_t old = rmw ? core_.peek(word) : 0;
    core_.write(word, (old & ~lane) | (in & lane), t);
  }
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
}

unsigned I2c::transport_dbg(tlm::tlm_generic_payload& gp) {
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

// ----------------------------------------------------------------------- master
BusResult I2c::run_op(const BusOp& op) {
  BusResult r;
  if (!core_.pins_ok()) return r;  // nothing reaches the wire [I-11]
  I2cExtension e;
  e.op = static_cast<I2cOp>(op.kind);
  e.addr = op.addr;
  e.read = op.read;
  e.data = op.data;
  e.ack = op.kind == OpKind::Read ? op.ack : false;
  e.scl_hz = op.scl_hz;
  e.high_speed = op.high_speed;
  e.master_id = params_.index;
  e.stretch_limit_s = core_.clock_timeout_s();
  if (core_.loopback()) {
    slave_phase(e);  // internal connection to our own slave
  } else if (i2c.size() > 0) {
    unsigned char byte = 0;
    tlm::tlm_generic_payload gp;
    dt::iface::make_i2c_payload(gp, e, &byte);
    dt::iface::ExtensionGuard<I2cExtension> guard{gp, &e};
    sc_time d = SC_ZERO_TIME;
    i2c->b_transport(gp, d);
    if (d > SC_ZERO_TIME) wait(d);
  } else {
    e.ack = false;  // nothing connected: NACK, bytes read 0xFF (I2C4)
    e.data = 0xFF;
  }
  r.ack = e.ack;
  r.data = e.data;
  r.arb_lost = e.arb_lost;
  r.timed_out = e.timed_out;
  return r;
}

void I2c::master_thread() {
  while (true) {
    wait(job_ev_);
    while (auto op = core_.master_next_op()) {
      wait(sc_time(static_cast<double>(op->duration), SC_PS));
      if (!core_.master_busy()) break;  // reset meanwhile
      const BusResult r = run_op(*op);
      core_.master_op_done(r, now_ps());
    }
  }
}

// ------------------------------------------------------------------------ slave
bool I2c::stretch(bool (Core::*pending)() const, double limit_s) {
  // Holds SCL low (I2C3) until the firmware services I2CSDR. Returns false on time-out.
  const sc_time start = sc_time_stamp();
  while ((core_.*pending)()) {
    if (limit_s > 0) {
      const sc_time end = start + sc_time(limit_s, SC_SEC);
      if (sc_time_stamp() >= end) {
        core_.slave_abort("clock_stretch_timeout", now_ps());
        return false;
      }
      wait(end - sc_time_stamp(), svc_ev_);
    } else {
      wait(svc_ev_);
    }
  }
  return true;
}

void I2c::slave_phase(I2cExtension& e) {
  switch (e.op) {
    case I2cOp::Start:
      e.ack = core_.slave_start(e.addr, e.read, now_ps());
      break;
    case I2cOp::Write:
      if (!core_.slave_addressed()) { e.ack = false; break; }
      core_.slave_write_byte(e.data, now_ps());
      if (!stretch(&Core::slave_rx_pending, e.stretch_limit_s)) { e.timed_out = true; e.ack = false; break; }
      e.ack = core_.slave_rx_ack();
      break;
    case I2cOp::Read:
      if (!core_.slave_addressed()) { e.data = 0xFF; break; }
      // TREQ was raised by the address phase or the previous ACK.
      if (!stretch(&Core::slave_tx_pending, e.stretch_limit_s)) { e.timed_out = true; e.data = 0xFF; break; }
      e.data = core_.slave_tx_byte();
      core_.slave_master_ack(e.ack, now_ps());
      break;
    case I2cOp::Stop:
      core_.slave_stop(now_ps());
      break;
  }
}

void I2c::slave_b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  auto* e = gp.get_extension<I2cExtension>();
  if (!e) { gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE); return; }
  if (delay > SC_ZERO_TIME) {
    wait(delay);
    delay = SC_ZERO_TIME;
  }
  if (core_.loopback() && e->op == I2cOp::Start) {
    e->ack = false;  // in loopback the slave is cut off from the pins [I-12]
  } else if (!core_.pins_ok()) {
    if (e->op == I2cOp::Read) e->data = 0xFF;
    else e->ack = false;
  } else {
    slave_phase(*e);
  }
  *gp.get_data_ptr() = e->data;
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
}

// --------------------------------------------------------------------- threads
void I2c::irq_thread() {
  while (true) {
    wait(irq_ev_);
    write_if_bound(irq, irq_val_);
  }
}

void I2c::inputs_thread() {
  auto pins = [this] { core_.set_pins_ok(dt::common::read_or(scl_ok, true) && dt::common::read_or(sda_ok, true)); };
  if (sysclk_hz.size() > 0) core_.set_sysclk_hz(sysclk_hz->read(), now_ps());
  if (bus_busy.size() > 0) core_.set_bus_busy(bus_busy->read(), now_ps());
  pins();
  bool rst = reset.size() > 0 && reset->read();
  if (rst) core_.reset(now_ps());
  sc_event_or_list evs;
  bool any = false;
  if (sysclk_hz.size() > 0) { evs |= sysclk_hz->value_changed_event(); any = true; }
  if (bus_busy.size() > 0) { evs |= bus_busy->value_changed_event(); any = true; }
  if (scl_ok.size() > 0) { evs |= scl_ok->value_changed_event(); any = true; }
  if (sda_ok.size() > 0) { evs |= sda_ok->value_changed_event(); any = true; }
  if (reset.size() > 0) { evs |= reset->value_changed_event(); any = true; }
  if (!any) return;
  while (true) {
    wait(evs);
    if (sysclk_hz.size() > 0) core_.set_sysclk_hz(sysclk_hz->read(), now_ps());
    if (bus_busy.size() > 0) core_.set_bus_busy(bus_busy->read(), now_ps());
    pins();
    if (reset.size() > 0) {
      const bool r = reset->read();
      if (r && !rst) core_.reset(now_ps());
      rst = r;
    }
  }
}

}  // namespace dt::soc::tm4c123::i2c
