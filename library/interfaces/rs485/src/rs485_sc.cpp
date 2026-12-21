// SPDX-License-Identifier: Apache-2.0
#include "dt/interfaces/rs485/rs485_sc.hpp"

#include <algorithm>
#include <map>
#include <string>
#include <vector>

#include "dt/common/clock.hpp"

namespace dt::interfaces::rs485 {

using namespace sc_core;
using dt::common::Drive;
using dt::obs::Level;
using dt::serial::SerialFrame;
using dt::serial::SerialFrameExtension;

namespace {
// Receivers per line wire: key = the net their ab port is bound to.
std::map<const void*, std::vector<Rs485Transceiver*>>& listeners() {
  static std::map<const void*, std::vector<Rs485Transceiver*>> m;
  return m;
}
const void* wire(const dt::common::NetPort& p) {
  return p.size() ? static_cast<const void*>(p.get_interface()) : nullptr;
}
const char* drive_name(Drive d) {
  switch (d) {
    case Drive::HiZ: return "hiz"; case Drive::PullDown: return "pulldown"; case Drive::PullUp: return "pullup";
    case Drive::Low: return "low"; case Drive::High: return "high";
  }
  return "?";
}
}  // namespace

Rs485Transceiver::Rs485Transceiver(sc_module_name name, const Params& p)
    : sc_module(name), di_frame("di_frame"), ro_frame("ro_frame"), di("di"), ro("ro"), de("de"),
      re_n("re_n"), te("te"), ab("ab"), yz("yz"), bus_power("bus_power"), p_(p), level_(p.level),
      core_(p.core) {
  core_.publisher().set_source(basename());
  di_frame.register_b_transport(this, &Rs485Transceiver::di_b_transport);
  SC_THREAD(run);
  SC_METHOD(drive_method);   // the only place that decides what yz and ro carry
  sensitive << out_ev_;
  dont_initialize();
  SC_METHOD(yz_apply);
  sensitive << yz_ev_;
  dont_initialize();
  SC_METHOD(ro_apply);
  sensitive << ro_ev_;
  dont_initialize();
}

Rs485Transceiver::~Rs485Transceiver() {
  if (!registered_) return;
  auto it = listeners().find(wire(ab));
  if (it == listeners().end()) return;
  auto& v = it->second;
  v.erase(std::remove(v.begin(), v.end(), this), v.end());
  if (v.empty()) listeners().erase(it);
}

void Rs485Transceiver::end_of_elaboration() {
  if (de.size() || re_n.size() || te.size() || di.size() || ab.size() || bus_power.size()) {
    SC_METHOD(pins_method);
    if (de.size()) sensitive << de->value_changed_event();
    if (re_n.size()) sensitive << re_n->value_changed_event();
    if (te.size()) sensitive << te->value_changed_event();
    if (di.size()) sensitive << di->value_changed_event();
    if (ab.size()) sensitive << ab->value_changed_event();
    if (bus_power.size()) sensitive << bus_power->value_changed_event();
    dont_initialize();
  }
}

void Rs485Transceiver::start_of_simulation() {
  const std::string n = name();
  if (yz.size()) yz_drv_ = yz->register_driver(n + ".yz");
  if (ro.size()) ro_drv_ = ro->register_driver(n + ".ro");
  if (ab.size()) {
    listeners()[wire(ab)].push_back(this);
    registered_ = true;
    if (p_.core.failsafe_bias) {   // bias resistors at this node: idle line reads 1 [V-6]
      bias_drv_ = ab->register_driver(n + ".bias");
      ab->drive(bias_drv_, Drive::PullUp);
    }
  }
}

bool Rs485Transceiver::half_duplex() const { return ab.size() && yz.size() && wire(ab) == wire(yz); }

unsigned Rs485Transceiver::terminations_on_line() const {
  if (!ab.size()) return core_.termination_on_at(now_s()) ? 1 : 0;
  unsigned n = 0;
  for (auto* x : listeners()[wire(ab)]) n += x->core_.termination_on_at(now_s()) ? 1 : 0;
  return n;
}
bool Rs485Transceiver::line_terminated() const { return terminations_on_line() > 0; }

void Rs485Transceiver::run() {
  // Pins and supply as wired at t = 0; effective immediately (no enable delay at power-on).
  if (bus_power.size()) core_.set_bus_power(bus_power->read(), 0.0);
  core_.publisher().emit(0.0, "config", {{"part", core_.var().name},
      {"level", frame_mode() ? "frame" : "signal"},
      {"duplex", half_duplex() ? "half" : (ab.size() && yz.size() ? "full" : "partial")},
      {"isolated", core_.var().isolated ? "true" : "false"}});
  pins_method();
  wait(SC_ZERO_TIME);          // every node registered on its line
  termination_changed();
  for (;;) {
    const double next = core_.next_change_s(now_s());
    if (next < 0) {
      wait(kick_);
    } else {
      const sc_time d = dt::common::time_until(next, now_s());
      if (d > SC_ZERO_TIME) wait(d, kick_);
    }
    const bool term = core_.termination_on_at(now_s());
    if (term != last_term_on_) termination_changed();
    out_ev_.notify(SC_ZERO_TIME);
  }
}

void Rs485Transceiver::pins_method() {
  const double t = now_s();
  if (de.size()) core_.set_de(de->level(), t);
  if (re_n.size()) core_.set_re_n(re_n->level(), t);
  if (te.size()) {
    const bool was = core_.te();
    core_.set_te(te->level(), t);
    if (was != core_.te()) termination_changed();
  }
  if (bus_power.size()) core_.set_bus_power(bus_power->read(), t);
  changed();
}

void Rs485Transceiver::changed() {
  out_ev_.notify(SC_ZERO_TIME);
  kick_.notify(SC_ZERO_TIME);   // a new effective-state deadline may exist
}

// Termination at this node changed (TE pin, tRTEN later): every receiver on the line may now
// read an idle line differently (ADM2491E), and more than two terminations is a board mistake.
void Rs485Transceiver::termination_changed() {
  const double t = now_s();
  const bool on = core_.termination_on_at(t);
  if (on != last_term_on_) {
    last_term_on_ = on;
    core_.publisher().emit(t, "termination", {{"on", on ? "true" : "false"}});
  }
  if (!ab.size()) return;
  const int n = static_cast<int>(terminations_on_line());
  if (n != last_terms_) {
    last_terms_ = n;
    if (n > 2)
      core_.publisher().emit(t, "termination_count", {{"count", std::to_string(n)}}, Level::Warn);
  }
  for (auto* x : listeners()[wire(ab)]) x->out_ev_.notify(SC_ZERO_TIME);
}

void Rs485Transceiver::drive_method() {
  const double t = now_s();
  const bool fm = frame_mode();
  // Driver: frame level keeps the enabled line at idle 1 (characters travel as frames).
  Drive y = Drive::HiZ;
  if (core_.driver_on_at(t)) y = (fm || !di.size() || di->level()) ? Drive::High : Drive::Low;
  if (yz_drv_ >= 0 && (!yz_init_ || y != yz_last_)) {
    yz_init_ = true;
    yz_last_ = y;
    yz_q_.push_back(y);
    yz_ev_.notify(p_.core.prop_delays ? sc_time(core_.var().driver_delay_s, SC_SEC) : SC_ZERO_TIME);
  }
  // Receiver
  Line line = Line::Floating;
  if (ab.size()) line = static_cast<Line>(ab->state());
  const RxOut o = core_.receiver_output(line, line_terminated(), t);
  if (o != ro_out_) {
    if (o == RxOut::Indeterminate)
      core_.publisher().emit(t, "rx_indeterminate",
                             {{"line", line == Line::Conflict ? "conflict" : "idle_terminated"},
                              {"ro", core_.config().indeterminate_high ? "high" : "low"}}, Level::Warn);
    ro_out_ = o;
  }
  const Drive r = o == RxOut::HiZ ? Drive::HiZ : (core_.rx_level(o) ? Drive::High : Drive::Low);
  if (ro_drv_ >= 0 && (!ro_init_ || r != ro_last_)) {
    ro_init_ = true;
    ro_last_ = r;
    ro_q_.push_back(r);
    ro_ev_.notify(p_.core.prop_delays ? sc_time(core_.var().receiver_delay_s, SC_SEC) : SC_ZERO_TIME);
  }
}

void Rs485Transceiver::yz_apply() {
  // One value per notification; every value waits the same delay, so the queue stays in order.
  if (yz_q_.empty()) return;
  const Drive d = yz_q_.front();
  yz_q_.pop_front();
  yz->drive(yz_drv_, d);
  core_.publisher().emit(now_s(), "line_drive", {{"drive", drive_name(d)}}, Level::Trace);
}

void Rs485Transceiver::ro_apply() {
  if (ro_q_.empty()) return;
  const Drive d = ro_q_.front();
  ro_q_.pop_front();
  ro->drive(ro_drv_, d);
}

// ---- frame level ----------------------------------------------------------------------

void Rs485Transceiver::di_b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  auto* ext = gp.get_extension<SerialFrameExtension>();
  if (!ext) { gp.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE); return; }
  const double t = (sc_time_stamp() + delay).to_seconds();
  if (!yz.size()) {
    if (!warned_no_line_) {
      warned_no_line_ = true;
      core_.publisher().emit(t, "no_line", {{"why", "yz not connected"}}, Level::Warn);
    }
    return;
  }
  SerialFrame on_line;
  if (core_.transmit(ext->frame, t, on_line) == TxResult::NotSent) return;
  const auto it = listeners().find(wire(yz));
  if (it == listeners().end()) return;
  const auto nodes = it->second;   // copy: a receiver's UART may not change the list, but be safe
  for (auto* x : nodes) x->line_frame(on_line, &core_);
}

void Rs485Transceiver::line_frame(const SerialFrame& f, const Core* sender) {
  SerialFrame out;
  const RxResult r = core_.receive(f, now_s(), sender, out);
  if (r != RxResult::Delivered && r != RxResult::Collision) return;
  if (ro_frame.size() == 0) return;
  SerialFrameExtension ext;
  ext.frame = out;
  unsigned char bytes[2] = {static_cast<unsigned char>(out.data & 0xFF), static_cast<unsigned char>(out.data >> 8)};
  tlm::tlm_generic_payload gp;
  gp.set_command(tlm::TLM_WRITE_COMMAND);
  gp.set_address(0);
  gp.set_data_ptr(bytes);
  gp.set_data_length(2);
  gp.set_streaming_width(2);
  gp.set_byte_enable_ptr(nullptr);
  gp.set_response_status(tlm::TLM_INCOMPLETE_RESPONSE);
  gp.set_extension(&ext);
  sc_time d = SC_ZERO_TIME;   // U1: the receiver adds no delay; propagation (<0.2 us) ignored [V-5]
  ro_frame->b_transport(gp, d);
  gp.clear_extension(&ext);
}

}  // namespace dt::interfaces::rs485
