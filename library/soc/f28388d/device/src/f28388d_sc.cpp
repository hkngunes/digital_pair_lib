// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/f28388d/f28388d_sc.hpp"

#include "dt/common/bus.hpp"

namespace dt::soc::f28388d {

using namespace sc_core;

namespace {
dt::serial::SerialFrame to_serial(const SciFrame& f) {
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

SciFrame from_serial(const dt::serial::SerialFrame& s) {
  SciFrame f;
  f.data = s.data;
  f.data_bits = s.data_bits;
  f.parity_en = s.has_parity;
  f.stop_bits = s.stop_bits;
  f.stop_ok = s.stop_ok;
  f.is_break = s.is_break;
  f.bit_time_s = s.bit_time_s;
  if (s.has_parity) {   // the receiver checks parity with its own setting
    f.parity_even = dt::serial::parity_for(s.data, s.data_bits, 'E') == s.parity_bit;
    f.parity_ok = true;
  }
  return f;
}

// "f28388d_cpu2_c28x" -> "cpu2_c28x"
std::string short_source(const std::string& s) {
  const std::string p = "f28388d_";
  return s.compare(0, p.size(), p) == 0 ? s.substr(p.size()) : s;
}
}  // namespace

F28388D::F28388D(sc_module_name name, const F28388dConfig& cfg, const sc_time& quantum)
    : sc_module(name), uart0_tx("uart0_tx"), uart0_rx("uart0_rx"), quantum_(quantum) {
  dev_ = std::make_unique<F28388d>(cfg);
  dev_->set_event_sink([this](const dt::obs::Event& e) {
    dt::obs::Level l = dt::obs::Level::Info;
    if (e.type == "insn") l = dt::obs::Level::Trace;
    else if (e.type == "sci_tx" || e.type == "gpio_out" || e.type == "uart_tx") l = dt::obs::Level::Debug;
    pub(e.source).emit(e.time_s, e.type, e.data, l);
  });
  for (int i = 0; i < 4; ++i) sci_rx[i].register_b_transport(this, &F28388D::sci_rx_b_transport, i);
  uart0_rx.register_b_transport(this, &F28388D::uart0_rx_b_transport);
  dev_->cpu1().on_sci_tx = [this](unsigned i, const SciFrame& f) { if (i < 4) send(sci_tx[i], to_serial(f)); };
  dev_->cm().on_uart_tx = [this](const dt::serial::SerialFrame& f) { send(uart0_tx, f); };
  for (auto& d : pin_drv_) d = -1;
  dev_->cpu1().on_pin = [this](unsigned pin, bool lv, bool drv) {
    if (pin < kPins && pin_drv_[pin] >= 0) pin_q_.push_back({dev_->cpu1().now_ps(), pin, lv, drv});
  };
  SC_THREAD(run);
  SC_THREAD(pin_thread);
  SC_THREAD(analog_thread);
}

void F28388D::end_of_elaboration() {
  for (unsigned p = 0; p < kPins; ++p) {
    if (gpio[p].size() == 0) continue;
    pin_drv_[p] = gpio[p]->register_driver(std::string(name()) + ".gpio" + std::to_string(p));
    bound_pins_.push_back(p);
  }
}

// Board -> device: every bound pin's level is the GPIO input (the device's own drive included).
void F28388D::pin_thread() {
  if (bound_pins_.empty()) return;
  sc_event_or_list any;
  for (unsigned p : bound_pins_) any |= gpio[p]->value_changed_event();
  for (;;) {
    for (unsigned p : bound_pins_) dev_->cpu1().gpio().set_input(p, gpio[p]->level());
    wait(any);
  }
}

// Board -> device: analog inputs (ADC channels, CMPSS positive inputs).
void F28388D::analog_thread() {
  sc_event_or_list any;
  bool have = false;
  for (auto& a : adcin) if (a.size() > 0) { any |= a->value_changed_event(); have = true; }
  for (auto& a : cmpin) if (a.size() > 0) { any |= a->value_changed_event(); have = true; }
  if (!have) return;
  auto& cu = dev_->cpu1().control();
  for (;;) {
    for (unsigned i = 0; i < 64; ++i)
      if (adcin[i].size() > 0) cu.set_analog(i / 16, i % 16, adcin[i]->read());
    for (unsigned n = 0; n < 8; ++n) {
      if (cmpin[n].size() == 0) continue;
      cu.set_cmpss_input(n + 1, c2000::Cmpss::HP, cmpin[n]->read());
      cu.set_cmpss_input(n + 1, c2000::Cmpss::LP, cmpin[n]->read());
    }
    wait(any);
  }
}

dt::obs::Publisher& F28388D::pub(const std::string& source) {
  auto& p = pubs_[source];
  if (!p) p = std::make_unique<dt::obs::Publisher>(std::string(name()) + "." + short_source(source));
  return *p;
}

sc_time F28388D::offset() const {
  const double ahead = dev_->now_s() - sc_time_stamp().to_seconds();
  return ahead > 0 ? sc_time(ahead, SC_SEC) : SC_ZERO_TIME;
}

void F28388D::send(tlm_utils::simple_initiator_socket_optional<F28388D>& s, const dt::serial::SerialFrame& f) {
  if (s.size() == 0) return;
  dt::serial::SerialFrameExtension ext;
  ext.frame = f;
  tlm::tlm_generic_payload gp;
  unsigned char b[2] = {uint8_t(f.data), uint8_t(f.data >> 8)};
  dt::common::make_access(gp, tlm::TLM_WRITE_COMMAND, 0, b, 1);
  gp.set_extension(&ext);
  sc_time d = offset();
  s->b_transport(gp, d);
  gp.clear_extension(&ext);
}

void F28388D::sci_rx_b_transport(int id, tlm::tlm_generic_payload& gp, sc_time& delay) {
  SciFrame f;
  if (auto* ext = gp.get_extension<dt::serial::SerialFrameExtension>()) f = from_serial(ext->frame);
  else if (gp.get_data_length() > 0) f.data = gp.get_data_ptr()[0];
  dev_->cpu1().sci_receive(unsigned(id), f);
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  (void)delay;
}

void F28388D::uart0_rx_b_transport(tlm::tlm_generic_payload& gp, sc_time& delay) {
  if (auto* ext = gp.get_extension<dt::serial::SerialFrameExtension>()) dev_->cm().uart_receive(ext->frame);
  else if (gp.get_data_length() > 0) dev_->cm().uart_receive_char(gp.get_data_ptr()[0]);
  gp.set_response_status(tlm::TLM_OK_RESPONSE);
  (void)delay;
}

void F28388D::drive_all_pins() {
  using dt::common::Drive;
  auto& g = dev_->cpu1().gpio();
  for (unsigned p : bound_pins_)
    gpio[p]->drive(pin_drv_[p], g.driven(p) ? (g.level(p) ? Drive::High : Drive::Low) : Drive::HiZ);
}

// XRSn held low by the board: CPU1 into reset (CPU2 and the CM follow), nothing runs while it
// is held; the device clocks jump to the release and CPU1 boots again [A-XRS1].
void F28388D::hold_in_reset() {
  in_reset_ = true;
  dev_->cpu1().reset("XRS");
  pin_q_.clear();
  drive_all_pins();
  pub("f28388d_cpu1").emit(sc_time_stamp().to_seconds(), "xrs", {{"level", "low"}}, dt::obs::Level::Info);
  while (xrs_held()) wait(ext_reset->value_changed_event());
  dev_->skip_to(uint64_t(sc_time_stamp().to_seconds() * double(kPsPerS)));
  dev_->cpu1().reset("XRS");
  pin_q_.clear();
  drive_all_pins();
  pub("f28388d_cpu1").emit(sc_time_stamp().to_seconds(), "xrs", {{"level", "high"}}, dt::obs::Level::Info);
  in_reset_ = false;
}

void F28388D::run() {
  powered_ = dev_->power_on(&report_);
  if (!powered_) pub("f28388d_cpu1").emit(0.0, "power_on_failed", {{"error", report_.cpu1}}, dt::obs::Level::Error);
  const uint64_t q = uint64_t(quantum_.to_seconds() * double(kPsPerS));
  using dt::common::Drive;
  drive_all_pins();   // the pins as the device drives them after power on
  if (ext_reset.size() > 0) wait(SC_ZERO_TIME);   // let the reset source set its level at time 0
  for (;;) {
    if (xrs_held()) { hold_in_reset(); continue; }
    const sc_time start = sc_time_stamp();
    const uint64_t target = uint64_t(start.to_seconds() * double(kPsPerS)) + q;
    if (dev_->now_ps() < target) dev_->run_for(target - dev_->now_ps());
    // output edges of this quantum at their own (device) time
    std::vector<PinEdge> q_now;
    q_now.swap(pin_q_);
    for (const PinEdge& e : q_now) {
      const sc_time t(double(e.t_ps), SC_PS);
      if (t > sc_time_stamp()) wait(t - sc_time_stamp());
      gpio[e.pin]->drive(pin_drv_[e.pin], e.driven ? (e.level ? Drive::High : Drive::Low) : Drive::HiZ);
    }
    const sc_time end = start + quantum_;
    if (end > sc_time_stamp()) wait(end - sc_time_stamp());
  }
}

}  // namespace dt::soc::f28388d
