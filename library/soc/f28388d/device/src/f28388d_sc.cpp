// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/f28388d/f28388d_sc.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "dt/common/bus.hpp"
#include "dt/fpga/bridges/emif16/emif_cycle_tlm.hpp"
#include "dt/iface/i2c_link.hpp"
#include "dt/iface/spi_frame.hpp"
#include "dt/iface/spi_link.hpp"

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
    : sc_module(name), uart0_tx("uart0_tx"), uart0_rx("uart0_rx"), emif1("emif1"), emif2("emif2"), quantum_(quantum) {
  dev_ = std::make_unique<F28388d>(cfg);
  dev_->set_event_sink([this](const dt::obs::Event& e) {
    dt::obs::Level l = dt::obs::Level::Info;
    if (e.type == "insn") l = dt::obs::Level::Trace;
    else if (e.type == "sci_tx" || e.type == "gpio_out" || e.type == "uart_tx" || e.type == "i2c" || e.type == "spi")
      l = dt::obs::Level::Debug;
    if (auto it = e.data.find("level"); it != e.data.end())   // the EMIF model gives its own level
      for (auto k : {dt::obs::Level::Error, dt::obs::Level::Warn, dt::obs::Level::Info, dt::obs::Level::Debug, dt::obs::Level::Trace})
        if (it->second == dt::obs::level_name(k)) l = k;
    pub(e.source).emit(e.time_s, e.type, e.data, l);
  });
  for (int i = 0; i < 4; ++i) sci_rx[i].register_b_transport(this, &F28388D::sci_rx_b_transport, i);
  uart0_rx.register_b_transport(this, &F28388D::uart0_rx_b_transport);
  dev_->cpu1().on_sci_tx = [this](unsigned i, const SciFrame& f) { if (i < 4) send(sci_tx[i], to_serial(f)); };
  dev_->cm().on_uart_tx = [this](const dt::serial::SerialFrame& f) { send(uart0_tx, f); };
  dev_->cpu1().on_i2c = [this](unsigned i, c2000::I2cXfer& x) { i2c_phase(i, x); };
  dev_->cpu1().on_spi = [this](unsigned i, c2000::SpiXfer& x) { spi_char(i, x); };
  for (unsigned n = 1; n <= 2; ++n) {
    emif::Emif& e = dev_->cpu1().emif(n);
    e.trace = [this] { return pub("f28388d_cpu1").enabled(dt::obs::Level::Trace); };
    for (unsigned cs : {0u, 2u, 3u, 4u}) {
      if (!e.cs_base(cs)) continue;   // EMIF2 has CS0 and CS2
      emif_pins_.push_back(std::make_unique<EmifPins>(*this, n, cs));
      e.attach(cs, emif_pins_.back().get());
    }
  }
  dev_->on_sync = [this](uint64_t t) { settle(t); };
  dev_->on_debug_halt = [this](CoreId c, uint64_t t) { debug_stop(c, t); };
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

sc_time F28388D::ahead(uint64_t t_ps) const {
  const sc_time t(double(t_ps), SC_PS);
  return t > sc_time_stamp() ? t - sc_time_stamp() : SC_ZERO_TIME;
}

// I2C phase from the device (end of the phase) -> the board's I2C bus (i2c_link I2C1-I2C4)
void F28388D::i2c_phase(unsigned i, c2000::I2cXfer& x) {
  if (i >= i2c.size() || i2c[i].size() == 0) {   // nobody on the bus
    if (x.op == c2000::I2cXfer::Op::Read) x.data = 0xFF;
    else x.ack = false;
    return;
  }
  dt::iface::I2cExtension ext;
  ext.op = static_cast<dt::iface::I2cOp>(x.op);
  ext.addr = x.addr;
  ext.read = x.read;
  ext.data = x.op == c2000::I2cXfer::Op::Read ? 0xFF : x.data;
  ext.ack = x.op == c2000::I2cXfer::Op::Read ? x.ack : false;
  ext.scl_hz = x.scl_hz;
  ext.master_id = i;
  tlm::tlm_generic_payload gp;
  unsigned char byte = 0;
  dt::iface::make_i2c_payload(gp, ext, &byte);
  dt::iface::ExtensionGuard<dt::iface::I2cExtension> guard{gp, &ext};
  sc_time d = ahead(x.t_ps);
  i2c[i]->b_transport(gp, d);
  if (x.op == c2000::I2cXfer::Op::Read) x.data = ext.data;
  else x.ack = ext.ack;
  x.arb_lost = ext.arb_lost;
}

// SPI character from the device (end of the character) -> the board's SPI link (SP1-SP4)
void F28388D::spi_char(unsigned i, c2000::SpiXfer& x) {
  if (i >= spi.size() || spi[i].size() == 0) return;   // MISO stays all ones (SP4)
  const unsigned nbytes = (x.bits + 7) / 8;
  const uint32_t left = uint32_t(x.mosi) << (nbytes * 8 - x.bits);   // MSB first, left aligned (SP1)
  unsigned char b[2] = {0, 0};
  if (nbytes == 2) { b[0] = uint8_t(left >> 8); b[1] = uint8_t(left); }
  else b[0] = uint8_t(left);
  dt::iface::SpiFrameExtension fx;
  fx.bits = x.bits;
  fx.sclk_hz = x.sclk_hz;
  dt::iface::SpiLinkExtension lx;
  lx.mode = x.mode;
  lx.cs_begin = x.cs_begin;
  lx.cs_end = x.cs_end;
  lx.master_id = i;
  tlm::tlm_generic_payload gp;
  dt::common::make_access(gp, tlm::TLM_IGNORE_COMMAND, 0, b, nbytes);
  gp.set_extension(&fx);
  gp.set_extension(&lx);
  dt::iface::SpiExtensionGuard<dt::iface::SpiFrameExtension> g1{gp, &fx};
  dt::iface::SpiExtensionGuard<dt::iface::SpiLinkExtension> g2{gp, &lx};
  sc_time d = ahead(x.t_ps);
  spi[i]->b_transport(gp, d);
  const uint32_t in = nbytes == 2 ? (uint32_t(b[0]) << 8 | b[1]) : b[0];
  const uint16_t mask = x.bits >= 16 ? 0xFFFF : uint16_t((1u << x.bits) - 1);
  x.miso = uint16_t((in >> (nbytes * 8 - x.bits)) & mask);
}

// One EMIF bus cycle: the controller model (emif::Emif) decoded the chip select and times the
// cycle; the board answers with data and the EMxWAIT cycles it needs.
bool F28388D::emif_cycle(unsigned n, unsigned cs, uint32_t off, uint8_t* d, unsigned len, bool write, unsigned& wait) {
  auto& s = n == 2 ? emif2 : emif1;
  if (s.size() == 0) return false;
  const emif::Emif& e = dev_->cpu1().emif(n);
  dt::fpga::emif::EmifCycleExtension ctl;
  ctl.emif = n;
  ctl.cs = cs;
  ctl.cs_cr = e.cs_cr(cs);
  ctl.wccr = e.wccr();
  ctl.emif_clk_hz = e.emif_clk_hz();
  dt::common::BusAttr attr;
  tlm::tlm_generic_payload gp;
  dt::common::make_access(gp, write ? tlm::TLM_WRITE_COMMAND : tlm::TLM_READ_COMMAND, uint64_t(e.cs_base(cs)) * 2 + off, d, len);
  gp.set_extension(&ctl);
  gp.set_extension(&attr);
  const sc_time t0 = offset();
  sc_time t = t0;
  s->b_transport(gp, t);
  // The cycle changed something outside (e.g. the FPGA's interrupt line): the board reacts before
  // the core's next instruction, so that no edge is lost or seen late [A-XI5].
  if (sc_pending_activity_at_current_time()) dev_->request_sync();
  gp.clear_extension(&ctl);
  gp.clear_extension(&attr);
  uint64_t w = ctl.wait_cycles;
  if (!ctl.handled && t > t0 && ctl.emif_clk_hz > 0)   // a plain target: its latency holds EMxWAIT
    w = uint64_t(std::ceil((t - t0).to_seconds() * ctl.emif_clk_hz - 1e-9));
  wait = unsigned(std::min<uint64_t>(w, 0xFFFFFFFFu));
  return gp.get_response_status() == tlm::TLM_OK_RESPONSE;
}

bool F28388D::emif_debug(unsigned n, unsigned cs, uint32_t off, uint8_t* d, unsigned len, bool write) {
  auto& s = n == 2 ? emif2 : emif1;
  if (s.size() == 0) return false;
  tlm::tlm_generic_payload gp;
  dt::common::make_access(gp, write ? tlm::TLM_WRITE_COMMAND : tlm::TLM_READ_COMMAND,
                          uint64_t(dev_->cpu1().emif(n).cs_base(cs)) * 2 + off, d, len);
  return s->transport_dbg(gp) == len;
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

void F28388D::drive_edges() {
  using dt::common::Drive;
  std::vector<PinEdge> q_now;
  q_now.swap(pin_q_);
  for (const PinEdge& e : q_now) {
    const sc_time t(double(e.t_ps), SC_PS);
    if (t > sc_time_stamp()) wait(t - sc_time_stamp());
    gpio[e.pin]->drive(pin_drv_[e.pin], e.driven ? (e.level ? Drive::High : Drive::Low) : Drive::HiZ);
  }
}

// Between two instructions of a core (in the device's run_for, on this thread).
void F28388D::settle(uint64_t t_ps) {
  drive_edges();
  const sc_time t(double(t_ps), SC_PS);
  if (t > sc_time_stamp()) wait(t - sc_time_stamp());
  for (int i = 0; i < 64 && sc_pending_activity_at_current_time(); ++i) wait(SC_ZERO_TIME);
}

// A core halted (in the device's run_for, on this thread): the board catches up to that moment,
// then the hook may freeze everything here.
void F28388D::debug_stop(CoreId c, uint64_t t_ps) {
  static const char* names[] = {"cpu1", "cpu2", "cm"};
  static const char* why[] = {"none", "request", "breakpoint", "step"};
  const unsigned i = unsigned(c);
  const bool cm = c == CoreId::Cm;
  auto& k = (c == CoreId::Cpu2 ? dev_->cpu2().cpu() : dev_->cpu1().cpu());
  const uint32_t pc = cm ? dev_->cm().core().r(15) : k.regs().pc;
  const unsigned reason = cm ? unsigned(dev_->cm().core().debug_reason()) : unsigned(k.debug_reason());
  drive_edges();
  const sc_time t(double(t_ps), SC_PS);
  wait(t > sc_time_stamp() ? t - sc_time_stamp() : SC_ZERO_TIME);   // the wires settle
  char b[16];
  std::snprintf(b, sizeof b, "0x%06x", pc);
  pub(std::string("f28388d_") + names[i]).emit(sc_time_stamp().to_seconds(), "cpu_debug_halt",
                                               {{"pc", b}, {"reason", why[reason & 3]}}, dt::obs::Level::Info);
  if (debug_hold_hook) debug_hold_hook(c);
}

void F28388D::run() {
  powered_ = dev_->power_on(&report_);
  if (!powered_) pub("f28388d_cpu1").emit(0.0, "power_on_failed", {{"error", report_.cpu1}}, dt::obs::Level::Error);
  const uint64_t q = uint64_t(quantum_.to_seconds() * double(kPsPerS));
  drive_all_pins();   // the pins as the device drives them after power on
  // Let the reset source set its level at time 0 (a supervisor behind other parts needs a few
  // deltas), so that CPU1 runs nothing before a power-on reset that is held from the start.
  if (ext_reset.size() > 0) for (int i = 0; i < 16 && !xrs_held(); ++i) wait(SC_ZERO_TIME);
  for (;;) {
    if (xrs_held()) { hold_in_reset(); continue; }
    const sc_time start = sc_time_stamp();
    const uint64_t target = uint64_t(start.to_seconds() * double(kPsPerS)) + q;
    if (dev_->now_ps() < target) dev_->run_for(target - dev_->now_ps());
    drive_edges();   // output edges of this quantum at their own (device) time
    const sc_time end = start + quantum_;
    if (end > sc_time_stamp()) wait(end - sc_time_stamp());
  }
}

}  // namespace dt::soc::f28388d
