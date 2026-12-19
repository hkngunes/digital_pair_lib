// SPDX-License-Identifier: Apache-2.0
// ip_avalon_uart: Intel UART core (RS-232 serial), signal-level txd/rxd at bit times.
#define SC_INCLUDE_DYNAMIC_PROCESSES
#include "dt/fpga/max10/blocks.hpp"

#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace dt::fpga::max10 {

using namespace sc_core;
using dt::common::Drive;

IpAvalonUart::IpAvalonUart(sc_module_name n, const Params& p)
    : RegBlock32(n, 0x20, p_f64(p, "latency_ns", 0.0)), txd_("txd"), rxd_("rxd"), pub_(name()) {
  baud_ = p_f64(p, "baud", 115200);
  data_bits_ = static_cast<unsigned>(p_u64(p, "data_bits", 8));
  stop_bits_ = static_cast<unsigned>(p_u64(p, "stop_bits", 1));
  const std::string par = p_str(p, "parity", "none");
  fixed_baud_ = p_str(p, "fixed_baud", "true") == "true";
  if (baud_ <= 0) throw std::invalid_argument("ip_avalon_uart: baud must be > 0");
  if (data_bits_ < 7 || data_bits_ > 9) throw std::invalid_argument("ip_avalon_uart: data_bits must be 7, 8 or 9");
  if (stop_bits_ < 1 || stop_bits_ > 2) throw std::invalid_argument("ip_avalon_uart: stop_bits must be 1 or 2");
  if (par == "none") parity_ = 'n';
  else if (par == "even") parity_ = 'e';
  else if (par == "odd") parity_ = 'o';
  else throw std::invalid_argument("ip_avalon_uart: parity must be none|even|odd");
  status_ = TRDY | TMT;
  SC_THREAD(tx_thread);
  SC_THREAD(rx_thread);
}

dt::common::NetPort* IpAvalonUart::pin_port(const std::string& s) {
  if (s == "txd") return &txd_.port;
  if (s == "rxd") return &rxd_.port;
  return nullptr;
}

double IpAvalonUart::bit_time_s() const {
  const double clk = clock_hz();
  if (clk <= 0) return 0;
  // divisor = int(clk / baud + 0.5), baud = clk / (divisor + 1)  (M-14)
  const uint32_t div = fixed_baud_ ? static_cast<uint32_t>(clk / baud_ + 0.5) : divisor_;
  return (div + 1.0) / clk;
}

void IpAvalonUart::end_of_elaboration() {
  txd_.connect(std::string(name()) + ".txd");
  if (dev_) {
    sc_spawn_options u;
    u.spawn_method();
    u.set_sensitivity(&dev_->user_mode_event());
    sc_spawn([this] { txd_.drive(live() ? ((control_ >> 9) & 1u ? Drive::Low : Drive::High) : Drive::HiZ); },
             sc_gen_unique_name("mode"), &u);
  } else {
    txd_.drive(Drive::High);
  }
}

void IpAvalonUart::reset() {
  status_ = TRDY | TMT;
  control_ = 0; rx_ = 0; tx_full_ = false; shifting_ = false; eop_ = 0;
  const double clk = clock_hz();
  divisor_ = clk > 0 ? static_cast<uint32_t>(clk / baud_ + 0.5) : 0;
  txd_.drive(live() ? Drive::High : Drive::HiZ);
  update_irq();
}

bool IpAvalonUart::parity_bit(uint32_t d) const {
  unsigned ones = 0;
  for (unsigned i = 0; i < data_bits_; ++i) ones += (d >> i) & 1u;
  return parity_ == 'e' ? (ones & 1u) : !(ones & 1u);
}

void IpAvalonUart::update_irq() {
  uint32_t st = status_;
  if (st & (PE | FE | BRK | ROE | TOE)) st |= E;
  const bool lvl = (st & control_ & 0x15FFu) != 0;   // ipe..ie, idcts, ieop
  set_irq(lvl);
}

bool IpAvalonUart::reg_read(uint32_t off, uint32_t& v, bool side) {
  switch (off) {
    case RXDATA:
      v = rx_;
      if (side) { status_ &= ~RRDY; update_irq(); }
      return true;
    case TXDATA: v = 0; return true;
    case STATUS:
      v = status_;
      if (v & (PE | FE | BRK | ROE | TOE)) v |= E;
      return true;
    case CONTROL: v = control_; return true;
    case DIVISOR: v = fixed_baud_ ? static_cast<uint32_t>(clock_hz() / baud_ + 0.5) : divisor_; return true;
    case EOP: v = eop_; return true;
    default: v = 0; return true;
  }
}

bool IpAvalonUart::reg_write(uint32_t off, uint32_t v, uint8_t be) {
  uint32_t m = 0;
  for (unsigned l = 0; l < 4; ++l)
    if (be & (1u << l)) m |= 0xFFu << (8 * l);
  const uint32_t dmask = (1u << data_bits_) - 1u;
  switch (off) {
    case TXDATA:
      if (!(be & 1u)) break;
      if (tx_full_) { status_ |= TOE; break; }
      if (!shifting_ && live() && bit_time_s() > 0) {   // straight into the shift register
        tx_shift_ = v & dmask;
        shifting_ = true;
        status_ &= ~TMT;
        tx_ev_.notify(SC_ZERO_TIME);
      } else {
        tx_hold_ = v & dmask;
        tx_full_ = true;
        status_ &= ~TRDY;
      }
      break;
    case STATUS: status_ &= ~(DCTS | E | TOE | ROE | BRK | FE | PE | EOPB); break;   // any write clears
    case CONTROL:
      control_ = ((control_ & ~m) | (v & m)) & 0x1FFFu;
      if (live() && txd_.bound() && (status_ & TMT)) txd_.drive((control_ >> 9) & 1u ? Drive::Low : Drive::High);
      break;
    case DIVISOR: if (!fixed_baud_) divisor_ = ((divisor_ & ~m) | (v & m)) & 0xFFFFu; break;
    case EOP: eop_ = ((eop_ & ~m) | (v & m)) & dmask; break;
    default: break;
  }
  update_irq();
  return true;
}

void IpAvalonUart::tx_thread() {
  for (;;) {
    while (!shifting_) wait(tx_ev_);
    const double bt = bit_time_s();
    const sc_time b(bt > 0 ? bt : 1e-6, SC_SEC);
    const uint32_t d = tx_shift_;
    update_irq();
    txd_.drive(Drive::Low);                                // start bit
    wait(b);
    for (unsigned i = 0; i < data_bits_; ++i) { txd_.drive((d >> i) & 1u ? Drive::High : Drive::Low); wait(b); }
    if (parity_ != 'n') { txd_.drive(parity_bit(d) ? Drive::High : Drive::Low); wait(b); }
    txd_.drive(Drive::High);
    wait(b * stop_bits_);
    if (pub_.enabled(dt::obs::Level::Info)) {
      char h[8]; std::snprintf(h, sizeof h, "0x%02X", d);
      pub_.emit(sc_time_stamp().to_seconds(), "tx_byte", {{"value", h}});
    }
    if (!live()) { shifting_ = false; continue; }          // reset during the frame
    if (tx_full_) {                                        // next byte from the holding register
      tx_shift_ = tx_hold_;
      tx_full_ = false;
      status_ |= TRDY;
    } else {
      shifting_ = false;
      status_ |= TMT;
    }
    update_irq();
  }
}

void IpAvalonUart::rx_thread() {
  wait(SC_ZERO_TIME);                                      // ports resolved
  if (!rxd_.has_port()) return;
  for (;;) {
    wait(rxd_.port->value_changed_event());
    if (rxd_.level(true) || !live()) continue;             // want a falling edge in user mode
    const double bt = bit_time_s();
    if (bt <= 0) continue;
    const sc_time b(bt, SC_SEC);
    wait(b / 2);
    if (rxd_.level(true)) continue;                        // glitch, not a start bit
    uint32_t d = 0;
    for (unsigned i = 0; i < data_bits_; ++i) { wait(b); if (rxd_.level(true)) d |= 1u << i; }
    bool perr = false;
    if (parity_ != 'n') { wait(b); perr = rxd_.level(true) != parity_bit(d); }
    wait(b);
    const bool stop = rxd_.level(true);
    if (status_ & RRDY) status_ |= ROE;
    if (perr) status_ |= PE;
    if (!stop) { status_ |= FE; if (d == 0) status_ |= BRK; }
    rx_ = d;
    status_ |= RRDY;
    if (eop_ && d == eop_) status_ |= EOPB;
    update_irq();
    if (pub_.enabled(dt::obs::Level::Info)) {
      char h[8]; std::snprintf(h, sizeof h, "0x%02X", d);
      pub_.emit(sc_time_stamp().to_seconds(), "rx_byte", {{"value", h}});
    }
    while (!rxd_.level(true)) wait(rxd_.port->value_changed_event());   // break: wait for idle
  }
}

}  // namespace dt::fpga::max10
