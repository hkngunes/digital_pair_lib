// RS-485 transceiver core tests: part table, enable timing, LTC2855 shutdown, fail-safe rules,
// DE timing against UART characters, collisions, speed limit.
#include <string>
#include <vector>

#include "dt/interfaces/rs485/rs485_core.hpp"
#include "mini_test.hpp"

using namespace dt::interfaces::rs485;
using dt::serial::SerialFrame;
using dt::serial::make_frame;

namespace {
Config cfg(Part p, bool de = false, bool re_n = false) {
  Config c;
  c.part = p;
  c.de = de;
  c.re_n = re_n;
  return c;
}
constexpr double kBaud = 115200;
constexpr double kBit = 1.0 / kBaud;
}  // namespace

TEST(parse_part_accepts_ordering_numbers) {
  Part p;
  CHECK(parse_part("LTC2855HDE#PBF", p) && p == Part::LTC2855);
  CHECK(parse_part("ltc2855", p) && p == Part::LTC2855);
  CHECK(parse_part("ADM2682EBRIZ", p) && p == Part::ADM2682E);
  CHECK(parse_part("ADM2491EBRWZ-REEL7", p) && p == Part::ADM2491E);
  CHECK(!parse_part("MAX485", p));
  CHECK(!parse_part("ADM2483", p));
  CHECK(std::string(to_string(Part::ADM2682E)) == "ADM2682E");
}

TEST(variant_table) {
  CHECK_NEAR(variant(Part::LTC2855).max_bps, 20e6, 1);
  CHECK_NEAR(variant(Part::ADM2682E).max_bps, 16e6, 1);
  CHECK_NEAR(variant(Part::ADM2491E).max_bps, 16e6, 1);
  CHECK(variant(Part::LTC2855).has_te && variant(Part::LTC2855).has_shutdown);
  CHECK(!variant(Part::ADM2682E).has_te && !variant(Part::ADM2682E).has_shutdown);
  CHECK(variant(Part::ADM2491E).has_vdd2 && !variant(Part::ADM2682E).has_vdd2);
  CHECK(variant(Part::ADM2682E).failsafe_terminated && !variant(Part::ADM2491E).failsafe_terminated);
}

TEST(driver_enable_and_disable_times) {
  Core c(cfg(Part::ADM2682E));
  CHECK(!c.driver_on_at(0));
  c.set_de(true, 1e-3);
  CHECK(!c.driver_on_at(1e-3 + 100e-9));
  CHECK(c.driver_on_at(1e-3 + 120e-9));
  CHECK_NEAR(c.next_change_s(1e-3), 1e-3 + 120e-9, 1e-12);
  c.set_de(false, 2e-3);
  CHECK(c.driver_on_at(2e-3 + 140e-9));
  CHECK(!c.driver_on_at(2e-3 + 150e-9));
  CHECK(c.next_change_s(3e-3) < 0);
}

TEST(pending_enable_cancelled_by_quick_release) {
  Core c(cfg(Part::ADM2682E));
  c.set_de(true, 1e-3);
  c.set_de(false, 1e-3 + 50e-9);   // released before the driver came on
  CHECK(!c.driver_on_at(1e-3 + 130e-9));
  CHECK(!c.driver_on_at(1e-3 + 1e-6));
}

TEST(receiver_enable_times) {
  Core c(cfg(Part::ADM2491E, false, true));
  CHECK(!c.receiver_on_at(0));
  c.set_re_n(false, 1e-3);
  CHECK(!c.receiver_on_at(1e-3 + 10e-9));
  CHECK(c.receiver_on_at(1e-3 + 13e-9));
}

TEST(ltc2855_shutdown_wake_is_8us) {
  Core c(cfg(Part::LTC2855, false, true));   // DE=0, RE=1, TE=0 at power-on: shutdown
  CHECK(c.in_shutdown_at(1e-3));
  c.set_de(true, 1e-3);
  CHECK(!c.driver_on_at(1e-3 + 7.9e-6));
  CHECK(c.driver_on_at(1e-3 + 8e-6));
  CHECK(!c.in_shutdown_at(1e-3 + 1e-6));
}

TEST(ltc2855_no_shutdown_when_receiver_on) {
  Core c(cfg(Part::LTC2855, false, false));   // receive mode
  CHECK(!c.in_shutdown_at(1e-3));
  c.set_de(true, 1e-3);
  CHECK(c.driver_on_at(1e-3 + 70e-9));
}

TEST(ltc2855_shutdown_needs_100ns) {
  Core c(cfg(Part::LTC2855, false, false));
  c.set_re_n(true, 1e-3);                 // now idle, shutdown after 100 ns
  c.set_de(true, 1e-3 + 50e-9);
  CHECK(c.driver_on_at(1e-3 + 50e-9 + 70e-9));
  Core d(cfg(Part::LTC2855, false, false));
  d.set_re_n(true, 1e-3);
  d.set_re_n(false, 1e-3 + 200e-9);      // receiver wakes from shutdown: 8 us
  CHECK(!d.receiver_on_at(1e-3 + 200e-9 + 7e-6));
  CHECK(d.receiver_on_at(1e-3 + 200e-9 + 8e-6));
}

TEST(ltc2855_te_prevents_shutdown_and_terminates_after_100us) {
  Config k = cfg(Part::LTC2855, false, true);
  k.te = true;
  Core c(k);
  CHECK(!c.in_shutdown_at(1e-3));
  CHECK(c.termination_on_at(0));
  c.set_te(false, 1e-3);
  CHECK(c.termination_on_at(1e-3 + 99e-6));
  CHECK(!c.termination_on_at(1e-3 + 100e-6));
  CHECK(c.in_shutdown_at(1e-3 + 1e-6));
}

TEST(te_ignored_by_adm_parts_external_termination_counts) {
  Config k = cfg(Part::ADM2682E);
  Core c(k);
  c.set_te(true, 1e-3);
  CHECK(!c.termination_on_at(1));
  k.external_termination = true;
  Core d(k);
  CHECK(d.termination_on_at(0));
}

TEST(adm2682e_has_no_shutdown) {
  Core c(cfg(Part::ADM2682E, false, true));
  CHECK(!c.in_shutdown_at(1));
  c.set_de(true, 1);
  CHECK(c.driver_on_at(1 + 120e-9));
}

TEST(failsafe_rules_per_part) {
  for (Part p : {Part::LTC2855, Part::ADM2682E, Part::ADM2491E}) {
    Core c(cfg(p));
    CHECK(c.receiver_output(Line::High, false, 0) == RxOut::High);
    CHECK(c.receiver_output(Line::Low, false, 0) == RxOut::Low);
    CHECK(c.receiver_output(Line::Floating, false, 0) == RxOut::High);   // open inputs
    CHECK(c.receiver_output(Line::Conflict, false, 0) == RxOut::Indeterminate);
  }
  CHECK(Core(cfg(Part::LTC2855)).receiver_output(Line::Floating, true, 0) == RxOut::High);
  CHECK(Core(cfg(Part::ADM2682E)).receiver_output(Line::Floating, true, 0) == RxOut::High);
  CHECK(Core(cfg(Part::ADM2491E)).receiver_output(Line::Floating, true, 0) == RxOut::Indeterminate);
  Core off(cfg(Part::ADM2682E, false, true));
  CHECK(off.receiver_output(Line::Low, false, 0) == RxOut::HiZ);
  Config hi = cfg(Part::ADM2491E);
  hi.indeterminate_high = true;
  Core h(hi);
  CHECK(h.rx_level(RxOut::Indeterminate));
  CHECK(!Core(cfg(Part::ADM2491E)).rx_level(RxOut::Indeterminate));
}

TEST(adm2491e_vdd2_off) {
  Core c(cfg(Part::ADM2491E, true, false));
  CHECK(c.driver_on_at(0));
  c.set_bus_power(false, 1e-3);
  CHECK(!c.driver_on_at(1e-3));
  CHECK(c.receiver_output(Line::Low, false, 1e-3) == RxOut::High);   // Table 11: RxD high
  SerialFrame on, out;
  CHECK(c.transmit(make_frame('A', kBaud), 2e-3, on) == TxResult::NotSent);
  CHECK(c.receive(make_frame('A', kBaud), 2e-3, nullptr, out) == RxResult::NoBusPower);
  Core a(cfg(Part::ADM2682E, true, false));
  a.set_bus_power(false, 1e-3);                // no VDD2 pin: ignored
  CHECK(a.driver_on_at(1e-3));
}

TEST(transmit_with_de_held_is_unchanged) {
  Core c(cfg(Part::LTC2855, true, false));
  SerialFrame f = make_frame(0x55, kBaud, 8, 'E', 1), on;
  CHECK(c.transmit(f, 1e-3, on) == TxResult::Sent);
  CHECK_EQ(on.data, 0x55);
  CHECK(on.parity_bit == f.parity_bit && on.stop_ok);
  CHECK_EQ(c.tx_count(), 1u);
}

TEST(de_released_mid_character_sets_late_bits_to_one) {
  Core c(cfg(Part::ADM2682E, true, false));
  const SerialFrame f = make_frame(0x00, kBaud);
  const double t_end = 10e-3, ts = t_end - f.duration_s();
  c.set_de(false, ts + 5 * kBit);   // off before data bit 4 (bit slot 5) is sampled
  SerialFrame on;
  CHECK(c.transmit(f, t_end, on) == TxResult::Truncated);
  CHECK_EQ(on.data, 0xF0);
  CHECK_EQ(c.truncated(), 1u);
}

TEST(de_released_during_stop_bit_keeps_data) {
  Core c(cfg(Part::ADM2682E, true, false));
  const SerialFrame f = make_frame(0x41, kBaud);
  const double t_end = 10e-3, ts = t_end - f.duration_s();
  c.set_de(false, ts + 9 * kBit);   // last data bit sent, stop bit undriven
  SerialFrame on;
  CHECK(c.transmit(f, t_end, on) == TxResult::Truncated);
  CHECK_EQ(on.data, 0x41);
  CHECK(on.stop_ok);
}

TEST(parity_slot_undriven) {
  Core c(cfg(Part::ADM2682E, true, false));
  const SerialFrame f = make_frame(0x01, kBaud, 8, 'E', 1);   // parity bit = 1 for even? data has one 1 -> 1
  const double t_end = 10e-3, ts = t_end - f.duration_s();
  c.set_de(false, ts + 9 * kBit);
  SerialFrame on;
  CHECK(c.transmit(f, t_end, on) == TxResult::Truncated);
  CHECK(on.parity_bit);
  CHECK_EQ(on.data, 0x01);
}

TEST(de_late_drops_character) {
  Core c(cfg(Part::ADM2682E, false, false));
  const SerialFrame f = make_frame('X', kBaud);
  const double t_end = 10e-3, ts = t_end - f.duration_s();
  c.set_de(true, ts + kBit);   // driver comes on after the start bit
  SerialFrame on;
  CHECK(c.transmit(f, t_end, on) == TxResult::NotSent);
  CHECK_EQ(c.dropped_tx(), 1u);
}

TEST(ltc2855_first_byte_lost_when_sent_right_after_wake) {
  Core c(cfg(Part::LTC2855, false, true));   // shutdown
  const SerialFrame f = make_frame('X', kBaud);
  const double ts = 10e-3;
  c.set_de(true, ts);                         // DE and the start bit at the same time
  SerialFrame on;
  CHECK(c.transmit(f, ts + f.duration_s(), on) == TxResult::NotSent);   // 8 us wake > half a bit
  const double ts2 = ts + f.duration_s();
  CHECK(c.transmit(f, ts2 + f.duration_s(), on) == TxResult::Sent);
}

TEST(break_cut_short) {
  Core c(cfg(Part::ADM2682E, true, false));
  const SerialFrame b = dt::serial::make_break(20 * kBit, kBaud);
  const double t_end = 10e-3, ts = t_end - b.duration_s();
  c.set_de(false, ts + 5.2 * kBit);
  SerialFrame on;
  CHECK(c.transmit(b, t_end, on) == TxResult::Truncated);
  CHECK(on.break_s < 7 * kBit && on.break_s > 5 * kBit);
}

TEST(collision_between_two_senders) {
  Core rx(cfg(Part::LTC2855));
  int a = 0, b = 0;
  const SerialFrame f1 = make_frame(0x0F, kBaud), f2 = make_frame(0xF3, kBaud);
  SerialFrame out;
  CHECK(rx.receive(f1, 10e-3, &a, out) == RxResult::Delivered);
  CHECK(rx.receive(f2, 10e-3 + 3 * kBit, &b, out) == RxResult::Collision);
  CHECK(!out.stop_ok);
  CHECK_EQ(out.data, 0x03);
  CHECK_EQ(rx.collisions(), 1u);
  // back-to-back characters from one sender, and a later one from the other: no collision
  CHECK(rx.receive(f2, 10e-3 + 13 * kBit, &b, out) == RxResult::Delivered);
  CHECK(rx.receive(f1, 10e-3 + 30 * kBit, &a, out) == RxResult::Delivered);
  CHECK_EQ(rx.collisions(), 1u);
}

TEST(receive_with_receiver_off) {
  Core c(cfg(Part::ADM2682E, false, true));
  SerialFrame out;
  CHECK(c.receive(make_frame('A', kBaud), 1e-3, nullptr, out) == RxResult::ReceiverOff);
  c.set_re_n(false, 2e-3);
  // receiver turns on inside the next character: not received
  CHECK(c.receive(make_frame('B', kBaud), 2e-3 + 5 * kBit, nullptr, out) == RxResult::ReceiverOff);
  CHECK(c.receive(make_frame('C', kBaud), 2e-3 + 20 * kBit, nullptr, out) == RxResult::Delivered);
  CHECK_EQ(c.rx_count(), 1u);
}

TEST(overspeed_warning_once) {
  Core c(cfg(Part::ADM2682E, true, false));
  std::vector<std::string> ev;
  c.publisher().set_local_sink([&](const dt::obs::Event& e) { ev.push_back(e.type); });
  SerialFrame on;
  c.transmit(make_frame('A', 16e6), 1e-3, on);
  c.transmit(make_frame('A', 20e6), 2e-3, on);
  c.transmit(make_frame('A', 20e6), 3e-3, on);
  int n = 0;
  for (auto& e : ev) n += e == "overspeed";
  CHECK_EQ(n, 1);
  Core l(cfg(Part::LTC2855, true, false));
  ev.clear();
  l.publisher().set_local_sink([&](const dt::obs::Event& e) { ev.push_back(e.type); });
  l.transmit(make_frame('A', 20e6), 1e-3, on);
  n = 0;
  for (auto& e : ev) n += e == "overspeed";
  CHECK_EQ(n, 0);
}

int main() { return mt::run_all(); }
