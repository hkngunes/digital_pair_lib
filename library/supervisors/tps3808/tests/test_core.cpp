// TPS3808G01 core tests (no SystemC). Values from SBVS103D / SBVS050N, see VERI_SAYFASI_NOTLARI.md.
#include <stdexcept>
#include <string>
#include <vector>

#include "dt/supervisors/tps3808/tps3808_core.hpp"
#include "mini_test.hpp"

using namespace dt::supervisors::tps3808;

namespace {
// 3.3 V rail, trip ~3.03 V: R1 = 649 kOhm, R2 = 100 kOhm (example_board.yaml).
Config rail33() {
  Config c;
  c.r1_ohm = 649e3;
  c.r2_ohm = 100e3;
  c.vmon_v = 3.3;
  return c;
}
struct Log {
  std::vector<dt::obs::Event> ev;
  void attach(Core& c) { c.publisher().set_local_sink([this](const dt::obs::Event& e) { ev.push_back(e); }); }
  int count(const std::string& type, const std::string& key = "", const std::string& val = "") const {
    int n = 0;
    for (auto& e : ev)
      if (e.type == type && (key.empty() || (e.data.count(key) && e.data.at(key) == val))) ++n;
    return n;
  }
};
}  // namespace

TEST(trip_points_from_divider) {
  Core c(rail33());
  CHECK_NEAR(c.vit(), 0.405, 1e-12);
  CHECK_NEAR(c.trip_falling_v(), 0.405 * (1 + 649.0 / 100.0), 1e-9);   // 3.033 V
  CHECK_NEAR(c.trip_rising_v(), c.trip_falling_v() * 1.015, 1e-9);
  Config d;   // no divider: vmon is SENSE
  CHECK_NEAR(Core(d).trip_falling_v(), 0.405, 1e-12);
  d.vit_error_pct = -1.7;   // worst-case low part [DS 6.5]
  CHECK_NEAR(Core(d).vit(), 0.405 * 0.983, 1e-12);
}

TEST(delay_table_and_equation) {
  CHECK_NEAR(delay_for(Ct::Open, 0, Corner::Typ), 20e-3, 1e-12);
  CHECK_NEAR(delay_for(Ct::Open, 0, Corner::Min), 12e-3, 1e-12);
  CHECK_NEAR(delay_for(Ct::Open, 0, Corner::Max), 29e-3, 1e-12);
  CHECK_NEAR(delay_for(Ct::Vdd, 0, Corner::Typ), 300e-3, 1e-12);
  CHECK_NEAR(delay_for(Ct::Vdd, 0, Corner::Max), 440e-3, 1e-12);
  // Equation 1: 180 nF -> 1.03 s, 130 pF -> 1.25 ms [DS-N 6.6]
  CHECK_NEAR(delay_for(Ct::Capacitor, 180, Corner::Typ), 1.03, 0.005);
  CHECK_NEAR(delay_for(Ct::Capacitor, 0.13, Corner::Typ), 1.25e-3, 0.02e-3);
  CHECK_NEAR(delay_for(Ct::Capacitor, 180, Corner::Min), 0.62, 0.005);
  CHECK_NEAR(delay_for(Ct::Capacitor, 180, Corner::Max), 1.44, 0.01);
  Config c;
  c.delay_s = 0.1;   // measured board value wins
  CHECK_NEAR(Core(c).delay_s(), 0.1, 1e-15);
}

TEST(power_on_reset_then_release) {
  Core c(rail33());
  Log l; l.attach(c);
  c.power_on(0.0);
  CHECK(c.reset_asserted());
  CHECK(c.cause() == Cause::PowerOn);
  CHECK_EQ(c.reset_count(), 1u);
  CHECK_NEAR(c.next_event_s(), 20e-3, 1e-12);
  c.advance(19.9e-3);
  CHECK(c.reset_asserted());
  c.advance(20e-3);
  CHECK(!c.reset_asserted());
  CHECK_EQ(l.count("reset", "state", "released"), 1);
  CHECK_EQ(l.count("reset", "cause", "power_on"), 2);   // asserted + released
}

TEST(rail_below_trip_at_power_on_holds_reset) {
  Config cfg = rail33();
  cfg.vmon_v = 0.0;
  Core c(cfg);
  c.power_on(0.0);
  c.advance(1.0);
  CHECK(c.reset_asserted());
  CHECK(c.next_event_s() < 0);
  c.set_vmon(3.05, 1.0);    // above the falling trip, below the rising trip (3.078 V)
  c.advance(2.0);
  CHECK(c.reset_asserted());
  c.set_vmon(3.3, 2.0);
  CHECK_NEAR(c.release_at_s(), 2.02, 1e-12);
  c.advance(2.02);
  CHECK(!c.reset_asserted());
  CHECK_EQ(c.reset_count(), 1u);
}

TEST(sense_dip_asserts_after_tphl_and_needs_hysteresis) {
  Core c(rail33());
  Log l; l.attach(c);
  c.power_on(0.0);
  c.advance(0.1);
  c.set_vmon(2.9, 0.1);     // brown-out
  CHECK(!c.reset_asserted());
  c.advance(0.1 + 19e-6);
  CHECK(!c.reset_asserted());
  c.advance(0.1 + 20e-6);
  CHECK(c.reset_asserted());
  CHECK(c.cause() == Cause::Sense);
  CHECK_EQ(c.reset_count(), 2u);
  c.set_vmon(3.05, 0.2);    // back above VIT but inside the hysteresis band
  c.advance(0.5);
  CHECK(c.reset_asserted());
  c.set_vmon(3.3, 0.5);
  c.advance(0.52);
  CHECK(!c.reset_asserted());
  CHECK_EQ(l.count("reset", "cause", "sense"), 2);
}

TEST(short_sense_glitch_is_rejected) {
  Core c(rail33());
  Log l; l.attach(c);
  c.power_on(0.0);
  c.advance(0.1);
  c.set_vmon(2.5, 0.1);
  c.set_vmon(3.3, 0.1 + 10e-6);   // 10 us dip < tw = 20 us [DS 6.6]
  c.advance(0.2);
  CHECK(!c.reset_asserted());
  CHECK_EQ(c.reset_count(), 1u);
  CHECK_EQ(l.count("glitch_rejected", "input", "sense"), 1);
}

TEST(dip_during_delay_restarts_delay) {
  Core c(rail33());
  c.power_on(0.0);
  c.advance(10e-3);           // half way through the 20 ms power-on delay
  c.set_vmon(2.9, 10e-3);
  c.set_vmon(3.3, 11e-3);     // 1 ms dip: real brown-out
  CHECK(c.reset_asserted());
  CHECK_NEAR(c.release_at_s(), 31e-3, 1e-12);
  c.advance(20e-3);
  CHECK(c.reset_asserted());
  c.advance(31e-3);
  CHECK(!c.reset_asserted());
  CHECK_EQ(c.reset_count(), 1u);   // never released in between: one assertion
}

TEST(manual_reset) {
  Core c(rail33());
  Log l; l.attach(c);
  c.power_on(0.0);
  c.advance(0.1);
  c.set_mr(true, 0.1);
  CHECK(!c.reset_asserted());
  c.advance(0.1 + 150e-9);
  CHECK(c.reset_asserted());
  CHECK(c.cause() == Cause::ManualReset);
  c.set_mr(false, 0.3);           // held 200 ms, delay counts from release
  CHECK_NEAR(c.release_at_s(), 0.32, 1e-12);
  c.advance(0.32);
  CHECK(!c.reset_asserted());
  c.set_mr(true, 0.5);
  c.set_mr(false, 0.5 + 100e-9);  // 100 ns pulse: shorter than the MR path
  c.advance(0.6);
  CHECK(!c.reset_asserted());
  CHECK_EQ(l.count("glitch_rejected", "input", "mr"), 1);
  CHECK_EQ(c.reset_count(), 2u);
}

TEST(mr_held_keeps_reset_after_rail_returns) {
  Core c(rail33());
  c.power_on(0.0);
  c.set_mr(true, 0.0);
  c.advance(1.0);
  CHECK(c.reset_asserted());
  c.set_vmon(2.0, 1.0);
  c.set_vmon(3.3, 1.5);
  c.advance(2.0);
  CHECK(c.reset_asserted());      // MR still low [DS Table 1]
  c.set_mr(false, 2.0);
  c.advance(2.02);
  CHECK(!c.reset_asserted());
}

TEST(vdd_out_of_range) {
  Core c(rail33());
  Log l; l.attach(c);
  c.power_on(0.0);
  c.advance(0.1);
  c.set_vdd(1.5, 0.1);            // below VDD(min) 1.7 V: asserted at once [DS-N 7.4.2]
  CHECK(c.reset_asserted());
  CHECK(c.cause() == Cause::VddLow);
  CHECK(!c.undefined());
  c.set_vdd(0.5, 0.2);            // below VPOR: undefined, model keeps it asserted [V-6]
  CHECK(c.undefined());
  CHECK(c.reset_asserted());
  c.set_vdd(3.3, 0.3);
  CHECK(!c.undefined());
  c.advance(0.3 + 19e-3);
  CHECK(c.reset_asserted());
  c.advance(0.32);
  CHECK(!c.reset_asserted());
  CHECK_EQ(l.count("vdd_low"), 1);
  CHECK_EQ(l.count("output_undefined"), 1);
}

TEST(lazy_polling_gives_same_result) {
  Core a(rail33()), b(rail33());
  a.power_on(0.0); b.power_on(0.0);
  for (double t = 0; t < 0.05; t += 1e-3) a.advance(t);
  a.set_vmon(2.0, 0.05); b.set_vmon(2.0, 0.05);
  a.set_vmon(3.3, 0.06); b.set_vmon(3.3, 0.06);
  for (double t = 0.06; t <= 0.2; t += 1e-3) a.advance(t);
  b.advance(0.2);
  CHECK_EQ(a.reset_asserted(), b.reset_asserted());
  CHECK_EQ(a.reset_count(), b.reset_count());
  CHECK(!b.reset_asserted());
}

TEST(zero_delays_fire_at_once) {
  Config cfg = rail33();
  cfg.sense_delay_s = 0;
  cfg.mr_delay_s = 0;
  Core c(cfg);
  c.power_on(0.0);
  c.advance(0.1);
  c.set_vmon(2.0, 0.1);
  CHECK(c.reset_asserted());
  c.set_vmon(3.3, 0.2);
  c.advance(0.3);
  c.set_mr(true, 0.3);
  CHECK(c.reset_asserted());
}

TEST(inputs_before_power_on_only_store_values) {
  Core c(rail33());
  c.set_vmon(1.0, 0.0);
  c.set_mr(true, 0.0);
  CHECK(c.next_event_s() < 0);
  c.power_on(0.5);
  c.advance(10.0);
  CHECK(c.reset_asserted());
  c.set_mr(false, 10.0);
  c.set_vmon(3.3, 10.0);
  c.advance(10.02);
  CHECK(!c.reset_asserted());
}

TEST(config_is_checked) {
  auto throws = [](Config c) { try { Core x(c); } catch (const std::invalid_argument&) { return true; } return false; };
  Config c;
  c.r1_ohm = 1e3;   // R2 missing
  CHECK(throws(c));
  c = Config{}; c.ct = Ct::Capacitor; c.ct_nf = 0.05;   // < 100 pF
  CHECK(throws(c));
  c = Config{}; c.hysteresis_pct = -1;
  CHECK(throws(c));
  c = Config{}; c.vpor_v = 2.0;
  CHECK(throws(c));
  CHECK(ct_from_string("vdd") == Ct::Vdd);
  CHECK(corner_from_string("max") == Corner::Max);
  bool bad = false;
  try { ct_from_string("gnd"); } catch (const std::invalid_argument&) { bad = true; }
  CHECK(bad);
}

int main() {
  dt::obs::Hub::instance().set_default_level(dt::obs::Level::Debug);   // glitch events are Debug
  return mt::run_all();
}
