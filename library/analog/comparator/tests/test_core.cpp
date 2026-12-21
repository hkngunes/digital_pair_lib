// Comparator core tests (TLV3011 defaults).
#include "dt/analog/comparator/comparator_core.hpp"
#include "mini_test.hpp"

using namespace dt::analog::comparator;

TEST(defaults_are_tlv3011) {
  Core c;
  CHECK(c.config().output == Output::OpenDrain);
  CHECK_NEAR(c.vref(), 1.242, 1e-9);
  CHECK_NEAR(c.config().tpd_lh_s, 12e-6, 1e-12);
  CHECK_NEAR(c.config().tpd_hl_s, 13.5e-6, 1e-12);
  CHECK_NEAR(c.config().hysteresis_v, 0.0, 1e-12);
}

TEST(output_follows_inputs_after_delay) {
  Core c;
  c.set_in_n(1.0, 0);
  c.set_in_p(0.5, 0);
  c.power_on(0);
  CHECK(!c.out_high());
  c.set_in_p(1.5, 1e-3);
  CHECK(!c.out_high());                        // still inside tPLH
  CHECK_NEAR(c.next_event_s(), 1e-3 + 12e-6, 1e-12);
  c.advance(1e-3 + 11e-6);
  CHECK(!c.out_high());
  c.advance(1e-3 + 12e-6);
  CHECK(c.out_high());
  c.set_in_p(0.2, 2e-3);
  c.advance(2e-3 + 13e-6);
  CHECK(c.out_high());
  c.advance(2e-3 + 13.5e-6);
  CHECK(!c.out_high());
  CHECK_EQ(c.toggles(), 2u);
}

TEST(short_pulse_is_filtered) {
  Core c;
  c.set_in_n(1.0, 0);
  c.power_on(0);
  c.set_in_p(2.0, 1e-3);
  c.set_in_p(0.0, 1e-3 + 5e-6);   // back before 12 us
  c.advance(1e-3 + 50e-6);
  CHECK(!c.out_high());
  CHECK_EQ(c.toggles(), 0u);
  CHECK(c.next_event_s() < 0);
}

TEST(ref_on_in_n_rail_monitor) {
  // 3.3 V rail through 100k/100k on IN+, REF on IN-: trips at 2.484 V on the rail.
  Config cfg;
  cfg.ref_to = RefTo::InN;
  cfg.in_p_scale = 0.5;
  Core c(cfg);
  c.set_in_p(3.3, 0);
  c.power_on(0);
  CHECK(c.out_high());
  c.set_in_p(2.5, 1e-3); c.advance(1);
  CHECK(c.out_high());
  c.set_in_p(2.47, 2); c.advance(3);
  CHECK(!c.out_high());
}

TEST(ref_on_in_p_inverts) {
  Config cfg;
  cfg.ref_to = RefTo::InP;
  Core c(cfg);
  c.set_in_n(0.0, 0);
  c.power_on(0);
  CHECK(c.out_high());            // 1.242 > 0
  c.set_in_n(2.0, 1e-3); c.advance(1);
  CHECK(!c.out_high());
}

TEST(hysteresis_and_offset) {
  Config cfg;
  cfg.ref_to = RefTo::InN;
  cfg.hysteresis_v = 0.02;        // +-10 mV around VREF
  Core c(cfg);
  c.power_on(0);
  c.set_in_p(1.25, 0.1); c.advance(1);
  CHECK(!c.out_high());           // 1.25 < 1.242 + 0.01
  c.set_in_p(1.26, 1.1); c.advance(2);
  CHECK(c.out_high());
  c.set_in_p(1.235, 2.1); c.advance(3);
  CHECK(c.out_high());            // 1.235 > 1.242 - 0.01
  c.set_in_p(1.23, 3.1); c.advance(4);
  CHECK(!c.out_high());

  Config o;
  o.ref_to = RefTo::InN;
  o.offset_v = 0.015;
  Core d(o);
  d.set_in_p(1.25, 0);
  d.power_on(0);
  CHECK(!d.out_high());           // 1.25 < 1.242 + 0.015
}

TEST(vref_corner) {
  Config cfg;
  cfg.vref_error_pct = -2.7;
  Core c(cfg);
  CHECK_NEAR(c.vref(), 1.242 * 0.973, 1e-9);
}

TEST(supply_low_releases_open_drain) {
  Config cfg;
  cfg.ref_to = RefTo::InN;
  Core c(cfg);
  c.power_on(0);
  CHECK(!c.out_high());
  c.set_vdd(1.0, 1e-3);
  CHECK(!c.powered());
  CHECK(c.out_high());            // open drain released, the pull-up wins [C-3]
  c.set_vdd(3.3, 2e-3);
  CHECK(c.powered());
  c.advance(3e-3);
  CHECK(!c.out_high());

  Config pp = cfg;
  pp.output = Output::PushPull;
  Core d(pp);
  d.set_in_p(3.0, 0);
  d.power_on(0);
  CHECK(d.out_high());
  d.set_vdd(1.0, 1e-3);
  CHECK(!d.out_high());           // push-pull: no supply, no high
}

TEST(bad_params_throw) {
  bool threw = false;
  try { output_from_string("totem"); } catch (const std::exception&) { threw = true; }
  CHECK(threw);
  threw = false;
  Config cfg;
  cfg.vref_v = 0;
  cfg.ref_to = RefTo::InN;
  try { Core c(cfg); } catch (const std::exception&) { threw = true; }
  CHECK(threw);
}

int main() { return mt::run_all(); }
