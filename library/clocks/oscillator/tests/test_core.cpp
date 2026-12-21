// Oscillator core tests (XO32025UITA defaults, 25 MHz).
#include "dt/clocks/oscillator/oscillator_core.hpp"
#include "mini_test.hpp"

using namespace dt::clocks::oscillator;

TEST(defaults_are_xo32025uita) {
  Core c;
  CHECK_NEAR(c.config().stability_ppm, 25.0, 1e-12);
  CHECK_NEAR(c.config().startup_s, 5e-3, 1e-12);
  CHECK_NEAR(c.config().vdd_min_v, 2.97, 1e-12);
  CHECK_NEAR(c.frequency(), 25e6, 1e-6);
}

TEST(startup_time) {
  Core c;
  c.power_on(0);
  CHECK_NEAR(c.clk_hz(), 0.0, 0);
  CHECK_NEAR(c.next_event_s(), 5e-3, 1e-12);
  c.advance(4.9e-3);
  CHECK(!c.running());
  c.advance(5e-3);
  CHECK(c.running());
  CHECK_NEAR(c.clk_hz(), 25e6, 1e-6);
  CHECK_EQ(c.starts(), 1u);
}

TEST(tristate_enable_is_fast) {
  Core c;
  c.power_on(0);
  c.advance(0.01);
  c.set_enable(false, 0.02);
  CHECK(c.running());                  // enable_time_s not over
  c.advance(0.02 + 100e-9);
  CHECK(!c.running());
  CHECK(c.oscillating());              // crystal keeps running
  c.set_enable(true, 0.03);
  c.advance(0.03 + 100e-9);
  CHECK(c.running());
  CHECK_EQ(c.starts(), 1u);
  c.set_enable(false, 0.04);
  c.set_enable(true, 0.04 + 50e-9);    // glitch shorter than enable time
  c.advance(0.05);
  CHECK(c.running());
}

TEST(standby_restarts_crystal) {
  Config cfg;
  cfg.enable_mode = EnableMode::Standby;
  Core c(cfg);
  c.power_on(0);
  c.advance(0.01);
  c.set_enable(false, 0.02);
  CHECK(!c.running());
  CHECK(!c.oscillating());
  c.set_enable(true, 0.03);
  c.advance(0.03 + 4e-3);
  CHECK(!c.running());
  c.advance(0.03 + 5e-3);
  CHECK(c.running());
  CHECK_EQ(c.starts(), 2u);
}

TEST(disabled_at_power_on) {
  Config cfg;
  cfg.enabled = false;
  Core c(cfg);
  c.power_on(0);
  c.advance(0.1);
  CHECK(!c.running());
  c.set_enable(true, 0.2);
  c.advance(0.2 + 100e-9);
  CHECK(c.running());
}

TEST(supply_drop_and_return) {
  Core c;
  c.power_on(0);
  c.advance(0.01);
  c.set_vdd(2.5, 0.02);
  CHECK(!c.running());
  c.set_vdd(3.3, 0.03);
  c.advance(0.03 + 4.9e-3);
  CHECK(!c.running());
  c.advance(0.03 + 5e-3);
  CHECK(c.running());
}

TEST(ppm_and_corners) {
  Config cfg;
  cfg.freq_hz = 50e6;
  cfg.corner = Corner::Max;
  Core c(cfg);
  CHECK_NEAR(c.frequency(), 50e6 * (1 + 25e-6), 1e-6);
  Config lo = cfg;
  lo.corner = Corner::Min;
  lo.ppm_offset = 5;
  Core d(lo);
  CHECK_NEAR(d.frequency(), 50e6 * (1 - 20e-6), 1e-6);
  Core e;
  e.power_on(0);
  e.advance(1);
  e.set_ppm(-10, 2);
  CHECK_NEAR(e.clk_hz(), 25e6 * (1 - 10e-6), 1e-6);
}

TEST(bad_params_throw) {
  bool threw = false;
  Config cfg;
  cfg.freq_hz = 0;
  try { Core c(cfg); } catch (const std::exception&) { threw = true; }
  CHECK(threw);
  threw = false;
  try { enable_mode_from_string("sleep"); } catch (const std::exception&) { threw = true; }
  CHECK(threw);
}

int main() { return mt::run_all(); }
