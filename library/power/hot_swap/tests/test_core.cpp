// Hot-swap core tests (TPS2420 defaults).
#include "dt/power/hot_swap/hot_swap_core.hpp"
#include "mini_test.hpp"

using namespace dt::power::hot_swap;

TEST(defaults_are_tps2420) {
  Core c;
  CHECK_NEAR(c.fault_time(), 100e-9 * 38.9e3, 1e-9);   // 3.89 ms with 100 nF
  CHECK_NEAR(c.retry_time(), 0.1, 1e-9);               // 100 ms
  CHECK(c.config().en_active_low);
  CHECK(c.config().fault_mode == FaultMode::Latch);
}

TEST(start_then_power_good) {
  Core c;
  c.set_iload(1.0, 0);
  c.power_on(0);
  CHECK(c.state() == State::Starting);
  CHECK(!c.power_good());
  c.advance(0.5e-3);
  CHECK(!c.power_good());
  c.advance(1e-3);
  CHECK(c.state() == State::On);
  CHECK(c.power_good());
  CHECK(!c.fault());
  CHECK_NEAR(c.vout(), 12.0 - 0.03, 1e-9);
  CHECK_NEAR(c.imon_v(), 1.0 / 61000.0 * 10000.0, 1e-9);
}

TEST(disable_and_uvlo) {
  Core c;
  c.power_on(0);
  c.advance(0.01);
  CHECK(c.power_good());
  c.set_enable(false, 0.02);
  CHECK(c.state() == State::Off);
  CHECK_NEAR(c.vout(), 0.0, 1e-12);
  c.set_enable(true, 0.03);
  c.advance(0.05);
  CHECK(c.power_good());
  c.set_vin(2.75, 0.06);          // above 2.85 - 0.15: still on
  CHECK(c.switch_on());
  c.set_vin(2.6, 0.07);
  CHECK(c.state() == State::Off);
  c.set_vin(2.8, 0.08);           // under the rising threshold
  CHECK(c.state() == State::Off);
  c.set_vin(3.3, 0.09);
  c.advance(0.1);
  CHECK(c.power_good());
}

TEST(overcurrent_latches) {
  Core c;
  c.power_on(0);
  c.advance(0.01);
  c.set_iload(3.0, 0.02);         // over ifault 2 A, under imax 5 A
  CHECK(c.timer_running());
  CHECK(c.power_good());
  c.advance(0.02 + 3.8e-3);
  CHECK(!c.fault());
  c.advance(0.02 + 3.9e-3);
  CHECK(c.fault());
  CHECK(c.state() == State::FaultOff);
  CHECK(!c.power_good());
  c.set_iload(0.5, 0.1);
  c.advance(1.0);
  CHECK(c.state() == State::FaultOff);   // latched
  c.set_enable(false, 1.1);
  CHECK(!c.fault());
  c.set_enable(true, 1.2);
  c.advance(1.3);
  CHECK(c.power_good());
  CHECK_EQ(c.fault_count(), 1u);
}

TEST(short_overload_does_not_trip) {
  Core c;
  c.power_on(0);
  c.advance(0.01);
  c.set_iload(4.0, 0.02);
  c.set_iload(1.0, 0.022);       // 2 ms, under 3.89 ms
  c.advance(0.1);
  CHECK(!c.fault());
  CHECK(c.power_good());
}

TEST(current_limit_sags_rail) {
  Core c;
  c.power_on(0);
  c.advance(0.01);
  c.set_iload(10.0, 0.02);
  CHECK_NEAR(c.iout(), 5.0, 1e-12);
  CHECK_NEAR(c.vout(), 6.0, 1e-9);
  CHECK(!c.power_good());
  c.advance(0.03);
  CHECK(c.fault());
}

TEST(retry_mode_duty_cycle) {
  Config cfg;
  cfg.fault_mode = FaultMode::Retry;
  Core c(cfg);
  c.power_on(0);
  c.advance(0.01);
  c.set_iload(3.0, 0.02);
  c.advance(0.024);
  CHECK(c.fault());
  const double t_trip = 0.02 + c.fault_time();
  c.advance(t_trip + 0.0999);
  CHECK(c.state() == State::FaultOff);
  c.advance(t_trip + 0.1);
  CHECK(!c.fault());               // retry clears FLT [H-7]
  CHECK(c.state() == State::Starting);
  c.advance(t_trip + 0.1 + c.fault_time());   // still overloaded: trips again
  CHECK(c.fault());
  CHECK_EQ(c.fault_count(), 2u);
  c.set_iload(0.5, t_trip + 0.15);
  c.advance(t_trip + 0.3);
  CHECK(c.power_good());
}

TEST(start_longer_than_fault_time_fails) {
  Config cfg;
  cfg.start_time_s = 5e-3;        // inrush 5 ms, timer 3.89 ms
  Core c(cfg);
  c.power_on(0);
  c.advance(0.01);
  CHECK(c.fault());
  CHECK(!c.power_good());
}

TEST(thermal_shutdown) {
  Core c;
  c.power_on(0);
  c.advance(0.01);
  c.set_overtemp(true, 0.02);
  CHECK(c.fault());
  CHECK(!c.switch_on());
  c.set_overtemp(false, 0.03);
  c.advance(0.5);
  CHECK(c.fault());               // latch mode: stays off
}

TEST(bad_params_throw) {
  bool threw = false;
  Config cfg;
  cfg.imax_a = 1.0;
  try { Core c(cfg); } catch (const std::exception&) { threw = true; }
  CHECK(threw);
  threw = false;
  try { fault_mode_from_string("auto"); } catch (const std::exception&) { threw = true; }
  CHECK(threw);
}

int main() { return mt::run_all(); }
