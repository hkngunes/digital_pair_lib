// SPDX-License-Identifier: Apache-2.0
// LTC6993 core tests (no SystemC). Values from the datasheet [DS] unless marked [L-n].
#include "dt/timers/ltc6993/ltc6993_core.hpp"

#include <stdexcept>
#include <string>
#include <vector>

#include "mini_test.hpp"

using namespace dt::timers::ltc6993;

namespace {
struct Log {
  std::vector<dt::obs::Event> ev;
  void attach(Core& c) { c.publisher().set_local_sink([this](const dt::obs::Event& e) { ev.push_back(e); }); }
  int count(const std::string& type) const {
    int n = 0;
    for (auto& e : ev) n += e.type == type;
    return n;
  }
};

// Default part: LTC6993-2, DIVCODE 5 (1M / 523k), RSET 154k.
constexpr double kTout = 32768 * 154e3 / 50e3 * 1e-6;   // 100.925 ms
constexpr double kTstart = 500 * 154e3 / 50e3 * 1e-6;   // 1.54 ms
constexpr double kTpd = 17e-9;

// Started core with TRIG low.
Core started(Config c = Config{}) {
  Core k(c);
  k.trig(false, 0.0);
  k.advance(0.01);
  return k;
}
void kick(Core& k, double t) { k.trig(true, t); k.trig(false, t + 1e-6); }   // 1 us high pulse
}  // namespace

TEST(divcode_table) {
  // [DS Table 1]: R1/R2 recommendations land in the middle of their code band.
  const double r1[16] = {0, 976, 976, 1000, 1000, 1000, 1000, 1000, 887, 681, 523, 392, 280, 182, 102, 0};
  const double r2[16] = {1, 102, 182, 280, 392, 523, 681, 887, 1000, 1000, 1000, 1000, 1000, 976, 976, 1};
  const uint32_t nd[8] = {1, 8, 64, 512, 4096, 32768, 262144, 2097152};
  for (int c = 0; c < 16; ++c) {
    const double ratio = c == 0 ? 0.0 : (c == 15 ? 1.0 : r2[c] / (r1[c] + r2[c]));
    CHECK_EQ(divcode_for_ratio(ratio), c);
    if (c > 0 && c < 15) CHECK_NEAR(ratio, nominal_ratio(c), 0.005);
    CHECK_EQ(ndiv_for(c), nd[c < 8 ? c : 15 - c]);
    CHECK_EQ(pol_for(c), c >= 8);
  }
}

TEST(default_part_is_100ms) {
  Core k;
  k.advance(0);
  CHECK_EQ(k.divcode(), 5);
  CHECK_EQ(k.ndiv(), 32768u);
  CHECK(!k.pol());
  CHECK_NEAR(k.tmaster_s(), 3.08e-6, 1e-12);
  CHECK_NEAR(k.tout_nominal_s(), kTout, 1e-12);
  CHECK_NEAR(k.startup_time_s(), kTstart, 1e-12);
}

TEST(startup_holds_out_low_and_ignores_trig) {
  Core k;
  Log log; log.attach(k);
  k.trig(false, 0.0);
  k.trig(true, 0.5e-3);             // during tSTART: ignored [DS]
  k.advance(kTstart - 1e-6);
  CHECK(!k.started());
  CHECK(!k.pin_level());
  CHECK(!k.active());
  CHECK_EQ(k.ignored_triggers(), 1u);
  k.advance(kTstart + 1e-6);
  CHECK(k.started());
  CHECK(!k.pin_level());            // POL = 0 stays low
  CHECK_EQ(log.count("startup_done"), 1);
  CHECK_EQ(k.pulses(), 0u);         // TRIG already high at the end of start-up: no edge [L-4]
}

TEST(single_pulse_width_and_delay) {
  Core k = started();
  Log log; log.attach(k);
  const double t0 = 0.02;
  k.trig(true, t0);
  k.advance(t0 + kTpd / 2);
  CHECK(!k.pin_level());            // tPD not elapsed yet
  k.advance(t0 + kTpd + 1e-9);
  CHECK(k.pin_level());
  k.trig(false, t0 + 1e-6);
  k.advance(t0 + kTpd + kTout - 1e-6);
  CHECK(k.pin_level());
  k.advance(t0 + kTpd + kTout + 1e-6);
  CHECK(!k.pin_level());
  CHECK_NEAR(k.last_pulse_width_s(), kTout, 1e-12);
  CHECK_EQ(k.timeouts(), 1u);
  CHECK_EQ(log.count("pulse"), 2);
}

TEST(next_event_points_at_edges) {
  Core k = started();
  k.trig(true, 0.02);
  CHECK_NEAR(k.next_event_s(), 0.02 + kTpd, 1e-15);
  k.advance(0.03);
  CHECK_NEAR(k.next_event_s(), 0.02 + kTout, 1e-12);   // internal end, pin follows tPD later
  k.advance(0.02 + kTout);
  CHECK_NEAR(k.next_event_s(), 0.02 + kTout + kTpd, 1e-12);
  k.advance(0.5);
  CHECK(k.next_event_s() < 0);
}

TEST(watchdog_kicks_keep_out_active) {
  Core k = started();
  Log log; log.attach(k);
  double t = 0.02;
  for (int i = 0; i < 20; ++i, t += 0.050) {   // 50 ms kicks < 100.9 ms timeout
    kick(k, t);
    k.advance(t + 0.049);
    CHECK(k.pin_level());
  }
  const double last = t - 0.050;
  CHECK_EQ(k.pulses(), 1u);
  CHECK_EQ(k.retriggers(), 19u);
  CHECK_EQ(k.timeouts(), 0u);
  k.advance(last + kTout + kTpd - 1e-6);
  CHECK(k.pin_level());
  k.advance(last + kTout + kTpd + 1e-6);   // kicks stopped: timeout tOUT after the last edge [DS]
  CHECK(!k.pin_level());
  CHECK_EQ(k.timeouts(), 1u);
  CHECK_NEAR(k.last_pulse_width_s(), last - 0.02 + kTout, 1e-9);
}

TEST(slow_kicks_time_out_between) {
  Core k = started();
  kick(k, 0.02);
  kick(k, 0.20);                    // 180 ms > tOUT: first pulse ended, new one starts
  CHECK_EQ(k.pulses(), 2u);
  CHECK_EQ(k.timeouts(), 1u);
  CHECK_EQ(k.retriggers(), 0u);
}

TEST(edge_sense_per_variant) {
  Config c;
  Core k2 = started(c);
  k2.trig(true, 0.02);
  k2.trig(false, 0.08);             // falling edge does not retrigger -2
  k2.advance(0.02 + kTout + 1e-6);
  CHECK(!k2.active());

  c.variant = 4;                    // falling edge, retriggerable
  Core k4(c);
  k4.trig(true, 0.0);
  k4.advance(0.01);
  k4.trig(false, 0.02);
  CHECK(k4.active());
  k4.trig(true, 0.05);
  k4.trig(false, 0.08);             // retrigger
  CHECK_EQ(k4.retriggers(), 1u);
  k4.advance(0.08 + kTout - 1e-6);
  CHECK(k4.active());
  k4.advance(0.08 + kTout + 1e-6);
  CHECK(!k4.active());
}

TEST(non_retriggerable_ignores_edges) {
  Config c;
  c.variant = 1;
  Core k = started(c);
  kick(k, 0.02);
  kick(k, 0.07);                    // inside the pulse: ignored [DS]
  CHECK_EQ(k.ignored_triggers(), 1u);
  k.advance(0.02 + kTout + 1e-6);
  CHECK(!k.active());
  CHECK_NEAR(k.last_pulse_width_s(), kTout, 1e-12);
  kick(k, 0.02 + kTout + 2e-6);     // re-armed after the pulse (tARM < 0) [DS]
  CHECK(k.active());

  c.variant = 3;                    // falling edge, non-retriggerable
  Core k3(c);
  k3.trig(true, 0.0);
  k3.advance(0.01);
  k3.trig(false, 0.02);
  CHECK(k3.active());
}

TEST(pol1_idles_high_and_pulses_low) {
  Config c;
  c.div_r1_ohm = 523e3;             // DIVCODE 10: NDIV 32768, POL 1 [DS Table 1]
  c.div_r2_ohm = 1000e3;
  Core k(c);
  k.trig(false, 0.0);
  k.advance(kTstart - 1e-6);
  CHECK(!k.pin_level());            // held low during start-up [DS]
  k.advance(kTstart + 1e-6);
  CHECK_EQ(k.divcode(), 10);
  CHECK(k.pin_level());             // POL = 1: high after start-up [DS]
  kick(k, 0.02);
  k.advance(0.021);
  CHECK(!k.pin_level());
  k.advance(0.02 + kTout + 1e-6);
  CHECK(k.pin_level());
}

TEST(retrigger_spacing) {
  Core k = started();
  Log log; log.attach(k);
  k.trig(true, 0.02);
  k.trig(false, 0.02 + 10e-9);
  k.trig(true, 0.02 + 30e-9);       // 30 ns < tRETRIG 50 ns (NDIV > 1) [DS]
  CHECK_EQ(k.retriggers(), 0u);
  CHECK_EQ(log.count("retrig_too_fast"), 1);
  k.trig(false, 0.02 + 40e-9);
  k.trig(true, 0.02 + 100e-9);      // 100 ns: recognised
  CHECK_EQ(k.retriggers(), 1u);
}

TEST(trig_too_short_warns) {
  Core k = started();
  Log log; log.attach(k);
  k.trig(true, 0.02);
  k.trig(false, 0.02 + 2e-9);       // 2 ns < tWIDTH 5 ns [DS]: kept, warned [L-5]
  CHECK_EQ(log.count("trig_too_short"), 1);
  CHECK(k.active());
}

TEST(rset_change_mid_pulse) {
  Core k = started();
  kick(k, 0.02);
  k.advance(0.02 + kTout / 2);
  k.set_rset(308e3, 0.02 + kTout / 2);   // twice RSET: second half runs twice as long [L-6]
  k.advance(0.02 + kTout * 1.5 + 1e-6);
  CHECK(!k.active());
  CHECK_NEAR(k.last_pulse_width_s(), kTout * 1.5, 1e-9);
}

TEST(open_set_resistor_freezes_pulse) {
  Core k = started();
  Log log; log.attach(k);
  kick(k, 0.02);
  k.set_rset(10e6, 0.03);           // ISET = 100 nA < 500 nA: oscillator stops [DS]
  CHECK_EQ(log.count("set_stalled"), 1);
  k.advance(5.0);
  CHECK(k.active());
  CHECK(k.stalled());
  CHECK(k.next_event_s() < 0);
  k.set_rset(154e3, 5.0);           // repaired: the remaining (tOUT - 10 ms) runs again
  k.advance(5.0 + kTout - 0.010 + 1e-6);
  CHECK(!k.active());
}

TEST(divcode_change_delay) {
  Core k = started();
  Log log; log.attach(k);
  k.set_div_ratio(nominal_ratio(4), 0.02);   // DIVCODE 5 -> 4: tDIVCODE = 16 * 7 * tMASTER [DS]
  const double tdiv = 16 * 7 * 3.08e-6;
  k.advance(0.02 + tdiv - 1e-7);
  CHECK_EQ(k.divcode(), 5);
  k.advance(0.02 + tdiv + 1e-7);
  CHECK_EQ(k.divcode(), 4);
  CHECK_NEAR(k.tout_nominal_s(), 4096 * 3.08e-6, 1e-12);
  CHECK_EQ(log.count("divcode_change"), 1);

  // A pulse running during the change lands between old and new width [DS][L-7].
  Core m = started();
  kick(m, 0.02);
  m.set_divcode(6, 0.02);           // 8x longer, applied after 16 * 7 * tMASTER
  m.advance(2.0);
  CHECK(!m.active());
  CHECK(m.last_pulse_width_s() > kTout);
  CHECK(m.last_pulse_width_s() < kTout * 8);
}

TEST(pol_change_flips_idle_level) {
  Core k = started();
  CHECK(!k.pin_level());
  k.set_divcode(10, 0.02);
  k.advance(0.1);
  CHECK(k.pol());
  CHECK(k.pin_level());
}

TEST(tout_override_and_error) {
  Config c;
  c.tout_s = 0.100;
  c.tout_error_pct = 2.0;
  Core k = started(c);
  kick(k, 0.02);
  k.advance(0.5);
  CHECK_NEAR(k.last_pulse_width_s(), 0.102, 1e-12);
  CHECK_NEAR(k.tmaster_s(), 0.100 / 32768, 1e-15);
}

TEST(power_cycle) {
  Core k = started();
  Log log; log.attach(k);
  kick(k, 0.02);
  k.advance(0.03);
  CHECK(k.pin_level());
  k.power(false, 0.03);
  CHECK(!k.pin_level());            // [L-9]
  CHECK(!k.active());
  kick(k, 0.04);
  CHECK_EQ(k.pulses(), 1u);
  k.power(true, 0.05);
  k.advance(0.05 + kTstart + 1e-6);
  CHECK(k.started());
  kick(k, 0.06);
  CHECK_EQ(k.pulses(), 2u);
}

TEST(supply_voltage) {
  Config c;
  c.powered_at_start = false;
  Core k(c);
  Log log; log.attach(k);
  k.trig(false, 0.0);
  k.advance(0.01);
  CHECK(!k.powered());
  k.set_supply_v(1.8, 0.01);        // below POR
  CHECK(!k.powered());
  k.set_supply_v(2.0, 0.02);        // above POR, below 2.25 V operating range [DS]
  CHECK(k.powered());
  CHECK_EQ(log.count("supply_out_of_range"), 1);
  k.set_supply_v(3.3, 0.03);
  k.advance(0.03 + kTstart);
  CHECK(k.started());               // start-up counted from the POR crossing at 20 ms
  k.set_supply_v(1.0, 0.04);
  CHECK(!k.powered());
}

TEST(config_warnings) {
  Config c;
  c.rset_ohm = 40e3;                // below 50k [DS]
  c.div_r1_ohm = 1000e3;
  c.div_r2_ohm = 470e3;             // ratio 0.320: code 5 but 0.024 from 0.34375 [DS Table 1]
  Core k(c);
  Log log; log.attach(k);
  k.advance(0.1);
  CHECK_EQ(log.count("rset_out_of_range"), 1);
  CHECK_EQ(log.count("div_marginal"), 1);
  CHECK_EQ(k.divcode(), 5);
}

TEST(lazy_evaluation_same_result) {
  Core a = started(), b = started();
  for (double t = 0.02; t < 0.3; t += 0.06) { kick(a, t); kick(b, t); }
  for (double t = 0.3; t < 1.0; t += 1e-4) a.advance(t);
  b.advance(1.0);
  a.advance(1.0);
  CHECK_EQ(a.timeouts(), b.timeouts());
  CHECK_NEAR(a.last_pulse_width_s(), b.last_pulse_width_s(), 1e-12);
  CHECK_EQ(a.pin_level(), b.pin_level());
}

TEST(invalid_config_throws) {
  Config c;
  c.variant = 5;
  bool threw = false;
  try { Core k(c); } catch (const std::invalid_argument&) { threw = true; }
  CHECK(threw);
}

int main() { return mt::run_all(); }
