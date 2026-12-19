// SPDX-License-Identifier: Apache-2.0
// Unit tests for the TM4C123 PWM core (no SystemC).
#include <vector>

#include "dt/soc/tm4c123/pwm/pwm_core.hpp"
#include "mini_test.hpp"

using namespace dt::soc::tm4c123::pwm;

namespace {
constexpr uint32_t G0 = GEN_BASE, G1 = GEN_BASE + GEN_STRIDE;
constexpr Ps US = 1000000;  // 1 us in ps

struct Edge { unsigned out; bool level; Ps t; };

struct Fixture {
  Core c;
  std::vector<Edge> edges;
  std::vector<std::pair<unsigned, Ps>> trig;
  std::vector<std::pair<unsigned, bool>> irq;
  bool fault_irq = false;
  explicit Fixture(double hz = 16e6) : c(Config{0, hz, true}) {
    c.on_pin = [this](unsigned o, bool l, Ps t) { edges.push_back({o, l, t}); };
    c.on_trigger = [this](unsigned g, Ps t) { trig.emplace_back(g, t); };
    c.on_gen_irq = [this](unsigned g, bool l, Ps) { irq.emplace_back(g, l); };
    c.on_fault_irq = [this](bool l, Ps) { fault_irq = l; };
  }
  // Run like the SystemC wrapper: jump from deadline to deadline.
  void run_until(Ps t) {
    for (int i = 0; i < 100000; ++i) {
      const Ps d = c.next_deadline();
      if (d == kNever || d > t) break;
      c.advance(d);
    }
    c.advance(t);
  }
  // TivaWare-like setup: PWMGenConfigure(DOWN or UP_DOWN), PeriodSet, PulseWidthSet, enable.
  void setup_gen0(bool updown, uint32_t period, uint32_t width, Ps now = 0) {
    c.write(G0 + X_CTL, updown ? XCTL_MODE : 0, now);
    if (updown) {
      c.write(G0 + X_GENA, (3u << ACT_CMPAU_S) | (2u << ACT_CMPAD_S), now);
      c.write(G0 + X_GENB, (3u << ACT_CMPBU_S) | (2u << ACT_CMPBD_S), now);
      c.write(G0 + X_LOAD, period / 2, now);
      c.write(G0 + X_CMPA, period / 2 - width / 2, now);
    } else {
      c.write(G0 + X_GENA, (3u << ACT_LOAD_S) | (2u << ACT_CMPAD_S), now);
      c.write(G0 + X_GENB, (3u << ACT_LOAD_S) | (2u << ACT_CMPBD_S), now);
      c.write(G0 + X_LOAD, period - 1, now);
      c.write(G0 + X_CMPA, period - 1 - width, now);
    }
    c.write(G0 + X_CTL, c.read(G0 + X_CTL, now) | XCTL_ENABLE, now);
    c.write(ENABLE, 1, now);
  }
};
}  // namespace

TEST(reset_values_and_map) {
  Core c;
  CHECK_EQ(c.read(PP, 0), RESET_PP);
  CHECK_EQ(c.read(CTL, 0), 0u);
  CHECK_EQ(c.read(G0 + X_LOAD, 0), 0u);
  CHECK(c.has_register(0x0C0 + X_DBFALL));
  CHECK(c.has_register(0x980 + X_FLTSTAT1));
  CHECK(!c.has_register(0x02C));
  CHECK(!c.has_register(0x80C));
  CHECK_STR(c.output_name(5), "M0PWM5");
  for (unsigned i = 0; i < kOutputs; ++i) CHECK(!c.pin(i));
}

TEST(count_down_waveform_tivaware_style) {
  Fixture f;  // 16 MHz PWM clock: tick 62.5 ns
  f.setup_gen0(false, 400, 100);  // 40 kHz, 25 %
  CHECK_NEAR(f.c.summary(0).duty, 0.25, 1e-9);
  CHECK_NEAR(f.c.summary(0).freq_hz, 40000.0, 1e-6);
  f.run_until(100 * US);
  // First load event one tick after enable, then every 400 ticks (25 us).
  std::vector<Edge> e0;
  for (auto& e : f.edges) if (e.out == 0) e0.push_back(e);
  CHECK(e0.size() >= 6);
  CHECK(e0[0].level);
  CHECK_EQ(e0[0].t, (Ps)62500);
  CHECK(!e0[1].level);
  CHECK_EQ(e0[1].t - e0[0].t, (Ps)(100 * 62500));    // high for 100 ticks
  CHECK_EQ(e0[2].t - e0[0].t, (Ps)(400 * 62500));    // period
  CHECK(!f.c.pin(1));                                  // output 1 not enabled
}

TEST(count_updown_centered) {
  Fixture f;
  f.setup_gen0(true, 400, 100);
  CHECK_NEAR(f.c.summary(0).duty, 0.25, 1e-9);
  CHECK_NEAR(f.c.summary(0).freq_hz, 40000.0, 1e-6);
  f.run_until(60 * US);
  // Up crossing of CMPA=150 at tick 150, down crossing at tick 250.
  CHECK(f.edges.size() >= 2);
  CHECK(f.edges[0].level);
  CHECK_EQ(f.edges[0].t, (Ps)(150 * 62500));
  CHECK_EQ(f.edges[1].t, (Ps)(250 * 62500));
}

TEST(count_register_reads) {
  Fixture f;
  f.setup_gen0(false, 1000, 10);
  // 100 ticks after enable: first tick loads 999, then 99 down -> 900.
  CHECK_EQ(f.c.read(G0 + X_COUNT, 100 * 62500), 900u);
  Fixture u;
  u.setup_gen0(true, 1000, 10);
  CHECK_EQ(u.c.read(G0 + X_COUNT, 600 * 62500), 400u);  // up to 500 then down 100
}

TEST(local_sync_update_at_zero) {
  Fixture f;
  f.setup_gen0(false, 400, 100);
  f.run_until(30 * US);                       // inside 2nd period (zero at 25 us)
  f.c.write(G0 + X_CMPA, 399 - 200, 30 * US);  // new width 200, pending
  CHECK_EQ(f.c.read(G0 + X_CMPA, 30 * US), 199u);   // reads the written value [P-3]
  CHECK_NEAR(f.c.summary(0).duty, 0.25, 1e-9);      // still old
  f.run_until(51 * US);                        // zero at tick 801 = 50.0625 us
  CHECK_NEAR(f.c.summary(0).duty, 0.5, 1e-9);
}

TEST(global_sync_waits_for_globalsync) {
  Fixture f;
  f.c.write(G0 + X_CTL, XCTL_CMPAUPD | XCTL_LOADUPD, 0);
  f.c.write(G0 + X_GENA, (3u << ACT_LOAD_S) | (2u << ACT_CMPAD_S), 0);
  f.c.write(G0 + X_LOAD, 399, 0);
  f.c.write(G0 + X_CMPA, 299, 0);
  f.c.write(G0 + X_CTL, XCTL_CMPAUPD | XCTL_LOADUPD | XCTL_ENABLE, 0);
  f.c.write(ENABLE, 1, 0);
  CHECK_NEAR(f.c.summary(0).duty, 0.25, 1e-9);
  f.c.write(G0 + X_CMPA, 199, 10 * US);
  f.run_until(80 * US);
  CHECK_NEAR(f.c.summary(0).duty, 0.25, 1e-9);  // no GLOBALSYNC yet
  f.c.write(CTL, 1, 80 * US);
  CHECK_EQ(f.c.read(CTL, 80 * US), 1u);
  f.run_until(110 * US);
  CHECK_EQ(f.c.read(CTL, 110 * US), 0u);         // cleared when applied
  CHECK_NEAR(f.c.summary(0).duty, 0.5, 1e-9);
}

TEST(interrupts_and_clear) {
  Fixture f;
  f.setup_gen0(false, 400, 100);
  f.c.write(G0 + X_INTEN, EV_ZERO, 0);
  f.run_until(20 * US);
  CHECK_EQ(f.c.read(G0 + X_RIS, 20 * US) & EV_LOAD, EV_LOAD);  // RIS without INTEN [P-12]
  CHECK(!f.c.gen_irq_level(0));                     // zero not reached yet (at 25.06 us)
  f.run_until(26 * US);
  CHECK(!f.c.gen_irq_level(0));                     // global INTPWM0 not set [P-11]
  CHECK_EQ(f.c.read(RIS, 26 * US) & 1u, 1u);
  f.c.write(INTEN, 1, 26 * US);
  CHECK(f.c.gen_irq_level(0));
  CHECK_EQ(f.c.read(ISC, 26 * US), 1u);
  CHECK_EQ(f.c.read(G0 + X_ISC, 26 * US), EV_ZERO);
  f.c.write(G0 + X_ISC, EV_ZERO, 26 * US);
  CHECK(!f.c.gen_irq_level(0));
  f.run_until(51 * US);
  CHECK(f.c.gen_irq_level(0));
}

TEST(adc_trigger_each_period) {
  Fixture f;
  f.setup_gen0(false, 400, 100);
  f.c.write(G0 + X_INTEN, EV_LOAD << XINTEN_TR_S, 0);
  f.run_until(80 * US);
  CHECK_EQ(f.trig.size(), (size_t)4);  // load at 0.0625, 25.0625, 50.0625, 75.0625 us
  if (f.trig.size() == 4) CHECK_EQ(f.trig[3].second - f.trig[2].second, 25 * US);
}

TEST(deadband) {
  Fixture f;
  f.setup_gen0(false, 400, 200);           // A: 50 %
  f.c.write(G0 + X_DBRISE, 10, 0);
  f.c.write(G0 + X_DBFALL, 20, 0);
  f.c.write(G0 + X_DBCTL, 1, 0);           // generator running -> immediate (mode 0)
  f.c.write(ENABLE, 3, 0);
  CHECK_NEAR(f.c.summary(0).duty, 190.0 / 400, 1e-9);
  CHECK_NEAR(f.c.summary(1).duty, 180.0 / 400, 1e-9);
  f.edges.clear();
  f.run_until(60 * US);
  // A' and B' never high together.
  bool a = f.c.pin(0), b = f.c.pin(1), overlap = false;
  (void)a; (void)b;
  bool la = false, lb = false;
  for (auto& e : f.edges) { if (e.out == 0) la = e.level; else lb = e.level; overlap |= la && lb; }
  CHECK(!overlap);
}

TEST(invert_disable_and_fault) {
  Fixture f;
  f.setup_gen0(false, 400, 100);
  f.c.write(INVERT, 1, 0);
  CHECK_NEAR(f.c.summary(0).duty, 0.75, 1e-9);
  f.c.write(ENABLE, 0, 0);
  CHECK(f.c.pin(0));                         // inverted disabled output is high [P-8]
  f.c.write(INVERT, 0, 0);
  f.c.write(ENABLE, 1, 0);
  // Fault: FAULT0 active high, output 0 forced to FAULTVAL=1, latched.
  f.c.write(FAULT, 1, 0);
  f.c.write(FAULTVAL, 1, 0);
  f.c.write(INTEN, INT_FAULT_M, 0);
  f.c.write(G0 + X_CTL, f.c.read(G0 + X_CTL, 0) | XCTL_LATCH, 0);
  f.c.set_fault_input(0, true, 5 * US);
  CHECK(f.c.fault_active(0));
  CHECK(f.c.pin(0));
  CHECK_EQ(f.c.summary(0).duty, 1.0);
  CHECK_EQ(f.c.read(STATUS, 5 * US) & 1u, 1u);
  CHECK(f.fault_irq);
  f.c.set_fault_input(0, false, 6 * US);
  CHECK(f.c.fault_active(0));                // latched
  CHECK_EQ(f.c.read(EXT_BASE + X_FLTSTAT0, 6 * US), 1u);
  f.c.write(EXT_BASE + X_FLTSTAT0, 1, 7 * US);
  CHECK(!f.c.fault_active(0));
  f.c.write(ISC, INT_FAULT_M, 7 * US);       // every generator saw Fault0 (legacy source)
  CHECK(!f.fault_irq);
  // Active-low sense: input low = fault.
  f.c.write(EXT_BASE + X_FLTSEN, 1, 8 * US);
  CHECK(f.c.fault_active(0));
}

TEST(min_fault_period) {
  Fixture f;
  f.setup_gen0(false, 400, 100);
  f.c.write(G0 + X_MINFLTPER, 160, 0);      // 10 us at 16 MHz
  f.c.write(G0 + X_CTL, f.c.read(G0 + X_CTL, 0) | XCTL_MINFLTPER, 0);
  f.c.set_fault_input(0, true, 1 * US);
  f.c.set_fault_input(0, false, 2 * US);
  CHECK(f.c.fault_active(0));
  f.run_until(10 * US);
  CHECK(f.c.fault_active(0));
  f.run_until(12 * US);
  CHECK(!f.c.fault_active(0));
}

TEST(edge_cases_cmp_equals_load_and_zero) {
  Fixture f;
  f.setup_gen0(false, 400, 0);              // CMPA = LOAD -> 0 % [P-1]
  CHECK_EQ(f.c.summary(0).duty, 0.0);
  f.c.write(G0 + X_CTL, 0, 0);
  f.c.write(G0 + X_CMPA, 0, 0);
  f.c.write(G0 + X_CTL, XCTL_ENABLE, 0);
  CHECK_NEAR(f.c.summary(0).duty, 399.0 / 400, 1e-9);
}

TEST(sync_resets_counter) {
  Fixture f;
  f.setup_gen0(false, 1000, 10);
  f.c.write(SYNC, 1, 10 * US);
  CHECK_EQ(f.c.read(SYNC, 10 * US), 0u);
  CHECK_EQ(f.c.read(G0 + X_COUNT, 10 * US), 0u);
  CHECK_EQ(f.c.read(G0 + X_COUNT, 10 * US + 2 * 62500), 998u);
}

TEST(enable_update_locally_synchronized) {
  Fixture f;
  f.setup_gen0(false, 400, 100);
  f.c.write(ENUPD, UPD_LOCAL << 2, 0);      // output 1: locally synchronized
  f.c.write(ENABLE, 3, 3 * US);
  CHECK(!f.c.summary(1).enabled);
  f.run_until(26 * US);
  CHECK(f.c.summary(1).enabled);
  CHECK_EQ(f.c.read(ENABLE, 26 * US), 3u);
}

TEST(fast_forward_long_gap) {
  Fixture f;
  f.c.set_edge_outputs(false);
  f.setup_gen0(false, 400, 100);
  // 1 s later: count must match the arithmetic, RIS has all period events.
  const Ps t = 1000000 * US + 12345678;
  const uint64_t ticks = static_cast<uint64_t>((double)t / 62500.0);  // ticks since enable
  const uint32_t expect = static_cast<uint32_t>(399 - ((ticks - 1) % 400));
  CHECK_EQ(f.c.read(G0 + X_COUNT, t), expect);
  CHECK_EQ(f.c.read(G0 + X_RIS, t), EV_ZERO | EV_LOAD | EV_CMPAD | EV_CMPBD);  // CMPB = 0 matches at zero
  CHECK(f.edges.size() < 100);              // not every edge was walked
}

TEST(clock_change_and_gen1_independent) {
  Fixture f;
  f.setup_gen0(false, 400, 100);
  f.c.write(G1 + X_GENA, (3u << ACT_LOAD_S) | (2u << ACT_CMPAD_S), 0);
  f.c.write(G1 + X_LOAD, 99, 0);
  f.c.write(G1 + X_CMPA, 49, 0);
  f.c.write(G1 + X_CTL, XCTL_ENABLE, 0);
  f.c.write(ENABLE, 1u | (1u << 2), 0);
  CHECK_NEAR(f.c.summary(2).freq_hz, 160000.0, 1e-6);
  CHECK_NEAR(f.c.summary(2).duty, 0.5, 1e-9);
  f.c.set_pwm_clk_hz(8e6, 10 * US);
  CHECK_NEAR(f.c.summary(0).freq_hz, 20000.0, 1e-6);
  CHECK_NEAR(f.c.summary(2).freq_hz, 80000.0, 1e-6);
}

int main() { return mt::run_all(); }
