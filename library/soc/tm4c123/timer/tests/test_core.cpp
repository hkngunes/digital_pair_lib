// SPDX-License-Identifier: Apache-2.0
// Unit tests for the TM4C123 GPTM core (no SystemC).
#include <vector>

#include "dt/soc/tm4c123/timer/gptm_core.hpp"
#include "mini_test.hpp"

using namespace dt::soc::tm4c123::timer;

namespace {
constexpr Ps US = 1000000ull, MS = 1000 * US, S = 1000 * MS;
Core make(unsigned idx = 0, double hz = 80e6) {
  Config c; c.index = idx; c.sysclk_hz = hz;
  return Core(c);
}
// Run the core like the SystemC wrapper does: jump from deadline to deadline up to t.
void run_to(Core& c, Ps t) {
  for (int guard = 0; guard < 1000000; ++guard) {
    const Ps d = c.next_deadline();
    if (d == kNever || d > t) break;
    c.advance(d);
  }
  c.advance(t);
}
}  // namespace

TEST(reset_values) {
  Core t = make(0), w = make(6);
  CHECK_EQ(t.peek(reg::CFG), 0u);
  CHECK_EQ(t.peek(reg::TAILR), 0xFFFFFFFFu);
  CHECK_EQ(t.peek(reg::TBILR), 0xFFFFu);
  CHECK_EQ(t.peek(reg::TAV), 0xFFFFFFFFu);
  CHECK_EQ(t.peek(reg::RTCPD), 0x7FFFu);
  CHECK_EQ(t.peek(reg::PP), 0u);
  CHECK_EQ(w.peek(reg::PP), 0u);  // board log 2026-12-25 [T-15]
  CHECK_EQ(w.peek(reg::TBILR), 0xFFFFFFFFu);
  CHECK(t.has_register(reg::SYNC));
  CHECK(!make(1).has_register(reg::SYNC));
  CHECK(!t.has_register(0x070));  // GPTMADCEV is TM4C129 only
}

TEST(periodic_32bit_1ms_interrupt) {
  Core t = make(0);
  std::vector<std::pair<unsigned, bool>> irqs;
  t.on_irq = [&](unsigned h, bool l) { irqs.push_back({h, l}); };
  t.write(reg::CFG, CFG_CONCAT, 0);
  t.write(reg::TAMR, MR_PERIODIC, 0);
  t.write(reg::TAILR, 80000 - 1, 0);  // 1 ms at 80 MHz
  t.write(reg::IMR, INT_TATO, 0);
  t.write(reg::CTL, CTL_TAEN, 0);
  CHECK_EQ(t.next_deadline(), 1 * MS);
  t.advance(MS - 1000);
  CHECK_EQ(t.ris(), 0u);
  t.advance(t.next_deadline());
  CHECK_EQ(t.ris() & INT_TATO, INT_TATO);
  CHECK(t.irq(0));
  CHECK_EQ(irqs.size(), 1u);
  t.write(reg::ICR, INT_TATO, MS);
  CHECK(!t.irq(0));
  CHECK_EQ(t.next_deadline(), 2 * MS);
  // half way through: down-counter shows half the load value
  CHECK_EQ(t.read(reg::TAV, MS + 500 * US), 40000u - 1);
}

TEST(one_shot_clears_enable) {
  Core t = make(0, 16e6);
  t.write(reg::CFG, CFG_CONCAT, 0);
  t.write(reg::TAMR, MR_ONESHOT, 0);
  t.write(reg::TAILR, 1599, 0);  // 100 us at 16 MHz
  t.write(reg::CTL, CTL_TAEN, 0);
  run_to(t, 1 * MS);
  CHECK_EQ(t.peek(reg::CTL) & CTL_TAEN, 0u);
  CHECK_EQ(t.ris(), INT_TATO);
  CHECK(!t.running(0));
  CHECK_EQ(t.next_deadline(), kNever);
}

TEST(split_16bit_prescaler_true_divider) {
  Core t = make(1);
  t.write(reg::CFG, CFG_SPLIT, 0);
  t.write(reg::TAMR, MR_PERIODIC, 0);
  t.write(reg::TAILR, 0x123456, 0);  // upper 16 bits dropped in 16-bit mode
  CHECK_EQ(t.peek(reg::TAILR), 0x3456u);
  t.write(reg::TAILR, 999, 0);
  t.write(reg::TAPR, 79, 0);  // /80 -> 1 MHz tick, 1000 ticks = 1 ms
  t.write(reg::CTL, CTL_TAEN, 0);
  CHECK_EQ(t.next_deadline(), 1 * MS);
  // after 10 us + 3 cycles: counter 999-10 = 989, prescaler 79-3 = 76 in bits 23:16
  const uint32_t v = t.read(reg::TAV, 10 * US + 37500);
  CHECK_EQ(v & 0xFFFF, 989u);
  CHECK_EQ(v >> 16, 76u);
  CHECK_EQ(t.peek(reg::TAPV), 76u);
}

TEST(up_count_and_match_interrupt) {
  Core t = make(2);
  t.write(reg::CFG, CFG_SPLIT, 0);
  t.write(reg::TBMR, MR_PERIODIC | MR_CDIR | MR_MIE, 0);
  t.write(reg::TBILR, 999, 0);
  t.write(reg::TBMATCHR, 400, 0);
  t.write(reg::IMR, INT_TBM | INT_TBTO, 0);
  t.write(reg::CTL, CTL_TAEN << CTL_B_SHIFT, 0);
  CHECK_EQ(t.read(reg::TBV, 100 * 12500), 100u);  // 12.5 ns per cycle
  t.advance(t.next_deadline());
  CHECK_EQ(t.ris(), INT_TBM);
  CHECK(t.irq(1));
  CHECK(!t.irq(0));
  t.write(reg::ICR, INT_TBM, t.now());
  t.advance(t.next_deadline());
  CHECK_EQ(t.ris(), INT_TBTO);
  CHECK_EQ(t.now(), 1000ull * 12500);
  CHECK_EQ(t.peek(reg::TBV), 0u);
}

TEST(pwm_duty_and_inversion) {
  Core t = make(1);
  std::vector<std::pair<Ps, bool>> edges;
  t.on_ccp_out = [&](unsigned h, bool l) { if (h == 0) edges.push_back({t.now(), l}); };
  t.write(reg::CFG, CFG_SPLIT, 0);
  t.write(reg::TAMR, MR_PERIODIC | MR_AMS, 0);
  t.write(reg::TAILR, 999, 0);
  t.write(reg::TAMATCHR, 249, 0);  // high for 750 of 1000 cycles
  t.write(reg::CTL, CTL_TAEN, 0);
  CHECK_EQ(t.mode(0), Mode::Pwm);
  run_to(t, 3000ull * 12500);
  CHECK(edges.size() >= 6);
  if (edges.size() >= 3) {
    CHECK(edges[0].second);
    CHECK_EQ(edges[1].first - edges[0].first, 750ull * 12500);
    CHECK(!edges[1].second);
    CHECK_EQ(edges[2].first - edges[0].first, 1000ull * 12500);
  }
  // TnPWML inverts the pin
  const bool raw_now = t.ccp_out(0);
  t.write(reg::CTL, CTL_TAEN | CTL_TAPWML, t.now());
  CHECK_EQ(t.ccp_out(0), !raw_now);
  t.write(reg::CTL, CTL_TAEN, t.now());
  CHECK_EQ(t.ccp_out(0), raw_now);
}

TEST(pwm_capture_interrupt_on_falling_edge) {
  Core t = make(1);
  t.write(reg::CFG, CFG_SPLIT, 0);
  t.write(reg::TAMR, MR_PERIODIC | MR_AMS | MR_PWMIE, 0);
  t.write(reg::CTL, EVENT_NEG << CTL_TAEVENT_SHIFT, 0);
  t.write(reg::TAILR, 99, 0);
  t.write(reg::TAMATCHR, 50, 0);
  t.write(reg::IMR, INT_CAE, 0);
  t.write(reg::CTL, (EVENT_NEG << CTL_TAEVENT_SHIFT) | CTL_TAEN, 0);
  t.advance(t.next_deadline());  // falling edge (match)
  CHECK_EQ(t.ris(), INT_CAE);
  CHECK_EQ(t.now(), 49ull * 12500);
}

TEST(edge_count_down_stops_at_match) {
  Core t = make(3);
  t.write(reg::CFG, CFG_SPLIT, 0);
  t.write(reg::TAMR, MR_CAPTURE, 0);  // edge count
  t.write(reg::TAILR, 10, 0);
  t.write(reg::TAMATCHR, 6, 0);
  t.write(reg::IMR, INT_CAM, 0);
  t.write(reg::CTL, CTL_TAEN, 0);
  CHECK_EQ(t.mode(0), Mode::EdgeCount);
  Ps now = 0;
  for (int k = 0; k < 4; ++k) { t.ccp_input(0, true, now += US); t.ccp_input(0, false, now += US); }
  CHECK_EQ(t.ris(), INT_CAM);
  CHECK(t.irq(0));
  CHECK_EQ(t.peek(reg::CTL) & CTL_TAEN, 0u);
  CHECK_EQ(t.peek(reg::TAV), 10u);
  t.ccp_input(0, true, now += US);  // ignored once stopped
  CHECK_EQ(t.peek(reg::TAV), 10u);
}

TEST(edge_time_capture) {
  Core t = make(0);
  t.write(reg::CFG, CFG_SPLIT, 0);
  t.write(reg::TAMR, MR_CAPTURE | MR_CMR, 0);
  t.write(reg::CTL, (EVENT_BOTH << CTL_TAEVENT_SHIFT), 0);
  t.write(reg::TAILR, 0xFFFF, 0);
  t.write(reg::TAPR, 0xFF, 0);  // 24-bit down counter
  t.write(reg::CTL, (EVENT_BOTH << CTL_TAEVENT_SHIFT) | CTL_TAEN, 0);
  t.ccp_input(0, true, 1000ull * 12500);  // after 1000 cycles
  CHECK_EQ(t.ris(), INT_CAE);
  CHECK_EQ(t.peek(reg::TAR), 0xFFFFFFu - 1000);
  t.write(reg::ICR, INT_CAE, t.now());
  t.ccp_input(0, false, 3000ull * 12500);
  CHECK_EQ(t.peek(reg::TAR), 0xFFFFFFu - 3000);
  CHECK_EQ(t.ris(), INT_CAE);
}

TEST(rtc_mode_counts_seconds_and_matches) {
  Core t = make(0);
  t.write(reg::CFG, CFG_RTC, 0);
  t.write(reg::TAMATCHR, 3, 0);
  t.write(reg::IMR, INT_RTC, 0);
  t.write(reg::CTL, CTL_TAEN | CTL_RTCEN, 0);
  CHECK_EQ(t.mode(0), Mode::Rtc);
  CHECK_EQ(t.peek(reg::TAV), 1u);
  run_to(t, 1500 * MS);
  CHECK_EQ(t.peek(reg::TAV), 2u);
  CHECK_EQ(t.ris(), 0u);
  CHECK_EQ(t.peek(reg::RTCPD), 0x7FFFu - 16384);
  run_to(t, 2 * S + MS);
  CHECK_EQ(t.peek(reg::TAV), 3u);
  CHECK_EQ(t.ris(), INT_RTC);
  // writing TAILR loads the counter
  t.write(reg::TAILR, 100, t.now());
  CHECK_EQ(t.peek(reg::TAV), 100u);
}

TEST(wide_64bit_concatenated) {
  Core w = make(6);
  w.write(reg::CFG, CFG_CONCAT, 0);
  w.write(reg::TAMR, MR_PERIODIC, 0);
  w.write(reg::TBILR, 1, 0);           // upper word first [TW]
  w.write(reg::TAILR, 0x00000000, 0);  // load = 2^32
  CHECK_EQ(w.peek(reg::TBILR), 1u);
  w.write(reg::CTL, CTL_TAEN, 0);
  const double expect_s = 4294967297.0 / 80e6;
  CHECK_NEAR(to_s(w.next_deadline()), expect_s, 1e-9);
  w.advance(10 * S);  // 800e6 cycles
  const uint64_t v = (uint64_t(w.peek(reg::TBV)) << 32) | w.peek(reg::TAV);
  CHECK_EQ(v, 4294967296ull - 800000000ull);
  CHECK_EQ(w.peek(reg::TBR), 0u);
  // write-update error: upper word followed by another register
  w.write(reg::TBILR, 5, w.now());
  w.write(reg::IMR, INT_WUE, w.now());
  CHECK_EQ(w.ris() & INT_WUE, INT_WUE);
  CHECK_EQ(w.peek(reg::TBILR), 1u);    // the lone upper word had no effect
}

// Board log 2026-12-25: TAILR written before TBILR, then CTL -> the upper word reads 0, not 0xF [T-10]
TEST(wide_64bit_wrong_write_order) {
  Core w = make(6);
  w.write(reg::CFG, CFG_CONCAT, 0);
  w.write(reg::TAMR, MR_PERIODIC, 0);
  w.write(reg::TAILR, 0xFFFFFFFF, 0);
  w.write(reg::TBILR, 0xF, 0);
  w.write(reg::CTL, CTL_TAEN, 0);
  w.advance(S / 100);
  CHECK_EQ(w.peek(reg::TBV), 0u);
  CHECK_EQ(w.peek(reg::TAV), 0xFFFFFFFFu - 800000u);
}

TEST(wide_split_32bit_with_16bit_prescaler) {
  Core w = make(7);
  w.write(reg::CFG, CFG_SPLIT, 0);
  w.write(reg::TAMR, MR_PERIODIC, 0);
  w.write(reg::TAILR, 999999, 0);
  w.write(reg::TAPR, 0x0FFF, 0);  // /4096
  w.write(reg::CTL, CTL_TAEN, 0);
  CHECK_NEAR(to_s(w.next_deadline()), 1e6 * 4096 / 80e6, 1e-9);
  CHECK_EQ(w.peek(reg::TAPR), 0x0FFFu);
}

TEST(wait_on_trigger_b_after_a) {
  Core t = make(0);
  t.write(reg::CFG, CFG_SPLIT, 0);
  t.write(reg::TAMR, MR_ONESHOT, 0);
  t.write(reg::TBMR, MR_ONESHOT | MR_WOT, 0);
  t.write(reg::TAILR, 999, 0);
  t.write(reg::TBILR, 499, 0);
  t.write(reg::CTL, CTL_TAEN | (CTL_TAEN << CTL_B_SHIFT), 0);
  CHECK(t.waiting_trigger(1));
  run_to(t, 1000ull * 12500 + 1);
  CHECK(!t.waiting_trigger(1));
  CHECK_EQ(t.ris(), INT_TATO);
  run_to(t, 1600ull * 12500);
  CHECK_EQ(t.ris(), INT_TATO | INT_TBTO);
}

TEST(sync_register_gptm0) {
  Core t = make(0);
  uint32_t seen = 0;
  t.on_sync = [&](uint32_t b) { seen = b; };
  t.write(reg::CFG, CFG_CONCAT, 0);
  t.write(reg::TAMR, MR_PERIODIC, 0);
  t.write(reg::TAILR, 9999, 0);
  t.write(reg::IMR, INT_TATO, 0);
  t.write(reg::CTL, CTL_TAEN, 0);
  t.advance(5000ull * 12500);
  t.write(reg::SYNC, 0x3 | (0x1 << sync_shift(6)), t.now());
  CHECK_EQ(seen, 0x3u | (1u << 12));
  CHECK_EQ(t.peek(reg::TAV), 9999u);  // reloaded
  CHECK_EQ(t.ris(), 0u);              // no interrupt from a sync
  CHECK_EQ(t.next_deadline(), 15000ull * 12500);
}

TEST(clock_change_gate_and_debug_stall) {
  Core t = make(0, 16e6);
  t.write(reg::CFG, CFG_CONCAT, 0);
  t.write(reg::TAMR, MR_PERIODIC, 0);
  t.write(reg::TAILR, 15999999, 0);  // 1 s at 16 MHz
  t.write(reg::CTL, CTL_TAEN | CTL_TASTALL, 0);
  t.set_sysclk_hz(80e6, 500 * MS);  // half the count left (8e6) at 80 MHz = 100 ms
  CHECK_EQ(t.next_deadline(), 600 * MS);
  t.set_clock_enabled(false, 550 * MS);
  CHECK_EQ(t.next_deadline(), kNever);
  t.set_clock_enabled(true, 650 * MS);
  CHECK_EQ(t.next_deadline(), 700 * MS);
  t.set_debug_halt(true, 660 * MS);
  t.set_debug_halt(false, 680 * MS);
  CHECK_EQ(t.next_deadline(), 720 * MS);
}

TEST(interval_load_ild) {
  Core t = make(0);
  t.write(reg::CFG, CFG_CONCAT, 0);
  t.write(reg::TAMR, MR_PERIODIC, 0);
  t.write(reg::TAILR, 999, 0);
  t.write(reg::CTL, CTL_TAEN, 0);
  t.write(reg::TAILR, 1999, 100ull * 12500);  // ILD = 0: counter reloads now
  CHECK_EQ(t.next_deadline(), 2100ull * 12500);
  t.write(reg::TAMR, MR_PERIODIC | MR_ILD, t.now());
  t.write(reg::TAILR, 99, t.now());  // ILD = 1: takes effect at the next time-out
  CHECK_EQ(t.next_deadline(), 2100ull * 12500);
  t.advance(t.next_deadline());
  CHECK_EQ(t.next_deadline(), 2200ull * 12500);
}

TEST(long_advance_is_fast_and_adc_trigger) {
  Core t = make(0);
  int adc = 0, daisy = 0;
  t.on_adc_trigger = [&](unsigned) { ++adc; };
  t.on_daisy_out = [&] { ++daisy; };
  t.write(reg::CFG, CFG_CONCAT, 0);
  t.write(reg::TAMR, MR_PERIODIC, 0);
  t.write(reg::TAILR, 79, 0);  // 1 MHz time-outs
  t.write(reg::CTL, CTL_TAEN | CTL_TAOTE, 0);
  t.advance(100 * S);  // 1e8 periods in one call (whole periods skipped)
  CHECK(adc >= 1 && adc <= 3);
  CHECK(daisy >= 1);
  CHECK_EQ(t.ris(), INT_TATO);
  CHECK_EQ(t.peek(reg::TAV), 79u);
}

int main() { return mt::run_all(); }
