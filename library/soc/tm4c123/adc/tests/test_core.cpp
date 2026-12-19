// SPDX-License-Identifier: Apache-2.0
// Unit tests for the TM4C123 ADC core model (no SystemC).
#include <cmath>
#include <vector>

#include "dt/soc/tm4c123/adc/adc_core.hpp"
#include "mini_test.hpp"

using namespace dt::soc::tm4c123::adc;
using namespace dt::soc::tm4c123::adc::reg;
using namespace dt::soc::tm4c123::adc::bits;

namespace {
constexpr double us = 1e-6;
uint32_t rd(Core& c, uint32_t o, double t) { uint32_t v = 0; CHECK(c.read(o, v, t) == BusResult::Ok); return v; }
void wr(Core& c, uint32_t o, uint32_t v, double t) { CHECK(c.write(o, v, 0xFFFFFFFFu, t) == BusResult::Ok); }

// TivaWare-style SS3 setup: one step, given control nibble and channel.
void setup_ss3(Core& c, uint32_t mux, uint32_t ctl, uint32_t em = 0, double t = 0) {
  wr(c, ACTSS, rd(c, ACTSS, t) & ~8u, t);
  wr(c, EMUX, (rd(c, EMUX, t) & ~0xF000u) | (em << 12), t);
  wr(c, ss(3, SSMUX), mux, t);
  wr(c, ss(3, SSCTL), ctl, t);
  wr(c, ACTSS, rd(c, ACTSS, t) | 8u, t);
}
}  // namespace

TEST(reset_values) {
  Core c(Config::tm4c123(0));
  CHECK_EQ(rd(c, ACTSS, 0), 0u);
  CHECK_EQ(rd(c, SSPRI, 0), 0x3210u);
  CHECK_EQ(rd(c, PP, 0), 0xB020C7u);
  CHECK_EQ(rd(c, PC, 0), 7u);
  CHECK_EQ(rd(c, CC, 0), 0u);
  for (unsigned s = 0; s < 4; ++s) CHECK_EQ(rd(c, ss(s, SSFSTAT), 0), SSFSTAT_EMPTY);
  CHECK_NEAR(c.conversion_time_s(), 1e-6, 1e-12);
  Config c1 = Config::tm4c123(1);
  CHECK_EQ(c1.base, 0x40039000u);
  CHECK_EQ(c1.irq[3], 51);
}

TEST(processor_trigger_ss3_single_sample) {
  Core c(Config::tm4c123(0));
  c.set_ain(0, 1.65, 0);
  setup_ss3(c, 0, CTL_IE | CTL_END);
  wr(c, PSSI, 8, 10 * us);
  CHECK_EQ(rd(c, RIS, 10.5 * us) & 8u, 0u);           // not done yet
  CHECK(rd(c, ACTSS, 10.5 * us) & ACTSS_BUSY);
  CHECK_EQ(rd(c, RIS, 11.0 * us) & 8u, 8u);           // 1 us at 1 Msps
  CHECK_EQ(rd(c, ACTSS, 11.0 * us) & ACTSS_BUSY, 0u);
  CHECK_EQ(rd(c, ss(3, SSFSTAT), 11 * us) & SSFSTAT_FULL, SSFSTAT_FULL);
  CHECK_EQ(rd(c, ss(3, SSFIFO), 11 * us), 2048u);
  CHECK_EQ(rd(c, ss(3, SSFSTAT), 11 * us), SSFSTAT_EMPTY);
  wr(c, ISC, 8, 12 * us);
  CHECK_EQ(rd(c, RIS, 12 * us) & 8u, 0u);
}

TEST(temperature_sensor) {
  Core c(Config::tm4c123(0));
  setup_ss3(c, 0, CTL_TS | CTL_IE | CTL_END);
  for (double tc : {-40.0, 25.0, 85.0}) {
    c.set_temperature(tc, c.now());
    const double t0 = c.now();
    wr(c, PSSI, 8, t0);
    const uint32_t code = rd(c, ss(3, SSFIFO), t0 + 2 * us);
    CHECK_NEAR(Core::code_to_temp(code), tc, 0.1);
    CHECK_EQ(code, c.ideal_code(Core::temp_sensor_volts(tc)));
  }
  CHECK_NEAR(Core::temp_sensor_volts(25.0), 2.7 - 80.0 / 75.0, 1e-12);
}

TEST(ss0_eight_steps_fifo_order) {
  Core c(Config::tm4c123(0));
  for (unsigned ch = 0; ch < 8; ++ch) c.set_ain(ch, 0.4 * ch, 0);
  wr(c, SSMUX + SS_BASE, 0x76543210, 0);
  wr(c, ss(0, SSCTL), (CTL_IE | CTL_END) << 28, 0);
  wr(c, ACTSS, 1, 0);
  wr(c, PSSI, 1, 0);
  CHECK_EQ(rd(c, RIS, 7.9 * us) & 1u, 0u);
  CHECK_EQ(rd(c, RIS, 8.0 * us) & 1u, 1u);
  CHECK_EQ(rd(c, ss(0, SSFSTAT), 8 * us), SSFSTAT_FULL);   // head = tail = 0, full
  for (unsigned ch = 0; ch < 8; ++ch) {
    const uint32_t st = rd(c, ss(0, SSFSTAT), 9 * us);
    CHECK_EQ(st & 0xF, ch);   // tail pointer moves
    CHECK_EQ(rd(c, ss(0, SSFIFO), 9 * us), c.ideal_code(0.4 * ch));
  }
  CHECK_EQ(rd(c, ss(0, SSFSTAT), 9 * us), SSFSTAT_EMPTY);
}

TEST(overflow_and_underflow) {
  Core c(Config::tm4c123(0));
  c.set_ain(1, 1.0, 0);
  setup_ss3(c, 1, CTL_END);
  wr(c, PSSI, 8, 0);
  c.set_ain(1, 2.0, 2 * us);
  wr(c, PSSI, 8, 2 * us);
  CHECK_EQ(rd(c, OSTAT, 4 * us), 8u);
  CHECK_EQ(rd(c, ss(3, SSFIFO), 4 * us), c.ideal_code(1.0));   // first sample kept
  wr(c, OSTAT, 8, 4 * us);
  CHECK_EQ(rd(c, OSTAT, 4 * us), 0u);
  rd(c, ss(3, SSFIFO), 5 * us);
  CHECK_EQ(rd(c, USTAT, 5 * us), 8u);
  wr(c, USTAT, 8, 5 * us);
  CHECK_EQ(rd(c, USTAT, 5 * us), 0u);
}

TEST(interrupt_mask_and_line) {
  Core c(Config::tm4c123(0));
  setup_ss3(c, 0, CTL_IE | CTL_END);
  wr(c, PSSI, 8, 0);
  CHECK_EQ(rd(c, RIS, 1 * us), 8u);
  CHECK_EQ(rd(c, ISC, 1 * us), 0u);
  CHECK(!c.irq(3));
  wr(c, IM, 8, 1 * us);
  CHECK_EQ(rd(c, ISC, 1 * us), 8u);
  CHECK(c.irq(3));
  wr(c, ISC, 8, 2 * us);
  CHECK(!c.irq(3));
  // step without IE: no interrupt
  setup_ss3(c, 0, CTL_END, 0, 3 * us);
  wr(c, PSSI, 8, 3 * us);
  CHECK_EQ(rd(c, RIS, 5 * us), 0u);
}

TEST(priority_arbitration) {
  for (int swap = 0; swap < 2; ++swap) {
    Core c(Config::tm4c123(0));
    wr(c, ss(0, SSCTL), (CTL_IE | CTL_END) << 12, 0);   // 4 steps
    wr(c, ss(3, SSCTL), CTL_IE | CTL_END, 0);
    if (swap) wr(c, SSPRI, 0x0123, 0);                  // SS3 highest
    wr(c, ACTSS, 9, 0);
    wr(c, PSSI, 9, 0);
    if (!swap) {
      CHECK_EQ(rd(c, RIS, 4 * us), 1u);   // SS0 first: 4 us
      CHECK_EQ(rd(c, RIS, 5 * us), 9u);   // then SS3
    } else {
      CHECK_EQ(rd(c, RIS, 1 * us), 8u);
      CHECK_EQ(rd(c, RIS, 4.9 * us), 8u);
      CHECK_EQ(rd(c, RIS, 5 * us), 9u);
    }
  }
}

TEST(sample_rate_clock_source_and_phase) {
  Core c(Config::tm4c123(0));
  setup_ss3(c, 0, CTL_IE | CTL_END);
  wr(c, PC, 1, 0);                 // 125 ksps -> 8 us
  wr(c, PSSI, 8, 0);
  CHECK_EQ(rd(c, RIS, 7.9 * us), 0u);
  CHECK_EQ(rd(c, RIS, 8 * us), 8u);
  wr(c, ISC, 8, 8 * us);
  wr(c, PC, 7, 8 * us);
  wr(c, CC, 1, 8 * us);            // PIOSC
  c.set_clock_rates(16e6, 8e6, 8 * us);   // PIOSC at 8 MHz -> 2 us per sample
  CHECK_NEAR(c.conversion_time_s(), 2e-6, 1e-12);
  wr(c, PSSI, 8, 10 * us);
  CHECK_EQ(rd(c, RIS, 11.9 * us), 0u);
  CHECK_EQ(rd(c, RIS, 12 * us), 8u);
  wr(c, ISC, 8, 12 * us);
  c.set_clock_rates(16e6, 16e6, 12 * us);
  wr(c, SPC, 8, 12 * us);          // half a sample period
  wr(c, PSSI, 8, 20 * us);
  CHECK_EQ(rd(c, RIS, 21.4 * us), 0u);
  CHECK_EQ(rd(c, RIS, 21.5 * us), 8u);
}

TEST(hardware_averaging) {
  Config cfg = Config::tm4c123(0);
  cfg.noise_lsb = 8.0;
  Core c(cfg);
  c.set_ain(0, 1.0, 0);
  setup_ss3(c, 0, CTL_IE | CTL_END);
  auto spread = [&](uint32_t avg) {
    wr(c, SAC, avg, c.now());
    std::vector<double> v;
    for (int i = 0; i < 200; ++i) {
      const double t0 = c.now();
      wr(c, PSSI, 8, t0);
      v.push_back(rd(c, ss(3, SSFIFO), t0 + 100 * us));
    }
    double m = 0, s = 0;
    for (double x : v) m += x;
    m /= v.size();
    for (double x : v) s += (x - m) * (x - m);
    return std::sqrt(s / v.size());
  };
  const double s1 = spread(0), s16 = spread(4);
  CHECK(s1 > 5.0);
  CHECK(s16 < s1 / 2.5);   // ~ s1 / 4
  // timing: 16x -> 16 us
  wr(c, ISC, 8, c.now());
  const double t0 = c.now();
  wr(c, PSSI, 8, t0);
  CHECK_EQ(rd(c, RIS, t0 + 15.9 * us) & 8u, 0u);
  CHECK_EQ(rd(c, RIS, t0 + 16 * us) & 8u, 8u);
}

TEST(differential_and_clamp) {
  Core c(Config::tm4c123(0));
  c.set_ain(0, 2.0, 0); c.set_ain(1, 1.0, 0);
  c.set_ain(2, 3.6, 0); c.set_ain(3, -0.2, 0);
  setup_ss3(c, 0, CTL_D | CTL_END);   // pair 0 = AIN0 - AIN1
  wr(c, PSSI, 8, 0);
  CHECK_EQ(rd(c, ss(3, SSFIFO), 1 * us), static_cast<uint32_t>(std::floor(2048 + 1.0 / 3.3 * 2048)));
  setup_ss3(c, 2, CTL_END, 0, 2 * us);
  wr(c, PSSI, 8, 2 * us);
  CHECK_EQ(rd(c, ss(3, SSFIFO), 3 * us), 4095u);
  setup_ss3(c, 3, CTL_END, 0, 3 * us);
  wr(c, PSSI, 8, 3 * us);
  CHECK_EQ(rd(c, ss(3, SSFIFO), 4 * us), 0u);
  setup_ss3(c, 13, CTL_END, 0, 4 * us);   // reserved channel
  wr(c, PSSI, 8, 4 * us);
  CHECK_EQ(rd(c, ss(3, SSFIFO), 5 * us), 0u);
}

TEST(external_triggers) {
  Core c(Config::tm4c123(0));
  setup_ss3(c, 0, CTL_IE | CTL_END, static_cast<uint32_t>(Event::Timer));
  c.trigger(Event::External, 1 * us);
  CHECK_EQ(rd(c, RIS, 3 * us), 0u);       // wrong source
  c.trigger(Event::Timer, 3 * us);
  CHECK_EQ(rd(c, RIS, 4 * us), 8u);
  wr(c, ISC, 8, 4 * us);
  // PWM generator 2 of module 1 (ADCTSSEL.PS3 = 1)
  setup_ss3(c, 0, CTL_IE | CTL_END, static_cast<uint32_t>(Event::Pwm2), 4 * us);
  wr(c, TSSEL, 1u << 28, 4 * us);
  c.trigger(Event::Pwm2, 5 * us, 0);
  CHECK_EQ(rd(c, RIS, 7 * us), 0u);
  c.trigger(Event::Pwm2, 7 * us, 1);
  CHECK_EQ(rd(c, RIS, 8 * us), 8u);
  // disabled sequencer ignores triggers
  wr(c, ISC, 8, 8 * us);
  wr(c, ACTSS, 0, 8 * us);
  c.trigger(Event::Pwm2, 9 * us, 1);
  CHECK_EQ(rd(c, RIS, 11 * us), 0u);
}

TEST(always_mode_continuous) {
  Core c(Config::tm4c123(0));
  c.set_ain(0, 1.0, 0);
  setup_ss3(c, 0, CTL_IE | CTL_END, static_cast<uint32_t>(Event::Always));
  const uint64_t n0 = c.conversions();
  c.advance(10 * us);
  CHECK_EQ(c.conversions() - n0, 10u);
  CHECK_EQ(rd(c, OSTAT, 10 * us), 8u);   // FIFO of one, nobody reads
  wr(c, ACTSS, 0, 10 * us);
  c.advance(20 * us);
  CHECK_EQ(c.conversions() - n0, 10u);
  CHECK_EQ(c.next_event_time(), kNever);
}

TEST(digital_comparator) {
  Core c(Config::tm4c123(0));
  setup_ss3(c, 0, CTL_END);
  wr(c, ss(3, SSOP), 1, 0);              // sample -> comparator
  wr(c, ss(3, SSDC), 2, 0);              // comparator 2
  wr(c, DCCMP0 + 8, (3000u << 16) | 1000u, 0);
  wr(c, DCCTL0 + 8, 0x10 | (3u << 2) | 0u, 0);   // CIE, high band, always
  wr(c, IM, 1u << 19, 0);                // DCONSS3
  c.set_ain(0, 3.0, 0);                   // code 3723 -> high band
  wr(c, PSSI, 8, 0);
  CHECK_EQ(rd(c, DCISC, 1 * us), 4u);
  CHECK_EQ(rd(c, RIS, 1 * us), RIS_INRDC);
  CHECK_EQ(rd(c, ss(3, SSFSTAT), 1 * us), SSFSTAT_EMPTY);   // not in the FIFO
  CHECK(c.irq(3));
  wr(c, DCISC, 4, 1 * us);
  CHECK(!c.irq(3));
  CHECK_EQ(rd(c, RIS, 1 * us), 0u);
  // once mode: second sample in band does not fire
  wr(c, DCCTL0 + 8, 0x10 | (3u << 2) | 1u, 1 * us);
  wr(c, DCRIC, 4, 1 * us);
  wr(c, PSSI, 8, 2 * us);
  CHECK_EQ(rd(c, DCISC, 3 * us), 4u);
  wr(c, DCISC, 4, 3 * us);
  wr(c, PSSI, 8, 3 * us);
  CHECK_EQ(rd(c, DCISC, 4 * us), 0u);
  // leave the band, come back: fires again
  c.set_ain(0, 1.0, 4 * us);
  wr(c, PSSI, 8, 4 * us);
  c.set_ain(0, 3.0, 5 * us);
  wr(c, PSSI, 8, 5 * us);
  CHECK_EQ(rd(c, DCISC, 6 * us), 4u);
  wr(c, DCISC, 4, 6 * us);
  // hysteresis once, low band: mid band does not re-arm, high band does
  wr(c, DCCTL0 + 8, 0x10 | (0u << 2) | 3u, 6 * us);
  wr(c, DCRIC, 4, 6 * us);
  const double vs[] = {0.5, 1.5, 0.5, 3.0, 0.5};
  const uint32_t expect[] = {4, 0, 0, 0, 4};
  double t = 6 * us;
  for (int i = 0; i < 5; ++i) {
    c.set_ain(0, vs[i], t);
    wr(c, PSSI, 8, t);
    t += 2 * us;
    CHECK_EQ(rd(c, DCISC, t), expect[i]);
    wr(c, DCISC, 4, t);
  }
  // trigger output
  wr(c, DCCTL0 + 8, 0x1000 | (3u << 10), t);
  const uint32_t p0 = c.dc_trigger_pulses(2);
  c.set_ain(0, 3.0, t);
  wr(c, PSSI, 8, t);
  c.advance(t + 2 * us);
  CHECK_EQ(c.dc_trigger_pulses(2) - p0, 1u);
}

TEST(clock_gating_and_stall) {
  Core c(Config::tm4c123(0));
  setup_ss3(c, 0, CTL_IE | CTL_END);
  c.set_clock_enabled(false, 0);
  uint32_t v;
  CHECK(c.read(RIS, v, 0) == BusResult::ClockGated);
  CHECK(c.write(PSSI, 8, 0xFFFFFFFF, 0) == BusResult::ClockGated);
  c.set_clock_enabled(true, 1 * us);
  c.set_clock_rates(0.0, 16e6, 1 * us);   // ADC clock stopped
  wr(c, PSSI, 8, 1 * us);
  CHECK_EQ(rd(c, RIS, 50 * us), 0u);
  CHECK_EQ(c.next_event_time(), kNever);
  c.set_clock_rates(16e6, 16e6, 60 * us);
  CHECK_NEAR(c.next_event_time(), 60 * us, 1e-12);
  CHECK_EQ(rd(c, RIS, 60.9 * us), 0u);
  CHECK_EQ(rd(c, RIS, 61 * us), 8u);
}

TEST(gsync_and_syncwait) {
  Core c(Config::tm4c123(0));
  setup_ss3(c, 0, CTL_IE | CTL_END);
  wr(c, PSSI, PSSI_SYNCWAIT | 8, 0);
  CHECK_EQ(rd(c, RIS, 5 * us), 0u);
  const uint32_t g0 = c.gsync_pulses();
  wr(c, PSSI, PSSI_GSYNC, 5 * us);
  CHECK_EQ(c.gsync_pulses() - g0, 1u);
  CHECK_EQ(rd(c, RIS, 6 * us), 8u);
  // latched on this ADC, started by the other ADC's GSYNC
  wr(c, ISC, 8, 6 * us);
  wr(c, PSSI, PSSI_SYNCWAIT | 8, 6 * us);
  c.global_sync(7 * us);
  CHECK_EQ(rd(c, RIS, 8 * us), 8u);
}

TEST(reserved_offsets_and_peek) {
  Core c(Config::tm4c123(0));
  uint32_t v = 1;
  CHECK(c.read(0x02C, v, 0) == BusResult::Ok);
  CHECK_EQ(v, 0u);
  Config f = Config::tm4c123(0);
  f.reserved_access_faults = true;
  Core d(f);
  CHECK(d.read(0x02C, v, 0) == BusResult::Reserved);
  CHECK(d.write(0x500, 1, 0xFFFFFFFF, 0) == BusResult::Reserved);
  // peek does not pop the FIFO
  setup_ss3(c, 0, CTL_END);
  c.set_ain(0, 1.0, 0);
  wr(c, PSSI, 8, 0);
  c.advance(1 * us);
  CHECK_EQ(c.peek(ss(3, SSFIFO)), c.ideal_code(1.0));
  CHECK_EQ(c.fifo_count(3), 1u);
  // byte write to SSPRI keeps the other lanes
  CHECK(c.write(SSPRI, 0x00, 0x000000FF, 2 * us) == BusResult::Ok);
  CHECK_EQ(rd(c, SSPRI, 2 * us), 0x3200u);
}

TEST(enable_disable_aborts_sequence) {
  Core c(Config::tm4c123(0));
  wr(c, ss(0, SSCTL), (CTL_IE | CTL_END) << 28, 0);
  wr(c, ACTSS, 1, 0);
  wr(c, PSSI, 1, 0);
  wr(c, ACTSS, 0, 3.5 * us);     // abort after 3 samples
  CHECK_EQ(c.fifo_count(0), 3u);
  CHECK_EQ(rd(c, RIS, 10 * us), 0u);
  CHECK_EQ(rd(c, ACTSS, 10 * us) & ACTSS_BUSY, 0u);
}

TEST(reset_restores_state) {
  Core c(Config::tm4c123(0));
  setup_ss3(c, 0, CTL_IE | CTL_END);
  wr(c, IM, 8, 0);
  wr(c, PSSI, 8, 0);
  c.advance(2 * us);
  CHECK(c.irq(3));
  c.reset(3 * us);
  CHECK(!c.irq(3));
  CHECK_EQ(rd(c, ACTSS, 3 * us), 0u);
  CHECK_EQ(rd(c, ss(3, SSFSTAT), 3 * us), SSFSTAT_EMPTY);
}

TEST(events_published) {
  Core c(Config::tm4c123(0), "adc0");
  std::vector<std::string> types;
  c.set_event_sink([&](const dt::obs::Event& e) { types.push_back(e.type); });
  dt::obs::Hub::instance().set_level("adc0", dt::obs::Level::Debug);
  setup_ss3(c, 0, CTL_IE | CTL_END);
  wr(c, IM, 8, 0);
  wr(c, PSSI, 8, 0);
  c.advance(2 * us);
  auto has = [&](const char* t) { for (auto& s : types) if (s == t) return true; return false; };
  CHECK(has("trigger"));
  CHECK(has("sequence_start"));
  CHECK(has("sequence_done"));
  CHECK(has("irq_change"));
}

int main() { return mt::run_all(); }
