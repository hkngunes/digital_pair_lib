// SPDX-License-Identifier: Apache-2.0
// Hibernation core tests without SystemC, written the way TivaWare's hibernate.c drives the
// module (write, then poll HIBCTL.WRC).
#include <vector>

#include "dt/soc/tm4c123/hibernation/hib_core.hpp"
#include "mini_test.hpp"

using namespace dt::soc::tm4c123::hibernation;
using namespace dt::soc::tm4c123::hibernation::bits;

namespace {
constexpr Ps US = 1000000ull, MS = 1000 * US, S = 1000 * MS;
struct Sys {
  Core c;
  Ps t = 0;
  std::vector<bool> irqs;
  std::vector<Power> power;
  explicit Sys(Config cfg = Config{}) : c(cfg) {
    c.on_irq = [this](bool v) { irqs.push_back(v); };
    c.on_power = [this](Power p) { power.push_back(p); };
  }
  void at(Ps nt) { t = nt; c.advance(t); }
  void wait_wrc() {  // _HibernateWriteComplete(), polling every 10 us
    for (int i = 0; i < 1000 && !(c.read(reg::CTL, t) & CTL_WRC); ++i) t += 10 * US;
  }
  void wr(uint32_t off, uint32_t v) { c.write(off, v, t); wait_wrc(); }
  uint32_t rd(uint32_t off) { return c.read(off, t); }
  // HibernateEnableExpClk + HibernateRTCSet + HibernateRTCEnable. Returns the time of the
  // RTCEN write: the counter starts there (the model applies a write at once and only
  // the WRC flag shows the synchronisation time).
  Ps enable_rtc(uint32_t load) {
    wr(reg::CTL, rd(reg::CTL) | CTL_CLK32EN);
    wr(reg::RTCLD, load);
    const Ps start = t;
    wr(reg::CTL, rd(reg::CTL) | CTL_RTCEN);
    return start;
  }
};
}  // namespace

TEST(reset_values) {
  Core c;
  CHECK_EQ(c.read(reg::CTL, 0), 0x80002000u);
  CHECK_EQ(c.read(reg::RTCT, 0), 0x7FFFu);
  CHECK_EQ(c.read(reg::RIS, 0), 0u);
  CHECK(c.has_register(0x06C));
  CHECK(!c.has_register(0x070));
  CHECK(!c.has_register(0x360));  // HIBLOCK exists on TM4C129 only
}

TEST(write_complete_timing) {
  Sys s;
  s.c.write(reg::CTL, CTL_CLK32EN, 0);
  CHECK_EQ(s.c.read(reg::CTL, 0) & CTL_WRC, 0u);
  CHECK_EQ(s.c.read(reg::CTL, 91 * US) & CTL_WRC, 0u);
  CHECK_EQ(s.c.read(reg::CTL, 92 * US) & CTL_WRC, CTL_WRC);  // 3 / 32768 s = 91.55 us
  CHECK_EQ(s.c.read(reg::RIS, 92 * US), INT_WC);
}

TEST(rtc_counts_seconds_and_subseconds) {
  Sys s;
  const Ps t0 = s.enable_rtc(100);
  s.at(t0 + 2 * S + 500 * MS);
  CHECK_EQ(s.rd(reg::RTCC), 102u);
  const uint32_t ss = s.rd(reg::RTCSS) & 0x7FFF;
  CHECK(ss >= 16383 && ss <= 16385);  // 0.5 s of 32768 ticks
  s.wr(reg::CTL, s.rd(reg::CTL) & ~CTL_RTCEN);  // stop: the counter holds
  const uint32_t held = s.rd(reg::RTCC);
  s.at(s.t + 10 * S);
  CHECK_EQ(s.rd(reg::RTCC), held);
}

TEST(rtc_match_interrupt) {
  Sys s;
  const Ps t0 = s.enable_rtc(100);
  s.wr(reg::RTCM0, 105);
  s.wr(reg::IM, INT_RTCALT0);
  s.wr(reg::IC, INT_WC);        // drop the write-complete status
  CHECK(!s.c.irq());
  const Ps d = s.c.next_deadline();
  CHECK(d > t0 + 5 * S - 2 && d < t0 + 5 * S + 2 * US);  // the RTCLD write phase, then 5 s
  s.at(t0 + 5 * S + 100 * US);
  CHECK(s.c.irq());
  CHECK_EQ(s.rd(reg::MIS), INT_RTCALT0);
  s.wr(reg::IC, INT_RTCALT0);
  CHECK(!s.c.irq());
  s.at(s.t + 3 * S);
  CHECK(!s.c.irq());            // no second match: the counter has passed RTCM0
}

TEST(subsecond_match) {
  Sys s;
  s.enable_rtc(7);
  const Ps t0 = s.t;
  s.wr(reg::RTCM0, 7);
  s.wr(reg::RTCSS, 0x4000u << 16);  // HibernateRTCSSMatchSet(0, 0x4000): half a second
  CHECK_EQ(s.rd(reg::RTCSS) >> 16, 0x4000u);
  s.at(t0 + 400 * MS);
  CHECK_EQ(s.rd(reg::RIS) & INT_RTCALT0, 0u);
  s.at(t0 + 600 * MS);
  CHECK_EQ(s.rd(reg::RIS) & INT_RTCALT0, INT_RTCALT0);
}

TEST(hibernate_and_rtc_wake) {
  Sys s;
  s.enable_rtc(0);
  s.wr(reg::DATA + 4 * 3, 0xCAFEF00D);
  s.wr(reg::RTCM0, s.rd(reg::RTCC) + 4);
  s.wr(reg::CTL, s.rd(reg::CTL) | CTL_RTCWEN);
  s.c.write(reg::CTL, s.rd(reg::CTL) | CTL_HIBREQ, s.t);  // HibernateRequest()
  CHECK(s.c.power() == Power::On);                          // until the write completes
  s.at(s.t + 100 * US);
  CHECK(s.c.power() == Power::Hibernating);
  CHECK_EQ(s.power.size(), 1u);
  s.at(s.t + 5 * S);
  CHECK(s.c.power() == Power::On);
  CHECK_EQ(s.c.wakes(), 1u);
  CHECK_EQ(s.rd(reg::RIS) & INT_RTCALT0, INT_RTCALT0);     // HibernateIntStatus(): woken by the RTC
  CHECK_EQ(s.rd(reg::CTL) & CTL_HIBREQ, 0u);
  CHECK_EQ(s.rd(reg::DATA + 12), 0xCAFEF00Du);              // battery-backed memory kept
  CHECK(s.rd(reg::CTL) & CTL_CLK32EN);                      // HibernateIsActive()
}

TEST(hibernate_and_pin_wake) {
  Sys s;
  s.enable_rtc(0);
  s.wr(reg::CTL, s.rd(reg::CTL) | CTL_PINWEN | CTL_VDD3ON);
  s.wr(reg::CTL, s.rd(reg::CTL) | CTL_HIBREQ);
  CHECK(s.c.power() == Power::Hibernating);
  CHECK(s.c.retain_gpio());
  s.at(s.t + 3 * S);
  s.c.set_wake_pin(false, s.t);   // SW2 pressed
  CHECK(s.c.power() == Power::On);
  CHECK_EQ(s.rd(reg::RIS) & INT_EXTW, INT_EXTW);
  s.c.set_wake_pin(true, s.t + MS);
}

TEST(trim_every_64_seconds) {
  Sys s;
  s.enable_rtc(0);
  s.wr(reg::RTCT, 0x7FFF - 100);  // the 64th second is 100 ticks shorter
  const Ps t0 = s.t;               // RTCLD restarts the 64-second block
  s.wr(reg::RTCLD, 0);
  s.at(t0 + 64 * S);
  CHECK_EQ(s.rd(reg::RTCC), 64u);
  const uint32_t ss = s.rd(reg::RTCSS) & 0x7FFF;
  CHECK(ss >= 99 && ss <= 101);
}

TEST(battery_check) {
  Config cfg; cfg.vbat_v = 2.0;  // below the 2.1 V default threshold
  Sys s(cfg);
  s.wr(reg::CTL, s.rd(reg::CTL) | CTL_CLK32EN | CTL_BATCHK);
  CHECK(s.rd(reg::CTL) & CTL_BATCHK);
  s.at(s.t + MS);
  CHECK_EQ(s.rd(reg::CTL) & CTL_BATCHK, 0u);
  CHECK_EQ(s.rd(reg::RIS) & INT_LOWBAT, INT_LOWBAT);
  s.wr(reg::IC, INT_LOWBAT);
  s.wr(reg::CTL, (s.rd(reg::CTL) & ~CTL_VBATSEL_M) | CTL_BATCHK);  // threshold 1.9 V
  s.at(s.t + MS);
  CHECK_EQ(s.rd(reg::RIS) & INT_LOWBAT, 0u);
}

TEST(write_while_busy) {
  Config cfg; cfg.drop_busy_writes = true;
  Sys s(cfg);
  std::vector<std::string> ev;
  s.c.publisher().set_local_sink([&](const dt::obs::Event& e) { ev.push_back(e.type); });
  s.c.write(reg::DATA, 1, 0);
  s.c.write(reg::DATA + 4, 2, 10 * US);  // no WRC poll: dropped
  s.at(MS);
  CHECK_EQ(s.c.data(0), 1u);
  CHECK_EQ(s.c.data(1), 0u);
  bool warned = false;
  for (auto& e : ev) warned |= e == "write_while_busy";
  CHECK(warned);
}

TEST(long_run_and_por) {
  Sys s;
  s.enable_rtc(1000);
  const Ps t0 = s.t;
  s.at(t0 + 10ull * 86400 * S);  // ten days in one step
  CHECK_EQ(s.rd(reg::RTCC), 1000u + 864000u);
  s.wr(reg::DATA, 42);
  s.c.por(s.t);
  CHECK_EQ(s.rd(reg::DATA), 0u);
  CHECK_EQ(s.rd(reg::RTCC), 0u);
  CHECK_EQ(s.rd(reg::CTL) & ~CTL_WRC, 0x2000u);
}

int main() { return mt::run_all(); }
