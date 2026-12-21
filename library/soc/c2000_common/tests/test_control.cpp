// SPDX-License-Identifier: Apache-2.0
// Control peripherals (plan step M6): ePWM, ADC, eQEP, CMPSS and their connections
// (ControlUnits) on a bench without a CPU: register writes through the bus frames, time moved
// like DeviceBase does it (in steps no longer than the next event). Expected values are worked
// out by hand from the register settings (TBCLK 100 MHz = 10 ns, SYSCLK 200 MHz = 5 ns).
#include <cstdio>
#include <string>
#include <tuple>
#include <vector>

#include "dt/soc/c2000/control.hpp"
#include "dt/soc/c2000/gpio.hpp"

using namespace dt::soc::c2000;

static int g_fail = 0, g_pass = 0;
#define CHECK(c)                                                              \
  do {                                                                        \
    if (c) ++g_pass;                                                          \
    else { ++g_fail; std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } \
  } while (0)

constexpr uint64_t NS = 1000, US = 1000000;

struct Edge { uint64_t t; unsigned pin; bool lv; bool drv; };
struct Irq { uint64_t t; unsigned group, bit; };

struct Bench {
  Gpio g{169};
  ControlUnits cu;
  uint64_t now = 0;
  std::vector<Edge> edges;
  std::vector<Irq> irqs;
  std::vector<std::string> prot;
  explicit Bench(bool f2838x) : cu(ControlConfig{f2838x ? 16u : 12u, f2838x, 3, 8, 3.0, 3.3}, g) {
    g.on_pin = [this](unsigned p, bool l, bool d) { edges.push_back({now, p, l, d}); cu.pin_changed(p); };
    g.on_input = [this](unsigned p, bool) { cu.pin_changed(p); };
    g.on_ctrl_write = [this](uint32_t) { cu.remap_pins(); };
    cu.on_irq = [this](ControlUnits::Unit, unsigned, unsigned gr, unsigned b) { irqs.push_back({now, gr, b}); };
    cu.on_protected_write = [this](const std::string& r) { prot.push_back(r); };
    cu.reset();
    cu.set_clocks(200e6, 100e6, true);
  }
  Peripheral* at(uint32_t a, uint32_t& off) {
    for (const auto& f : cu.frames())
      if (a >= f.base && a < f.base + f.size) { off = a - f.base; return f.p; }
    return nullptr;
  }
  void w(uint32_t a, uint16_t v, bool eallow = true) {
    uint32_t off;
    if (a >= 0x7C00 && a < 0x7F00) { g.ctrl_write(a - 0x7C00, v); return; }
    if (Peripheral* p = at(a, off)) { BusCtx c; c.eallow = eallow; p->write(off, v, c); }
  }
  void w32(uint32_t a, uint32_t v) { w(a, uint16_t(v)); w(a + 1, uint16_t(v >> 16)); }
  uint16_t r(uint32_t a) {
    uint32_t off;
    Peripheral* p = at(a, off);
    return p ? p->read(off, BusCtx{}) : 0;
  }
  uint32_t r32(uint32_t a) { return r(a) | (uint32_t(r(a + 1)) << 16); }
  void run(uint64_t ps) {
    const uint64_t end = now + ps;
    while (now < end) {
      const uint64_t dt = std::min(end - now, std::max<uint64_t>(1, cu.ps_to_event()));
      now += dt;
      cu.advance(dt);
    }
  }
  std::vector<Edge> pin(unsigned p) const {
    std::vector<Edge> v;
    for (const auto& e : edges) if (e.pin == p) v.push_back(e);
    return v;
  }
  int count(unsigned gr, unsigned b) const {
    int n = 0;
    for (const auto& i : irqs) if (i.group == gr && i.bit == b) ++n;
    return n;
  }
};

// ePWM1A on GPIO0, ePWM1B on GPIO1 (GPAMUX1 = 0x0005), up count, period 100 TBCLK = 1 us.
static void pwm1_updown_setup(Bench& b) {
  b.w(0x7C06, 0x0005);
  b.w(0x4000, 0x000B);                 // TBCTL: frozen, PRDLD = immediate
  b.w(0x4063, 99);                     // TBPRD
  b.w(0x406B, 25);                     // CMPA (shadow, loads at zero)
  b.w(0x4040, 0x0012);                 // AQCTLA: ZRO set, CAU clear
  b.w(0x4042, 0x0021);                 // AQCTLB: ZRO clear, CAU set
  b.w(0x4000, 0x0008);                 // TBCTL: up count, TBCLK = EPWMCLK
}

static void test_epwm_basic() {
  std::printf("ePWM up count, AQ, shadow loads\n");
  Bench b(true);
  pwm1_updown_setup(b);
  CHECK(b.r(0x4008) & 0x100);          // SHDWAFULL: CMPA waits for CTR = 0
  b.run(5 * US + 1);
  auto a = b.pin(0), bb = b.pin(1);
  CHECK(!a.empty() && a[0].drv);
  // period = 1 us between rising edges, high for 25 TBCLK = 250 ns
  std::vector<uint64_t> rise, fall;
  for (auto& e : a) (e.lv ? rise : fall).push_back(e.t);
  CHECK(rise.size() >= 4 && fall.size() >= 3);
  CHECK(rise.size() >= 2 && rise[1] - rise[0] == 1 * US);
  // first CTR = 0 after one period: CAU (CMPA = 0 still active) wins over ZRO there, so the
  // first rising edge comes one period later, when CMPA = 25 has been loaded
  CHECK(rise[0] == 2 * US);
  bool duty_ok = true;
  for (size_t i = 0; i + 1 < rise.size() && i + 1 < fall.size(); ++i)
    if (fall[i + 1] - rise[i] != 250 * NS) duty_ok = false;   // fall[0] at CAU of the first period (CMPA = 0 active then)
  CHECK(duty_ok);
  CHECK(!(b.r(0x4008) & 0x100));       // shadow loaded
  // B is the complement
  CHECK(!bb.empty() && bb.back().lv != a.back().lv);
  // CMPA = 75 written mid-period: the active value changes at the next CTR = 0
  b.edges.clear();
  b.run(500 * NS);                     // now in the middle of a period
  const uint64_t t0 = b.now;
  b.w(0x406B, 75);
  b.edges.clear();
  b.run(3 * US);
  a = b.pin(0);
  rise.clear(); fall.clear();
  for (auto& e : a) (e.lv ? rise : fall).push_back(e.t);
  CHECK(!rise.empty() && !fall.empty() && rise[0] - t0 < 1 * US && fall[0] - rise[0] == 750 * NS);
  // freeze: CTRMODE = 3 stops the counter
  b.w(0x4000, 0x0003);
  const uint16_t c = b.r(0x4004);
  b.run(2 * US);
  CHECK(b.r(0x4004) == c);
  // TBCLKSYNC = 0 stops it too
  b.w(0x4000, 0x0000);
  b.cu.set_clocks(200e6, 100e6, false);
  const uint16_t c2 = b.r(0x4004);
  b.run(2 * US);
  CHECK(b.r(0x4004) == c2);
}

static void test_epwm_deadband() {
  std::printf("ePWM up-down count with dead band\n");
  Bench b(true);
  b.w(0x7C06, 0x0005);
  b.w(0x4008, 0x0010);                 // CMPCTL: SHDWAMODE = immediate
  b.w(0x4000, 0x0008);                 // PRDLD immediate (count frozen until CTRMODE)
  b.w(0x4063, 100);                    // TBPRD: period 200 TBCLK = 2 us
  b.w(0x406B, 50);
  b.w(0x4040, 0x0060);                 // AQCTLA: CAU set, CAD clear
  b.w(0x400C, 0x000B);                 // DBCTL: OUT_MODE = 3, POLSEL = 2 (B inverted): complementary
  b.w(0x4051, 10);                     // DBRED 100 ns
  b.w(0x4053, 20);                     // DBFED 200 ns
  b.w(0x4000, 0x000A);                 // up-down
  b.run(10 * US);
  auto a = b.pin(0), bb = b.pin(1);
  // find one A rise, the B fall before it, then A fall and the following B rise
  uint64_t a_r = 0, a_f = 0, b_f = 0, b_r = 0;
  for (auto& e : a) if (e.t > 3 * US) { if (e.lv && !a_r) a_r = e.t; if (!e.lv && a_r && !a_f) a_f = e.t; }
  for (auto& e : bb) if (e.t > 3 * US - 200 * NS) { if (!e.lv && !b_f) b_f = e.t; if (e.lv && b_f && e.t > a_f && a_f && !b_r) b_r = e.t; }
  CHECK(a_r && b_f && a_r - b_f == 100 * NS);   // rising edge delay
  CHECK(a_f && b_r && b_r - a_f == 200 * NS);   // falling edge delay
  CHECK(a_f - a_r == 1000 * NS - 100 * NS);     // high from CAU (ctr 50 up) to CAD (ctr 50 down) = 100 TBCLK, minus RED
  // the outputs never overlap high
  bool overlap = false;
  bool la = false, lb = false;
  std::vector<Edge> both;
  for (auto& e : b.edges) if (e.pin <= 1) both.push_back(e);
  for (auto& e : both) { (e.pin ? lb : la) = e.lv; if (la && lb) overlap = true; }
  CHECK(!overlap);
}

static void test_et_adc() {
  std::printf("ePWM SOCA -> ADC, interrupts, flags\n");
  Bench b(true);
  pwm1_updown_setup(b);
  b.w(0x40A4, 0x090A);                 // ETSEL: SOCAEN, SOCASEL = zero; INTEN, INTSEL = period
  b.w(0x40A6, 0x0102);                 // ETPS: SOCAPRD = 1, INTPRD = 2
  b.cu.set_analog(0, 3, 1.5);
  b.w(0x7401, 0x0006);                 // ADCA CTL2: /4 (ADCCLK 50 MHz), 12 bit
  b.w(0x7400, 0x0084);                 // CTL1: ADCPWDNZ, INTPULSEPOS = end of conversion
  b.w32(0x7410, (5u << 20) | (3u << 15) | 19);   // SOC0: EPWM1 SOCA, ADCINA3, 20 SYSCLK window
  b.w(0x7407, 0x0020);                 // INTSEL1N2: ADCINT1 on EOC0
  b.run(1 * US + 1);
  CHECK(b.count(1, 1) == 0);           // conversion not done yet at the first CTR = 0
  b.run(400 * NS);
  CHECK(b.count(1, 1) == 1);
  // EOC 100 ns window + 10.5 ADCCLK (210 ns) after the SOC at t = 1 us
  CHECK(!b.irqs.empty() && b.irqs[0].t == 1 * US + 310 * NS);
  CHECK(b.r(0x0B00) == 2048);          // 1.5 V of 3.0 V, 12 bit
  CHECK(b.r(0x7403) & 1);              // ADCINT1 flag
  b.run(3 * US);
  CHECK(b.count(1, 1) == 1);           // flag not cleared: no new pulse
  CHECK(b.r(0x7405) & 1);              // INTOVF
  b.w(0x7404, 1);                      // INTFLGCLR
  b.w(0x7406, 1);                      // INTOVFCLR
  b.run(1 * US);
  CHECK(b.count(1, 1) == 2);
  // ePWM INT every 2nd period, ETFLG.INT blocks further ones
  CHECK(b.count(3, 1) == 1);
  CHECK(b.r(0x40A8) & 1);
  b.w(0x40AA, 1);                      // ETCLR
  b.run(2 * US);
  CHECK(b.count(3, 1) >= 2);
  // ETFRC.SOCA starts a conversion at once
  b.w(0x7404, 1);
  const int n = b.count(1, 1);
  b.cu.set_analog(0, 3, 0.75);
  b.w(0x40A4, 0x080A);                 // SOCASEL = 0 (DCAEVT1): only the force triggers now
  b.w(0x40AC, 4);
  b.run(400 * NS);
  CHECK(b.count(1, 1) == n + 1 && b.r(0x0B00) == 1024);
}

static void test_adc() {
  std::printf("ADC priorities, modes, EALLOW\n");
  Bench b(false);
  std::vector<unsigned> order;
  b.cu.adc(1).on_conversion = [&](unsigned s, unsigned, double, uint16_t) { order.push_back(s); };
  b.w(0x7481, 0x0006);                 // ADCB
  b.w(0x7480, 0x0084);
  for (unsigned s = 0; s < 3; ++s) b.w32(0x7490 + 2 * s, (s << 15) | 9);   // SOC0-2: SW only, ch 0-2
  b.w32(0x7490 + 2 * 15, (4u << 15) | 9);
  b.cu.set_analog(1, 0, 0.0);
  b.cu.set_analog(1, 1, 3.5);          // above VREFHI: clamps
  b.cu.set_analog(1, 2, 1.0);
  b.w(0x748D, 0x0007);                 // SOCFRC1: SOC0-2 together
  b.run(5 * US);
  CHECK(order.size() == 3 && order[0] == 0 && order[1] == 1 && order[2] == 2);
  CHECK(b.r(0x0B20) == 0 && b.r(0x0B21) == 4095 && b.r(0x0B22) == 1365);
  // round robin goes on after the last one converted: SOC15 before SOC0
  order.clear();
  b.w(0x748D, 0x8001);
  b.run(5 * US);
  CHECK(order.size() == 2 && order[0] == 15 && order[1] == 0);
  // high priority: SOC0..1 first whatever the pointer
  b.w(0x7489, 0x0002);
  order.clear();
  b.w(0x748D, 0x8002);
  b.run(5 * US);
  CHECK(order.size() == 2 && order[0] == 1 && order[1] == 15);
  // 16-bit differential: (2.0 - 1.0) / 6.0 + 0.5 of 65536
  b.w(0x7481, 0x00C6);
  b.cu.set_analog(1, 0, 2.0);
  b.cu.set_analog(1, 1, 1.0);
  b.w(0x748D, 0x0001);
  b.run(5 * US);
  CHECK(b.r(0x0B20) == 43690);
  // EALLOW: CTL2 write without EALLOW is ignored and reported
  b.w(0x7481, 0x0006, false);
  CHECK(b.r(0x7481) == 0x00C6 && !b.prot.empty());
  // powered down: no conversion
  b.w(0x7480, 0x0004);
  order.clear();
  b.w(0x748D, 0x0001);
  b.run(5 * US);
  CHECK(order.empty() && (b.r(0x748C) & 1));
  b.w(0x7480, 0x0084);                 // power up: the pending SOC converts
  b.run(5 * US);
  CHECK(order.size() == 1);
  // ADCINT2 re-trigger chain: SOC1 triggered by ADCINT2 (EOC0)
  b.w32(0x7490 + 2, (1u << 15) | 9);
  b.w(0x7487, 0x2000);                 // ADCB INTSEL1N2: INT2E, INT2SEL = 0
  b.w(0x748A, 0x0008);                 // INTSOCSEL1: SOC1 <- ADCINT2
  order.clear();
  b.w(0x748D, 0x0001);
  b.run(5 * US);
  CHECK(order.size() == 2 && order[0] == 0 && order[1] == 1);
  CHECK(b.count(10, 6) == 1);          // ADCB INT2 -> PIE 10.6
}

// quadrature forward step on (A, B) pins
static void quad(Bench& b, unsigned pa, unsigned pb, int steps, uint64_t dt) {
  static int phase = 0;
  for (int i = 0; i < std::abs(steps); ++i) {
    phase = (phase + (steps > 0 ? 1 : 3)) & 3;
    static const bool A[4] = {0, 1, 1, 0}, B[4] = {0, 0, 1, 1};
    b.g.set_input(pa, A[phase]);
    b.g.set_input(pb, B[phase]);
    b.run(dt);
  }
}

static void test_eqep() {
  std::printf("eQEP decoder, index, unit timer, capture\n");
  Bench b(true);
  b.w(0x7C08, 0x4500);                 // GPIO20/21/23 -> EQEP1A/B/I (mux 1)
  b.w32(0x5104, 0xFFFF);               // QPOSMAX
  b.w(0x5115, 0x1018);                 // QEPCTL: PCRM = max, IEL = rising, QPEN
  quad(b, 20, 21, 40, 1 * US);
  CHECK(b.r32(0x5100) == 40);
  CHECK(b.r(0x511C) & 0x20);           // QDF: forward
  quad(b, 20, 21, -10, 1 * US);
  CHECK(b.r32(0x5100) == 30);
  CHECK(!(b.r(0x511C) & 0x20) && (b.r(0x5119) & 0x8));   // reverse, QDC flag
  b.g.set_input(23, true);             // index
  CHECK(b.r32(0x5108) == 30 && (b.r(0x5119) & 0x400) && (b.r(0x511C) & 2));   // QPOSILAT, IEL, FIMF
  b.g.set_input(23, false);
  quad(b, 20, 21, -40, 1 * US);        // underflow past 0 -> QPOSMAX
  CHECK(b.r32(0x5100) == 0xFFFF - 9 && (b.r(0x5119) & 0x20));   // PCU
  // PCRM = 0: reset at the index event (reverse -> QPOSMAX)
  b.w(0x5115, 0x0018);
  b.g.set_input(23, true);
  CHECK(b.r32(0x5100) == 0xFFFF);
  b.g.set_input(23, false);
  quad(b, 20, 21, 5, 1 * US);
  b.g.set_input(23, true);
  CHECK(b.r32(0x5100) == 0);
  b.g.set_input(23, false);
  // unit timer: 1 ms, UTO interrupt, QPOSLAT latched
  b.w(0x511A, 0xFFFF);                 // QCLR
  b.w32(0x5110, 199999);               // QUPRD
  b.w(0x5118, 0x0800);                 // QEINT: UTO
  b.w(0x5115, 0x101A);                 // + UTE
  b.irqs.clear();
  const uint64_t t0 = b.now;
  quad(b, 20, 21, 12, 10 * US);
  b.run(1 * US * 1000 - 120 * US);
  CHECK(b.count(5, 1) == 1 && b.irqs[0].t - t0 == 1000 * US);
  CHECK(b.r32(0x510C) == 12);          // QPOSLAT at the time out
  // capture: SYSCLK/128, unit event every 4 counts, 4 counts in 40 us -> 40 us / 640 ns = 62
  b.w(0x5116, 0x8072);
  quad(b, 20, 21, 8, 10 * US);
  CHECK(b.r(0x511E) == 62);
  CHECK(b.r(0x511C) & 0x80);           // UPEVNT
}

static void test_trip() {
  std::printf("CMPSS -> ePWM X-BAR -> digital compare trip; TZ1 from input X-BAR\n");
  Bench b(true);
  pwm1_updown_setup(b);
  b.w(0x5C80, 0x8000);                 // CMPSS1 COMPCTL: COMPDACE, CTRIPH async, negative = DAC
  b.w(0x5C86, 2048);                   // DACHVALS: 1.65 V of 3.3 V
  b.w(0x7A20, 0x0001);                 // EPWMXBAR TRIP4: MUX0 (CMPSS1 CTRIPH) enabled
  b.w(0x40C0, 0x0003);                 // DCTRIPSEL: DCAH = TRIPIN4
  b.w(0x4082, 0x0002);                 // TZDCSEL: DCAEVT1 = DCAH high
  b.w(0x4080, 0x4000);                 // TZSEL: DCAEVT1 one-shot
  b.w(0x4084, 0x000A);                 // TZCTL: A low, B low
  b.w(0x408D, 0x0004);                 // TZEINT: OST
  b.run(2 * US + 100 * NS);            // A high now (first 250 ns of the period)
  CHECK(b.g.level(0));
  b.cu.set_cmpss_input(1, Cmpss::HP, 2.0);
  CHECK(b.cu.cmpss(1).ctrip_h() && b.cu.trip_out(4));
  CHECK(!b.g.level(0) && !b.g.level(1));
  CHECK(b.count(2, 1) == 1);           // EPWM1_TZ
  CHECK((b.r(0x4093) & 0x0D) == 0x0D); // TZFLG: INT, OST, DCAEVT1
  CHECK(b.r(0x4095) & 0x40);           // TZOSTFLG: DCAEVT1
  b.cu.set_cmpss_input(1, Cmpss::HP, 1.0);
  b.run(3 * US);
  CHECK(!b.g.level(0) && b.pin(0).back().t < b.now - 2 * US);   // still tripped
  b.w(0x4097, 0x0005);                 // TZCLR: OST, INT
  b.run(2 * US);
  CHECK(b.pin(0).back().t > b.now - 2 * US);                    // switching again
  // EALLOW: TZSEL without EALLOW is ignored
  b.w(0x4080, 0x0000, false);
  CHECK(b.r(0x4080) == 0x4000);
  // TZ1 = INPUT1 (GPIO40), cycle by cycle, A low
  b.w(0x4080, 0x0001);
  b.w(0x7900, 40);                     // INPUT1SELECT = GPIO40
  b.g.set_input(40, true);
  b.run(2 * US);
  b.g.set_input(40, false);            // TZ1 active
  CHECK(b.r(0x4093) & 0x2);            // CBC
  b.run(3 * US);
  CHECK(!b.g.level(0) && b.pin(0).back().t < b.now - 2 * US);
  b.g.set_input(40, true);             // released: ends at the next CTR = 0
  b.run(2 * US);
  CHECK(b.pin(0).back().t > b.now - 2 * US);
}

static void test_sync_and_pins() {
  std::printf("sync chain (F2838x SYNCINSEL, F2837xD chain), pin mux release\n");
  {
    Bench b(true);
    for (uint32_t base : {0x4000u, 0x4100u}) {
      b.w(base + 0x63, 99);
      b.w(base + 0x00, 0x0008);
    }
    b.w(0x4006, 0x0002);               // ePWM1 SYNCOUTEN: ZEROEN
    b.w(0x4161, 50);                   // ePWM2 TBPHS
    b.w(0x4104, 20);                   // ePWM2 starts elsewhere
    b.w(0x4100, 0x000C);               // ePWM2: PHSEN, up count (SYNCINSEL = 1 at reset)
    b.w(0x4000, 0x0008);               // ePWM1 up count
    b.run(3 * US + 370 * NS);
    const unsigned c1 = b.r(0x4004), c2 = b.r(0x4104);
    CHECK((c2 + 100 - c1) % 100 == 50);
    CHECK(b.r(0x4105) & 2);            // SYNCI
  }
  {
    Bench b(false);
    for (uint32_t n = 0; n < 4; ++n) {
      b.w(0x4000 + 0x100 * n, 0x000B);   // PRDLD immediate, frozen
      b.w(0x4000 + 0x100 * n + 0x63, 99);
      b.w(0x4000 + 0x100 * n + 0x61, uint16_t(10 * n));   // TBPHS
      b.w(0x4000 + 0x100 * n + 0x04, uint16_t(7 * n + 3));
    }
    b.w(0x4100, 0x000C);               // ePWM2: PHSEN, SYNCOSEL = 0 (pass through)
    b.w(0x4200, 0x000C);               // ePWM3: PHSEN
    b.w(0x4300, 0x000C);               // ePWM4: PHSEN (EPWM1 via SYNCSELECT reset)
    b.w(0x4000, 0x0010);               // ePWM1: SYNCOSEL = CTR zero, up count
    b.run(2 * US + 430 * NS);
    const unsigned c1 = b.r(0x4004);
    CHECK((b.r(0x4104) + 100 - c1) % 100 == 10);
    CHECK((b.r(0x4204) + 100 - c1) % 100 == 20);
    CHECK((b.r(0x4304) + 100 - c1) % 100 == 30);
    CHECK(b.cu.epwm_count() == 12);
  }
  {
    Bench b(true);
    pwm1_updown_setup(b);
    b.run(2 * US);
    CHECK(b.g.alt(0) >= 0 && b.g.driven(0));
    b.w(0x7C06, 0x0000);               // back to GPIO (input)
    CHECK(b.g.alt(0) < 0 && !b.g.driven(0));
    CHECK(!b.edges.back().drv);
    const size_t n = b.edges.size();
    b.run(3 * US);
    CHECK(b.pin(0).size() == b.pin(0).size() && b.edges.size() == n);   // GPIO0 no longer follows ePWM1A
    // ePWM13A on GPIO24 (GMUX 3, MUX 1) exists only on F2838x
    b.w(0x7C08, 0x0000);
    b.w(0x7C23, 0x0003);               // GPAGMUX2 (pins 24-31): GPIO24 group 3
    b.w(0x7C09, 0x0001);               // GPAMUX2 (pins 24-31): GPIO24 mux 1 -> 13
    CHECK(b.g.mux(24) == 13 && b.g.alt(24) >= 0);
  }
}

int main() {
  test_epwm_basic();
  test_epwm_deadband();
  test_et_adc();
  test_adc();
  test_eqep();
  test_trip();
  test_sync_and_pins();
  std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
