// SPDX-License-Identifier: Apache-2.0
// F28388D control peripherals on the device (plan step M6): CPU1 firmware (fw_m6.py) sets up
// ePWM1 with an ADC trigger and a CMPSS trip, ADCA, eQEP1 and gives ePWM2 to CPU2 (CPUSEL0);
// CPU2 runs ePWM2 with its own interrupt. The test drives the analog input, the encoder pins and
// the comparator input and checks the pins, the interrupts and the results in each core's RAM.
// Expected values from the register settings: SYSCLK 200 MHz, EPWMCLK = TBCLK 100 MHz.
#include <algorithm>
#include <cstdio>
#include <string>
#include <vector>

#include "dt/soc/c2000/loader.hpp"
#include "dt/soc/f28388d/device.hpp"

using namespace dt::soc::f28388d;
using dt::soc::c2000::Chunk;
using dt::soc::c2000::Image;
using dt::soc::c2000::ImageFormat;

static int g_fail = 0, g_pass = 0;
#define CHECK(c)                                                              \
  do {                                                                        \
    if (c) ++g_pass;                                                          \
    else { ++g_fail; std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } \
  } while (0)

static const std::vector<uint16_t> kFw1 = {
#include "fw_m6_cpu1.inc"
};
static const std::vector<uint16_t> kFw2 = {
#include "fw_m6_cpu2.inc"
};
#include "../../cpu1/tests/ti_driverlib_code.inc"

constexpr uint64_t US = 1000000, MS = 1000000000ull;

static Image image(const std::vector<uint16_t>& fw, bool with_setclock) {
  Image img;
  img.format = ImageFormat::Elf;
  img.chunks.push_back(Chunk{0x080000, fw, ".text"});
  if (with_setclock) img.chunks.push_back(Chunk{kTiCodeBase, kTiCode, ".text:driverlib"});
  img.entry = 0x080000;
  img.has_entry = true;
  return img;
}

struct Edge { uint64_t t; unsigned pin; bool lv; bool drv; };

// rising edges of a pin after t0, and the high time that follows each
static void waveform(const std::vector<Edge>& e, unsigned pin, uint64_t t0, std::vector<uint64_t>& rise,
                     std::vector<uint64_t>& high) {
  uint64_t r = 0;
  for (const auto& x : e) {
    if (x.pin != pin || x.t < t0) continue;
    if (x.lv) { r = x.t; rise.push_back(x.t); }
    else if (r) { high.push_back(x.t - r); r = 0; }
  }
}

static bool near(uint64_t v, uint64_t want, uint64_t tol) { return v + tol >= want && v <= want + tol; }

int main() {
  std::printf("F28388D M6: ePWM, ADC, eQEP, CMPSS on CPU1 and CPU2\n");
  F28388dConfig cfg;
  cfg.cpu1.persist_flash = false;
  cfg.cpu2.persist_flash = false;
  F28388d d(cfg);
  std::vector<Edge> edges;
  std::vector<dt::obs::Event> ev;
  d.cpu1().on_pin = [&](unsigned pin, bool lv, bool drv) { edges.push_back({d.cpu1().now_ps(), pin, lv, drv}); };
  d.set_event_sink([&](const dt::obs::Event& e) { ev.push_back(e); });
  CHECK(d.cpu1().load_image(image(kFw1, true)));
  CHECK(d.cpu2().load_image(image(kFw2, false)));
  d.cpu2().reset("power-on");
  d.cpu1().reset("power-on");
  auto& cu = d.cpu1().control();
  cu.set_analog(0, 2, 1.2);   // ADCINA2
  auto ls1 = [&](uint32_t o) { return d.cpu1().peek(0x8000 + o); };
  auto ls2 = [&](uint32_t o) { return d.cpu2().peek(0x8000 + o); };

  CHECK(d.run_until([&] { return ls1(0) == 0xC0DE; }, 5 * MS));
  CHECK(ls2(0) == 0xC0DE);
  const uint64_t t0 = d.now_ps();
  CHECK(cu.epwm(1).tbclk_hz() == 100e6);
  d.run_for(2 * MS);

  // ---- ePWM1 on GPIO0/1 (CPU1): 20 kHz, A high 25 %, B high 50 %
  std::vector<uint64_t> rise, high;
  waveform(edges, 0, t0 + 100 * US, rise, high);
  CHECK(rise.size() >= 35 && rise.size() <= 40);
  bool per = true, duty = true;
  for (size_t i = 1; i < rise.size(); ++i) per &= near(rise[i] - rise[i - 1], 50 * US, 50000);
  for (auto h : high) duty &= near(h, 12500000, 50000);
  CHECK(per && duty);
  rise.clear(); high.clear();
  waveform(edges, 1, t0 + 100 * US, rise, high);
  duty = !high.empty();
  for (auto h : high) duty &= near(h, 25 * US, 50000);
  CHECK(duty);
  // ---- ePWM2 on GPIO2 (CPU2's by CPUSEL0): 10 kHz, A high 25 %
  rise.clear(); high.clear();
  waveform(edges, 2, t0 + 100 * US, rise, high);
  CHECK(rise.size() >= 18 && rise.size() <= 20);
  per = true; duty = !high.empty();
  for (size_t i = 1; i < rise.size(); ++i) per &= near(rise[i] - rise[i - 1], 100 * US, 50000);
  for (auto h : high) duty &= near(h, 25 * US, 50000);
  CHECK(per && duty);
  // ---- interrupts: ePWM1 INT and ADCA1 on CPU1 every period, ePWM2 INT on CPU2
  const unsigned n_pwm = ls1(0x12), n_adc = ls1(0x10), n_pwm2 = ls2(0x10);
  std::printf("  ePWM1 INT %u, ADCA1 %u, ePWM2 INT (CPU2) %u, result %u, edges %zu\n", n_pwm, n_adc, n_pwm2, ls1(0x11), edges.size());
  CHECK(n_pwm >= 39 && n_pwm <= 41);
  CHECK(n_adc >= 39 && n_adc <= 41);
  CHECK(n_pwm2 >= 19 && n_pwm2 <= 21);
  CHECK(ls1(0x11) == 1638);   // 1.2 V of 3.0 V, 12 bit
  CHECK(ls2(0x1E) == 0);      // CPU2 read ePWM1 (CPU1's): 0
  int denied = 0, owner = 0;
  for (auto& e : ev) {
    if (e.type == "periph_owner_denied" && e.source == "f28388d_cpu2") ++denied;
    if (e.type == "periph_owner" && e.data.count("register") && e.data.at("register") == "CPUSEL0") ++owner;
  }
  CHECK(denied == 1 && owner == 1);
  // CPU1 cannot reach ePWM2 any more
  dt::cpu::c28x::Access acc;
  uint16_t v = 0xFFFF;
  d.cpu1().read16(0x4163, v, acc);
  CHECK(v == 0);
  d.cpu2().read16(0x4163, v, acc);
  CHECK(v == 9999);
  // the ADC input follows the board
  cu.set_analog(0, 2, 2.4);
  d.run_for(200 * US);
  CHECK(ls1(0x11) == 3276);

  // ---- eQEP1: 100 counts forward (QA leads) then the 10 ms unit time out latches the position
  static const bool A[4] = {0, 1, 1, 0}, B[4] = {0, 0, 1, 1};
  int ph = 0;
  for (int i = 0; i < 100; ++i) {
    ph = (ph + 1) & 3;
    d.cpu1().gpio().set_input(20, A[ph]);
    d.cpu1().gpio().set_input(21, B[ph]);
    d.run_for(20 * US);
  }
  CHECK(cu.eqep(1).qposcnt() == 100);
  CHECK(d.run_until([&] { return ls1(0x18) >= 1; }, 12 * MS));
  CHECK(ls1(0x16) == 100 && ls1(0x17) == 0);
  CHECK(d.now_ps() - t0 >= 10 * MS - 10 * US && d.now_ps() - t0 <= 10 * MS + 20 * US);

  // ---- CMPSS1 above its DAC (1.65 V): one-shot trip, ePWM1 A and B low, ePWM2 goes on
  CHECK(ls1(0x13) == 0);
  cu.set_cmpss_input(1, dt::soc::c2000::Cmpss::HP, 2.0);
  d.run_for(300 * US);
  CHECK(ls1(0x13) == 1);
  CHECK((ls1(0x14) & 0x0D) == 0x0D);   // TZFLG: INT, OST, DCAEVT1
  CHECK(!d.cpu1().gpio().level(0) && !d.cpu1().gpio().level(1));
  const uint64_t t_trip = d.now_ps() - 250 * US;
  int after0 = 0, after2 = 0;
  for (auto& e : edges) if (e.t > t_trip) { after0 += e.pin == 0; after2 += e.pin == 2; }
  CHECK(after0 == 0 && after2 >= 4);
  cu.set_cmpss_input(1, dt::soc::c2000::Cmpss::HP, 1.0);
  d.run_for(300 * US);
  CHECK(!d.cpu1().gpio().level(0) && ls1(0x13) == 1);   // one-shot: stays until TZCLR

  // ---- device reset: the control units back to reset, pins released
  d.cpu1().reset("XRS");
  CHECK(d.cpu1().gpio().alt(0) < 0 && cu.epwm(1).tbctr() == 0);
  std::printf("%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
