// SPDX-License-Identifier: Apache-2.0
// External interrupts XINT1-5 (Xint) and their lines from the pins through the input X-BAR
// (Gpio -> ControlUnits -> Xint), without a CPU. Expected values from C2000Ware gpio.h / hw_xint.h
// / hw_ints.h and the data sheet's input X-BAR table.
#include <cstdio>
#include <vector>

#include "dt/soc/c2000/control.hpp"
#include "dt/soc/c2000/gpio.hpp"
#include "dt/soc/c2000/xint.hpp"

using namespace dt::soc::c2000;

static int g_fail = 0, g_pass = 0;
#define CHECK(c)                                                              \
  do {                                                                        \
    if (c) ++g_pass;                                                          \
    else { ++g_fail; std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } \
  } while (0)

static const BusCtx kCpu{};
constexpr uint64_t US = 1000000;

static void test_lines() {
  const unsigned in[5] = {4, 5, 6, 13, 14}, grp[5] = {1, 1, 12, 12, 12}, idx[5] = {4, 5, 1, 2, 3};
  for (unsigned k = 1; k <= 5; ++k) {
    CHECK(Xint::xbar_input(k) == in[k - 1]);
    CHECK(Xint::from_xbar_input(in[k - 1]) == k);
    CHECK(Xint::pie_line(k).group == grp[k - 1] && Xint::pie_line(k).index == idx[k - 1]);
  }
  CHECK(Xint::from_xbar_input(1) == 0 && Xint::from_xbar_input(16) == 0);
  CHECK(Xint::xbar_input(0) == 0 && Xint::xbar_input(6) == 0);
}

static void test_edges() {
  Xint x;
  int n = 0;
  unsigned last = 0;
  x.on_interrupt = [&](unsigned k) { ++n; last = k; };
  auto pulse = [&](unsigned k) { x.set_line(k, true); const int up = n; x.set_line(k, false); return up; };
  // disabled: nothing, whatever the polarity
  x.write(0, 0x000C, kCpu);
  pulse(1);
  CHECK(n == 0);
  // rising
  x.write(0, 0x0005, kCpu);
  CHECK(pulse(1) == 1 && n == 1 && last == 1);
  x.set_line(1, false);                       // no change of the line: nothing
  CHECK(n == 1);
  // falling (0) and the other encoding of falling (2)
  for (uint16_t cr : {uint16_t(0x0001), uint16_t(0x0009)}) {
    n = 0;
    x.write(1, cr, kCpu);
    CHECK(pulse(2) == 0 && n == 1 && last == 2);
  }
  // both edges, XINT4 and XINT5 too
  for (unsigned k : {3u, 4u, 5u}) {
    n = 0;
    x.write(k - 1, 0x000D, kCpu);
    CHECK(pulse(k) == 1 && n == 2 && last == k);
  }
  // a line that is active already when the interrupt is enabled requests nothing
  Xint y;
  n = 0;
  y.on_interrupt = x.on_interrupt;
  y.set_line(1, true);
  y.write(0, 0x0005, kCpu);
  CHECK(n == 0 && y.line(1));
  y.set_line(1, false);
  y.set_line(1, true);
  CHECK(n == 1);
  // reset: registers cleared, the line stays what the pin is
  y.reset();
  CHECK(y.read(0, kCpu) == 0 && y.line(1));
  // only ENABLE and POLARITY exist; reserved words read 0
  y.write(4, 0xFFFF, kCpu);
  CHECK(y.read(4, kCpu) == 0x000D);
  y.write(5, 0xFFFF, kCpu);
  CHECK(y.read(5, kCpu) == 0);
}

static void test_counter() {
  Xint x;
  x.set_sysclk_hz(200e6);
  x.advance(10 * US);
  CHECK(x.read(0x8, kCpu) == 0);              // disabled: stands still
  x.write(0, 0x0005, kCpu);
  x.set_line(1, true);
  x.advance(10 * US);
  CHECK(x.read(0x8, kCpu) == 2000);           // 10 us x 200 MHz
  x.set_line(1, false);                       // not the selected edge: goes on
  x.advance(10 * US);
  CHECK(x.read(0x8, kCpu) == 4000);
  x.set_line(1, true);
  CHECK(x.read(0x8, kCpu) == 0);
  x.advance(400 * US);
  CHECK(x.read(0x8, kCpu) == 80000 - 65536);  // wraps
  x.write(0x8, 0x1234, kCpu);                 // read only
  CHECK(x.read(0x8, kCpu) == 80000 - 65536);
  x.write(0, 0x0004, kCpu);                   // disabled: stops
  x.advance(10 * US);
  CHECK(x.read(0x8, kCpu) == 80000 - 65536);
  CHECK(x.read(0xB, kCpu) == 0);              // XINT4 and XINT5 have no counter
}

static void test_pins() {
  Gpio g{169};
  ControlUnits cu{ControlConfig{16, true, 3, 8, 3.0, 3.3}, g};
  Xint x;
  std::vector<unsigned> got;
  x.on_interrupt = [&](unsigned k) { got.push_back(k); };
  cu.on_input_xbar = [&](unsigned n, bool lv) { x.set_line(Xint::from_xbar_input(n), lv); };
  g.on_pin = [&](unsigned p, bool, bool) { cu.pin_changed(p); };
  g.on_input = [&](unsigned p, bool) { cu.pin_changed(p); };
  g.on_ctrl_write = [&](uint32_t) { cu.remap_pins(); };
  cu.reset();
  Peripheral* xbar = nullptr;
  for (const auto& f : cu.frames()) if (f.base == 0x7900) xbar = f.p;
  CHECK(xbar != nullptr);
  if (!xbar) return;
  BusCtx ea;
  ea.eallow = true;
  xbar->write(3, 60, kCpu);                   // INPUT4SELECT without EALLOW: refused
  CHECK(xbar->read(3, kCpu) == 0);
  xbar->write(3, 60, ea);                     // XINT1 <- GPIO60
  xbar->write(13, 133, ea);                   // INPUT14SELECT: XINT5 <- GPIO133
  x.write(0, 0x0005, kCpu);
  x.write(4, 0x0001, kCpu);
  g.set_input(60, true);
  CHECK(got.size() == 1 && got[0] == 1);
  g.set_input(61, true);                      // another pin
  g.set_input(60, false);
  CHECK(got.size() == 1);
  g.set_input(133, true);
  CHECK(got.size() == 1);
  g.set_input(133, false);                    // XINT5: falling
  CHECK(got.size() == 2 && got[1] == 5);
  // the pin driven by the device itself works too (software test of the interrupt)
  g.ctrl_write(0x40 + 0x0B, 1u << 12);        // GPBDIR: GPIO60 output (low)
  g.data_write(8 + 3, 1u << 12);              // GPBSET
  CHECK(got.size() == 3 && got[2] == 1);
  // selecting a pin that is high is an edge at the X-BAR output [A-XI4]
  g.data_write(8 + 5, 1u << 12);              // GPBCLEAR
  xbar->write(3, 61, ea);
  CHECK(got.size() == 4 && got[3] == 1);
  // a reset of the X-BAR (GPIO0 selected again) with XINT1 off gives nothing
  x.reset();
  cu.reset();
  CHECK(got.size() == 4 && !x.line(1));
}

int main() {
  test_lines();
  test_edges();
  test_counter();
  test_pins();
  std::printf("%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
