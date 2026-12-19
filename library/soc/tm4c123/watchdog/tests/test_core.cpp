// SPDX-License-Identifier: Apache-2.0
#include <vector>

#include "dt/soc/tm4c123/watchdog/wdt_core.hpp"
#include "mini_test.hpp"

using namespace dt::soc::tm4c123::watchdog;

namespace {
constexpr Ps MS = 1000000000ull;
Core make(unsigned idx, double hz) { Config c; c.index = idx; c.clk_hz = hz; return Core(c); }
void run_to(Core& c, Ps t) {
  for (int g = 0; g < 100000; ++g) { const Ps d = c.next_deadline(); if (d == kNever || d > t) break; c.advance(d); }
  c.advance(t);
}
}  // namespace

TEST(reset_values) {
  Core w0 = make(0, 80e6), w1 = make(1, 16e6);
  CHECK_EQ(w0.peek(reg::LOAD), 0xFFFFFFFFu);
  CHECK_EQ(w0.peek(reg::VALUE), 0xFFFFFFFFu);
  CHECK_EQ(w0.peek(reg::CTL), 0u);
  CHECK_EQ(w1.peek(reg::CTL), CTL_WRC);
  CHECK_EQ(w0.peek(reg::LOCK), 0u);
  CHECK_EQ(w0.peek(0xFE0), 0x05u);
  CHECK(!w0.running());
  CHECK_EQ(w0.next_deadline(), kNever);
}

TEST(interrupt_then_reset) {
  Core w = make(0, 80e6);
  int irq_edges = 0, resets = 0;
  w.on_irq = [&](bool l) { if (l) ++irq_edges; };
  w.on_reset_request = [&] { ++resets; };
  w.write(reg::LOAD, 80000000, 0);  // 1 s
  w.write(reg::CTL, CTL_INTEN | CTL_RESEN, 0);
  CHECK(w.running());
  run_to(w, 999 * MS);
  CHECK(!w.ris());
  run_to(w, 1001 * MS);
  CHECK(w.ris());
  CHECK(w.irq());
  CHECK_EQ(irq_edges, 1);
  CHECK_EQ(resets, 0);
  run_to(w, 2001 * MS);
  CHECK_EQ(resets, 1);
}

TEST(feeding_by_icr_prevents_reset) {
  Core w = make(0, 80e6);
  int resets = 0;
  w.on_reset_request = [&] { ++resets; };
  w.write(reg::LOAD, 8000000, 0);  // 100 ms
  w.write(reg::CTL, CTL_INTEN | CTL_RESEN, 0);
  for (int k = 1; k <= 30; ++k) {  // ISR-style: clear every 150 ms (after each first time-out)
    run_to(w, k * 150 * MS);
    if (w.ris()) w.write(reg::ICR, 1, w.now());
  }
  CHECK_EQ(resets, 0);
  CHECK(w.value() <= 8000000u);
}

TEST(inten_is_sticky_and_nmi) {
  Core w = make(0, 16e6);
  bool nmi = false;
  w.on_nmi = [&](bool l) { nmi = l; };
  w.write(reg::LOAD, 16000, 0);
  w.write(reg::CTL, CTL_INTEN | CTL_INTTYPE, 0);
  w.write(reg::CTL, 0, 0);  // INTEN cannot be cleared
  CHECK_EQ(w.peek(reg::CTL) & CTL_INTEN, CTL_INTEN);
  w.write(reg::CTL, CTL_INTEN | CTL_INTTYPE, 0);
  run_to(w, 2 * MS);
  CHECK(nmi);
  CHECK(!w.irq());
  CHECK_EQ(w.peek(reg::MIS), 1u);
}

TEST(lock_blocks_writes) {
  Core w = make(0, 16e6);
  w.write(reg::LOAD, 1000, 0);
  w.write(reg::LOCK, 0, 0);
  CHECK_EQ(w.peek(reg::LOCK), 1u);
  w.write(reg::LOAD, 5, 0);
  CHECK_EQ(w.peek(reg::LOAD), 1000u);
  w.write(reg::LOCK, LOCK_KEY, 0);
  CHECK_EQ(w.peek(reg::LOCK), 0u);
  w.write(reg::LOAD, 5, 0);
  CHECK_EQ(w.peek(reg::LOAD), 5u);
}

TEST(wdt1_write_complete_flag) {
  Config c; c.index = 1; c.clk_hz = 16e6; c.wrc_cycles = 4; c.drop_busy_writes = true;
  Core w(c);
  w.write(reg::LOAD, 1234, 0);
  CHECK_EQ(w.read(reg::CTL, 100000) & CTL_WRC, 0u);  // 100 ns later: still busy (4 cycles = 250 ns)
  w.write(reg::LOAD, 99, 100000);                    // dropped
  CHECK_EQ(w.peek(reg::LOAD), 1234u);
  CHECK_EQ(w.read(reg::CTL, 300000) & CTL_WRC, CTL_WRC);
  w.write(reg::LOAD, 99, 300000);
  CHECK_EQ(w.peek(reg::LOAD), 99u);
}

TEST(debug_stall_and_clock_gate) {
  Core w = make(0, 1e6);
  w.write(reg::LOAD, 1000, 0);
  w.write(reg::TEST, TEST_STALL, 0);
  w.write(reg::CTL, CTL_INTEN, 0);
  w.advance(100000000);  // 100 us -> 100 counts
  CHECK_EQ(w.value(), 900u);
  w.set_debug_halt(true, 100000000);
  w.advance(500000000);
  CHECK_EQ(w.value(), 900u);
  w.set_debug_halt(false, 500000000);
  w.set_clock_enabled(false, 600000000);
  w.advance(900000000);
  CHECK_EQ(w.value(), 800u);
}

TEST(long_run_without_reset_enable) {
  Core w = make(0, 80e6);
  w.write(reg::LOAD, 800, 0);  // 10 us
  w.write(reg::CTL, CTL_INTEN, 0);
  w.advance(10000 * MS);  // 1e6 periods in one call
  CHECK(w.ris());
  CHECK_EQ(w.reset_requests(), 0u);
}

int main() { return mt::run_all(); }
