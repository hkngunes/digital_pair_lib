// SPDX-License-Identifier: Apache-2.0
// Unit tests for the TM4C123 QEI core (no SystemC).
#include "dt/soc/tm4c123/qei/qei_core.hpp"
#include "mini_test.hpp"

using namespace dt::soc::tm4c123::qei;

namespace {
constexpr Ps US = 1000000;
struct F {
  Core c;
  Ps t = 0;
  bool irq = false;
  F() { c.on_irq = [this](bool l) { irq = l; }; }
  void in(bool a, bool b, bool i = false) { t += 10 * US; c.set_inputs(a, b, i, t); }
  // One quadrature cycle forward: 00 -> 10 -> 11 -> 01 -> 00 (PhA leads).
  void fwd_cycle(int n = 1) { for (int k = 0; k < n; ++k) { in(1, 0); in(1, 1); in(0, 1); in(0, 0); } }
  void bwd_cycle(int n = 1) { for (int k = 0; k < n; ++k) { in(0, 1); in(1, 1); in(1, 0); in(0, 0); } }
  void cfg(uint32_t ctl, uint32_t maxpos = 0xFFF) { c.write(MAXPOS, maxpos, t); c.write(CTL, ctl, t); }
};
}  // namespace

TEST(reset_and_map) {
  Core c;
  for (uint32_t off = 0; off <= ISC; off += 4) CHECK_EQ(c.read(off, 0), 0u);
  CHECK(c.has_register(ISC));
  CHECK(!c.has_register(0x2C));
}

TEST(x4_forward_and_x2) {
  F f;
  f.cfg(CTL_ENABLE | CTL_CAPMODE);
  f.fwd_cycle(3);
  CHECK_EQ(f.c.read(POS, f.t), 12u);
  CHECK_EQ(f.c.read(STAT, f.t), 0u);
  F g;
  g.cfg(CTL_ENABLE);  // CAPMODE 0: PhA edges only
  g.fwd_cycle(3);
  CHECK_EQ(g.c.read(POS, g.t), 6u);
}

TEST(backward_direction_and_wrap) {
  F f;
  f.cfg(CTL_ENABLE | CTL_CAPMODE, 99);
  f.c.write(INTEN, INT_DIR, f.t);
  f.bwd_cycle(1);
  CHECK_EQ(f.c.read(POS, f.t), 96u);              // 0 -> 99 -> 98 -> 97 -> 96
  CHECK_EQ(f.c.read(STAT, f.t), STAT_DIRECTION);
  CHECK_EQ(f.c.read(RIS, f.t) & INT_DIR, INT_DIR);
  CHECK(f.irq);
  f.c.write(ISC, INT_DIR, f.t);
  CHECK(!f.irq);
  f.fwd_cycle(1);
  CHECK_EQ(f.c.read(POS, f.t), 0u);               // 96 + 4 = 100 -> wraps to 0 after 99
  CHECK_EQ(f.c.read(STAT, f.t), 0u);
  CHECK(f.irq);                                    // direction changed again
}

TEST(phase_error) {
  F f;
  f.cfg(CTL_ENABLE | CTL_CAPMODE);
  f.c.write(INTEN, INT_ERROR, f.t);
  f.in(1, 1);                                      // 00 -> 11: both changed
  CHECK_EQ(f.c.read(POS, f.t), 0u);
  CHECK_EQ(f.c.read(STAT, f.t) & STAT_ERROR, STAT_ERROR);
  CHECK(f.irq);
  f.c.write(ISC, INT_ERROR, f.t);
  CHECK_EQ(f.c.read(STAT, f.t) & STAT_ERROR, 0u);
  CHECK(!f.irq);
}

TEST(index_reset_mode) {
  F f;
  f.cfg(CTL_ENABLE | CTL_CAPMODE | CTL_RESMODE);
  f.fwd_cycle(2);
  CHECK_EQ(f.c.read(POS, f.t), 8u);
  f.in(1, 0, true);                                 // edge + index rising
  CHECK_EQ(f.c.read(POS, f.t), 0u);
  CHECK_EQ(f.c.read(RIS, f.t) & INT_INDEX, INT_INDEX);
  F g;
  g.cfg(CTL_ENABLE | CTL_CAPMODE);                  // RESMODE 0: index only flags
  g.fwd_cycle(2);
  g.in(1, 0, true);
  CHECK_EQ(g.c.read(POS, g.t), 9u);
}

TEST(clock_direction_mode) {
  F f;
  f.cfg(CTL_ENABLE | CTL_SIGMODE);
  for (int k = 0; k < 5; ++k) { f.in(1, 0); f.in(0, 0); }   // 5 rising edges, PhB = 0 forward
  CHECK_EQ(f.c.read(POS, f.t), 5u);
  for (int k = 0; k < 2; ++k) { f.in(1, 1); f.in(0, 1); }   // PhB = 1 backward
  CHECK_EQ(f.c.read(POS, f.t), 3u);
  CHECK(f.c.backward());
  f.c.write(CTL, CTL_ENABLE | CTL_SIGMODE | CTL_CAPMODE, f.t);  // both edges
  f.in(1, 1); f.in(0, 1);
  CHECK_EQ(f.c.read(POS, f.t), 1u);
}

TEST(invert_and_swap_change_direction) {
  F f;
  f.cfg(CTL_ENABLE | CTL_CAPMODE | CTL_SWAP);
  f.fwd_cycle(1);
  CHECK_EQ(f.c.read(POS, f.t), 0xFFFu - 3);
  F g;
  g.cfg(CTL_ENABLE | CTL_CAPMODE | CTL_INVA);
  g.fwd_cycle(1);
  CHECK(g.c.backward());
}

TEST(velocity_capture_and_timer_irq) {
  F f;
  f.c.write(LOAD, 160000 - 1, 0);                   // 10 ms at 16 MHz
  f.c.write(INTEN, INT_TIMER, 0);
  f.cfg(CTL_ENABLE | CTL_CAPMODE | CTL_VELEN);
  // 25 cycles = 100 counted edges in the first period (10 us apart).
  f.fwd_cycle(25);
  CHECK(f.c.next_deadline() == 10000 * US);
  f.c.advance(10000 * US);
  CHECK(f.irq);
  CHECK_EQ(f.c.read(SPEED, 10000 * US), 100u);
  CHECK_EQ(f.c.read(COUNT, 10000 * US), 0u);
  CHECK_EQ(f.c.read(TIME, 10000 * US + 1000 * US), 16000u);   // counts up [Q-13]
  // Pre-divider /4 (VELDIV = 2).
  f.c.write(ISC, INT_TIMER, 10001 * US);
  f.t = 10001 * US;
  f.c.write(CTL, CTL_ENABLE | CTL_CAPMODE | CTL_VELEN | (2u << CTL_VELDIV_S), f.t);
  f.fwd_cycle(25);
  f.c.advance(20001 * US);
  CHECK_EQ(f.c.read(SPEED, 20001 * US), 25u);
  // A long quiet gap: speed drops to 0.
  CHECK_EQ(f.c.read(SPEED, 900000 * US), 0u);
}

TEST(input_filter_rejects_glitch) {
  Core c;
  c.write(CTL, CTL_ENABLE | CTL_CAPMODE | CTL_FILTEN, 0);   // FILTCNT 0: 6 clocks = 375 ns [Q-8]
  c.write(MAXPOS, 100, 0);
  c.set_inputs(true, false, false, 1 * US);
  c.set_inputs(false, false, false, 1 * US + 100000);      // 100 ns glitch
  c.advance(3 * US);
  CHECK_EQ(c.read(POS, 3 * US), 0u);
  c.set_inputs(true, false, false, 4 * US);
  CHECK_EQ(c.next_deadline(), 4 * US + 375000);
  c.advance(4 * US + 375000);
  CHECK_EQ(c.read(POS, 5 * US), 1u);
}

TEST(disabled_does_not_count) {
  F f;
  f.fwd_cycle(2);
  CHECK_EQ(f.c.read(POS, f.t), 0u);
  f.c.write(POS, 42, f.t);
  f.cfg(CTL_ENABLE | CTL_CAPMODE);
  f.fwd_cycle(1);
  CHECK_EQ(f.c.read(POS, f.t), 4u);   // ENABLE cleared the 42 [Q-14]
}

// Board log 2026-12-26: POS 123 written before ENABLE reads 0 afterwards; written again it stays [Q-14]
TEST(enable_clears_position) {
  Core c;
  c.write(MAXPOS, 999, 0);
  c.write(POS, 123, 0);
  CHECK_EQ(c.read(POS, 0), 123u);
  c.write(CTL, CTL_ENABLE | CTL_VELEN, 0);
  CHECK_EQ(c.read(POS, 0), 0u);
  CHECK_EQ(c.read(STAT, 0), 0u);
  CHECK_EQ(c.read(RIS, 0), 0u);
  c.write(POS, 123, 1 * US);
  c.write(CTL, CTL_ENABLE | CTL_VELEN | CTL_CAPMODE, 2 * US);   // still enabled: POS is kept
  CHECK_EQ(c.read(POS, 50 * US), 123u);
}

int main() { return mt::run_all(); }
