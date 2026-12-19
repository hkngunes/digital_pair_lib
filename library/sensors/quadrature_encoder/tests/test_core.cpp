// SPDX-License-Identifier: Apache-2.0
#include "dt/sensors/quadrature_encoder/encoder_core.hpp"
#include "mini_test.hpp"

using namespace dt::sensors::quadrature_encoder;

TEST(gray_sequence_forward) {
  Core c(Config{4, true, false, 0.0});
  const bool exp_a[] = {false, true, true, false, false};
  const bool exp_b[] = {false, false, true, true, false};
  CHECK(c.outputs().idx);
  c.set_speed_rpm(60.0, 0.0);              // 1 rev/s, 16 counts/s
  double t = 0;
  for (int k = 0; k < 5; ++k) {
    CHECK_EQ(c.outputs().a, exp_a[k]);
    CHECK_EQ(c.outputs().b, exp_b[k]);
    t = c.next_edge(t);
    CHECK(c.advance(t));
  }
  CHECK_NEAR(t, 4.5 / 16, 1e-12);   // edges at half counts
  CHECK(!c.outputs().idx);
}

TEST(backward_and_index_once_per_rev) {
  Core c(Config{4, true, false, 0.0});
  c.set_speed_rpm(-60.0, 0.0);
  double t = 0;
  int idx_rises = 0;
  bool last = c.outputs().idx;
  for (int k = 0; k < 32; ++k) {
    t = c.next_edge(t);
    c.advance(t);
    if (c.outputs().idx && !last) ++idx_rises;
    last = c.outputs().idx;
  }
  CHECK_EQ(c.count(), -32);
  CHECK_EQ(idx_rises, 2);
  CHECK_NEAR(c.angle_deg(t), -31.5 * 22.5, 1e-9);
}

TEST(move_to_and_stop) {
  Core c(Config{100, false, false, 0.0});   // 400 counts/rev
  c.move_to_deg(90.0, 0.1, 0.0);           // 100 counts in 0.1 s
  double t = 0;
  int steps = 0;
  while (true) { const double n = c.next_edge(t); if (n == Core::kInf) break; t = n; c.advance(t); ++steps; }
  CHECK_EQ(steps, 100);
  CHECK_EQ(c.count(), 100);
  CHECK_NEAR(t, 0.0995, 1e-9);
  CHECK_EQ(c.speed_rpm(0.2), 0.0);
  c.set_angle_deg(-0.9, 0.3);
  CHECK_EQ(c.count(), -1);
}

TEST(reverse_option) {
  Core c(Config{4, false, true, 0.0});
  c.set_speed_rpm(60.0, 0.0);
  c.advance(c.next_edge(0));
  CHECK(!c.outputs().a);
  CHECK(c.outputs().b);                     // B leads for positive speed
}

int main() { return mt::run_all(); }
