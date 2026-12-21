// SPDX-License-Identifier: Apache-2.0
// Glue logic core tests: presets, truth tables, OE groups, translator direction and supplies.
#include "dt/logic/glue_logic/glue_core.hpp"

#include <stdexcept>
#include <string>
#include <vector>

#include "mini_test.hpp"

using namespace dt::logic::glue_logic;

namespace {
Core make(Part p) { Config c; c.part = p; return Core(c); }
Core make(Function f, int ch = 1) { Config c; c.function = f; c.channels = ch; c.tpd_s = 1e-9; return Core(c); }
In L(bool v) { return v ? In::High : In::Low; }
// Applies inputs at t and returns Y[ch] a long time later.
Out settle(Core& c, Inputs in, double t, Side s = Side::Y, int ch = 0) {
  c.update(in, t);
  c.advance(t + 1e-6);
  return c.out(s, ch);
}
std::vector<std::string>& last_events() { static std::vector<std::string> ev; return ev; }
void capture(Core& c) {
  last_events().clear();
  c.publisher().set_local_sink([](const dt::obs::Event& e) {
    std::string s = e.type;
    for (auto& [k, v] : e.data) if (k != "level") s += " " + k + "=" + v;
    last_events().push_back(s);
  });
}
bool has_event(const std::string& prefix) {
  for (auto& e : last_events()) if (e.rfind(prefix, 0) == 0) return true;
  return false;
}
}  // namespace

TEST(presets_resolve) {
  Config c = resolve([] { Config k; k.part = Part::Sn74ac08; return k; }());
  CHECK(c.function == Function::And); CHECK_EQ(c.channels, 4); CHECK_EQ(c.oe_groups, 0);
  CHECK(c.unpowered == Unpowered::Low); CHECK_NEAR(c.tpd_s, 7.5e-9, 1e-15);
  c = resolve([] { Config k; k.part = Part::Lcx244; return k; }());
  CHECK(c.function == Function::TristateBuffer); CHECK_EQ(c.channels, 8); CHECK_EQ(c.oe_groups, 2);
  CHECK_NEAR(c.ten_s, 8e-9, 1e-15); CHECK_NEAR(c.tdis_s, 7e-9, 1e-15); CHECK(c.unpowered == Unpowered::HiZ);
  c = resolve([] { Config k; k.part = Part::Sn74lvc2t45; return k; }());
  CHECK(c.function == Function::Translator); CHECK_EQ(c.channels, 2); CHECK_EQ(c.oe_groups, 0);
  CHECK_NEAR(c.vcc_min_v, 1.65, 1e-12);
  c = resolve([] { Config k; k.part = Part::Fxl4t245; return k; }());
  CHECK(c.function == Function::Translator); CHECK_EQ(c.channels, 4); CHECK_EQ(c.oe_groups, 1);
  CHECK_NEAR(c.tpd_s, 3.5e-9, 1e-15); CHECK_NEAR(c.vcc_min_v, 1.1, 1e-12);
}

TEST(override_beats_preset) {
  Config k; k.part = Part::Lcx244; k.channels = 4; k.tpd_s = 2e-9; k.oe_groups = 1;
  Config c = resolve(k);
  CHECK_EQ(c.channels, 4); CHECK_NEAR(c.tpd_s, 2e-9, 1e-15); CHECK_EQ(c.oe_groups, 1);
  CHECK_NEAR(c.ten_s, 8e-9, 1e-15);   // not overridden: still from the preset
}

TEST(custom_defaults) {
  Config c = resolve(Config{});
  CHECK(c.function == Function::Buffer); CHECK_EQ(c.channels, 1); CHECK_EQ(c.oe_groups, 0);
  Config k; k.function = Function::TristateBuffer; k.channels = 20;
  c = resolve(k);
  CHECK_EQ(c.channels, kMaxChannels); CHECK_EQ(c.oe_groups, 1);
  Config g; g.function = Function::Nand; g.oe_groups = 2;   // gates have no OE
  CHECK_EQ(resolve(g).oe_groups, 0);
}

TEST(strings) {
  CHECK(function_from_string("tristate_buffer") == Function::TristateBuffer);
  CHECK(part_from_string("fxl4t245") == Part::Fxl4t245);
  CHECK(part_from_string("74lcx244") == Part::Lcx244);
  CHECK(output_from_string("open_drain") == OutputType::OpenDrain);
  CHECK(unpowered_from_string("low") == Unpowered::Low);
  bool threw = false;
  try { function_from_string("nope"); } catch (const std::invalid_argument&) { threw = true; }
  CHECK(threw);
  CHECK(std::string(to_string(Function::Mux2)) == "mux2");
  CHECK(std::string(to_string(Part::Sn74lvc2t45)) == "sn74lvc2t45");
}

TEST(ac08_and_truth_table_and_delay) {
  Core c = make(Part::Sn74ac08);
  CHECK(!c.drives(Side::A)); CHECK(c.drives(Side::Y));
  Inputs in;
  for (int i = 0; i < 4; ++i) { in.a[i] = L(i & 1); in.b[i] = L(i & 2); }
  c.update(in, 0.0);
  c.advance(7.4e-9);
  for (int i = 0; i < 4; ++i) CHECK(c.out(Side::Y, i) == Out::HiZ);   // power-up: not yet driven
  c.advance(7.6e-9);
  CHECK(c.out(Side::Y, 0) == Out::Low); CHECK(c.out(Side::Y, 1) == Out::Low);
  CHECK(c.out(Side::Y, 2) == Out::Low); CHECK(c.out(Side::Y, 3) == Out::High);
  // A change propagates after tpd = 7.5 ns.
  in.b[1] = In::High;
  c.update(in, 1e-6);
  CHECK_NEAR(c.next_event_s(), 1e-6 + 7.5e-9, 1e-15);
  c.advance(1e-6 + 7e-9);
  CHECK(c.out(Side::Y, 1) == Out::Low);
  c.advance(1e-6 + 8e-9);
  CHECK(c.out(Side::Y, 1) == Out::High);
  CHECK(c.next_event_s() < 0);
}

TEST(gate_functions) {
  struct Row { Function f; bool t[4]; };   // a,b = 00 01 10 11
  const Row rows[] = {{Function::And, {0, 0, 0, 1}}, {Function::Nand, {1, 1, 1, 0}},
                      {Function::Or, {0, 1, 1, 1}},  {Function::Nor, {1, 0, 0, 0}},
                      {Function::Xor, {0, 1, 1, 0}}, {Function::Xnor, {1, 0, 0, 1}}};
  for (const Row& r : rows) {
    Core c = make(r.f);
    for (int k = 0; k < 4; ++k) {
      Inputs in; in.a[0] = L(k & 2); in.b[0] = L(k & 1);
      CHECK(settle(c, in, k * 1e-5) == (r.t[k] ? Out::High : Out::Low));
    }
  }
  Core buf = make(Function::Buffer), inv = make(Function::Inverter);
  Inputs in; in.a[0] = In::High;
  CHECK(settle(buf, in, 0) == Out::High);
  CHECK(settle(inv, in, 0) == Out::Low);
}

TEST(mux2) {
  Core c = make(Function::Mux2, 2);
  Inputs in; in.a[0] = In::High; in.b[0] = In::Low; in.a[1] = In::Low; in.b[1] = In::High;
  in.sel = In::Low;
  c.update(in, 0); c.advance(1e-6);
  CHECK(c.out(Side::Y, 0) == Out::High); CHECK(c.out(Side::Y, 1) == Out::Low);
  in.sel = In::High;
  c.update(in, 2e-6); c.advance(3e-6);
  CHECK(c.out(Side::Y, 0) == Out::Low); CHECK(c.out(Side::Y, 1) == Out::High);
}

TEST(lcx244_oe_groups) {
  Core c = make(Part::Lcx244);
  Inputs in;
  for (int i = 0; i < 8; ++i) in.a[i] = In::High;
  in.oe[0] = In::Low; in.oe[1] = In::High;   // 1OE enabled, 2OE disabled
  c.update(in, 0); c.advance(1e-6);
  for (int i = 0; i < 4; ++i) CHECK(c.out(Side::Y, i) == Out::High);
  for (int i = 4; i < 8; ++i) CHECK(c.out(Side::Y, i) == Out::HiZ);
  CHECK_EQ(c.group_of(3), 0); CHECK_EQ(c.group_of(4), 1);
  // Enable 2OE: outputs appear after ten = 8 ns.
  in.oe[1] = In::Low;
  c.update(in, 2e-6);
  c.advance(2e-6 + 7.9e-9); CHECK(c.out(Side::Y, 5) == Out::HiZ);
  c.advance(2e-6 + 8.1e-9); CHECK(c.out(Side::Y, 5) == Out::High);
  // Disable 1OE: HiZ after tdis = 7 ns.
  in.oe[0] = In::High;
  c.update(in, 3e-6);
  c.advance(3e-6 + 6.9e-9); CHECK(c.out(Side::Y, 0) == Out::High);
  c.advance(3e-6 + 7.1e-9); CHECK(c.out(Side::Y, 0) == Out::HiZ);
}

TEST(lcx244_active_high_oe_override) {
  Config k; k.part = Part::Lcx244; k.oe_active_low = false;
  Core c(k);
  Inputs in; in.a[0] = In::Low; in.oe[0] = In::High;
  CHECK(settle(c, in, 0) == Out::Low);
  in.oe[0] = In::Low;
  CHECK(settle(c, in, 1e-5) == Out::HiZ);
}

TEST(floating_input_warns_once) {
  Core c = make(Part::Lcx244);
  capture(c);
  Inputs in; in.a[2] = In::Floating;
  c.update(in, 0);
  CHECK(has_event("input_floating pin=a[2] state=floating"));
  const size_t n = last_events().size();
  c.update(in, 1e-6);
  CHECK_EQ(last_events().size(), n);   // no repeat while still floating
  in.a[2] = In::High; c.update(in, 2e-6);
  in.a[2] = In::Conflict; c.update(in, 3e-6);
  CHECK(has_event("input_floating pin=a[2] state=conflict"));
  c.advance(1e-5);
  CHECK(c.out(Side::Y, 2) == Out::Low);   // undefined input reads low [G-5]
}

TEST(lvc2t45_direction) {
  Core c = make(Part::Sn74lvc2t45);
  CHECK(c.drives(Side::A)); CHECK(c.drives(Side::B)); CHECK(!c.drives(Side::Y));
  capture(c);
  Inputs in; in.dir = In::High; in.a[0] = In::High; in.a[1] = In::Low;
  c.update(in, 0); c.advance(1e-6);
  CHECK(c.a_to_b());
  CHECK(c.out(Side::B, 0) == Out::High); CHECK(c.out(Side::B, 1) == Out::Low);
  CHECK(c.out(Side::A, 0) == Out::HiZ); CHECK(c.out(Side::A, 1) == Out::HiZ);
  // DIR low: B side released after tdis (10.8 ns), A side driven after ten (15.8 ns).
  in.dir = In::Low; in.b[0] = In::Low; in.b[1] = In::High;
  c.update(in, 2e-6);
  CHECK(has_event("direction a_to_b=0"));
  CHECK(c.out(Side::B, 0) == Out::High);
  c.advance(2e-6 + 11e-9);
  CHECK(c.out(Side::B, 0) == Out::HiZ); CHECK(c.out(Side::A, 0) == Out::HiZ);
  c.advance(2e-6 + 16e-9);
  CHECK(c.out(Side::A, 0) == Out::Low); CHECK(c.out(Side::A, 1) == Out::High);
  // B -> A data change: tpd 5.8 ns.
  in.b[0] = In::High;
  c.update(in, 3e-6);
  c.advance(3e-6 + 5.7e-9); CHECK(c.out(Side::A, 0) == Out::Low);
  c.advance(3e-6 + 5.9e-9); CHECK(c.out(Side::A, 0) == Out::High);
}

TEST(lvc2t45_vcc_isolation) {
  Core c = make(Part::Sn74lvc2t45);
  capture(c);
  Inputs in; in.a[0] = In::High;
  c.update(in, 0); c.advance(1e-6);
  CHECK(c.powered()); CHECK(c.out(Side::B, 0) == Out::High);
  in.vccb_v = 0.0;                       // either supply at GND -> both ports HiZ [DS-2T45]
  c.update(in, 2e-6); c.advance(3e-6);
  CHECK(!c.powered()); CHECK(has_event("power state=off"));
  CHECK(c.out(Side::B, 0) == Out::HiZ); CHECK(c.out(Side::A, 0) == Out::HiZ);
  in.vccb_v = 1.8;                       // 3.3 V -> 1.8 V translation: powered again
  c.update(in, 4e-6); c.advance(5e-6);
  CHECK(c.powered()); CHECK(has_event("power state=on"));
  CHECK(c.out(Side::B, 0) == Out::High);
  in.vcca_v = 1.5;                       // below 1.65 V
  c.update(in, 6e-6); c.advance(7e-6);
  CHECK(!c.powered()); CHECK(c.out(Side::B, 0) == Out::HiZ);
}

TEST(fxl4t245_oe_and_dir) {
  Core c = make(Part::Fxl4t245);
  Inputs in; in.dir = In::High;
  for (int i = 0; i < 4; ++i) in.a[i] = L(i % 2);
  in.oe[0] = In::High;                   // OE high: both ports 3-state [DS-FXL]
  c.update(in, 0); c.advance(1e-6);
  for (int i = 0; i < 4; ++i) { CHECK(c.out(Side::A, i) == Out::HiZ); CHECK(c.out(Side::B, i) == Out::HiZ); }
  in.oe[0] = In::Low;
  c.update(in, 2e-6);
  c.advance(2e-6 + 3.9e-9); CHECK(c.out(Side::B, 1) == Out::HiZ);
  c.advance(2e-6 + 4.1e-9);
  CHECK(c.out(Side::B, 1) == Out::High); CHECK(c.out(Side::B, 0) == Out::Low);
  in.dir = In::Low; in.b[3] = In::High;
  c.update(in, 3e-6); c.advance(4e-6);
  CHECK(c.out(Side::B, 3) == Out::HiZ); CHECK(c.out(Side::A, 3) == Out::High);
  CHECK(c.out(Side::A, 0) == Out::Low);   // b[0] default low
}

TEST(ac08_unpowered_low_lcx_hiz) {
  Core g = make(Part::Sn74ac08);
  Inputs in; in.a[0] = In::High; in.b[0] = In::High; in.vcca_v = 0.0;
  g.update(in, 0); g.advance(1e-6);
  CHECK(!g.powered()); CHECK(g.out(Side::Y, 0) == Out::Low);
  in.vcca_v = 3.3; g.update(in, 2e-6); g.advance(3e-6);
  CHECK(g.out(Side::Y, 0) == Out::High);
  Core b = make(Part::Lcx244);
  Inputs bi; bi.a[0] = In::High; bi.vcca_v = 1.0;   // below VCC 2.0 V: power-down high impedance
  b.update(bi, 0); b.advance(1e-6);
  CHECK(b.out(Side::Y, 0) == Out::HiZ);
}

TEST(open_drain) {
  Config k; k.function = Function::Buffer; k.output = OutputType::OpenDrain; k.tpd_s = 0;
  Core c(k);
  Inputs in; in.a[0] = In::High;
  c.update(in, 0);
  CHECK(c.out(Side::Y, 0) == Out::HiZ);   // zero delay: applied at once
  in.a[0] = In::Low; c.update(in, 1e-9);
  CHECK(c.out(Side::Y, 0) == Out::Low);
}

TEST(transport_delay_keeps_short_pulse) {
  Core c = make(Function::Buffer);   // tpd 1 ns
  Inputs in; c.update(in, 0); c.advance(1e-6);
  CHECK(c.out(Side::Y, 0) == Out::Low);
  in.a[0] = In::High; c.update(in, 2e-6);
  in.a[0] = In::Low;  c.update(in, 2e-6 + 0.5e-9);   // 0.5 ns pulse
  c.advance(2e-6 + 1.2e-9); CHECK(c.out(Side::Y, 0) == Out::High);
  c.advance(2e-6 + 1.6e-9); CHECK(c.out(Side::Y, 0) == Out::Low);
  CHECK_EQ(c.output_changes(), 3u);   // power-up drive, rise, fall [G-2]
}

int main() { return mt::run_all(); }
