// SPDX-License-Identifier: Apache-2.0
#include "dt/logic/glue_logic/glue_core.hpp"

#include <algorithm>
#include <stdexcept>

namespace dt::logic::glue_logic {

namespace {
struct NameF { const char* n; Function f; };
constexpr NameF kFunctions[] = {
    {"auto", Function::Auto}, {"and", Function::And}, {"nand", Function::Nand}, {"or", Function::Or},
    {"nor", Function::Nor}, {"xor", Function::Xor}, {"xnor", Function::Xnor}, {"buffer", Function::Buffer},
    {"inverter", Function::Inverter}, {"tristate_buffer", Function::TristateBuffer},
    {"tristate_inverter", Function::TristateInverter}, {"mux2", Function::Mux2},
    {"translator", Function::Translator}};
struct NameP { const char* n; Part p; };
constexpr NameP kParts[] = {{"custom", Part::Custom}, {"sn74ac08", Part::Sn74ac08}, {"74lcx244", Part::Lcx244},
                            {"sn74lvc2t45", Part::Sn74lvc2t45}, {"fxl4t245", Part::Fxl4t245}};

bool is_gate(Function f) {
  return f == Function::And || f == Function::Nand || f == Function::Or || f == Function::Nor ||
         f == Function::Xor || f == Function::Xnor;
}
bool is_tristate(Function f) { return f == Function::TristateBuffer || f == Function::TristateInverter; }
}  // namespace

Function function_from_string(const std::string& s) {
  for (auto& e : kFunctions) if (s == e.n) return e.f;
  throw std::invalid_argument("glue_logic: unknown function '" + s + "'");
}
Part part_from_string(const std::string& s) {
  for (auto& e : kParts) if (s == e.n) return e.p;
  throw std::invalid_argument("glue_logic: unknown part '" + s + "'");
}
OutputType output_from_string(const std::string& s) {
  if (s == "push_pull") return OutputType::PushPull;
  if (s == "open_drain") return OutputType::OpenDrain;
  throw std::invalid_argument("glue_logic: unknown output '" + s + "'");
}
Unpowered unpowered_from_string(const std::string& s) {
  if (s == "auto") return Unpowered::Auto;
  if (s == "hiz") return Unpowered::HiZ;
  if (s == "low") return Unpowered::Low;
  throw std::invalid_argument("glue_logic: unknown unpowered_output '" + s + "'");
}
const char* to_string(Function f) {
  for (auto& e : kFunctions) if (e.f == f) return e.n;
  return "?";
}
const char* to_string(Part p) {
  for (auto& e : kParts) if (e.p == p) return e.n;
  return "?";
}
const char* to_string(Out o) { return o == Out::High ? "high" : o == Out::Low ? "low" : "hiz"; }

Config resolve(Config c) {
  struct Preset { Function f; int ch; int oe; Unpowered up; double tpd, ten, tdis, vmin; };
  Preset p{Function::Buffer, 1, 0, Unpowered::HiZ, 5e-9, 5e-9, 5e-9, 1.65};   // Custom [G-1]
  switch (c.part) {
    // 4 x 2-input AND, no OE. tpd 7.5 ns max at 5 V (3.3 V not listed) [DS-AC08][G-3].
    // VCC 2..6 V. No Ioff: unpowered output pulled low by the clamp diodes [G-4].
    case Part::Sn74ac08: p = {Function::And, 4, 0, Unpowered::Low, 7.5e-9, 7.5e-9, 7.5e-9, 2.0}; break;
    // 8 x 3-state buffer, 1OE -> channels 0..3, 2OE -> 4..7, active low. At 3.3 V: tpd 6.5 ns,
    // tPZx 8.0 ns, tPxZ 7.0 ns max. VCC 2.0..3.6 V, power-down high impedance [DS-244].
    case Part::Lcx244: p = {Function::TristateBuffer, 8, 2, Unpowered::HiZ, 6.5e-9, 8.0e-9, 7.0e-9, 2.0}; break;
    // 2-bit translator, DIR only (no OE). At 3.3/3.3 V: tpd 5.8 ns, DIR enable 15.8 ns,
    // disable 10.8 ns max. VCCA/VCCB 1.65..5.5 V; either VCC at GND -> both ports HiZ [DS-2T45].
    case Part::Sn74lvc2t45: p = {Function::Translator, 2, 0, Unpowered::HiZ, 5.8e-9, 15.8e-9, 10.8e-9, 1.65}; break;
    // 4-bit translator, one OE (active low) and one T/R. At 3.0..3.6 V: tpd 3.5 ns, enable 4.0 ns,
    // disable 3.8 ns max. VCC 1.1..3.6 V; either VCC at GND -> 3-state [DS-FXL].
    case Part::Fxl4t245: p = {Function::Translator, 4, 1, Unpowered::HiZ, 3.5e-9, 4.0e-9, 3.8e-9, 1.1}; break;
    case Part::Custom: break;
  }
  if (c.function == Function::Auto) c.function = p.f;
  if (c.part == Part::Custom && (is_tristate(c.function) || c.function == Function::Translator)) p.oe = 1;
  if (c.channels <= 0) c.channels = c.part == Part::Custom ? 1 : p.ch;
  c.channels = std::min(c.channels, kMaxChannels);
  if (c.oe_groups < 0) c.oe_groups = p.oe;
  c.oe_groups = std::min(c.oe_groups, kMaxOeGroups);
  if (!(is_tristate(c.function) || c.function == Function::Translator)) c.oe_groups = 0;
  if (c.unpowered == Unpowered::Auto) c.unpowered = p.up;
  if (c.tpd_s < 0) c.tpd_s = p.tpd;
  if (c.ten_s < 0) c.ten_s = c.part == Part::Custom ? c.tpd_s : p.ten;
  if (c.tdis_s < 0) c.tdis_s = c.part == Part::Custom ? c.tpd_s : p.tdis;
  if (c.vcc_min_v < 0) c.vcc_min_v = p.vmin;
  return c;
}

Core::Core(const Config& c) : cfg_(resolve(c)) {
  pins_.fill(Out::HiZ);
  in_.vcca_v = cfg_.vcca_v;
  in_.vccb_v = cfg_.vccb_v;
}

bool Core::drives(Side s) const {
  if (cfg_.function == Function::Translator) return s != Side::Y;
  return s == Side::Y;
}

int Core::oe_groups() const { return cfg_.oe_groups; }

int Core::group_of(int ch) const {
  if (cfg_.oe_groups <= 0) return -1;
  const int size = std::max(1, (cfg_.channels + cfg_.oe_groups - 1) / cfg_.oe_groups);
  return std::min(ch / size, cfg_.oe_groups - 1);
}

bool Core::group_enabled(int g) const {
  if (g < 0 || cfg_.oe_groups <= 0) return true;
  const bool hi = in_.oe[g] == In::High;   // Floating/Conflict read as low [G-5]
  return cfg_.oe_active_low ? !hi : hi;
}

bool Core::read(In v, const char* pin, int i, double t) {
  const bool bad = v == In::Floating || v == In::Conflict;
  const std::string key = i >= 0 ? std::string(pin) + "[" + std::to_string(i) + "]" : std::string(pin);
  bool& warned = bad_input_[key];
  if (bad && !warned)
    emit(t, "input_floating", {{"pin", key}, {"state", v == In::Floating ? "floating" : "conflict"}},
         dt::obs::Level::Warn);
  warned = bad;
  return v == In::High;   // undefined input reads low [G-5]
}

Out Core::drive_value(bool v) const {
  if (!v) return Out::Low;
  return cfg_.output == OutputType::OpenDrain ? Out::HiZ : Out::High;
}

void Core::compute(std::array<Out, 3 * kMaxChannels>& want, double t) {
  want.fill(Out::HiZ);
  const Function f = cfg_.function;
  const int n = cfg_.channels;
  if (!powered_) {
    if (f != Function::Translator && cfg_.unpowered == Unpowered::Low)
      for (int i = 0; i < n; ++i) want[idx(Side::Y, i)] = Out::Low;
    return;
  }
  if (f == Function::Translator) {
    for (int i = 0; i < n; ++i) {
      if (!enabled(i)) continue;
      if (a_to_b_) want[idx(Side::B, i)] = drive_value(read(in_.a[i], "a", i, t));
      else want[idx(Side::A, i)] = drive_value(read(in_.b[i], "b", i, t));
    }
    return;
  }
  const bool sel = f == Function::Mux2 && read(in_.sel, "sel", -1, t);
  for (int i = 0; i < n; ++i) {
    bool v = false;
    const bool needs_b = is_gate(f) || (f == Function::Mux2 && sel);
    const bool needs_a = f != Function::Mux2 || !sel;
    const bool a = needs_a && read(in_.a[i], "a", i, t);
    const bool b = needs_b && read(in_.b[i], "b", i, t);
    switch (f) {
      case Function::And: v = a && b; break;
      case Function::Nand: v = !(a && b); break;
      case Function::Or: v = a || b; break;
      case Function::Nor: v = !(a || b); break;
      case Function::Xor: v = a != b; break;
      case Function::Xnor: v = a == b; break;
      case Function::Buffer: case Function::TristateBuffer: v = a; break;
      case Function::Inverter: case Function::TristateInverter: v = !a; break;
      case Function::Mux2: v = sel ? b : a; break;
      default: break;
    }
    if (is_tristate(f) && !enabled(i)) continue;
    want[idx(Side::Y, i)] = drive_value(v);
  }
}

Out Core::target(Side s, int i) const {
  const auto& q = pending_[idx(s, i)];
  return q.empty() ? pins_[idx(s, i)] : q.back().second;
}

// Transport delay per pin: a new change cancels pending changes due at or after it [G-2].
void Core::schedule(int pin, Out v, double t) {
  auto& q = pending_[pin];
  const Out cur = q.empty() ? pins_[pin] : q.back().second;
  if (v == cur) return;
  const double d = cur == Out::HiZ ? cfg_.ten_s : v == Out::HiZ ? cfg_.tdis_s : cfg_.tpd_s;
  const double due = t + d;
  while (!q.empty() && q.back().first >= due) q.pop_back();
  const Out before = q.empty() ? pins_[pin] : q.back().second;
  if (v != before) q.emplace_back(due, v);
}

void Core::update(const Inputs& in, double t) {
  advance(t);
  const Inputs old = in_;
  in_ = in;
  const bool dual = cfg_.function == Function::Translator;
  const bool pw = in_.vcca_v >= cfg_.vcc_min_v && (!dual || in_.vccb_v >= cfg_.vcc_min_v);
  if (pw != powered_ || !have_in_) {
    if (have_in_ || !pw)
      emit(t, "power", {{"state", pw ? "on" : "off"}}, dt::obs::Level::Info);
    powered_ = pw;
  }
  if (dual) {
    const bool dir_hi = read(in_.dir, "dir", -1, t);
    const bool ab = dir_hi == cfg_.dir_high_a_to_b;
    if (have_in_ && ab != a_to_b_)
      emit(t, "direction", {{"a_to_b", ab ? "1" : "0"}}, dt::obs::Level::Info);
    a_to_b_ = ab;
  }
  if (have_in_)
    for (int g = 0; g < cfg_.oe_groups; ++g)
      if (old.oe[g] != in_.oe[g]) {
        read(in_.oe[g], "oe", g, t);
        emit(t, "output_enable", {{"group", std::to_string(g)}, {"enabled", group_enabled(g) ? "1" : "0"}},
             dt::obs::Level::Debug);
      }
  have_in_ = true;
  std::array<Out, 3 * kMaxChannels> want;
  compute(want, t);
  for (int p = 0; p < 3 * kMaxChannels; ++p) schedule(p, want[p], t);
  advance(t);   // zero delays apply at once
}

void Core::advance(double t) {
  if (t > now_) now_ = t;
  for (int p = 0; p < 3 * kMaxChannels; ++p) {
    auto& q = pending_[p];
    while (!q.empty() && q.front().first <= now_ + 1e-15) {
      if (pins_[p] != q.front().second) {
        pins_[p] = q.front().second;
        ++changes_;
      }
      q.pop_front();
    }
  }
}

double Core::next_event_s() const {
  double best = -1;
  for (const auto& q : pending_)
    if (!q.empty() && (best < 0 || q.front().first < best)) best = q.front().first;
  return best;
}

}  // namespace dt::logic::glue_logic
