// SPDX-License-Identifier: Apache-2.0
// Generic glue logic: gates, buffers, 3-state buffers, bidirectional level translators and
// 2:1 muxes, behavioural core (plain C++, no SystemC).
//
// One model covers the small logic parts on a board. A `part` preset fills the settings of a
// known part number; `function` and the other fields can override it or describe a new part.
//   [DS-AC08]  TI SN74AC08-EP datasheet (SCAS718A)             quad 2-input AND
//   [DS-244]   onsemi/Fairchild 74LCX244 datasheet (Rev 1.12.2) octal 3-state buffer, 2 x OE
//   [DS-2T45]  TI SN74LVC2T45 datasheet (SCES516)              2-bit dual-supply translator, DIR
//   [DS-FXL]   onsemi FXL4T245 datasheet                       4-bit dual-supply translator, OE + T/R
//   [G-n]      model assumption, listed in VERI_SAYFASI_NOTLARI.md
//
// Pin roles (index i = channel 0..channels-1):
//   gates (and/nand/or/nor/xor/xnor):  y[i] = f(a[i], b[i])
//   buffer / inverter:                 y[i] = a[i] / !a[i]
//   tristate_buffer / _inverter:       y[i] = a[i] / !a[i] while oe[group(i)] is active, else HiZ
//   mux2:                              y[i] = sel ? b[i] : a[i]
//   translator:                        a[i] and b[i] are both I/O. dir high: A -> B (b driven,
//                                      a read); dir low: B -> A. oe inactive or either supply
//                                      off: both sides HiZ [DS-2T45][DS-FXL].
// Outputs follow inputs after tpd; HiZ -> driven after ten, driven -> HiZ after tdis
// (transport delay per pin [G-2]). Time is passed in by the caller (seconds).
#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <map>
#include <string>

#include "dt/obs/hub.hpp"

namespace dt::logic::glue_logic {

constexpr int kMaxChannels = 8;
constexpr int kMaxOeGroups = 2;

enum class Function : uint8_t {
  Auto, And, Nand, Or, Nor, Xor, Xnor, Buffer, Inverter, TristateBuffer, TristateInverter,
  Mux2, Translator
};
enum class Part : uint8_t { Custom, Sn74ac08, Lcx244, Sn74lvc2t45, Fxl4t245 };
enum class OutputType : uint8_t { PushPull, OpenDrain };
enum class Unpowered : uint8_t { Auto, HiZ, Low };

// What an input pin reads.
enum class In : uint8_t { Low = 0, High, Floating, Conflict };
// What an output pin drives.
enum class Out : uint8_t { HiZ = 0, Low, High };

Function function_from_string(const std::string& s);   // throws std::invalid_argument
Part part_from_string(const std::string& s);
OutputType output_from_string(const std::string& s);
Unpowered unpowered_from_string(const std::string& s);
const char* to_string(Function f);
const char* to_string(Part p);
const char* to_string(Out o);

struct Config {
  Part part = Part::Custom;
  Function function = Function::Auto;   // Auto: from part (Custom + Auto = buffer)
  int channels = 0;                     // 0: from part (Custom: 1)
  int oe_groups = -1;                   // OE pins: 0 none, 1 all channels, 2 halves; -1: from part
  bool oe_active_low = true;            // OE low = enabled (all four parts) [DS-244][DS-FXL]
  bool dir_high_a_to_b = true;          // DIR / T/R high = A -> B [DS-2T45][DS-FXL]
  OutputType output = OutputType::PushPull;
  Unpowered unpowered = Unpowered::Auto;   // Auto: from part (Custom: HiZ)
  double tpd_s = -1;                    // -1: from part
  double ten_s = -1;                    // HiZ -> driven; -1: from part
  double tdis_s = -1;                   // driven -> HiZ; -1: from part
  double vcc_min_v = -1;                // below this the part is off; -1: from part
  double vcca_v = 3.3;                  // supply when the vcca port is not connected
  double vccb_v = 3.3;                  // translators only: B side supply when vccb is not connected
};

// Fills every "from part" field (Auto, 0, -1) of `c` from its part preset.
Config resolve(Config c);

// Snapshot of the input pins. Unused entries are ignored.
struct Inputs {
  std::array<In, kMaxChannels> a{}, b{};
  std::array<In, kMaxOeGroups> oe{};    // default Low = enabled for active-low OE
  In dir = In::High;                    // default A -> B
  In sel = In::Low;
  double vcca_v = 3.3, vccb_v = 3.3;
  Inputs() { a.fill(In::Low); b.fill(In::Low); oe.fill(In::Low); }
};

// Output pins: a[] and b[] are only driven by translators, y[] by everything else.
enum class Side : uint8_t { A = 0, B = 1, Y = 2 };

class Core {
 public:
  explicit Core(const Config& c = Config{});

  // All inputs at time t (the SystemC wrapper reads every pin and calls this).
  void update(const Inputs& in, double t);

  // ---- time --------------------------------------------------------------------------------
  void advance(double t);
  double next_event_s() const;   // next scheduled output change, or -1

  // ---- state (as of the last advance) ------------------------------------------------------
  Out out(Side s, int i) const { return pins_[idx(s, i)]; }
  bool level(Side s, int i) const { return out(s, i) == Out::High; }
  Out target(Side s, int i) const;     // value the pin is heading to (after pending delays)
  bool powered() const { return powered_; }
  bool enabled(int ch) const { return group_enabled(group_of(ch)); }   // OE active for a channel
  bool group_enabled(int g) const;     // OE pin g active (always true without OE pins)
  int group_of(int ch) const;          // OE pin that controls channel ch (-1: none)
  bool a_to_b() const { return a_to_b_; }
  const Config& config() const { return cfg_; }
  const Inputs& inputs() const { return in_; }
  // Which sides this configuration drives: A and B (translator) or Y.
  bool drives(Side s) const;
  int channels() const { return cfg_.channels; }
  int oe_groups() const;
  unsigned output_changes() const { return changes_; }

  dt::obs::Publisher& publisher() { return pub_; }

 private:
  static int idx(Side s, int i) { return static_cast<int>(s) * kMaxChannels + i; }
  bool read(In v, const char* pin, int i, double t);   // logic value; warns once on Floating/Conflict
  void compute(std::array<Out, 3 * kMaxChannels>& want, double t);
  void schedule(int pin, Out v, double t);
  Out drive_value(bool v) const;
  void emit(double t, const char* type, std::map<std::string, std::string> d = {},
            dt::obs::Level l = dt::obs::Level::Info) {
    pub_.emit(t, type, std::move(d), l);
  }

  Config cfg_;
  Inputs in_;
  bool have_in_ = false;
  bool powered_ = false;
  bool a_to_b_ = true;
  std::array<Out, 3 * kMaxChannels> pins_{};    // what each output pin drives now
  std::array<std::deque<std::pair<double, Out>>, 3 * kMaxChannels> pending_;
  std::map<std::string, bool> bad_input_;       // pin name -> currently warned
  unsigned changes_ = 0;
  double now_ = 0;
  dt::obs::Publisher pub_;
};

}  // namespace dt::logic::glue_logic
