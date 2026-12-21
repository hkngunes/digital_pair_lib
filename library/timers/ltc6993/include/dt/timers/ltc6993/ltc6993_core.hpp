// SPDX-License-Identifier: Apache-2.0
// Analog Devices (Linear Technology) LTC6993 TimerBlox monostable pulse generator (one shot),
// behavioural core (plain C++, no SystemC).
//
// [DS] = LTC6993-1/-2/-3/-4 datasheet (TimerBlox: Monostable Pulse Generator), Rev. F.
// [L-n] = model assumption, listed in VERI_SAYFASI_NOTLARI.md.
//
// Pins (S6 / TSOT-23-6) [DS pin configuration]: 1 TRIG, 2 GND, 3 SET, 4 DIV, 5 V+, 6 OUT.
//   SET: RSET to GND sets the master oscillator: tMASTER = 1 us * RSET / 50 kOhm.
//   DIV: R1 (V+ -> DIV) / R2 (DIV -> GND) divider selects DIVCODE 0..15 [DS Table 1]:
//        bits 2..0 pick NDIV = 1, 8, 64, ... 2^21; bit 3 is POL (1 = inverted output).
//   tOUT = NDIV * tMASTER.
// Variants: -1 rising edge, non-retriggerable; -2 rising edge, retriggerable;
//           -3 falling edge, non-retriggerable; -4 falling edge, retriggerable.
// With -2, OUT stays active until tOUT after the most recent rising TRIG edge, so a
// processor that keeps toggling TRIG keeps OUT active: the usual watchdog / missing-pulse
// detector. When the toggling stops for tOUT, OUT returns to idle (the "timeout").
//
// Time is passed in by the caller (seconds). Every call first runs advance(t), so the
// core gives the same result whether it is polled often or rarely. The OUT pin follows
// the internal state with the propagation delay tPD; pin_level() / next_event_s() already
// include that delay.
#pragma once

#include <cstdint>
#include <deque>
#include <map>
#include <string>
#include <utility>

#include "dt/obs/hub.hpp"

namespace dt::timers::ltc6993 {

// NDIV for DIVCODE 0..15 [DS Table 1]: 0..7 -> 8^code, 8..15 mirror (15 -> 1).
uint32_t ndiv_for(int divcode);
bool pol_for(int divcode);                 // DIVCODE bit 3
// DIV ratio VDIV/V+ -> DIVCODE: floor(16 * ratio), clamped to 0..15 [DS Table 1].
int divcode_for_ratio(double ratio);
// Nominal ratio at the centre of a code's band: (code + 0.5) / 16 [DS Table 1].
inline double nominal_ratio(int divcode) { return (divcode + 0.5) / 16.0; }

constexpr double kVset_V = 1.0;            // SET pin regulated 1 V above GND [DS]
constexpr double kRsetMin_ohm = 50e3;      // recommended RSET range [DS]
constexpr double kRsetMax_ohm = 800e3;
constexpr double kIsetStop_A = 500e-9;     // below this the master oscillator stops [DS]
constexpr double kDivTolerance = 0.015;    // +-1.5 % of V+ around the band centre [DS Table 1]
constexpr double kPorRising_V = 1.95;      // power-on reset threshold, typical [DS] [L-10]
constexpr double kVsupplyMin_V = 2.25;     // operating supply range [DS]
constexpr double kVsupplyMax_V = 5.5;

struct Config {
  int variant = 2;                 // 1..4 (part number suffix)
  // Pulse width: RSET, or tout_s > 0 to give tOUT directly (tMASTER = tout_s / NDIV).
  double rset_ohm = 154e3;         // 154k 1 % + DIVCODE 5 -> 100.9 ms [L-1]
  double tout_s = 0.0;
  // DIV pin: divcode 0..15, or -1 to derive it from the R1/R2 divider.
  int divcode = -1;
  double div_r1_ohm = 1000e3;      // V+ -> DIV  (0 = short)
  double div_r2_ohm = 523e3;       // DIV -> GND (0 = short). 1M/523k = DIVCODE 5 [DS Table 1]
  double tout_error_pct = 0.0;     // pulse width error (DS max: +-2.3 % for NDIV >= 512)
  double tpd_s = 17e-9;            // TRIG -> OUT delay: 11/17/28 ns at 5.5/3.3/2.25 V [DS]
  double twidth_s = 5e-9;          // minimum recognised TRIG pulse [DS, 3.3 V]
  double tretrig_s = -1.0;         // -1: 10 ns if NDIV = 1, else 50 ns [DS, 3.3 V]
  double startup_s = -1.0;         // -1: 500 * tMASTER [DS tSTART typical]
  bool powered_at_start = true;    // power arrives at t = 0 [L-2]
};

class Core {
 public:
  explicit Core(const Config& c = Config{});

  // ---- inputs ------------------------------------------------------------------------------
  // TRIG pin changed to `level` at time t.
  void trig(bool level, double t);
  // Supply. power(false) holds OUT low and forgets the pulse; power(true) starts tSTART.
  void power(bool on, double t);
  // Supply voltage (V+ analog input): POR at kPorRising_V [L-10], supply_low event below 2.25 V.
  void set_supply_v(double v, double t);
  // SET resistor (fault injection / trimming). Takes effect at once, also on a running pulse:
  // the remaining part of the pulse runs at the new oscillator rate [L-6]. RSET > 2 MOhm
  // stops the oscillator and freezes the pulse [DS].
  void set_rset(double ohm, double t);
  // tOUT directly (same as tout_s in Config). <= 0 returns to RSET.
  void set_tout(double s, double t);
  // DIV pin. Applied after tDIVCODE = 16 * (|delta| + 6) * tMASTER [DS]; a running pulse
  // keeps its progress fraction, so its width lands between old and new [DS][L-7].
  void set_div_ratio(double ratio, double t);
  void set_divcode(int code, double t);

  // Powered from an external V+ input instead of powered_at_start (call before the first advance).
  void use_supply_input() { if (!booted_) cfg_.powered_at_start = false; }

  // ---- time --------------------------------------------------------------------------------
  void advance(double t);
  // Next time something changes (start-up end, pulse end, DIV apply, delayed OUT edge), or -1.
  double next_event_s() const;

  // ---- state (as of the last advance(); call advance(t) or an input first) ------------------
  bool pin_level();                 // OUT pin at the last advance() time (tPD included)
  bool pin_level_at(double t) { advance(t); return pin_level(); }
  bool active() const { return active_; }        // internal one-shot running
  bool started() const { return started_; }       // start-up finished
  bool powered() const { return powered_; }
  bool stalled() const { return rate_() <= 0.0; }
  int divcode() const { return divcode_; }
  uint32_t ndiv() const { return ndiv_for(divcode_); }
  bool pol() const { return pol_for(divcode_); }
  double tmaster_s() const;
  double tout_nominal_s() const { return ndiv() * tmaster_s(); }
  double tout_effective_s() const { return tout_nominal_s() * (1.0 + cfg_.tout_error_pct / 100.0); }
  double startup_time_s() const;
  double rset_ohm() const { return rset_; }
  double last_pulse_width_s() const { return last_width_; }   // internal width of the last pulse
  const Config& config() const { return cfg_; }

  // Counters.
  unsigned pulses() const { return pulses_; }               // pulses started
  unsigned timeouts() const { return timeouts_; }           // pulses ended
  unsigned retriggers() const { return retriggers_; }       // -2/-4 restarts
  unsigned ignored_triggers() const { return ignored_; }    // during start-up / -1/-3 pulse / too fast

  dt::obs::Publisher& publisher() { return pub_; }

 private:
  bool edge_triggers(bool level) const;
  double rate_() const;                 // progress per second (1/tOUT), 0 when stalled
  double next_internal_s() const;
  void step_to(double t);               // move progress forward without handling events
  void schedule_pin(double t);
  bool idle_level() const { return pol(); }
  void check_config(double t);       // range warnings, at start-up end and on changes
  void emit(double t, const char* type, std::map<std::string, std::string> d = {},
            dt::obs::Level l = dt::obs::Level::Info) {
    pub_.emit(t, type, std::move(d), l);
  }

  Config cfg_;
  double rset_;
  double tout_override_;
  int divcode_;
  int pending_code_ = -1;
  double pending_at_ = -1.0;

  bool booted_ = false;                 // powered_at_start applied on the first advance()
  bool powered_ = false;
  bool supply_bad_ = false;
  bool div_checked_ = false;
  bool started_ = false;
  double start_done_at_ = -1.0;
  double supply_v_ = -1.0;              // -1: no V+ input

  bool trig_level_ = false;
  bool have_trig_level_ = false;
  double last_trig_edge_ = -1e9;        // last recognised triggering edge
  double last_any_edge_ = -1e9;

  bool active_ = false;
  double progress_ = 0.0;               // 0..1 of tOUT
  double pulse_start_ = 0.0;
  double last_t_ = 0.0;
  double last_width_ = 0.0;

  bool pin_ = false;                    // current pin level
  std::deque<std::pair<double, bool>> pin_q_;   // delayed pin changes (time, level)

  unsigned pulses_ = 0, timeouts_ = 0, retriggers_ = 0, ignored_ = 0;
  dt::obs::Publisher pub_;
};

}  // namespace dt::timers::ltc6993
