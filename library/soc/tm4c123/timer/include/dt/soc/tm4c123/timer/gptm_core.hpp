// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM General-Purpose Timer Module behaviour, plain C++ (no SystemC).
//
// One Core = one timer block: a 16/32-bit GPTM (timer0..5) or a 32/64-bit wide GPTM
// (wtimer0..5). Each block has two halves, A and B, that run separately (split mode,
// GPTMCFG = 4) or as one concatenated counter (GPTMCFG = 0, or 1 for RTC).
//
// Modes: one-shot, periodic (up/down, prescaler, match interrupt, snapshot, wait-on-trigger),
// RTC (32.768 kHz input, 1 Hz count, match), input edge count, input edge time, PWM.
//
// Time is passed in by the caller in picoseconds (Ps), as in the UART core. The core is
// event driven: after any call the owner asks next_deadline() and calls advance(t) then.
// Counting is cycle exact relative to the system clock rate set with set_sysclk_hz();
// a rate change is applied at the moment of the call (C1).
// Outputs go through callbacks. Assumptions are tagged [T-n], see VERI_SAYFASI_NOTLARI.md.
#pragma once

#include <cstdint>
#include <functional>
#include <limits>
#include <string>

#include "dt/obs/hub.hpp"
#include "dt/soc/tm4c123/timer/gptm_regs.hpp"

namespace dt::soc::tm4c123::timer {

using Ps = uint64_t;  // picoseconds
constexpr Ps kNever = std::numeric_limits<Ps>::max();
inline Ps to_ps(double s) { return s <= 0 ? 0 : static_cast<Ps>(s * 1e12 + 0.5); }
inline double to_s(Ps p) { return static_cast<double>(p) * 1e-12; }

enum class Mode { Off, OneShot, Periodic, Rtc, EdgeCount, EdgeTime, Pwm };
const char* mode_name(Mode m);

struct Config {
  unsigned index = 0;               // 0..5 = timer0..5, 6..11 = wtimer0..5
  double sysclk_hz = 16e6;          // until set_sysclk_hz() is called
  double rtc_clk_hz = 32768.0;      // RTC mode input clock (even CCP pin) [T-7]
  bool reserved_faults = false;     // reserved offsets: false = RAZ/WI (+event), true = no register
};

class Core {
 public:
  explicit Core(const Config& cfg = Config{});

  const InstanceInfo& info() const { return kInstances[cfg_.index]; }
  bool wide() const { return info().wide; }
  dt::obs::Publisher& publisher() { return pub_; }

  // ---- Reset / clock / debug ---------------------------------------------------
  void reset(Ps now);
  void set_sysclk_hz(double hz, Ps now);
  void set_rtc_clk_hz(double hz, Ps now);
  void set_clock_enabled(bool on, Ps now);   // RCGCTIMER/RCGCWTIMER bit: false freezes the block
  bool clock_enabled() const { return clk_en_; }
  void set_debug_halt(bool halted, Ps now);  // core halted by the debugger (TnSTALL / RTCEN)

  // ---- Bus side (offsets in the 4 KiB window) -------------------------------------
  bool has_register(uint32_t off) const;
  uint32_t read(uint32_t off, Ps now);
  uint32_t peek(uint32_t off) const;
  void write(uint32_t off, uint32_t value, Ps now);

  // ---- Pin / chain side ---------------------------------------------------------
  void ccp_input(unsigned half, bool level, Ps now);  // CCP pin level (edge detection inside)
  void daisy_trigger(Ps now);                         // time-out of the previous block [T-9]
  void sync_event(unsigned ab_bits, Ps now);          // GPTMSYNC of GPTM0: bit0 = A, bit1 = B

  // ---- Time ---------------------------------------------------------------------
  Ps next_deadline() const;
  void advance(Ps now);

  // ---- Outputs (callbacks) --------------------------------------------------------
  std::function<void(unsigned half, bool level)> on_irq;      // irq A / B level (I1)
  std::function<void(unsigned half, bool level)> on_ccp_out;  // PWM pin level
  std::function<void(unsigned half)> on_adc_trigger;          // TnOTE time-out / RTC match pulse
  std::function<void(unsigned half)> on_dma_req;              // raw event pulse [T-12]
  std::function<void()> on_daisy_out;                         // time-out towards the next block
  std::function<void(uint32_t bits)> on_sync;                 // GPTM0 only: GPTMSYNC write

  // ---- Inspection (tests, debugger) ---------------------------------------------
  Mode mode(unsigned half) const;
  bool running(unsigned half) const;
  bool waiting_trigger(unsigned half) const { return h_[half].waiting; }
  uint64_t counter(unsigned half) const { return h_[half].v; }  // composite counter at last advance
  bool ccp_out(unsigned half) const { return ccp_level(half); }
  bool irq(unsigned half) const { return irq_level_[half]; }
  uint32_t ris() const { return ris_; }
  Ps now() const { return last_; }

  // Counter geometry of one half in its current mode (public for helpers and tests).
  struct Geo {
    Mode mode = Mode::Off;
    bool down = true;
    unsigned cw = 16, pw = 8;  // counter bits, prescaler bits
    bool true_ps = false;      // prescaler divides the clock (low bits) instead of extending
    uint64_t top = 0, div = 1, mask = 0, m = 0;
    bool m_valid = false;
  };
  Geo geo(unsigned i) const;

 private:
  struct Half {
    uint32_t mr = 0, ilr = 0, match = 0, pr = 0, pmr = 0;
    uint32_t match_eff = 0, pmr_eff = 0;  // values in use (TnMRSU defers them)
    bool en = false, waiting = false;
    uint64_t v = 0;       // composite counter value (prescaler extension in the upper bits)
    uint64_t sub = 0;     // true prescaler count (down count one-shot/periodic only)
    double frac = 0;      // fractional clock cycles not consumed yet
    uint32_t r_latch = 0, ps_latch = 0;
    bool latched = false; // TnR shows r_latch (capture or snapshot)
    bool out = false;     // PWM output before TnPWML inversion
    bool in = false;      // last CCP input level
  };

  double rate(unsigned i) const;
  bool counting(unsigned i) const;            // time based progress for this half now
  void fire(unsigned i, const Geo& g);
  void sync_now(Ps now);                      // advance both halves to now (fractional cycles)
  void start(unsigned i);                     // TnEN 0 -> 1
  void load_start(unsigned i, const Geo& g);
  void timeout(unsigned i, const Geo& g);
  void raise(uint32_t bits);
  void update_irq();
  void update_ccp(unsigned i);
  bool ccp_level(unsigned i) const;
  uint32_t fmt_value(unsigned i, const Geo& g, uint64_t v, uint64_t sub) const;
  uint32_t fmt_ps(unsigned i, const Geo& g, uint64_t v, uint64_t sub) const;
  void set_value(unsigned i, uint32_t reg_value, bool high_word);
  void edge(unsigned i, bool rising, Ps now);
  void emit(const std::string& type, std::map<std::string, std::string> d,
            dt::obs::Level l = dt::obs::Level::Info) const {
    pub_.emit(to_s(last_), type, std::move(d), l);
  }

  Config cfg_;
  dt::obs::Publisher pub_;
  Half h_[2];
  uint32_t cfgr_ = 0, ctl_ = 0, imr_ = 0, ris_ = 0;
  uint64_t rtc_pd_ = 0;            // RTC predivider position 0..32767
  double sysclk_hz_ = 16e6, rtc_hz_ = 32768.0;
  bool clk_en_ = true, halted_ = false;
  bool irq_level_[2] = {false, false};
  bool ccp_cache_[2] = {false, false};
  Ps last_ = 0;
  // 64-bit write interlock (wide, concatenated): the upper word goes to a holding register and
  // takes effect only when the lower word is written [T-10]
  int staged_reg_ = -1;            // upper word written, lower word still missing
  uint32_t hold_ilr_ = 0, hold_match_ = 0;
  int64_t b_override_ = -1;      // B started by A this step: cycles B still gets
  uint64_t remaining_ = 0;       // cycles left in the current advance step (WOT start offset)
};

}  // namespace dt::soc::tm4c123::timer
