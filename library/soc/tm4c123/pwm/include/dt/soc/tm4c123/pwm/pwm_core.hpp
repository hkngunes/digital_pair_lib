// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM PWM module (PWM0 or PWM1) behaviour, plain C++ (no SystemC).
//
// Four generators, each a 16-bit counter (count-down or count-up/down) with two
// comparators, two action generators (pwmA, pwmB), a dead-band unit and fault
// handling, feeding two outputs (MnPWM2n, MnPWM2n+1). Eight outputs per module.
//
// Time model: the caller passes time in picoseconds. The core is lazy: it does not
// tick. advance(now) walks the counter events between the last processed time and
// now (fast-forwarding whole periods when nothing can change), so register reads
// (COUNT, RIS) are exact at any time. next_deadline() returns the next event that
// the outside can see: an output edge (when edge outputs are wanted), an ADC
// trigger, a new interrupt, a pending register update or a fault timer.
//
// Outputs go through callbacks: pin levels, generator/fault IRQ levels, ADC
// trigger pulses and a per-output summary (duty, frequency) for observation.
// Assumptions are tagged [P-n] and listed in VERI_SAYFASI_NOTLARI.md.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <string>

#include "dt/obs/hub.hpp"
#include "dt/soc/tm4c123/pwm/pwm_regs.hpp"

namespace dt::soc::tm4c123::pwm {

using Ps = uint64_t;  // picoseconds
constexpr Ps kNever = std::numeric_limits<Ps>::max();
inline Ps to_ps(double s) { return s <= 0 ? 0 : static_cast<Ps>(s * 1e12 + 0.5); }
inline double to_s(Ps p) { return static_cast<double>(p) * 1e-12; }

struct Config {
  unsigned index = 0;          // 0 = PWM0, 1 = PWM1 (names in events: M0PWMn / M1PWMn)
  double pwm_clk_hz = 16e6;    // PWM clock until set_pwm_clk_hz() is called
  bool edge_outputs = true;    // report every output edge (deadlines on edges)
};

// Steady-state description of one output (for observation / plant models).
struct OutputSummary {
  double duty = 0.0;     // fraction of the period the pin is high (0..1)
  double freq_hz = 0.0;  // PWM frequency (0 = not toggling: generator stopped or clock off)
  bool enabled = false;  // PWMENABLE bit (active value)
  bool operator==(const OutputSummary& o) const {
    return duty == o.duty && freq_hz == o.freq_hz && enabled == o.enabled;
  }
  bool operator!=(const OutputSummary& o) const { return !(*this == o); }
};

// One PWM generator: counter, comparators, action generators, dead-band.
// Pure state machine on PWM clock ticks; the module adds time, faults and outputs.
struct Generator {
  static constexpr uint64_t kNoTick = std::numeric_limits<uint64_t>::max();
  struct Pending { bool valid = false; bool global = false; uint32_t value = 0; };

  // Active register values
  uint32_t ctl = 0, inten = 0, ris = 0, load = 0, cmpa = 0, cmpb = 0, gena = 0, genb = 0;
  uint32_t dbctl = 0, dbrise = 0, dbfall = 0, fltsrc0 = 0, fltsrc1 = 0, minfltper = 0;
  uint32_t fltsen = 0, fltstat0 = 0, fltstat1 = 0;
  // Buffered writes (locally / globally synchronised)
  Pending p_load, p_cmpa, p_cmpb, p_gena, p_genb, p_dbctl, p_dbrise, p_dbfall;

  // Counter: down mode pos = count; up/down mode pos = phase 0..2*LOAD-1 (count = pos or 2L-pos).
  uint32_t pos = 0;
  uint64_t n = 0;                 // tick index of the current position
  uint64_t n_change = 0;          // tick of the last waveform change (fast-forward guard)
  bool raw_a = false, raw_b = false;   // action generator outputs
  bool out_a = false, out_b = false;   // after dead-band
  uint64_t db_a = kNoTick, db_b = kNoTick;  // pending dead-band rising edges (tick index)

  bool enabled() const { return ctl & XCTL_ENABLE; }
  bool updown() const { return ctl & XCTL_MODE; }
  bool db_on() const { return dbctl & 1u; }
  uint64_t period_ticks() const;             // ticks per PWM period (>= 1)
  uint32_t count_at(uint32_t p) const;       // counter value at a position
  uint32_t count() const { return count_at(pos); }
  uint32_t pos_add(uint32_t p, uint64_t ticks) const;
  uint32_t period_events() const;            // events that happen once per period

  struct Next { uint64_t d = 0; uint32_t mask = 0; uint32_t pos = 0; };
  Next next_event() const;                   // next counter event from pos (d >= 1)
  uint32_t mask_at(uint32_t p, bool arrived_up) const;

  // Apply the action fields for the event mask (order zero, load, cmpA, cmpB [P-1]).
  void actions(uint32_t mask);
  // Dead-band stage after raw_a/raw_b changed at tick n.
  void deadband(bool old_raw_a);
  void db_reset();
  bool any_pending() const;
  bool apply_pending(bool global);           // at counter zero; returns true if anything changed
};

class Core {
 public:
  explicit Core(const Config& cfg = Config{});

  // ---- Reset / clock -------------------------------------------------------------
  void reset(Ps now);
  void set_pwm_clk_hz(double hz, Ps now);
  double pwm_clk_hz() const { return hz_; }

  // ---- Bus side (offsets in the 4 KiB window) ---------------------------------------
  bool has_register(uint32_t off) const;
  uint32_t read(uint32_t off, Ps now);
  uint32_t peek(uint32_t off) const;  // no side effects, no time advance
  void write(uint32_t off, uint32_t value, Ps now);

  // ---- Inputs ------------------------------------------------------------------------
  void set_fault_input(unsigned n, bool level, Ps now);      // MnFAULTn pin level (after GPIO)
  void set_dcmp(unsigned n, bool active, Ps now);            // ADC digital comparator n trigger

  // ---- Time --------------------------------------------------------------------------
  Ps next_deadline() const;
  void advance(Ps now);

  // ---- Outputs -----------------------------------------------------------------------
  std::function<void(unsigned out, bool level, Ps t)> on_pin;          // MnPWMx pin level
  std::function<void(unsigned gen, bool level, Ps t)> on_gen_irq;      // generator n interrupt
  std::function<void(bool level, Ps t)> on_fault_irq;                  // fault interrupt
  std::function<void(unsigned gen, Ps t)> on_trigger;                  // ADC trigger pulse (pwmN_trig)
  std::function<void(unsigned out, const OutputSummary&, Ps t)> on_summary;

  dt::obs::Publisher& publisher() { return pub_; }

  // ---- Introspection -----------------------------------------------------------------
  bool pin(unsigned out) const { return pins_[out]; }
  const OutputSummary& summary(unsigned out) const { return summary_[out]; }
  const Generator& gen(unsigned g) const { return gens_[g]; }
  bool fault_active(unsigned g) const { return fstate_[g].active; }
  bool gen_irq_level(unsigned g) const { return gen_irq_[g]; }
  bool fault_irq_level() const { return fault_irq_; }
  const Config& config() const { return cfg_; }
  void set_edge_outputs(bool on) { cfg_.edge_outputs = on; }
  std::string output_name(unsigned out) const;

 private:
  struct FaultState { bool cond = false; bool active = false; Ps hold_until = 0; };

  Ps tick_time(unsigned g, uint64_t n) const;
  uint64_t ticks_elapsed(unsigned g, Ps now) const;  // whole ticks after gens_[g].n up to now
  bool running(unsigned g) const { return gens_[g].enabled() && hz_ > 0; }
  void anchor(unsigned g, Ps now);
  void advance_gen(unsigned g, Ps until);
  void process_event(unsigned g, const Generator::Next& ev, Ps t);
  void process_db(unsigned g, Ps t);
  bool interesting(unsigned g, uint32_t mask) const;
  void write_gen(unsigned g, uint32_t reg, uint32_t v, Ps now);
  void write_buffered(unsigned g, Generator::Pending& p, uint32_t& active, uint32_t v, unsigned mode, Ps now);
  uint32_t read_gen(unsigned g, uint32_t reg, bool side_effects) const;
  void apply_enable_pending(unsigned g, bool global);
  void update_faults(Ps now);
  void update_irqs(Ps now);
  void update_pins(Ps now);
  void update_summaries(Ps now);
  OutputSummary compute_summary(unsigned out) const;
  uint32_t sensed_faults(unsigned g) const;
  void emit(Ps t, const std::string& type, std::map<std::string, std::string> d,
            dt::obs::Level l = dt::obs::Level::Info);

  Config cfg_;
  double hz_;
  double tick_ps_;
  Ps last_ = 0;
  // module registers
  uint32_t globalsync_ = 0, enable_ = 0, enable_written_ = 0, invert_ = 0, fault_ = 0, inten_ = 0;
  uint32_t ris_fault_ = 0, faultval_ = 0, enupd_ = 0;
  uint32_t en_pend_mask_ = 0, en_pend_global_ = 0;  // ENABLE bits waiting for a sync point
  std::array<Generator, kGenerators> gens_{};
  std::array<Ps, kGenerators> anchor_t_{};
  std::array<uint64_t, kGenerators> anchor_n_{};
  std::array<FaultState, kGenerators> fstate_{};
  bool fault_in_[kFaultInputs] = {false, false};
  uint32_t dcmp_ = 0;
  std::array<bool, kOutputs> pins_{};
  std::array<OutputSummary, kOutputs> summary_{};
  std::array<bool, kGenerators> gen_irq_{};
  bool fault_irq_ = false;
  bool summaries_dirty_ = true;
  dt::obs::Publisher pub_;
};

}  // namespace dt::soc::tm4c123::pwm
