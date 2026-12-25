// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM System Control: SystemC-free core model.
//
// The core keeps all register state and computes the clock tree, PLL lock,
// main-oscillator start-up, peripheral clock gating / ready / reset state and
// the reset cause. It is driven by "now" (simulation time in seconds) passed
// with every access, so firmware polling loops (PLL lock, PRGPIO ready, MOSC
// power-up) complete as the CPU's local time advances.
//
// The SystemC component (sysctl_sc.hpp) maps bus accesses, ports and time onto
// this class. Tests can use the core directly.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <string>
#include <vector>

#include "dt/obs/hub.hpp"
#include "dt/soc/tm4c123/sysctl/sysctl_regs.hpp"

namespace dt::soc::tm4c123::sysctl {

constexpr double kNever = std::numeric_limits<double>::infinity();

// One field per manifest parameter that the core uses (manifest.yaml is the reference).
struct Config {
  // Oscillators
  double mosc_hz = 16e6;          // board crystal; EK-TM4C123GXL Y2 = 16 MHz. 0 = no crystal
  double piosc_hz = 16e6;         // precision internal oscillator
  double lfiosc_hz = 30e3;        // low-frequency internal oscillator (nominal, A-8)
  double hib_osc_hz = 32768.0;    // hibernation crystal; LaunchPad Y1. 0 = none
  // Timing (unverified, see A-2/A-3/A-5)
  double pll_lock_s = 100e-6;     // PLL lock time after power-up / reconfiguration
  double usbpll_lock_s = 100e-6;  // USB PLL lock time
  double mosc_startup_s = 1e-3;   // MOSC power-up time until RIS.MOSCPUPRIS
  unsigned pr_delay_cycles = 3;   // system clocks from RCGCx set to PRx = 1
  // Limits
  double max_sysclk_hz = 80e6;    // data sheet maximum; higher -> "config_warning" event
  // Identification / capability registers. DID0, DID1, DC0..DC4 and SYSPROP as read from a real
  // EK-TM4C123GXL on 2026-12-25 (A-7); DC5..DC9 and NVMSTAT were not read.
  uint32_t did0 = 0x18050102;
  uint32_t did1 = 0x10A1606E;
  uint32_t dc0 = 0x007F007F;
  uint32_t dc1 = 0x13332FFF;
  uint32_t dc2 = 0x030FF337, dc3 = 0xBFFF8FFF, dc4 = 0x0004F03F;
  uint32_t dc5 = 0, dc6 = 0, dc7 = 0, dc8 = 0, dc9 = 0;
  uint32_t nvmstat = 0;
  uint32_t sysprop = 0x00001D31;  // bit 0: FPU present [SVD]; other bits from the board
  uint32_t piosc_default_trim = 0x40;  // PIOSCSTAT.DT (A-9)
  // Reset values of the clock registers (A-1)
  uint32_t rcc_reset = 0x078E3AD1;
  uint32_t rcc2_reset = 0x07C06810;
  uint32_t dslpclkcfg_reset = 0x07800000;
  uint32_t gpiohbctl_reset = 0x00007E00;  // bits 5:0 select the ports, the rest is read-only (A-16)
  uint32_t resc_after_por = bits::RESC_POR;
};

enum class PowerMode { Run, Sleep, DeepSleep };

struct ClockState {
  double sysclk_hz = 0.0;   // system clock (CPU, most peripherals)
  double pwm_hz = 0.0;      // PWM module clock (RCC.PWMDIV)
  double piosc_hz = 0.0;    // PIOSC as alternate clock (UART/SSI CC, ADC, timers)
  double mosc_hz = 0.0;     // running main oscillator (0 = off)
  double lfiosc_hz = 0.0;
  double hib_hz = 0.0;
  double pll_vco_hz = 0.0;  // 0 while the PLL is powered down or has no reference
  bool pll_locked = false;
  bool usbpll_locked = false;
  std::string source;       // e.g. "pll(mosc)/5", "piosc", "mosc/1"
  bool operator==(const ClockState& o) const {
    return sysclk_hz == o.sysclk_hz && pwm_hz == o.pwm_hz && piosc_hz == o.piosc_hz &&
           mosc_hz == o.mosc_hz && lfiosc_hz == o.lfiosc_hz && hib_hz == o.hib_hz &&
           pll_vco_hz == o.pll_vco_hz && pll_locked == o.pll_locked &&
           usbpll_locked == o.usbpll_locked && source == o.source;
  }
  bool operator!=(const ClockState& o) const { return !(*this == o); }
};

struct PeriphState {
  bool present = false;
  bool clk_en = false;    // clock to the module is running (mode-dependent gating)
  bool in_reset = false;  // SRx bit set or system reset active
  bool ready = false;     // PRx bit
};

// PLL parameters the hardware derives from RCC.XTAL (TM4C123: read-only PLLFREQ0/1).
struct PllParams {
  uint32_t mint = 0, mfrac = 0, n = 0, q = 0;
  bool valid = false;
};
PllParams pll_params_for_xtal(uint32_t xtal_code);

class Core {
 public:
  explicit Core(const Config& cfg = Config{});

  // ---- Bus (offsets inside the 4 KB window; 32-bit values) --------------------
  bool is_mapped(uint32_t off) const;
  const char* reg_name(uint32_t off) const;   // "" if unmapped
  std::vector<uint32_t> mapped_offsets() const;
  uint32_t read(uint32_t off, double now_s);  // advances time first
  uint32_t peek(uint32_t off) const;          // no side effects, no time advance
  void write(uint32_t off, uint32_t value, double now_s);

  // ---- Time ----------------------------------------------------------------
  void advance(double now_s);           // fire timers due at or before now_s
  double next_deadline() const;         // earliest pending timer, kNever if none

  // ---- Resets ----------------------------------------------------------------
  // Puts every register back to its reset value; RESC gets cause_bits
  // (POR: RESC = resc_after_por, others: RESC |= cause_bits).
  void system_reset(uint32_t cause_bits, double now_s);
  void power_on_reset(double now_s) { system_reset(bits::RESC_POR, now_s); }
  // While true every peripheral reads as in reset (sys_reset output held).
  void set_reset_hold(bool on, double now_s);
  // Called for resets the core itself decides on (MOSC failure, A-10). Default:
  // system_reset() immediately. The SystemC wrapper installs one that also
  // drives the sys_reset output.
  void set_reset_request_handler(std::function<void(uint32_t cause_bits)> h) { reset_req_ = std::move(h); }

  // ---- Inputs from CPU / test system ------------------------------------------
  void set_power_mode(PowerMode m, double now_s);
  void set_mosc_failed(bool failed, double now_s);   // test hook: crystal stops

  // ---- Outputs -----------------------------------------------------------------
  const ClockState& clocks() const { return clk_; }
  double sysclk_hz() const { return clk_.sysclk_hz; }
  PeriphState periph(Periph p, unsigned inst) const;
  bool irq() const { return (ris_ & imc_ & bits::INT_MASK) != 0; }
  uint32_t gpiohbctl() const { return gpiohbctl_; }
  uint32_t resc() const { return resc_; }
  PowerMode power_mode() const { return mode_; }
  // Incremented whenever any output above changes (wrapper refreshes ports).
  uint64_t output_generation() const { return gen_; }
  // In-process listeners (alternative to the SystemC clock ports).
  void add_clock_listener(std::function<void(const ClockState&)> fn) { clock_listeners_.push_back(std::move(fn)); }

  // ---- Observability ---------------------------------------------------------------
  dt::obs::Publisher& publisher() { return pub_; }
  void set_source_name(const std::string& n) { pub_.set_source(n); }

  const Config& config() const { return cfg_; }

 private:
  // register helpers
  uint32_t legacy_read(const uint32_t (&block)[kNumClasses], const LegacyBit* tbl, size_t n,
                       uint32_t extra) const;
  void legacy_write(uint32_t (&block)[kNumClasses], const LegacyBit* tbl, size_t n, uint32_t& extra,
                    uint32_t extra_mask, uint32_t v);
  static uint32_t present_mask(Periph p) { return (1u << cls(p).count) - 1u; }
  bool is_pp_gap(uint32_t off) const;
  bool block_offset(uint32_t off, uint32_t base, unsigned& cls_idx) const;

  // state machine
  void reset_registers();
  void update(double now_s);      // recompute after any change
  void fire_timers(double now_s); // one pass; returns via state
  uint32_t eff_oscsrc() const;
  bool eff_bypass() const;
  bool eff_pwrdn() const;
  double osc_hz(uint32_t src) const;
  void compute_clocks();
  void request_reset(uint32_t cause);
  void emit(double t, const std::string& type, std::map<std::string, std::string> d,
            dt::obs::Level l = dt::obs::Level::Info) {
    pub_.emit(t, type, std::move(d), l);
  }

  Config cfg_;
  dt::obs::Publisher pub_{"sysctl"};

  // registers
  uint32_t rcc_ = 0, rcc2_ = 0, moscctl_ = 0, ris_ = 0, imc_ = 0, resc_ = 0, pborctl_ = 0;
  uint32_t gpiohbctl_ = 0, dslpclkcfg_ = 0, piosccal_ = 0, pioscstat_ = 0;
  uint32_t slppwrcfg_ = 0, dslppwrcfg_ = 0, ldospctl_ = 0, ldodpctl_ = 0;
  uint32_t rcgc_[kNumClasses] = {}, scgc_[kNumClasses] = {}, dcgc_[kNumClasses] = {}, sr_[kNumClasses] = {};
  uint32_t rcgc0x_ = 0, rcgc1x_ = 0, scgc1x_ = 0, dcgc1x_ = 0, srcr1x_ = 0;  // legacy-only bits

  // dynamic state
  PowerMode mode_ = PowerMode::Run;
  bool reset_hold_ = false;
  bool mosc_failed_ = false;
  bool mosc_on_ = false, mosc_ready_ = false;
  double mosc_ready_at_ = kNever;
  bool mof_reported_ = false;
  struct PllKey {
    bool powered = false;
    uint32_t src = 0;
    uint32_t xtal = 0;
    double ref_hz = 0;
    bool operator!=(const PllKey& o) const {
      return powered != o.powered || src != o.src || xtal != o.xtal || ref_hz != o.ref_hz;
    }
  };
  PllKey pll_key_;
  bool pll_locked_ = false;
  double pll_lock_at_ = kNever;
  bool usbpll_on_ = false, usbpll_locked_ = false;
  double usbpll_lock_at_ = kNever;
  std::array<std::array<PeriphState, kMaxInstances>, kNumClasses> per_{};
  std::array<std::array<double, kMaxInstances>, kNumClasses> ready_at_{};
  ClockState clk_;
  std::string last_warning_;
  std::string pending_warning_;
  uint64_t gen_ = 0;
  bool in_update_ = false;
  bool last_irq_ = false;
  uint32_t pending_reset_ = 0;
  double pending_reset_t_ = 0;
  std::function<void(uint32_t)> reset_req_;
  std::vector<std::function<void(const ClockState&)>> clock_listeners_;
};

}  // namespace dt::soc::tm4c123::sysctl
