// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM ADC module model (ADC0 / ADC1): register file, sample
// sequencers SS0..SS3 with FIFOs, trigger logic, hardware averaging, digital
// comparators, internal temperature sensor and interrupt logic.
// Plain C++ (no SystemC). adc_sc.hpp wraps it as a SystemC/TLM-2.0 module that
// follows library/common (bus B1..B8, irq I1..I3, analog A1, clock C1/C2).
//
// Time-driven: every call takes the caller's time in seconds. Conversions are
// computed lazily by advance(t), so a bus access made at an LT local time that
// is ahead of the SystemC time sees the conversions finished by then.
//
// Sources and assumptions: VERI_SAYFASI_NOTLARI.md. In comments:
//   [K-n] = source list entry, [V-n] = model assumption not checked against
//   the TI datasheet PDF.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <random>
#include <string>

#include "dt/obs/hub.hpp"

namespace dt::soc::tm4c123::adc {

constexpr double kNever = 1e300;
constexpr unsigned kNumSs = 4;
constexpr unsigned kNumDc = 8;
constexpr unsigned kNumAin = 12;   // AIN0..AIN11 on TM4C123GH6PM [V-1]
constexpr unsigned kFifoDepth[kNumSs] = {8, 4, 4, 1};

// Register offsets inside the 4 KB module window [K-1].
namespace reg {
constexpr uint32_t ACTSS = 0x000, RIS = 0x004, IM = 0x008, ISC = 0x00C, OSTAT = 0x010;
constexpr uint32_t EMUX = 0x014, USTAT = 0x018, TSSEL = 0x01C, SSPRI = 0x020, SPC = 0x024;
constexpr uint32_t PSSI = 0x028, SAC = 0x030, DCISC = 0x034, CTL = 0x038;
constexpr uint32_t SS_BASE = 0x040, SS_STRIDE = 0x020;   // SSn block = 0x40 + 0x20 * n
constexpr uint32_t SSMUX = 0x0, SSCTL = 0x4, SSFIFO = 0x8, SSFSTAT = 0xC, SSOP = 0x10, SSDC = 0x14;
constexpr uint32_t TMLB = 0x100, DCRIC = 0xD00, DCCTL0 = 0xE00, DCCMP0 = 0xE40;
constexpr uint32_t PP = 0xFC0, PC = 0xFC4, CC = 0xFC8;
constexpr uint32_t ss(unsigned n, uint32_t r) { return SS_BASE + SS_STRIDE * n + r; }
}  // namespace reg

namespace bits {
constexpr uint32_t ACTSS_BUSY = 1u << 16;          // [V-2]
constexpr uint32_t RIS_INRDC = 1u << 16;
constexpr uint32_t PSSI_SYNCWAIT = 1u << 27, PSSI_GSYNC = 1u << 31;
constexpr uint32_t SSFSTAT_EMPTY = 1u << 8, SSFSTAT_FULL = 1u << 12;
// SSCTL nibble per step: D bit0, END bit1, IE bit2, TS bit3 [K-1]
constexpr uint32_t CTL_D = 1, CTL_END = 2, CTL_IE = 4, CTL_TS = 8;
}  // namespace bits

// ADCEMUX event codes [K-1].
enum class Event : uint8_t {
  Processor = 0x0, Comp0 = 0x1, Comp1 = 0x2, Comp2 = 0x3, External = 0x4, Timer = 0x5,
  Pwm0 = 0x6, Pwm1 = 0x7, Pwm2 = 0x8, Pwm3 = 0x9, Always = 0xF
};

struct Config {
  unsigned instance = 0;          // 0 = ADC0, 1 = ADC1
  uint32_t base = 0x40038000;     // informational: the router maps the window [V-3]
  int irq[kNumSs] = {14, 15, 16, 17};  // NVIC interrupt numbers of SS0..SS3 [V-4]
  double vref = 3.3;              // VDDA - GNDA, conversion full scale (V) [V-5]
  double default_clk_hz = 16e6;   // ADC clock when no clock input is bound [V-6]
  double noise_lsb = 0.0;         // Gaussian noise per conversion, in LSB (MODEL)
  uint32_t noise_seed = 1;
  bool reserved_access_faults = false;  // reserved offsets: false = RAZ/WI (+warn), true = bus fault [V-7]
  uint32_t pp_reset = 0x00B020C7;       // ADCPP [V-8]

  static Config tm4c123(unsigned instance);  // throws std::invalid_argument for instance > 1
};

enum class BusResult { Ok, ClockGated, Reserved };

class Core {
 public:
  explicit Core(const Config& cfg, std::string source = "adc");

  void reset(double t_s);
  const Config& config() const { return cfg_; }

  // ---- bus side -------------------------------------------------------------------
  // offset = window offset, word aligned. mask = byte lanes written. Both advance
  // the conversion engine to t_s first.
  BusResult read(uint32_t offset, uint32_t& value, double t_s);
  BusResult write(uint32_t offset, uint32_t value, uint32_t mask, double t_s);
  uint32_t peek(uint32_t offset) const;   // no side effects, no events (transport_dbg)

  // RCGCADC bit (C2). While off the module does not convert and the bus faults [V-9].
  void set_clock_enabled(bool on, double t_s);
  bool clock_enabled() const { return clk_en_; }
  // Rates of the two clock sources ADCCC.CS can select [K-1]: cs0 = PLL VCO / 25
  // (16 MHz) or the system clock when the PLL is bypassed; piosc = 16 MHz PIOSC.
  void set_clock_rates(double cs0_hz, double piosc_hz, double t_s);
  double adc_clock_hz() const;
  double conversion_time_s() const;     // one conversion (one hardware-averaging sub-sample)

  // ---- analog side ----------------------------------------------------------------
  void set_ain(unsigned ch, double volts, double t_s);
  double ain(unsigned ch) const { return ain_[ch]; }
  void set_temperature(double degc, double t_s);   // die temperature (shared by ADC0/ADC1)
  double temperature() const { return temp_c_; }
  static double temp_sensor_volts(double degc);    // VTSENS = 2.7 - (T + 55) / 75 [V-10]
  static double code_to_temp(uint32_t code, double vref = 3.3);  // TEMP = 147.5 - 75*VREF*code/4096
  uint32_t ideal_code(double volts) const;          // single ended, no noise [V-11]

  // ---- triggers -------------------------------------------------------------------
  // Rising edge of an external trigger source. For Pwm0..Pwm3 pass the PWM module
  // (0/1), compared with ADCTSSEL.PSn [K-1].
  void trigger(Event src, double t_s, unsigned pwm_module = 0);
  void global_sync(double t_s);   // GSYNC written on the other ADC [V-12]

  // ---- time -----------------------------------------------------------------------
  void advance(double t_s);
  double next_event_time() const;
  double now() const { return now_; }

  // ---- outputs --------------------------------------------------------------------
  bool irq(unsigned ss) const;        // level (I1)
  uint32_t dma_pulses(unsigned ss) const { return dma_cnt_[ss]; }     // counts; wrapper pulses
  uint32_t dc_trigger_pulses(unsigned dc) const { return dctrig_cnt_[dc]; }
  uint32_t gsync_pulses() const { return gsync_cnt_; }
  uint64_t conversions() const { return conv_cnt_; }
  bool busy() const { return run_ss_ >= 0; }
  unsigned fifo_count(unsigned ss) const { return fifo_[ss].count; }

  // ---- observability --------------------------------------------------------------
  dt::obs::Publisher& publisher() { return pub_; }
  void set_event_sink(dt::obs::EventSink sink) { pub_.set_local_sink(std::move(sink)); }
  // Called after any change of irq(), the pulse counters or next_event_time().
  void set_change_callback(std::function<void()> cb) { on_change_ = std::move(cb); }

 private:
  struct Fifo {
    uint16_t data[8] = {};
    unsigned head = 0, tail = 0, count = 0;   // head = write pointer, tail = read pointer
  };
  struct DcSide {        // interrupt or trigger half of one comparator
    bool prev_in = false;  // previous sample was in the band (once mode)
    bool hyst = false;     // hysteresis armed
  };

  bool running() const { return clk_en_ && adc_clock_hz() > 0.0; }
  bool start_next(double t_s);
  void complete_step();
  uint32_t sample(unsigned ss, unsigned step, uint32_t ctl, double t_s);
  void push_fifo(unsigned ss, uint32_t code, double t_s);
  void dc_process(unsigned dc, uint32_t code, double t_s);
  bool dc_eval(DcSide& s, unsigned mode, unsigned cond, unsigned band);
  void pend(unsigned ss, double t_s, const char* why);
  void arm_always(double t_s);
  void clock_transition(bool was_running, double t_s);
  void abort_disabled(double t_s);
  uint32_t read_reg(uint32_t offset, bool& reserved) const;
  void write_reg(uint32_t offset, uint32_t v, uint32_t mask, double t_s, bool& reserved);
  uint32_t isc_value() const;
  void changed();
  void emit(double t_s, const char* type, std::map<std::string, std::string> d, dt::obs::Level l) const;
  unsigned em(unsigned ss) const { return (emux_ >> (4 * ss)) & 0xF; }
  unsigned navg() const { const unsigned a = sac_ & 7; return a >= 6 ? 64u : (1u << a); }  // 7 = reserved [V-13]
  double clock_scale() const;

  Config cfg_;
  dt::obs::Publisher pub_;
  std::function<void()> on_change_;

  // registers
  uint32_t actss_ = 0, ris_ = 0, im_ = 0, ostat_ = 0, emux_ = 0, ustat_ = 0, tssel_ = 0;
  uint32_t sspri_ = 0x3210, spc_ = 0, sac_ = 0, dcisc_ = 0, ctl_ = 0, tmlb_ = 0;
  uint32_t ssmux_[kNumSs] = {}, ssctl_[kNumSs] = {}, ssop_[kNumSs] = {}, ssdc_[kNumSs] = {};
  uint32_t dcctl_[kNumDc] = {}, dccmp_[kNumDc] = {};
  uint32_t pc_ = 0x7, cc_ = 0;
  Fifo fifo_[kNumSs];
  DcSide dc_int_[kNumDc], dc_trg_[kNumDc];

  // engine
  double now_ = 0.0;
  bool pending_[kNumSs] = {};
  double pend_t_[kNumSs] = {};
  uint32_t sync_latch_ = 0;     // SS bits written with SYNCWAIT, started by GSYNC
  int run_ss_ = -1;
  unsigned step_ = 0;
  double step_done_t_ = kNever;
  double idle_t_ = 0.0;         // converter free since
  double off_t_ = 0.0;          // clock stopped at

  // inputs
  bool clk_en_ = true;
  double cs0_hz_, piosc_hz_;
  std::array<double, kNumAin> ain_{};
  double temp_c_ = 25.0;
  std::mt19937 rng_;
  std::normal_distribution<double> gauss_{0.0, 1.0};

  // outputs
  uint32_t dma_cnt_[kNumSs] = {}, dctrig_cnt_[kNumDc] = {}, gsync_cnt_ = 0;
  uint64_t conv_cnt_ = 0;
  bool irq_prev_[kNumSs] = {};
  bool stall_warned_ = false, vref_warned_ = false;
};

}  // namespace dt::soc::tm4c123::adc
