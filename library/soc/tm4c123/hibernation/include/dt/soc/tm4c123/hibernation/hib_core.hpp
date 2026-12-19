// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM Hibernation module behaviour, plain C++ (no SystemC).
//
// The module sits in the battery (VBAT) power domain: its registers, the RTC and the 16
// battery-backed data words survive system resets and hibernation; only a VBAT power-on
// (por(), battery inserted) clears them.
//  - 32.768 kHz oscillator enabled by HIBCTL.CLK32EN (crystal or OSCBYP external clock).
//  - RTC: 32-bit seconds counter (HIBRTCC) + 15-bit sub-seconds counter (HIBRTCSS.RTCSSC),
//    loaded through HIBRTCLD, match on RTCM0 + RTCSSM, trim (HIBRTCT) applied once every
//    64 seconds [H-4].
//  - Write timing: a register write takes `wrc_cycles` periods of the 32.768 kHz clock;
//    HIBCTL.WRC reads 0 meanwhile, RIS.WC is set when it completes. Software polls WRC
//    (TivaWare _HibernateWriteComplete) [H-2].
//  - Hibernate: HIBCTL.HIBREQ (when its write completes) removes main power (power state
//    Hibernating, vdd_on = false). Wake on the WAKE pin (PINWEN, active low), the RTC match
//    (RTCWEN) or low battery (BATWKEN) restores power; the chip then goes through a
//    power-on reset while this module keeps its state and reports the cause in RIS.
//  - VDD3ON: the chip keeps VDD (GPIO state retained) while "hibernating" [H-7].
//  - Battery check (BATCHK) compares vbat with VBATSEL -> RIS.LOWBAT.
//
// Sources: [TW] TivaWare inc/tm4c123gh6pm.h (register list and bit fields of HIBCTL, IM,
// RIS, MIS, IC, RTCSS, RTCT), driverlib/hibernate.c (WRC polling after every write).
// Behaviour details from the datasheet (SPMS376E ch. 7) as remembered: [H-n] in
// VERI_SAYFASI_NOTLARI.md. Time in picoseconds, event driven (next_deadline/advance).
#pragma once

#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <string>

#include "dt/obs/hub.hpp"

namespace dt::soc::tm4c123::hibernation {

using Ps = uint64_t;
constexpr Ps kNever = std::numeric_limits<Ps>::max();
inline Ps to_ps(double s) { return s <= 0 ? 0 : static_cast<Ps>(s * 1e12 + 0.5); }
inline double to_s(Ps p) { return static_cast<double>(p) * 1e-12; }

constexpr uint32_t kBase = 0x400FC000;   // [TW] HIB_RTCC_R
constexpr uint32_t kWindowSize = 0x1000;
constexpr unsigned kIrq = 43;            // INT_HIBERNATE = 59 = 43 + 16 [TW]
constexpr unsigned kDataWords = 16;      // HIBDATA 0x030..0x06F [H-1]

namespace reg {  // [TW]
constexpr uint32_t RTCC = 0x000, RTCM0 = 0x004, RTCLD = 0x00C, CTL = 0x010, IM = 0x014, RIS = 0x018,
                   MIS = 0x01C, IC = 0x020, RTCT = 0x024, RTCSS = 0x028, DATA = 0x030;
}
namespace bits {  // [TW] HIB_CTL_*, HIB_IM_*
constexpr uint32_t CTL_RTCEN = 1u << 0, CTL_HIBREQ = 1u << 1, CTL_RTCWEN = 1u << 3, CTL_PINWEN = 1u << 4,
                   CTL_CLK32EN = 1u << 6, CTL_VABORT = 1u << 7, CTL_VDD3ON = 1u << 8, CTL_BATWKEN = 1u << 9,
                   CTL_BATCHK = 1u << 10, CTL_VBATSEL_M = 3u << 13, CTL_OSCBYP = 1u << 16,
                   CTL_OSCDRV = 1u << 17, CTL_WRC = 1u << 31;
constexpr uint32_t CTL_WRITABLE = 0x000367DBu;  // every defined bit except WRC
constexpr uint32_t INT_RTCALT0 = 1u << 0, INT_LOWBAT = 1u << 2, INT_EXTW = 1u << 3, INT_WC = 1u << 4;
constexpr uint32_t INT_ALL = INT_RTCALT0 | INT_LOWBAT | INT_EXTW | INT_WC;
constexpr uint32_t CTL_RESET = 0x00002000u;     // VBATSEL = 2.1 V; WRC read as 1 when idle [H-3]
constexpr uint32_t RTCT_RESET = 0x7FFF;
}  // namespace bits

enum class Power { On, Hibernating };

struct Config {
  double osc_hz = 32768.0;          // 32.768 kHz crystal (LaunchPad Y1) while clk32_hz is unbound
  unsigned wrc_cycles = 3;          // write completion time in 32.768 kHz periods [H-2]
  bool drop_busy_writes = false;    // drop a write made while WRC = 0 (else accept + Warn event) [H-2]
  double osc_startup_s = 0.0;       // crystal start-up after CLK32EN before the RTC counts [H-5]
  double bat_check_s = 0.0005;      // BATCHK measurement time [H-6]
  double vbat_v = 3.0;              // battery voltage while vbat is unbound
};

class Core {
 public:
  explicit Core(const Config& cfg = Config{});
  dt::obs::Publisher& publisher() { return pub_; }

  void por(Ps now);                          // VBAT power-on: everything to reset values
  void set_osc_hz(double hz, Ps now);
  void set_vbat(double v, Ps now) { advance(now); vbat_ = v; }
  void set_wake_pin(bool level, Ps now);     // WAKE pin level (true = high); active low

  bool has_register(uint32_t off) const;
  uint32_t read(uint32_t off, Ps now);
  uint32_t peek(uint32_t off) const;         // no time advance (debug)
  void write(uint32_t off, uint32_t value, Ps now);

  Ps next_deadline() const;
  void advance(Ps now);
  Ps now() const { return now_; }

  // Outputs
  std::function<void(bool)> on_irq;          // MIS != 0 (level), NVIC 43
  std::function<void(Power)> on_power;       // main power state change
  // Inspection
  Power power() const { return power_; }
  bool retain_gpio() const { return power_ == Power::Hibernating && (ctl_ & bits::CTL_VDD3ON); }
  uint32_t ctl() const { return ctl_; }
  uint32_t ris() const { return ris_; }
  bool irq() const { return irq_; }
  bool write_busy() const { return wr_done_ != kNever; }
  uint32_t rtc_seconds() const { return rtcc_; }
  uint32_t rtc_subseconds() const { return ss_; }
  uint32_t data(unsigned i) const { return data_[i]; }
  unsigned wakes() const { return wakes_; }

 private:
  bool counting() const;
  double rate() const { return osc_hz_; }
  uint32_t period(uint32_t blk) const;      // sub-second ticks in the second at 64-block position blk
  Ps tick_time(uint64_t ticks) const;       // time of tick n after the counting origin
  uint64_t ticks_at(Ps t) const;
  void rebase(Ps now);                      // counting origin = now, state already advanced
  void run_rtc_to(Ps t);                    // advance counters (no events beyond t)
  Ps match_time() const;
  void set_ris(uint32_t bits, Ps at);
  void update_irq();
  void apply_write(uint32_t off, uint32_t v, Ps at);
  void enter_hibernate(Ps at);
  void wake(uint32_t cause, Ps at);
  void emit(Ps at, const char* type, std::map<std::string, std::string> d = {}, dt::obs::Level l = dt::obs::Level::Info);
  void run_ticks(uint64_t n);

  Config cfg_;
  dt::obs::Publisher pub_;
  double osc_hz_;
  double vbat_;
  Ps now_ = 0;
  // registers
  uint32_t ctl_ = bits::CTL_RESET, im_ = 0, ris_ = 0, rtcm0_ = 0, rtct_ = bits::RTCT_RESET, ssm_ = 0;
  uint32_t data_[kDataWords] = {};
  // RTC state
  uint32_t rtcc_ = 0, ss_ = 0, blk_ = 0;    // seconds, sub-seconds, position in the 64-s trim block
  Ps origin_ = 0;                           // time of tick 0 of the current counting run
  uint64_t ticks_done_ = 0;                 // ticks already applied since origin_
  Ps osc_ready_ = 0;
  // write completion / battery check
  Ps wr_done_ = kNever, bat_done_ = kNever;
  bool hib_pending_ = false;                // HIBREQ written, waiting for the write to complete
  bool wake_pin_ = true;
  bool fired_valid_ = false;               // last RTC match position (no double fire)
  uint32_t fired_rtcc_ = 0, fired_ss_ = 0;
  Power power_ = Power::On;
  bool irq_ = false;
  unsigned wakes_ = 0;
};

}  // namespace dt::soc::tm4c123::hibernation
