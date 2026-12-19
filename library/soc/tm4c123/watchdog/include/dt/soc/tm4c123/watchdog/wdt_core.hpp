// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM Watchdog Timer (WDT0 / WDT1) behaviour, plain C++ (no SystemC).
//
// WDT0 runs from the system clock, WDT1 from PIOSC (16 MHz). A 32-bit down counter starts
// when WDTCTL.INTEN is set (sticky until reset). On the first time-out it raises the
// interrupt (NVIC 18, shared by both, or NMI when INTTYPE = 1) and reloads; on the second
// time-out with the interrupt still pending and RESEN = 1 it requests a system reset.
// WDTLOCK (key 0x1ACCE551) blocks writes. WDT1 crosses clock domains: WDTCTL.WRC reads 0
// while a write is being synchronised.
//
// Sources: [TW] TivaWare inc/tm4c123gh6pm.h, inc/hw_watchdog.h, driverlib/watchdog.c.
// Behaviour from the datasheet (SPMS376E ch. 12) as remembered: assumptions [W-n] in
// VERI_SAYFASI_NOTLARI.md. Time is in picoseconds, event driven like the GPTM core.
#pragma once

#include <cstdint>
#include <functional>
#include <limits>
#include <string>

#include "dt/obs/hub.hpp"

namespace dt::soc::tm4c123::watchdog {

using Ps = uint64_t;
constexpr Ps kNever = std::numeric_limits<Ps>::max();
inline Ps to_ps(double s) { return s <= 0 ? 0 : static_cast<Ps>(s * 1e12 + 0.5); }
inline double to_s(Ps p) { return static_cast<double>(p) * 1e-12; }

constexpr uint32_t kWindowSize = 0x1000;
constexpr unsigned kIrq = 18;  // NVIC input, WDT0 and WDT1 together [TW: INT_WATCHDOG = 34 = 18 + 16]

namespace reg {  // [TW]
constexpr uint32_t LOAD = 0x000, VALUE = 0x004, CTL = 0x008, ICR = 0x00C, RIS = 0x010, MIS = 0x014,
                   TEST = 0x418, LOCK = 0xC00, PERIPHID4 = 0xFD0, PCELLID3 = 0xFFC;
}
constexpr uint32_t CTL_INTEN = 1u << 0, CTL_RESEN = 1u << 1, CTL_INTTYPE = 1u << 2, CTL_WRC = 1u << 31;
constexpr uint32_t TEST_STALL = 1u << 8;
constexpr uint32_t LOCK_KEY = 0x1ACCE551;

struct InstanceInfo { const char* name; uint32_t base; const char* clock; };
constexpr InstanceInfo kInstances[2] = {{"wdt0", 0x40000000, "sysclk"}, {"wdt1", 0x40001000, "piosc"}};

struct Config {
  unsigned index = 0;           // 0 = WDT0, 1 = WDT1
  double clk_hz = 16e6;         // WDT0: system clock (PIOSC after reset); WDT1: PIOSC
  unsigned wrc_cycles = 4;      // WDT1: write synchronisation time in WDT1 clock cycles [W-6]
  bool drop_busy_writes = false;// WDT1: ignore a write made while WRC = 0 (else accept + event) [W-6]
};

class Core {
 public:
  explicit Core(const Config& cfg = Config{});
  const InstanceInfo& info() const { return kInstances[cfg_.index]; }
  dt::obs::Publisher& publisher() { return pub_; }

  void reset(Ps now);
  void set_clk_hz(double hz, Ps now);
  void set_clock_enabled(bool on, Ps now);  // RCGCWD bit
  void set_debug_halt(bool halted, Ps now); // WDTTEST.STALL freezes the counter while halted

  bool has_register(uint32_t off) const;
  uint32_t read(uint32_t off, Ps now);
  uint32_t peek(uint32_t off) const;
  void write(uint32_t off, uint32_t value, Ps now);

  Ps next_deadline() const;
  void advance(Ps now);

  std::function<void(bool)> on_irq;           // level, INTTYPE = 0
  std::function<void(bool)> on_nmi;           // level, INTTYPE = 1
  std::function<void()> on_reset_request;     // second time-out with RESEN (pulse)

  // Inspection
  uint32_t value() const { return value_; }
  bool running() const;
  bool locked() const { return locked_; }
  bool ris() const { return ris_; }
  bool irq() const { return irq_; }
  bool nmi() const { return nmi_; }
  bool write_complete(Ps now) const { return cfg_.index == 0 || now >= busy_until_; }
  unsigned reset_requests() const { return resets_; }
  Ps now() const { return last_; }

 private:
  void sync_now(Ps now);
  void timeout();
  void update_out();
  void emit(const std::string& type, std::map<std::string, std::string> d,
            dt::obs::Level l = dt::obs::Level::Info) const {
    pub_.emit(to_s(last_), type, std::move(d), l);
  }

  Config cfg_;
  dt::obs::Publisher pub_;
  uint32_t load_ = 0xFFFFFFFFu, value_ = 0xFFFFFFFFu, ctl_ = 0, test_ = 0;
  bool ris_ = false, locked_ = false, irq_ = false, nmi_ = false;
  bool clk_en_ = true, halted_ = false;
  double hz_ = 16e6, frac_ = 0;
  Ps last_ = 0, busy_until_ = 0;
  unsigned resets_ = 0;
};

}  // namespace dt::soc::tm4c123::watchdog
