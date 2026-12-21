// SPDX-License-Identifier: Apache-2.0
// DCC (dual clock comparator), F2838x DCC0..2 (0x5E700, 0x5E740, 0x5E780). Register offsets
// and bit fields from TI C2000Ware f2838x driverlib (hw_dcc.h, dcc.h); behaviour as described
// in dcc.h and used by sysctl.c SysCtl_isPLLValid and dcc.c DCC_verifyClockFrequency.
//
// Counter 0 counts clock source 0 down from CNTSEED0, then the valid counter counts it down
// from VALIDSEED0 (the window). Counter 1 counts clock source 1 down from CNTSEED1.
//   counter 1 reaches 0 before counter 0                -> ERR
//   counter 1 reaches 0 inside the window               -> pass
//   the window ends before counter 1 reaches 0          -> ERR
// Single-shot mode 0xA (DCC_MODE_COUNTER_ZERO): DONE when counter 0 and the window have both
// run out after a pass. Mode 0xB (DCC_MODE_COUNTER_ONE): DONE when counter 1 reaches 0.
// Continuous mode (SINGLESHOT not 0xA/0xB): after a pass the counters restart from the
// seeds; an error stops the counters. The counters run on exact clock ratios (no jitter).
//
// Registers (word offsets; a 32-bit register's high word is at +1): GCTRL 0x00, CNTSEED0
// 0x08, VALIDSEED0 0x0C, CNTSEED1 0x10, STATUS 0x14 (ERR bit0, DONE bit1, write 1 clears),
// CNT0 0x18, VALID0 0x1C, CNT1 0x20, CLKSRC1 0x24, CLKSRC0 0x28. Every write needs EALLOW.
// GCTRL nibbles: DCCENA 3:0, ERRENA 7:4, SINGLESHOT 11:8, DONEENA 15:12 (0xA = on).
// CLKSRCx: the source changes only when KEY (15:12) = 0xA is written with it.
#pragma once

#include <cstdint>
#include <functional>
#include <string>

#include "dt/soc/c2000/periph.hpp"

namespace dt::soc::f28388d {

class Dcc : public c2000::Peripheral {
 public:
  explicit Dcc(unsigned n) : n_(n) { reset(); }
  const char* kind() const override { return "dcc"; }
  uint16_t read(uint32_t off, const c2000::BusCtx& c) override;
  void write(uint32_t off, uint16_t v, const c2000::BusCtx& c) override;
  void reset() override;
  void advance(uint64_t ps) override;
  uint64_t ps_to_event() const override;

  // Frequency of clock source `sel` for counter 0 / counter 1 (CLKSRC0/CLKSRC1 values,
  // dcc.h DCC_Count0ClockSource / DCC_Count1ClockSource). 0 = clock not running / not modelled.
  std::function<double(unsigned sel)> clk0_hz, clk1_hz;
  std::function<void()> on_done, on_error;      // DONE / ERR set (signals, when enabled)
  std::function<void(const std::string&)> on_protected_write;

  bool running() const { return running_; }
  uint16_t status() const { return status_; }
  unsigned index() const { return n_; }

 private:
  void start();
  void decide();
  uint32_t cnt0() const;
  uint32_t valid0() const;
  uint32_t cnt1() const;
  uint64_t ps_of(double cycles, double hz) const;

  unsigned n_;
  uint16_t gctrl_ = 0, status_ = 0, clksrc0_ = 0, clksrc1_ = 0, validseed_ = 0;
  uint32_t cntseed0_ = 0, cntseed1_ = 0;
  // counting state (time since the counters were loaded)
  bool running_ = false;
  uint64_t t_ = 0;
  double f0_ = 0, f1_ = 0;
  uint32_t seed0_ = 0, seed1_ = 0, vseed_ = 0;
  uint64_t t_event_ = ~uint64_t(0);   // next decision (from start)
  bool pass_pending_ = false;         // counter 1 hit 0 inside the window (mode 0xA: DONE at window end)
  // values held when the counters stop
  uint32_t hold_cnt0_ = 0, hold_valid0_ = 0, hold_cnt1_ = 0;
};

}  // namespace dt::soc::f28388d
