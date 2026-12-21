// SPDX-License-Identifier: Apache-2.0
// C2000 ePWM (type 4: F2837xD and F2838x), plan step M6. Plain C++, no SystemC.
//
// Register offsets and bit fields: C2000Ware driverlib hw_epwm.h / epwm.h (f2837xd, f2838x).
// Modelled:
//   - time base: up, down, up-down, freeze; TBPRD shadow (load at CTR=0) or immediate;
//     TBCLK = EPWMCLK / (HSPCLKDIV x CLKDIV); runs only while TBCLKSYNC = 1 (device);
//     sync in (phase load with PHSEN, PHSDIR), software sync (SWFSYNC), sync out
//     (F2838x: SYNCOUTEN; F2837xD: TBCTL.SYNCOSEL), TBSTS (CTRDIR, SYNCI, CTRMAX)
//   - counter compare A-D with shadow loads (zero, period, both, freeze), SHDWxFULL
//   - action qualifier A/B (ZRO, PRD, CAU, CAD, CBU, CBD) with TI's event priorities,
//     one-time and continuous software force, optional AQ shadow (AQCTL)
//   - dead band: RED/FED delays in TBCLK (HALFCYCLE: 2x), input select, polarity, swap
//   - trip zone: TZ1-6, DCAEVT1/2, DCBEVT1/2 (digital compare from TRIPIN1-15, TZDCSEL),
//     one-shot and cycle-by-cycle trips (CBC cleared at CTR=0/PRD per CBCPULSE), TZCTL
//     actions (Hi-Z, high, low, none), flags, force, interrupt
//   - event trigger: INT and SOCA/SOCB from ZRO/PRD/CMPA-D (and DCxEVT1 for SOC),
//     prescale (ETPS 2-bit or ETINTPS/ETSOCPS 4-bit), flags, clear, force
// Not modelled (registers keep what is written): HRPWM, PWM chopper, valley mode, global
// load (GLDCTL), one-shot sync (OSHTSYNC), DC filter/blanking/capture, ETCNTINIT, XLINK, LOCK.
// Details that the driverlib headers do not give: DOGRULAMA_NOTLARI.md (A-PWMn).
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <string>

#include "dt/soc/c2000/periph.hpp"

namespace dt::soc::c2000 {

enum class PinDrive : uint8_t { Low = 0, High = 1, HiZ = 2 };

class Epwm : public Peripheral {
 public:
  // index: 1-based instance number. f2838x: F2838x sync scheme (SYNCINSEL/SYNCOUTEN).
  Epwm(unsigned index, bool f2838x);
  const char* kind() const override { return "epwm"; }
  uint16_t read(uint32_t off, const BusCtx& c) override;
  void write(uint32_t off, uint16_t v, const BusCtx& c) override;
  void reset() override;
  void advance(uint64_t ps) override;
  uint64_t ps_to_event() const override;

  // ---- device side
  void set_epwmclk_hz(double hz);              // EPWMCLK (SYSCLK / EPWMCLKDIV)
  void set_tbclksync(bool on) { tbclksync_ = on; }   // CPUSYS PCLKCR0.TBCLKSYNC
  void sync_in();                              // pulse on EPWMxSYNCI
  void set_tz(unsigned n, bool active);        // TZ1..TZ6 (true = trip active)
  void set_tripin(unsigned n, bool level);     // DC TRIPIN1..15 level (true = high)
  // SYNCINSEL (F2838x) of this module: the source number (1 = EPWM1SYNCOUT ...).
  unsigned syncin_sel() const { return r_[0x03] & 0x1F; }

  unsigned index() const { return index_; }
  uint16_t tbctr() const { return ctr_; }
  bool counting_up() const { return up_; }
  PinDrive out(unsigned ch) const { return out_[ch]; }   // 0 = A, 1 = B
  double tbclk_hz() const { return tb_ps_ ? double(kPsPerS) / double(tb_ps_) : 0.0; }

  std::function<void(unsigned ch, PinDrive)> on_output;   // EPWMxA (0) / EPWMxB (1) changed
  std::function<void()> on_int;                           // ETFLG.INT set -> PIE 3.x
  std::function<void()> on_tz_int;                        // TZFLG.INT set -> PIE 2.x
  std::function<void(unsigned which)> on_soc;             // 0 = SOCA, 1 = SOCB pulse (ADC)
  std::function<void()> on_sync_out;                      // EPWMxSYNCOUT pulse
  std::function<void()> on_pwmsync;                       // EPWMSYNCPER (CMPSS DAC load, latch clear)
  std::function<void(const std::string&)> on_protected_write;

 private:
  enum Ev : unsigned { kZro = 1, kPrd = 2, kCau = 4, kCad = 8, kCbu = 16, kCbd = 32,
                       kCcu = 64, kCcd = 128, kCdu = 256, kCdd = 512 };
  unsigned mode() const { return r_[0x00] & 3; }
  bool running() const { return tbclksync_ && mode() != 3 && tb_ps_ != 0; }
  void update_tbclk();
  uint32_t dist_to(uint16_t v) const;          // TBCLKs until TBCTR == v (~0 = never)
  uint32_t ticks_to_event() const;
  void move(uint32_t k);                       // k TBCLKs without events (k < ticks_to_event)
  void step();                                 // one TBCLK with events
  void count_events(unsigned ev);
  void shadow_loads(bool zero, bool prd);
  void aq(unsigned ch, unsigned ev);
  void et(unsigned ev);
  bool et_match(unsigned sel, bool cmp2, unsigned ev, bool dc) const;
  void sync_out_from(unsigned ev, bool sw);
  void software_sync();
  void apply_sync();
  void update_outputs();
  void eval_trips(bool cbc_pulse = false);
  bool dc_level(unsigned sel) const;           // DCAH/DCAL/DCBH/DCBL (0..3)
  bool dc_event(unsigned field) const;         // TZDCSEL field condition
  void tz_flag(uint16_t bits);
  uint16_t tzsel() const { return r_[0x80]; }

  unsigned index_;
  bool f2838x_;
  std::array<uint16_t, 0x100> r_{};            // register image (what software reads)
  // time base
  uint16_t ctr_ = 0;
  bool up_ = true;
  bool tbclksync_ = false;
  double epwmclk_hz_ = 100e6;
  uint64_t tb_ps_ = 10000;                     // TBCLK period (ps)
  uint64_t acc_ps_ = 0;                        // time since the last TBCLK edge
  uint16_t prd_act_ = 0, prd_sh_ = 0;
  std::array<uint16_t, 4> cmp_act_{}, cmp_sh_{};   // A, B, C, D
  bool prd_pending_ = false;
  std::array<bool, 4> cmp_pending_{};
  uint16_t aqa_sh_ = 0, aqb_sh_ = 0;
  bool aqa_pending_ = false, aqb_pending_ = false;
  // outputs
  std::array<bool, 2> aq_{};                   // action qualifier outputs A, B
  bool red_ = false, fed_ = false;             // dead band delayed signals (before polarity)
  uint32_t red_wait_ = 0, fed_wait_ = 0;       // TBCLKs until the delayed edge (0 = none)
  std::array<PinDrive, 2> out_{PinDrive::Low, PinDrive::Low};
  // event trigger
  unsigned int_cnt_ = 0, soca_cnt_ = 0, socb_cnt_ = 0;
  // trip zone
  std::array<bool, 7> tz_{};                   // TZ1..6 active (index 1..6)
  std::array<bool, 16> tripin_{};              // TRIPIN1..15 levels (index 1..15)
  bool ost_ = false, cbc_ = false;             // trip states
  bool dcevt_[4] = {};                         // DCAEVT1, DCAEVT2, DCBEVT1, DCBEVT2 levels
  bool syncin_pending_ = false;
};

}  // namespace dt::soc::c2000
