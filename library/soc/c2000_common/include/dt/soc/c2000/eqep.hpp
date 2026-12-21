// SPDX-License-Identifier: Apache-2.0
// C2000 eQEP (F2837xD type 0, F2838x type 2: same core registers), plan step M6. Plain C++.
//
// Register offsets and bit fields: C2000Ware driverlib hw_eqep.h / eqep.h.
// Modelled:
//   - decoder: quadrature (4x, XCR = 2x on QA edges), direction-count, up-count, down-count;
//     input polarity (QAP, QBP, QIP, QSP), SWAP; direction (QEPSTS.QDF, QDC flag)
//   - position counter QPOSCNT 0..QPOSMAX with overflow/underflow (PCO/PCU), reset modes
//     (PCRM: every index, max position, first index, unit time out), software init (SWI),
//     index init (IEI), index latch (IEL rising/falling -> QPOSILAT, QDLF), first index
//     (FIMF, FIDF), QPEN
//   - unit timer (QUTMR/QUPRD, UTO, latching QPOSLAT/QCTMRLAT/QCPRDLAT; QCLM = 1: latch on
//     QPOSCNT read), watchdog (QWDTMR/QWDPRD at SYSCLK/64, WTO)
//   - capture unit: QCTMR at SYSCLK/2^CCPS, unit position event every 2^UPPS counts
//     (QCPRD, UPEVNT), capture overflow (COEF) and direction error (CDEF)
//   - position compare (PCE, QPOSCMP, PCM) and interrupts (QEINT, QFLG, QCLR, QFRC)
// Not modelled (registers keep what is written): strobe (SEI/SEL), position compare sync
// output, QMA mode, input source select (QEPSRCSEL), phase/position errors (PHE/PCE).
// Details the headers do not give: DOGRULAMA_NOTLARI.md (A-QEPn).
#pragma once

#include <array>
#include <cstdint>
#include <functional>

#include "dt/soc/c2000/periph.hpp"

namespace dt::soc::c2000 {

class Eqep : public Peripheral {
 public:
  explicit Eqep(unsigned index);   // 1-based
  const char* kind() const override { return "eqep"; }
  uint16_t read(uint32_t off, const BusCtx& c) override;
  void write(uint32_t off, uint16_t v, const BusCtx& c) override;
  void reset() override;
  void advance(uint64_t ps) override;
  uint64_t ps_to_event() const override;

  enum Input : unsigned { A = 0, B = 1, I = 2, S = 3 };
  void set_sysclk_hz(double hz) { sysclk_hz_ = hz; }
  void set_input(Input in, bool level);   // pin levels (before QxP polarity)

  unsigned index() const { return index_; }
  uint32_t qposcnt() const { return cnt_; }
  bool dir_up() const { return r_[0x1C] & 0x20; }
  std::function<void()> on_int;   // QFLG.INT set -> PIE 5.x

 private:
  uint32_t r32(uint32_t o) const { return r_[o] | (uint32_t(r_[o + 1]) << 16); }
  void set32(uint32_t o, uint32_t v) { r_[o] = uint16_t(v); r_[o + 1] = uint16_t(v >> 16); }
  void qclk(bool up);
  void index_edge(bool rising);
  void flag(uint16_t bits);
  void unit_timeout();
  uint64_t sys_ps() const { return sysclk_hz_ > 0 ? uint64_t(double(kPsPerS) / sysclk_hz_ + 0.5) : 5000; }
  uint16_t qctmr() const;

  unsigned index_;
  std::array<uint16_t, 0x40> r_{};
  std::array<bool, 4> in_{};      // raw pin levels
  std::array<bool, 4> lv_{};      // after polarity
  double sysclk_hz_ = 200e6;
  uint32_t cnt_ = 0;
  uint64_t ut_ps_ = 0;            // unit timer: time since QUTMR = 0
  uint64_t wd_ps_ = 0;            // watchdog: time since the last QCLK
  uint64_t cap_ps_ = 0;           // capture timer: time since the last unit position event
  unsigned up_cnt_ = 0;           // QCLKs since the last unit position event
  bool last_dir_up_ = true;
  bool cap_dir_up_ = true;
  bool first_index_done_ = false;
  bool first_reset_done_ = false;     // PCRM 2: the first index reset happened
};

}  // namespace dt::soc::c2000
