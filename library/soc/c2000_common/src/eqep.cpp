// SPDX-License-Identifier: Apache-2.0
// C2000 eQEP. Offsets and bits: C2000Ware hw_eqep.h, eqep.h (f2837xd, f2838x).
#include "dt/soc/c2000/eqep.hpp"

#include <algorithm>

namespace dt::soc::c2000 {

namespace {
constexpr uint32_t QPOSCNT = 0x00, QPOSINIT = 0x02, QPOSMAX = 0x04, QPOSCMP = 0x06,
                   QPOSILAT = 0x08, QPOSLAT = 0x0C, QUTMR = 0x0E, QUPRD = 0x10, QWDTMR = 0x12,
                   QWDPRD = 0x13, QDECCTL = 0x14, QEPCTL = 0x15, QCAPCTL = 0x16, QPOSCTL = 0x17,
                   QEINT = 0x18, QFLG = 0x19, QCLR = 0x1A, QFRC = 0x1B, QEPSTS = 0x1C,
                   QCTMR = 0x1D, QCPRD = 0x1E, QCTMRLAT = 0x1F, QCPRDLAT = 0x20;
// QFLG bits
constexpr uint16_t F_INT = 1, F_QDC = 8, F_WTO = 0x10, F_PCU = 0x20, F_PCO = 0x40, F_PCR = 0x80,
                   F_PCM = 0x100, F_IEL = 0x400, F_UTO = 0x800;
// QEPSTS bits
constexpr uint16_t S_FIMF = 2, S_CDEF = 4, S_COEF = 8, S_QDLF = 0x10, S_QDF = 0x20, S_FIDF = 0x40,
                   S_UPEVNT = 0x80;
constexpr uint64_t kWdDiv = 64;   // QWDTMR clock = SYSCLK / 64
}  // namespace

Eqep::Eqep(unsigned index) : index_(index) { reset(); }

void Eqep::reset() {
  r_.fill(0);
  cnt_ = 0;
  ut_ps_ = wd_ps_ = cap_ps_ = 0;
  up_cnt_ = 0;
  last_dir_up_ = cap_dir_up_ = true;
  first_index_done_ = false;
  for (unsigned i = 0; i < 4; ++i) lv_[i] = in_[i];
}

void Eqep::flag(uint16_t bits) {
  const uint16_t was = r_[QFLG];
  r_[QFLG] |= bits;
  if ((bits & r_[QEINT] & 0x1FFE) && !(was & F_INT)) {   // no new pulse while QFLG.INT is set
    r_[QFLG] |= F_INT;
    if (on_int) on_int();
  }
}

uint16_t Eqep::qctmr() const {
  const uint64_t div = uint64_t(1) << ((r_[QCAPCTL] >> 4) & 7);   // CCPS
  const uint64_t t = cap_ps_ / (sys_ps() * div);
  return uint16_t(std::min<uint64_t>(t, 0xFFFF));
}

// ---------------------------------------------------------------- decoder
void Eqep::set_input(Input in, bool level) {
  in_[in] = level;
  const uint16_t dc = r_[QDECCTL];
  static const uint16_t pol[4] = {0x100, 0x80, 0x40, 0x20};   // QAP, QBP, QIP, QSP
  bool l[4];
  for (unsigned k = 0; k < 4; ++k) l[k] = in_[k] ^ bool(dc & pol[k]);
  if (dc & 0x400) std::swap(l[0], l[1]);   // SWAP (QA <-> QB)
  const bool oa = lv_[0], ob = lv_[1], oi = lv_[2];
  for (unsigned k = 0; k < 4; ++k) lv_[k] = l[k];
  if (!(r_[QEPCTL] & 0x8)) return;   // QPEN = 0: nothing counts [A-QEP3]
  if (l[2] != oi) index_edge(l[2]);
  const unsigned src = (dc >> 14) & 3;
  const bool xcr = dc & 0x800;
  if (src == 0) {   // quadrature: Gray order (A,B) 00 -> 10 -> 11 -> 01 counts up [A-QEP1]
    auto gi = [](bool a, bool b) { return a ? (b ? 2u : 1u) : (b ? 3u : 0u); };
    const unsigned o = gi(oa, ob), n = gi(l[0], l[1]);
    const unsigned d = (n - o) & 3;
    if (d == 0 || d == 2) return;   // no change / both changed (phase error, not modelled)
    if (xcr && l[0] == oa) return;  // 2x: QA edges only
    qclk(d == 1);
  } else if (l[0] != oa) {          // QA is the clock
    if (xcr && !l[0]) return;       // 1x: rising edges only
    const bool up = src == 1 ? l[1] : src == 2;   // direction-count: QB high = up [A-QEP1]
    qclk(up);
  }
}

void Eqep::qclk(bool up) {
  const uint32_t max = r32(QPOSMAX);
  if (up != last_dir_up_) flag(F_QDC);
  last_dir_up_ = up;
  r_[QEPSTS] = uint16_t((r_[QEPSTS] & ~S_QDF) | (up ? S_QDF : 0));
  if (up) {
    if (cnt_ >= max) { cnt_ = 0; flag(F_PCO); }
    else ++cnt_;
  } else {
    if (cnt_ == 0) { cnt_ = max; flag(F_PCU); }
    else --cnt_;
  }
  wd_ps_ = 0;
  if ((r_[QPOSCTL] & 0x1000) && cnt_ == r32(QPOSCMP)) flag(F_PCM);   // position compare
  // capture unit: unit position event every 2^UPPS counts
  if (r_[QCAPCTL] & 0x8000) {
    if (up != cap_dir_up_) r_[QEPSTS] |= S_CDEF;
    cap_dir_up_ = up;
    if (++up_cnt_ >= (1u << (r_[QCAPCTL] & 0xF))) {
      up_cnt_ = 0;
      const uint64_t div = uint64_t(1) << ((r_[QCAPCTL] >> 4) & 7);
      if (cap_ps_ / (sys_ps() * div) > 0xFFFF) r_[QEPSTS] |= S_COEF;
      r_[QCPRD] = qctmr();
      cap_ps_ = 0;
      r_[QEPSTS] |= S_UPEVNT;
    }
  }
}

void Eqep::index_edge(bool rising) {
  const uint16_t ctl = r_[QEPCTL];
  const unsigned iel = (ctl >> 4) & 3, iei = (ctl >> 8) & 3, pcrm = (ctl >> 12) & 3;
  // index event = rising edge of QEPI (after QIP) [A-QEP2]
  if (rising && !first_index_done_) {
    first_index_done_ = true;
    r_[QEPSTS] = uint16_t((r_[QEPSTS] & ~S_FIDF) | S_FIMF | (last_dir_up_ ? S_FIDF : 0));
  }
  if ((iel == 1 && rising) || (iel == 2 && !rising)) {   // index event latch
    set32(QPOSILAT, cnt_);
    r_[QEPSTS] = uint16_t((r_[QEPSTS] & ~S_QDLF) | (last_dir_up_ ? S_QDLF : 0));
    flag(F_IEL);
  }
  if ((iei == 2 && rising) || (iei == 3 && !rising)) cnt_ = r32(QPOSINIT);
  // PCRM 0: reset on every index event, 2: on the first one only; forward -> 0, reverse -> QPOSMAX
  if (rising && (pcrm == 0 || (pcrm == 2 && !first_reset_done_))) {
    first_reset_done_ = true;
    cnt_ = last_dir_up_ ? 0 : r32(QPOSMAX);
  }
}

void Eqep::unit_timeout() {
  if (!(r_[QEPCTL] & 0x4)) set32(QPOSLAT, cnt_);   // QCLM = 0: latch on unit time out
  r_[QCTMRLAT] = qctmr();
  r_[QCPRDLAT] = r_[QCPRD];
  if (((r_[QEPCTL] >> 12) & 3) == 3) cnt_ = 0;     // PCRM 3: reset on unit time out [A-QEP4]
  flag(F_UTO);
}

// ---------------------------------------------------------------- time
void Eqep::advance(uint64_t ps) {
  const uint64_t sp = sys_ps();
  if (r_[QCAPCTL] & 0x8000) cap_ps_ += ps;
  if (r_[QEPCTL] & 0x1) {   // WDE: QWDTMR at SYSCLK/64, time out at QWDPRD
    const uint64_t per = (uint64_t(r_[QWDPRD]) + 1) * kWdDiv * sp;
    wd_ps_ += ps;
    if (wd_ps_ >= per) {
      wd_ps_ %= per;
      flag(F_WTO);
    }
  }
  if (r_[QEPCTL] & 0x2) {   // UTE: QUTMR at SYSCLK, time out when QUTMR == QUPRD
    const uint64_t per = (uint64_t(r32(QUPRD)) + 1) * sp;
    ut_ps_ += ps;
    while (ut_ps_ >= per) {
      ut_ps_ -= per;
      unit_timeout();
    }
  }
}

uint64_t Eqep::ps_to_event() const {
  uint64_t m = ~uint64_t(0);
  const uint64_t sp = sys_ps();
  if (r_[QEPCTL] & 0x2) {
    const uint64_t per = (uint64_t(r32(QUPRD)) + 1) * sp;
    m = std::min(m, per > ut_ps_ ? per - ut_ps_ : 1);
  }
  if (r_[QEPCTL] & 0x1) {
    const uint64_t per = (uint64_t(r_[QWDPRD]) + 1) * kWdDiv * sp;
    m = std::min(m, per > wd_ps_ ? per - wd_ps_ : 1);
  }
  return m;
}

// ---------------------------------------------------------------- bus
uint16_t Eqep::read(uint32_t off, const BusCtx& c) {
  if (off >= r_.size()) return 0;
  switch (off) {
    case QPOSCNT:
      if ((r_[QEPCTL] & 0x4) && !c.debug) {   // QCLM = 1: latch on the CPU read of QPOSCNT
        set32(QPOSLAT, cnt_);
        r_[QCTMRLAT] = qctmr();
        r_[QCPRDLAT] = r_[QCPRD];
      }
      return uint16_t(cnt_);
    case QPOSCNT + 1: return uint16_t(cnt_ >> 16);
    case QUTMR: return uint16_t(ut_ps_ / sys_ps());
    case QUTMR + 1: return uint16_t((ut_ps_ / sys_ps()) >> 16);
    case QWDTMR: return uint16_t(wd_ps_ / (kWdDiv * sys_ps()));
    case QCTMR: return qctmr();
    case QCLR: case QFRC: return 0;
    default: return r_[off];
  }
}

void Eqep::write(uint32_t off, uint16_t v, const BusCtx& c) {
  if (off >= r_.size()) return;
  switch (off) {
    case QPOSCNT: cnt_ = (cnt_ & 0xFFFF0000u) | v; return;
    case QPOSCNT + 1: cnt_ = (cnt_ & 0xFFFFu) | (uint32_t(v) << 16); return;
    case QUTMR: case QUTMR + 1: {
      uint32_t t = uint32_t(ut_ps_ / sys_ps());
      t = off == QUTMR ? ((t & 0xFFFF0000u) | v) : ((t & 0xFFFFu) | (uint32_t(v) << 16));
      ut_ps_ = uint64_t(t) * sys_ps();
      return;
    }
    case QWDTMR: wd_ps_ = uint64_t(v) * kWdDiv * sys_ps(); return;
    case QCTMR: {
      const uint64_t div = uint64_t(1) << ((r_[QCAPCTL] >> 4) & 7);
      cap_ps_ = uint64_t(v) * sys_ps() * div;
      return;
    }
    case QEPCTL: {
      const bool was_en = r_[QEPCTL] & 0x8;
      r_[QEPCTL] = uint16_t(v & ~0x80u);
      if ((v & 0x80) && !c.debug) cnt_ = r32(QPOSINIT);   // SWI
      if (!(v & 0x8) && was_en) {   // QPEN = 0: internal state and status reset [A-QEP3]
        r_[QFLG] = 0;
        r_[QEPSTS] = 0;
        first_index_done_ = first_reset_done_ = false;
        ut_ps_ = wd_ps_ = cap_ps_ = 0;
        up_cnt_ = 0;
      }
      return;
    }
    case QPOSCMP: case QPOSCMP + 1:
      r_[off] = v;
      flag(F_PCR);   // compare value loaded (no shadow load timing) [A-QEP5]
      return;
    case QFLG: return;
    case QCLR: r_[QFLG] = uint16_t(r_[QFLG] & ~v); return;
    case QFRC: if (!c.debug) flag(uint16_t(v & 0x1FFE)); return;
    case QEPSTS: r_[QEPSTS] = uint16_t(r_[QEPSTS] & ~(v & (S_FIMF | S_CDEF | S_COEF | S_UPEVNT))); return;
    case QDECCTL:
      r_[QDECCTL] = v;
      set_input(Input::S, in_[3]);   // re-evaluate polarity/swap (no counting edge on QS)
      return;
    default: r_[off] = v; return;
  }
}

}  // namespace dt::soc::c2000
