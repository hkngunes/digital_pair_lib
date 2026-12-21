// SPDX-License-Identifier: Apache-2.0
// C2000 ePWM (type 4). Offsets and bits: C2000Ware hw_epwm.h, epwm.h (f2837xd, f2838x).
// Time is kept in TBCLK periods: advance() jumps from one counter "event value" (0, TBPRD,
// CMPA-D, the end of a dead-band delay) to the next and handles each of them in step().
#include "dt/soc/c2000/epwm.hpp"

#include <algorithm>
#include <cmath>

namespace dt::soc::c2000 {

namespace {
// register offsets (hw_epwm.h)
constexpr uint32_t TBCTL = 0x00, TBCTL2 = 0x01, SYNCINSEL = 0x03, TBCTR = 0x04, TBSTS = 0x05,
                   SYNCOUTEN = 0x06, CMPCTL = 0x08, CMPCTL2 = 0x09, DBCTL = 0x0C, AQCTL = 0x10,
                   AQCTLA = 0x40, AQCTLB = 0x42, AQSFRC = 0x47, AQCSFRC = 0x49, DBRED = 0x51,
                   DBFED = 0x53, TBPHS = 0x61, TBPRD = 0x63, CMPA = 0x6B, CMPB = 0x6D, CMPC = 0x6F,
                   CMPD = 0x71, TZSEL = 0x80, TZDCSEL = 0x82, TZCTL = 0x84, TZEINT = 0x8D,
                   TZFLG = 0x93, TZCBCFLG = 0x94, TZOSTFLG = 0x95, TZCLR = 0x97, TZCBCCLR = 0x98,
                   TZOSTCLR = 0x99, TZFRC = 0x9B, ETSEL = 0xA4, ETPS = 0xA6, ETFLG = 0xA8,
                   ETCLR = 0xAA, ETFRC = 0xAC, ETINTPS = 0xAE, ETSOCPS = 0xB0, DCTRIPSEL = 0xC0,
                   DCACTL = 0xC3, DCAHTRIPSEL = 0xD2;
constexpr uint32_t kCmpOff[4] = {CMPA, CMPB, CMPC, CMPD};
constexpr uint32_t kNever = ~uint32_t(0);
// EALLOW protected: HRPWM (0x20-0x2F), trip zone (0x80-0x9F), digital compare (0xC0-0xDF) [A-PWM9]
bool eallow_reg(uint32_t o) { return (o >= 0x20 && o <= 0x2F) || (o >= 0x80 && o <= 0x9F) || (o >= 0xC0 && o <= 0xDF); }
}  // namespace

Epwm::Epwm(unsigned index, bool f2838x) : index_(index), f2838x_(f2838x) { reset(); }

void Epwm::reset() {
  r_.fill(0);
  r_[TBCTL] = 0x0083;     // CTRMODE = 3 (freeze), HSPCLKDIV = 1 (/2) [A-PWM1]
  r_[TBSTS] = 0x0001;     // CTRDIR = up
  if (f2838x_) r_[SYNCINSEL] = 0x0001;   // EPWM1SYNCOUT [A-PWM6]
  ctr_ = 0;
  up_ = true;
  acc_ps_ = 0;
  prd_act_ = prd_sh_ = 0;
  cmp_act_.fill(0);
  cmp_sh_.fill(0);
  prd_pending_ = false;
  cmp_pending_.fill(false);
  aqa_sh_ = aqb_sh_ = 0;
  aqa_pending_ = aqb_pending_ = false;
  aq_.fill(false);
  red_ = fed_ = false;
  red_wait_ = fed_wait_ = 0;
  int_cnt_ = soca_cnt_ = socb_cnt_ = 0;
  ost_ = cbc_ = false;
  for (bool& d : dcevt_) d = false;
  syncin_pending_ = false;
  update_tbclk();
  // inputs (tz_, tripin_) are levels outside the module: they stay
  const auto old = out_;
  out_ = {PinDrive::Low, PinDrive::Low};
  for (unsigned ch = 0; ch < 2; ++ch)
    if (old[ch] != out_[ch] && on_output) on_output(ch, out_[ch]);
}

void Epwm::set_epwmclk_hz(double hz) {
  epwmclk_hz_ = hz;
  update_tbclk();
}

void Epwm::update_tbclk() {
  const unsigned hsp = (r_[TBCTL] >> 7) & 7, clk = (r_[TBCTL] >> 10) & 7;
  const double div = (hsp ? 2.0 * hsp : 1.0) * double(1u << clk);
  tb_ps_ = epwmclk_hz_ > 0 ? uint64_t(std::llround(double(kPsPerS) * div / epwmclk_hz_)) : 0;
  if (tb_ps_ && acc_ps_ >= tb_ps_) acc_ps_ %= tb_ps_;
}

// ---------------------------------------------------------------- time base
uint32_t Epwm::dist_to(uint16_t v) const {
  const uint32_t c = ctr_, P = prd_act_;
  switch (mode()) {
    case 0:   // up: c+1 .. P, 0, 1 ..
      if (v > P && v <= c) return kNever;
      if (c > P) return v > c ? v - c : (0x10000u - c) + v;   // above the period: wraps at 0xFFFF
      return v > c ? v - c : (P - c) + 1 + v;
    case 1:   // down: c-1 .. 0, P, P-1 ..
      if (v < c) return c - v;
      if (v > P) return kNever;
      return c + 1 + (P - v);
    case 2: {  // up-down: 0 .. P .. 0
      if (P == 0) return v == 0 ? 1 : kNever;
      if (c > P) return v < c ? c - v : kNever;
      if (v > P) return kNever;
      bool up = up_;
      if (c >= P) up = false;
      if (c == 0) up = true;
      if (up) return v > c ? v - c : (P - c) + (P - v);
      return v < c ? c - v : c + v;
    }
    default: return kNever;
  }
}

uint32_t Epwm::ticks_to_event() const {
  uint32_t d = std::min(dist_to(0), dist_to(prd_act_));
  for (unsigned i = 0; i < 4; ++i) d = std::min(d, dist_to(cmp_act_[i]));
  if (red_wait_) d = std::min(d, red_wait_);
  if (fed_wait_) d = std::min(d, fed_wait_);
  return d;
}

uint64_t Epwm::ps_to_event() const {
  if (!running()) return ~uint64_t(0);
  const uint32_t t = ticks_to_event();
  if (t == kNever) return ~uint64_t(0);
  const uint64_t ps = uint64_t(t) * tb_ps_;
  return ps > acc_ps_ ? ps - acc_ps_ : 1;
}

void Epwm::advance(uint64_t ps) {
  if (!running()) return;
  acc_ps_ += ps;
  uint64_t n = acc_ps_ / tb_ps_;
  acc_ps_ %= tb_ps_;
  while (n) {
    const uint32_t d = ticks_to_event();
    if (d == kNever || d > n) { move(uint32_t(std::min<uint64_t>(n, 0xFFFFFFFFu))); break; }
    move(d - 1);
    step();
    n -= d;
  }
}

void Epwm::move(uint32_t k) {
  if (!k) return;
  switch (mode()) {
    case 0: ctr_ = uint16_t(ctr_ + k); break;
    case 1: ctr_ = uint16_t(ctr_ - k); break;
    case 2:
      if (prd_act_ == 0) break;
      if (ctr_ > prd_act_ || !up_) ctr_ = uint16_t(ctr_ - k);
      else ctr_ = uint16_t(ctr_ + k);
      break;
    default: return;
  }
  if (red_wait_) red_wait_ -= std::min(red_wait_, k);
  if (fed_wait_) fed_wait_ -= std::min(fed_wait_, k);
}

void Epwm::step() {
  bool arrived_up = true;
  switch (mode()) {
    case 0:
      ctr_ = ctr_ == prd_act_ ? 0 : uint16_t(ctr_ + 1);
      up_ = true;
      break;
    case 1:
      ctr_ = ctr_ == 0 ? prd_act_ : uint16_t(ctr_ - 1);
      up_ = false;
      arrived_up = false;
      break;
    case 2:
      if (prd_act_ == 0) { ctr_ = 0; arrived_up = up_; break; }
      if (ctr_ > prd_act_ || (up_ && ctr_ >= prd_act_)) up_ = false;
      arrived_up = up_;
      if (up_) {
        ++ctr_;
        if (ctr_ >= prd_act_) up_ = false;
      } else {
        --ctr_;
        if (ctr_ == 0) up_ = true;
      }
      break;
    default: return;
  }
  r_[TBSTS] = uint16_t((r_[TBSTS] & ~1u) | (up_ ? 1 : 0));
  if (ctr_ == 0xFFFF) r_[TBSTS] |= 4;   // CTRMAX
  // dead-band delays (one TBCLK passed)
  bool db_edge = false;
  if (red_wait_ && --red_wait_ == 0) { red_ = true; db_edge = true; }
  if (fed_wait_ && --fed_wait_ == 0) { fed_ = false; db_edge = true; }
  unsigned ev = 0;
  if (ctr_ == 0) ev |= kZro;
  if (ctr_ == prd_act_) ev |= kPrd;
  static const unsigned up_ev[4] = {kCau, kCbu, kCcu, kCdu}, dn_ev[4] = {kCad, kCbd, kCcd, kCdd};
  for (unsigned i = 0; i < 4; ++i)
    if (ctr_ == cmp_act_[i]) ev |= arrived_up ? up_ev[i] : dn_ev[i];
  if (ev) count_events(ev);
  else if (db_edge) update_outputs();
}

void Epwm::count_events(unsigned ev) {
  aq(0, ev);
  aq(1, ev);
  update_outputs();
  et(ev);
  sync_out_from(ev, false);
  // EPWMSYNCPER: CTR = PRD (HRPCTL.PWMSYNCSEL = 0) or CTR = 0 (1) [A-CMP5]
  if (on_pwmsync && (ev & ((r_[0x2D] & 2) ? kZro : kPrd))) on_pwmsync();
  // cycle-by-cycle trip clear point (TZCLR.CBCPULSE: 0 zero, 1 period, 2 both) [A-PWM7]
  const unsigned cbcp = (r_[TZCLR] >> 14) & 3;
  if (((ev & kZro) && cbcp != 1) || ((ev & kPrd) && cbcp >= 1)) eval_trips(true);
  shadow_loads(ev & kZro, ev & kPrd);
}

void Epwm::shadow_loads(bool zero, bool prd) {
  auto when = [&](unsigned m) { return (m == 0 && zero) || (m == 1 && prd) || (m == 2 && (zero || prd)); };
  // TBPRD: shadow loads at CTR = 0 (TBCTL2.PRDLDSYNC 0 or 1) [A-PWM2]
  if (prd_pending_ && zero && ((r_[TBCTL2] >> 14) & 3) != 2) { prd_act_ = prd_sh_; prd_pending_ = false; }
  const unsigned lm[4] = {unsigned(r_[CMPCTL] & 3), unsigned((r_[CMPCTL] >> 2) & 3),
                          unsigned(r_[CMPCTL2] & 3), unsigned((r_[CMPCTL2] >> 2) & 3)};
  for (unsigned i = 0; i < 4; ++i) {
    if (cmp_pending_[i] && when(lm[i])) {
      cmp_act_[i] = cmp_sh_[i];
      cmp_pending_[i] = false;
      if (i == 0) r_[CMPCTL] &= ~0x100u;   // SHDWAFULL
      if (i == 1) r_[CMPCTL] &= ~0x200u;   // SHDWBFULL
    }
  }
  if (aqa_pending_ && when(r_[AQCTL] & 3)) { r_[AQCTLA] = aqa_sh_; aqa_pending_ = false; }
  if (aqb_pending_ && when((r_[AQCTL] >> 2) & 3)) { r_[AQCTLB] = aqb_sh_; aqb_pending_ = false; }
}

// ---------------------------------------------------------------- action qualifier
void Epwm::aq(unsigned ch, unsigned ev) {
  const uint16_t ctl = r_[ch ? AQCTLB : AQCTLA];
  // event -> AQCTLx field (ZRO 1:0, PRD 3:2, CAU 5:4, CAD 7:6, CBU 9:8, CBD 11:10)
  auto act = [&](unsigned e) -> unsigned {
    switch (e) {
      case kZro: return ctl & 3;
      case kPrd: return (ctl >> 2) & 3;
      case kCau: return (ctl >> 4) & 3;
      case kCad: return (ctl >> 6) & 3;
      case kCbu: return (ctl >> 8) & 3;
      case kCbd: return (ctl >> 10) & 3;
      default: return 0;
    }
  };
  // TI's priority (highest first): up: PRD, CBU, CAU, ZRO; down: ZRO, CBD, CAD, PRD;
  // up-down incrementing: CBU, CAU, ZRO, CBD, CAD; decrementing: CBD, CAD, PRD, CBU, CAU [A-PWM3]
  static const unsigned p_up[] = {kPrd, kCbu, kCau, kZro, 0};
  static const unsigned p_dn[] = {kZro, kCbd, kCad, kPrd, 0};
  static const unsigned p_ud_inc[] = {kCbu, kCau, kZro, kCbd, kCad, 0};
  static const unsigned p_ud_dec[] = {kCbd, kCad, kPrd, kCbu, kCau, 0};
  const unsigned* p = p_up;
  if (mode() == 1) p = p_dn;
  if (mode() == 2) p = (ctr_ == prd_act_ || (!up_ && ctr_ != 0)) ? p_ud_dec : p_ud_inc;
  for (; *p; ++p) {
    if (!(ev & *p)) continue;
    const unsigned a = act(*p);
    if (!a) continue;
    aq_[ch] = a == 1 ? false : a == 2 ? true : !aq_[ch];
    return;
  }
}

// ---------------------------------------------------------------- outputs
void Epwm::update_outputs() {
  // continuous software force (AQCSFRC: 1 low, 2 high)
  bool a = aq_[0], b = aq_[1];
  const unsigned csa = r_[AQCSFRC] & 3, csb = (r_[AQCSFRC] >> 2) & 3;
  if (csa == 1) a = false;
  if (csa == 2) a = true;
  if (csb == 1) b = false;
  if (csb == 2) b = true;
  // dead band (DBCTL: OUT_MODE bit1 RED on A path, bit0 FED on B path; POLSEL bit2 RED, bit3
  // FED inverted; IN_MODE bit4 RED input B, bit5 FED input B; OUTSWAP bit13 A, bit12 B)
  const uint16_t db = r_[DBCTL];
  const bool half = db & 0x8000;
  auto delay = [&](uint16_t v) { uint32_t n = v & 0x3FFF; return half ? (n + 1) / 2 : n; };   // [A-PWM4]
  const bool red_in = (db & 0x10) ? b : a, fed_in = (db & 0x20) ? b : a;
  if (red_in && !red_ && !red_wait_) {
    const uint32_t d = delay(r_[DBRED]);
    if (d) red_wait_ = d; else red_ = true;
  } else if (!red_in) { red_ = false; red_wait_ = 0; }
  if (!fed_in && fed_ && !fed_wait_) {
    const uint32_t d = delay(r_[DBFED]);
    if (d) fed_wait_ = d; else fed_ = false;
  } else if (fed_in) { fed_ = true; fed_wait_ = 0; }
  const bool redp = red_ ^ bool(db & 0x4), fedp = fed_ ^ bool(db & 0x8);
  const bool a_db = (db & 0x2) ? redp : a, b_db = (db & 0x1) ? fedp : b;
  const bool a_out = (db & 0x2000) ? b_db : a_db, b_out = (db & 0x1000) ? a_db : b_db;
  // trip zone actions (TZCTL: 0 Hi-Z, 1 high, 2 low, 3 no action); TZ (OST/CBC) first, then
  // DCxEVT1, DCxEVT2 [A-PWM8]
  const uint16_t tzc = r_[TZCTL];
  auto pick = [&](bool lv, unsigned tz_act, unsigned e1_act, bool e1, unsigned e2_act, bool e2) {
    unsigned act = 3;
    if ((ost_ || cbc_) && tz_act != 3) act = tz_act;
    else if (e1 && e1_act != 3) act = e1_act;
    else if (e2 && e2_act != 3) act = e2_act;
    switch (act) {
      case 0: return PinDrive::HiZ;
      case 1: return PinDrive::High;
      case 2: return PinDrive::Low;
      default: return lv ? PinDrive::High : PinDrive::Low;
    }
  };
  const PinDrive na = pick(a_out, tzc & 3, (tzc >> 4) & 3, dcevt_[0], (tzc >> 6) & 3, dcevt_[1]);
  const PinDrive nb = pick(b_out, (tzc >> 2) & 3, (tzc >> 8) & 3, dcevt_[2], (tzc >> 10) & 3, dcevt_[3]);
  const PinDrive n[2] = {na, nb};
  for (unsigned ch = 0; ch < 2; ++ch) {
    if (out_[ch] == n[ch]) continue;
    out_[ch] = n[ch];
    if (on_output) on_output(ch, n[ch]);
  }
}

// ---------------------------------------------------------------- event trigger
bool Epwm::et_match(unsigned sel, bool cmp2, unsigned ev, bool dc) const {
  switch (sel) {
    case 0: return dc;
    case 1: return ev & kZro;
    case 2: return ev & kPrd;
    case 3: return ev & (kZro | kPrd);
    case 4: return ev & (cmp2 ? kCcu : kCau);
    case 5: return ev & (cmp2 ? kCcd : kCad);
    case 6: return ev & (cmp2 ? kCdu : kCbu);
    case 7: return ev & (cmp2 ? kCdd : kCbd);
    default: return false;
  }
}

void Epwm::et(unsigned ev) {
  const uint16_t sel = r_[ETSEL];
  const bool dca = ev & 0x10000, dcb = ev & 0x20000;   // DCAEVT1/DCBEVT1 SOC (internal bits)
  ev &= 0xFFFF;
  if ((sel & 0x8) && !dca && !dcb && et_match(sel & 7, sel & 0x40, ev, false)) {
    const unsigned prd = (r_[ETPS] & 0x10) ? (r_[ETINTPS] & 0xF) : (r_[ETPS] & 3);
    if (prd) {
      if (int_cnt_ < prd) ++int_cnt_;
      if (int_cnt_ >= prd && !(r_[ETFLG] & 1)) {   // no new INT while ETFLG.INT is set
        int_cnt_ = 0;
        r_[ETFLG] |= 1;
        if (on_int) on_int();
      }
    }
  }
  auto soc = [&](unsigned which, bool en, unsigned s, bool cmp2, bool dc, unsigned prd, unsigned& cnt) {
    if (!en || !et_match(s, cmp2, ev, dc) || !prd) return;
    if (++cnt < prd) return;
    cnt = 0;
    r_[ETFLG] |= uint16_t(4u << which);   // SOCA bit2, SOCB bit3 (pulses go on while set) [A-PWM5]
    if (on_soc) on_soc(which);
  };
  const bool ps4 = r_[ETPS] & 0x20;
  soc(0, sel & 0x800, (sel >> 8) & 7, sel & 0x10, dca, ps4 ? (r_[ETSOCPS] & 0xF) : ((r_[ETPS] >> 8) & 3), soca_cnt_);
  soc(1, sel & 0x8000, (sel >> 12) & 7, sel & 0x20, dcb, ps4 ? ((r_[ETSOCPS] >> 8) & 0xF) : ((r_[ETPS] >> 12) & 3), socb_cnt_);
}

// ---------------------------------------------------------------- sync
void Epwm::sync_out_from(unsigned ev, bool sw) {
  bool out = false;
  if (f2838x_) {
    const uint16_t en = r_[SYNCOUTEN];
    out = (sw && (en & 1)) || ((en & 2) && (ev & kZro)) || ((en & 4) && (ev & (kCbu | kCbd))) ||
          ((en & 8) && (ev & (kCcu | kCcd))) || ((en & 0x10) && (ev & (kCdu | kCdd)));
  } else {
    const unsigned s = (r_[TBCTL] >> 4) & 3;
    if (s == 1) out = ev & kZro;
    else if (s == 2) out = ev & (kCbu | kCbd);
    else if (s == 3) {
      const unsigned x = (r_[TBCTL2] >> 12) & 3;
      out = (x == 1 && (ev & (kCcu | kCcd))) || (x == 2 && (ev & (kCdu | kCdd)));
    }
  }
  if (out && on_sync_out) on_sync_out();
}

void Epwm::apply_sync() {
  r_[TBSTS] |= 2;   // SYNCI
  if (r_[TBCTL] & 0x4) {   // PHSEN: TBCTR = TBPHS at once [A-PWM6]
    ctr_ = r_[TBPHS];
    if (mode() == 2) up_ = r_[TBCTL] & 0x2000;   // PHSDIR
    r_[TBSTS] = uint16_t((r_[TBSTS] & ~1u) | (up_ ? 1 : 0));
  }
  if (prd_pending_ && ((r_[TBCTL2] >> 14) & 3) != 0) { prd_act_ = prd_sh_; prd_pending_ = false; }
}

void Epwm::sync_in() {
  apply_sync();
  // F2837xD: SYNCOSEL = 0 passes EPWMxSYNCI on to EPWMxSYNCO
  if (!f2838x_ && ((r_[TBCTL] >> 4) & 3) == 0 && on_sync_out) on_sync_out();
}

void Epwm::software_sync() {
  apply_sync();
  if (f2838x_) sync_out_from(0, true);
  else if (((r_[TBCTL] >> 4) & 3) == 0 && on_sync_out) on_sync_out();
}

// ---------------------------------------------------------------- trip zone
bool Epwm::dc_level(unsigned which) const {
  const unsigned sel = (r_[DCTRIPSEL] >> (4 * which)) & 0xF;
  if (sel != 0xF) return tripin_[sel + 1];
  const uint16_t m = r_[DCAHTRIPSEL + which];   // combinational: OR of the selected TRIPINs
  for (unsigned k = 0; k < 15; ++k)
    if ((m >> k & 1) && tripin_[k + 1]) return true;
  return false;
}

bool Epwm::dc_event(unsigned i) const {
  const unsigned code = (r_[TZDCSEL] >> (3 * i)) & 7;
  const unsigned base = i < 2 ? 0 : 2;   // A events use DCAH/DCAL, B events DCBH/DCBL
  const bool h = dc_level(base), l = dc_level(base + 1);
  switch (code) {
    case 1: return !h;
    case 2: return h;
    case 3: return !l;
    case 4: return l;
    case 5: return l && !h;
    default: return false;
  }
}

void Epwm::tz_flag(uint16_t bits) {
  const uint16_t was = r_[TZFLG];
  r_[TZFLG] |= bits;
  if ((bits & r_[TZEINT] & 0x7E) && !(was & 1)) {
    r_[TZFLG] |= 1;
    if (on_tz_int) on_tz_int();
  }
}

void Epwm::eval_trips(bool cbc_pulse) {
  // digital compare events (levels), flags on the rising edge
  for (unsigned i = 0; i < 4; ++i) {
    const bool lv = dc_event(i);
    if (lv && !dcevt_[i]) {
      tz_flag(uint16_t(0x8u << i));
      if (i == 0 && (r_[DCACTL] & 0x4)) et(0x10000);   // DCAEVT1 SOC (EVT1SOCE)
      if (i == 2 && (r_[DCACTL + 1] & 0x4)) et(0x20000);
      if (f2838x_ && ((i == 0 && (r_[SYNCOUTEN] & 0x20)) || (i == 2 && (r_[SYNCOUTEN] & 0x40))) && on_sync_out)
        on_sync_out();
    }
    dcevt_[i] = lv;
  }
  const uint16_t sel = tzsel();
  // one-shot: TZ1-6 (TZSEL 13:8), DCAEVT1 (14), DCBEVT1 (15)
  uint16_t ost = 0;
  for (unsigned n = 1; n <= 6; ++n)
    if ((sel >> (7 + n) & 1) && tz_[n]) ost |= uint16_t(1u << (n - 1));
  if ((sel & 0x4000) && dcevt_[0]) ost |= 0x40;
  if ((sel & 0x8000) && dcevt_[2]) ost |= 0x80;
  if (ost) {
    r_[TZOSTFLG] |= ost;
    ost_ = true;
    tz_flag(0x4);
  }
  // cycle by cycle: TZ1-6 (TZSEL 5:0), DCAEVT2 (6), DCBEVT2 (7)
  uint16_t cbc = 0;
  for (unsigned n = 1; n <= 6; ++n)
    if ((sel >> (n - 1) & 1) && tz_[n]) cbc |= uint16_t(1u << (n - 1));
  if ((sel & 0x40) && dcevt_[1]) cbc |= 0x40;
  if ((sel & 0x80) && dcevt_[3]) cbc |= 0x80;
  if (cbc) {
    r_[TZCBCFLG] |= cbc;
    cbc_ = true;
    tz_flag(0x2);
  } else if (cbc_pulse) {
    cbc_ = false;   // no CBC source active at the clear point: the trip ends
  }
  update_outputs();
}

void Epwm::set_tz(unsigned n, bool active) {
  if (n < 1 || n > 6 || tz_[n] == active) return;
  tz_[n] = active;
  eval_trips();
}

void Epwm::set_tripin(unsigned n, bool level) {
  if (n < 1 || n > 15 || tripin_[n] == level) return;
  tripin_[n] = level;
  eval_trips();
}

// ---------------------------------------------------------------- bus
uint16_t Epwm::read(uint32_t off, const BusCtx&) {
  if (off >= r_.size()) return 0;
  switch (off) {
    case TBCTR: return ctr_;
    case ETPS: return uint16_t((r_[ETPS] & ~0xCCCCu & 0xFFFF) | (std::min(int_cnt_, 3u) << 2) |
                               (std::min(soca_cnt_, 3u) << 10) | (std::min(socb_cnt_, 3u) << 14));
    case ETINTPS: return uint16_t((r_[ETINTPS] & 0xFF0F) | (std::min(int_cnt_, 15u) << 4));
    case ETSOCPS: return uint16_t((r_[ETSOCPS] & 0x0F0F) | (std::min(soca_cnt_, 15u) << 4) | (std::min(socb_cnt_, 15u) << 12));
    case ETCLR: case ETFRC: case TZCBCCLR: case TZOSTCLR: case TZFRC: return 0;
    case TZCLR: return uint16_t(r_[TZCLR] & 0xC000);
    default: return r_[off];
  }
}

void Epwm::write(uint32_t off, uint16_t v, const BusCtx& c) {
  if (off >= r_.size()) return;
  if (eallow_reg(off) && !c.eallow && !c.debug) {
    if (on_protected_write) on_protected_write("EPWM" + std::to_string(index_) + " 0x" + std::to_string(off));
    return;
  }
  switch (off) {
    case TBCTL:
      r_[TBCTL] = uint16_t(v & ~0x40u);
      update_tbclk();
      if ((v & 0x40) && !c.debug) software_sync();   // SWFSYNC
      return;
    case TBCTR: ctr_ = v; return;
    case TBSTS: r_[TBSTS] = uint16_t(r_[TBSTS] & ~(v & 0x6)); return;   // SYNCI, CTRMAX: write 1 to clear
    case TBPRD:
      r_[TBPRD] = v;
      prd_sh_ = v;
      if (r_[TBCTL] & 0x8) { prd_act_ = v; prd_pending_ = false; }   // PRDLD = 1: immediate
      else prd_pending_ = true;
      return;
    case CMPA: case CMPB: case CMPC: case CMPD: {
      const unsigned i = off == CMPA ? 0 : off == CMPB ? 1 : off == CMPC ? 2 : 3;
      r_[off] = v;
      cmp_sh_[i] = v;
      const uint16_t ctl = i < 2 ? r_[CMPCTL] : r_[CMPCTL2];
      const bool immediate = ctl & (i % 2 ? 0x40 : 0x10);   // SHDWxMODE
      if (immediate) { cmp_act_[i] = v; cmp_pending_[i] = false; }
      else {
        cmp_pending_[i] = true;
        if (i < 2) r_[CMPCTL] |= uint16_t(0x100u << i);   // SHDWxFULL
      }
      return;
    }
    case CMPCTL: r_[CMPCTL] = uint16_t((v & ~0x300u) | (r_[CMPCTL] & 0x300u)); return;
    case AQCTLA: case AQCTLB: {
      const bool a = off == AQCTLA;
      if (r_[AQCTL] & (a ? 0x10 : 0x40)) {   // SHDWAQxMODE = 1: shadow
        (a ? aqa_sh_ : aqb_sh_) = v;
        (a ? aqa_pending_ : aqb_pending_) = true;
      } else {
        r_[off] = v;
      }
      return;
    }
    case AQSFRC:
      r_[AQSFRC] = uint16_t(v & ~0x24u);
      if (!c.debug) {
        auto force = [&](unsigned ch, unsigned act) {
          if (act == 1) aq_[ch] = false;
          else if (act == 2) aq_[ch] = true;
          else if (act == 3) aq_[ch] = !aq_[ch];
        };
        if (v & 0x4) force(0, v & 3);
        if (v & 0x20) force(1, (v >> 3) & 3);
        update_outputs();
      }
      return;
    case AQCSFRC:
      r_[AQCSFRC] = v;   // continuous force applied at once (RLDCSF shadow not modelled) [A-PWM10]
      update_outputs();
      return;
    case DBCTL: case DBRED: case DBFED: case TZCTL:
      r_[off] = v;
      update_outputs();
      return;
    case ETFLG: return;
    case ETCLR: {
      r_[ETFLG] = uint16_t(r_[ETFLG] & ~(v & 0xD));
      const unsigned prd = (r_[ETPS] & 0x10) ? (r_[ETINTPS] & 0xF) : (r_[ETPS] & 3);
      if ((v & 1) && prd && int_cnt_ >= prd && (r_[ETSEL] & 0x8)) {   // pending interrupt [A-PWM5]
        int_cnt_ = 0;
        r_[ETFLG] |= 1;
        if (on_int) on_int();
      }
      return;
    }
    case ETFRC:
      if (c.debug) return;
      if ((v & 1) && !(r_[ETFLG] & 1)) { r_[ETFLG] |= 1; if ((r_[ETSEL] & 0x8) && on_int) on_int(); }
      if (v & 4) { r_[ETFLG] |= 4; if ((r_[ETSEL] & 0x800) && on_soc) on_soc(0); }
      if (v & 8) { r_[ETFLG] |= 8; if ((r_[ETSEL] & 0x8000) && on_soc) on_soc(1); }
      return;
    case TZFLG: case TZCBCFLG: case TZOSTFLG: return;
    case TZCLR:
      r_[TZCLR] = uint16_t(v & 0xC000);
      r_[TZFLG] = uint16_t(r_[TZFLG] & ~(v & 0x7F));
      if (v & 0x4) ost_ = false;   // OST trip ends only by software [A-PWM7]
      eval_trips();
      return;
    case TZCBCCLR: r_[TZCBCFLG] = uint16_t(r_[TZCBCFLG] & ~v); return;
    case TZOSTCLR: r_[TZOSTFLG] = uint16_t(r_[TZOSTFLG] & ~v); return;
    case TZFRC:
      if (c.debug) return;
      if (v & 0x2) { cbc_ = true; tz_flag(0x2); }
      if (v & 0x4) { ost_ = true; tz_flag(0x4); }
      if (v & 0x78) tz_flag(uint16_t(v & 0x78));
      update_outputs();
      return;
    default:
      r_[off] = v;
      if (off == TZSEL || off == TZDCSEL || (off >= DCTRIPSEL && off <= 0xD5)) eval_trips();
      return;
  }
}

}  // namespace dt::soc::c2000
