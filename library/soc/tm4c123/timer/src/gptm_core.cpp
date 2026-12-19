// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/timer/gptm_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace dt::soc::tm4c123::timer {

namespace {
constexpr uint64_t kNone = std::numeric_limits<uint64_t>::max();
constexpr uint64_t kRtcDiv = 32768;  // 32.768 kHz -> 1 Hz [T-7]

uint64_t mask_bits(unsigned bits) { return bits >= 64 ? ~0ull : ((1ull << bits) - 1); }
uint64_t sat_add(uint64_t a, uint64_t b) { return a > kNone - b ? kNone : a + b; }
uint64_t sat_mul(uint64_t a, uint64_t b) { return (b != 0 && a > kNone / b) ? kNone : a * b; }
std::string hex(uint64_t v) { char b[24]; std::snprintf(b, sizeof b, "0x%llX", (unsigned long long)v); return b; }
const char* half_name(unsigned i) { return i ? "B" : "A"; }
}  // namespace

const char* mode_name(Mode m) {
  switch (m) {
    case Mode::Off: return "off";
    case Mode::OneShot: return "one_shot";
    case Mode::Periodic: return "periodic";
    case Mode::Rtc: return "rtc";
    case Mode::EdgeCount: return "edge_count";
    case Mode::EdgeTime: return "edge_time";
    case Mode::Pwm: return "pwm";
  }
  return "?";
}

Core::Core(const Config& cfg) : cfg_(cfg), pub_(kInstances[cfg.index < 12 ? cfg.index : 0].name) {
  if (cfg_.index > 11) cfg_.index = 0;
  sysclk_hz_ = cfg_.sysclk_hz;
  rtc_hz_ = cfg_.rtc_clk_hz;
  reset(0);
}

// ---------------------------------------------------------------------------------
void Core::reset(Ps now) {
  last_ = now;
  const uint32_t bmax = wide() ? 0xFFFFFFFFu : 0xFFFFu;  // [T-1]
  for (unsigned i = 0; i < 2; ++i) {
    Half& h = h_[i];
    h = Half{};
    h.ilr = h.match = h.match_eff = i == 0 ? 0xFFFFFFFFu : bmax;
    h.v = i == 0 ? (wide() ? ~0ull : 0xFFFFFFFFull) : bmax;
  }
  cfgr_ = ctl_ = imr_ = ris_ = 0;
  rtc_pd_ = 0;
  staged_reg_ = -1;
  update_irq();
  update_ccp(0);
  update_ccp(1);
}

void Core::set_sysclk_hz(double hz, Ps now) {
  sync_now(now);
  if (hz != sysclk_hz_) emit("clock_change", {{"sysclk_hz", std::to_string(hz)}}, dt::obs::Level::Debug);
  sysclk_hz_ = hz < 0 ? 0 : hz;
}
void Core::set_rtc_clk_hz(double hz, Ps now) { sync_now(now); rtc_hz_ = hz < 0 ? 0 : hz; }
void Core::set_clock_enabled(bool on, Ps now) { sync_now(now); clk_en_ = on; }
void Core::set_debug_halt(bool halted, Ps now) { sync_now(now); halted_ = halted; }

// ---------------------------------------------------------------------------------
// Mode decoding and counter geometry
Core::Geo Core::geo(unsigned i) const {
  Geo g;
  const Half& h = h_[i];
  const bool split = cfgr_ == CFG_SPLIT;
  const bool concat = cfgr_ == CFG_CONCAT || cfgr_ == CFG_RTC;
  if (!split && !concat) return g;              // reserved GPTMCFG value
  if (concat && i == 1) return g;               // B is part of A
  if (cfgr_ == CFG_RTC) g.mode = Mode::Rtc;
  else {
    const uint32_t m = h.mr & MR_MODE_MASK;
    if (m == 0) g.mode = Mode::Off;
    else if (split && (h.mr & MR_AMS)) g.mode = Mode::Pwm;   // TnAMS=1, TnCMR=0, TnMR=2 [TW]
    else if (m == MR_CAPTURE) g.mode = split ? ((h.mr & MR_CMR) ? Mode::EdgeTime : Mode::EdgeCount) : Mode::Off;
    else g.mode = m == MR_ONESHOT ? Mode::OneShot : Mode::Periodic;
  }
  if (concat) { g.cw = wide() ? 64 : 32; g.pw = 0; }
  else { g.cw = wide() ? 32 : 16; g.pw = wide() ? 16 : 8; }
  g.mask = mask_bits(g.cw + g.pw);
  g.down = g.mode == Mode::Pwm ? true : g.mode == Mode::Rtc ? false : !(h.mr & MR_CDIR);
  const uint64_t cm = mask_bits(g.cw), pm = mask_bits(g.pw);
  if (concat) {
    g.top = wide() ? (uint64_t(h_[1].ilr) << 32 | h_[0].ilr) : h_[0].ilr;
    const bool rtc = g.mode == Mode::Rtc;
    const uint64_t ml = rtc ? h_[0].match : h_[0].match_eff, mh = rtc ? h_[1].match : h_[1].match_eff;
    g.m = wide() ? (mh << 32 | ml) : ml;
  } else {
    g.true_ps = (g.mode == Mode::OneShot || g.mode == Mode::Periodic) && g.down;  // [T-2]
    if (g.true_ps) {
      g.top = h.ilr & cm;
      g.div = (h.pr & pm) + 1;
      g.m = h.match_eff & cm;
    } else {
      g.top = ((uint64_t(h.pr) & pm) << g.cw) | (h.ilr & cm);
      g.m = ((uint64_t(h.pmr_eff) & pm) << g.cw) | (h.match_eff & cm);
    }
  }
  g.m_valid = true;
  return g;
}

Mode Core::mode(unsigned half) const { return geo(half).mode; }
double Core::rate(unsigned i) const { return geo(i).mode == Mode::Rtc ? rtc_hz_ : sysclk_hz_; }

bool Core::counting(unsigned i) const {
  const Half& h = h_[i];
  if (!h.en || h.waiting || !clk_en_) return false;
  const Mode m = geo(i).mode;
  if (m == Mode::Off || m == Mode::EdgeCount) return false;
  if (halted_) {
    const bool stall = m == Mode::Rtc ? !(ctl_ & CTL_RTCEN) : (ctl_ & (CTL_TASTALL << (i * CTL_B_SHIFT))) != 0;
    if (stall) return false;
  }
  return rate(i) > 0;
}
bool Core::running(unsigned half) const { return h_[half].en && !h_[half].waiting && clk_en_; }

namespace {
struct Next { uint64_t to = kNone, m = kNone; };
}  // namespace

// ---------------------------------------------------------------------------------
// Value formatting (TnR / TnV / TnPV) [T-3]
uint32_t Core::fmt_value(unsigned i, const Geo& g, uint64_t v, uint64_t sub) const {
  if (cfgr_ != CFG_SPLIT) {
    if (i == 0) return static_cast<uint32_t>(v);
    return wide() ? static_cast<uint32_t>(v >> 32) : static_cast<uint32_t>((v >> 16) & 0xFFFF);
  }
  if (!wide()) {
    if (g.true_ps) return static_cast<uint32_t>(((sub & 0xFF) << 16) | (v & 0xFFFF));
    return static_cast<uint32_t>(v & 0xFFFFFF);
  }
  return static_cast<uint32_t>(v);
}
uint32_t Core::fmt_ps(unsigned i, const Geo& g, uint64_t v, uint64_t sub) const {
  (void)i;
  if (cfgr_ != CFG_SPLIT) return 0;
  if (g.true_ps) return static_cast<uint32_t>(sub);
  return static_cast<uint32_t>((v >> g.cw) & mask_bits(g.pw));
}

void Core::set_value(unsigned i, uint32_t val, bool high_word) {
  (void)high_word;
  if (cfgr_ != CFG_SPLIT) {
    Half& a = h_[0];
    if (wide()) {
      if (i == 0) a.v = (a.v & 0xFFFFFFFF00000000ull) | val;
      else a.v = (a.v & 0xFFFFFFFFull) | (uint64_t(val) << 32);
    } else if (i == 0) {
      a.v = val;
    }
    a.sub = 0;
    return;
  }
  const Geo g = geo(i);
  Half& h = h_[i];
  if (!wide()) {
    if (g.true_ps) { h.v = val & 0xFFFF; h.sub = std::min<uint64_t>((val >> 16) & 0xFF, g.div - 1); }
    else h.v = val & 0xFFFFFF;
  } else {
    if (g.true_ps) h.v = val;
    else h.v = (h.v & ~0xFFFFFFFFull) | val;
  }
}

// ---------------------------------------------------------------------------------
void Core::load_start(unsigned i, const Geo& g) {
  Half& h = h_[i];
  switch (g.mode) {
    case Mode::Rtc: h.v = 1; rtc_pd_ = 0; break;  // [T-6]
    case Mode::Pwm: h.v = g.top; h.sub = 0; break;
    case Mode::OneShot: case Mode::Periodic: case Mode::EdgeCount: case Mode::EdgeTime:
      if (g.down) { h.v = g.top; h.sub = g.div - 1; } else { h.v = 0; h.sub = 0; }
      break;
    case Mode::Off: break;
  }
}

void Core::start(unsigned i) {
  Half& h = h_[i];
  const Geo g = geo(i);
  h.en = true;
  h.latched = false;
  h.frac = 0;
  load_start(i, g);
  h.waiting = (h.mr & MR_WOT) && g.mode != Mode::Rtc && g.mode != Mode::Off;
  if (g.mode == Mode::Pwm) {
    h.out = !(g.m >= g.top) || (g.m > g.top && (h.mr & MR_PLO));  // [T-8]
  }
  emit("timer_start", {{"half", half_name(i)}, {"mode", mode_name(g.mode)}, {"down", g.down ? "1" : "0"},
                       {"top", hex(g.top)}, {"div", std::to_string(g.div)}, {"wait_trigger", h.waiting ? "1" : "0"}});
  update_ccp(i);
}

void Core::raise(uint32_t bits) {
  ris_ |= bits;
  update_irq();
  if (on_dma_req) {
    if (bits & INT_A_MASK) on_dma_req(0);
    if (bits & INT_B_MASK) on_dma_req(1);
  }
}

void Core::update_irq() {
  const uint32_t mis = ris_ & imr_;
  for (unsigned i = 0; i < 2; ++i) {
    const bool lvl = (mis & (i ? INT_B_MASK : INT_A_MASK)) != 0;
    if (lvl != irq_level_[i]) {
      irq_level_[i] = lvl;
      emit("irq_change", {{"half", half_name(i)}, {"level", lvl ? "1" : "0"}, {"mis", hex(mis)}});
      if (on_irq) on_irq(i, lvl);
    }
  }
}

bool Core::ccp_level(unsigned i) const {
  const Half& h = h_[i];
  if (!h.en || geo(i).mode != Mode::Pwm) return false;  // [T-8]
  const bool inv = (ctl_ & (CTL_TAPWML << (i * CTL_B_SHIFT))) != 0;
  return h.out != inv;
}
void Core::update_ccp(unsigned i) {
  const bool lvl = ccp_level(i);
  if (lvl == ccp_cache_[i]) return;
  ccp_cache_[i] = lvl;
  emit("ccp_out", {{"half", half_name(i)}, {"level", lvl ? "1" : "0"}}, dt::obs::Level::Trace);
  if (on_ccp_out) on_ccp_out(i, lvl);
}

// PWM edge -> capture event interrupt when TnPWMIE (event selected by TnEVENT) [T-8]
static bool event_selected(uint32_t ctl, unsigned i, bool rising) {
  const unsigned ev = (ctl >> (CTL_TAEVENT_SHIFT + i * CTL_B_SHIFT)) & 3;
  if (ev == EVENT_BOTH) return true;
  if (ev == EVENT_NEG) return !rising;
  return rising;  // POS (and reserved value 2) [T-4]
}

void Core::timeout(unsigned i, const Geo& g) {
  Half& h = h_[i];
  const HalfBits& b = kHalfBits[i];
  switch (g.mode) {
    case Mode::OneShot:
    case Mode::Periodic: {
      if (h.mr & MR_SNAPS) {  // [T-3]
        h.r_latch = fmt_value(i, g, h.v, h.sub);
        h.ps_latch = fmt_ps(i, g, h.v, h.sub);
        h.latched = true;
      }
      h.match_eff = h.match; h.pmr_eff = h.pmr;
      if (cfgr_ != CFG_SPLIT) h_[1].match_eff = h_[1].match;
      emit("timeout", {{"half", half_name(i)}}, dt::obs::Level::Debug);
      raise(b.to);
      if (ctl_ & (CTL_TAOTE << (i * CTL_B_SHIFT))) { if (on_adc_trigger) on_adc_trigger(i); }
      load_start(i, geo(i));
      if (g.mode == Mode::OneShot) {
        h.en = false;
        ctl_ &= ~(CTL_TAEN << (i * CTL_B_SHIFT));
      }
      // Daisy chain [T-9]: A -> B inside a split block; B (split) or A (concatenated) -> next block.
      if (cfgr_ == CFG_SPLIT && i == 0) {
        Half& hb = h_[1];
        if (hb.en && hb.waiting) { hb.waiting = false; hb.frac = 0; b_override_ = static_cast<int64_t>(remaining_); }
      } else if (on_daisy_out) {
        on_daisy_out();
      }
      break;
    }
    case Mode::EdgeTime:  // free running; time-out flag on wrap [T-5]
      raise(b.to);
      load_start(i, g);
      break;
    case Mode::Pwm: {
      h.match_eff = h.match; h.pmr_eff = h.pmr;
      const Geo g2 = geo(i);
      h.v = g2.top;
      const bool was = h.out;
      h.out = !(g2.m >= g2.top) || (g2.m > g2.top && (h.mr & MR_PLO));
      if (h.out != was && (h.mr & MR_PWMIE) && event_selected(ctl_, i, h.out)) raise(b.ce);
      update_ccp(i);
      break;
    }
    default: break;
  }
}

void Core::fire(unsigned i, const Geo& g) {  // match / PWM falling edge / RTC match
  Half& h = h_[i];
  const HalfBits& b = kHalfBits[i];
  switch (g.mode) {
    case Mode::OneShot: case Mode::Periodic:
      if (h.mr & MR_MIE) { emit("match", {{"half", half_name(i)}}, dt::obs::Level::Debug); raise(b.m); }
      break;
    case Mode::Pwm:
      if (h.out) {
        h.out = false;
        if ((h.mr & MR_PWMIE) && event_selected(ctl_, i, false)) raise(b.ce);
        update_ccp(i);
      }
      break;
    case Mode::Rtc:
      emit("rtc_match", {{"seconds", std::to_string(h.v)}});
      raise(INT_RTC);
      if ((ctl_ & CTL_TAOTE) && on_adc_trigger) on_adc_trigger(0);
      break;
    default: break;
  }
}

// ---------------------------------------------------------------------------------
// Time
static Next next_of(const Core::Geo& g, uint64_t v, uint64_t sub, uint32_t mr, uint64_t rtc_pd) {
  Next n;
  switch (g.mode) {
    case Mode::OneShot: case Mode::Periodic: case Mode::EdgeTime: case Mode::Pwm: {
      const bool want_m = g.mode == Mode::Pwm || ((mr & MR_MIE) && g.mode != Mode::EdgeTime);
      if (g.down) {
        n.to = sat_add(sat_mul(v, g.div), sub + 1);
        if (want_m && v > g.m) n.m = sat_add(sat_mul(v - g.m - 1, g.div), sub + 1);
      } else {
        n.to = v <= g.top ? g.top - v + 1 : sat_add(g.mask - v, 1);
        if (want_m && g.m > v && g.m <= g.top) n.m = g.m - v;
      }
      break;
    }
    case Mode::Rtc:
      if (g.m > v) n.m = sat_add(sat_mul(g.m - v - 1, kRtcDiv), kRtcDiv - rtc_pd);
      break;
    default: break;
  }
  return n;
}

static uint64_t period_of(const Core::Geo& g) {
  if (g.mode != Mode::Periodic && g.mode != Mode::EdgeTime && g.mode != Mode::Pwm) return kNone;
  return sat_mul(sat_add(g.top, 1), g.div);
}

void Core::sync_now(Ps now) {
  if (now < last_) now = last_;
  const double dt = to_s(now - last_);
  last_ = now;
  b_override_ = -1;
  for (unsigned i = 0; i < 2; ++i) {
    if (!counting(i)) continue;
    Half& h = h_[i];
    // B started by A's time-out inside this step only counts the cycles after it [T-9]
    const double cyc = (i == 1 && b_override_ >= 0) ? static_cast<double>(b_override_) : dt * rate(i) + h.frac;
    if (cyc < 0) { h.frac = cyc; continue; }
    uint64_t n = static_cast<uint64_t>(std::floor(cyc + 1e-6));
    h.frac = std::max(0.0, cyc - static_cast<double>(n));
    while (n > 0 && counting(i)) {
      const Geo g = geo(i);
      const Next nx = next_of(g, h.v, h.sub, h.mr, rtc_pd_);
      const uint64_t c = std::min(nx.to, nx.m);
      if (c > n) {
        // move without an event
        if (g.mode == Mode::Rtc) {
          const uint64_t t = rtc_pd_ + n;
          h.v = (h.v + t / kRtcDiv) & g.mask;
          rtc_pd_ = t % kRtcDiv;
        } else if (g.down) {
          const uint64_t pos = h.v * g.div + h.sub - n;
          h.v = pos / g.div; h.sub = pos % g.div;
        } else {
          h.v = (h.v + n) & g.mask;
        }
        n = 0;
        break;
      }
      n -= c;
      remaining_ = n;
      if (c == nx.to) {
        timeout(i, g);
        const Geo g2 = geo(i);
        const uint64_t p = period_of(g2);
        if (p != kNone && p > 0 && n >= 2 * p && g2.mode == g.mode && counting(i)) n -= (n / p - 1) * p;  // skip whole periods
      } else {
        if (g.mode == Mode::Rtc) {
          const uint64_t t = rtc_pd_ + c;
          h.v = (h.v + t / kRtcDiv) & g.mask;
          rtc_pd_ = t % kRtcDiv;
        } else if (g.down) {
          const uint64_t pos = h.v * g.div + h.sub - c;
          h.v = pos / g.div; h.sub = pos % g.div;
        } else {
          h.v = (h.v + c) & g.mask;
        }
        fire(i, g);
      }
    }
    remaining_ = 0;
  }
}

void Core::advance(Ps now) { sync_now(now); }

Ps Core::next_deadline() const {
  Ps best = kNever;
  for (unsigned i = 0; i < 2; ++i) {
    if (!counting(i)) continue;
    const Geo g = geo(i);
    const Half& h = h_[i];
    const Next nx = next_of(g, h.v, h.sub, h.mr, rtc_pd_);
    const uint64_t c = std::min(nx.to, nx.m);
    if (c == kNone) continue;
    const long double need = static_cast<long double>(c) - h.frac;
    Ps t = last_;
    if (need > 0) {
      const long double ps = std::ceil(need / rate(i) * 1e12L - 1e-3L);
      if (ps >= static_cast<long double>(kNever - last_)) continue;
      t = last_ + static_cast<Ps>(ps);
    }
    best = std::min(best, t);
  }
  return best;
}

// ---------------------------------------------------------------------------------
// Pins and chains
void Core::ccp_input(unsigned half, bool level, Ps now) {
  if (half > 1) return;
  sync_now(now);
  Half& h = h_[half];
  if (level == h.in) return;
  h.in = level;
  edge(half, level, now);
}

void Core::edge(unsigned i, bool rising, Ps now) {
  (void)now;
  Half& h = h_[i];
  const Geo g = geo(i);
  if (!h.en || h.waiting || !clk_en_) return;
  if (g.mode != Mode::EdgeCount && g.mode != Mode::EdgeTime) return;
  if (!event_selected(ctl_, i, rising)) return;
  const HalfBits& b = kHalfBits[i];
  if (g.mode == Mode::EdgeTime) {
    h.r_latch = fmt_value(i, g, h.v, h.sub);
    h.ps_latch = fmt_ps(i, g, h.v, h.sub);
    h.latched = true;
    emit("capture", {{"half", half_name(i)}, {"value", hex(h.r_latch)}}, dt::obs::Level::Debug);
    raise(b.ce);
    return;
  }
  // Edge count [T-5]
  if (g.down) {
    h.v = h.v == 0 ? g.top : h.v - 1;
    if (h.v == g.m) {
      emit("count_match", {{"half", half_name(i)}}, dt::obs::Level::Debug);
      raise(b.cm);
      h.v = g.top;
      h.en = false;
      ctl_ &= ~(CTL_TAEN << (i * CTL_B_SHIFT));
    }
  } else {
    h.v = (h.v + 1) & g.mask;
    if (h.v == g.m) {
      emit("count_match", {{"half", half_name(i)}}, dt::obs::Level::Debug);
      raise(b.cm);
      h.v = 0;
    }
  }
}

void Core::daisy_trigger(Ps now) {
  sync_now(now);
  Half& a = h_[0];
  if (a.en && a.waiting) {
    a.waiting = false;
    a.frac = 0;
    emit("trigger", {{"half", "A"}}, dt::obs::Level::Debug);
  }
}

void Core::sync_event(unsigned ab, Ps now) {
  sync_now(now);
  for (unsigned i = 0; i < 2; ++i) {
    if (!(ab & (1u << i))) continue;
    if (i == 1 && cfgr_ != CFG_SPLIT) continue;
    const Geo g = geo(i);
    switch (g.mode) {  // a time-out without interrupt [T-13]
      case Mode::OneShot: case Mode::Periodic: case Mode::EdgeCount: case Mode::EdgeTime:
        load_start(i, g);
        break;
      case Mode::Pwm:
        h_[i].v = g.top;  // output level unchanged
        break;
      default: break;
    }
    emit("sync", {{"half", half_name(i)}, {"mode", mode_name(g.mode)}});
  }
}

// ---------------------------------------------------------------------------------
// Registers
bool Core::has_register(uint32_t off) const {
  switch (off) {
    case reg::CFG: case reg::TAMR: case reg::TBMR: case reg::CTL: case reg::IMR: case reg::RIS:
    case reg::MIS: case reg::ICR: case reg::TAILR: case reg::TBILR: case reg::TAMATCHR: case reg::TBMATCHR:
    case reg::TAPR: case reg::TBPR: case reg::TAPMR: case reg::TBPMR: case reg::TAR: case reg::TBR:
    case reg::TAV: case reg::TBV: case reg::RTCPD: case reg::TAPS: case reg::TBPS: case reg::TAPV:
    case reg::TBPV: case reg::PP:
      return true;
    case reg::SYNC:
      return cfg_.index == 0;  // GPTM0 only [TW]
    default:
      return false;
  }
}

uint32_t Core::read(uint32_t off, Ps now) {
  sync_now(now);
  return peek(off);
}

uint32_t Core::peek(uint32_t off) const {
  const bool split = cfgr_ == CFG_SPLIT;
  const uint32_t lim = (split && !wide()) ? 0xFFFFu : 0xFFFFFFFFu;
  const uint32_t pmask = wide() ? 0xFFFFu : 0xFFu;
  auto val = [&](unsigned i) -> uint32_t {
    const unsigned src = split ? i : 0;
    const Geo g = geo(src);
    return fmt_value(i, g, h_[src].v, h_[src].sub);
  };
  switch (off) {
    case reg::CFG: return cfgr_;
    case reg::TAMR: return h_[0].mr;
    case reg::TBMR: return h_[1].mr;
    case reg::CTL: {
      uint32_t c = ctl_ & ~(CTL_TAEN | (CTL_TAEN << CTL_B_SHIFT));
      if (h_[0].en) c |= CTL_TAEN;
      if (h_[1].en) c |= CTL_TAEN << CTL_B_SHIFT;
      return c;
    }
    case reg::SYNC: return 0;  // [T-13]
    case reg::IMR: return imr_;
    case reg::RIS: return ris_;
    case reg::MIS: return ris_ & imr_;
    case reg::ICR: return 0;
    case reg::TAILR: return h_[0].ilr & lim;
    case reg::TBILR: return (!split && !wide()) ? (h_[0].ilr >> 16) : h_[1].ilr;
    case reg::TAMATCHR: return h_[0].match & lim;
    case reg::TBMATCHR: return (!split && !wide()) ? (h_[0].match >> 16) : h_[1].match;
    case reg::TAPR: return h_[0].pr & pmask;
    case reg::TBPR: return h_[1].pr & pmask;
    case reg::TAPMR: return h_[0].pmr & pmask;
    case reg::TBPMR: return h_[1].pmr & pmask;
    case reg::TAR: return h_[0].latched ? h_[0].r_latch : val(0);
    case reg::TBR: return (split && h_[1].latched) ? h_[1].r_latch : val(1);
    case reg::TAV: return val(0);
    case reg::TBV: return val(1);
    case reg::RTCPD: return static_cast<uint32_t>(0x7FFF - rtc_pd_);  // [T-6]
    case reg::TAPS: return h_[0].ps_latch;
    case reg::TBPS: return h_[1].ps_latch;
    case reg::TAPV: return split ? fmt_ps(0, geo(0), h_[0].v, h_[0].sub) : 0;
    case reg::TBPV: return split ? fmt_ps(1, geo(1), h_[1].v, h_[1].sub) : 0;
    case reg::PP: return wide() ? 1 : 0;
    default: return 0;
  }
}

void Core::write(uint32_t off, uint32_t v, Ps now) {
  sync_now(now);
  emit("register_write", {{"offset", hex(off)}, {"value", hex(v)}}, dt::obs::Level::Trace);
  const bool split = cfgr_ == CFG_SPLIT;
  const bool wide_concat = wide() && !split;
  // 64-bit interlock: upper word staged until the matching lower word [T-10]
  if (staged_reg_ >= 0) {
    const bool pair = (staged_reg_ == int(reg::TBILR) && off == reg::TAILR) ||
                      (staged_reg_ == int(reg::TBMATCHR) && off == reg::TAMATCHR);
    if (!pair) {
      emit("write_update_error", {{"staged", hex(staged_reg_)}, {"offset", hex(off)}}, dt::obs::Level::Warn);
      if (staged_reg_ == int(reg::TBILR)) h_[1].ilr = staged_val_;
      else h_[1].match = h_[1].match_eff = staged_val_;
      staged_reg_ = -1;
      raise(INT_WUE);
    }
  }
  const uint32_t pmask = wide() ? 0xFFFFu : 0xFFu;
  const uint32_t lim = (split && !wide()) ? 0xFFFFu : 0xFFFFFFFFu;
  auto after_ilr = [&](unsigned i) {
    const Geo g = geo(i);
    Half& h = h_[i];
    if (g.mode == Mode::Rtc) { h.v = g.top & g.mask; return; }  // counter starts at the new value
    const bool down_mode = g.down && (g.mode == Mode::OneShot || g.mode == Mode::Periodic ||
                                      g.mode == Mode::EdgeTime || g.mode == Mode::Pwm);
    if (down_mode && !(h.mr & MR_ILD)) { h.v = g.top; h.sub = g.div - 1; }  // next cycle [T-2]
  };
  auto set_match = [&](unsigned i) {
    Half& h = h_[i];
    if (!(h.mr & MR_MRSU) || !h.en) { h.match_eff = h.match; h.pmr_eff = h.pmr; }
  };
  switch (off) {
    case reg::CFG:
      cfgr_ = v & CFG_MASK;
      emit("config", {{"cfg", hex(cfgr_)}});
      update_ccp(0); update_ccp(1);
      break;
    case reg::TAMR: case reg::TBMR: {
      const unsigned i = off == reg::TBMR;
      h_[i].mr = v & MR_WRITABLE;
      update_ccp(i);
      break;
    }
    case reg::CTL: {
      const uint32_t old = ctl_;
      ctl_ = v & CTL_WRITABLE;
      for (unsigned i = 0; i < 2; ++i) {
        const uint32_t en = CTL_TAEN << (i * CTL_B_SHIFT);
        const bool was = h_[i].en, now_en = (ctl_ & en) != 0;
        if (i == 1 && !split) { h_[1].en = false; continue; }  // TBEN unused when concatenated
        if (now_en && !was) start(i);
        else if (!now_en && was) { h_[i].en = false; h_[i].waiting = false; emit("timer_stop", {{"half", half_name(i)}}); }
        (void)old;
        update_ccp(i);
      }
      break;
    }
    case reg::SYNC:
      if (cfg_.index != 0) break;
      if (v & SYNC_WRITABLE) {
        emit("sync_write", {{"value", hex(v & SYNC_WRITABLE)}});
        if (on_sync) on_sync(v & SYNC_WRITABLE);
        sync_event((v >> sync_shift(0)) & 3, now);
      }
      break;
    case reg::IMR:
      imr_ = v & (wide() ? (INT_A_MASK | INT_B_MASK) : ((INT_A_MASK | INT_B_MASK) & ~INT_WUE));
      update_irq();
      break;
    case reg::ICR:
      ris_ &= ~v;
      update_irq();
      break;
    case reg::TAILR:
      if (wide_concat && staged_reg_ == int(reg::TBILR)) { h_[1].ilr = staged_val_; staged_reg_ = -1; }
      h_[0].ilr = v & lim;
      if (!split && !wide()) h_[1].ilr = v >> 16;  // upper half of a 32-bit value = TBILR
      after_ilr(0);
      break;
    case reg::TBILR:
      if (wide_concat) { staged_reg_ = int(reg::TBILR); staged_val_ = v; break; }
      if (!split && !wide()) { h_[0].ilr = (h_[0].ilr & 0xFFFF) | (v << 16); h_[1].ilr = v & 0xFFFF; after_ilr(0); break; }
      h_[1].ilr = v & lim;
      after_ilr(1);
      break;
    case reg::TAMATCHR:
      if (wide_concat && staged_reg_ == int(reg::TBMATCHR)) {
        h_[1].match = staged_val_; staged_reg_ = -1;
        if (!(h_[0].mr & MR_MRSU) || !h_[0].en) h_[1].match_eff = h_[1].match;
      }
      h_[0].match = v & lim;
      set_match(0);
      break;
    case reg::TBMATCHR:
      if (wide_concat) { staged_reg_ = int(reg::TBMATCHR); staged_val_ = v; break; }
      if (!split && !wide()) { h_[0].match = (h_[0].match & 0xFFFF) | (v << 16); set_match(0); break; }
      h_[1].match = v & lim;
      set_match(1);
      break;
    case reg::TAPR: h_[0].pr = v & pmask; break;
    case reg::TBPR: h_[1].pr = v & pmask; break;
    case reg::TAPMR: h_[0].pmr = v & pmask; set_match(0); break;
    case reg::TBPMR: h_[1].pmr = v & pmask; set_match(1); break;
    case reg::TAV: set_value(0, v, false); break;
    case reg::TBV: set_value(1, v, true); break;
    default:
      emit("read_only_write", {{"offset", hex(off)}, {"value", hex(v)}}, dt::obs::Level::Debug);
      break;
  }
}

}  // namespace dt::soc::tm4c123::timer
