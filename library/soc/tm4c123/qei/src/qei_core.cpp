// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/qei/qei_core.hpp"

#include <algorithm>
#include <cmath>

namespace dt::soc::tm4c123::qei {

Core::Core(const Config& cfg) : cfg_(cfg), hz_(cfg.sysclk_hz), pub_(cfg.index ? "qei1" : "qei0") { reset(0); }

void Core::emit(Ps t, const std::string& type, std::map<std::string, std::string> d, dt::obs::Level l) {
  if (pub_.enabled(l)) pub_.emit(to_s(t), type, std::move(d), l);
}

void Core::reset(Ps now) {
  last_ = now;
  ctl_ = stat_ = pos_ = maxpos_ = load_ = count_ = speed_ = inten_ = ris_ = 0;
  vel_start_ = now;
  prediv_ = 0;
  for (int k = 0; k < 3; ++k) { acc_[k] = raw_[k]; due_[k] = kNever; }
  logical(sa_, sb_, si_);
  update_irq(now);
}

void Core::set_sysclk_hz(double hz, Ps now) {
  advance(now);
  if (hz == hz_) return;
  // Keep the elapsed cycles of the running velocity period.
  if (vel_on() && hz > 0 && hz_ > 0) {
    const double cycles = static_cast<double>(now - vel_start_) * 1e-12 * hz_;
    vel_start_ = now - std::min<Ps>(now, to_ps(cycles / hz));
  }
  hz_ = hz;
}

Ps Core::vel_period_ps() const {
  if (hz_ <= 0) return kNever;
  return to_ps((static_cast<double>(load_) + 1.0) / hz_);  // LOAD+1 cycles (TivaWare: LOAD = period-1)
}

Ps Core::filter_delay_ps() const {
  if (hz_ <= 0) return 0;
  const unsigned fc = (ctl_ & CTL_FILTCNT_M) >> CTL_FILTCNT_S;
  return to_ps(3.0 * (fc + 2) / hz_);  // stable for 3 samples, one sample every FILTCNT+2 clocks [Q-8]
}

void Core::logical(bool& a, bool& b, bool& i) const {
  a = acc_[0] != static_cast<bool>(ctl_ & CTL_INVA);
  b = acc_[1] != static_cast<bool>(ctl_ & CTL_INVB);
  i = acc_[2] != static_cast<bool>(ctl_ & CTL_INVI);
  if (ctl_ & CTL_SWAP) std::swap(a, b);
}

// ---- time ----------------------------------------------------------------------------
Ps Core::next_deadline() const {
  Ps d = kNever;
  for (int k = 0; k < 3; ++k) d = std::min(d, due_[k]);
  if (vel_on() && (inten_ & INT_TIMER) && !(ris_ & INT_TIMER)) {
    const Ps p = vel_period_ps();
    if (p != kNever) d = std::min(d, vel_start_ + p);
  }
  return d;
}

void Core::expire_velocity(Ps t) {
  speed_ = count_;
  count_ = 0;
  ris_ |= INT_TIMER;
  vel_start_ = t;
  emit(t, "velocity", {{"speed", std::to_string(speed_)}, {"direction", backward() ? "backward" : "forward"}},
       dt::obs::Level::Debug);
}

void Core::advance(Ps now) {
  if (now < last_) now = last_;
  for (int guard = 0; guard < 1000000; ++guard) {
    Ps tf = kNever;
    for (int k = 0; k < 3; ++k) tf = std::min(tf, due_[k]);
    Ps tv = kNever;
    const Ps p = vel_on() ? vel_period_ps() : kNever;
    if (p != kNever && p > 0) tv = vel_start_ + p;
    const Ps t = std::min(tf, tv);
    if (t > now) break;
    if (tv <= tf) {
      expire_velocity(tv);
      // Long quiet gap: the following periods all measure zero pulses.
      if (now > vel_start_ + 2 * p) {
        const Ps k = (now - vel_start_) / p - 1;
        if (tf > vel_start_ + k * p) { vel_start_ += k * p; speed_ = 0; }
      }
    } else {
      for (int k = 0; k < 3; ++k)
        if (due_[k] == tf) { acc_[k] = raw_[k]; due_[k] = kNever; }
      accept(tf);
    }
    update_irq(t);
  }
  last_ = now;
}

// ---- decoder -------------------------------------------------------------------------
static inline int gray(bool a, bool b) { return a ? (b ? 2 : 1) : (b ? 3 : 0); }  // 00,10,11,01

void Core::set_direction(bool bwd, Ps t) {
  if (static_cast<bool>(stat_ & STAT_DIRECTION) == bwd) return;
  stat_ ^= STAT_DIRECTION;
  ris_ |= INT_DIR;
  emit(t, "direction_change", {{"direction", bwd ? "backward" : "forward"}}, dt::obs::Level::Debug);
}

void Core::step(bool forward, Ps t) {
  if (forward) pos_ = pos_ >= maxpos_ ? 0 : pos_ + 1;
  else pos_ = pos_ == 0 ? maxpos_ : pos_ - 1;          // wrap at both ends [Q-4]
  if (ctl_ & CTL_VELEN) {
    const uint32_t div = 1u << ((ctl_ & CTL_VELDIV_M) >> CTL_VELDIV_S);
    if (++prediv_ >= div) { prediv_ = 0; ++count_; }    // pulses counted whatever the direction [Q-5]
  }
  emit(t, "position", {{"pos", std::to_string(pos_)}}, dt::obs::Level::Trace);
}

void Core::accept(Ps t) {
  bool a, b, i;
  logical(a, b, i);
  const bool da = a != sa_, db = b != sb_;
  if (enabled()) {
    if (!(ctl_ & CTL_SIGMODE)) {
      if (da && db) {   // both phases changed at once: phase error, no count [Q-6]
        ris_ |= INT_ERROR;
        stat_ |= STAT_ERROR;
        emit(t, "phase_error", {{"pos", std::to_string(pos_)}}, dt::obs::Level::Warn);
      } else if (da || db) {
        const int delta = (gray(a, b) - gray(sa_, sb_) + 4) % 4;
        const bool fwd = delta == 1;                    // PhA leads PhB = forward
        set_direction(!fwd, t);
        if (da || (ctl_ & CTL_CAPMODE)) step(fwd, t);   // CAPMODE 0: PhA edges only (x2), 1: both (x4)
      }
    } else {
      // Clock/direction: PhA = clock, PhB = direction (1 = backward) [Q-3]
      if (db) set_direction(b, t);
      if (da && (a || (ctl_ & CTL_CAPMODE))) { set_direction(b, t); step(!b, t); }
    }
    if (i && !si_) {
      ris_ |= INT_INDEX;
      if (ctl_ & CTL_RESMODE) pos_ = 0;                 // reset on index [Q-7]
      emit(t, "index", {{"pos", std::to_string(pos_)}}, dt::obs::Level::Debug);
    }
  }
  sa_ = a; sb_ = b; si_ = i;
}

void Core::set_inputs(bool pha, bool phb, bool idx, Ps now) {
  advance(now);
  const bool in[3] = {pha, phb, idx};
  bool immediate = false;
  for (int k = 0; k < 3; ++k) {
    if (in[k] == raw_[k]) continue;
    raw_[k] = in[k];
    if (ctl_ & CTL_FILTEN) {
      due_[k] = now + filter_delay_ps();                 // restarts on every change (glitch filter)
      if (raw_[k] == acc_[k]) due_[k] = kNever;          // glitch ended before the decision
    } else {
      acc_[k] = in[k];
      due_[k] = kNever;
      immediate = true;
    }
  }
  if (immediate) accept(now);
  update_irq(now);
}

// ---- registers ------------------------------------------------------------------------
bool Core::has_register(uint32_t off) const { return !(off & 3u) && off <= ISC; }

uint32_t Core::peek(uint32_t off) const {
  switch (off) {
    case CTL: return ctl_;
    case STAT: return stat_;
    case POS: return pos_;
    case MAXPOS: return maxpos_;
    case LOAD: return load_;
    case TIME: {
      // Counts up from 0 to LOAD (board log 2026-12-25: 1 -> 4064 in 50 us at 80 MHz) [Q-13]
      if (!vel_on() || hz_ <= 0) return 0;
      const uint64_t e = static_cast<uint64_t>(std::floor(static_cast<double>(last_ - vel_start_) * 1e-12 * hz_ + 1e-9));
      return e >= load_ ? load_ : static_cast<uint32_t>(e);
    }
    case COUNT: return count_;
    case SPEED: return speed_;
    case INTEN: return inten_;
    case RIS: return ris_;
    case ISC: return ris_ & inten_;
    default: return 0;
  }
}

uint32_t Core::read(uint32_t off, Ps now) {
  advance(now);
  return peek(off);
}

void Core::write(uint32_t off, uint32_t v, Ps now) {
  advance(now);
  switch (off) {
    case CTL: {
      const bool vel_before = vel_on(), en_before = enabled();
      ctl_ = v & CTL_MASK;
      if (enabled() && !en_before && pos_ != 0) {  // ENABLE 0 -> 1 clears POS (board log 2026-12-26) [Q-14]
        emit(now, "position_cleared", {{"pos", std::to_string(pos_)},
                                       {"hint", "write QEIPOS after setting ENABLE"}});
        pos_ = 0;
      }
      logical(sa_, sb_, si_);   // inversion/swap change: no edge is counted [Q-9]
      if (!(ctl_ & CTL_FILTEN))
        for (int k = 0; k < 3; ++k) { acc_[k] = raw_[k]; due_[k] = kNever; }
      logical(sa_, sb_, si_);
      if (vel_on() && !vel_before) { vel_start_ = now; count_ = 0; prediv_ = 0; }
      emit(now, "config", {{"ctl", std::to_string(ctl_)}}, dt::obs::Level::Debug);
      break;
    }
    case POS: pos_ = v; break;
    case MAXPOS: maxpos_ = v; break;
    case LOAD: load_ = v; break;              // used from the next timer reload [Q-10]
    case INTEN: inten_ = v & INT_MASK; break;
    case ISC:
      ris_ &= ~(v & INT_MASK);
      if (v & INT_ERROR) stat_ &= ~STAT_ERROR;  // [Q-6]
      break;
    default: break;  // STAT, TIME, COUNT, SPEED, RIS read-only
  }
  update_irq(now);
}

void Core::update_irq(Ps t) {
  const bool lvl = (ris_ & inten_) != 0;
  if (lvl == irq_) return;
  irq_ = lvl;
  if (on_irq) on_irq(lvl);
  emit(t, "irq_change", {{"level", lvl ? "1" : "0"}}, dt::obs::Level::Debug);
}

}  // namespace dt::soc::tm4c123::qei
