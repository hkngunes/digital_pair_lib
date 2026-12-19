// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/pwm/pwm_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace dt::soc::tm4c123::pwm {

// =====================================================================================
// Generator
// =====================================================================================
uint64_t Generator::period_ticks() const {
  if (updown()) return load == 0 ? 1 : 2ull * load;
  return static_cast<uint64_t>(load) + 1;
}

uint32_t Generator::count_at(uint32_t p) const {
  if (!updown()) return p;
  const uint64_t P = period_ticks();
  const uint64_t q = p % P;
  return static_cast<uint32_t>(q <= load ? q : 2ull * load - q);
}

uint32_t Generator::pos_add(uint32_t p, uint64_t t) const {
  if (updown()) {
    const uint64_t P = period_ticks();
    return static_cast<uint32_t>((p % P + t % P) % P);
  }
  // Count-down: p, p-1, ..., 0, LOAD, LOAD-1, ...
  if (t <= p) return static_cast<uint32_t>(p - t);
  t -= static_cast<uint64_t>(p) + 1;
  t %= static_cast<uint64_t>(load) + 1;
  return static_cast<uint32_t>(load - t);
}

uint32_t Generator::mask_at(uint32_t p, bool arrived_up) const {
  const uint32_t v = count_at(p);
  uint32_t m = 0;
  if (v == 0) m |= EV_ZERO;
  if (v == load) m |= EV_LOAD;
  if (cmpa == v) m |= arrived_up ? EV_CMPAU : EV_CMPAD;
  if (cmpb == v) m |= arrived_up ? EV_CMPBU : EV_CMPBD;
  return m;
}

Generator::Next Generator::next_event() const {
  Next r;
  if (!updown()) {
    const uint64_t c = pos, L = load;
    uint64_t d = c > 0 ? c : L + 1;          // counter = 0
    d = std::min<uint64_t>(d, c + 1);        // counter = LOAD (after the reload)
    for (uint32_t x : {cmpa, cmpb}) {
      if (x > load) continue;                // never matches [P-4]
      d = std::min<uint64_t>(d, x < c ? c - x : c + 1 + (L - x));
    }
    r.d = d;
    r.pos = pos_add(pos, d);
    r.mask = mask_at(r.pos, false);
    return r;
  }
  const uint64_t P = period_ticks();
  const uint64_t q = pos % P;
  const uint64_t L = load;
  uint64_t d = P;
  auto consider = [&](uint64_t target) {
    uint64_t dist = (target % P + P - q) % P;
    if (dist == 0) dist = P;
    d = std::min(d, dist);
  };
  consider(0);
  consider(L);
  for (uint32_t x : {cmpa, cmpb}) {
    if (x > load) continue;
    consider(x);
    if (x > 0 && x < load) consider(2 * L - x);
  }
  r.d = d;
  r.pos = static_cast<uint32_t>((q + d) % P);
  const bool up = r.pos > 0 && r.pos <= load;  // arrived while counting up [P-5]
  r.mask = mask_at(r.pos, up);
  return r;
}

uint32_t Generator::period_events() const {
  Generator c = *this;
  uint64_t total = 0, P = period_ticks();
  uint32_t m = 0;
  for (int i = 0; i < 16 && total < P; ++i) {
    Next e = c.next_event();
    total += e.d;
    m |= e.mask;
    c.pos = e.pos;
  }
  return m;
}

static inline bool apply_code(bool s, uint32_t code) {
  switch (code & 3u) {
    case 1: return !s;
    case 2: return false;
    case 3: return true;
    default: return s;
  }
}

void Generator::actions(uint32_t mask) {
  static constexpr struct { uint32_t ev; uint32_t shift; } kOrder[] = {
      {EV_ZERO, ACT_ZERO_S}, {EV_LOAD, ACT_LOAD_S}, {EV_CMPAU, ACT_CMPAU_S},
      {EV_CMPAD, ACT_CMPAD_S}, {EV_CMPBU, ACT_CMPBU_S}, {EV_CMPBD, ACT_CMPBD_S}};
  for (const auto& o : kOrder) {
    if (!(mask & o.ev)) continue;
    raw_a = apply_code(raw_a, gena >> o.shift);
    raw_b = apply_code(raw_b, genb >> o.shift);
  }
}

void Generator::deadband(bool old_raw_a) {
  if (!db_on()) { out_a = raw_a; out_b = raw_b; return; }
  if (raw_a == old_raw_a) return;
  if (raw_a) {           // rising edge of pwmA: B' falls now, A' rises after DBRISE
    out_b = false; db_b = kNoTick;
    if (dbrise == 0) { out_a = true; db_a = kNoTick; } else { db_a = n + dbrise; }
  } else {               // falling edge of pwmA: A' falls now, B' rises after DBFALL
    out_a = false; db_a = kNoTick;
    if (dbfall == 0) { out_b = true; db_b = kNoTick; } else { db_b = n + dbfall; }
  }
}

void Generator::db_reset() {
  db_a = db_b = kNoTick;
  out_a = raw_a;
  out_b = db_on() ? !raw_a : raw_b;
}

bool Generator::any_pending() const {
  return p_load.valid || p_cmpa.valid || p_cmpb.valid || p_gena.valid || p_genb.valid || p_dbctl.valid ||
         p_dbrise.valid || p_dbfall.valid;
}

bool Generator::apply_pending(bool global) {
  bool ch = false;
  auto ap = [&](Pending& p, uint32_t& reg) {
    if (!p.valid || (p.global && !global)) return;
    reg = p.value;
    p.valid = false;
    ch = true;
  };
  ap(p_load, load); ap(p_cmpa, cmpa); ap(p_cmpb, cmpb); ap(p_gena, gena); ap(p_genb, genb);
  ap(p_dbctl, dbctl); ap(p_dbrise, dbrise); ap(p_dbfall, dbfall);
  return ch;
}

// =====================================================================================
// Core
// =====================================================================================
Core::Core(const Config& cfg) : cfg_(cfg), hz_(cfg.pwm_clk_hz), tick_ps_(0), pub_(cfg.index ? "pwm1" : "pwm0") {
  tick_ps_ = hz_ > 0 ? 1e12 / hz_ : 0.0;
  reset(0);
}

std::string Core::output_name(unsigned out) const {
  return "M" + std::to_string(cfg_.index) + "PWM" + std::to_string(out);
}

void Core::emit(Ps t, const std::string& type, std::map<std::string, std::string> d, dt::obs::Level l) {
  if (pub_.enabled(l)) pub_.emit(to_s(t), type, std::move(d), l);
}

void Core::reset(Ps now) {
  last_ = now;
  globalsync_ = enable_ = enable_written_ = invert_ = fault_ = inten_ = 0;
  ris_fault_ = faultval_ = enupd_ = en_pend_mask_ = en_pend_global_ = 0;
  dcmp_ = 0;
  for (unsigned g = 0; g < kGenerators; ++g) {
    gens_[g] = Generator{};
    fstate_[g] = FaultState{};
    anchor_t_[g] = now;
    anchor_n_[g] = 0;
  }
  update_faults(now);
  update_pins(now);
  update_irqs(now);
  summaries_dirty_ = true;
  update_summaries(now);
}

void Core::set_pwm_clk_hz(double hz, Ps now) {
  advance(now);
  if (hz == hz_) return;
  hz_ = hz;
  tick_ps_ = hz_ > 0 ? 1e12 / hz_ : 0.0;
  for (unsigned g = 0; g < kGenerators; ++g) anchor(g, now);
  emit(now, "clock_change", {{"pwm_clk_hz", std::to_string(hz)}}, dt::obs::Level::Debug);
  summaries_dirty_ = true;
  update_summaries(now);
}

// ---- time --------------------------------------------------------------------------
Ps Core::tick_time(unsigned g, uint64_t n) const {
  const double dt = static_cast<double>(n - anchor_n_[g]) * tick_ps_;
  return anchor_t_[g] + static_cast<Ps>(std::llround(dt));
}

uint64_t Core::ticks_elapsed(unsigned g, Ps now) const {
  if (!running(g) || tick_ps_ <= 0 || now <= anchor_t_[g]) return 0;
  const uint64_t total = static_cast<uint64_t>(std::floor(static_cast<double>(now - anchor_t_[g]) / tick_ps_ + 1e-9));
  const uint64_t done = gens_[g].n - anchor_n_[g];
  return total > done ? total - done : 0;
}

void Core::anchor(unsigned g, Ps now) {
  anchor_t_[g] = now;
  anchor_n_[g] = gens_[g].n;
}

void Core::advance(Ps now) {
  if (now < last_) now = last_;
  // Minimum-fault-period timers that end before 'now'.
  for (;;) {
    Ps tf = kNever;
    for (unsigned g = 0; g < kGenerators; ++g) {
      const auto& f = fstate_[g];
      if (f.active && !f.cond && f.hold_until > last_ && f.hold_until <= now) tf = std::min(tf, f.hold_until);
    }
    if (tf == kNever) break;
    for (unsigned g = 0; g < kGenerators; ++g) advance_gen(g, tf);
    last_ = tf;
    update_faults(tf);
  }
  for (unsigned g = 0; g < kGenerators; ++g) advance_gen(g, now);
  last_ = now;
  if (summaries_dirty_) update_summaries(now);
}

void Core::advance_gen(unsigned g, Ps until) {
  Generator& G = gens_[g];
  if (!running(g)) return;
  for (int guard = 0; guard < 1000000; ++guard) {
    const Generator::Next ev = G.next_event();
    const uint64_t n_ev = G.n + ev.d;
    const uint64_t n_db = std::min(G.db_a, G.db_b);
    const uint64_t n_next = std::min(n_ev, n_db);
    const Ps t = tick_time(g, n_next);
    if (t > until) return;
    // Fast-forward whole periods when nothing can change and nothing is lost [MODEL].
    const uint64_t P = G.period_ticks();
    const double per_ps = static_cast<double>(P) * tick_ps_;
    if (per_ps > 0 && static_cast<double>(until - t) > 4.0 * per_ps && !G.any_pending() &&
        !((globalsync_ >> g) & 1u) && !(en_pend_mask_ & (3u << (2 * g))) && G.n >= G.n_change + 2 * P) {
      const uint32_t pe = G.period_events();
      if (((G.inten >> XINTEN_TR_S) & pe) == 0) {
        uint64_t k = static_cast<uint64_t>(static_cast<double>(until - t) / per_ps);
        k = k >= 2 ? ((k - 2) & ~1ull) : 0;
        if (k >= 2) {
          G.n += k * P;
          if (G.db_a != Generator::kNoTick) G.db_a += k * P;
          if (G.db_b != Generator::kNoTick) G.db_b += k * P;
          G.ris |= pe;
          update_irqs(t);
          continue;
        }
      }
    }
    if (n_db <= n_ev) {
      G.pos = G.pos_add(G.pos, n_db - G.n);
      G.n = n_db;
      process_db(g, t);
    } else {
      G.pos = ev.pos;
      G.n = n_ev;
      process_event(g, ev, t);
    }
  }
}

void Core::process_db(unsigned g, Ps t) {
  Generator& G = gens_[g];
  if (G.db_a == G.n) { G.out_a = true; G.db_a = Generator::kNoTick; }
  if (G.db_b == G.n) { G.out_b = true; G.db_b = Generator::kNoTick; }
  update_pins(t);
}

void Core::process_event(unsigned g, const Generator::Next& ev, Ps t) {
  Generator& G = gens_[g];
  uint32_t mask = ev.mask;
  if (mask & EV_ZERO) {
    const bool glob = (globalsync_ >> g) & 1u;
    const uint32_t old_db = G.dbctl;
    const bool ch = G.apply_pending(glob);
    apply_enable_pending(g, glob);
    if (glob) {
      globalsync_ &= ~(1u << g);
      emit(t, "global_sync_done", {{"generator", std::to_string(g)}}, dt::obs::Level::Debug);
    }
    if (ch) {
      G.n_change = G.n;
      summaries_dirty_ = true;
      if ((old_db ^ G.dbctl) & 1u) G.db_reset();
      if (G.pos >= G.period_ticks()) G.pos = 0;
      mask = G.mask_at(G.pos, false);
    }
  }
  G.ris |= mask;
  if (((G.inten >> XINTEN_TR_S) & mask) != 0) {
    if (on_trigger) on_trigger(g, t);
    emit(t, "adc_trigger", {{"generator", std::to_string(g)}}, dt::obs::Level::Debug);
  }
  const bool old_a = G.raw_a;
  G.actions(mask);
  G.deadband(old_a);
  update_pins(t);
  update_irqs(t);
  if (summaries_dirty_) update_summaries(t);
}

bool Core::interesting(unsigned g, uint32_t mask) const {
  const Generator& G = gens_[g];
  if ((G.inten >> XINTEN_TR_S) & mask) return true;
  if (G.inten & mask & ~G.ris & EV_MASK) return true;
  if ((mask & EV_ZERO) && (G.any_pending() || ((globalsync_ >> g) & 1u) || (en_pend_mask_ & (3u << (2 * g)))))
    return true;
  if (cfg_.edge_outputs) {
    static constexpr struct { uint32_t ev; uint32_t shift; } kF[] = {
        {EV_ZERO, ACT_ZERO_S}, {EV_LOAD, ACT_LOAD_S}, {EV_CMPAU, ACT_CMPAU_S},
        {EV_CMPAD, ACT_CMPAD_S}, {EV_CMPBU, ACT_CMPBU_S}, {EV_CMPBD, ACT_CMPBD_S}};
    for (const auto& f : kF)
      if ((mask & f.ev) && (((G.gena >> f.shift) & 3u) || (!G.db_on() && ((G.genb >> f.shift) & 3u)))) return true;
  }
  return false;
}

Ps Core::next_deadline() const {
  Ps best = kNever;
  for (unsigned g = 0; g < kGenerators; ++g) {
    const auto& f = fstate_[g];
    if (f.active && !f.cond && f.hold_until > last_) best = std::min(best, f.hold_until);
  }
  for (unsigned g = 0; g < kGenerators; ++g) {
    if (!running(g)) continue;
    const Generator& G = gens_[g];
    if (cfg_.edge_outputs) {
      const uint64_t n_db = std::min(G.db_a, G.db_b);
      if (n_db != Generator::kNoTick) best = std::min(best, tick_time(g, n_db));
    }
    Generator c = G;
    const uint64_t limit = 2 * G.period_ticks() + 1;
    uint64_t walked = 0;
    for (int i = 0; i < 32 && walked <= limit; ++i) {
      const Generator::Next ev = c.next_event();
      walked += ev.d;
      c.pos = ev.pos;
      if (interesting(g, ev.mask)) {
        best = std::min(best, tick_time(g, G.n + walked));
        break;
      }
    }
  }
  return best;
}

// ---- registers ---------------------------------------------------------------------
bool Core::has_register(uint32_t off) const {
  if (off & 3u) return false;
  switch (off) {
    case CTL: case SYNC: case ENABLE: case INVERT: case FAULT: case INTEN: case RIS: case ISC:
    case STATUS: case FAULTVAL: case ENUPD: case PP:
      return true;
    default: break;
  }
  if (off >= GEN_BASE && off < GEN_BASE + kGenerators * GEN_STRIDE) return true;
  if (off >= EXT_BASE && off < EXT_BASE + kGenerators * EXT_STRIDE) return ((off - EXT_BASE) % EXT_STRIDE) <= X_FLTSTAT1;
  return false;
}

uint32_t Core::read_gen(unsigned g, uint32_t reg, bool) const {
  const Generator& G = gens_[g];
  auto pv = [](const Generator::Pending& p, uint32_t a) { return p.valid ? p.value : a; };  // [P-3]
  switch (reg) {
    case X_CTL: return G.ctl;
    case X_INTEN: return G.inten;
    case X_RIS: return G.ris;
    case X_ISC: return G.ris & G.inten & EV_MASK;
    case X_LOAD: return pv(G.p_load, G.load);
    case X_COUNT: return G.count_at(G.pos_add(G.pos, ticks_elapsed(g, last_)));
    case X_CMPA: return pv(G.p_cmpa, G.cmpa);
    case X_CMPB: return pv(G.p_cmpb, G.cmpb);
    case X_GENA: return pv(G.p_gena, G.gena);
    case X_GENB: return pv(G.p_genb, G.genb);
    case X_DBCTL: return pv(G.p_dbctl, G.dbctl);
    case X_DBRISE: return pv(G.p_dbrise, G.dbrise);
    case X_DBFALL: return pv(G.p_dbfall, G.dbfall);
    case X_FLTSRC0: return G.fltsrc0;
    case X_FLTSRC1: return G.fltsrc1;
    case X_MINFLTPER: return G.minfltper;
    default: return 0;
  }
}

uint32_t Core::peek(uint32_t off) const {
  if (off >= GEN_BASE && off < GEN_BASE + kGenerators * GEN_STRIDE)
    return read_gen((off - GEN_BASE) / GEN_STRIDE, (off - GEN_BASE) % GEN_STRIDE, false);
  if (off >= EXT_BASE && off < EXT_BASE + kGenerators * EXT_STRIDE) {
    const unsigned g = (off - EXT_BASE) / EXT_STRIDE;
    const Generator& G = gens_[g];
    const bool latch = G.ctl & XCTL_LATCH;
    switch ((off - EXT_BASE) % EXT_STRIDE) {
      case X_FLTSEN: return G.fltsen;
      case X_FLTSTAT0: return latch ? G.fltstat0 : sensed_faults(g);
      case X_FLTSTAT1: return latch ? G.fltstat1 : (dcmp_ & 0xFFu);
      default: return 0;
    }
  }
  switch (off) {
    case CTL: return globalsync_;
    case SYNC: return 0;
    case ENABLE: return enable_written_;
    case INVERT: return invert_;
    case FAULT: return fault_;
    case INTEN: return inten_;
    case RIS: case ISC: {
      uint32_t r = ris_fault_;
      for (unsigned g = 0; g < kGenerators; ++g)
        if (gens_[g].ris & gens_[g].inten & EV_MASK) r |= 1u << g;
      return off == RIS ? r : (r & inten_);
    }
    case STATUS: {
      uint32_t s = 0;
      for (unsigned g = 0; g < kGenerators; ++g) if (fstate_[g].active) s |= 1u << g;
      return s;
    }
    case FAULTVAL: return faultval_;
    case ENUPD: return enupd_;
    case PP: return RESET_PP;
    default: return 0;
  }
}

uint32_t Core::read(uint32_t off, Ps now) {
  advance(now);
  return peek(off);
}

void Core::write_buffered(unsigned g, Generator::Pending& p, uint32_t& active, uint32_t v, unsigned mode, Ps now) {
  Generator& G = gens_[g];
  if (!G.enabled() || mode == UPD_IMMEDIATE || mode == 1) {  // [P-2]: disabled generator -> immediate
    active = v;
    p.valid = false;
    G.n_change = G.n;
    summaries_dirty_ = true;
    (void)now;
  } else {
    p.valid = true;
    p.global = mode == UPD_GLOBAL;
    p.value = v;
  }
}

void Core::write_gen(unsigned g, uint32_t reg, uint32_t v, Ps now) {
  Generator& G = gens_[g];
  switch (reg) {
    case X_CTL: {
      const uint32_t old = G.ctl;
      const uint32_t c = G.count();
      G.ctl = v & XCTL_MASK;
      if ((old ^ G.ctl) & XCTL_MODE) G.pos = std::min<uint32_t>(c, G.load);  // count kept, counting up
      if (!(old & XCTL_ENABLE) && (G.ctl & XCTL_ENABLE)) {
        anchor(g, now);
        emit(now, "generator_enable", {{"generator", std::to_string(g)}, {"mode", G.updown() ? "up_down" : "down"}});
      }
      if ((old & XCTL_ENABLE) && !(G.ctl & XCTL_ENABLE)) {
        // Disabled: counter stops; buffered values take effect now [P-2].
        G.apply_pending(true);
        apply_enable_pending(g, true);
        globalsync_ &= ~(1u << g);
        G.db_reset();
        emit(now, "generator_disable", {{"generator", std::to_string(g)}});
      }
      G.n_change = G.n;
      summaries_dirty_ = true;
      update_faults(now);
      break;
    }
    case X_INTEN: G.inten = v & XINTEN_MASK; update_irqs(now); break;
    case X_ISC: G.ris &= ~(v & EV_MASK); update_irqs(now); break;
    case X_LOAD: write_buffered(g, G.p_load, G.load, v & 0xFFFFu, (G.ctl & XCTL_LOADUPD) ? UPD_GLOBAL : UPD_LOCAL, now); break;
    case X_CMPA: write_buffered(g, G.p_cmpa, G.cmpa, v & 0xFFFFu, (G.ctl & XCTL_CMPAUPD) ? UPD_GLOBAL : UPD_LOCAL, now); break;
    case X_CMPB: write_buffered(g, G.p_cmpb, G.cmpb, v & 0xFFFFu, (G.ctl & XCTL_CMPBUPD) ? UPD_GLOBAL : UPD_LOCAL, now); break;
    case X_GENA: write_buffered(g, G.p_gena, G.gena, v & GEN_MASK, (G.ctl >> XCTL_GENAUPD_S) & 3u, now); break;
    case X_GENB: write_buffered(g, G.p_genb, G.genb, v & GEN_MASK, (G.ctl >> XCTL_GENBUPD_S) & 3u, now); break;
    case X_DBCTL: {
      const uint32_t old = G.dbctl;
      write_buffered(g, G.p_dbctl, G.dbctl, v & 1u, (G.ctl >> XCTL_DBCTLUPD_S) & 3u, now);
      if ((old ^ G.dbctl) & 1u) { G.db_reset(); update_pins(now); }
      break;
    }
    case X_DBRISE: write_buffered(g, G.p_dbrise, G.dbrise, v & DB_DELAY_MASK, (G.ctl >> XCTL_DBRISEUPD_S) & 3u, now); break;
    case X_DBFALL: write_buffered(g, G.p_dbfall, G.dbfall, v & DB_DELAY_MASK, (G.ctl >> XCTL_DBFALLUPD_S) & 3u, now); break;
    case X_FLTSRC0: G.fltsrc0 = v & 3u; update_faults(now); break;
    case X_FLTSRC1: G.fltsrc1 = v & 0xFFu; update_faults(now); break;
    case X_MINFLTPER: G.minfltper = v & 0xFFFFu; break;
    default: break;  // RIS, COUNT read-only
  }
}

void Core::apply_enable_pending(unsigned g, bool global) {
  for (unsigned k = 0; k < 2; ++k) {
    const uint32_t b = 1u << (2 * g + k);
    if (!(en_pend_mask_ & b)) continue;
    if ((en_pend_global_ & b) && !global) continue;
    enable_ = (enable_ & ~b) | (enable_written_ & b);
    en_pend_mask_ &= ~b;
    en_pend_global_ &= ~b;
    summaries_dirty_ = true;
  }
}

void Core::write(uint32_t off, uint32_t v, Ps now) {
  advance(now);
  if (off >= GEN_BASE && off < GEN_BASE + kGenerators * GEN_STRIDE) {
    const unsigned g = (off - GEN_BASE) / GEN_STRIDE;
    write_gen(g, (off - GEN_BASE) % GEN_STRIDE, v, now);
    emit(now, "register_write", {{"offset", std::to_string(off)}, {"value", std::to_string(v)}}, dt::obs::Level::Trace);
  } else if (off >= EXT_BASE && off < EXT_BASE + kGenerators * EXT_STRIDE) {
    const unsigned g = (off - EXT_BASE) / EXT_STRIDE;
    Generator& G = gens_[g];
    switch ((off - EXT_BASE) % EXT_STRIDE) {
      case X_FLTSEN: G.fltsen = v & 3u; break;
      case X_FLTSTAT0: G.fltstat0 &= ~(v & 3u); break;    // write 1 to clear (latched mode)
      case X_FLTSTAT1: G.fltstat1 &= ~(v & 0xFFu); break;
      default: break;
    }
    update_faults(now);
  } else {
    switch (off) {
      case CTL:
        for (unsigned g = 0; g < kGenerators; ++g) {
          if (!((v >> g) & 1u)) continue;
          if (gens_[g].enabled()) {
            globalsync_ |= 1u << g;
          } else {
            gens_[g].apply_pending(true);  // nothing to wait for
            apply_enable_pending(g, true);
          }
        }
        break;
      case SYNC:
        for (unsigned g = 0; g < kGenerators; ++g) {
          if (!((v >> g) & 1u)) continue;
          gens_[g].pos = 0;   // counter reset; no event at this instant [P-6]
          gens_[g].n_change = gens_[g].n;
          anchor(g, now);
        }
        emit(now, "counter_sync", {{"mask", std::to_string(v & 0xFu)}}, dt::obs::Level::Debug);
        break;
      case ENABLE:
        enable_written_ = v & 0xFFu;
        for (unsigned i = 0; i < kOutputs; ++i) {
          const uint32_t b = 1u << i;
          const unsigned mode = (enupd_ >> (2 * i)) & 3u;
          if (!gens_[i / 2].enabled() || mode == UPD_IMMEDIATE || mode == 1) {
            enable_ = (enable_ & ~b) | (enable_written_ & b);
            en_pend_mask_ &= ~b;
          } else if ((enable_ ^ enable_written_) & b) {
            en_pend_mask_ |= b;
            if (mode == UPD_GLOBAL) en_pend_global_ |= b; else en_pend_global_ &= ~b;
          } else {
            en_pend_mask_ &= ~b;
          }
        }
        summaries_dirty_ = true;
        break;
      case INVERT: invert_ = v & 0xFFu; summaries_dirty_ = true; break;
      case FAULT: fault_ = v & 0xFFu; summaries_dirty_ = true; break;
      case INTEN: inten_ = v & (INT_PWM_M | INT_FAULT_M); break;
      case ISC: ris_fault_ &= ~(v & INT_FAULT_M); break;
      case FAULTVAL: faultval_ = v & 0xFFu; summaries_dirty_ = true; break;
      case ENUPD: enupd_ = v & 0xFFFFu; break;
      default: break;  // RIS, STATUS, PP read-only
    }
    emit(now, "register_write", {{"offset", std::to_string(off)}, {"value", std::to_string(v)}}, dt::obs::Level::Trace);
  }
  update_pins(now);
  update_irqs(now);
  if (summaries_dirty_) update_summaries(now);
}

// ---- faults ------------------------------------------------------------------------
uint32_t Core::sensed_faults(unsigned g) const {
  uint32_t s = 0;
  for (unsigned n = 0; n < kFaultInputs; ++n) {
    const bool active_low = (gens_[g].fltsen >> n) & 1u;
    if (fault_in_[n] != active_low) s |= 1u << n;
  }
  return s;
}

void Core::set_fault_input(unsigned n, bool level, Ps now) {
  if (n >= kFaultInputs) return;
  advance(now);
  if (fault_in_[n] == level) return;
  fault_in_[n] = level;
  emit(now, "fault_input", {{"input", std::to_string(n)}, {"level", level ? "1" : "0"}}, dt::obs::Level::Debug);
  update_faults(now);
  if (summaries_dirty_) update_summaries(now);
}

void Core::set_dcmp(unsigned n, bool active, Ps now) {
  if (n >= kDigitalComparators) return;
  advance(now);
  const uint32_t b = 1u << n;
  const uint32_t nv = active ? (dcmp_ | b) : (dcmp_ & ~b);
  if (nv == dcmp_) return;
  dcmp_ = nv;
  update_faults(now);
  if (summaries_dirty_) update_summaries(now);
}

void Core::update_faults(Ps now) {
  for (unsigned g = 0; g < kGenerators; ++g) {
    Generator& G = gens_[g];
    FaultState& F = fstate_[g];
    const uint32_t s = sensed_faults(g);
    bool cond;
    if (G.ctl & XCTL_FLTSRC) cond = (s & G.fltsrc0) || (dcmp_ & G.fltsrc1);
    else cond = s & 1u;  // legacy: only Fault0 [P-7]
    if (G.ctl & XCTL_LATCH) {
      if (G.ctl & XCTL_FLTSRC) { G.fltstat0 |= s & G.fltsrc0; G.fltstat1 |= dcmp_ & G.fltsrc1; }
      else G.fltstat0 |= s & 1u;
    }
    if (cond && !F.cond)
      F.hold_until = (G.ctl & XCTL_MINFLTPER) ? now + static_cast<Ps>(std::llround(G.minfltper * tick_ps_)) : 0;
    F.cond = cond;
    const bool latched = (G.ctl & XCTL_LATCH) && (G.fltstat0 | G.fltstat1);
    const bool active = cond || latched || ((G.ctl & XCTL_MINFLTPER) && now < F.hold_until);
    if (active != F.active) {
      F.active = active;
      summaries_dirty_ = true;
      if (active) ris_fault_ |= 1u << (INT_FAULT_S + g);
      emit(now, active ? "fault_active" : "fault_cleared", {{"generator", std::to_string(g)}},
           active ? dt::obs::Level::Warn : dt::obs::Level::Info);
    }
  }
  update_pins(now);
  update_irqs(now);
}

// ---- outputs -----------------------------------------------------------------------
void Core::update_pins(Ps now) {
  for (unsigned i = 0; i < kOutputs; ++i) {
    const Generator& G = gens_[i / 2];
    const bool s = (i & 1u) ? G.out_b : G.out_a;
    bool v = ((enable_ >> i) & 1u) ? s : false;
    v ^= (invert_ >> i) & 1u;                                       // [P-8]
    if (((fault_ >> i) & 1u) && fstate_[i / 2].active) v = (faultval_ >> i) & 1u;
    if (v == pins_[i]) continue;
    pins_[i] = v;
    if (on_pin) on_pin(i, v, now);
    emit(now, "pwm_edge", {{"output", output_name(i)}, {"level", v ? "1" : "0"}}, dt::obs::Level::Trace);
  }
}

void Core::update_irqs(Ps now) {
  for (unsigned g = 0; g < kGenerators; ++g) {
    const bool lvl = (gens_[g].ris & gens_[g].inten & EV_MASK) && ((inten_ >> g) & 1u);  // [P-11]
    if (lvl == gen_irq_[g]) continue;
    gen_irq_[g] = lvl;
    if (on_gen_irq) on_gen_irq(g, lvl, now);
    emit(now, "irq_change", {{"line", "gen" + std::to_string(g)}, {"level", lvl ? "1" : "0"}}, dt::obs::Level::Debug);
  }
  const bool f = (ris_fault_ & inten_ & INT_FAULT_M) != 0;
  if (f != fault_irq_) {
    fault_irq_ = f;
    if (on_fault_irq) on_fault_irq(f, now);
    emit(now, "irq_change", {{"line", "fault"}, {"level", f ? "1" : "0"}}, dt::obs::Level::Debug);
  }
}

OutputSummary Core::compute_summary(unsigned out) const {
  const unsigned g = out / 2;
  const bool odd = out & 1u;
  const Generator& G = gens_[g];
  OutputSummary s;
  s.enabled = (enable_ >> out) & 1u;
  double d_sig = (odd ? G.out_b : G.out_a) ? 1.0 : 0.0;
  double f_sig = 0.0;
  if (running(g)) {
    Generator c = G;
    c.p_load.valid = c.p_cmpa.valid = c.p_cmpb.valid = c.p_gena.valid = c.p_genb.valid = false;
    c.p_dbctl.valid = c.p_dbrise.valid = c.p_dbfall.valid = false;
    c.pos = 0; c.n = 0; c.raw_a = c.raw_b = false;
    c.db_reset();
    const uint64_t P = c.period_ticks();
    const uint64_t w0 = P, w1 = 3 * P;  // measure in [P, 3P)
    uint64_t high = 0, rises = 0;
    bool lvl = odd ? c.out_b : c.out_a;
    uint64_t t = 0;
    for (int i = 0; i < 400 && t < w1; ++i) {
      const Generator::Next ev = c.next_event();
      const uint64_t n_ev = c.n + ev.d;
      const uint64_t n_db = std::min(c.db_a, c.db_b);
      const uint64_t nx = std::min(std::min(n_ev, n_db), w1);
      if (lvl) {
        const uint64_t a = std::max(t, w0), b = nx;
        if (b > a) high += b - a;
      }
      t = nx;
      if (t >= w1) break;
      if (n_db <= n_ev) {
        c.pos = c.pos_add(c.pos, n_db - c.n);
        c.n = n_db;
        if (c.db_a == c.n) { c.out_a = true; c.db_a = Generator::kNoTick; }
        if (c.db_b == c.n) { c.out_b = true; c.db_b = Generator::kNoTick; }
      } else {
        c.pos = ev.pos;
        c.n = n_ev;
        const bool oa = c.raw_a;
        c.actions(ev.mask);
        c.deadband(oa);
      }
      const bool nl = odd ? c.out_b : c.out_a;
      if (nl && !lvl && t >= w0) ++rises;
      lvl = nl;
    }
    d_sig = static_cast<double>(high) / static_cast<double>(w1 - w0);
    f_sig = rises > 0 ? hz_ * static_cast<double>(rises) / static_cast<double>(w1 - w0) : 0.0;
  }
  double d = s.enabled ? d_sig : 0.0;
  double f = s.enabled ? f_sig : 0.0;
  if ((invert_ >> out) & 1u) d = 1.0 - d;
  if (((fault_ >> out) & 1u) && fstate_[g].active) { d = ((faultval_ >> out) & 1u) ? 1.0 : 0.0; f = 0.0; }
  if (d <= 0.0 || d >= 1.0) f = 0.0;
  s.duty = d;
  s.freq_hz = f;
  return s;
}

void Core::update_summaries(Ps now) {
  summaries_dirty_ = false;
  for (unsigned i = 0; i < kOutputs; ++i) {
    const OutputSummary s = compute_summary(i);
    if (s == summary_[i]) continue;
    summary_[i] = s;
    if (on_summary) on_summary(i, s, now);
    char duty[32], freq[32];
    std::snprintf(duty, sizeof duty, "%.6f", s.duty);
    std::snprintf(freq, sizeof freq, "%.3f", s.freq_hz);
    emit(now, "pwm_output", {{"output", output_name(i)}, {"duty", duty}, {"freq_hz", freq},
                             {"enabled", s.enabled ? "1" : "0"}});
  }
}

}  // namespace dt::soc::tm4c123::pwm
