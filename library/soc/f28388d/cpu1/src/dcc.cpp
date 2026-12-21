// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/f28388d/dcc.hpp"

#include <algorithm>
#include <cmath>

namespace dt::soc::f28388d {

using c2000::kPsPerS;

void Dcc::reset() {
  gctrl_ = 0x5555;   // every function off [A-DCC1]
  status_ = 0;
  clksrc0_ = clksrc1_ = 0;
  validseed_ = 0;
  cntseed0_ = cntseed1_ = 0;
  running_ = false;
  t_ = 0;
  t_event_ = ~uint64_t(0);
  pass_pending_ = false;
  hold_cnt0_ = hold_valid0_ = hold_cnt1_ = 0;
}

uint64_t Dcc::ps_of(double cycles, double hz) const {
  if (hz <= 0) return ~uint64_t(0);
  return uint64_t(std::llround(cycles * double(kPsPerS) / hz));
}

void Dcc::start() {
  f0_ = clk0_hz ? clk0_hz(clksrc0_ & 0xF) : 0.0;
  f1_ = clk1_hz ? clk1_hz(clksrc1_ & 0x1F) : 0.0;
  seed0_ = cntseed0_ & 0xFFFFF;
  seed1_ = cntseed1_ & 0xFFFFF;
  vseed_ = validseed_;
  running_ = true;
  pass_pending_ = false;
  t_ = 0;
  // First decision: counter 1 ends (pass or early error) or the window ends (late error).
  const uint64_t tv = ps_of(double(seed0_) + vseed_, f0_), t1 = ps_of(seed1_, f1_);
  t_event_ = std::min(t1, tv);
}

// Called at t_event_: counter 1 ran out, or the window ended.
void Dcc::decide() {
  const unsigned single = (gctrl_ >> 8) & 0xF;
  const uint64_t t0 = ps_of(seed0_, f0_), tv = ps_of(double(seed0_) + vseed_, f0_), t1 = ps_of(seed1_, f1_);
  auto stop = [this]() {
    hold_cnt0_ = cnt0();
    hold_valid0_ = valid0();
    hold_cnt1_ = cnt1();
    running_ = false;
    t_event_ = ~uint64_t(0);
  };
  auto error = [&]() {
    stop();
    status_ |= 1;
    if (on_error) on_error();
  };
  if (pass_pending_) {             // mode 0xA: the window has run out after a pass
    pass_pending_ = false;
    stop();
    status_ |= 2;
    if (on_done) on_done();
    return;
  }
  if (t1 <= t_ && t1 < t0) { error(); return; }       // counter 1 first
  if (t1 <= t_ && t1 <= tv) {                         // pass
    if (single == 0xB) {
      stop();
      status_ |= 2;
      if (on_done) on_done();
    } else if (single == 0xA) {
      pass_pending_ = true;
      t_event_ = tv;
    } else {
      start();                                        // continuous: reload and count again
    }
    return;
  }
  error();                                            // window over, counter 1 still running
}

void Dcc::advance(uint64_t ps) {
  while (running_ && ps) {
    const uint64_t left = t_event_ > t_ ? t_event_ - t_ : 0;
    if (ps < left) { t_ += ps; return; }
    t_ += left;
    ps -= left;
    decide();
  }
}

uint64_t Dcc::ps_to_event() const {
  if (!running_ || t_event_ == ~uint64_t(0)) return ~uint64_t(0);
  return t_event_ > t_ ? t_event_ - t_ : 0;
}

uint32_t Dcc::cnt0() const {
  if (!running_) return hold_cnt0_;
  const double c = double(t_) * f0_ / double(kPsPerS);
  return uint32_t(std::max(0.0, double(seed0_) - std::floor(c)));
}

uint32_t Dcc::valid0() const {
  if (!running_) return hold_valid0_;
  const double c = double(t_) * f0_ / double(kPsPerS) - double(seed0_);
  if (c <= 0) return vseed_;
  return uint32_t(std::max(0.0, double(vseed_) - std::floor(c)));
}

uint32_t Dcc::cnt1() const {
  if (!running_) return hold_cnt1_;
  const double c = double(t_) * f1_ / double(kPsPerS);
  return uint32_t(std::max(0.0, double(seed1_) - std::floor(c)));
}

uint16_t Dcc::read(uint32_t off, const c2000::BusCtx&) {
  switch (off) {
    case 0x00: return gctrl_;
    case 0x08: return uint16_t(cntseed0_);
    case 0x09: return uint16_t(cntseed0_ >> 16);
    case 0x0C: return validseed_;
    case 0x10: return uint16_t(cntseed1_);
    case 0x11: return uint16_t(cntseed1_ >> 16);
    case 0x14: return status_;
    case 0x18: return uint16_t(cnt0());
    case 0x19: return uint16_t(cnt0() >> 16);
    case 0x1C: return uint16_t(valid0());
    case 0x20: return uint16_t(cnt1());
    case 0x21: return uint16_t(cnt1() >> 16);
    case 0x24: return clksrc1_;
    case 0x28: return clksrc0_;
    default: return 0;
  }
}

void Dcc::write(uint32_t off, uint16_t v, const c2000::BusCtx& c) {
  if (!c.eallow && !c.debug) {
    if (on_protected_write) on_protected_write("DCC" + std::to_string(n_));
    return;
  }
  switch (off) {
    case 0x00: {
      const bool was_on = (gctrl_ & 0xF) == 0xA;
      gctrl_ = v;
      const bool on = (gctrl_ & 0xF) == 0xA;
      if (on && !was_on && !c.debug) {
        // Seeds are loaded into the counters when the DCC is enabled.
        hold_cnt0_ = cntseed0_ & 0xFFFFF;
        hold_valid0_ = validseed_;
        hold_cnt1_ = cntseed1_ & 0xFFFFF;
        start();
      } else if (!on && running_) {
        hold_cnt0_ = cnt0();
        hold_valid0_ = valid0();
        hold_cnt1_ = cnt1();
        running_ = false;
        t_event_ = ~uint64_t(0);
      }
      break;
    }
    case 0x08: cntseed0_ = (cntseed0_ & 0xF0000) | v; break;
    case 0x09: cntseed0_ = (cntseed0_ & 0xFFFF) | (uint32_t(v & 0xF) << 16); break;
    case 0x0C: validseed_ = v; break;
    case 0x10: cntseed1_ = (cntseed1_ & 0xF0000) | v; break;
    case 0x11: cntseed1_ = (cntseed1_ & 0xFFFF) | (uint32_t(v & 0xF) << 16); break;
    case 0x14: status_ = uint16_t(status_ & ~(v & 3)); break;     // write 1 clears
    case 0x24: if ((v >> 12) == 0xA) clksrc1_ = uint16_t(v & 0xF01F); else clksrc1_ = uint16_t((clksrc1_ & 0x1F) | (v & 0xF000)); break;
    case 0x28: if ((v >> 12) == 0xA) clksrc0_ = uint16_t(v & 0xF00F); else clksrc0_ = uint16_t((clksrc0_ & 0xF) | (v & 0xF000)); break;
    default: break;
  }
}

}  // namespace dt::soc::f28388d
