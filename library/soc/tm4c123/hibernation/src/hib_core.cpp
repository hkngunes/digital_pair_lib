// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/hibernation/hib_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace dt::soc::tm4c123::hibernation {

namespace {
std::string hex(uint32_t v) { char b[16]; std::snprintf(b, sizeof b, "0x%08X", v); return b; }
constexpr uint32_t kSecondTicks = 32768;
double vbat_threshold(uint32_t ctl) {  // VBATSEL [TW]
  static const double t[4] = {1.9, 2.1, 2.3, 2.5};
  return t[(ctl & bits::CTL_VBATSEL_M) >> 13];
}
}  // namespace

Core::Core(const Config& cfg) : cfg_(cfg), pub_("hib"), osc_hz_(cfg.osc_hz), vbat_(cfg.vbat_v) { por(0); }

void Core::emit(Ps at, const char* type, std::map<std::string, std::string> d, dt::obs::Level l) {
  pub_.emit(to_s(at), type, std::move(d), l);
}

void Core::por(Ps now) {
  now_ = now;
  ctl_ = bits::CTL_RESET; im_ = ris_ = 0; rtcm0_ = 0; rtct_ = bits::RTCT_RESET; ssm_ = 0;
  for (auto& d : data_) d = 0;   // undefined on a real VBAT power-on; 0 here [H-1]
  rtcc_ = ss_ = blk_ = 0;
  origin_ = now; ticks_done_ = 0; osc_ready_ = now;
  wr_done_ = bat_done_ = kNever;
  hib_pending_ = false; fired_valid_ = false;
  const bool was_off = power_ != Power::On;
  power_ = Power::On;
  update_irq();
  if (was_off && on_power) on_power(power_);
}

bool Core::counting() const {
  return (ctl_ & bits::CTL_CLK32EN) && (ctl_ & bits::CTL_RTCEN) && osc_hz_ > 0;
}

uint32_t Core::period(uint32_t blk) const {
  return blk == 63 ? std::max<uint32_t>(1, rtct_ + 1) : kSecondTicks;  // [H-4]
}

Ps Core::tick_time(uint64_t n) const {
  const long double t = static_cast<long double>(origin_) + std::ceil(static_cast<long double>(n) * 1e12L / osc_hz_);
  return t >= static_cast<long double>(kNever) ? kNever : static_cast<Ps>(t);
}

uint64_t Core::ticks_at(Ps t) const {
  if (t <= origin_ || osc_hz_ <= 0) return 0;
  return static_cast<uint64_t>(std::floor(static_cast<long double>(t - origin_) * osc_hz_ / 1e12L + 1e-9L));
}

void Core::run_ticks(uint64_t n) {
  const uint64_t block = 63ull * kSecondTicks + period(63);
  while (n > 0) {
    if (ss_ == 0 && blk_ == 0 && n >= block) {  // whole 64-second blocks at once
      const uint64_t k = n / block;
      rtcc_ += static_cast<uint32_t>(64 * k);
      ticks_done_ += k * block;
      n -= k * block;
      continue;
    }
    const uint32_t rem = period(blk_) - std::min(ss_, period(blk_) - 1);
    if (n >= rem) {
      n -= rem; ticks_done_ += rem;
      ss_ = 0; ++rtcc_; blk_ = (blk_ + 1) % 64;
    } else {
      ss_ += static_cast<uint32_t>(n); ticks_done_ += n; n = 0;
    }
  }
}

void Core::run_rtc_to(Ps t) {
  if (!counting()) return;
  const uint64_t target = ticks_at(t);
  if (target > ticks_done_) run_ticks(target - ticks_done_);
}

void Core::rebase(Ps now) {
  origin_ = std::max(now, osc_ready_);
  ticks_done_ = 0;
}

Ps Core::match_time() const {
  if (!counting()) return kNever;
  uint64_t T;
  if (rtcm0_ < rtcc_) return kNever;
  if (rtcm0_ == rtcc_) {
    if (ssm_ < ss_ || ssm_ >= period(blk_)) return kNever;
    T = ssm_ - ss_;
  } else {
    T = period(blk_) - ss_;
    const uint64_t S = uint64_t(rtcm0_) - rtcc_ - 1;  // whole seconds in between
    uint64_t k0 = (63 + 64 - blk_) % 64;
    if (k0 == 0) k0 = 64;
    const uint64_t trims = k0 <= S ? 1 + (S - k0) / 64 : 0;
    T += S * kSecondTicks + trims * period(63) - trims * kSecondTicks;
    const uint32_t tblk = static_cast<uint32_t>((blk_ + S + 1) % 64);
    if (ssm_ >= period(tblk)) return kNever;
    T += ssm_;
  }
  if (T == 0 && fired_valid_ && fired_rtcc_ == rtcc_ && fired_ss_ == ss_) return kNever;
  return tick_time(ticks_done_ + T);
}

Ps Core::next_deadline() const { return std::min({wr_done_, bat_done_, match_time()}); }

void Core::set_ris(uint32_t b, Ps at) {
  const uint32_t before = ris_;
  ris_ |= b;
  if (ris_ != before && pub_.enabled(dt::obs::Level::Debug))
    emit(at, "ris", {{"ris", hex(ris_)}}, dt::obs::Level::Debug);
  update_irq();
}

void Core::update_irq() {
  const bool v = (ris_ & im_) != 0;
  if (v == irq_) return;
  irq_ = v;
  if (pub_.enabled(dt::obs::Level::Info)) emit(now_, "irq_change", {{"level", v ? "1" : "0"}});
  if (on_irq) on_irq(v);
}

void Core::advance(Ps now) {
  while (true) {
    const Ps d = next_deadline();
    if (d == kNever || d > now) break;
    const Ps t = std::max(d, now_);
    if (d == wr_done_) {
      run_rtc_to(t);
      now_ = t;
      wr_done_ = kNever;
      set_ris(bits::INT_WC, t);
      if (hib_pending_) { hib_pending_ = false; enter_hibernate(t); }
    } else if (d == bat_done_) {
      run_rtc_to(t);
      now_ = t;
      bat_done_ = kNever;
      ctl_ &= ~bits::CTL_BATCHK;
      const bool low = vbat_ < vbat_threshold(ctl_);
      emit(t, "battery_check", {{"vbat", std::to_string(vbat_)}, {"low", low ? "1" : "0"}});
      if (low) {
        set_ris(bits::INT_LOWBAT, t);
        if (power_ == Power::Hibernating && (ctl_ & bits::CTL_BATWKEN)) wake(bits::INT_LOWBAT, t);
      }
    } else {  // RTC match
      const uint64_t target = ticks_at(d);
      if (target > ticks_done_) run_ticks(target - ticks_done_);
      now_ = t;
      fired_valid_ = true; fired_rtcc_ = rtcc_; fired_ss_ = ss_;
      emit(t, "rtc_match", {{"rtcc", std::to_string(rtcc_)}, {"ss", std::to_string(ss_)}});
      set_ris(bits::INT_RTCALT0, t);
      if (power_ == Power::Hibernating && (ctl_ & bits::CTL_RTCWEN)) wake(bits::INT_RTCALT0, t);
    }
  }
  if (now > now_) {
    run_rtc_to(now);
    now_ = now;
  }
}

void Core::set_osc_hz(double hz, Ps now) {
  advance(now);
  if (hz == osc_hz_) return;
  osc_hz_ = hz;
  rebase(now);
}

void Core::set_wake_pin(bool level, Ps now) {
  advance(now);
  const bool fell = wake_pin_ && !level;
  wake_pin_ = level;
  if (!fell || !(ctl_ & bits::CTL_PINWEN)) return;
  emit(now, "wake_pin", {{"level", "0"}});
  set_ris(bits::INT_EXTW, now);  // [H-8]
  if (power_ == Power::Hibernating) wake(bits::INT_EXTW, now);
}

void Core::enter_hibernate(Ps at) {
  if (power_ == Power::Hibernating) return;
  const uint32_t wake_en = ctl_ & (bits::CTL_PINWEN | bits::CTL_RTCWEN | bits::CTL_BATWKEN);
  if (!wake_en)
    emit(at, "hibernate_no_wake_source", {}, dt::obs::Level::Warn);  // stays off until VBAT POR / test hook
  if (!(ctl_ & bits::CTL_CLK32EN))
    emit(at, "hibernate_without_clk32", {}, dt::obs::Level::Warn);
  power_ = Power::Hibernating;
  emit(at, "hibernate", {{"vdd3on", (ctl_ & bits::CTL_VDD3ON) ? "1" : "0"}, {"wake_en", hex(wake_en)}});
  if (on_power) on_power(power_);
  // Low battery already present with BATWKEN: no point in sleeping [H-6].
  if ((ctl_ & bits::CTL_BATWKEN) && vbat_ < vbat_threshold(ctl_)) {
    set_ris(bits::INT_LOWBAT, at);
    wake(bits::INT_LOWBAT, at);
  }
}

void Core::wake(uint32_t cause, Ps at) {
  if (power_ != Power::Hibernating) return;
  ctl_ &= ~bits::CTL_HIBREQ;
  power_ = Power::On;
  ++wakes_;
  emit(at, "wake", {{"cause", cause == bits::INT_EXTW ? "pin" : cause == bits::INT_RTCALT0 ? "rtc" : "low_battery"}});
  if (on_power) on_power(power_);
}

bool Core::has_register(uint32_t off) const {
  switch (off) {
    case reg::RTCC: case reg::RTCM0: case reg::RTCLD: case reg::CTL: case reg::IM: case reg::RIS:
    case reg::MIS: case reg::IC: case reg::RTCT: case reg::RTCSS:
      return true;
  }
  return off >= reg::DATA && off < reg::DATA + 4 * kDataWords && (off & 3) == 0;
}

uint32_t Core::peek(uint32_t off) const {
  switch (off) {
    case reg::RTCC: return rtcc_;
    case reg::RTCM0: return rtcm0_;
    case reg::RTCLD: return 0;  // [H-9]
    case reg::CTL: return ctl_ | (wr_done_ == kNever ? bits::CTL_WRC : 0);
    case reg::IM: return im_;
    case reg::RIS: return ris_;
    case reg::MIS: return ris_ & im_;
    case reg::IC: return 0;
    case reg::RTCT: return rtct_;
    case reg::RTCSS: return (ssm_ << 16) | (ss_ & 0x7FFF);
  }
  if (off >= reg::DATA && off < reg::DATA + 4 * kDataWords) return data_[(off - reg::DATA) / 4];
  return 0;
}

uint32_t Core::read(uint32_t off, Ps now) {
  advance(now);
  return peek(off);
}

void Core::write(uint32_t off, uint32_t v, Ps now) {
  advance(now);
  if (pub_.enabled(dt::obs::Level::Trace))
    emit(now, "register_write", {{"offset", hex(off)}, {"value", hex(v)}}, dt::obs::Level::Trace);
  if (off == reg::RTCC || off == reg::RIS || off == reg::MIS) {
    emit(now, "write_read_only", {{"offset", hex(off)}}, dt::obs::Level::Warn);
    return;
  }
  if (wr_done_ != kNever) {
    emit(now, "write_while_busy", {{"offset", hex(off)}, {"dropped", cfg_.drop_busy_writes ? "1" : "0"}},
         dt::obs::Level::Warn);
    if (cfg_.drop_busy_writes) return;
  }
  apply_write(off, v, now);
  wr_done_ = now + to_ps(cfg_.wrc_cycles / 32768.0);  // nominal clock, also before CLK32EN [H-2]
}

void Core::apply_write(uint32_t off, uint32_t v, Ps at) {
  switch (off) {
    case reg::RTCM0: rtcm0_ = v; fired_valid_ = false; break;
    case reg::RTCLD:
      rtcc_ = v; ss_ = 0; blk_ = 0;  // [H-9]
      fired_valid_ = false;
      rebase(at);
      emit(at, "rtc_load", {{"value", std::to_string(v)}});
      break;
    case reg::IM: im_ = v & bits::INT_ALL; update_irq(); break;
    case reg::IC: ris_ &= ~(v & bits::INT_ALL); update_irq(); break;
    case reg::RTCT: rtct_ = v & 0xFFFF; rebase(at); break;
    case reg::RTCSS: ssm_ = (v >> 16) & 0x7FFF; fired_valid_ = false; break;
    case reg::CTL: {
      const uint32_t old = ctl_;
      uint32_t n = v & bits::CTL_WRITABLE;
      if (old & bits::CTL_BATCHK) n |= bits::CTL_BATCHK;  // a running check is not aborted
      ctl_ = n;
      const uint32_t rise = n & ~old;
      if (rise & bits::CTL_CLK32EN) {
        osc_ready_ = at + to_ps(cfg_.osc_startup_s);
        emit(at, "clk32_enable");
      }
      if ((n ^ old) & (bits::CTL_CLK32EN | bits::CTL_RTCEN)) {
        rebase(at);
        emit(at, "rtc_enable", {{"on", counting() ? "1" : "0"}});
      }
      if (rise & bits::CTL_BATCHK) bat_done_ = at + to_ps(cfg_.bat_check_s);
      if (n & bits::CTL_HIBREQ) hib_pending_ = true;
      break;
    }
    default:
      if (off >= reg::DATA && off < reg::DATA + 4 * kDataWords) data_[(off - reg::DATA) / 4] = v;
      break;
  }
}

}  // namespace dt::soc::tm4c123::hibernation
