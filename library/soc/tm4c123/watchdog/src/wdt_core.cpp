// SPDX-License-Identifier: Apache-2.0
#include "dt/soc/tm4c123/watchdog/wdt_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace dt::soc::tm4c123::watchdog {

namespace {
std::string hex(uint64_t v) { char b[24]; std::snprintf(b, sizeof b, "0x%llX", (unsigned long long)v); return b; }
// WDTPeriphID4..7, ID0..3, PCellID0..3 at 0xFD0..0xFFC [W-7]
constexpr uint32_t kIds[12] = {0x00, 0x00, 0x00, 0x00, 0x05, 0x18, 0x18, 0x01, 0x0D, 0xF0, 0x05, 0xB1};
}  // namespace

Core::Core(const Config& cfg) : cfg_(cfg), pub_(kInstances[cfg.index ? 1 : 0].name) {
  cfg_.index = cfg.index ? 1 : 0;
  hz_ = cfg_.clk_hz;
  reset(0);
}

void Core::reset(Ps now) {
  last_ = now;
  load_ = value_ = 0xFFFFFFFFu;
  ctl_ = test_ = 0;
  ris_ = locked_ = false;
  frac_ = 0;
  busy_until_ = now;
  update_out();
}

bool Core::running() const {
  if (!(ctl_ & CTL_INTEN) || !clk_en_ || hz_ <= 0) return false;
  if (halted_ && (test_ & TEST_STALL)) return false;
  return true;
}

void Core::set_clk_hz(double hz, Ps now) { sync_now(now); hz_ = hz < 0 ? 0 : hz; }
void Core::set_clock_enabled(bool on, Ps now) { sync_now(now); clk_en_ = on; }
void Core::set_debug_halt(bool h, Ps now) { sync_now(now); halted_ = h; }

void Core::update_out() {
  const bool mis = ris_ && (ctl_ & CTL_INTEN);
  const bool irq = mis && !(ctl_ & CTL_INTTYPE);
  const bool nmi = mis && (ctl_ & CTL_INTTYPE);
  if (irq != irq_) {
    irq_ = irq;
    emit("irq_change", {{"level", irq ? "1" : "0"}});
    if (on_irq) on_irq(irq);
  }
  if (nmi != nmi_) {
    nmi_ = nmi;
    emit("nmi_change", {{"level", nmi ? "1" : "0"}});
    if (on_nmi) on_nmi(nmi);
  }
}

void Core::timeout() {
  if (!ris_) {
    ris_ = true;
    emit("timeout", {{"first", "1"}});
    update_out();
  } else if (ctl_ & CTL_RESEN) {
    ++resets_;
    emit("watchdog_reset", {{"load", hex(load_)}}, dt::obs::Level::Warn);
    if (on_reset_request) on_reset_request();
  } else {
    emit("timeout", {{"first", "0"}}, dt::obs::Level::Debug);
  }
  value_ = load_;  // reload and keep counting [W-2]
}

void Core::sync_now(Ps now) {
  if (now < last_) now = last_;
  const double dt = to_s(now - last_);
  last_ = now;
  if (!running()) return;
  const double cyc = dt * hz_ + frac_;
  uint64_t n = static_cast<uint64_t>(std::floor(cyc + 1e-6));
  frac_ = std::max(0.0, cyc - static_cast<double>(n));
  const uint64_t period = std::max<uint64_t>(load_, 1);  // [W-3]
  while (n > 0) {
    const uint64_t c = std::max<uint64_t>(value_, 1);
    if (c > n) { value_ -= static_cast<uint32_t>(n); break; }
    n -= c;
    value_ = 0;
    timeout();
    if (n >= 2 * period) n -= (n / period - 1) * period;  // later time-outs change nothing new
  }
}

void Core::advance(Ps now) { sync_now(now); }

Ps Core::next_deadline() const {
  if (!running()) return kNever;
  const long double need = static_cast<long double>(std::max<uint32_t>(value_, 1)) - frac_;
  if (need <= 0) return last_;
  return last_ + static_cast<Ps>(std::ceil(need / hz_ * 1e12L - 1e-3L));
}

bool Core::has_register(uint32_t off) const {
  switch (off) {
    case reg::LOAD: case reg::VALUE: case reg::CTL: case reg::ICR: case reg::RIS: case reg::MIS:
    case reg::TEST: case reg::LOCK:
      return true;
    default:
      return off >= reg::PERIPHID4 && off <= reg::PCELLID3 && (off & 3) == 0;
  }
}

uint32_t Core::read(uint32_t off, Ps now) {
  sync_now(now);
  if (off == reg::CTL) return ctl_ | (write_complete(now) && cfg_.index == 1 ? CTL_WRC : 0);
  return peek(off);
}

uint32_t Core::peek(uint32_t off) const {
  switch (off) {
    case reg::LOAD: return load_;
    case reg::VALUE: return value_;
    case reg::CTL: return ctl_ | (cfg_.index == 1 && last_ >= busy_until_ ? CTL_WRC : 0);
    case reg::ICR: return 0;
    case reg::RIS: return ris_ ? 1 : 0;
    case reg::MIS: return (ris_ && (ctl_ & CTL_INTEN)) ? 1 : 0;
    case reg::TEST: return test_;
    case reg::LOCK: return locked_ ? 1 : 0;
    default:
      if (off >= reg::PERIPHID4 && off <= reg::PCELLID3) return kIds[(off - reg::PERIPHID4) / 4];
      return 0;
  }
}

void Core::write(uint32_t off, uint32_t v, Ps now) {
  sync_now(now);
  emit("register_write", {{"offset", hex(off)}, {"value", hex(v)}}, dt::obs::Level::Trace);
  if (cfg_.index == 1) {
    if (now < busy_until_) {  // software did not wait for WRC [W-6]
      emit("write_while_busy", {{"offset", hex(off)}}, dt::obs::Level::Warn);
      if (cfg_.drop_busy_writes) return;
    }
    busy_until_ = hz_ > 0 ? now + to_ps(cfg_.wrc_cycles / hz_) : now;
  }
  if (locked_ && off != reg::LOCK) {
    emit("write_locked", {{"offset", hex(off)}}, dt::obs::Level::Warn);
    return;
  }
  switch (off) {
    case reg::LOAD:
      load_ = value_ = v;  // writing LOAD reloads the counter [W-1]
      frac_ = 0;
      break;
    case reg::CTL: {
      const bool was = (ctl_ & CTL_INTEN) != 0;
      ctl_ = (ctl_ & CTL_INTEN) | (v & (CTL_INTEN | CTL_RESEN | CTL_INTTYPE));  // INTEN sticky [W-4]
      if (!was && (ctl_ & CTL_INTEN)) {
        frac_ = 0;
        emit("watchdog_start", {{"load", hex(load_)}, {"resen", (ctl_ & CTL_RESEN) ? "1" : "0"},
                                {"nmi", (ctl_ & CTL_INTTYPE) ? "1" : "0"}});
      }
      update_out();
      break;
    }
    case reg::ICR:
      ris_ = false;
      value_ = load_;  // clearing the interrupt also reloads the counter [W-1]
      frac_ = 0;
      update_out();
      break;
    case reg::TEST:
      test_ = v & TEST_STALL;
      break;
    case reg::LOCK:
      locked_ = v != LOCK_KEY;
      emit(locked_ ? "lock" : "unlock", {});
      break;
    default:
      emit("read_only_write", {{"offset", hex(off)}}, dt::obs::Level::Debug);
      break;
  }
}

}  // namespace dt::soc::tm4c123::watchdog
