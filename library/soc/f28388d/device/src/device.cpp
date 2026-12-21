// SPDX-License-Identifier: Apache-2.0
// TMS320F28388D: CPU1 + CPU2 + CM on one time line (see device.hpp).
#include "dt/soc/f28388d/device.hpp"

#include <algorithm>

namespace dt::soc::f28388d {

F28388d::F28388d(F28388dConfig cfg) : sync_ps_(cfg.sync_ps ? cfg.sync_ps : 1) {
  cfg.cpu1.shared = &shared_;
  cfg.cpu2.shared = &shared_;
  cfg.cm.shared = &shared_;
  cpu1_ = std::make_unique<Cpu1>(cfg.cpu1);   // first: CPU2 maps CPU1's SCI and GPIO
  cpu2_ = std::make_unique<Cpu2>(cfg.cpu2);
  cm_ = std::make_unique<Cm>(cfg.cm);
  cpu1_->on_sysclk = [this](double hz) { cpu2_->set_sysclk_hz(hz); };
  cpu1_->on_cmclk = [this](double hz) { cm_->set_clock_hz(hz); };
  cpu1_->on_cpu2_reset_control = [this](bool hold) { on_cpu2_reset(hold); };
  cpu1_->on_cm_reset_control = [this](bool hold) { on_cm_reset(hold); };
  cpu1_->on_device_reset = [this] {
    cpu2_running_ = false;
    cm_->device_reset();
  };
  cpu2_->set_sysclk_hz(cpu1_->clocks().clocks().sysclk_hz);
  cm_->set_clock_hz(cpu1_->clocks().clocks().cmclk_hz);
}

void F28388d::set_event_sink(dt::obs::EventSink s) {
  if (!s) {
    cpu1_->set_event_sink(nullptr);
    cpu2_->set_event_sink(nullptr);
    cm_->set_event_sink(nullptr);
    return;
  }
  // The C28x core reports as "c28x" on both C28x CPUs: name the CPU.
  auto tag = [s](const char* core) {
    return [s, core](const dt::obs::Event& e) {
      if (e.source != "c28x") return s(e);
      dt::obs::Event x = e;
      x.source = core;
      s(x);
    };
  };
  cpu1_->set_event_sink(tag("f28388d_cpu1_c28x"));
  cpu2_->set_event_sink(tag("f28388d_cpu2_c28x"));
  cm_->set_event_sink(s);
}

bool F28388d::power_on(PowerOnReport* rep) {
  PowerOnReport r;
  if (!cpu2_->power_on(&r.cpu2) && r.cpu2.empty()) r.cpu2 = "no firmware";   // held in reset
  if (!cm_->power_on(&r.cm) && r.cm.empty()) r.cm = "no firmware";           // held in reset
  cpu2_running_ = false;
  const bool ok = cpu1_->power_on(&r.cpu1);
  if (!ok && r.cpu1.empty()) r.cpu1 = "no firmware";
  now_ = cpu1_->now_ps();
  cpu2_->skip_to(now_);
  cm_->skip_to(now_);
  if (rep) *rep = r;
  return ok;
}

void F28388d::skip_to(uint64_t ps) {
  if (ps <= now_) return;
  cpu1_->skip_to(ps);
  cpu2_->skip_to(ps);
  cm_->skip_to(ps);
  now_ = ps;
}

// CPU1 wrote CPU2RESCTL (in the middle of CPU1's slice): CPU2 catches up to CPU1's time and,
// when released, goes through its boot ROM (as c28x_dual).
void F28388d::on_cpu2_reset(bool hold) {
  const uint64_t t = cpu1_->now_ps();
  if (hold) {
    cpu2_running_ = false;
    cpu2_->skip_to(t);
    return;
  }
  if (cpu2_running_) return;
  cpu2_->skip_to(t);
  cpu2_running_ = true;
  cpu2_->reset("cpu1_release");
}

// CPU1 wrote CMRESCTL: the CM catches up to CPU1's time (as cpu1_cm).
void F28388d::on_cm_reset(bool hold) {
  cm_->skip_to(cpu1_->now_ps());
  if (hold) cm_->hold();
  else cm_->release();
}

bool F28388d::all_stopped() const {
  return cpu1_->stopped() && (!cpu2_running_ || cpu2_->stopped()) && !cm_->running();
}

void F28388d::debug_halt(CoreId c) {
  if (c == CoreId::Cm) { cm_->core().debug_halt(); return; }
  const unsigned i = c == CoreId::Cpu1 ? 0 : 1;
  auto& core = i ? cpu2_->cpu() : cpu1_->cpu();
  if (c28_halted_[i]) return;
  c28_before_[i] = core.stop_reason();
  c28_halted_[i] = true;
  using dt::cpu::c28x::StopReason;
  if (c28_before_[i] == StopReason::None || c28_before_[i] == StopReason::Idle) core.halt();   // else stopped already
}

void F28388d::debug_continue(CoreId c) {
  if (c == CoreId::Cm) { cm_->core().debug_continue(); return; }
  const unsigned i = c == CoreId::Cpu1 ? 0 : 1;
  auto& core = i ? cpu2_->cpu() : cpu1_->cpu();
  if (!c28_halted_[i]) return;
  c28_halted_[i] = false;
  if (core.stop_reason() != dt::cpu::c28x::StopReason::Halted) return;   // reset/boot meanwhile
  // Running or in IDLE before the halt: it runs on (an IDLE ends, as after a debugger halt)
  // [A-DBG2]. Estop / BusError before the halt: the core stays stopped as it was.
  using dt::cpu::c28x::StopReason;
  if (c28_before_[i] == StopReason::None || c28_before_[i] == StopReason::Idle) core.clear_stop();
}

bool F28388d::debug_halted(CoreId c) const {
  if (c == CoreId::Cm) return cm_->core().debug_halted();
  const unsigned i = c == CoreId::Cpu1 ? 0 : 1;
  const auto r = (i ? cpu2_->cpu() : cpu1_->cpu()).stop_reason();
  // a reset of the C28x core (boot ROM) ends its halt
  return c28_halted_[i] && r != dt::cpu::c28x::StopReason::None && r != dt::cpu::c28x::StopReason::Idle;
}

uint64_t F28388d::run_for(uint64_t ps) {
  const uint64_t start = now_, end = now_ + ps;
  while (now_ < end) {
    const uint64_t t = std::min(end, now_ + sync_ps_);
    if (cpu1_->now_ps() < t) {
      if (cpu1_->stopped()) cpu1_->skip_to(t);
      else cpu1_->run_for(t - cpu1_->now_ps());
    }
    if (cpu2_->now_ps() < t) {
      if (!cpu2_running_ || cpu2_->stopped()) {
        cpu2_->skip_to(t);
      } else {
        cpu2_->poll_boot();
        cpu2_->run_for(t - cpu2_->now_ps());
      }
    }
    if (cm_->now_ps() < t) cm_->run_for(t - cm_->now_ps());
    now_ = t;
    if (all_stopped()) break;
  }
  return now_ - start;
}

bool F28388d::run_until(const std::function<bool()>& pred, uint64_t max_ps) {
  const uint64_t end = now_ + max_ps;
  while (now_ < end) {
    if (pred()) return true;
    const uint64_t before = now_;
    run_for(std::min(end - now_, sync_ps_));
    if (now_ == before) break;
    if (all_stopped()) break;
  }
  return pred();
}

}  // namespace dt::soc::f28388d
