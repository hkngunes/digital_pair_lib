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
  if (cpu1_->cpu().debug_halted() || cpu2_->cpu().debug_halted()) return false;   // may be resumed
  return cpu1_->stopped() && (!cpu2_running_ || cpu2_->stopped()) && !cm_->running();
}

// ---- debugger
void F28388d::debug_halt(CoreId c, bool notify) {
  auto halt = [&](auto& core) {
    if (core.debug_halted()) return;
    core.debug_halt();
    core.debug_take_halt();   // between instructions here: halted at once
    if (!notify) halts_seen_[unsigned(c)] = core.debug_halt_count();
  };
  if (c == CoreId::Cm) halt(cm_->core());
  else halt(c == CoreId::Cpu1 ? cpu1_->cpu() : cpu2_->cpu());
}

void F28388d::debug_continue(CoreId c) {
  if (c == CoreId::Cm) cm_->core().debug_continue();
  else (c == CoreId::Cpu1 ? cpu1_->cpu() : cpu2_->cpu()).debug_continue();
}

bool F28388d::debug_halted(CoreId c) const {
  if (c == CoreId::Cm) return cm_->core().debug_halted();
  return (c == CoreId::Cpu1 ? cpu1_->cpu() : cpu2_->cpu()).debug_halted();
}

bool F28388d::report_halt(CoreId id, uint64_t count, uint64_t t_ps) {
  uint64_t& seen = halts_seen_[unsigned(id)];
  if (count == seen) return false;
  seen = count;
  if (on_debug_halt) on_debug_halt(id, t_ps);
  return true;
}

namespace {
c2000::DeviceBase* c28x_of(c2000::DeviceBase& d) { return &d; }
c2000::DeviceBase* c28x_of(Cm&) { return nullptr; }   // no EMIF on the CM side
}  // namespace

template <class Unit>
void F28388d::run_unit(Unit& u, uint64_t t) {
  running_ = c28x_of(u);
  u.run_for(t - u.now_ps());
  while (sync_req_) {   // the board first, then the rest of the slice
    sync_req_ = false;
    if (on_sync) on_sync(u.now_ps());
    if (u.now_ps() < t) u.run_for(t - u.now_ps());
  }
  running_ = nullptr;
}

// The core halted: report it, and when it was resumed meanwhile go on up to t.
#if defined(__GNUC__)
#define DT_COLD __attribute__((noinline, cold))
#else
#define DT_COLD
#endif
template <class Unit, class Core>
DT_COLD void F28388d::after_halt(Unit& u, Core& k, CoreId id, uint64_t t) {
  while (k.debug_halted() && report_halt(id, k.debug_halt_count(), u.now_ps())) {
    if (k.debug_halted() || u.now_ps() >= t) return;
    run_unit(u, t);
  }
}

template <class Unit, class Core>
void F28388d::run_core(Unit& u, Core& k, CoreId id, uint64_t t) {
  run_unit(u, t);
  if (k.debug_halted()) after_halt(u, k, id, t);
}

void F28388d::request_sync() {
  if (!running_) return;
  sync_req_ = true;
  running_->request_break();
}

uint64_t F28388d::run_for(uint64_t ps) {
  const uint64_t start = now_, end = now_ + ps;
  while (now_ < end) {
    const uint64_t t = std::min(end, now_ + sync_ps_);
    // a halt that did not come from running (debug_halt, a core held in reset)
    if (cpu1_->cpu().debug_halted()) after_halt(*cpu1_, cpu1_->cpu(), CoreId::Cpu1, 0);
    if (cpu2_->cpu().debug_halted()) after_halt(*cpu2_, cpu2_->cpu(), CoreId::Cpu2, 0);
    if (cm_->core().debug_halted()) after_halt(*cm_, cm_->core(), CoreId::Cm, 0);
    if (cpu1_->now_ps() < t) {
      if (cpu1_->stopped()) cpu1_->skip_to(t);
      else run_core(*cpu1_, cpu1_->cpu(), CoreId::Cpu1, t);
    }
    if (cpu2_->now_ps() < t) {
      if (!cpu2_running_ || cpu2_->stopped()) {
        cpu2_->skip_to(t);
      } else {
        cpu2_->poll_boot();
        run_core(*cpu2_, cpu2_->cpu(), CoreId::Cpu2, t);
      }
    }
    if (cm_->now_ps() < t) run_core(*cm_, cm_->core(), CoreId::Cm, t);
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
