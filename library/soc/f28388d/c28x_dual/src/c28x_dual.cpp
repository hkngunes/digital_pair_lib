// SPDX-License-Identifier: Apache-2.0
// F28388D CPU1 + CPU2 on one time line (see c28x_dual.hpp).
#include "dt/soc/f28388d/c28x_dual.hpp"

#include <algorithm>

namespace dt::soc::f28388d {

C28xDual::C28xDual(C28xDualConfig cfg) : sync_ps_(cfg.sync_ps ? cfg.sync_ps : 1) {
  cfg.cpu1.shared = &shared_;
  cfg.cpu2.shared = &shared_;
  cpu1_ = std::make_unique<Cpu1>(cfg.cpu1);
  cpu2_ = std::make_unique<Cpu2>(cfg.cpu2);
  cpu1_->on_sysclk = [this](double hz) { cpu2_->set_sysclk_hz(hz); };
  cpu1_->on_cpu2_reset_control = [this](bool hold) { on_release(hold); };
  cpu1_->on_device_reset = [this] { cpu2_running_ = false; };
  cpu2_->set_sysclk_hz(cpu1_->clocks().clocks().sysclk_hz);
}

// The C28x core reports as "c28x" on both CPUs: name the CPU (f28388d_cpu1_c28x / _cpu2_c28x).
void C28xDual::set_event_sink(dt::obs::EventSink s) {
  if (!s) {
    cpu1_->set_event_sink(nullptr);
    cpu2_->set_event_sink(nullptr);
    return;
  }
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
}

bool C28xDual::power_on(std::string* err, std::string* err2) {
  std::string e2;
  if (!cpu2_->power_on(&e2) && err2) *err2 = e2;   // CPU2: flash loaded, stays in reset
  cpu2_running_ = false;
  const bool ok = cpu1_->power_on(err);
  now_ = cpu1_->now_ps();
  cpu2_->skip_to(now_);
  return ok;
}

// CPU1 wrote CPU2RESCTL (in the middle of CPU1's slice): CPU2 catches up to CPU1's time and,
// when released, goes through its boot ROM.
void C28xDual::on_release(bool hold) {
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

uint64_t C28xDual::run_for(uint64_t ps) {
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
    now_ = t;
    if (cpu1_->stopped() && (!cpu2_running_ || cpu2_->stopped())) break;
  }
  return now_ - start;
}

bool C28xDual::run_until(const std::function<bool()>& pred, uint64_t max_ps) {
  const uint64_t end = now_ + max_ps;
  while (now_ < end) {
    if (pred()) return true;
    const uint64_t before = now_;
    run_for(std::min(end - now_, sync_ps_));
    if (now_ == before) break;
    if (cpu1_->stopped() && (!cpu2_running_ || cpu2_->stopped())) break;
  }
  return pred();
}

}  // namespace dt::soc::f28388d
