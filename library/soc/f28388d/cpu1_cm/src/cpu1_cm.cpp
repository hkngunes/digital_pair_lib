// SPDX-License-Identifier: Apache-2.0
// F28388D CPU1 + CM on one time line (see cpu1_cm.hpp).
#include "dt/soc/f28388d/cpu1_cm.hpp"

#include <algorithm>

namespace dt::soc::f28388d {

Cpu1Cm::Cpu1Cm(Cpu1CmConfig cfg) : sync_ps_(cfg.sync_ps ? cfg.sync_ps : 1) {
  cfg.cpu1.shared = &shared_;
  cfg.cm.shared = &shared_;
  cpu1_ = std::make_unique<Cpu1>(cfg.cpu1);
  cm_ = std::make_unique<Cm>(cfg.cm);
  cpu1_->on_cmclk = [this](double hz) { cm_->set_clock_hz(hz); };
  cpu1_->on_cm_reset_control = [this](bool hold) { on_cm_reset(hold); };
  cpu1_->on_device_reset = [this] { cm_->device_reset(); };
  cm_->set_clock_hz(cpu1_->clocks().clocks().cmclk_hz);
}

void Cpu1Cm::set_event_sink(dt::obs::EventSink s) {
  if (!s) {
    cpu1_->set_event_sink(nullptr);
    cm_->set_event_sink(nullptr);
    return;
  }
  cpu1_->set_event_sink([s](const dt::obs::Event& e) {
    if (e.source != "c28x") return s(e);
    dt::obs::Event x = e;
    x.source = "f28388d_cpu1_c28x";
    s(x);
  });
  cm_->set_event_sink(s);
}

bool Cpu1Cm::power_on(std::string* err, std::string* err_cm) {
  std::string e;
  if (!cm_->power_on(&e) && err_cm) *err_cm = e;   // CM flash loaded, held in reset
  const bool ok = cpu1_->power_on(err);
  now_ = cpu1_->now_ps();
  cm_->skip_to(now_);
  return ok;
}

// CPU1 wrote CMRESCTL (in the middle of CPU1's slice): the CM catches up to CPU1's time.
void Cpu1Cm::on_cm_reset(bool hold) {
  cm_->skip_to(cpu1_->now_ps());
  if (hold) cm_->hold();
  else cm_->release();
}

uint64_t Cpu1Cm::run_for(uint64_t ps) {
  const uint64_t start = now_, end = now_ + ps;
  while (now_ < end) {
    const uint64_t t = std::min(end, now_ + sync_ps_);
    if (cpu1_->now_ps() < t) {
      if (cpu1_->stopped()) cpu1_->skip_to(t);
      else cpu1_->run_for(t - cpu1_->now_ps());
    }
    if (cm_->now_ps() < t) cm_->run_for(t - cm_->now_ps());
    now_ = t;
    if (cpu1_->stopped() && !cm_->running()) break;
  }
  return now_ - start;
}

bool Cpu1Cm::run_until(const std::function<bool()>& pred, uint64_t max_ps) {
  const uint64_t end = now_ + max_ps;
  while (now_ < end) {
    if (pred()) return true;
    const uint64_t before = now_;
    run_for(std::min(end - now_, sync_ps_));
    if (now_ == before) break;
    if (cpu1_->stopped() && !cm_->running()) break;
  }
  return pred();
}

}  // namespace dt::soc::f28388d
