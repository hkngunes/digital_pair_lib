// SPDX-License-Identifier: Apache-2.0
// F28388D CPU1 + CPU2 on one time line (plain C++, no SystemC). Plan step M3.
//
// Owns the shared part (SharedC28x: GS RAM, message RAMs, IPC), Cpu1 and Cpu2, and runs the
// two cores in turns of `sync_ps` picoseconds each (default 1 us = 200 CPU cycles at 200 MHz):
// CPU1 runs one slice, then CPU2 runs the same slice. A write of one core (IPC flag, message
// RAM, GS RAM) is seen by the other core at most one slice later; a smaller slice is closer to
// the device, a larger one is faster (README, risk in the plan) [A-T2].
//
// CPU2 starts held in reset; CPU1 releases it through CPU2RESCTL (Device_bootCPU2). A device
// reset of CPU1 (XRS, CPU1 watchdog, power on) puts CPU2 back into reset. CPU2 runs from CPU1's
// SYSCLK.
//
//   C28xDualConfig cfg;
//   cfg.cpu1.flash_dir = "kart/flash/cpu1";
//   cfg.cpu2.flash_dir = "kart/flash/cpu2";
//   C28xDual dev(cfg);
//   dev.cpu1().on_sci_tx = ...;
//   dev.power_on();
//   dev.run_for(10 * kPsPerMs);
// All three cores together (M5): soc/f28388d/device (F28388d).
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "dt/soc/f28388d/cpu1.hpp"
#include "dt/soc/f28388d/cpu2.hpp"
#include "dt/soc/f28388d/shared_c28x.hpp"

namespace dt::soc::f28388d {

struct C28xDualConfig {
  Cpu1Config cpu1;
  Cpu2Config cpu2;
  uint64_t sync_ps = 1000000;   // slice length (ps): how often the two cores meet
};

class C28xDual {
 public:
  explicit C28xDual(C28xDualConfig cfg = {});

  Cpu1& cpu1() { return *cpu1_; }
  Cpu2& cpu2() { return *cpu2_; }
  SharedC28x& shared() { return shared_; }
  uint64_t sync_ps() const { return sync_ps_; }
  void set_sync_ps(uint64_t ps) { sync_ps_ = ps ? ps : 1; }

  // Power on both cores: firmware from each flash folder (CPU2's folder may be empty when
  // CPU1 boots CPU2 from RAM). CPU2 stays in reset until CPU1 releases it.
  // Returns false (err set) when CPU1 has no firmware; CPU2 without firmware is reported in err2.
  bool power_on(std::string* err = nullptr, std::string* err2 = nullptr);
  bool cpu2_running() const { return cpu2_running_; }

  // Run both cores `ps` picoseconds. Stops early when both cores stopped (ESTOP, bus error).
  uint64_t run_for(uint64_t ps);
  // Run until pred() (checked after every slice) or max_ps elapsed.
  bool run_until(const std::function<bool()>& pred, uint64_t max_ps);
  uint64_t now_ps() const { return now_; }
  double now_s() const { return double(now_) / double(c2000::kPsPerS); }

  // Events of both cores; the C28x core's own events come as f28388d_cpu1_c28x / f28388d_cpu2_c28x.
  void set_event_sink(dt::obs::EventSink s);

 private:
  void on_release(bool hold);
  SharedC28x shared_;
  uint64_t sync_ps_;
  std::unique_ptr<Cpu1> cpu1_;
  std::unique_ptr<Cpu2> cpu2_;
  uint64_t now_ = 0;
  bool cpu2_running_ = false;
};

}  // namespace dt::soc::f28388d
