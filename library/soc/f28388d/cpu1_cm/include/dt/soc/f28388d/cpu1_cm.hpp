// SPDX-License-Identifier: Apache-2.0
// F28388D CPU1 + CM on one time line (plain C++, no SystemC). Plan step M4.
//
// Owns the shared part (SharedC28x: since M4 also the CPU1<->CM message RAMs and IPC), Cpu1 and
// Cm, and runs the two cores in turns of `sync_ps` picoseconds (default 1 us): CPU1 runs one
// slice, then the CM the same slice. A write of one core (IPC flag, message RAM) is seen by the
// other at most one slice later [A-T2].
//
// The CM starts held in reset; CPU1 releases it through CMRESCTL (Device_bootCM) and the CM's
// boot ROM model reads CPU1TOCMIPCBOOTMODE. A device reset of CPU1 (XRS, watchdog, power on)
// puts the CM back into reset. The CM runs from CPU1's CMCLK (AUXPLL, 125 MHz in Device_init).
//
//   Cpu1CmConfig cfg;
//   cfg.cpu1.flash_dir = "kart/flash/cpu1";
//   cfg.cm.flash_dir = "kart/flash/cm";
//   Cpu1Cm dev(cfg);
//   dev.cm().on_uart_tx = ...;
//   dev.power_on();
//   dev.run_for(10 * kPsPerMs);
// M5 joins this with c28x_dual (CPU2) into the full F28388D device.
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "dt/soc/f28388d/cm.hpp"
#include "dt/soc/f28388d/cpu1.hpp"
#include "dt/soc/f28388d/shared_c28x.hpp"

namespace dt::soc::f28388d {

struct Cpu1CmConfig {
  Cpu1Config cpu1;
  CmConfig cm;
  uint64_t sync_ps = 1000000;   // slice length (ps)
};

class Cpu1Cm {
 public:
  explicit Cpu1Cm(Cpu1CmConfig cfg = {});

  Cpu1& cpu1() { return *cpu1_; }
  Cm& cm() { return *cm_; }
  SharedC28x& shared() { return shared_; }
  uint64_t sync_ps() const { return sync_ps_; }
  void set_sync_ps(uint64_t ps) { sync_ps_ = ps ? ps : 1; }

  // Power on both: CPU1 from its flash folder, the CM's flash from its folder (the CM stays in
  // reset until CPU1 releases it). Returns false (err) when CPU1 has no firmware; a CM without
  // firmware is reported in err_cm.
  bool power_on(std::string* err = nullptr, std::string* err_cm = nullptr);

  uint64_t run_for(uint64_t ps);
  bool run_until(const std::function<bool()>& pred, uint64_t max_ps);
  uint64_t now_ps() const { return now_; }
  double now_s() const { return double(now_) / double(c2000::kPsPerS); }

  // Events of both cores: CPU1 as f28388d_cpu1 / f28388d_cpu1_c28x, the CM as f28388d_cm,
  // f28388d_cm_m4, f28388d_cm_uart0.
  void set_event_sink(dt::obs::EventSink s);

 private:
  void on_cm_reset(bool hold);
  SharedC28x shared_;
  uint64_t sync_ps_;
  std::unique_ptr<Cpu1> cpu1_;
  std::unique_ptr<Cm> cm_;
  uint64_t now_ = 0;
};

}  // namespace dt::soc::f28388d
