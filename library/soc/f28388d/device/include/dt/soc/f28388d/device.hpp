// SPDX-License-Identifier: Apache-2.0
// TMS320F28388D: CPU1 + CPU2 + CM on one time line (plain C++, no SystemC). Plan step M5,
// the first delivery of the F28388D model: the three cores together.
//
// Owns the shared part (SharedC28x: GS RAM, the CPU1<->CPU2 and CPU1<->CM message RAMs and IPC
// channels, the owner selection of SCI A-D and of the GPIO pins), Cpu1, Cpu2 and Cm, and runs
// them in turns of `sync_ps` picoseconds (default 1 us = 200 CPU cycles at 200 MHz): CPU1 runs
// one slice, then CPU2 the same slice, then the CM. A write of one core (IPC flag, message RAM,
// GS RAM, an SCI it owns) is seen by another core at most one slice later [A-T2, A-T3].
//
// After a device reset CPU2 and the CM are held in reset; CPU1 releases them (Device_bootCPU2
// through CPU2RESCTL, Device_bootCM through CMRESCTL) and their boot ROM models read the boot
// mode CPU1 wrote. A device reset of CPU1 (XRS, CPU1 watchdog, power on) puts both back into
// reset. CPU2 runs from CPU1's SYSCLK, the CM from CPU1's CMCLK.
//
//   F28388dConfig cfg;
//   cfg.cpu1.flash_dir = "kart/flash/cpu1";
//   cfg.cpu2.flash_dir = "kart/flash/cpu2";
//   cfg.cm.flash_dir = "kart/flash/cm";
//   F28388d dev(cfg);
//   dev.cpu1().on_sci_tx = ...;        // SCI A-D, whichever C28x core owns them (CPUSEL5)
//   dev.cm().on_uart_tx = ...;         // the CM's UART0
//   dev.power_on();
//   dev.run_for(10 * kPsPerMs);
// The intermediate steps stay as they were: c28x_dual (CPU1 + CPU2, M3), cpu1_cm (CPU1 + CM, M4).
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "dt/soc/f28388d/cm.hpp"
#include "dt/soc/f28388d/cpu1.hpp"
#include "dt/soc/f28388d/cpu2.hpp"
#include "dt/soc/f28388d/shared_c28x.hpp"

namespace dt::soc::f28388d {

enum class CoreId { Cpu1, Cpu2, Cm };

struct F28388dConfig {
  Cpu1Config cpu1;
  Cpu2Config cpu2;
  CmConfig cm;
  uint64_t sync_ps = 1000000;   // slice length (ps): how often the three cores meet
};

// What power_on found: CPU1 needs firmware; CPU2 and the CM may be booted another way
// (CPU2 from the message RAM, the CM over IPC) or not used.
struct PowerOnReport {
  std::string cpu1, cpu2, cm;   // empty = firmware found, otherwise why not
};

class F28388d {
 public:
  explicit F28388d(F28388dConfig cfg = {});

  Cpu1& cpu1() { return *cpu1_; }
  Cpu2& cpu2() { return *cpu2_; }
  Cm& cm() { return *cm_; }
  SharedC28x& shared() { return shared_; }
  uint64_t sync_ps() const { return sync_ps_; }
  void set_sync_ps(uint64_t ps) { sync_ps_ = ps ? ps : 1; }

  // Power on all three: firmware from each flash folder; CPU2 and the CM stay in reset until
  // CPU1 releases them. Returns false when CPU1 has no firmware.
  bool power_on(PowerOnReport* rep = nullptr);
  bool cpu2_running() const { return cpu2_running_; }

  // Run all three `ps` picoseconds. Stops early when every core stopped or is held.
  uint64_t run_for(uint64_t ps);
  // Run until pred() (checked after every slice) or max_ps elapsed.
  bool run_until(const std::function<bool()>& pred, uint64_t max_ps);
  uint64_t now_ps() const { return now_; }
  // Let time pass without running any core (the board holds XRSn low): the clocks of all three
  // move to `ps`, nothing executes [M7, A-XRS1]. No effect when `ps` is not in the future.
  void skip_to(uint64_t ps);
  double now_s() const { return double(now_) / double(c2000::kPsPerS); }

  // Debugger run control, one core at a time: a halted core stops before its next instruction
  // while the other two run on and time passes for its peripherals [A-DBG1]. continue lets it
  // run from where it stopped; a C28x core that was in IDLE leaves it, the CM's WFI stays
  // (cortex_m4f debug) [A-DBG2]. A halt survives a reset of the core: it stops at the first
  // instruction after it, on all three cores.
  // Steps and breakpoints: cpu1().cpu().debug_*, cpu2().cpu().debug_*, cm().core().debug_*
  // (the same functions on both kinds of core), between run_for calls or from on_debug_halt.
  void debug_halt(CoreId c, bool notify = true);   // takes effect at once; notify: on_debug_halt follows
  void debug_continue(CoreId c);
  bool debug_halted(CoreId c) const;
  // Called in run_for when a core has halted (request, breakpoint, step done), with that core's
  // time in ps. The device stands still while the call blocks: the other cores are at most one
  // slice (sync_ps) away. A core resumed inside the call goes on in the same slice.
  std::function<void(CoreId, uint64_t t_ps)> on_debug_halt;

  // The board reacts to a bus access of a C28x core before that core's next instruction: called in
  // an access (the SystemC wrapper, when an EMIF cycle changed something on the board, such as an
  // interrupt line), request_sync ends the core's run after the instruction and on_sync follows
  // with the core's time in ps; then the core goes on in the same slice [A-XI5].
  void request_sync();
  std::function<void(uint64_t t_ps)> on_sync;

  // Events of the three cores: f28388d_cpu1 / f28388d_cpu1_c28x, f28388d_cpu2 /
  // f28388d_cpu2_c28x, f28388d_cm / f28388d_cm_m4 / f28388d_cm_uart0.
  void set_event_sink(dt::obs::EventSink s);

 private:
  void on_cpu2_reset(bool hold);
  void on_cm_reset(bool hold);
  bool all_stopped() const;
  SharedC28x shared_;
  uint64_t sync_ps_;
  std::unique_ptr<Cpu1> cpu1_;
  std::unique_ptr<Cpu2> cpu2_;
  std::unique_ptr<Cm> cm_;
  uint64_t now_ = 0;
  bool cpu2_running_ = false;
  // debugger: halts already reported through on_debug_halt, per core
  uint64_t halts_seen_[3] = {};
  c2000::DeviceBase* running_ = nullptr;   // the C28x core in run_core
  bool sync_req_ = false;
  template <class Unit> void run_unit(Unit& u, uint64_t t);
  template <class Unit, class Core> void run_core(Unit& u, Core& k, CoreId id, uint64_t t);
  template <class Unit, class Core> void after_halt(Unit& u, Core& k, CoreId id, uint64_t t);
  bool report_halt(CoreId id, uint64_t count, uint64_t t_ps);
};

}  // namespace dt::soc::f28388d
