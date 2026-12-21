// SPDX-License-Identifier: Apache-2.0
// TI TPS3808G01 SystemC component (voltage supervisor / reset generator).
//
// Ports (all optional, bind only what the board uses):
//   rst        reset out (C3): true while RESET is low. Wire it to a reset input of a CPU/SoC
//              model, e.g. tm4c123_sysctl.ext_reset; several sources: via irq_or
//   reset_n    net: the RESET pin itself, open drain. Drives Low while asserted, HiZ otherwise.
//              With reset_pullup the board pull-up (10 kOhm..1 MOhm, DS pin table) is part of
//              the model, so other open-drain resets (LTC6993 output, a button) can share it
//   mr         net: the MR pin. The internal 90 kOhm pull-up to VDD is always driven; a button
//              or another part pulling it Low holds RESET
//   mr_assert  reset in (C3): true = MR held low. For sources with C3 polarity (reset_button.rst)
//   vmon       analog in, V: the monitored rail; SENSE = vmon x R2 / (R1 + R2)
//   sense      analog in, V: the SENSE pin itself (no divider); wins over vmon
//   vdd        analog in, V: supply of the TPS3808
//
// The behaviour lives in Core (tps3808_core.hpp); this class only moves values across.
#pragma once

#include <systemc>

#include "dt/common/net.hpp"
#include "dt/common/signal.hpp"
#include "dt/obs/hub.hpp"
#include "dt/supervisors/tps3808/tps3808_core.hpp"

namespace dt::supervisors::tps3808 {

// One field per manifest parameter (manifest.yaml is the reference).
struct Params {
  Config core;                 // threshold, divider, CT, timing, supply
  bool reset_pullup = true;    // board pull-up resistor on RESET is part of the model
};

class Tps3808 : public sc_core::sc_module {
 public:
  dt::common::SignalOutPort rst;
  dt::common::NetPort reset_n;
  dt::common::NetPort mr;
  dt::common::SignalInPort mr_assert;
  dt::common::AnalogInPort vmon;
  dt::common::AnalogInPort sense;
  dt::common::AnalogInPort vdd;

  SC_HAS_PROCESS(Tps3808);
  explicit Tps3808(sc_core::sc_module_name name, const Params& p = Params{});

  // ---- test-system hooks (same simulation clock) ----------------------------------------
  void set_vmon(double v) { core_.set_vmon(v, now_s()); changed(); }
  void set_sense(double v) { core_.set_sense(v, now_s()); changed(); }
  void set_vdd(double v) { core_.set_vdd(v, now_s()); changed(); }
  void set_mr(bool held) { mr_hook_ = held; apply_mr(); }   // true = MR pin held low
  void press_mr() { set_mr(true); }
  void release_mr() { set_mr(false); }
  bool reset_asserted() { core_.advance(now_s()); return core_.reset_asserted(); }
  unsigned reset_count() { core_.advance(now_s()); return core_.reset_count(); }
  Cause cause() { core_.advance(now_s()); return core_.cause(); }
  Core& core() { return core_; }

  void set_event_sink(dt::obs::EventSink s) { core_.publisher().set_local_sink(std::move(s)); }
  dt::obs::Publisher& publisher() { return core_.publisher(); }

 private:
  static double now_s() { return sc_core::sc_time_stamp().to_seconds(); }
  void end_of_elaboration() override;
  void start_of_simulation() override;
  void run();
  void vmon_method();
  void sense_method();
  void vdd_method();
  void mr_method();
  void apply_mr();
  void changed();
  void drive();

  Params p_;
  Core core_;
  bool mr_hook_ = false, mr_net_low_ = false, mr_sig_ = false;
  int rst_drv_ = -1, pullup_drv_ = -1, mr_drv_ = -1;
  int last_ = -1;   // last driven output, -1 = never
  sc_core::sc_event kick_, out_ev_;
};

}  // namespace dt::supervisors::tps3808
