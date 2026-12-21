// SPDX-License-Identifier: Apache-2.0
// Generic hot-swap controller / eFuse SystemC component (defaults: TI TPS2420).
//
// Ports (all optional, bind only what the board uses):
//   en           net in: the EN pin. With en_active_low a Low wire enables the part; a wire
//                nobody drives counts as disabled (EN is pulled towards VIN inside) [H-1]
//   en_assert    signal in: true = enable requested (polarity-free, for GPIO models)
//   vin          analog in, V: input rail; not bound -> vin_v
//   iload        analog in, A: current the load draws; not bound -> iload_a
//   vout         analog out, V: output rail (0 while off), for downstream parts (TPS3808 vmon...)
//   imon         analog out, V: IMON pin voltage across imon_r_ohm (to an ADC input)
//   pg_n         net out: PG pin, open drain, Low while power is good (with pg_pullup)
//   flt_n        net out: FLT pin, open drain, Low after a fault (with flt_pullup)
//   power_good   signal out: true while power is good (polarity-free)
//   fault        signal out: true while FLT is asserted (polarity-free, e.g. to an irq input)
//
// The behaviour lives in Core (hot_swap_core.hpp); this class only moves values across.
#pragma once

#include <systemc>

#include "dt/common/net.hpp"
#include "dt/common/signal.hpp"
#include "dt/obs/hub.hpp"
#include "dt/power/hot_swap/hot_swap_core.hpp"

namespace dt::power::hot_swap {

// One field per manifest parameter (manifest.yaml is the reference).
struct Params {
  Config core;
  bool pg_pullup = true;    // board pull-up on PG is part of the model
  bool flt_pullup = true;   // board pull-up on FLT is part of the model
  bool pg_active_low = true;    // PG pin Low = good (TPS2420)
  bool flt_active_low = true;   // FLT pin Low = fault (TPS2420)
};

class HotSwap : public sc_core::sc_module {
 public:
  dt::common::NetPort en;
  dt::common::SignalInPort en_assert;
  dt::common::AnalogInPort vin;
  dt::common::AnalogInPort iload;
  dt::common::AnalogOutPort vout;
  dt::common::AnalogOutPort imon;
  dt::common::NetPort pg_n;
  dt::common::NetPort flt_n;
  dt::common::SignalOutPort power_good;
  dt::common::SignalOutPort fault;

  SC_HAS_PROCESS(HotSwap);
  explicit HotSwap(sc_core::sc_module_name name, const Params& p = Params{});

  // ---- test-system hooks (same simulation clock) ------------------------------------------
  void set_enable(bool on) { en_hook_ = on; apply_enable(); }
  void set_vin(double v) { core_.set_vin(v, now_s()); changed(); }
  void set_iload(double a) { core_.set_iload(a, now_s()); changed(); }
  void set_overtemp(bool hot) { core_.set_overtemp(hot, now_s()); changed(); }
  bool power_good_now() { core_.advance(now_s()); return core_.power_good(); }
  bool fault_now() { core_.advance(now_s()); return core_.fault(); }
  State state() { core_.advance(now_s()); return core_.state(); }
  Core& core() { return core_; }

  void set_event_sink(dt::obs::EventSink s) { core_.publisher().set_local_sink(std::move(s)); }
  dt::obs::Publisher& publisher() { return core_.publisher(); }

 private:
  static double now_s() { return sc_core::sc_time_stamp().to_seconds(); }
  void end_of_elaboration() override;
  void start_of_simulation() override;
  void run();
  void en_method();
  void analog_method();
  void apply_enable();
  bool enable_request() const;
  void changed();
  void drive();

  Params p_;
  Core core_;
  bool en_hook_ = true, en_pin_ok_ = true, en_sig_ok_ = true;
  int pg_drv_ = -1, pg_pu_ = -1, flt_drv_ = -1, flt_pu_ = -1;
  int last_pg_ = -1, last_flt_ = -1;
  double last_vout_ = -1, last_imon_ = -1;
  sc_core::sc_event kick_, out_ev_;
};

}  // namespace dt::power::hot_swap
