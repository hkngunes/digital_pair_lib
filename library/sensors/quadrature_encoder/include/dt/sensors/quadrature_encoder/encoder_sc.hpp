// SPDX-License-Identifier: Apache-2.0
// Generic quadrature encoder as a SystemC stimulus component (test system / board part).
//
// Ports (all optional):
//   a, b, idx              signal out: channel levels (S1), for direct QEI/test binding
//   a_pad, b_pad, idx_pad  net: push-pull drive of the board wires (S2), e.g. gpiod.pad[6]
//   speed_rpm              analog in (rpm): if bound, the shaft follows this speed (A1)
//   angle_deg              analog out (deg): shaft angle, updated on every count change
//
// Test-system API (call from any SystemC thread): set_speed_rpm, set_angle_deg, move_to_deg.
#pragma once

#include <systemc>

#include "dt/common/net.hpp"
#include "dt/common/signal.hpp"
#include "dt/obs/hub.hpp"
#include "dt/sensors/quadrature_encoder/encoder_core.hpp"

namespace dt::sensors::quadrature_encoder {

struct Params {
  uint32_t lines = 1024;
  bool index = true;
  bool reverse = false;
  double angle0_deg = 0.0;
};

class QuadratureEncoder : public sc_core::sc_module {
 public:
  dt::common::SignalOutPort a, b, idx;
  dt::common::NetPort a_pad, b_pad, idx_pad;
  dt::common::AnalogInPort speed_rpm;
  dt::common::AnalogOutPort angle_deg;

  SC_HAS_PROCESS(QuadratureEncoder);
  explicit QuadratureEncoder(sc_core::sc_module_name name, const Params& p = Params{});

  void set_speed_rpm(double rpm);
  void set_angle_deg(double deg);
  void move_to_deg(double deg, double duration_s);
  Core& core() { return core_; }
  void set_event_sink(dt::obs::EventSink s) { pub_.set_local_sink(std::move(s)); }

 private:
  static double now() { return sc_core::sc_time_stamp().to_seconds(); }
  void end_of_elaboration() override;
  void start_of_simulation() override;
  void drive();
  void run();
  void speed_input();

  Core core_;
  Outputs last_;
  int id_a_ = -1, id_b_ = -1, id_i_ = -1;
  sc_core::sc_event kick_;
  dt::obs::Publisher pub_;
};

}  // namespace dt::sensors::quadrature_encoder
