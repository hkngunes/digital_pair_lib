// SPDX-License-Identifier: Apache-2.0
#include "dt/sensors/quadrature_encoder/encoder_sc.hpp"

#include <cmath>

namespace dt::sensors::quadrature_encoder {

using namespace sc_core;

QuadratureEncoder::QuadratureEncoder(sc_module_name name, const Params& p)
    : sc_module(name), a("a"), b("b"), idx("idx"), a_pad("a_pad"), b_pad("b_pad"), idx_pad("idx_pad"),
      speed_rpm("speed_rpm"), angle_deg("angle_deg"),
      core_(Config{p.lines, p.index, p.reverse, p.angle0_deg}), pub_(basename()) {
  SC_THREAD(run);
  SC_THREAD(speed_input);
}

void QuadratureEncoder::end_of_elaboration() {
  if (a_pad.size() > 0) id_a_ = a_pad->register_driver(std::string(name()) + ".a");
  if (b_pad.size() > 0) id_b_ = b_pad->register_driver(std::string(name()) + ".b");
  if (idx_pad.size() > 0) id_i_ = idx_pad->register_driver(std::string(name()) + ".idx");
}

void QuadratureEncoder::start_of_simulation() {
  last_ = core_.outputs();
  last_.a = !last_.a; last_.b = !last_.b; last_.idx = !last_.idx;  // force the first drive
  drive();
}

void QuadratureEncoder::drive() {
  using dt::common::Drive;
  const Outputs o = core_.outputs();
  auto lvl = [](bool v) { return v ? Drive::High : Drive::Low; };
  if (o.a != last_.a) { dt::common::write_if_bound(a, o.a); if (id_a_ >= 0) a_pad->drive(id_a_, lvl(o.a)); }
  if (o.b != last_.b) { dt::common::write_if_bound(b, o.b); if (id_b_ >= 0) b_pad->drive(id_b_, lvl(o.b)); }
  if (o.idx != last_.idx) { dt::common::write_if_bound(idx, o.idx); if (id_i_ >= 0) idx_pad->drive(id_i_, lvl(o.idx)); }
  last_ = o;
  dt::common::write_if_bound(angle_deg, core_.angle_deg(now()));
  if (pub_.enabled(dt::obs::Level::Trace))
    pub_.emit(now(), "encoder_step", {{"count", std::to_string(core_.count())}}, dt::obs::Level::Trace);
}

void QuadratureEncoder::set_speed_rpm(double rpm) {
  core_.set_speed_rpm(rpm, now());
  pub_.emit(now(), "encoder_speed", {{"rpm", std::to_string(rpm)}}, dt::obs::Level::Debug);
  kick_.notify(SC_ZERO_TIME);
}

void QuadratureEncoder::set_angle_deg(double deg) {
  core_.set_angle_deg(deg, now());
  drive();
  kick_.notify(SC_ZERO_TIME);
}

void QuadratureEncoder::move_to_deg(double deg, double duration_s) {
  core_.move_to_deg(deg, duration_s, now());
  kick_.notify(SC_ZERO_TIME);
}

void QuadratureEncoder::run() {
  while (true) {
    const double t = now();
    const double ne = core_.next_edge(t);
    if (ne == Core::kInf) { wait(kick_); continue; }
    if (ne > t) {
      // Wait on the picosecond grid; at least one resolution step so time always moves.
      const double dt = std::max(ne - t, 1e-12);
      wait(sc_time(dt, SC_SEC), kick_);
      continue;
    }
    if (core_.advance(now())) drive();
    else wait(sc_time(1, SC_PS));   // rounding guard
  }
}

void QuadratureEncoder::speed_input() {
  if (speed_rpm.size() == 0) return;
  while (true) {
    set_speed_rpm(speed_rpm->read());
    wait(speed_rpm->value_changed_event());
  }
}

}  // namespace dt::sensors::quadrature_encoder
