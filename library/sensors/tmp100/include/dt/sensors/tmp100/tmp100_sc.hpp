// SPDX-License-Identifier: Apache-2.0
// TI TMP100 SystemC/TLM-2.0 component.
//
// Ports (all optional, bind only what the board uses):
//   i2c      TLM-2.0 target socket on the i2c_link (dt/iface/i2c_link.hpp), from i2c_bus.slaves
//            or straight from one master (rule I2C6)
//   temp_in  analog in, degC: die temperature from the test system; overrides the temp_* params
//
// The TMP100 has no ALERT pin [DS pin table]; the ALERT function is read over I2C
// (OS/ALERT bit, SMBus alert response) and is visible to the test system through
// alert_active() and the "alert" event. The behaviour lives in Core (tmp100_core.hpp).
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <string>
#include <utility>
#include <vector>

#include "dt/common/signal.hpp"
#include "dt/iface/i2c_link.hpp"
#include "dt/obs/hub.hpp"
#include "dt/sensors/tmp100/tmp100_core.hpp"

namespace dt::sensors::tmp100 {

// One field per manifest parameter (manifest.yaml is the reference).
struct Params {
  Config core;                         // add0, add1, conversion time, offset, noise, limits
  std::string temp_mode = "static";    // static | ramp | profile
  double temp_c = 25.0;                // static value, or ramp start
  double ramp_c_per_s = 0.0;
  std::vector<std::pair<double, double>> profile;   // (time_s, degC)
};

class Tmp100 : public sc_core::sc_module {
 public:
  tlm_utils::simple_target_socket_optional<Tmp100> i2c;
  dt::common::AnalogInPort temp_in;

  SC_HAS_PROCESS(Tmp100);
  explicit Tmp100(sc_core::sc_module_name name, const Params& p = Params{});

  // ---- test-system hooks (same simulation clock) ----------------------------------------
  Core& core() { return core_; }
  TemperatureStimulus& stimulus() { core_.advance(now_s()); return core_.stimulus(); }
  void set_temperature(double c) { core_.set_temperature(c, now_s()); }
  void set_offset(double c) { core_.set_offset(c, now_s()); }
  void set_noise(double c_rms, uint32_t seed) { core_.advance(now_s()); core_.set_noise(c_rms, seed); }
  bool alert_active() { core_.advance(now_s()); return core_.alert_active(); }
  double temperature_register_c() { core_.advance(now_s()); return core_.temperature_c(); }
  uint8_t address() const { return core_.address(); }

  void set_event_sink(dt::obs::EventSink s) { core_.publisher().set_local_sink(std::move(s)); }
  dt::obs::Publisher& publisher() { return core_.publisher(); }

 private:
  static double now_s() { return sc_core::sc_time_stamp().to_seconds(); }
  void b_transport(tlm::tlm_generic_payload& gp, sc_core::sc_time& delay);
  void conversion_thread();
  void temp_in_method();
  void end_of_elaboration() override;

  Core core_;
  sc_core::sc_event kick_;
};

}  // namespace dt::sensors::tmp100
