// SPDX-License-Identifier: Apache-2.0
// AS5048A SystemC/TLM-2.0 component.
//
// Ports (all optional, bind only what the board uses):
//   spi       TLM-2.0 target socket, frame-level SPI (see dt/iface/spi_frame.hpp)
//   cs_n, sclk, mosi : signal in  (signal-level SPI)
//   miso      signal out (driven low while CSn is high; real chip is high-Z, see [A-10])
//   pwm       signal out (PWM output)
//   angle_in  analog in, degrees (test system; overrides the angle_* params)
//
// The behaviour lives in Core (as5048a_core.hpp); this class only maps
// simulation time and ports onto it.
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <string>
#include <utility>
#include <vector>

#include "dt/iface/spi_frame.hpp"
#include "dt/obs/event.hpp"
#include "dt/sensors/as5048a/as5048a_core.hpp"

namespace dt::sensors::as5048a {

// One field per manifest parameter (manifest.yaml is the reference).
struct Params {
  Config core;                         // startup_s, direction, otp_*, noise_*, agc, magnitude, pwm_freq_hz
  std::string angle_mode = "static";   // static | constant_speed | profile
  double angle_deg = 0.0;              // static angle, or start angle for constant_speed
  double speed_dps = 0.0;              // constant_speed: degrees per second
  std::vector<std::pair<double, double>> profile;  // profile: (time_s, angle_deg)
  bool pwm_enabled = true;
  bool check_timing = true;            // publish timing_violation events
};

class As5048a : public sc_core::sc_module {
 public:
  template <typename IF>
  using OptionalPort = sc_core::sc_port<IF, 1, sc_core::SC_ZERO_OR_MORE_BOUND>;

  tlm_utils::simple_target_socket_optional<As5048a> spi;
  OptionalPort<sc_core::sc_signal_in_if<bool>> cs_n;
  OptionalPort<sc_core::sc_signal_in_if<bool>> sclk;
  OptionalPort<sc_core::sc_signal_in_if<bool>> mosi;
  OptionalPort<sc_core::sc_signal_inout_if<bool>> miso;
  OptionalPort<sc_core::sc_signal_inout_if<bool>> pwm;
  OptionalPort<sc_core::sc_signal_in_if<double>> angle_in;

  SC_HAS_PROCESS(As5048a);
  explicit As5048a(sc_core::sc_module_name name, const Params& params = Params{});

  // ---- Test-system hooks (same simulation clock) ----------------------------
  Core& core() { return core_; }
  AngleStimulus& stimulus() { return core_.stimulus(); }
  void set_field_state(FieldState s) { core_.set_field_state(s, now_s()); }
  void set_agc(uint8_t v) { core_.set_agc(v, now_s()); }
  void set_magnitude(uint16_t v) { core_.set_magnitude(v, now_s()); }
  void set_cordic_overflow(bool on) { core_.set_cordic_overflow(on, now_s()); }
  void set_noise(double lsb_rms, uint32_t seed) { core_.set_noise(lsb_rms, seed); }

  // ---- Observability ----------------------------------------------------------
  void set_event_sink(dt::obs::EventSink sink);

  // SPI timing limits [DS] Table 7 (minimums). tL and TCSnH are 350 ns while
  // the internal clock runs (normal operation) and 10 ns when it is inactive;
  // the model always checks 350 ns. tH is tCLK/2 (kThMin used if tCLK unknown).
  static constexpr double kTclkMin = 100e-9;   // serial clock period
  static constexpr double kTlMin = 350e-9;     // CSn fall -> first CLK rising edge
  static constexpr double kThMin = 50e-9;      // last CLK fall -> CSn rise (= 100 ns / 2)
  static constexpr double kTcsnhMin = 350e-9;  // CSn high between frames

 private:
  static double now_s() { return sc_core::sc_time_stamp().to_seconds(); }
  void b_transport(tlm::tlm_generic_payload& trans, sc_core::sc_time& delay);
  void spi_pin_thread();
  void pwm_thread();
  void angle_in_thread();
  void drive_miso(bool v);
  void timing_violation(double t_s, const char* what, double actual_s, double min_s);
  void publish(double t_s, const std::string& type, std::map<std::string, std::string> data);

  Params params_;
  Core core_;
  dt::obs::EventSink user_sink_;
  double last_frame_end_s_ = -1.0;  // for TCSnH check
};

}  // namespace dt::sensors::as5048a
