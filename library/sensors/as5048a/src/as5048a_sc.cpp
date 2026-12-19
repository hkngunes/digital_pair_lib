// SPDX-License-Identifier: Apache-2.0
#include "dt/sensors/as5048a/as5048a_sc.hpp"

#include <stdexcept>

namespace dt::sensors::as5048a {

using sc_core::sc_time;
using sc_core::SC_SEC;

As5048a::As5048a(sc_core::sc_module_name name, const Params& params)
    : sc_module(name), spi("spi"), cs_n("cs_n"), sclk("sclk"), mosi("mosi"), miso("miso"),
      pwm("pwm"), angle_in("angle_in"), params_(params), core_(params.core) {
  if (params.angle_mode == "static") {
    core_.stimulus().set_static(params.angle_deg);
  } else if (params.angle_mode == "constant_speed") {
    core_.stimulus().set_constant_speed(params.angle_deg, params.speed_dps);
  } else if (params.angle_mode == "profile") {
    core_.stimulus().set_profile(params.profile);
  } else {
    throw std::invalid_argument(std::string(this->name()) + ".angle_mode: '" + params.angle_mode +
                                "' is not valid; expected static, constant_speed or profile");
  }
  core_.set_event_sink(nullptr, this->name());
  spi.register_b_transport(this, &As5048a::b_transport);
  SC_THREAD(spi_pin_thread);
  SC_THREAD(pwm_thread);
  SC_THREAD(angle_in_thread);
}

void As5048a::set_event_sink(dt::obs::EventSink sink) {
  user_sink_ = sink;
  core_.set_event_sink(std::move(sink), name());
}

void As5048a::publish(double t_s, const std::string& type, std::map<std::string, std::string> data) {
  if (user_sink_) user_sink_(dt::obs::Event{t_s, name(), type, std::move(data)});
}

void As5048a::timing_violation(double t_s, const char* what, double actual_s, double min_s) {
  if (!params_.check_timing) return;
  // [A-11] The datasheet gives minimum times but not what the chip does when
  // they are violated, so the model only reports them; data is still accepted.
  publish(t_s, "timing_violation", {{"parameter", what},
                                    {"actual_ns", std::to_string(actual_s * 1e9)},
                                    {"min_ns", std::to_string(min_s * 1e9)}});
}

// ------------------------------------------------------- frame-level SPI ----
void As5048a::b_transport(tlm::tlm_generic_payload& trans, sc_time& delay) {
  auto* ext = trans.get_extension<dt::iface::SpiFrameExtension>();
  unsigned char* data = trans.get_data_ptr();
  const unsigned len = trans.get_data_length();
  const unsigned n = (ext && ext->bits) ? ext->bits : len * 8;
  if (data == nullptr || (n + 7) / 8 > len) {
    trans.set_response_status(tlm::TLM_GENERIC_ERROR_RESPONSE);
    return;
  }
  const double sclk_hz = ext ? ext->sclk_hz : 0.0;
  const double t_begin = (sc_core::sc_time_stamp() + delay).to_seconds();
  if (last_frame_end_s_ >= 0.0 && t_begin - last_frame_end_s_ < kTcsnhMin)
    timing_violation(t_begin, "TCSnH", t_begin - last_frame_end_s_, kTcsnhMin);
  if (sclk_hz > 0.0 && 1.0 / sclk_hz < kTclkMin)
    timing_violation(t_begin, "TCLK", 1.0 / sclk_hz, kTclkMin);

  const uint16_t out = core_.begin_frame(t_begin);
  uint32_t mosi_acc = 0;
  for (unsigned i = 0; i < n; ++i) {
    unsigned char& byte = data[i / 8];
    const unsigned shift = 7 - (i % 8);
    mosi_acc = (mosi_acc << 1) | ((byte >> shift) & 1u);
    const unsigned bit = i < kFrameBits ? ((out >> (kFrameBits - 1 - i)) & 1u) : 0u;
    byte = static_cast<unsigned char>((byte & ~(1u << shift)) | (bit << shift));
  }
  if (sclk_hz > 0.0) delay += sc_time(n / sclk_hz, SC_SEC);
  const double t_end = (sc_core::sc_time_stamp() + delay).to_seconds();
  core_.end_frame(mosi_acc, n, t_end);
  last_frame_end_s_ = t_end;
  trans.set_response_status(tlm::TLM_OK_RESPONSE);
}

// ------------------------------------------------------ signal-level SPI ----
void As5048a::drive_miso(bool v) {
  if (miso.size()) miso->write(v);
}

void As5048a::spi_pin_thread() {
  if (!cs_n.size() || !sclk.size() || !mosi.size()) return;  // signal-level SPI not used
  drive_miso(false);
  wait(sc_core::SC_ZERO_TIME);  // let the testbench set initial pin levels
  while (true) {
    if (cs_n->read()) wait(cs_n->negedge_event());
    const double t_fall = now_s();
    if (last_frame_end_s_ >= 0.0 && t_fall - last_frame_end_s_ < kTcsnhMin)
      timing_violation(t_fall, "TCSnH", t_fall - last_frame_end_s_, kTcsnhMin);

    const uint16_t out = core_.begin_frame(t_fall);
    unsigned out_idx = 0, n = 0;
    uint32_t in = 0;
    double last_rise = -1.0, last_fall = -1.0, tclk = -1.0;
    bool first_edge = true;
    // [DS] MOSI is read on the falling CLK edge, MISO written on the rising
    // edge; Figure 5 shows CLK low at CSn fall (SPI mode 1). [A-10] If CLK
    // idles high at CSn fall (CPOL=1), the MSB is put on MISO at CSn fall so a
    // mode-2 master can sample it on the first edge.
    if (sclk->read()) drive_miso(((out >> (kFrameBits - 1 - out_idx++)) & 1u) != 0);

    while (true) {
      wait(sclk->value_changed_event() | cs_n->posedge_event());
      if (cs_n->read()) break;
      const double t = now_s();
      if (first_edge) {
        if (t - t_fall < kTlMin) timing_violation(t, "tL", t - t_fall, kTlMin);
        first_edge = false;
      }
      if (sclk->read()) {  // rising edge: shift out next bit
        if (last_rise >= 0.0) {
          tclk = t - last_rise;
          if (tclk < kTclkMin) timing_violation(t, "TCLK", tclk, kTclkMin);
        }
        last_rise = t;
        const bool bit = out_idx < kFrameBits && ((out >> (kFrameBits - 1 - out_idx)) & 1u);
        ++out_idx;
        drive_miso(bit);
      } else {  // falling edge: sample MOSI
        in = (in << 1) | (mosi->read() ? 1u : 0u);
        ++n;
        last_fall = t;
      }
    }
    const double t_rise = now_s();
    // [DS] tH >= tCLK / 2 (rev 1.3); with an unknown clock period the
    // minimum clock period is used (100 ns / 2 = 50 ns).
    const double th_min = tclk > 0.0 ? tclk / 2.0 : kThMin;
    if (last_fall >= 0.0 && t_rise - last_fall < th_min)
      timing_violation(t_rise, "tH", t_rise - last_fall, th_min);
    core_.end_frame(in, n, t_rise);
    last_frame_end_s_ = t_rise;
    drive_miso(false);
  }
}

// ------------------------------------------------------------------- PWM ----
void As5048a::pwm_thread() {
  if (!pwm.size() || !params_.pwm_enabled) return;
  while (true) {
    const PwmTiming p = core_.pwm_timing(now_s());
    const sc_time period(p.period_s, SC_SEC);
    const sc_time high(p.high_s(), SC_SEC);
    pwm->write(true);
    wait(high);
    pwm->write(false);
    wait(period - high);
  }
}

// ------------------------------------------------------- analog angle in ----
void As5048a::angle_in_thread() {
  if (!angle_in.size()) return;
  while (true) {
    core_.stimulus().set_static(angle_in->read());
    publish(now_s(), "analog_in", {{"port", "angle_in"}, {"value_deg", std::to_string(angle_in->read())}});
    wait(angle_in->value_changed_event());
  }
}

}  // namespace dt::sensors::as5048a
