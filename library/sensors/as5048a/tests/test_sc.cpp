// SystemC/TLM tests for the AS5048A component: frame-level socket,
// signal-level SPI (CPOL 0 and 1), PWM output, analog angle input, events.
#include <systemc>
#include <tlm_utils/simple_initiator_socket.h>

#include <vector>

#include "dt/sensors/as5048a/as5048a_sc.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::sensors::as5048a;

struct Bench : sc_module {
  // Frame-level device
  tlm_utils::simple_initiator_socket<Bench> sock{"sock"};
  As5048a enc_tlm;
  // Signal-level device
  sc_signal<bool> cs_n{"cs_n", true}, clk{"clk"}, mosi{"mosi"}, miso{"miso"}, pwm{"pwm"};
  sc_signal<double> angle{"angle"};
  As5048a enc_pin;
  std::vector<dt::obs::Event> events;

  static Params tlm_params() { Params p; p.angle_deg = 90.0; return p; }
  SC_HAS_PROCESS(Bench);
  explicit Bench(sc_module_name n) : sc_module(n), enc_tlm("enc_tlm", tlm_params()), enc_pin("enc_pin") {
    sock.bind(enc_tlm.spi);
    enc_pin.cs_n(cs_n); enc_pin.sclk(clk); enc_pin.mosi(mosi); enc_pin.miso(miso);
    enc_pin.pwm(pwm); enc_pin.angle_in(angle);
    auto sink = [this](const dt::obs::Event& e) { events.push_back(e); };
    enc_tlm.set_event_sink(sink);
    enc_pin.set_event_sink(sink);
    SC_THREAD(run);
  }

  uint16_t tlm_frame(uint16_t w, double sclk_hz = 1e6) {
    unsigned char buf[2] = {static_cast<unsigned char>(w >> 8), static_cast<unsigned char>(w)};
    tlm::tlm_generic_payload gp;
    dt::iface::SpiFrameExtension ext;
    ext.bits = 16;
    ext.sclk_hz = sclk_hz;
    gp.set_command(tlm::TLM_IGNORE_COMMAND);
    gp.set_data_ptr(buf);
    gp.set_data_length(2);
    gp.set_extension(&ext);
    sc_time delay = SC_ZERO_TIME;
    sock->b_transport(gp, delay);
    gp.clear_extension(&ext);
    CHECK(gp.is_response_ok());
    wait(delay + sc_time(1, SC_US));
    return static_cast<uint16_t>((buf[0] << 8) | buf[1]);
  }

  // Bit-banged SPI master, 1 MHz. cpol=0 -> mode 1, cpol=1 -> mode 2.
  uint16_t pin_frame(uint16_t w, bool cpol, double tl_us = 0.5) {
    const sc_time half(0.5, SC_US);
    clk.write(cpol);
    wait(1, SC_US);
    cs_n.write(false);
    wait(tl_us, SC_US);
    uint16_t in = 0;
    for (int i = 15; i >= 0; --i) {
      const bool b = (w >> i) & 1;
      if (!cpol) {             // mode 1: rising = shift out, falling = sample
        clk.write(true); mosi.write(b); wait(half);
        in = (in << 1) | miso.read(); clk.write(false); wait(half);
      } else {                 // mode 2: falling = sample, rising = shift out
        mosi.write(b); wait(half);
        in = (in << 1) | miso.read(); clk.write(false); wait(half);
        clk.write(true);
      }
    }
    wait(0.2, SC_US);
    cs_n.write(true);
    wait(1, SC_US);
    return in;
  }

  sc_time measure_pwm_high() {
    wait(pwm.posedge_event());
    const sc_time t0 = sc_time_stamp();
    wait(pwm.negedge_event());
    return sc_time_stamp() - t0;
  }

  void run() {
    angle.write(90.0);
    wait(11, SC_MS);  // past the 10 ms start-up time

    // --- frame-level read of the angle (90 deg -> 0x1000 + PAR = 0x9000)
    tlm_frame(0xFFFF);
    CHECK_EQ(tlm_frame(0x0000), 0x9000);
    // --- TCLK violation is reported (20 MHz > 10 MHz)
    events.clear();
    tlm_frame(0xC000, 20e6);
    bool saw_tclk = false;
    for (auto& e : events) saw_tclk |= e.type == "timing_violation" && e.data["parameter"] == "TCLK";
    CHECK(saw_tclk);

    // --- signal-level, mode 1 (CPOL=0) and mode 2 (CPOL=1)
    pin_frame(0xFFFF, false);
    CHECK_EQ(pin_frame(0x0000, false), 0x9000);
    CHECK_EQ(pin_frame(0x0000, false), 0x0000);   // NOP reply
    pin_frame(0xFFFF, true);
    CHECK_EQ(pin_frame(0xC000, true), 0x9000);
    // --- analog angle input drives the angle
    angle.write(45.0);
    wait(1, SC_US);
    pin_frame(0xFFFF, false);
    CHECK_EQ(pin_frame(0xC000, false), 0x8800);
    // --- parity error through pins, then clear error flag
    pin_frame(0xFFFE, false);
    pin_frame(0x4001, false);
    CHECK_EQ(pin_frame(0xC000, false), 0x4004);
    // --- tL violation reported
    events.clear();
    pin_frame(0xC000, false, 0.1);
    bool saw_tl = false;
    for (auto& e : events) saw_tl |= e.type == "timing_violation" && e.data["parameter"] == "tL";
    CHECK(saw_tl);

    // --- PWM: 180 deg -> high = (12 + 4 + 2048) clocks of 1 ms / 4119
    angle.write(180.0);
    measure_pwm_high();  // let the current period finish
    const double high = measure_pwm_high().to_seconds();
    CHECK_NEAR(high, 2064.0 / 4119.0 * 1e-3, 2e-9);
    enc_pin.set_field_state(FieldState::Weak);  // system error -> only Init high
    measure_pwm_high();
    CHECK_NEAR(measure_pwm_high().to_seconds(), 12.0 / 4119.0 * 1e-3, 2e-9);
    sc_stop();
  }
};

int sc_main(int, char*[]) {
  Bench bench("bench");
  sc_start();
  return mt::run_all_already_run();
}
