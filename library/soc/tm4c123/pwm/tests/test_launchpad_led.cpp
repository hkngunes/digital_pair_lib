// SPDX-License-Identifier: Apache-2.0
// Integration: PWM1 -> GPIO port F alternate function 5 -> LaunchPad RGB LED.
// The same register sequence as a TivaWare program (GPIOPinConfigure(GPIO_PF1_M1PWM5) ...):
// the LED channel is lit for the PWM duty fraction of the time.
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include "dt/board_parts/led.hpp"
#include "dt/common/bus.hpp"
#include "dt/soc/tm4c123/gpio/gpio_sc.hpp"
#include "dt/soc/tm4c123/pwm/pwm_sc.hpp"
#include "mini_test.hpp"

using namespace sc_core;
namespace pwm = dt::soc::tm4c123::pwm;
namespace gpio = dt::soc::tm4c123::gpio;

struct Cpu : sc_module {
  tlm_utils::simple_initiator_socket<Cpu> to_pwm{"to_pwm"}, to_gpio{"to_gpio"};
  std::function<void(Cpu&)> program;
  SC_HAS_PROCESS(Cpu);
  explicit Cpu(sc_module_name n) : sc_module(n) { SC_THREAD(run); }
  uint32_t acc(tlm_utils::simple_initiator_socket<Cpu>& s, bool wr, uint32_t off, uint32_t v) {
    tlm::tlm_generic_payload gp;
    unsigned char buf[4];
    dt::common::store_le(buf, 4, v);
    dt::common::make_access(gp, wr ? tlm::TLM_WRITE_COMMAND : tlm::TLM_READ_COMMAND, off, buf, 4);
    sc_time d(10, SC_NS);
    s->b_transport(gp, d);
    wait(d);
    CHECK_EQ(gp.get_response_status(), tlm::TLM_OK_RESPONSE);
    return static_cast<uint32_t>(dt::common::load_le(buf, 4));
  }
  void pw(uint32_t o, uint32_t v) { acc(to_pwm, true, o, v); }
  void gw(uint32_t o, uint32_t v) { acc(to_gpio, true, o, v); }
  uint32_t gr(uint32_t o) { return acc(to_gpio, false, o, 0); }
  void run() { if (program) program(*this); }
};

int sc_main(int, char*[]) {
  pwm::Pwm pwm1("pwm1", pwm::Params{1, 16e6, "edges", "raz"});
  gpio::Params gp;
  gp.port = gpio::PortConfig::tm4c123('F');
  gpio::GpioPort gpiof("gpiof", gp);
  dt::board_parts::RgbLed led("led");
  sc_vector<dt::common::Net> pad("pad", 8);
  for (unsigned i = 0; i < 8; ++i) gpiof.pad[i].bind(pad[i]);
  std::vector<sc_signal<bool>*> din;
  for (unsigned i = 0; i < 8; ++i) { din.push_back(new sc_signal<bool>(("din" + std::to_string(i)).c_str())); gpiof.din[i].bind(*din[i]); }
  led.r.bind(pad[1]); led.b.bind(pad[2]); led.g.bind(pad[3]);
  std::vector<sc_signal<bool>*> pins;
  for (unsigned i = 0; i < 8; ++i) { pins.push_back(new sc_signal<bool>(("pwmpin" + std::to_string(i)).c_str())); pwm1.pwm[i].bind(*pins[i]); }
  gpiof.bind_alt(1, 5, *pins[5]);   // M1PWM5 -> PF1 red
  gpiof.bind_alt(2, 5, *pins[6]);   // M1PWM6 -> PF2 blue
  gpiof.bind_alt(3, 5, *pins[7]);   // M1PWM7 -> PF3 green
  Cpu cpu("cpu");
  cpu.to_pwm.bind(pwm1.bus);
  cpu.to_gpio.bind(gpiof.apb);

  cpu.program = [&](Cpu& c) {
    // GPIOPinTypePWM(GPIO_PORTF_BASE, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3) + GPIOPinConfigure(..M1PWMx)
    c.gw(0x420, c.gr(0x420) | 0x0E);                                  // AFSEL
    c.gw(0x52C, (c.gr(0x52C) & ~0xFFF0u) | 0x5550u);                  // PCTL = 5 on PF1..3
    c.gw(0x51C, c.gr(0x51C) | 0x0E);                                  // DEN
    // Gen 2: red 20 %; gen 3: blue 70 %, green 0 %. 16 MHz PWM clock, 2 kHz.
    const uint32_t G2 = pwm::GEN_BASE + 2 * pwm::GEN_STRIDE, G3 = pwm::GEN_BASE + 3 * pwm::GEN_STRIDE;
    const uint32_t gen_load = (3u << pwm::ACT_LOAD_S);
    c.pw(G2 + pwm::X_GENB, gen_load | (2u << pwm::ACT_CMPBD_S));
    c.pw(G2 + pwm::X_LOAD, 7999);
    c.pw(G2 + pwm::X_CMPB, 7999 - 1600);
    c.pw(G2 + pwm::X_CTL, pwm::XCTL_ENABLE);
    c.pw(G3 + pwm::X_GENA, gen_load | (2u << pwm::ACT_CMPAD_S));
    c.pw(G3 + pwm::X_GENB, gen_load | (2u << pwm::ACT_CMPBD_S));
    c.pw(G3 + pwm::X_LOAD, 7999);
    c.pw(G3 + pwm::X_CMPA, 7999 - 5600);
    c.pw(G3 + pwm::X_CMPB, 7999);
    c.pw(G3 + pwm::X_CTL, pwm::XCTL_ENABLE);
    c.pw(pwm::ENABLE, 0xE0);
    const double t0 = sc_time_stamp().to_seconds();
    const double r0 = led.on_time_s(0), b0 = led.on_time_s(2);
    wait(100, SC_MS);
    const double dt = sc_time_stamp().to_seconds() - t0;
    CHECK_NEAR((led.on_time_s(0) - r0) / dt, 0.20, 0.002);
    CHECK_NEAR((led.on_time_s(2) - b0) / dt, 0.70, 0.002);
    CHECK_EQ(led.on_time_s(1), 0.0);
    sc_stop();
  };
  sc_start(1, SC_SEC);
  for (auto* s : din) delete s;
  for (auto* s : pins) delete s;
  return mt::run_all_already_run();
}
