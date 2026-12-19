// SPDX-License-Identifier: Apache-2.0
// SystemC scenario: LaunchPad RGB LED dimming on PWM1 (M1PWM5 = PF1 red, M1PWM6 = PF2 blue,
// M1PWM7 = PF3 green), done with TivaWare-style register writes through the TLM socket.
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include <vector>

#include "dt/common/bus.hpp"
#include "dt/soc/tm4c123/pwm/pwm_sc.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::soc::tm4c123::pwm;

struct Cpu : sc_module {
  tlm_utils::simple_initiator_socket<Cpu> sock{"sock"};
  sc_signal<bool>* clk_en = nullptr;
  std::function<void(Cpu&)> program;
  SC_HAS_PROCESS(Cpu);
  explicit Cpu(sc_module_name n) : sc_module(n) { SC_THREAD(run); }
  tlm::tlm_response_status access(bool write, uint32_t off, uint32_t& v) {
    tlm::tlm_generic_payload gp;
    unsigned char buf[4];
    dt::common::store_le(buf, 4, v);
    dt::common::make_access(gp, write ? tlm::TLM_WRITE_COMMAND : tlm::TLM_READ_COMMAND, off, buf, 4);
    sc_time d = sc_time(10, SC_NS);
    sock->b_transport(gp, d);
    wait(d);
    if (!write) v = static_cast<uint32_t>(dt::common::load_le(buf, 4));
    return gp.get_response_status();
  }
  void w(uint32_t off, uint32_t v) { access(true, off, v); }
  uint32_t r(uint32_t off) { uint32_t v = 0; access(false, off, v); return v; }
  void run() { if (program) program(*this); }
};

struct EdgeLog : sc_module {
  sc_in<bool> in{"in"};
  std::vector<double> rises, falls;
  SC_HAS_PROCESS(EdgeLog);
  explicit EdgeLog(sc_module_name n) : sc_module(n) { SC_METHOD(on); sensitive << in; dont_initialize(); }
  void on() { (in.read() ? rises : falls).push_back(sc_time_stamp().to_seconds()); }
};

struct Counter : sc_module {
  sc_in<bool> in{"in"};
  int rises = 0;
  SC_HAS_PROCESS(Counter);
  explicit Counter(sc_module_name n) : sc_module(n) { SC_METHOD(on); sensitive << in.pos(); dont_initialize(); }
  void on() { ++rises; }
};

int sc_main(int, char*[]) {
  Params p;
  p.index = 1;
  Pwm pwm1("pwm1", p);
  Cpu cpu("cpu");
  cpu.sock.bind(pwm1.bus);

  sc_signal<double> clk("pwm_clk_hz", 0.0);   // sysctl.pwm_clk_hz: 80 MHz / 64 = 1.25 MHz
  sc_signal<bool> clk_en("clk_en", false), rst("rst", false), fault0("fault0", false);
  sc_signal<bool> irq2("irq2"), irqf("irqf"), trig2("trig2");
  std::vector<sc_signal<bool>*> pins;
  std::vector<sc_signal<double>*> duty;
  for (unsigned i = 0; i < kOutputs; ++i) {
    pins.push_back(new sc_signal<bool>(("pin" + std::to_string(i)).c_str()));
    duty.push_back(new sc_signal<double>(("duty" + std::to_string(i)).c_str()));
    pwm1.pwm[i].bind(*pins[i]);
    pwm1.duty[i].bind(*duty[i]);
  }
  pwm1.pwm_clk_hz.bind(clk);
  pwm1.clk_en.bind(clk_en);
  pwm1.reset.bind(rst);
  pwm1.fault_in[0].bind(fault0);
  pwm1.irq_gen[2].bind(irq2);
  pwm1.irq_fault.bind(irqf);
  pwm1.adc_trig[2].bind(trig2);
  EdgeLog red("red");
  red.in.bind(*pins[5]);
  Counter trig_count("trig_count");
  trig_count.in.bind(trig2);

  const uint32_t G2 = GEN_BASE + 2 * GEN_STRIDE, G3 = GEN_BASE + 3 * GEN_STRIDE;
  cpu.program = [&](Cpu& c) {
    // Clock gated: access faults.
    uint32_t v = 0;
    CHECK_EQ(c.access(false, G2 + X_CTL, v), tlm::TLM_GENERIC_ERROR_RESPONSE);
    clk_en.write(true);
    clk.write(1.25e6);
    wait(1, SC_US);
    // Reserved offset reads as zero (raz).
    CHECK_EQ(c.access(false, 0x02C, v), tlm::TLM_OK_RESPONSE);
    CHECK_EQ(c.r(PP), RESET_PP);
    // PWMGenConfigure(PWM1, GEN2, DOWN | NO_SYNC); PeriodSet 1250 (1 kHz); red 25 %, blue 50 %.
    c.w(G2 + X_CTL, 0);
    c.w(G2 + X_GENA, (3u << ACT_LOAD_S) | (2u << ACT_CMPAD_S));
    c.w(G2 + X_GENB, (3u << ACT_LOAD_S) | (2u << ACT_CMPBD_S));
    c.w(G2 + X_LOAD, 1249);
    c.w(G2 + X_CMPB, 1249 - 312);       // M1PWM5 (B of gen 2): ~25 %
    c.w(G2 + X_INTEN, EV_ZERO | (EV_LOAD << XINTEN_TR_S));
    c.w(INTEN, 1u << 2);
    c.w(G2 + X_CTL, XCTL_ENABLE);
    c.w(G3 + X_GENA, (3u << ACT_LOAD_S) | (2u << ACT_CMPAD_S));
    c.w(G3 + X_GENB, (3u << ACT_LOAD_S) | (2u << ACT_CMPBD_S));
    c.w(G3 + X_LOAD, 1249);
    c.w(G3 + X_CMPA, 624);              // M1PWM6 blue 50 %
    c.w(G3 + X_CMPB, 1249);             // M1PWM7 green 0 %
    c.w(G3 + X_CTL, XCTL_ENABLE);
    c.w(ENABLE, (1u << 5) | (1u << 6) | (1u << 7));
    wait(5, SC_MS);
    CHECK_NEAR(duty[5]->read(), 312.0 / 1250, 1e-9);
    CHECK_NEAR(duty[6]->read(), 0.5, 1e-9);
    CHECK_EQ(duty[7]->read(), 0.0);
    CHECK(!pins[7]->read());
    CHECK(irq2.read());                 // zero interrupt pending since the first period
    CHECK(trig_count.rises >= 4 && trig_count.rises <= 6);
    // Interrupt handler: clear, line drops.
    c.w(G2 + X_ISC, EV_ZERO);
    wait(SC_ZERO_TIME);
    wait(SC_ZERO_TIME);
    CHECK(!irq2.read());
    // Change brightness while running (locally synchronized): applies at the next zero.
    c.w(G2 + X_CMPB, 1249 - 625);
    wait(2, SC_MS);
    CHECK_NEAR(duty[5]->read(), 0.5, 1e-9);
    // Fault: M1FAULT0 high forces red off (PWMFAULT bit 5, FAULTVAL 0).
    c.w(FAULT, 1u << 5);
    c.w(INTEN, (1u << 2) | (1u << (INT_FAULT_S + 2)));
    fault0.write(true);
    wait(1, SC_MS);
    CHECK(!pins[5]->read());
    CHECK_EQ(duty[5]->read(), 0.0);
    CHECK(irqf.read());
    fault0.write(false);
    c.w(ISC, INT_FAULT_M);
    wait(2, SC_MS);
    CHECK_NEAR(duty[5]->read(), 0.5, 1e-9);
    CHECK(!irqf.read());
    // Reset (SRPWM): everything back to reset values.
    rst.write(true);
    wait(1, SC_US);
    rst.write(false);
    wait(1, SC_US);
    CHECK_EQ(c.r(ENABLE), 0u);
    CHECK(!pins[6]->read());
    sc_stop();
  };
  sc_start(100, SC_MS);

  // Edge timing check on the red LED (M1PWM5): 1 kHz period, 25 % then 50 %.
  CHECK(red.rises.size() >= 6);
  if (red.rises.size() >= 3) {
    CHECK_NEAR(red.rises[2] - red.rises[1], 1e-3, 1e-9);
    CHECK_NEAR(red.falls[1] - red.rises[1], 312 * 0.8e-6, 1e-9);
  }
  for (auto* s : pins) delete s;
  for (auto* s : duty) delete s;
  return mt::run_all_already_run();
}
