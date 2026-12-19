// SPDX-License-Identifier: Apache-2.0
// SystemC scenario: a CPU-like initiator programs timer0/1/2 and wtimer0 through a BusRouter
// at their TM4C123 addresses, as TivaWare driverlib code would, while the system clock
// changes from 16 MHz to 80 MHz (PLL lock).
#include <systemc>
#include <tlm_utils/simple_initiator_socket.h>

#include <cstdio>
#include <vector>

#include "dt/common/bus_router.hpp"
#include "dt/soc/tm4c123/timer/gptm_sc.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::soc::tm4c123::timer;

struct Master : sc_module {
  tlm_utils::simple_initiator_socket<Master> socket;
  explicit Master(sc_module_name n) : sc_module(n), socket("socket") {}
  tlm::tlm_response_status last = tlm::TLM_OK_RESPONSE;
  void wr(uint64_t a, uint32_t v) {
    tlm::tlm_generic_payload gp; unsigned char d[4];
    dt::common::store_le(d, 4, v);
    dt::common::make_access(gp, tlm::TLM_WRITE_COMMAND, a, d, 4);
    sc_time t = SC_ZERO_TIME; socket->b_transport(gp, t); wait(t + sc_time(12.5, SC_NS));
    last = gp.get_response_status();
  }
  uint32_t rd(uint64_t a) {
    tlm::tlm_generic_payload gp; unsigned char d[4] = {};
    dt::common::make_access(gp, tlm::TLM_READ_COMMAND, a, d, 4);
    sc_time t = SC_ZERO_TIME; socket->b_transport(gp, t); wait(t + sc_time(12.5, SC_NS));
    last = gp.get_response_status();
    return static_cast<uint32_t>(dt::common::load_le(d, 4));
  }
};

constexpr uint64_t T0 = 0x40030000, T1 = 0x40031000, T2 = 0x40032000, WT0 = 0x40036000;

struct Tb : sc_module {
  Master cpu{"cpu"}, isr{"isr"};
  dt::common::BusRouter router{"router"};
  Gptm t0, t1, t2, wt0;
  dt::common::ClockRate sysclk{"sysclk"};
  dt::common::IrqLine irq0{"irq0"}, irq2{"irq2"};
  dt::common::Signal pwm{"pwm"}, clk_en2{"clk_en2"};
  dt::common::Vector32 sync{"sync"};
  std::vector<double> irq0_times, pwm_rise, pwm_fall;
  std::vector<uint32_t> captures;

  static Params P(unsigned i) { Params p; p.index = i; return p; }
  SC_HAS_PROCESS(Tb);
  explicit Tb(sc_module_name n) : sc_module(n), t0("timer0", P(0)), t1("timer1", P(1)), t2("timer2", P(2)), wt0("wtimer0", P(6)) {
    cpu.socket.bind(router.target);
    isr.socket.bind(router.target);
    router.map(T0, 0x1000, t0.bus, "timer0");
    router.map(T1, 0x1000, t1.bus, "timer1");
    router.map(T2, 0x1000, t2.bus, "timer2");
    router.map(WT0, 0x1000, wt0.bus, "wtimer0");
    for (Gptm* g : {&t0, &t1, &t2, &wt0}) g->sysclk_hz.bind(sysclk);
    t0.irq_a.bind(irq0);
    t2.irq_a.bind(irq2);
    t1.ccp_out_a.bind(pwm);   // timer1 T1CCP0 drives the pin ...
    t2.ccp_in_a.bind(pwm);    // ... that timer2 T2CCP0 captures (board wire)
    t2.clk_en.bind(clk_en2);
    t0.sync_out.bind(sync);
    t1.sync_in.bind(sync);
    SC_THREAD(clock_gen);
    SC_THREAD(program);
    SC_THREAD(isr0);
    SC_THREAD(isr2);
    SC_METHOD(pwm_mon); sensitive << pwm; dont_initialize();
  }
  double now() const { return sc_time_stamp().to_seconds(); }

  void clock_gen() {
    sysclk.write(16e6);
    clk_en2.write(true);
    wait(2.5, SC_MS);
    sysclk.write(80e6);  // PLL locked
    wait(gate_ev);
    clk_en2.write(false);  // RCGCTIMER bit 2 cleared
  }
  sc_event gate_ev;
  void isr0() {
    while (true) {
      wait(irq0.posedge_event());
      irq0_times.push_back(now());
      isr.wr(T0 + reg::ICR, INT_TATO);
    }
  }
  void isr2() {
    while (true) {
      wait(irq2.posedge_event());
      captures.push_back(isr.rd(T2 + reg::TAR));
      isr.wr(T2 + reg::ICR, INT_CAE);
    }
  }
  void pwm_mon() { (pwm.read() ? pwm_rise : pwm_fall).push_back(now()); }

  void program() {
    // timer0: 32-bit periodic, 1 kHz at 16 MHz (TimerConfigure(TIMER_CFG_PERIODIC))
    cpu.wr(T0 + reg::CTL, 0);
    cpu.wr(T0 + reg::CFG, CFG_CONCAT);
    cpu.wr(T0 + reg::TAMR, MR_PERIODIC);
    cpu.wr(T0 + reg::TAILR, 16000 - 1);
    cpu.wr(T0 + reg::IMR, INT_TATO);
    cpu.wr(T0 + reg::CTL, CTL_TAEN);
    wait(sc_time(3.05, SC_MS) - sc_time_stamp());
    cpu.wr(T0 + reg::TAILR, 80000 - 1);  // re-program for 80 MHz (ILD = 0: reloads now)
    // timer1: 16-bit PWM 10 kHz, 75 % high; timer2: 24-bit edge-time capture of its rising edges
    cpu.wr(T1 + reg::CFG, CFG_SPLIT);
    cpu.wr(T1 + reg::TAMR, MR_PERIODIC | MR_AMS);
    cpu.wr(T1 + reg::TAILR, 8000 - 1);
    cpu.wr(T1 + reg::TAMATCHR, 2000 - 1);
    cpu.wr(T2 + reg::CFG, CFG_SPLIT);
    cpu.wr(T2 + reg::TAMR, MR_CAPTURE | MR_CMR);
    cpu.wr(T2 + reg::TAILR, 0xFFFF);
    cpu.wr(T2 + reg::TAPR, 0xFF);
    cpu.wr(T2 + reg::IMR, INT_CAE);
    cpu.wr(T2 + reg::CTL, (EVENT_POS << CTL_TAEVENT_SHIFT) | CTL_TAEN);
    cpu.wr(T1 + reg::CTL, CTL_TAEN);
    // wtimer0: 64-bit one-shot, TivaWare TimerLoadSet64 order
    cpu.wr(WT0 + reg::CFG, CFG_CONCAT);
    cpu.wr(WT0 + reg::TAMR, MR_ONESHOT);
    cpu.wr(WT0 + reg::TBILR, 2);
    cpu.wr(WT0 + reg::TAILR, 0);
    cpu.wr(WT0 + reg::CTL, CTL_TAEN);
    wait(sc_time(10.5, SC_MS) - sc_time_stamp());
    // TimerValueGet64: TBR, TAR, TBR
    const uint32_t hi1 = cpu.rd(WT0 + reg::TBR), lo = cpu.rd(WT0 + reg::TAR), hi2 = cpu.rd(WT0 + reg::TBR);
    CHECK_EQ(hi1, hi2);
    const uint64_t v = (uint64_t(hi1) << 32) | lo;
    const double elapsed = (8589934592.0 - double(v)) / 80e6;
    CHECK_NEAR(elapsed, 10.5e-3 - 3.05e-3, 2e-6);
    // GPTMSYNC from timer0 reloads timer1 A (PWM) without an interrupt
    cpu.wr(T0 + reg::SYNC, 0x1u << sync_shift(1));
    wait(1, SC_US);
    const uint32_t tav = cpu.rd(T1 + reg::TAV);
    CHECK(tav <= 7999 && tav >= 7999 - 80 - 4);
    // clock-gated block: bus error (GENERIC_ERROR)
    gate_ev.notify(SC_ZERO_TIME);
    wait(1, SC_NS);
    cpu.rd(T2 + reg::TAV);
    CHECK(cpu.last == tlm::TLM_GENERIC_ERROR_RESPONSE);
    sc_stop();
  }
};

int sc_main(int, char*[]) {
  Tb tb("tb");
  sc_start(20, SC_MS);
  // timer0: 1, 2 ms at 16 MHz; 2.6, 2.8, 3.0 ms after the clock change; then 4.05 .. 10.05 ms
  const double expect[] = {1e-3, 2e-3, 2.6e-3, 2.8e-3, 3.0e-3, 4.05e-3, 5.05e-3, 6.05e-3, 7.05e-3, 8.05e-3, 9.05e-3, 10.05e-3};
  CHECK_EQ(tb.irq0_times.size(), sizeof expect / sizeof expect[0]);
  for (size_t k = 0; k < tb.irq0_times.size() && k < 12; ++k) CHECK_NEAR(tb.irq0_times[k], expect[k], 2e-7);
  // PWM: 100 us period, 75 us high
  CHECK(tb.pwm_rise.size() > 50);
  if (tb.pwm_rise.size() > 3 && tb.pwm_fall.size() > 3) {
    CHECK_NEAR(tb.pwm_rise[2] - tb.pwm_rise[1], 100e-6, 1e-9);
    double high = 0;
    for (double f : tb.pwm_fall) if (f > tb.pwm_rise[1]) { high = f - tb.pwm_rise[1]; break; }
    CHECK_NEAR(high, 75e-6, 1e-9);
  }
  // Captures of successive rising edges differ by 8000 timer cycles (24-bit down counter)
  CHECK(tb.captures.size() > 50);
  if (tb.captures.size() > 3) {
    for (size_t k = 2; k < 6; ++k) CHECK_EQ((tb.captures[k - 1] - tb.captures[k]) & 0xFFFFFF, 8000u);
  }
  std::printf("timer0 irqs: %zu, pwm periods: %zu, captures: %zu\n", tb.irq0_times.size(), tb.pwm_rise.size(),
              tb.captures.size());
  return mt::run_all_already_run();
}
