// SPDX-License-Identifier: Apache-2.0
// SystemC/TLM scenario for the TM4C123 ADC: ADC0 and ADC1 behind a BusRouter at
// their TM4C123GH6PM addresses, a loosely timed fake CPU running the register
// sequences TivaWare's driverlib/adc.c writes, analog inputs driven by a test
// stimulus, a timer trigger, NVIC-like interrupt monitors and GSYNC between the ADCs.
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <vector>

#include "dt/common/bus.hpp"
#include "dt/common/bus_router.hpp"
#include "dt/soc/tm4c123/adc/adc_sc.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::soc::tm4c123::adc;
using namespace dt::soc::tm4c123::adc::reg;
using namespace dt::soc::tm4c123::adc::bits;

constexpr uint32_t ADC0 = 0x40038000, ADC1 = 0x40039000;

SC_MODULE(FakeCpu) {
  tlm_utils::simple_initiator_socket<FakeCpu> bus{"bus"};
  sc_time local;   // LT local time offset
  unsigned since_sync = 0;
  unsigned errors = 0;
  std::function<void(FakeCpu&)> program;
  SC_CTOR(FakeCpu) { SC_THREAD(run); }

  // 4 cycles at 80 MHz per access; sync every 256 accesses (quantum).
  void tick() {
    local += sc_time(50, SC_NS);
    if (++since_sync >= 256) sync();
  }
  void sync() { wait(local); local = SC_ZERO_TIME; since_sync = 0; }
  uint32_t access(tlm::tlm_command cmd, uint32_t a, uint32_t v, tlm::tlm_response_status* st = nullptr) {
    unsigned char d[4] = {};
    dt::common::store_le(d, 4, v);
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, cmd, a, d, 4);
    bus->b_transport(gp, local);
    if (st) *st = gp.get_response_status();
    else if (!gp.is_response_ok()) ++errors;
    tick();
    return static_cast<uint32_t>(dt::common::load_le(d, 4));
  }
  uint32_t read(uint32_t a) { return access(tlm::TLM_READ_COMMAND, a, 0); }
  void write(uint32_t a, uint32_t v) { access(tlm::TLM_WRITE_COMMAND, a, v); }
  uint32_t dbg_read(uint32_t a) {
    unsigned char d[4] = {};
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, tlm::TLM_READ_COMMAND, a, d, 4);
    bus->transport_dbg(gp);
    return static_cast<uint32_t>(dt::common::load_le(d, 4));
  }
  void run() { program(*this); }
};

// Counts rising edges of a bool signal (NVIC-like pending latch, I2).
SC_MODULE(EdgeCounter) {
  sc_in<bool> in{"in"};
  unsigned rises = 0;
  sc_event rose;
  SC_CTOR(EdgeCounter) { SC_METHOD(on); sensitive << in.pos(); dont_initialize(); }
  void on() { ++rises; rose.notify(SC_ZERO_TIME); }
};

// TivaWare ADCSequenceDisable/ConfigureStep-like helpers (register level).
struct Drv {
  FakeCpu& c;
  uint32_t base;
  void disable(unsigned s) { c.write(base + ACTSS, c.read(base + ACTSS) & ~(1u << s)); }
  void enable(unsigned s) { c.write(base + ACTSS, c.read(base + ACTSS) | (1u << s)); }
  void configure(unsigned s, unsigned trig) {
    c.write(base + EMUX, (c.read(base + EMUX) & ~(0xFu << (4 * s))) | (trig << (4 * s)));
  }
  void step(unsigned s, unsigned n, uint32_t mux, uint32_t ctl) {
    const uint32_t o = SS_BASE + SS_STRIDE * s;
    c.write(base + o + SSMUX, (c.read(base + o + SSMUX) & ~(0xFu << (4 * n))) | (mux << (4 * n)));
    c.write(base + o + SSCTL, (c.read(base + o + SSCTL) & ~(0xFu << (4 * n))) | (ctl << (4 * n)));
  }
  uint32_t fifo(unsigned s) { return c.read(base + ss(s, SSFIFO)); }
  uint32_t fstat(unsigned s) { return c.read(base + ss(s, SSFSTAT)); }
};

struct Stim : sc_module {
  std::function<void()> f;
  SC_HAS_PROCESS(Stim);
  Stim(sc_module_name n, std::function<void()> fn) : sc_module(n), f(std::move(fn)) { SC_THREAD(run); }
  void run() { f(); }
};

uint32_t code_of(double v) { return static_cast<uint32_t>(std::clamp(std::floor(v / 3.3 * 4096.0), 0.0, 4095.0)); }

int sc_main(int, char*[]) {
  Params p0, p1;
  p0.core = Config::tm4c123(0);
  p1.core = Config::tm4c123(1);
  Adc adc0("adc0", p0), adc1("adc1", p1);
  dt::common::BusRouter router("router");
  FakeCpu cpu("cpu");
  cpu.bus.bind(router.target);
  router.map(ADC0, Adc::kWindow, adc0.bus, "adc0");
  router.map(ADC1, Adc::kWindow, adc1.bus, "adc1");

  sc_vector<sc_signal<double>> ain("ain", kNumAin);
  sc_signal<double> temp("temp"), piosc("piosc");
  sc_signal<bool, SC_MANY_WRITERS> clk0("clk0");   // stimulus and CPU program both drive it
  sc_signal<bool> timer0("timer0"), g01("g01"), g10("g10");
  sc_vector<sc_signal<bool>> irq0("irq0", 4), irq1("irq1", 4);
  sc_signal<bool> dma3("dma3");
  for (unsigned i = 0; i < kNumAin; ++i) { adc0.ain[i](ain[i]); adc1.ain[i](ain[i]); }
  adc0.die_temp(temp); adc1.die_temp(temp);
  adc0.piosc_hz(piosc); adc1.piosc_hz(piosc);
  adc0.clk_en(clk0);
  adc1.timer_trig[0](timer0);
  adc0.gsync_out(g01); adc1.gsync_in(g01);
  adc1.gsync_out(g10); adc0.gsync_in(g10);
  for (unsigned s = 0; s < 4; ++s) { adc0.irq[s](irq0[s]); adc1.irq[s](irq1[s]); }
  adc0.dma_req[3](dma3);

  EdgeCounter nvic15("nvic15"), nvic51("nvic51"), dmamon("dmamon");
  nvic15.in(irq0[1]);
  nvic51.in(irq1[3]);
  dmamon.in(dma3);

  // Test stimulus: board-level analog values; timer pulses every 100 us from 1 ms.
  std::vector<double> pe5 = {0.5, 1.25, 2.75};
  Stim stim("stim", [&] {
    temp.write(30.0); piosc.write(16e6); clk0.write(true);
    ain[0].write(0.25); ain[1].write(1.0); ain[2].write(2.0); ain[3].write(3.0);
    wait(1, SC_MS);
    for (double v : pe5) {
      ain[8].write(v);              // AIN8 = PE5
      wait(10, SC_US);
      timer0.write(true);           // GPTMCTL.TAOTE pulse
      wait(SC_ZERO_TIME);
      timer0.write(false);
      wait(90, SC_US);
    }
  });

  cpu.program = [&](FakeCpu& c) {
    Drv a0{c, ADC0}, a1{c, ADC1};
    wait(10, SC_US);
    // 1) Internal temperature sensor, SS3, processor trigger, polling inside one quantum.
    a0.disable(3);
    a0.configure(3, 0);
    a0.step(3, 0, 0, CTL_TS | CTL_IE | CTL_END);
    a0.enable(3);
    c.write(ADC0 + PSSI, 8);
    unsigned polls = 0;
    while (!(c.read(ADC0 + RIS) & 8u)) ++polls;
    CHECK(polls > 5 && polls < 40);   // ~1 us of 100 ns polls, no sync needed
    const uint32_t tcode = a0.fifo(3);
    c.write(ADC0 + ISC, 8);
    CHECK_NEAR(147.5 - 75.0 * 3.3 * tcode / 4096.0, 30.0, 0.1);
    std::printf("temperature: code %u -> %.2f degC after %u polls\n", tcode, 147.5 - 75.0 * 3.3 * tcode / 4096.0, polls);
    CHECK_EQ(dmamon.rises, 0u);   // pulse is seen after the CPU syncs
    c.sync();
    wait(SC_ZERO_TIME);
    CHECK_EQ(dmamon.rises, 1u);

    // 2) SS1, four steps AIN0..AIN3, interrupt on the last step -> NVIC 15.
    a0.disable(1);
    a0.configure(1, 0);
    for (unsigned n = 0; n < 4; ++n) a0.step(1, n, n, n == 3 ? CTL_IE | CTL_END : 0);
    a0.enable(1);
    c.write(ADC0 + IM, 2);
    c.write(ADC0 + PSSI, 2);
    c.sync();
    const sc_time t_trig = sc_time_stamp();
    wait(nvic15.rose);
    CHECK(sc_time_stamp() - t_trig >= sc_time(4, SC_US) - sc_time(200, SC_NS));
    CHECK(irq0[1].read());
    const double vin[4] = {0.25, 1.0, 2.0, 3.0};
    for (unsigned n = 0; n < 4; ++n) CHECK_EQ(a0.fifo(1), code_of(vin[n]));
    CHECK(a0.fstat(1) & SSFSTAT_EMPTY);
    c.write(ADC0 + ISC, 2);
    c.sync();
    wait(SC_ZERO_TIME);
    CHECK(!irq0[1].read());

    // 3) ADC1 SS3 triggered by the timer, AIN8 (PE5), interrupt NVIC 51.
    a1.disable(3);
    a1.configure(3, 5);
    a1.step(3, 0, 8, CTL_IE | CTL_END);
    a1.enable(3);
    c.write(ADC1 + IM, 8);
    c.sync();
    for (double v : pe5) {
      wait(nvic51.rose);
      CHECK_EQ(a1.fifo(3), code_of(v));
      c.write(ADC1 + ISC, 8);
      c.sync();
    }
    CHECK_EQ(nvic51.rises, 3u);

    // 4) GSYNC: both ADCs wait (SYNCWAIT), one GSYNC on ADC0 starts both.
    a0.disable(2); a0.configure(2, 0); a0.step(2, 0, 2, CTL_END); a0.enable(2);
    a1.disable(2); a1.configure(2, 0); a1.step(2, 0, 3, CTL_END); a1.enable(2);
    c.write(ADC0 + PSSI, PSSI_SYNCWAIT | 4);
    c.write(ADC1 + PSSI, PSSI_SYNCWAIT | 4);
    c.sync();
    wait(5, SC_US);
    CHECK(a0.fstat(2) & SSFSTAT_EMPTY);
    CHECK(a1.fstat(2) & SSFSTAT_EMPTY);
    c.write(ADC0 + PSSI, PSSI_GSYNC);
    c.sync();
    wait(5, SC_US);
    CHECK_EQ(c.dbg_read(ADC0 + ss(2, SSFSTAT)) & SSFSTAT_EMPTY, 0u);   // debug read: no pop
    CHECK_EQ(a0.fifo(2), code_of(2.0));
    CHECK_EQ(a1.fifo(2), code_of(3.0));
    CHECK_EQ(c.dbg_read(ADC0 + PP), 0xB020C7u);

    // 5) Clock gate (RCGCADC bit cleared) -> slave error.
    CHECK_EQ(c.errors, 0u);
    clk0.write(false);
    c.sync();
    wait(SC_ZERO_TIME);
    tlm::tlm_response_status st;
    c.access(tlm::TLM_READ_COMMAND, ADC0 + RIS, 0, &st);
    CHECK(st == tlm::TLM_GENERIC_ERROR_RESPONSE);
    c.access(tlm::TLM_READ_COMMAND, ADC1 + RIS, 0, &st);
    CHECK(st == tlm::TLM_OK_RESPONSE);
    c.access(tlm::TLM_READ_COMMAND, ADC0 + 0x0FFC, 0, &st);   // still faults before the address check
    CHECK(st == tlm::TLM_GENERIC_ERROR_RESPONSE);
    std::printf("scenario finished at %s, %llu + %llu conversions\n", sc_time_stamp().to_string().c_str(),
                (unsigned long long)adc0.core().conversions(), (unsigned long long)adc1.core().conversions());
    sc_stop();
  };

  sc_start(10, SC_MS);
  CHECK(sc_time_stamp() < sc_time(10, SC_MS));   // program finished
  return mt::run_all_already_run();
}
