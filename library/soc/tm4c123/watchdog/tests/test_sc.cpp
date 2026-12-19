// SPDX-License-Identifier: Apache-2.0
// SystemC scenario: WDT0 (system clock) and WDT1 (PIOSC) behind a BusRouter, their interrupt
// lines ORed into one NVIC line (18). An ISR feeds WDT0 for 50 ms, then stops: the second
// time-out requests a reset. WDT1 is programmed with WRC polling and raises an NMI.
#include <systemc>
#include <tlm_utils/simple_initiator_socket.h>

#include <cstdio>
#include <vector>

#include "dt/common/bus_router.hpp"
#include "dt/soc/tm4c123/watchdog/wdt_sc.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::soc::tm4c123::watchdog;

struct Master : sc_module {
  tlm_utils::simple_initiator_socket<Master> socket;
  explicit Master(sc_module_name n) : sc_module(n), socket("socket") {}
  tlm::tlm_response_status last = tlm::TLM_OK_RESPONSE;
  void access(tlm::tlm_command c, uint64_t a, unsigned char* d) {
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, c, a, d, 4);
    sc_time t = SC_ZERO_TIME; socket->b_transport(gp, t); wait(t + sc_time(12.5, SC_NS));
    last = gp.get_response_status();
  }
  void wr(uint64_t a, uint32_t v) { unsigned char d[4]; dt::common::store_le(d, 4, v); access(tlm::TLM_WRITE_COMMAND, a, d); }
  uint32_t rd(uint64_t a) { unsigned char d[4] = {}; access(tlm::TLM_READ_COMMAND, a, d); return (uint32_t)dt::common::load_le(d, 4); }
};

constexpr uint64_t WDT0 = 0x40000000, WDT1 = 0x40001000;

struct Tb : sc_module {
  Master cpu{"cpu"}, isr{"isr"};
  dt::common::BusRouter router{"router"};
  Watchdog w0, w1;
  IrqOr2 orgate{"irq18_or"};
  dt::common::ClockRate sysclk{"sysclk"}, piosc{"piosc"};
  dt::common::IrqLine i0{"i0"}, i1{"i1"}, irq18{"irq18"};
  dt::common::Signal nmi{"nmi"}, rst0{"rst0"}, rst1{"rst1"};
  std::vector<double> irq_times, reset_times, nmi_times;
  bool feeding = true;
  unsigned wrc_polls = 0;

  static Params P(unsigned i) { Params p; p.index = i; p.drop_busy_writes = true; return p; }
  SC_HAS_PROCESS(Tb);
  explicit Tb(sc_module_name n) : sc_module(n), w0("wdt0", P(0)), w1("wdt1", P(1)) {
    cpu.socket.bind(router.target);
    isr.socket.bind(router.target);
    router.map(WDT0, 0x1000, w0.bus, "wdt0");
    router.map(WDT1, 0x1000, w1.bus, "wdt1");
    w0.clk_hz.bind(sysclk);
    w1.clk_hz.bind(piosc);
    w0.irq.bind(i0); w1.irq.bind(i1);
    orgate.in0.bind(i0); orgate.in1.bind(i1); orgate.out.bind(irq18);
    w1.nmi.bind(nmi);
    w0.reset_req.bind(rst0);
    w0.reset.bind(rst0);  // stands in for sysctl: the system reset also resets WDT0
    w1.reset_req.bind(rst1);
    SC_THREAD(program);
    SC_THREAD(isr_thread);
    SC_METHOD(on_reset); sensitive << rst0.posedge_event(); dont_initialize();
    SC_METHOD(on_nmi); sensitive << nmi.posedge_event(); dont_initialize();
  }
  double now() const { return sc_time_stamp().to_seconds(); }
  void on_reset() { reset_times.push_back(now()); }
  void on_nmi() { nmi_times.push_back(now()); }
  void isr_thread() {
    while (true) {
      wait(irq18.posedge_event());
      irq_times.push_back(now());
      if (feeding) {  // WatchdogUnlock, WatchdogIntClear, WatchdogLock: ICR is write-protected too
        isr.wr(WDT0 + reg::LOCK, LOCK_KEY);
        isr.wr(WDT0 + reg::ICR, 1);
        isr.wr(WDT0 + reg::LOCK, 0);
      }
    }
  }
  void wdt1_wr(uint64_t off, uint32_t v) {  // TivaWare-style wait for WRC before each WDT1 write
    while (!(cpu.rd(WDT1 + reg::CTL) & CTL_WRC)) ++wrc_polls;
    cpu.wr(WDT1 + off, v);
  }
  void program() {
    sysclk.write(80e6);
    piosc.write(16e6);
    wait(SC_ZERO_TIME);
    // WDT0: 10 ms, interrupt + reset (WatchdogReloadSet, WatchdogResetEnable, WatchdogEnable, WatchdogLock)
    cpu.wr(WDT0 + reg::LOAD, 800000);
    cpu.wr(WDT0 + reg::CTL, CTL_RESEN);
    cpu.wr(WDT0 + reg::CTL, CTL_RESEN | CTL_INTEN);
    cpu.wr(WDT0 + reg::LOCK, 0);
    cpu.wr(WDT0 + reg::LOAD, 5);  // ignored: locked
    CHECK_EQ(cpu.rd(WDT0 + reg::LOAD), 800000u);
    CHECK_EQ(cpu.rd(WDT0 + reg::LOCK), 1u);
    // WDT1: 20 ms on PIOSC, NMI, no reset
    wdt1_wr(reg::LOAD, 320000);
    wdt1_wr(reg::CTL, CTL_INTTYPE);
    wdt1_wr(reg::CTL, CTL_INTTYPE | CTL_INTEN);
    CHECK(wrc_polls > 0);
    wait(sc_time(55, SC_MS) - sc_time_stamp());
    feeding = false;  // the main loop "hangs"
    wait(40, SC_MS);
    sc_stop();
  }
};

int sc_main(int, char*[]) {
  Tb tb("tb");
  sc_start(200, SC_MS);
  // WDT0 time-outs every 10 ms (fed in the ISR) until 55 ms: 10, 20, 30, 40, 50 ms, then 60 ms (not fed)
  CHECK(tb.irq_times.size() >= 6);
  if (tb.irq_times.size() >= 6) {
    CHECK_NEAR(tb.irq_times[0], 10e-3, 1e-6);
    CHECK_NEAR(tb.irq_times[5], 60e-3, 1e-6);
  }
  // Second time-out without a clear -> reset request at 70 ms
  CHECK_EQ(tb.reset_times.size(), 1u);
  if (!tb.reset_times.empty()) CHECK_NEAR(tb.reset_times[0], 70e-3, 1e-6);
  CHECK(!tb.w0.core().running());  // back in its reset state
  // WDT1 NMI once at ~20 ms (never cleared; level stays high)
  CHECK_EQ(tb.nmi_times.size(), 1u);
  if (!tb.nmi_times.empty()) CHECK_NEAR(tb.nmi_times[0], 20e-3, 2e-6);
  std::printf("irqs: %zu, resets: %zu, nmi: %zu, wrc polls: %u\n", tb.irq_times.size(), tb.reset_times.size(),
              tb.nmi_times.size(), tb.wrc_polls);
  return mt::run_all_already_run();
}
