// SPDX-License-Identifier: Apache-2.0
// Integration with the sysctl model: timer0 and WDT0 take their clock, clock gate and reset
// from sysctl, as on the LaunchPad. Valvano's PLL_Init raises the clock to 80 MHz; the
// timer0 interrupt period follows. An unfed WDT0 then resets the chip (RESC.WDT0).
#include <systemc>
#include <tlm_utils/simple_initiator_socket.h>

#include <cstdio>
#include <vector>

#include "dt/common/bus_router.hpp"
#include "dt/soc/tm4c123/sysctl/sysctl_sc.hpp"
#include "dt/soc/tm4c123/timer/gptm_sc.hpp"
#include "dt/soc/tm4c123/watchdog/wdt_sc.hpp"
#include "firmware_sequences.hpp"
#include "mini_test.hpp"

using namespace sc_core;
namespace gt = dt::soc::tm4c123::timer;
namespace wd = dt::soc::tm4c123::watchdog;
namespace sy = dt::soc::tm4c123::sysctl;

constexpr uint64_t SYSCTL = 0x400FE000, T0 = 0x40030000, WDT0 = 0x40000000;

struct Master : sc_module {
  tlm_utils::simple_initiator_socket<Master> socket;
  explicit Master(sc_module_name n) : sc_module(n), socket("socket") {}
  tlm::tlm_response_status last = tlm::TLM_OK_RESPONSE;
  uint64_t base = 0;  // for the firmware_sequences Bus concept
  void access(tlm::tlm_command c, uint64_t a, unsigned char* d) {
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, c, a, d, 4);
    sc_time t = SC_ZERO_TIME; socket->b_transport(gp, t); wait(t + sc_time(62.5, SC_NS));
    last = gp.get_response_status();
  }
  void wr(uint64_t a, uint32_t v) { unsigned char d[4]; dt::common::store_le(d, 4, v); access(tlm::TLM_WRITE_COMMAND, a, d); }
  uint32_t rd(uint64_t a) { unsigned char d[4] = {}; access(tlm::TLM_READ_COMMAND, a, d); return (uint32_t)dt::common::load_le(d, 4); }
  uint32_t read(uint32_t off) { return rd(base + off); }
  void write(uint32_t off, uint32_t v) { wr(base + off, v); }
};

struct Board : sc_module {
  Master cpu{"cpu"};
  dt::common::BusRouter router{"router"};
  sy::Sysctl sysctl{"sysctl"};
  gt::Gptm t0;
  wd::Watchdog w0;
  dt::common::ClockRate sysclk{"sysclk"};
  dt::common::Signal t0_en{"t0_en"}, w0_en{"w0_en"}, w0_req{"w0_req"};
  dt::common::ResetLine t0_rst{"t0_rst"}, w0_rst{"w0_rst"};
  dt::common::IrqLine irq19{"irq19"};
  std::vector<double> irqs;

  static gt::Params TP() { gt::Params p; p.index = 0; return p; }
  SC_HAS_PROCESS(Board);
  explicit Board(sc_module_name n) : sc_module(n), t0("timer0", TP()), w0("wdt0") {
    cpu.socket.bind(router.target);
    router.map(SYSCTL, 0x1000, sysctl.bus, "sysctl");
    router.map(T0, 0x1000, t0.bus, "timer0");
    router.map(WDT0, 0x1000, w0.bus, "wdt0");
    sysctl.sysclk_hz.bind(sysclk);
    t0.sysclk_hz.bind(sysclk);
    w0.clk_hz.bind(sysclk);
    sysctl.clk_en(sy::Periph::TIMER)[0].bind(t0_en);
    sysctl.clk_en(sy::Periph::WD)[0].bind(w0_en);
    sysctl.rst(sy::Periph::TIMER)[0].bind(t0_rst);
    sysctl.rst(sy::Periph::WD)[0].bind(w0_rst);
    t0.clk_en.bind(t0_en); t0.reset.bind(t0_rst);
    w0.clk_en.bind(w0_en); w0.reset.bind(w0_rst);
    w0.reset_req.bind(w0_req);
    sysctl.wdt0_reset.bind(w0_req);
    t0.irq_a.bind(irq19);
    SC_THREAD(firmware);
    SC_METHOD(on_irq); sensitive << irq19.posedge_event(); dont_initialize();
  }
  void on_irq() { irqs.push_back(sc_time_stamp().to_seconds()); }

  void firmware() {
    wait(10, SC_US);  // out of the power-on reset
    cpu.rd(T0 + gt::reg::CFG);
    CHECK(cpu.last == tlm::TLM_GENERIC_ERROR_RESPONSE);  // RCGCTIMER bit 0 still clear
    cpu.wr(SYSCTL + sy::reg::RCGC_BASE + 0x04, 1);      // RCGCTIMER: timer0
    cpu.wr(SYSCTL + sy::reg::RCGC_BASE + 0x00, 1);      // RCGCWD: WDT0
    while (!(cpu.rd(SYSCTL + sy::reg::PR_BASE + 0x04) & 1)) {}
    cpu.rd(T0 + gt::reg::CFG);
    CHECK(cpu.last == tlm::TLM_OK_RESPONSE);
    // timer0A: 1 kHz at the 16 MHz reset clock, interrupt flag only (no ISR clears it here)
    cpu.wr(T0 + gt::reg::CFG, gt::CFG_CONCAT);
    cpu.wr(T0 + gt::reg::TAMR, gt::MR_PERIODIC);
    cpu.wr(T0 + gt::reg::TAILR, 16000 - 1);
    cpu.wr(T0 + gt::reg::IMR, gt::INT_TATO);
    cpu.wr(T0 + gt::reg::CTL, gt::CTL_TAEN);
    const double start = sc_time_stamp().to_seconds();
    while (!(cpu.rd(T0 + gt::reg::RIS) & gt::INT_TATO)) {}
    CHECK_NEAR(sc_time_stamp().to_seconds() - start, 1e-3, 2e-6);
    cpu.wr(T0 + gt::reg::ICR, gt::INT_TATO);
    // PLL to 80 MHz: same timer setting now times out every 200 us
    cpu.base = SYSCTL;
    CHECK(fw::valvano_pll_init(cpu));
    CHECK_NEAR(sysclk.read(), 80e6, 1);
    cpu.wr(T0 + gt::reg::TAILR, 16000 - 1);  // restart the period at the new clock
    cpu.wr(T0 + gt::reg::ICR, gt::INT_TATO);
    const double s2 = sc_time_stamp().to_seconds();
    while (!(cpu.rd(T0 + gt::reg::RIS) & gt::INT_TATO)) {}
    CHECK_NEAR(sc_time_stamp().to_seconds() - s2, 200e-6, 1e-6);
    // WDT0: 1 ms at 80 MHz with reset, never fed
    cpu.wr(WDT0 + wd::reg::LOAD, 80000);
    cpu.wr(WDT0 + wd::reg::CTL, wd::CTL_INTEN | wd::CTL_RESEN);
    wait(2.5, SC_MS);
    const uint32_t resc = cpu.rd(SYSCTL + sy::reg::RESC);
    CHECK(resc & sy::bits::RESC_WDT0);
    CHECK_NEAR(sysclk.read(), 16e6, 1);  // back on PIOSC after the reset
    cpu.rd(T0 + gt::reg::CFG);
    CHECK(cpu.last == tlm::TLM_GENERIC_ERROR_RESPONSE);  // RCGCTIMER cleared by the reset
    sc_stop();
  }
};

int sc_main(int, char*[]) {
  Board b("board");
  sc_start(50, SC_MS);
  std::printf("timer0 irq edges: %zu\n", b.irqs.size());
  return mt::run_all_already_run();
}
