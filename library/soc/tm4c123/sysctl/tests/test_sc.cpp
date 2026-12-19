// SPDX-License-Identifier: Apache-2.0
// SystemC/TLM scenario for the TM4C123 System Control component: a loosely
// timed fake CPU runs the real firmware register sequences over TLM, polls
// until the PLL locks and GPIOF is ready, and a UART-like consumer follows
// the system clock. Then software, watchdog and RST-pin resets.
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include <functional>
#include <vector>

#include "dt/common/bus.hpp"
#include "dt/soc/tm4c123/sysctl/sysctl_sc.hpp"
#include "firmware_sequences.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::soc::tm4c123::sysctl;
using namespace dt::soc::tm4c123::sysctl::bits;

// UART-like consumer: recomputes its baud divisor when sysclk changes (C1).
SC_MODULE(UartLike) {
  dt::common::ClockInPort clk{"clk"};
  dt::common::SignalInPort clk_en{"clk_en"};
  std::vector<double> seen;
  SC_CTOR(UartLike) {
    SC_METHOD(on_clk);
    sensitive << clk;
    dont_initialize();
  }
  void on_clk() { seen.push_back(clk->read()); }
  double ibrd(double baud) const { return clk->read() / (16.0 * baud); }
};

SC_MODULE(FakeCpu) {
  tlm_utils::simple_initiator_socket<FakeCpu> bus{"bus"};
  dt::common::ClockInPort clk{"clk"};
  sc_time local;   // LT local time offset
  unsigned since_sync = 0;
  unsigned errors = 0;
  std::function<void(FakeCpu&)> program;
  SC_CTOR(FakeCpu) { SC_THREAD(run); }

  // 4 CPU cycles per register access at the current clock; sync every 64 accesses (quantum).
  void tick() {
    const double hz = clk->read() > 0 ? clk->read() : 16e6;
    local += sc_time(4.0 / hz, SC_SEC);
    if (++since_sync >= 64) sync();
  }
  void sync() { wait(local); local = SC_ZERO_TIME; since_sync = 0; }
  uint32_t access(tlm::tlm_command cmd, uint32_t off, uint32_t v, unsigned len = 4,
                  tlm::tlm_response_status* st = nullptr) {
    unsigned char d[4] = {};
    dt::common::store_le(d, len, v);
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, cmd, off, d, len);
    bus->b_transport(gp, local);
    if (st) *st = gp.get_response_status();
    else if (!gp.is_response_ok()) ++errors;
    tick();
    return static_cast<uint32_t>(dt::common::load_le(d, len));
  }
  uint32_t read(uint32_t off) { return access(tlm::TLM_READ_COMMAND, off, 0); }
  void write(uint32_t off, uint32_t v) { access(tlm::TLM_WRITE_COMMAND, off, v); }
  void run() { program(*this); }
};

int sc_main(int, char*[]) {
  Params p;
  Sysctl dut("sysctl", p);
  FakeCpu cpu("cpu");
  UartLike uart0("uart0");

  sc_signal<double> sysclk("sysclk"), pwmclk("pwmclk");
  sc_signal<bool> irq("irq"), sys_reset("sys_reset"), ext_reset("ext_reset"), srr("srr"), wdt0("wdt0");
  sc_signal<bool> gpiof_clk("gpiof_clk"), gpiof_rst("gpiof_rst"), uart0_clk("uart0_clk"), uart0_rst("uart0_rst");
  sc_signal<uint32_t> hbctl("hbctl");

  cpu.bus.bind(dut.bus);
  dut.sysclk_hz(sysclk);
  dut.pwm_clk_hz(pwmclk);
  dut.irq(irq);
  dut.sys_reset(sys_reset);
  dut.ext_reset(ext_reset);
  dut.sysresetreq(srr);
  dut.wdt0_reset(wdt0);
  dut.gpiohbctl(hbctl);
  dut.clk_en(Periph::GPIO)[5](gpiof_clk);
  dut.rst(Periph::GPIO)[5](gpiof_rst);
  dut.clk_en_by_name("uart_clk_en")->at(0)(uart0_clk);
  dut.rst_by_name("uart_rst")->at(0)(uart0_rst);
  cpu.clk(sysclk);
  uart0.clk(sysclk);
  uart0.clk_en(uart0_clk);

  std::vector<dt::obs::Event> events;
  dt::obs::Hub::instance().add_sink([&](const dt::obs::Event& e) { events.push_back(e); });
  auto count = [&](const std::string& t) {
    int n = 0;
    for (auto& e : events) n += e.type == t;
    return n;
  };

  cpu.program = [&](FakeCpu& c) {
    wait(SC_ZERO_TIME);
    CHECK_NEAR(sysclk.read(), 16e6, 1);
    CHECK(!sys_reset.read());

    // 1) Byte access to an ID register and a reserved offset.
    CHECK_EQ(c.access(tlm::TLM_READ_COMMAND, reg::DID1 + 2, 0, 1), 0xA1u);
    tlm::tlm_response_status st;
    c.access(tlm::TLM_READ_COMMAND, 0x00C, 0, 4, &st);
    CHECK(st == tlm::TLM_ADDRESS_ERROR_RESPONSE);

    // 2) Bare-metal PLL init (80 MHz) with the PLL lock interrupt enabled.
    c.write(reg::IMC, INT_PLLL);
    CHECK(fw::valvano_pll_init(c));
    c.sync();
    wait(SC_ZERO_TIME);
    CHECK_NEAR(sysclk.read(), 80e6, 1);
    CHECK(irq.read());
    c.write(reg::MISC, INT_PLLL);
    c.sync();
    wait(SC_ZERO_TIME);
    CHECK(!irq.read());

    // 3) Enable GPIOF and UART0 the TivaWare way: write RCGC, poll PR.
    c.write(reg::RCGC_BASE + 0x08, c.read(reg::RCGC_BASE + 0x08) | 0x20);
    c.write(reg::RCGC_BASE + 0x18, c.read(reg::RCGC_BASE + 0x18) | 0x01);
    unsigned polls = 0;
    while ((c.read(reg::PR_BASE + 0x08) & 0x20) == 0 && polls < 1000) ++polls;
    CHECK(polls < 1000);
    c.write(reg::GPIOHBCTL, 0x20);   // port F on AHB
    c.sync();
    wait(SC_ZERO_TIME);
    CHECK(gpiof_clk.read());
    CHECK(!gpiof_rst.read());
    CHECK(uart0_clk.read());
    CHECK_EQ(hbctl.read(), 0x20u);
    CHECK_NEAR(uart0.ibrd(115200), 80e6 / (16 * 115200.0), 1e-9);

    // 4) Debug access: peek has no side effects.
    {
      unsigned char d[4];
      tlm::tlm_generic_payload gp;
      dt::common::make_access(gp, tlm::TLM_READ_COMMAND, reg::RCC2, d, 4);
      CHECK_EQ(c.bus->transport_dbg(gp), 4u);
      CHECK_EQ(static_cast<uint32_t>(dt::common::load_le(d, 4)) & RCC2_DIV400, RCC2_DIV400);
    }

    // 5) SYSRESETREQ from the CPU: system reset, clocks back to PIOSC.
    srr.write(true);
    wait(100, SC_NS);   // a few delta cycles: pin -> reset controller -> outputs
    CHECK(sys_reset.read());
    CHECK(gpiof_rst.read());
    CHECK_NEAR(sysclk.read(), 16e6, 1);
    srr.write(false);
    wait(2, SC_US);
    CHECK(!sys_reset.read());
    CHECK(!gpiof_clk.read());   // RCGCGPIO back to 0
    CHECK_EQ(c.read(reg::RESC), RESC_POR | RESC_SW);
    c.write(reg::RESC, 0);

    // 6) Watchdog reset pulse.
    wdt0.write(true);
    wait(SC_ZERO_TIME);
    wdt0.write(false);
    wait(2, SC_US);
    CHECK_EQ(c.read(reg::RESC), RESC_WDT0);

    // 7) RST pin held for 10 us (LaunchPad RESET switch).
    ext_reset.write(true);
    wait(10, SC_US);
    CHECK(sys_reset.read());
    ext_reset.write(false);
    wait(10, SC_NS);
    CHECK(!sys_reset.read());
    CHECK_EQ(c.read(reg::RESC), RESC_WDT0 | RESC_EXT);

    // 8) TivaWare SysCtlClockSet to 50 MHz after the reset.
    fw::tivaware_clock_set(c, fw::SYSCTL_SYSDIV_4 | fw::SYSCTL_USE_PLL | fw::SYSCTL_XTAL_16MHZ | fw::SYSCTL_OSC_MAIN);
    c.sync();
    wait(SC_ZERO_TIME);
    CHECK_NEAR(sysclk.read(), 50e6, 1);
    CHECK_EQ(fw::tivaware_clock_get(c), 50000000u);
    CHECK_EQ(c.errors, 0u);
    sc_stop();
  };

  sc_start(1, SC_SEC);
  CHECK(count("pll_lock") >= 2);
  CHECK(count("system_reset") == 3);
  CHECK(uart0.seen.size() >= 3);   // 80 MHz, 16 MHz after reset, 50 MHz
  std::printf("simulated %s, %zu events\n", sc_time_stamp().to_string().c_str(), events.size());
  return mt::run_all_already_run();
}
