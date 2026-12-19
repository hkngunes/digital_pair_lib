// SPDX-License-Identifier: Apache-2.0
// Ports added by the board integration (2026-12-18):
//   adc_clk_hz  sysclk while the PLL is off, PLL VCO / 25 = 16 MHz once it runs (80 MHz sysclk)
//   usbpll_hz   0 while the USB PLL is powered down, 60 MHz after RCC2.USBPWRDN = 0 and lock
//   por         holding it resets the system (sys_reset) and RESC reads POR after release
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include "dt/common/bus.hpp"
#include "dt/soc/tm4c123/sysctl/sysctl_sc.hpp"
#include "firmware_sequences.hpp"
#include "mini_test.hpp"

using namespace sc_core;
namespace reg = dt::soc::tm4c123::sysctl::reg;

struct Tester : sc_module {
  tlm_utils::simple_initiator_socket<Tester> bus{"bus"};
  std::function<void(Tester&)> body;
  sc_time local = SC_ZERO_TIME;
  SC_HAS_PROCESS(Tester);
  explicit Tester(sc_module_name n) : sc_module(n) { SC_THREAD(run); }
  void run() { if (body) body(*this); sc_stop(); }
  uint32_t access(tlm::tlm_command c, uint32_t off, uint32_t v) {
    uint8_t b[4];
    dt::common::store_le(b, 4, v);
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, c, off, b, 4);
    sc_time d = SC_ZERO_TIME;
    bus->b_transport(gp, d);
    wait(sc_time(100, SC_NS));   // let time pass like a polling CPU
    return static_cast<uint32_t>(dt::common::load_le(b, 4));
  }
  uint32_t read(uint32_t off) { return access(tlm::TLM_READ_COMMAND, off, 0); }
  void write(uint32_t off, uint32_t v) { access(tlm::TLM_WRITE_COMMAND, off, v); }
};

int sc_main(int, char**) {
  dt::soc::tm4c123::sysctl::Sysctl sys("sysctl");
  Tester t("t");
  t.bus.bind(sys.bus);
  sc_signal<double> adc("adc"), usb("usb"), sysclk("sysclk");
  sc_signal<bool> por("por"), sys_reset("sys_reset");
  sys.adc_clk_hz.bind(adc);
  sys.usbpll_hz.bind(usb);
  sys.sysclk_hz.bind(sysclk);
  sys.por.bind(por);
  sys.sys_reset.bind(sys_reset);
  t.body = [&](Tester& c) {
    sc_core::wait(sc_time(10, SC_US));
    CHECK_EQ(adc.read(), sysclk.read());           // PLL powered down at reset: system clock
    CHECK_EQ(usb.read(), 0.0);                     // USB PLL powered down
    CHECK(fw::valvano_pll_init(c));
    sc_core::wait(sc_time(10, SC_US));
    CHECK_EQ(sysclk.read(), 80e6);
    CHECK_EQ(adc.read(), 16e6);                    // 400 MHz / 25
    c.write(reg::RCC2, c.read(reg::RCC2) & ~(1u << 14));   // USBPWRDN = 0
    sc_core::wait(sc_time(1, SC_MS));
    CHECK_EQ(usb.read(), 60e6);
    // power-on reset input
    por.write(true);
    sc_core::wait(sc_time(5, SC_US));
    CHECK(sys_reset.read());
    por.write(false);
    sc_core::wait(sc_time(5, SC_US));
    CHECK(!sys_reset.read());
    CHECK((c.read(reg::RESC) & 0x2u) != 0);        // POR
    CHECK_EQ(adc.read(), sysclk.read());           // clocks back to reset state
  };
  sc_start(sc_time(1, SC_SEC));
  return mt::run_all_already_run();
}
