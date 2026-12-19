// SPDX-License-Identifier: Apache-2.0
// SystemC scenario: CPU master + BusRouter + Hibernation module, WAKE pin on a Net shared
// with a "button" (LaunchPad SW2), system reset line, RCGCHIB gate.
//  1. RTC match interrupt on the NVIC line after 2 s.
//  2. HibernateRequest with pin + RTC wake: vdd_on falls, sys_por holds the chip; a button
//     press wakes it, sys_por is released after the hold time, RIS shows EXTW.
//  3. Battery-backed data survives the hibernation and a system reset.
//  4. clk_en = false -> register access is a bus error, the RTC keeps counting.
#include <systemc>
#include <tlm_utils/simple_initiator_socket.h>

#include <cstdio>

#include "dt/common/bus_router.hpp"
#include "dt/soc/tm4c123/hibernation/hib_sc.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::soc::tm4c123::hibernation;
using namespace dt::soc::tm4c123::hibernation::bits;

constexpr uint64_t HIB = 0x400FC000;

struct Master : sc_module {
  tlm_utils::simple_initiator_socket<Master> socket;
  tlm::tlm_response_status last = tlm::TLM_OK_RESPONSE;
  explicit Master(sc_module_name n) : sc_module(n), socket("socket") {}
  void access(tlm::tlm_command c, uint64_t a, unsigned char* d) {
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, c, a, d, 4);
    sc_time t = SC_ZERO_TIME; socket->b_transport(gp, t); wait(t + sc_time(62.5, SC_NS));
    last = gp.get_response_status();
  }
  void wr(uint64_t a, uint32_t v) { unsigned char d[4]; dt::common::store_le(d, 4, v); access(tlm::TLM_WRITE_COMMAND, a, d); }
  uint32_t rd(uint64_t a) { unsigned char d[4] = {}; access(tlm::TLM_READ_COMMAND, a, d); return (uint32_t)dt::common::load_le(d, 4); }
};

struct Tb : sc_module {
  Master cpu{"cpu"};
  dt::common::BusRouter router{"router"};
  Hibernation hib{"hib"};
  dt::common::Net sw2{"sw2"};
  dt::common::Signal irq43{"irq43"}, vdd_on{"vdd_on"}, retain{"retain"}, clk_en{"clk_en"};
  dt::common::ResetLine sys_por{"sys_por"}, sys_reset{"sys_reset"};
  int button = -1;
  unsigned irq_edges = 0;
  sc_time por_fall;
  SC_HAS_PROCESS(Tb);
  explicit Tb(sc_module_name n) : sc_module(n) {
    cpu.socket.bind(router.target);
    router.map(HIB, 0x1000, hib.bus, "hib");
    hib.irq.bind(irq43);
    hib.wake.bind(sw2);
    hib.vdd_on.bind(vdd_on);
    hib.gpio_retain.bind(retain);
    hib.sys_por.bind(sys_por);
    hib.clk_en.bind(clk_en);
    hib.reset.bind(sys_reset);
    SC_THREAD(run);
    set_stack_size(256 * 1024);
    SC_METHOD(on_irq); sensitive << irq43.posedge_event(); dont_initialize();
    SC_METHOD(on_por); sensitive << sys_por.negedge_event(); dont_initialize();
  }
  void end_of_elaboration() override { button = sw2.register_driver("sw2"); }
  void on_irq() { ++irq_edges; }
  void on_por() { por_fall = sc_time_stamp(); }
  void wrc() { while (!(cpu.rd(HIB + reg::CTL) & CTL_WRC)) wait(10, SC_US); }
  void wr(uint32_t off, uint32_t v) { cpu.wr(HIB + off, v); wrc(); }
  uint32_t rd(uint32_t off) { return cpu.rd(HIB + off); }

  void run() {
    clk_en.write(true);
    wait(1, SC_US);
    CHECK(sw2.level());  // pulled up by the module
    // ---- 1. RTC + match interrupt (TivaWare sequence) -----------------------------------
    wr(reg::CTL, CTL_CLK32EN);
    wr(reg::RTCLD, 1000);
    wr(reg::CTL, rd(reg::CTL) | CTL_RTCEN);
    wr(reg::RTCM0, 1002);
    wr(reg::IC, INT_WC);
    wr(reg::IM, INT_RTCALT0);
    const sc_time t0 = sc_time_stamp();
    wait(1900, SC_MS);
    CHECK_EQ(irq_edges, 0u);
    wait(200, SC_MS);
    CHECK_EQ(irq_edges, 1u);
    CHECK_EQ(rd(reg::RTCC), 1002u);
    wr(reg::IC, INT_RTCALT0);
    wait(1, SC_US);
    CHECK(!irq43.read());
    std::printf("  RTC match after %.6f s\n", (sc_time_stamp() - t0).to_seconds());

    // ---- 2. hibernate, wake on SW2 ---------------------------------------------------------
    wr(reg::DATA, 0x12345678);
    wr(reg::RTCM0, rd(reg::RTCC) + 3600);
    wr(reg::CTL, rd(reg::CTL) | CTL_PINWEN | CTL_RTCWEN);
    cpu.wr(HIB + reg::CTL, rd(reg::CTL) | CTL_HIBREQ);   // the CPU loses power when it completes
    wait(200, SC_US);
    CHECK(!vdd_on.read());
    CHECK(sys_por.read());
    CHECK(!retain.read());
    wait(1, SC_SEC);
    sw2.drive(button, dt::common::Drive::Low);          // press SW2
    wait(2, SC_US);
    CHECK(vdd_on.read());
    CHECK(sys_por.read());                               // still held (por_hold_s = 10 us)
    sw2.drive(button, dt::common::Drive::HiZ);
    wait(20, SC_US);
    CHECK(!sys_por.read());
    // after the power-on reset the firmware asks why it woke up
    CHECK_EQ(rd(reg::RIS) & INT_EXTW, INT_EXTW);
    CHECK_EQ(rd(reg::CTL) & CTL_HIBREQ, 0u);

    // ---- 3. data survives hibernation and a system reset -------------------------------
    sys_reset.write(true);
    wait(1, SC_US);
    sys_reset.write(false);
    wait(1, SC_US);
    CHECK_EQ(rd(reg::DATA), 0x12345678u);
    CHECK(rd(reg::CTL) & CTL_RTCEN);

    // ---- 4. RCGCHIB gate --------------------------------------------------------------------
    const uint32_t before = rd(reg::RTCC);
    clk_en.write(false);
    wait(1, SC_SEC);
    cpu.rd(HIB + reg::RTCC);
    CHECK(cpu.last == tlm::TLM_GENERIC_ERROR_RESPONSE);
    clk_en.write(true);
    wait(1, SC_US);
    CHECK_EQ(rd(reg::RTCC), before + 1);
    sc_stop();
  }
};

int sc_main(int, char*[]) {
  auto* tb = new Tb("tb");
  sc_start(30, SC_SEC);
  (void)tb;
  return mt::run_all_already_run();
}
