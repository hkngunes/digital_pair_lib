// TPS3808G01 SystemC scenario: the supervisor's rst output holds a TM4C123 system control
// model in reset (ext_reset, RESC.EXT), its RESET pin shares an open-drain wire with a button,
// MR is driven by a push button on its net and by a reset_button (C3 polarity), and the
// monitored rail and VDD come in as analog signals.
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include <string>
#include <vector>

#include "dt/board_parts/push_button.hpp"
#include "dt/board_parts/reset_button.hpp"
#include "dt/common/net.hpp"
#include "dt/soc/tm4c123/sysctl/sysctl_sc.hpp"
#include "dt/supervisors/tps3808/tps3808_sc.hpp"
#include "mini_test.hpp"

using namespace sc_core;
namespace sup = dt::supervisors::tps3808;
namespace sys = dt::soc::tm4c123::sysctl;

struct NoCpu : sc_module {   // the sysctl bus socket must be bound; nothing talks on it here
  tlm_utils::simple_initiator_socket<NoCpu> bus{"bus"};
  explicit NoCpu(sc_module_name n) : sc_module(n) {}
};

int sc_main(int, char*[]) {
  dt::obs::Hub::instance().set_level("tps", dt::obs::Level::Debug);
  sup::Params p;
  p.core.r1_ohm = 649e3;   // 3.3 V rail, trip 3.03 V falling, 3.08 V rising
  p.core.r2_ohm = 100e3;
  sup::Tps3808 tps("tps", p);
  sys::Sysctl sysctl("sysctl");
  NoCpu cpu("cpu");
  dt::board_parts::PushButton sw_mr("sw_mr");       // pulls MR to GND
  dt::board_parts::PushButton sw_wire("sw_wire");   // another open-drain source on RESET
  dt::board_parts::ResetButton rb("rb");            // C3 output -> mr_assert

  sc_signal<double> rail("rail", 3.3), vdd("vdd", 3.3);
  sc_signal<bool> rst("rst"), sys_reset("sys_reset"), rb_rst("rb_rst");
  dt::common::Net reset_n("reset_n"), mr_n("mr_n");

  cpu.bus.bind(sysctl.bus);
  tps.vmon(rail);
  tps.vdd(vdd);
  tps.rst(rst);
  tps.reset_n(reset_n);
  tps.mr(mr_n);
  tps.mr_assert(rb_rst);
  sysctl.ext_reset(rst);
  sysctl.sys_reset(sys_reset);
  sw_mr.out(mr_n);
  sw_wire.out(reset_n);
  rb.rst(rb_rst);

  std::vector<dt::obs::Event> ev;
  tps.set_event_sink([&](const dt::obs::Event& e) { ev.push_back(e); });
  auto count = [&](const std::string& type, const std::string& k, const std::string& v) {
    int n = 0;
    for (auto& e : ev) n += e.type == type && e.data.count(k) && e.data.at(k) == v;
    return n;
  };
  auto low = [](const dt::common::Net& n) { return n.state() == dt::common::NetState::Low; };
  auto high = [](const dt::common::Net& n) { return n.state() == dt::common::NetState::High; };

  sc_spawn([&] {
    // 1) Power-on: RESET low for tD = 20 ms (CT open), CPU side held in reset.
    wait(1, SC_US);
    CHECK(tps.reset_asserted());
    CHECK(rst.read());
    CHECK(low(reset_n));
    CHECK(sys_reset.read());
    CHECK(high(mr_n));                          // internal MR pull-up
    wait(19.9, SC_MS);
    CHECK(rst.read());
    wait(0.2, SC_MS);                           // t = 20.101 ms
    CHECK(!rst.read());
    CHECK(high(reset_n));                       // board pull-up
    CHECK(!sys_reset.read());
    CHECK(sysctl.core().resc() & sys::bits::RESC_EXT);

    // 2) Brown-out on the 3.3 V rail: 1 ms at 2.8 V.
    rail.write(2.8);
    wait(25, SC_US);
    CHECK(rst.read());
    CHECK(tps.cause() == sup::Cause::Sense);
    wait(1, SC_MS);
    rail.write(3.3);
    wait(19.9, SC_MS);
    CHECK(rst.read());
    wait(0.2, SC_MS);
    CHECK(!rst.read());

    // 3) 5 us dip: rejected (tw = 20 us).
    rail.write(2.5);
    wait(5, SC_US);
    rail.write(3.3);
    wait(1, SC_MS);
    CHECK(!rst.read());
    CHECK_EQ(count("glitch_rejected", "input", "sense"), 1);

    // 4) MR button on the MR net.
    sw_mr.press();
    wait(1, SC_US);
    CHECK(low(mr_n));
    CHECK(rst.read());
    CHECK(tps.cause() == sup::Cause::ManualReset);
    wait(50, SC_MS);
    sw_mr.release();
    wait(19.9, SC_MS);
    CHECK(rst.read());
    wait(0.2, SC_MS);
    CHECK(!rst.read());

    // 5) reset_button (C3) on mr_assert: 10 ms click.
    rb.click(10e-3);
    wait(1, SC_US);
    CHECK(rst.read());
    wait(30.1, SC_MS);                          // 10 ms held + 20 ms delay
    CHECK(!rst.read());

    // 6) Another open-drain source on RESET: wire goes low, TPS3808 output stays released.
    sw_wire.press();
    wait(1, SC_US);
    CHECK(low(reset_n));
    CHECK(!rst.read());
    sw_wire.release();
    wait(1, SC_US);
    CHECK(high(reset_n));

    // 7) VDD sag below 1.7 V: asserted at once, released tD after it returns.
    vdd.write(1.4);
    wait(1, SC_US);
    CHECK(rst.read());
    CHECK(tps.cause() == sup::Cause::VddLow);
    vdd.write(3.3);
    wait(20.1, SC_MS);
    CHECK(!rst.read());

    CHECK_EQ(tps.reset_count(), 5u);   // power-on, brown-out, MR, reset_button, VDD
    CHECK_EQ(count("reset", "state", "asserted"), 5);
    CHECK_EQ(count("reset", "state", "released"), 5);
    sc_stop();
  });

  sc_start();
  return mt::run_all_already_run();
}
