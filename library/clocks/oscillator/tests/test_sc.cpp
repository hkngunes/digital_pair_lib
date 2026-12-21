// Oscillator SystemC scenario: the clock output drives a clock input (C1), the OE pad is a
// wire pulled low by a push button (stands in for a GPIO), VDD comes in as an analog signal.
#include <systemc>

#include <functional>
#include <vector>

#include "dt/board_parts/push_button.hpp"
#include "dt/clocks/oscillator/oscillator_sc.hpp"
#include "dt/common/net.hpp"
#include "mini_test.hpp"

using namespace sc_core;
namespace osc = dt::clocks::oscillator;

// A clock consumer: counts cycles with the functional clock rule (C1).
struct Consumer : sc_module {
  dt::common::ClockInPort clk_in{"clk_in"};
  double hz = 0, since = 0, cycles = 0;
  std::vector<double> changes;
  SC_HAS_PROCESS(Consumer);
  explicit Consumer(sc_module_name n) : sc_module(n) {
    SC_METHOD(on_clk);
    sensitive << clk_in;
    dont_initialize();
  }
  void on_clk() {
    const double t = sc_time_stamp().to_seconds();
    cycles += hz * (t - since);
    since = t;
    hz = clk_in->read();
    changes.push_back(t);
  }
  double count_now() const { return cycles + hz * (sc_time_stamp().to_seconds() - since); }
};

struct Tb : sc_module {
  SC_HAS_PROCESS(Tb);
  std::function<void()> body;
  Tb(sc_module_name n, std::function<void()> b) : sc_module(n), body(std::move(b)) { SC_THREAD(go); }
  void go() { body(); sc_stop(); }
};

int sc_main(int, char*[]) {
  osc::Oscillator x("x1");   // XO32025UITA, 25 MHz default
  Consumer fpga("fpga");
  dt::board_parts::PushButton oe_sw("oe_sw");
  dt::common::ClockRate clk("clk");
  dt::common::Net oe_n("oe_n");
  sc_signal<double> vdd("vdd", 3.3);
  sc_signal<bool> run("run");
  x.clk(clk);
  x.oe(oe_n);
  x.vdd(vdd);
  x.running(run);
  fpga.clk_in(clk);
  oe_sw.out(oe_n);

  Tb tb("tb", [&] {
    wait(4, SC_MS);
    CHECK_NEAR(clk.read(), 0.0, 0);          // start-up 5 ms
    wait(2, SC_MS);
    CHECK_NEAR(clk.read(), 25e6, 1e-6);
    CHECK(run.read());
    wait(1, SC_MS);
    CHECK_NEAR(fpga.count_now(), 25e6 * 2e-3, 1.0);   // 2 ms of clock since 5 ms
    oe_sw.press();                           // OE low: output off
    wait(1, SC_US);
    CHECK_NEAR(clk.read(), 0.0, 0);
    CHECK(!run.read());
    oe_sw.release();                         // OE floating: on again
    wait(1, SC_US);
    CHECK_NEAR(clk.read(), 25e6, 1e-6);
    vdd.write(2.0);                          // supply drop
    wait(1, SC_US);
    CHECK(!run.read());
    vdd.write(3.3);
    wait(6, SC_MS);
    CHECK(run.read());
    x.set_ppm(20);
    wait(1, SC_US);
    CHECK_NEAR(clk.read(), 25e6 * (1 + 20e-6), 1e-6);
  });
  sc_start(1, SC_SEC);
  return mt::run_all_already_run();
}
