// TPS3808G01 + LTC6993-2 watchdog: the watchdog's OUT drives the supervisor's MR pin on one
// wire. While the test feeds TRIG every 50 ms, OUT stays high and the CPU reset is released;
// when feeding stops, OUT falls after tOUT (100.9 ms) and the TPS3808 holds the reset, then
// releases it tD after feeding (and OUT) come back.
#define SC_INCLUDE_DYNAMIC_PROCESSES
#include <systemc>

#include "dt/board_parts/push_button.hpp"
#include "dt/common/net.hpp"
#include "dt/supervisors/tps3808/tps3808_sc.hpp"
#include "dt/timers/ltc6993/ltc6993_sc.hpp"
#include "mini_test.hpp"

using namespace sc_core;
namespace sup = dt::supervisors::tps3808;

int sc_main(int, char*[]) {
  sup::Tps3808 tps("tps");                       // CT open: tD = 20 ms
  dt::timers::ltc6993::Ltc6993 wd("wd");         // LTC6993HS6-2 defaults: tOUT = 100.9 ms
  dt::board_parts::PushButtonParams bp;
  bp.active_low = false;                         // drives TRIG high while "pressed"
  dt::board_parts::PushButton feeder("feeder", bp);

  dt::common::Net trig("trig"), wd_mr("wd_mr");
  sc_signal<bool> rst("rst");
  feeder.out(trig);
  wd.trig(trig);
  wd.out(wd_mr);
  tps.mr(wd_mr);
  tps.rst(rst);

  auto feed_until = [&](double until_s) {
    while (sc_time_stamp().to_seconds() + 50e-3 <= until_s) {
      feeder.click(1e-3);
      wait(50, SC_MS);
    }
  };

  sc_spawn([&] {
    // Power-up: OUT is low until the first TRIG edge, so MR holds the reset.
    wait(10, SC_MS);
    CHECK(rst.read());
    feeder.click(1e-3);                          // first feed at 10 ms
    wait(1, SC_MS);
    CHECK(wd_mr.state() == dt::common::NetState::High);
    CHECK(rst.read());                           // still inside tD
    wait(20, SC_MS);                             // t = 31 ms
    CHECK(!rst.read());
    feed_until(0.4);
    CHECK(!rst.read());
    const double last_feed = sc_time_stamp().to_seconds() - 50e-3;

    // Feeding stops: OUT falls tOUT after the last edge, MR resets the CPU.
    wait(sc_time(last_feed + 0.0995 - sc_time_stamp().to_seconds(), SC_SEC));
    CHECK(!rst.read());
    wait(2, SC_MS);
    CHECK(rst.read());
    CHECK(tps.cause() == sup::Cause::ManualReset);

    // Feeding resumes: released tD after OUT goes high again.
    wait(10, SC_MS);
    feeder.click(1e-3);
    wait(19.9, SC_MS);
    CHECK(rst.read());
    wait(0.2, SC_MS);
    CHECK(!rst.read());
    CHECK_EQ(tps.reset_count(), 2u);             // power-on + watchdog timeout
    sc_stop();
  });

  sc_start();
  return mt::run_all_already_run();
}
