// Hot-swap SystemC scenario: a TPS2420 behind a GPIO-like EN wire, PG and FLT open-drain
// wires read like GPIO inputs, VOUT feeding a downstream analog input, fault -> irq-like bool.
#include <systemc>

#include <functional>
#include <vector>

#include "dt/board_parts/push_button.hpp"
#include "dt/common/net.hpp"
#include "dt/power/hot_swap/hot_swap_sc.hpp"
#include "mini_test.hpp"

using namespace sc_core;
namespace hs = dt::power::hot_swap;

struct Tb : sc_module {
  SC_HAS_PROCESS(Tb);
  std::function<void()> body;
  Tb(sc_module_name n, std::function<void()> b) : sc_module(n), body(std::move(b)) { SC_THREAD(go); }
  void go() { body(); sc_stop(); }
};

int sc_main(int, char*[]) {
  dt::obs::Hub::instance().set_level("u_hs", dt::obs::Level::Debug);
  hs::Params p;
  p.core.fault_mode = hs::FaultMode::Retry;
  hs::HotSwap u("u_hs", p);
  dt::board_parts::PushButton en_sw("en_sw");   // stands in for a GPIO pulling EN low
  dt::common::Net en_n("en_n"), pg_n("pg_n"), flt_n("flt_n");
  sc_signal<double> vin("vin", 12.0), iload("iload", 1.0), vout("vout"), imon("imon");
  sc_signal<bool> pg("pg"), flt("flt");
  u.en(en_n);
  u.vin(vin);
  u.iload(iload);
  u.vout(vout);
  u.imon(imon);
  u.pg_n(pg_n);
  u.flt_n(flt_n);
  u.power_good(pg);
  u.fault(flt);
  en_sw.out(en_n);

  std::vector<dt::obs::Event> ev;
  u.set_event_sink([&](const dt::obs::Event& e) { ev.push_back(e); });

  Tb tb("tb", [&] {
    wait(5, SC_MS);
    CHECK(!pg.read());                 // EN floating -> disabled [H-1]
    CHECK(pg_n.level());               // PG released
    CHECK_NEAR(vout.read(), 0.0, 1e-12);
    en_sw.press();                     // EN low: enable
    wait(0.5, SC_MS);
    CHECK(u.state() == hs::State::Starting);
    wait(1, SC_MS);
    CHECK(pg.read());
    CHECK(!pg_n.level());              // PG low = good
    CHECK(flt_n.level());
    CHECK_NEAR(vout.read(), 12.0 - 0.03, 1e-9);
    CHECK(imon.read() > 0.16 && imon.read() < 0.17);
    iload.write(3.0);                  // overload over ifault
    wait(4, SC_MS);
    CHECK(flt.read());
    CHECK(!flt_n.level());
    CHECK(!pg.read());
    CHECK_NEAR(vout.read(), 0.0, 1e-12);
    iload.write(1.0);
    wait(102, SC_MS);                  // retry 100 ms after the trip, then 1 ms start
    CHECK(!flt.read());
    CHECK(pg.read());
    vin.write(2.0);                    // input rail collapses
    wait(1, SC_MS);
    CHECK(!pg.read());
    vin.write(12.0);
    wait(2, SC_MS);
    CHECK(pg.read());
    en_sw.release();                   // EN floats again: disabled
    wait(1, SC_MS);
    CHECK(!pg.read());
  });
  sc_start(1, SC_SEC);
  int faults = 0;
  for (auto& e : ev) faults += e.type == "fault";
  CHECK_EQ(faults, 1);
  return mt::run_all_already_run();
}
