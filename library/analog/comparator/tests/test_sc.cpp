// Comparator SystemC scenario: a TLV3011 watches a 3.3 V rail (divider on IN+, REF on IN-),
// its open-drain OUT shares a wire with a push button, out_level feeds a bool input.
#include <systemc>

#include <string>
#include <vector>

#include "dt/analog/comparator/comparator_sc.hpp"
#include "dt/board_parts/push_button.hpp"
#include "dt/common/net.hpp"
#include "mini_test.hpp"

using namespace sc_core;
namespace cmp = dt::analog::comparator;

int sc_main(int, char*[]) {
  dt::obs::Hub::instance().set_level("u_cmp", dt::obs::Level::Debug);
  cmp::Params p;
  p.core.ref_to = cmp::RefTo::InN;
  p.core.in_p_scale = 0.5;                 // 100k / 100k
  cmp::Comparator u("u_cmp", p);
  dt::board_parts::PushButton sw("sw");    // second open-drain source on the OUT wire
  sc_signal<double> rail("rail", 3.3), vref("vref");
  sc_signal<bool> lvl("lvl");
  dt::common::Net out_n("out_n");
  u.in_p(rail);
  u.out(out_n);
  u.out_level(lvl);
  u.ref(vref);
  sw.out(out_n);

  std::vector<dt::obs::Event> ev;
  u.set_event_sink([&](const dt::obs::Event& e) { ev.push_back(e); });

  struct Tb : sc_module {
    SC_HAS_PROCESS(Tb);
    std::function<void()> body;
    Tb(sc_module_name n, std::function<void()> b) : sc_module(n), body(std::move(b)) { SC_THREAD(go); }
    void go() { body(); sc_stop(); }
  };
  Tb tb("tb", [&] {
    wait(1, SC_US);
    CHECK_NEAR(vref.read(), 1.242, 1e-9);
    CHECK(lvl.read());
    CHECK(out_n.level());                         // released, pulled up
    rail.write(2.4);                              // below 2.484 V
    wait(13, SC_US);
    CHECK(out_n.level());                         // tPHL 13.5 us not over
    wait(1, SC_US);
    CHECK(!out_n.level());
    CHECK(!lvl.read());
    CHECK(u.core().toggles() == 1u);
    rail.write(3.3);
    wait(20, SC_US);
    CHECK(out_n.level());
    sw.press();                                   // other open-drain source pulls the wire
    wait(1, SC_US);
    CHECK(!out_n.level());
    CHECK(lvl.read());                            // the comparator itself still releases
    sw.release();
    wait(1, SC_US);
    CHECK(out_n.level());
    u.set_vdd(1.0);                               // supply gone: output released
    wait(1, SC_US);
    CHECK(out_n.level());
  });
  sc_start(1, SC_SEC);
  int outputs = 0;
  for (auto& e : ev) outputs += e.type == "output";
  CHECK(outputs >= 3);
  return mt::run_all_already_run();
}
