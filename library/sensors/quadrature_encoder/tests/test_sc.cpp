// SPDX-License-Identifier: Apache-2.0
// The encoder drives board wires (dt::common::Net) like a push-pull encoder output.
#include <systemc>

#include "dt/common/net.hpp"
#include "dt/sensors/quadrature_encoder/encoder_sc.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::sensors::quadrature_encoder;

struct Watch : sc_module {
  dt::common::NetPort a{"a"};
  int edges = 0;
  SC_HAS_PROCESS(Watch);
  explicit Watch(sc_module_name n) : sc_module(n) { SC_THREAD(run); }
  void run() { while (true) { wait(a->value_changed_event()); ++edges; } }
};

int sc_main(int, char*[]) {
  QuadratureEncoder e("enc", Params{256, true, false, 0.0});
  dt::common::Net na("na"), nb("nb"), ni("ni");
  sc_signal<double> rpm("rpm", 0.0), ang("ang", 0.0);
  e.a_pad.bind(na); e.b_pad.bind(nb); e.idx_pad.bind(ni);
  e.speed_rpm.bind(rpm);
  e.angle_deg.bind(ang);
  Watch w("w");
  w.a.bind(na);
  struct Tb : sc_module {
    SC_HAS_PROCESS(Tb);
    sc_signal<double>* rpm; QuadratureEncoder* e; Watch* w; dt::common::Net* ni; sc_signal<double>* ang;
    Tb(sc_module_name n) : sc_module(n) { SC_THREAD(run); }
    void run() {
      wait(1, SC_US);
      CHECK(ni->state() == dt::common::NetState::High);      // index at angle 0
      rpm->write(60.0);                                       // 1 rev/s: 512 A edges per rev
      wait(100, SC_MS);
      CHECK(w->edges >= 50 && w->edges <= 52);                // 51.2 A edges
      CHECK_NEAR(ang->read(), 36.0, 0.5);
      rpm->write(0.0);
      const int before = w->edges;
      wait(10, SC_MS);
      CHECK_EQ(w->edges, before);
      sc_stop();
    }
  } tb("tb");
  tb.rpm = &rpm; tb.e = &e; tb.w = &w; tb.ni = &ni; tb.ang = &ang;
  sc_start(1, SC_SEC);
  return mt::run_all_already_run();
}
