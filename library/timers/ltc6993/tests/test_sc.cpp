// SPDX-License-Identifier: Apache-2.0
// LTC6993 SystemC scenario: a "firmware" kicks the watchdog on a GPIO net, then hangs.
//
//   fw (GPIO driver) --net trig--> wd (LTC6993-2, DIVCODE 5, 154k -> 100.9 ms) --net out--> probe
//   supply (analog V+) ramps up at 1 ms; a second part with POL = 1 shares the trigger net.
#include "dt/timers/ltc6993/ltc6993_sc.hpp"

#include <cstdio>
#include <string>
#include <vector>

#include "mini_test.hpp"

using namespace sc_core;
using dt::common::Drive;
using dt::common::Net;
namespace lt = dt::timers::ltc6993;

namespace {
constexpr double kTmaster = 154e3 / 50e3 * 1e-6;
constexpr double kTout = 32768 * kTmaster;
constexpr double kTstart = 500 * kTmaster;
constexpr double kTpd = 17e-9;

double now() { return sc_time_stamp().to_seconds(); }

// Records every resolved level change on a net.
struct Probe : sc_module {
  dt::common::NetPort in;
  std::vector<std::pair<double, bool>> edges;
  SC_HAS_PROCESS(Probe);
  explicit Probe(sc_module_name n) : sc_module(n), in("in") {
    SC_METHOD(on_change);
    sensitive << in;
    dont_initialize();
  }
  void on_change() { if (now() > 0) edges.emplace_back(now(), in->level()); }   // skip t=0 init
};

struct Firmware : sc_module {
  dt::common::NetPort pin;
  sc_signal<double>* vplus = nullptr;
  lt::Ltc6993* wd = nullptr;
  int drv = -1;
  double last_kick = 0;
  SC_HAS_PROCESS(Firmware);
  explicit Firmware(sc_module_name n) : sc_module(n), pin("pin") { SC_THREAD(run); }
  void end_of_elaboration() override { drv = pin->register_driver("fw.gpio"); }
  void kick() {
    pin->drive(drv, Drive::High);
    wait(2, SC_US);
    pin->drive(drv, Drive::Low);
    last_kick = now() - 2e-6;
  }
  void run() {
    pin->drive(drv, Drive::Low);
    wait(1, SC_MS);
    vplus->write(3.3);                    // power arrives at 1 ms
    wait(0.5, SC_MS);
    kick();                               // still in tSTART (ends at 2.54 ms): ignored
    CHECK(!wd->active());
    wait(5, SC_MS);
    CHECK(wd->started());
    for (int i = 0; i < 10; ++i) {        // healthy firmware: kick every 40 ms
      kick();
      wait(40, SC_MS);
      CHECK(wd->out_level());
    }
    // Firmware "hangs": no more kicks. Check just before and after the timeout edge.
    const double expire = last_kick + kTout + kTpd;
    wait(sc_time(expire - now() - 1e-6, SC_SEC));
    CHECK(wd->out_level());
    wait(2, SC_US);
    CHECK(!wd->out_level());
    // Recovery kick, then a run-time RSET change in the middle of the pulse.
    wait(10, SC_MS);
    kick();
    const double k = last_kick;
    wait(sc_time(kTout / 2 - (now() - k), SC_SEC));
    wd->set_rset(77e3);                   // half RSET: the second half takes half as long
    wait(sc_time(k + kTout * 0.75 + kTpd + 2e-6 - now(), SC_SEC));
    CHECK(!wd->out_level());
    CHECK_NEAR(wd->core().last_pulse_width_s(), kTout * 0.75, 1e-8);
    // Float the TRIG net: warning.
    pin->drive(drv, Drive::HiZ);
    wait(1, SC_MS);
    // Power off: OUT low.
    vplus->write(0.0);
    wait(1, SC_MS);
    CHECK(!wd->started());
    sc_stop();
  }
};
}  // namespace

int sc_main(int, char*[]) {
  Net trig("trig"), out("out"), out_inv("out_inv");
  sc_signal<double> vplus("vplus", 0.0);

  lt::Params p;                                   // LTC6993-2, 1M/523k, 154k
  lt::Ltc6993 wd("wd", p);
  lt::Params pi;
  pi.core.div_r1_ohm = 523e3;                     // DIVCODE 10: POL = 1, same NDIV
  pi.core.div_r2_ohm = 1000e3;
  lt::Ltc6993 wdi("wdi", pi);

  std::vector<dt::obs::Event> ev;
  wd.set_event_sink([&](const dt::obs::Event& e) { ev.push_back(e); });

  Firmware fw("fw");
  fw.vplus = &vplus;
  fw.wd = &wd;
  Probe po("po"), pinv("pinv");

  fw.pin.bind(trig);
  wd.trig.bind(trig);
  wd.out.bind(out);
  wd.vplus.bind(vplus);
  wdi.trig.bind(trig);                            // wdi: powered from t = 0 (no V+ bound)
  wdi.out.bind(out_inv);
  po.in.bind(out);
  pinv.in.bind(out_inv);

  sc_start();

  auto count = [&](const std::string& t) {
    int n = 0;
    for (auto& e : ev) n += e.type == t;
    return n;
  };
  // wd: one ignored kick in start-up, one long pulse with 9 retriggers, one recovery pulse.
  CHECK_EQ(wd.core().pulses(), 2u);
  CHECK_EQ(wd.core().retriggers(), 9u);
  CHECK_EQ(wd.core().timeouts(), 2u);
  CHECK_EQ(count("startup_done"), 1);
  CHECK_EQ(count("trig_floating"), 1);
  CHECK_EQ(count("power"), 2);                    // on at 1 ms, off at the end

  // OUT net: high at the first accepted kick + tPD, low at the timeout (tOUT after the last kick).
  CHECK(po.edges.size() >= 4);
  if (po.edges.size() >= 2) {
    CHECK(po.edges[0].second);
    CHECK_NEAR(po.edges[0].first, 1e-3 + 0.5e-3 + 2e-6 + 5e-3 + kTpd, 1e-9);
    CHECK(!po.edges[1].second);
    CHECK_NEAR(po.edges[1].first - po.edges[0].first, 9 * 0.040 + 9 * 2e-6 + kTout, 1e-6);
  }
  // wdi (POL = 1): low during start-up, high after it, low pulses on the same kicks.
  CHECK(pinv.edges.size() >= 3);
  if (pinv.edges.size() >= 2) {
    CHECK(pinv.edges[0].second);
    CHECK_NEAR(pinv.edges[0].first, kTstart + kTpd, 1e-9);
    CHECK(!pinv.edges[1].second);                 // first accepted kick (6.5 ms): low pulse
  }
  std::printf("wd OUT edges: %zu, wdi OUT edges: %zu, events: %zu\n", po.edges.size(), pinv.edges.size(),
              ev.size());
  return mt::run_all_already_run();
}
