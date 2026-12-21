// SPDX-License-Identifier: Apache-2.0
// Glue logic SystemC scenario on real nets:
//   1. SN74AC08: two "GPIO" drivers -> AND -> probe net.
//   2. 74LCX244: data + 1OE/2OE from a driver, outputs on nets, HiZ seen as Floating.
//   3. SN74LVC2T45: 3.3 V MCU side A <-> 1.8 V device side B, DIR flips, the device answers on B.
//   4. FXL4T245: OE high releases both sides; supply set to 0 V through vccb releases them too.
#include "dt/logic/glue_logic/glue_sc.hpp"

#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "mini_test.hpp"

using namespace sc_core;
using dt::common::Drive;
using dt::common::Net;
using dt::common::NetState;
namespace gl = dt::logic::glue_logic;

namespace {
double now() { return sc_time_stamp().to_seconds(); }

// A test driver with one driver slot on each of its nets.
struct Driver {
  Net* n; int id;
  Driver(Net& net, const char* who) : n(&net), id(net.register_driver(who)) {}
  void set(Drive d) { n->drive(id, d); }
};

struct Bench : sc_module {
  Net g_a{"g_a"}, g_b{"g_b"}, g_y{"g_y"};
  Net b_a0{"b_a0"}, b_a4{"b_a4"}, b_oe1{"b_oe1"}, b_oe2{"b_oe2"}, b_y0{"b_y0"}, b_y4{"b_y4"};
  Net t_a{"t_a"}, t_b{"t_b"}, t_dir{"t_dir"};
  Net f_a{"f_a"}, f_b{"f_b"}, f_oe{"f_oe"};
  sc_signal<double> f_vccb{"f_vccb"};
  gl::GlueLogic gate, buf, lvc, fxl;
  std::vector<std::string> events;

  static gl::Params part(gl::Part p) { gl::Params q; q.core.part = p; return q; }

  SC_HAS_PROCESS(Bench);
  explicit Bench(sc_module_name n)
      : sc_module(n), gate("u_and", part(gl::Part::Sn74ac08)), buf("u_244", part(gl::Part::Lcx244)),
        lvc("u_2t45", part(gl::Part::Sn74lvc2t45)), fxl("u_fxl", part(gl::Part::Fxl4t245)) {
    gate.a[0](g_a); gate.b[0](g_b); gate.y[0](g_y);
    buf.a[0](b_a0); buf.a[4](b_a4); buf.oe[0](b_oe1); buf.oe[1](b_oe2); buf.y[0](b_y0); buf.y[4](b_y4);
    lvc.a[0](t_a); lvc.b[0](t_b); lvc.dir(t_dir);
    fxl.a[0](f_a); fxl.b[0](f_b); fxl.oe[0](f_oe); fxl.vccb(f_vccb);
    auto sink = [this](const dt::obs::Event& e) { events.push_back(e.source + ":" + e.type); };
    for (gl::GlueLogic* m : {&gate, &buf, &lvc, &fxl}) m->set_event_sink(sink);
    SC_THREAD(script);
  }

  bool saw(const std::string& s) const {
    for (auto& e : events) if (e == s) return true;
    return false;
  }

  void script() {
    Driver ga(g_a, "fw.a"), gb(g_b, "fw.b");
    Driver ba0(b_a0, "fw.a0"), ba4(b_a4, "fw.a4"), oe1(b_oe1, "fw.oe1"), oe2(b_oe2, "fw.oe2");
    Driver mcu(t_a, "mcu.tx"), dev(t_b, "dev.tx"), dir(t_dir, "mcu.dir");
    Driver fa(f_a, "mcu.f"), foe(f_oe, "mcu.foe");
    f_vccb.write(1.8);
    ga.set(Drive::High); gb.set(Drive::Low);
    ba0.set(Drive::High); ba4.set(Drive::High); oe1.set(Drive::Low); oe2.set(Drive::High);
    mcu.set(Drive::High); dir.set(Drive::High);   // A -> B
    fa.set(Drive::High); foe.set(Drive::Low);
    wait(1, SC_US);

    // 1. AND gate.
    CHECK(g_y.state() == NetState::Low);
    gb.set(Drive::High);
    wait(7, SC_NS);
    CHECK(g_y.state() == NetState::Low);        // tpd 7.5 ns not yet over
    wait(1, SC_NS);
    CHECK(g_y.state() == NetState::High);

    // 2. 3-state buffer: 1OE enabled, 2OE disabled.
    CHECK(b_y0.state() == NetState::High);
    CHECK(b_y4.state() == NetState::Floating);
    oe2.set(Drive::Low);
    wait(10, SC_NS);
    CHECK(b_y4.state() == NetState::High);
    ba0.set(Drive::Low); oe1.set(Drive::High);  // data change and disable together
    wait(10, SC_NS);
    CHECK(b_y0.state() == NetState::Floating);
    ba4.set(Drive::HiZ);                        // floating input: warning, reads low
    wait(10, SC_NS);
    CHECK(saw("u_244:input_floating"));
    CHECK(b_y4.state() == NetState::Low);

    // 3. Translator: MCU (A) sends to the device (B).
    CHECK(t_b.state() == NetState::High);
    mcu.set(Drive::Low);
    wait(6, SC_NS);
    CHECK(t_b.state() == NetState::Low);
    // Turn around: MCU flips DIR, releases A, the device answers on B.
    dir.set(Drive::Low); mcu.set(Drive::HiZ);
    wait(20, SC_NS);
    CHECK(t_b.state() == NetState::Floating);   // translator released B, device not driving yet
    dev.set(Drive::High);
    wait(10, SC_NS);
    CHECK(t_a.state() == NetState::High);
    CHECK(saw("u_2t45:direction"));
    // Wrong turn-around: MCU drives A while DIR is B -> A: the net reports the clash.
    mcu.set(Drive::Low);
    wait(1, SC_NS);
    CHECK(t_a.state() == NetState::Conflict);
    mcu.set(Drive::HiZ);
    wait(1, SC_NS);

    // 4. FXL4T245 OE and VCCB.
    CHECK(f_b.state() == NetState::High);
    foe.set(Drive::High);
    wait(10, SC_NS);
    CHECK(f_b.state() == NetState::Floating);
    foe.set(Drive::Low);
    wait(10, SC_NS);
    CHECK(f_b.state() == NetState::High);
    f_vccb.write(0.0);
    wait(10, SC_NS);
    CHECK(f_b.state() == NetState::Floating);
    CHECK(saw("u_fxl:power"));
    f_vccb.write(1.8);
    wait(10, SC_NS);
    CHECK(f_b.state() == NetState::High);
    // Test hook: supply of the 244 dropped through set_supply (vcca not connected).
    oe1.set(Drive::Low);
    wait(10, SC_NS);
    CHECK(b_y0.state() == NetState::Low);
    buf.set_supply(0.0, 0.0);
    wait(10, SC_NS);
    CHECK(b_y0.state() == NetState::Floating);
    CHECK(buf.out(gl::Side::Y, 0) == gl::Out::HiZ);
    sc_stop();
  }
};
}  // namespace

int sc_main(int, char**) {
  Bench b("bench");
  sc_start();
  return mt::run_all_already_run();
}
