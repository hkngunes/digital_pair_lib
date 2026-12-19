// Smoke tests for library/common: BusRouter + RegTarget + Net + Publisher.
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>
#include <cstdio>

#include "dt/common/bus_router.hpp"
#include "dt/common/clock.hpp"
#include "dt/common/irq_merge.hpp"
#include "dt/common/net.hpp"
#include "dt/common/reg_target.hpp"

using namespace sc_core;
static int fails = 0;
#define CHECK(c) do { if (!(c)) { ++fails; std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)

struct Tester : sc_module {
  tlm_utils::simple_initiator_socket<Tester> sock{"sock"};
  dt::common::Net* net = nullptr;
  int d1 = -1, d2 = -1;
  SC_HAS_PROCESS(Tester);
  explicit Tester(sc_module_name n) : sc_module(n) { SC_THREAD(run); }
  uint32_t rd(uint64_t a, unsigned len, tlm::tlm_response_status* st = nullptr) {
    unsigned char b[4] = {}; tlm::tlm_generic_payload gp; sc_time d = SC_ZERO_TIME;
    dt::common::make_access(gp, tlm::TLM_READ_COMMAND, a, b, len); sock->b_transport(gp, d);
    if (st) *st = gp.get_response_status();
    return static_cast<uint32_t>(dt::common::load_le(b, len));
  }
  tlm::tlm_response_status wr(uint64_t a, unsigned len, uint32_t v) {
    unsigned char b[4]; dt::common::store_le(b, len, v); tlm::tlm_generic_payload gp; sc_time d = SC_ZERO_TIME;
    dt::common::make_access(gp, tlm::TLM_WRITE_COMMAND, a, b, len); sock->b_transport(gp, d);
    return gp.get_response_status();
  }
  void run() {
    CHECK(rd(0x4000C030, 4) == 0x300);                 // reset value
    CHECK(wr(0x4000C030, 4, 0xFFFFFFFF) == tlm::TLM_OK_RESPONSE);
    CHECK(rd(0x4000C030, 4) == 0xFFFF);                // write mask
    CHECK(wr(0x4000C031, 1, 0x12) == tlm::TLM_OK_RESPONSE);
    CHECK(rd(0x4000C030, 4) == 0x12FF);                // byte lane merge
    CHECK(rd(0x4000C031, 1) == 0x12);
    tlm::tlm_response_status st;
    rd(0x4000C034, 4, &st); CHECK(st == tlm::TLM_ADDRESS_ERROR_RESPONSE);  // no register
    rd(0x50000000, 4, &st); CHECK(st == tlm::TLM_ADDRESS_ERROR_RESPONSE);  // unmapped
    CHECK(rd(0x4000C000, 4) == 7);                     // read hook
    // Net resolution
    net->drive(d1, dt::common::Drive::PullUp); wait(SC_ZERO_TIME);
    CHECK(net->state() == dt::common::NetState::High);
    net->drive(d2, dt::common::Drive::Low); wait(SC_ZERO_TIME);
    CHECK(net->state() == dt::common::NetState::Low);
    net->drive(d1, dt::common::Drive::High); wait(SC_ZERO_TIME);
    CHECK(net->state() == dt::common::NetState::Conflict);
    net->drive(d1, dt::common::Drive::HiZ); net->drive(d2, dt::common::Drive::HiZ); wait(SC_ZERO_TIME);
    CHECK(net->state() == dt::common::NetState::Floating && !net->level());
  }
};

int sc_main(int, char**) {
  dt::common::BusRouter bus("bus");
  dt::common::RegTarget uart("uart");
  uart.add_storage(0x030, "CTL", 0x300, 0xFFFF);
  uart.add(0x000, "DR", {[] { return 7u; }, nullptr, nullptr, false});
  Tester t("t");
  dt::common::Net net("pf4");
  t.net = &net; t.d1 = net.register_driver("gpio"); t.d2 = net.register_driver("sw1");
  t.sock.bind(bus.target);
  bus.map(0x4000C000, 0x1000, uart.socket, "uart0");
  int events = 0;
  dt::obs::Hub::instance().add_sink([&](const dt::obs::Event& e) { if (e.type == "net_conflict") ++events; });
  // IrqMerge (2026-12-18): OR of its inputs
  sc_core::sc_signal<bool> a("a"), b("b"), y("y");
  dt::common::IrqMerge orr("orr", 2);
  orr.in[0].bind(a); orr.in[1].bind(b); orr.out.bind(y);
  struct OrDrv : sc_core::sc_module {
    SC_HAS_PROCESS(OrDrv);
    sc_core::sc_signal<bool>&a, &b, &y; int& f;
    OrDrv(sc_core::sc_module_name n, sc_core::sc_signal<bool>& x, sc_core::sc_signal<bool>& z, sc_core::sc_signal<bool>& o, int& ff)
        : sc_module(n), a(x), b(z), y(o), f(ff) { SC_THREAD(run); }
    void run() {
      wait(1, sc_core::SC_NS); if (y.read()) { ++f; std::printf("FAIL or idle\n"); }
      b.write(true); wait(1, sc_core::SC_NS); if (!y.read()) { ++f; std::printf("FAIL or b\n"); }
      a.write(true); b.write(false); wait(1, sc_core::SC_NS); if (!y.read()) { ++f; std::printf("FAIL or a\n"); }
      a.write(false); wait(1, sc_core::SC_NS); if (y.read()) { ++f; std::printf("FAIL or none\n"); }
    }
  } ordrv("ordrv", a, b, y, fails);
  // time_until (2026-12-18): a deadline closer than the resolution rounds up, never to zero
  const double now = 0.0239460000000001, dl = now + 1e-16;
  CHECK(dt::common::time_until(dl, now) == sc_core::sc_get_time_resolution());
  CHECK(dt::common::time_until(now, now) == sc_core::SC_ZERO_TIME);
  CHECK(dt::common::time_until(now + 1e-6, now) == sc_core::sc_time(1, sc_core::SC_US));
  sc_start();
  CHECK(events == 1);
  std::printf("%s (%d failures)\n", fails ? "FAIL" : "PASS", fails);
  return fails ? 1 : 0;
}
