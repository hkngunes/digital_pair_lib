// SPDX-License-Identifier: Apache-2.0
// SystemC scenario: generic 1024-line encoder -> QEI0 (TivaWare QEIConfigure-style setup),
// position, index reset, velocity capture with timer interrupt, direction change interrupt.
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include "dt/common/bus.hpp"
#include "dt/sensors/quadrature_encoder/encoder_sc.hpp"
#include "dt/soc/tm4c123/qei/qei_sc.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::soc::tm4c123::qei;
namespace enc = dt::sensors::quadrature_encoder;

struct Cpu : sc_module {
  tlm_utils::simple_initiator_socket<Cpu> sock{"sock"};
  std::function<void(Cpu&)> program;
  SC_HAS_PROCESS(Cpu);
  explicit Cpu(sc_module_name n) : sc_module(n) { SC_THREAD(run); }
  tlm::tlm_response_status access(bool write, uint32_t off, uint32_t& v) {
    tlm::tlm_generic_payload gp;
    unsigned char buf[4];
    dt::common::store_le(buf, 4, v);
    dt::common::make_access(gp, write ? tlm::TLM_WRITE_COMMAND : tlm::TLM_READ_COMMAND, off, buf, 4);
    sc_time d(10, SC_NS);
    sock->b_transport(gp, d);
    wait(d);
    if (!write) v = static_cast<uint32_t>(dt::common::load_le(buf, 4));
    return gp.get_response_status();
  }
  void w(uint32_t off, uint32_t v) { access(true, off, v); }
  uint32_t r(uint32_t off) { uint32_t v = 0; access(false, off, v); return v; }
  void run() { if (program) program(*this); }
};

struct IrqCount : sc_module {
  sc_in<bool> in{"in"};
  int rises = 0;
  SC_HAS_PROCESS(IrqCount);
  explicit IrqCount(sc_module_name n) : sc_module(n) { SC_METHOD(on); sensitive << in.pos(); dont_initialize(); }
  void on() { ++rises; }
};

int sc_main(int, char*[]) {
  Qei qei0("qei0", Params{0, 80e6, "raz"});
  enc::QuadratureEncoder motor("motor", enc::Params{1024, true, false, 0.0});
  Cpu cpu("cpu");
  cpu.sock.bind(qei0.bus);
  sc_signal<bool> a("a"), b("b"), i("i"), irq("irq"), clk_en("clk_en", true);
  sc_signal<double> sysclk("sysclk", 80e6);
  motor.a.bind(a); motor.b.bind(b); motor.idx.bind(i);
  qei0.pha.bind(a); qei0.phb.bind(b); qei0.idx.bind(i);
  qei0.irq.bind(irq);
  qei0.sysclk_hz.bind(sysclk);
  qei0.clk_en.bind(clk_en);
  IrqCount irqs("irqs");
  irqs.in.bind(irq);

  cpu.program = [&](Cpu& c) {
    // QEIConfigure(QEI0, CAPTURE_A_B | RESET_IDX | QUADRATURE | NO_SWAP, 4095)
    c.w(MAXPOS, 4095);
    c.w(CTL, CTL_CAPMODE | CTL_RESMODE);
    // QEIVelocityConfigure(QEI0, VELDIV_1, 800000) -> 10 ms at 80 MHz; QEIVelocityEnable; QEIEnable
    c.w(LOAD, 800000 - 1);
    c.w(CTL, c.r(CTL) | CTL_VELEN);
    c.w(CTL, c.r(CTL) | CTL_ENABLE);
    c.w(INTEN, INT_TIMER | INT_DIR);
    motor.set_speed_rpm(600.0);        // 10 rev/s = 40960 counts/s
    wait(55, SC_MS);
    // Timer interrupts every 10 ms; SPEED ~ 409.6 counts per 10 ms.
    const uint32_t speed = c.r(SPEED);
    CHECK(speed >= 409 && speed <= 410);
    CHECK(irq.read());
    // 55 ms * 40960 = 2252.8 counts; index resets every 4096 -> POS ~ 2252.
    const uint32_t pos = c.r(POS);
    CHECK(pos >= 2250 && pos <= 2254);
    CHECK_EQ(c.r(STAT) & STAT_DIRECTION, 0u);
    c.w(ISC, INT_TIMER);
    // Reverse: direction interrupt.
    motor.set_speed_rpm(-300.0);
    wait(1, SC_MS);
    CHECK_EQ(c.r(STAT) & STAT_DIRECTION, STAT_DIRECTION);
    CHECK_EQ(c.r(RIS) & INT_DIR, INT_DIR);
    CHECK(c.r(POS) < pos);
    // 221 ms at 20480 counts/s backwards = 4526 counts: passes the index (POS = 0 there),
    // then wraps below 0 to MAXPOS: 2252.8 - 4526 + 4096 = ~1822.
    wait(220, SC_MS);
    const uint32_t p2 = c.r(POS);
    CHECK(p2 >= 1818 && p2 <= 1826);
    CHECK_EQ(c.r(RIS) & INT_INDEX, INT_INDEX);
    CHECK_EQ(c.r(STAT) & STAT_ERROR, 0u);       // normal motion never gives a phase error
    // Clock gating.
    clk_en.write(false);
    wait(SC_ZERO_TIME);
    uint32_t v = 0;
    CHECK_EQ(c.access(false, POS, v), tlm::TLM_GENERIC_ERROR_RESPONSE);
    sc_stop();
  };
  sc_start(1, SC_SEC);
  CHECK(irqs.rises >= 2);   // timer (10 ms), then direction after the clear
  return mt::run_all_already_run();
}
