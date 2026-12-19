// SPDX-License-Identifier: Apache-2.0
// Params::sync_on_periph_write (2026-12-18, board integration).
// An interrupt handler clears its source with a peripheral write and returns at once. The
// peripheral drops its level IRQ one delta after the write (normal SystemC model). Without a
// sync after the write the core is still inside its quantum at exception return, sees the old
// high level and enters the handler again: one event, two handler runs (seen with GPTM, GPIO
// and PWM in the EK-TM4C123GXL twin). With the sync the handler runs once.
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_target_socket.h>

#include <cstring>

#include "dt/common/bus_router.hpp"
#include "dt/cpu/cortex_m4f/cortex_m4f_sc.hpp"
#include "mini_test.hpp"
#include "sc_ram.hpp"

using namespace sc_core;
using namespace dt::cpu::cortex_m4f;

// Level interrupt source: raise() sets it, any write clears it one delta later.
struct Periph : sc_module {
  tlm_utils::simple_target_socket<Periph> socket{"socket"};
  sc_signal<bool> irq{"irq"};
  sc_event clear_ev, raise_ev;
  bool want = false;
  SC_HAS_PROCESS(Periph);
  explicit Periph(sc_module_name n) : sc_module(n) {
    socket.register_b_transport(this, &Periph::b_transport);
    SC_METHOD(drive);
    sensitive << clear_ev << raise_ev;
    dont_initialize();
  }
  void b_transport(tlm::tlm_generic_payload& gp, sc_time&) {
    if (gp.is_write()) { want = false; clear_ev.notify(SC_ZERO_TIME); }
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
  }
  void raise() { want = true; raise_ev.notify(SC_ZERO_TIME); }
  void drive() { irq.write(want); }
};

static void put16(std::vector<uint8_t>& m, uint32_t a, uint16_t v) { m[a] = v & 0xFF; m[a + 1] = v >> 8; }
static void put32(std::vector<uint8_t>& m, uint32_t a, uint32_t v) { for (int i = 0; i < 4; ++i) m[a + i] = (v >> (8 * i)) & 0xFF; }

static void program(std::vector<uint8_t>& m) {
  put32(m, 0x00, 0x20001000);  // SP
  put32(m, 0x04, 0x00000101);  // Reset
  put32(m, 0x40, 0x00000201);  // IRQ0 (vector 16)
  // reset: NVIC_ISER0 = 1; b .
  put16(m, 0x100, 0x4802);  // ldr r0, [pc, #8]  -> 0x10C
  put16(m, 0x102, 0x2101);  // movs r1, #1
  put16(m, 0x104, 0x6001);  // str r1, [r0]
  put16(m, 0x106, 0xB662);  // cpsie i
  put16(m, 0x108, 0xE7FE);  // b .
  put16(m, 0x10A, 0xBF00);  // nop
  put32(m, 0x10C, 0xE000E100);
  // IRQ0 handler: clear the source, count, return
  put16(m, 0x200, 0x4803);  // ldr r0, [pc, #12] -> 0x210
  put16(m, 0x202, 0x2101);  // movs r1, #1
  put16(m, 0x204, 0x6001);  // str r1, [r0]      (peripheral write)
  put16(m, 0x206, 0x4A03);  // ldr r2, [pc, #12] -> 0x214
  put16(m, 0x208, 0x6813);  // ldr r3, [r2]
  put16(m, 0x20A, 0x3301);  // adds r3, #1
  put16(m, 0x20C, 0x6013);  // str r3, [r2]
  put16(m, 0x20E, 0x4770);  // bx lr
  put32(m, 0x210, 0x40000000);
  put32(m, 0x214, 0x20000000);
}

struct Bench : sc_module {
  ScRam code, sram;
  dt::common::BusRouter bus;
  CortexM4F cpu;
  Periph per;
  Bench(sc_module_name n, const Params& p)
      : sc_module(n), code("code", 4096), sram("sram", 4096), bus("bus"), cpu("cpu", p), per("per") {
    cpu.bus.bind(bus.target);
    bus.map(0x00000000, 4096, code.socket, "code");
    bus.map(0x20000000, 4096, sram.socket, "sram");
    bus.map(0x40000000, 4096, per.socket, "per");
    cpu.irq[0].bind(per.irq);
    program(code.mem);
  }
  uint32_t count() const { uint32_t v; std::memcpy(&v, &sram.mem[0], 4); return v; }
};

struct Driver : sc_module {
  SC_HAS_PROCESS(Driver);
  Bench &a, &b;
  Driver(sc_module_name n, Bench& x, Bench& y) : sc_module(n), a(x), b(y) { SC_THREAD(run); }
  void run() {
    for (int i = 0; i < 5; ++i) {
      wait(20, SC_US);
      a.per.raise();
      b.per.raise();
    }
  }
};

int sc_main(int, char**) {
  Params on;                      // default: sync_on_periph_write = true
  on.cpu_hz = 80e6;
  Params off = on;
  off.sync_on_periph_write = false;
  Bench a("with_sync", on), b("without_sync", off);
  Driver d("driver", a, b);
  sc_start(sc_time(200, SC_US));
  std::printf("handler runs for 5 interrupts: with sync %u, without sync %u\n", a.count(), b.count());
  CHECK_EQ(a.count(), 5u);
  CHECK(b.count() >= 5u);   // the old behaviour (usually 10) is kept selectable, not asserted
  return mt::run_all_already_run();
}
