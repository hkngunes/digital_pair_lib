// SystemC/TLM test: EK-TM4C123GXL GPIO scenario through the common BusRouter.
// The firmware thread does what a register-level LaunchPad program does
// (absolute addresses, 32-bit accesses); buttons and the RGB LED are the
// generic board parts on dt::common::Net wires.
#include <systemc>
#include <tlm_utils/simple_initiator_socket.h>

#include <vector>

#include "dt/board_parts/led.hpp"
#include "dt/board_parts/push_button.hpp"
#include "dt/common/bus_router.hpp"
#include "dt/soc/tm4c123/gpio/gpio_sc.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::soc::tm4c123::gpio;
using dt::common::Drive;
using dt::common::Net;

static Params port_params(char p) { Params x; x.port = PortConfig::tm4c123(p); return x; }

// Test-system driver on a net (like a lab probe that can drive).
struct Probe {
  Net& net; int id;
  Probe(Net& n, const char* who) : net(n), id(n.register_driver(who)) {}
  void drive(Drive d) { net.drive(id, d); }
};

struct Bench : sc_module {
  tlm_utils::simple_initiator_socket<Bench> sock{"sock"};
  dt::common::BusRouter bus{"bus"};
  GpioPort gpioa{"gpioa", port_params('A')}, gpiob{"gpiob", port_params('B')};
  GpioPort gpiod{"gpiod", port_params('D')}, gpiof{"gpiof", port_params('F')};
  // Board nets (EK-TM4C123GXL)
  sc_vector<Net> pf{"pf", 5};
  Net pb6_pd0{"pb6_pd0"};          // R9 0-ohm link [S-5]
  Net pa0{"pa0"}, pa1{"pa1"};
  // System control signals (normally from the sysctl model)
  sc_signal<bool> rcgc_a{"rcgc_a", false}, rcgc_b{"rcgc_b", false}, rcgc_d{"rcgc_d", false}, rcgc_f{"rcgc_f", false};
  sc_signal<uint32_t> hbctl{"hbctl", 0};   // sysctl GPIOHBCTL vector
  sc_signal<bool> irq_f{"irq_f"}, irq_d{"irq_d"}, u0rx{"u0rx"}, u0tx{"u0tx", true};
  sc_signal<bool> rst_f{"rst_f", false};   // sysctl gpio_rst[5] (reset input, 2026-12-19)
  // Board parts
  dt::board_parts::RgbLed led{"led"};
  dt::board_parts::PushButton sw1{"sw1"}, sw2{"sw2"};
  std::vector<dt::obs::Event> events;
  Probe* pa0_probe = nullptr;

  SC_HAS_PROCESS(Bench);
  explicit Bench(sc_module_name n) : sc_module(n) {
    sock.bind(bus.target);
    struct { GpioPort* p; } ports[] = {{&gpioa}, {&gpiob}, {&gpiod}, {&gpiof}};
    for (auto& e : ports) {
      const PortConfig& c = e.p->core().config();
      bus.map(c.apb_base, GpioPort::kWindow, e.p->apb, std::string(e.p->name()) + "_apb");
      bus.map(c.ahb_base, GpioPort::kWindow, e.p->ahb, std::string(e.p->name()) + "_ahb");
    }
    gpioa.clk_en(rcgc_a); gpiob.clk_en(rcgc_b); gpiod.clk_en(rcgc_d); gpiof.clk_en(rcgc_f);
    gpiof.hbctl(hbctl);
    for (unsigned i = 0; i < 5; ++i) gpiof.pad[i](pf[i]);
    gpiof.irq(irq_f);
    gpiof.reset(rst_f);
    gpiod.irq(irq_d);
    gpiob.pad[6](pb6_pd0);
    gpiod.pad[0](pb6_pd0);
    gpioa.pad[0](pa0); gpioa.pad[1](pa1);
    gpioa.din[0](u0rx);
    gpioa.bind_alt(1, 1, u0tx);           // PA1 = U0TX (PCTL 1)
    led.r(pf[1]); led.b(pf[2]); led.g(pf[3]);
    sw1.out(pf[4]); sw2.out(pf[0]);
    dt::obs::Hub::instance().add_sink([this](const dt::obs::Event& e) { events.push_back(e); });
    SC_THREAD(firmware);
  }

  tlm::tlm_response_status acc(tlm::tlm_command cmd, uint64_t a, uint32_t& v) {
    unsigned char buf[4];
    dt::common::store_le(buf, 4, v);
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, cmd, a, buf, 4);
    sc_time d = SC_ZERO_TIME;
    sock->b_transport(gp, d);
    if (cmd == tlm::TLM_READ_COMMAND) v = static_cast<uint32_t>(dt::common::load_le(buf, 4));
    return gp.get_response_status();
  }
  void wr(uint64_t a, uint32_t v) { CHECK(acc(tlm::TLM_WRITE_COMMAND, a, v) == tlm::TLM_OK_RESPONSE); wait(SC_ZERO_TIME); wait(SC_ZERO_TIME); }
  uint32_t rd(uint64_t a) { uint32_t v = 0; CHECK(acc(tlm::TLM_READ_COMMAND, a, v) == tlm::TLM_OK_RESPONSE); return v; }
  int count(const char* type) { int n = 0; for (auto& e : events) n += e.type == type; return n; }
  void settle() { wait(1, SC_US); }

  void firmware() {
    const uint64_t F = 0x40025000, FA = 0x4005D000, B = 0x40005000, D = 0x40007000, A = 0x40004000;
    uint32_t v = 0;
    // 1. Port F clock off -> bus error (CPU would take a bus fault) [G-5]
    CHECK(acc(tlm::TLM_READ_COMMAND, F + reg::DATA_END, v) == tlm::TLM_GENERIC_ERROR_RESPONSE);
    rcgc_a = true; rcgc_b = true; rcgc_d = true; rcgc_f = true;
    settle();

    // 2. LaunchPad init: unlock PF0, LEDs out, buttons in with pull-ups, falling-edge IRQ
    wr(F + reg::LOCK, reg::LOCK_KEY);
    wr(F + reg::CR, 0x1F);
    wr(F + reg::DIR, 0x0E);
    wr(F + reg::PUR, 0x11);
    wr(F + reg::DEN, 0x1F);
    wr(F + reg::IS, 0); wr(F + reg::IBE, 0); wr(F + reg::IEV, 0);
    wr(F + reg::ICR, 0x11);
    wr(F + reg::IM, 0x11);
    settle();
    CHECK(!irq_f.read());
    CHECK_EQ(rd(F + (0x11 << 2)), 0x11u);   // both buttons released (pull-ups)
    CHECK(led.color() == "off");

    // 3. Red via masked address (only PF1..PF3 selected)
    wr(F + (0x0E << 2), 0x02);
    settle();
    CHECK(led.color() == "red");

    // 4. SW1 (PF4): falling edge -> irq line (NVIC 30) -> "ISR"
    sw1.click(0.010);
    wait(irq_f.posedge_event());
    CHECK_EQ(rd(F + reg::MIS), 0x10u);
    CHECK_EQ(rd(F + (0x10 << 2)), 0x00u);    // pressed reads 0
    wr(F + reg::ICR, 0x10);
    wr(F + (0x0E << 2), 0x08);               // green
    settle();
    CHECK(!irq_f.read());
    CHECK(led.color() == "green");
    wait(20, SC_MS);                         // release, no rising-edge IRQ
    CHECK(!irq_f.read());
    CHECK_EQ(rd(F + (0x10 << 2)), 0x10u);

    // 5. SW2 (PF0, commit-locked pin, unlocked above)
    sw2.press();
    wait(irq_f.posedge_event());
    CHECK_EQ(rd(F + reg::MIS), 0x01u);
    wr(F + reg::ICR, 0x01);
    wr(F + (0x0E << 2), 0x0E);               // white
    settle();
    CHECK(led.color() == "white");
    sw2.release();
    settle();

    // 6. AHB aperture: GPIOHBCTL bit F -> APB window no longer answers [G-6]
    hbctl = 1u << 5;                        // bit 5 = port F
    settle();
    CHECK(acc(tlm::TLM_READ_COMMAND, F + reg::DIR, v) == tlm::TLM_GENERIC_ERROR_RESPONSE);
    CHECK_EQ(rd(FA + reg::DIR), 0x0Eu);
    wr(FA + (0x0E << 2), 0x04);              // blue through AHB
    settle();
    CHECK(led.color() == "blue");
    // byte access to the DATA mask address works too
    { unsigned char b = 0x00; tlm::tlm_generic_payload gp; sc_time d = SC_ZERO_TIME;
      dt::common::make_access(gp, tlm::TLM_WRITE_COMMAND, FA + (0x04 << 2), &b, 1);
      sock->b_transport(gp, d); CHECK(gp.get_response_status() == tlm::TLM_OK_RESPONSE); }
    settle();
    CHECK(led.color() == "off");
    // debug read through the router has no gating and no side effects
    { unsigned char b[4] = {}; tlm::tlm_generic_payload gp;
      dt::common::make_access(gp, tlm::TLM_READ_COMMAND, F + reg::LOCK, b, 4);
      CHECK_EQ(sock->transport_dbg(gp), 4u); CHECK_EQ(b[0], 0u); }

    // 7. PB6 <-> PD0 0-ohm link (R9): PB6 output drives PD0 input
    wr(B + reg::DIR, 0x40); wr(B + reg::DEN, 0x40);
    wr(D + reg::DEN, 0x01);
    wr(B + (0x40 << 2), 0x40);
    settle();
    CHECK_EQ(rd(D + (0x01 << 2)), 0x01u);
    wr(B + (0x40 << 2), 0x00);
    settle();
    CHECK_EQ(rd(D + (0x01 << 2)), 0x00u);
    wr(D + reg::DIR, 0x01); wr(D + (0x01 << 2), 0x01);   // both outputs, opposite -> conflict
    settle();
    CHECK(count("pin_conflict") >= 1);
    wr(D + reg::DIR, 0x00);
    settle();

    // 8. UART0 pins: PA1 alternate function follows U0TX, PA0 feeds U0RX via din[0]
    wr(A + reg::AFSEL, 0x03); wr(A + reg::PCTL, 0x11); wr(A + reg::DEN, 0x03);
    settle();
    CHECK(pa1.level());
    u0tx = false;
    settle();
    CHECK(!pa1.level());
    pa0_probe->drive(Drive::High);
    settle();
    CHECK(u0rx.read());
    pa0_probe->drive(Drive::Low);
    settle();
    CHECK(!u0rx.read());

    // 9. Events published through the common hub
    CHECK(count("rgb") >= 5);
    CHECK(count("button") >= 4);
    CHECK(count("irq_change") >= 4);
    CHECK(count("unlock") == 1);
    CHECK(count("bus_error") == 2);

    // reset input: registers back to reset values, outputs released, LED off (S-09, 2026-12-19)
    rcgc_f.write(true); hbctl.write(0);
    wait(SC_ZERO_TIME);
    wr(F + reg::DIR, 0x02); wr(F + reg::DEN, 0x02); wr(F + (0x02 << 2), 0x02);
    wait(1, SC_US);
    CHECK(led.red());
    rst_f.write(true);
    wait(1, SC_US);
    rst_f.write(false);
    wait(1, SC_US);
    CHECK_EQ(rd(F + reg::DIR), 0x00u);
    CHECK_EQ(rd(F + reg::DEN), gpiof.core().config().den_reset);
    CHECK(!led.red());
    sc_stop();
  }
};

int sc_main(int, char*[]) {
  Bench b("tb");
  Probe pa0(b.pa0, "tb.pa0_probe");
  b.pa0_probe = &pa0;
  sc_start();
  return mt::run_all_already_run();
}
