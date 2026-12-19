// Board parts on dt::common::Net: push button (clean and bouncing), LED, RGB LED.
#include <systemc>

#include "dt/board_parts/led.hpp"
#include "dt/board_parts/push_button.hpp"
#include "dt/board_parts/reset_button.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::board_parts;
using dt::common::Drive;
using dt::common::Net;

struct Bench : sc_module {
  Net sw_net{"sw_net"}, bounce_net{"bounce_net"}, led_net{"led_net"}, r{"r"}, g{"g"}, b{"b"};
  PushButton sw{"sw"};
  PushButton bouncy{"bouncy", PushButtonParams{true, 0.002, 4, 7, false}};
  PushButton high_sw{"high_sw", PushButtonParams{false, 0, 0, 1, false}};
  Net high_net{"high_net"};
  Led led{"led", LedParams{false, "green"}};   // active-low LED (pin sinks current)
  ResetButton rst{"rst"};
  sc_signal<bool> rst_line{"rst_line"};
  RgbLed rgb{"rgb"};
  int mcu_sw = -1, mcu_bounce = -1, mcu_led = -1, dr = -1, dg = -1, db = -1;

  SC_HAS_PROCESS(Bench);
  explicit Bench(sc_module_name n) : sc_module(n) {
    sw.out(sw_net); bouncy.out(bounce_net); high_sw.out(high_net);
    led.in(led_net);
    rgb.r(r); rgb.g(g); rgb.b(b);
    rst.rst(rst_line);
    mcu_sw = sw_net.register_driver("mcu");
    mcu_bounce = bounce_net.register_driver("mcu");
    mcu_led = led_net.register_driver("mcu");
    dr = r.register_driver("mcu"); dg = g.register_driver("mcu"); db = b.register_driver("mcu");
    SC_THREAD(run);
  }

  void run() {
    // Button: pull-up from the MCU, press drives Low, release = HiZ -> High
    sw_net.drive(mcu_sw, Drive::PullUp);
    wait(1, SC_US);
    CHECK(sw_net.level());
    sw.press();
    wait(1, SC_US);
    CHECK(!sw_net.level());
    CHECK(sw.contact_closed());
    sw.release();
    wait(1, SC_US);
    CHECK(sw_net.level());
    // Without a pull-up a released button leaves the net floating
    sw_net.drive(mcu_sw, Drive::HiZ);
    wait(1, SC_US);
    CHECK(sw_net.state() == dt::common::NetState::Floating);
    // click(): released again after the hold time
    sw_net.drive(mcu_sw, Drive::PullUp);
    sw.click(0.005);
    wait(1, SC_MS);
    CHECK(!sw_net.level());
    wait(5, SC_MS);
    CHECK(sw_net.level());
    CHECK(!sw.pressed());

    // Active-high button closes to VDD
    high_sw.press();
    wait(1, SC_US);
    CHECK(high_net.level());

    // Bounce: 4 extra edges inside 2 ms, final state stable, deterministic
    bounce_net.drive(mcu_bounce, Drive::PullUp);
    wait(1, SC_US);
    int changes = 0;
    bouncy.press();
    const sc_time end = sc_time_stamp() + sc_time(5, SC_MS);
    while (sc_time_stamp() < end) {
      wait(sc_time(5, SC_MS) - (sc_time_stamp() - (end - sc_time(5, SC_MS))), bounce_net.value_changed_event());
      if (sc_time_stamp() < end) ++changes;
    }
    CHECK_EQ(changes, 5);                 // 1 + 4 bounce edges
    CHECK(!bounce_net.level());
    CHECK_EQ(bouncy.contact_edges(), 5u);

    // Active-low LED
    led_net.drive(mcu_led, Drive::High);
    wait(1, SC_MS);
    CHECK(!led.on());
    led_net.drive(mcu_led, Drive::Low);
    wait(2, SC_MS);
    CHECK(led.on());
    CHECK_NEAR(led.on_time_s(), 0.002, 1e-6);
    led_net.drive(mcu_led, Drive::HiZ);   // floating -> off
    wait(1, SC_US);
    CHECK(!led.on());
    CHECK_EQ(led.turn_on_count(), 1u);

    // RGB
    CHECK(rgb.color() == "off");
    r.drive(dr, Drive::High); g.drive(dg, Drive::High);
    wait(1, SC_US);
    CHECK(rgb.color() == "yellow");
    b.drive(db, Drive::High); r.drive(dr, Drive::Low);
    wait(1, SC_US);
    CHECK(rgb.color() == "cyan");
    r.drive(dr, Drive::High);
    wait(1, SC_US);
    CHECK(rgb.color() == "white");

    // RESET button: reset line true while pressed (2026-12-19)
    CHECK(!rst_line.read());
    rst.press();
    wait(1, SC_US);
    CHECK(rst_line.read());
    CHECK(rst.pressed());
    rst.release();
    wait(1, SC_US);
    CHECK(!rst_line.read());
    rst.click(0.005);
    wait(1, SC_MS);
    CHECK(rst_line.read());
    wait(5, SC_MS);
    CHECK(!rst_line.read());
    CHECK_EQ(rst.press_count(), 2u);
    sc_stop();
  }
  sc_event dummy_;
};

int sc_main(int, char*[]) {
  Bench b("tb");
  sc_start();
  return mt::run_all_already_run();
}
