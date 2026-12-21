// SPDX-License-Identifier: Apache-2.0
// SystemC test of the F28388D control peripherals on a board (plan step M6): the M6 programs
// (fw_m6.py) run from the flash folders; ePWM1A (GPIO0) drives a small DC motor model whose
// shaft turns the library's quadrature encoder part (sensors/quadrature_encoder), wired to
// GPIO20/21/23 (eQEP1); an analog source feeds ADCINA2 and CMPSS1. The test checks the PWM on
// the board wire, the position the firmware latches every 10 ms against the motor's speed, the
// ADC result, and the one-shot trip when the comparator input rises: the PWM stops and the motor
// slows down.
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <systemc>

#include "dt/common/net.hpp"
#include "dt/common/signal.hpp"
#include "dt/sensors/quadrature_encoder/encoder_sc.hpp"
#include "dt/soc/c2000/loader.hpp"
#include "dt/soc/f28388d/f28388d_sc.hpp"

using namespace sc_core;
using namespace dt::soc::f28388d;
using dt::soc::c2000::Chunk;
using dt::soc::c2000::Image;
namespace fs = std::filesystem;

static const std::vector<uint16_t> kFw1 = {
#include "fw_m6_cpu1.inc"
};
static const std::vector<uint16_t> kFw2 = {
#include "fw_m6_cpu2.inc"
};
#include "../../cpu1/tests/ti_driverlib_code.inc"

// First-order DC motor for the test: speed follows duty x max_rpm with time constant tau. The
// duty is measured on the PWM wire over each 100 us step.
struct Motor : sc_module {
  dt::common::NetPort pwm{"pwm"};
  sc_signal<double> rpm{"rpm"};
  double max_rpm = 4000, tau_s = 0.002, speed = 0;
  double high_s = 0, last_change = 0;
  bool level = false;
  SC_HAS_PROCESS(Motor);
  explicit Motor(sc_module_name n) : sc_module(n) {
    SC_THREAD(step);
    SC_THREAD(edges);
  }
  void edges() {
    for (;;) {
      wait(pwm->value_changed_event());
      const double t = sc_time_stamp().to_seconds();
      if (level) high_s += t - last_change;
      last_change = t;
      level = pwm->level();
    }
  }
  void step() {
    const double dt = 100e-6;
    for (;;) {
      wait(sc_time(dt, SC_SEC));
      const double t = sc_time_stamp().to_seconds();
      if (level) high_s += t - last_change;
      last_change = t;
      const double duty = high_s / dt;
      high_s = 0;
      speed += (duty * max_rpm - speed) * (1.0 - std::exp(-dt / tau_s));
      rpm.write(speed);
    }
  }
};

// Records the level changes of a wire.
struct Probe : sc_module {
  dt::common::NetPort net{"net"};
  std::vector<std::pair<double, bool>> edges;
  SC_HAS_PROCESS(Probe);
  explicit Probe(sc_module_name n) : sc_module(n) { SC_THREAD(run); }
  void run() {
    for (;;) {
      wait(net->value_changed_event());
      edges.push_back({sc_time_stamp().to_seconds(), net->level()});
    }
  }
};

static Image c28_image(const std::vector<uint16_t>& fw, bool with_setclock) {
  Image img;
  img.chunks.push_back(Chunk{0x080000, fw, ".text"});
  if (with_setclock) img.chunks.push_back(Chunk{kTiCodeBase, kTiCode, ".text:driverlib"});
  img.entry = 0x080000;
  img.has_entry = true;
  return img;
}

static void write_bytes(const fs::path& p, const std::vector<uint8_t>& b) {
  std::ofstream(p, std::ios::binary).write(reinterpret_cast<const char*>(b.data()), std::streamsize(b.size()));
}

int sc_main(int, char**) {
  int fail = 0, pass = 0;
  auto check = [&](bool ok, const char* what) {
    if (ok) ++pass;
    else { std::printf("FAIL %s\n", what); ++fail; }
  };
  const fs::path dir = fs::temp_directory_path() / "dt_f28388d_sc_m6";
  fs::remove_all(dir);
  for (const char* s : {"cpu1", "cpu2"}) fs::create_directories(dir / s);
  write_bytes(dir / "cpu1" / "fw.out", dt::soc::c2000::write_elf(c28_image(kFw1, true)));
  write_bytes(dir / "cpu2" / "fw.out", dt::soc::c2000::write_elf(c28_image(kFw2, false)));

  F28388dConfig c;
  c.cpu1.flash_dir = (dir / "cpu1").string();
  c.cpu2.flash_dir = (dir / "cpu2").string();
  c.cpu1.persist_flash = c.cpu2.persist_flash = false;
  F28388D mcu("mcu", c, sc_time(10, SC_US));
  dt::common::Net n_pwm1a("n_pwm1a"), n_pwm1b("n_pwm1b"), n_qa("n_qa"), n_qb("n_qb"), n_qi("n_qi");
  mcu.gpio[0](n_pwm1a);
  mcu.gpio[1](n_pwm1b);
  mcu.gpio[20](n_qa);
  mcu.gpio[21](n_qb);
  mcu.gpio[23](n_qi);
  sc_signal<double> ain2("ain2"), cmp1("cmp1");
  mcu.adcin[2](ain2);
  mcu.cmpin[0](cmp1);
  Motor motor("motor");
  motor.pwm(n_pwm1a);
  dt::sensors::quadrature_encoder::Params ep;
  ep.lines = 256;   // 1024 counts per turn
  dt::sensors::quadrature_encoder::QuadratureEncoder enc("enc", ep);
  enc.a_pad(n_qa);
  enc.b_pad(n_qb);
  enc.idx_pad(n_qi);
  enc.speed_rpm(motor.rpm);
  Probe pa("pa"), pb("pb");
  pa.net(n_pwm1a);
  pb.net(n_pwm1b);

  sc_start(SC_ZERO_TIME);
  ain2.write(1.2);
  cmp1.write(0.5);
  auto ls1 = [&](uint32_t o) { return mcu.device().cpu1().peek(0x8000 + o); };
  auto lat = [&] { return uint32_t(ls1(0x16)) | (uint32_t(ls1(0x17)) << 16); };

  sc_start(sc_time(25, SC_MS));
  check(mcu.powered(), "powered");
  check(ls1(0) == 0xC0DE, "CPU1 set up");
  check(ls1(0x11) == 1638, "ADCINA2 1.2 V -> 1638");
  // PWM on the board wire: 20 kHz, 25 % high (from 5 ms on)
  int periods = 0;
  bool shape = true;
  double last_rise = -1;
  for (size_t i = 0; i < pa.edges.size(); ++i) {
    const auto& e = pa.edges[i];
    if (e.first < 5e-3 || !e.second) continue;
    if (last_rise > 0) { ++periods; shape &= std::fabs(e.first - last_rise - 50e-6) < 0.2e-6; }
    if (i + 1 < pa.edges.size()) shape &= std::fabs(pa.edges[i + 1].first - e.first - 12.5e-6) < 0.2e-6;
    last_rise = e.first;
  }
  check(periods > 350 && shape, "ePWM1A 20 kHz 25 % on GPIO0");
  check(!pb.edges.empty(), "ePWM1B on GPIO1");
  // motor at 25 % of 4000 rpm = 1000 rpm -> 1024 x 1000 / 60 counts/s = 170.7 counts per 10 ms
  const uint32_t p20 = lat();
  check(ls1(0x18) >= 2, "two unit time outs");
  sc_start(sc_time(10, SC_MS));   // t = 35 ms
  const uint32_t d10 = lat() - p20;
  std::printf("  motor %.0f rpm, eQEP counts in 10 ms: %u\n", motor.speed, d10);
  check(std::fabs(motor.speed - 1000) < 20, "motor speed from the PWM duty");
  check(d10 >= 165 && d10 <= 176, "eQEP counts the encoder (170.7 per 10 ms)");
  check(mcu.device().cpu1().control().eqep(1).dir_up(), "forward");
  // comparator input above the CMPSS1 DAC (1.65 V): the PWM stops, the motor coasts down
  cmp1.write(2.0);
  sc_start(sc_time(1, SC_MS));
  check(ls1(0x13) == 1, "trip interrupt");
  const size_t n_edges = pa.edges.size();
  const double t_trip = sc_time_stamp().to_seconds() - 0.9e-3;
  check(!n_pwm1a.level() && !n_pwm1b.level(), "ePWM1 A and B low");
  check(pa.edges.back().first < t_trip, "no PWM edge after the trip");
  sc_start(sc_time(20, SC_MS));
  check(pa.edges.size() == n_edges, "trip holds (one shot)");
  std::printf("  after the trip: motor %.0f rpm\n", motor.speed);
  check(motor.speed < 10, "motor stopped");
  ain2.write(2.4);
  sc_start(sc_time(1, SC_MS));
  check(ls1(0x11) == 3276, "ADC follows the analog wire");
  std::printf("%d passed, %d failed\n", pass, fail);
  fs::remove_all(dir);
  return fail ? 1 : 0;
}
