// SystemC/TLM test of the Cortex-M4F component:
//  1. golden exception scenario through BusRouter + TLM RAM, with and without DMI
//  2. IRQ line driven by a test thread at a given simulation time (latency <= quantum)
//  3. SysTick wake-ups from WFI follow the clk_hz port (16 MHz -> 80 MHz)
#include <systemc>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>

#include "dt/common/bus_router.hpp"
#include "dt/cpu/cortex_m4f/cortex_m4f_sc.hpp"
#include "flat_memory.hpp"
#include "mini_test.hpp"
#include "sc_ram.hpp"

using namespace sc_core;
using namespace dt::cpu::cortex_m4f;

static void load(const std::string& elf, ScRam& code, ScRam& sram, std::map<std::string, uint32_t>* syms = nullptr) {
  test::FlatMemory fm;
  fm.add(0, static_cast<uint32_t>(code.mem.size()), true, "code");
  fm.add(0x20000000, static_cast<uint32_t>(sram.mem.size()), true, "sram");
  if (!fm.load_elf(elf, syms)) { std::printf("cannot load %s\n", elf.c_str()); ++mt::failures(); }
  code.mem = fm.regions_[0].data;
  sram.mem = fm.regions_[1].data;
}
static uint32_t rd32(ScRam& r, uint32_t off) { uint32_t v; std::memcpy(&v, &r.mem[off], 4); return v; }

struct Bench : sc_module {
  ScRam code{"code", 1u << 20}, sram{"sram", 256u << 10};
  dt::common::BusRouter bus{"bus"};
  CortexM4F cpu;
  sc_signal<bool> irq5{"irq5"};
  sc_signal<double> clk{"clk"};
  std::string console;
  std::vector<double> irq_entry_times;
  Bench(sc_module_name n, const Params& p, bool dmi, bool use_clk) : sc_module(n), cpu("cpu", p) {
    code.allow_dmi = sram.allow_dmi = dmi;
    cpu.bus.bind(bus.target);
    bus.map(0x00000000, code.mem.size(), code.socket, "code");
    bus.map(0x20000000, sram.mem.size(), sram.socket, "sram");
    cpu.irq[5].bind(irq5);
    if (use_clk) cpu.clk_hz.bind(clk);
    cpu.core().on_semihost_write = [this](const std::string& s) { console += s; };
  }
};

static std::string slurp(const std::string& p) { std::ifstream f(p); std::stringstream s; s << f.rdbuf(); return s.str(); }

int sc_main(int, char**) {
  sc_report_handler::set_actions("/IEEE_Std_1666/deprecated", SC_DO_NOTHING);
  // ---- 1. golden scenario through TLM (DMI on) and (DMI off) ----
  Params p1; p1.core.semihosting = true;
  Bench b1("b1", p1, true, false);
  Bench b2("b2", p1, false, false);
  load("golden/exc_test.elf", b1.code, b1.sram);
  load("golden/exc_test.elf", b2.code, b2.sram);
  // ---- 2./3. IRQ and SysTick timing ----
  Params p3;
  Bench b3("b3", p3, true, true);
  std::map<std::string, uint32_t> syms;
  load("golden/sc_test_prog.elf", b3.code, b3.sram, &syms);
  b3.clk.write(16e6);
  dt::obs::Hub::instance().add_sink([&](const dt::obs::Event& e) {
    if (e.source == "b3.cpu" && e.type == "cpu_exception" && e.data.at("event") == "entry" && e.data.at("exception") == "21")
      b3.irq_entry_times.push_back(e.time_s);
  });
  const uint32_t irq_cnt = syms["irq_count"] - 0x20000000, tick_cnt = syms["tick_count"] - 0x20000000;

  struct Driver : sc_module {
    SC_HAS_PROCESS(Driver);
    Bench& b; uint32_t ic, tc;
    uint32_t ticks_at_10ms5 = 0, ticks_at_11ms5 = 0, irq_at_60us = 0;
    Driver(sc_module_name n, Bench& bb, uint32_t i, uint32_t t) : sc_module(n), b(bb), ic(i), tc(t) { SC_THREAD(run); }
    void run() {
      wait(50, SC_US); b.irq5.write(true);
      wait(SC_ZERO_TIME); wait(SC_ZERO_TIME); b.irq5.write(false);   // one-delta pulse (convention I2)
      wait(10, SC_US); irq_at_60us = rd32(b.sram, ic);
      wait(10.5 - 0.060, SC_MS); ticks_at_10ms5 = rd32(b.sram, tc);
      b.clk.write(80e6);
      wait(1, SC_MS); ticks_at_11ms5 = rd32(b.sram, tc);
      sc_stop();
    }
  } drv("drv", b3, irq_cnt, tick_cnt);

  sc_start();

  const std::string want = slurp("golden/exc_test.qemu.txt");
  CHECK(b1.console == want);
  CHECK(b2.console == want);
  CHECK_EQ(b1.cpu.exit_code(), 0);
  CHECK(b2.code.accesses > 1000 && b1.code.accesses < b2.code.accesses / 10);   // DMI really used
  CHECK_EQ(drv.irq_at_60us, 1u);
  CHECK(b3.irq_entry_times.size() == 1);
  if (!b3.irq_entry_times.empty()) CHECK_NEAR(b3.irq_entry_times[0], 50e-6, 1.1e-6);   // within one quantum
  CHECK_EQ(drv.ticks_at_10ms5, 10u);            // 16 MHz: one tick per 1 ms
  CHECK(drv.ticks_at_11ms5 >= 14 && drv.ticks_at_11ms5 <= 16);   // 80 MHz: one tick per 0.2 ms
  std::printf("irq entry at %.3f us, ticks %u -> %u, code accesses dmi=%llu nodmi=%llu\n",
              b3.irq_entry_times.empty() ? -1.0 : b3.irq_entry_times[0] * 1e6, drv.ticks_at_10ms5, drv.ticks_at_11ms5,
              (unsigned long long)b1.code.accesses, (unsigned long long)b2.code.accesses);
  return mt::run_all_already_run();
}
