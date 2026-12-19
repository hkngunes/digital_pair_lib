// SPDX-License-Identifier: Apache-2.0
// Max10Fpga device behaviour: configuration timing and pins, nCONFIG, CONFIG_SEL, dual boot,
// image fallback and error, user flash (CSR + data, persistence across reconfiguration),
// ADC with temperature sensor, PIO pins/edge IRQ, PLL fabric clock, DEV_CLRn, config errors.
#include <systemc>
#include <tlm_utils/simple_initiator_socket.h>

#include <cstring>
#include <stdexcept>
#include <string>

#include "dt/common/bus.hpp"
#include "dt/fpga/max10/max10_fpga.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::fpga::max10;
using dt::common::Drive;

struct Master : sc_module {
  tlm_utils::simple_initiator_socket<Master> sock{"sock"};
  tlm::tlm_response_status st = tlm::TLM_OK_RESPONSE;
  explicit Master(sc_module_name n) : sc_module(n) {}
  void acc(bool w, uint64_t a, void* d, unsigned len) {
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, w ? tlm::TLM_WRITE_COMMAND : tlm::TLM_READ_COMMAND, a, static_cast<unsigned char*>(d), len);
    sc_time t = SC_ZERO_TIME;
    sock->b_transport(gp, t);
    wait(t);
    st = gp.get_response_status();
  }
  uint32_t rd32(uint64_t a) { uint32_t v = 0; acc(false, a, &v, 4); return v; }
  void wr32(uint64_t a, uint32_t v) { acc(true, a, &v, 4); }
  uint16_t rd16(uint64_t a) { uint16_t v = 0; acc(false, a, &v, 2); return v; }
  void wr16(uint64_t a, uint16_t v) { acc(true, a, &v, 2); }
};

// Block bases (bytes) used in both images.
enum : uint64_t { REGS = 0x0000, DBOOT = 0x0100, UFMCSR = 0x0200, SEQ = 0x0300, PIO = 0x0400, SAMPLES = 0x0800,
                  UFM = 0x8000 };

static Max10Config dual_cfg() {
  Max10Config c;
  c.part = "10M16SAU169C8G";
  c.config_mode = "dual_compressed";
  c.clock_hz = 50e6;
  c.irq_count = 4;
  ImageConfig a;
  a.blocks = {{"regs", "ip_regbank", REGS, {{"id_value", "0x1111"}}, 0},
              {"dboot", "ip_max10_dual_boot", DBOOT, {}, -1},
              {"ufm_csr", "ip_max10_onchip_flash_csr", UFMCSR, {}, -1},
              {"ufm", "ip_max10_onchip_flash", UFM, {}, -1},
              {"adc_seq", "ip_max10_adc_sequencer", SEQ, {{"slots", "1,17"}}, -1},
              {"adc_samples", "ip_max10_adc_sample_store", SAMPLES, {}, 1},
              {"pio", "ip_avalon_pio", PIO, {{"width", "4"}, {"edge", "rising"}, {"irq_type", "edge"},
                                              {"edge_bit_clear", "true"}}, 2}};
  a.pins = {{"PIN_J1", "pio", "d0"}, {"PIN_J2", "pio", "d1"}, {"PIN_J3", "pio", "d2"}, {"PIN_J4", "pio", "d3"}};
  ImageConfig b;
  b.blocks = {{"regs", "ip_regbank", REGS, {{"id_value", "0x2222"}}, 0},
              {"dboot", "ip_max10_dual_boot", DBOOT, {}, -1},
              {"ufm_csr", "ip_max10_onchip_flash_csr", UFMCSR, {}, -1},
              {"ufm", "ip_max10_onchip_flash", UFM, {}, -1}};
  c.images = {a, b};
  return c;
}

struct Tb : sc_module {
  SC_HAS_PROCESS(Tb);
  Master cpu{"cpu"};
  Max10Fpga fpga;
  sc_signal<bool> ncfg{"ncfg", true}, csel{"csel", false}, clrn{"clrn", true};
  sc_signal<bool> nstatus{"nstatus"}, conf_done{"conf_done"}, init_done{"init_done"};
  sc_signal<bool> irq0{"irq0"}, irq1{"irq1"}, irq2{"irq2"}, irq3{"irq3"};
  sc_signal<double> ain1{"ain1", 1.25}, temp{"temp", 25.0};
  dt::common::Net* pin[4];
  int drv0 = -1;

  // Second device: image 1 corrupt -> fallback; third: only image corrupt -> error; fourth: PLL.
  Max10Fpga fb, bad, pll;
  Master m_fb{"m_fb"}, m_bad{"m_bad"}, m_pll{"m_pll"};
  sc_signal<bool> fb_csel{"fb_csel", true}, bad_nst{"bad_nst", true}, pll_lock{"pll_lock"};

  static Max10Config fb_cfg() {
    Max10Config c = dual_cfg();
    c.images[1].valid = false;
    c.images[0].pins.clear();
    return c;
  }
  static Max10Config bad_cfg() {
    Max10Config c;
    c.images[0].valid = false;
    c.images[0].blocks = {{"regs", "ip_regbank", 0, {}, -1}};
    return c;
  }
  static Max10Config pll_cfg() {
    Max10Config c;
    c.plls = {{"pll1", {100e6, 25e6}, 0, 1e-3}};
    c.fabric_clock = "pll1.c0";
    c.images[0].blocks = {{"regs", "ip_regbank", 0, {}, -1}};
    return c;
  }

  explicit Tb(sc_module_name n)
      : sc_module(n), fpga("fpga", dual_cfg()), fb("fb", fb_cfg()), bad("bad", bad_cfg()), pll("pll", pll_cfg()) {
    cpu.sock.bind(fpga.bridge);
    fpga.nconfig.bind(ncfg);
    fpga.config_sel.bind(csel);
    fpga.dev_clrn.bind(clrn);
    fpga.nstatus.bind(nstatus);
    fpga.conf_done.bind(conf_done);
    fpga.init_done.bind(init_done);
    fpga.irq[0].bind(irq0); fpga.irq[1].bind(irq1); fpga.irq[2].bind(irq2); fpga.irq[3].bind(irq3);
    fpga.adc_in[1].bind(ain1);
    fpga.die_temp.bind(temp);
    for (int k = 0; k < 4; ++k) {
      pin[k] = new dt::common::Net(("pin" + std::to_string(k)).c_str());
      fpga.io[static_cast<size_t>(fpga.io_index("PIN_J" + std::to_string(k + 1)))].bind(*pin[k]);
    }
    drv0 = pin[0]->register_driver("tb");
    m_fb.sock.bind(fb.bridge); m_bad.sock.bind(bad.bridge); m_pll.sock.bind(pll.bridge);
    fb.config_sel.bind(fb_csel);
    bad.nstatus.bind(bad_nst);
    pll.pll_locked.bind(pll_lock);
    SC_THREAD(run);
  }

  void run() {
    const sc_time tcfg(3.7, SC_MS);
    auto settle = [this] { wait(sc_time(10, SC_NS)); };   // a few deltas through block -> container -> device   // dual compressed: 10M16 table maximum without memory init
    settle();
    // ---- 1. configuration: status pins, bus closed, I/O weak pull-up
    CHECK(fpga.state() == Max10Fpga::State::Configuring);
    CHECK(nstatus.read() && !conf_done.read());
    cpu.rd32(REGS);
    CHECK(cpu.st == tlm::TLM_GENERIC_ERROR_RESPONSE);
    CHECK(pin[1]->state() == dt::common::NetState::High);   // pulled up during configuration
    wait(tcfg - sc_time(1, SC_US));
    CHECK(!conf_done.read());
    wait(sc_time(2, SC_US));
    CHECK(conf_done.read() && init_done.read());
    CHECK(fpga.user_mode());
    CHECK_EQ(cpu.rd32(REGS) & 0xFFFF, 0x1111u);           // image 0 (CONFIG_SEL low)
    CHECK(pin[1]->state() == dt::common::NetState::Floating);

    // ---- 2. user flash: sector protection, program 1->0, page erase
    CHECK_EQ((cpu.rd32(UFMCSR) >> 5) & 0x1Fu, 0x1Cu);      // sp: CFM2/CFM1/CFM0 not user flash in dual mode
    CHECK_EQ(cpu.rd32(UFM + 0), 0xFFFFFFFFu);
    cpu.wr32(UFM + 0, 0x12345678);
    CHECK_EQ(cpu.rd32(UFM + 0), 0xFFFFFFFFu);              // UFM1 write-protected (wp reset 1)
    CHECK_EQ((cpu.rd32(UFMCSR) >> 3) & 1u, 0u);            // ws = 0
    cpu.wr32(UFMCSR + 4, 0xFFFFFFFFu & ~(1u << 23));       // clear wp for sector 1 (UFM1)
    CHECK_EQ(cpu.rd32(UFMCSR + 4), 0xFF7FFFFFu);
    cpu.wr32(UFM + 0, 0x12345678);
    CHECK_EQ(cpu.rd32(UFM + 0), 0x12345678u);
    CHECK_EQ((cpu.rd32(UFMCSR) >> 3) & 1u, 1u);            // ws = 1
    cpu.wr32(UFM + 0, 0xFFFF0000);
    CHECK_EQ(cpu.rd32(UFM + 0), 0x12340000u);              // flash can only clear bits
    cpu.wr32(UFM + 0x4000, 0);                             // UFM0 still protected
    CHECK_EQ(cpu.rd32(UFM + 0x4000), 0xFFFFFFFFu);
    cpu.wr32(UFM + 0x1000, 0xA5A5A5A5);                    // page 1 of UFM1
    wait(sc_time(50, SC_US));                              // software polls busy; a write is in progress
    CHECK_EQ(cpu.rd32(UFMCSR) & 3u, 0u);
    // Page erase of page 0 with two 16-bit writes (EMIF16 style): low half first, then high half.
    cpu.wr16(UFMCSR + 4, 0x0000);                          // pe[15:0] = 0
    cpu.wr16(UFMCSR + 6, 0xFF70);                          // pe[19:16]=0, se=7, wp1 clear
    CHECK_EQ(cpu.rd32(UFMCSR) & 3u, 1u);                   // busy erase
    wait(sc_time(16, SC_MS));
    CHECK_EQ(cpu.rd32(UFMCSR) & 3u, 0u);
    CHECK_EQ((cpu.rd32(UFMCSR) >> 4) & 1u, 1u);            // es = 1
    CHECK_EQ(cpu.rd32(UFM + 0), 0xFFFFFFFFu);              // page 0 erased
    CHECK_EQ(cpu.rd32(UFM + 0x1000), 0xA5A5A5A5u);         // page 1 kept
    cpu.wr32(UFM + 0x10, 0xCAFEF00D);                      // survives reconfiguration (step 6)

    // ---- 3. ADC: single cycle over ANAIN... ch1 (1.25 V of 2.5 V) and the temperature diode
    cpu.wr32(SEQ, (1u << 1) | 1u);                         // mode single cycle, run
    CHECK_EQ(cpu.rd32(SEQ), 3u);
    wait(sc_time(25, SC_US));
    CHECK(irq1.read());                                    // EOP, M_EOP enabled at reset
    CHECK_EQ(cpu.rd32(SAMPLES + 0), 2048u);
    CHECK_EQ(cpu.rd32(SAMPLES + 4), 3653u);                // 25 degC (M-16 linear table fit)
    CHECK_EQ(cpu.rd32(SEQ) & 1u, 0u);                      // RUN cleared after one sequence
    cpu.wr32(SAMPLES + 0x104, 1);                          // ISR W1C
    settle();
    CHECK(!irq1.read());
    ain1.write(2.5); temp.write(125.0);
    cpu.wr32(SEQ, 1u);                                     // continuous
    wait(sc_time(50, SC_US));
    CHECK_EQ(cpu.rd32(SAMPLES + 0), 4095u);
    CHECK_EQ(cpu.rd32(SAMPLES + 4), 3431u);
    cpu.wr32(SEQ, 0u);                                     // stop: RUN stays 1 until the sequence ends
    CHECK_EQ(cpu.rd32(SEQ) & 1u, 1u);
    wait(sc_time(25, SC_US));
    CHECK_EQ(cpu.rd32(SEQ) & 1u, 0u);
    auto* seq = dynamic_cast<IpMax10AdcSequencer*>(fpga.block("adc_seq"));
    const uint64_t n = seq->sequences_done();
    wait(sc_time(50, SC_US));
    CHECK_EQ(seq->sequences_done(), n);

    // ---- 4. PIO: rising-edge capture IRQ from a board pin, outputs onto the nets
    cpu.wr32(PIO + 0x8, 0x1);                              // interruptmask bit 0
    pin[0]->drive(drv0, Drive::High);
    settle();
    CHECK_EQ(cpu.rd32(PIO + 0xC), 1u);
    CHECK_EQ(cpu.rd32(PIO + 0x0) & 1u, 1u);
    CHECK(irq2.read());
    cpu.wr32(PIO + 0xC, 1u);                               // clear bit 0 (edge_bit_clear)
    settle();
    CHECK(!irq2.read());
    pin[0]->drive(drv0, Drive::HiZ);
    cpu.wr32(PIO + 0x4, 0xE);                              // d1..d3 outputs
    cpu.wr32(PIO + 0x0, 0xA);                              // d1 = 1, d2 = 0, d3 = 1
    settle();
    CHECK(pin[1]->state() == dt::common::NetState::High);
    CHECK(pin[2]->state() == dt::common::NetState::Low);
    cpu.wr32(PIO + 0x14, 0x8);                             // outclear d3
    settle();
    CHECK(pin[3]->state() == dt::common::NetState::Low);

    // ---- 5. DEV_CLRn low holds the fabric in reset
    clrn.write(false);
    settle();
    cpu.rd32(REGS);
    CHECK(cpu.st == tlm::TLM_GENERIC_ERROR_RESPONSE);
    clrn.write(true);
    settle();
    CHECK_EQ(cpu.rd32(REGS) & 0xFFFF, 0x1111u);
    CHECK_EQ(cpu.rd32(PIO + 0x4), 0u);                     // PIO was reset
    CHECK(pin[1]->state() == dt::common::NetState::Floating);

    // ---- 6. dual boot: overwrite CONFIG_SEL with image 1 and trigger reconfiguration
    cpu.wr32(DBOOT + 0x4, 0x3);                            // overwrite = 1, sel = 1
    CHECK_EQ(cpu.rd32(DBOOT + 0xC), 1u);                   // busy
    cpu.wr32(DBOOT + 0x4, 0x0);                            // ignored while busy
    wait(sc_time(531.0 / 50e6, SC_SEC));
    CHECK_EQ(cpu.rd32(DBOOT + 0xC), 0u);
    cpu.wr32(DBOOT + 0x8, 0x8);                            // read input register
    wait(sc_time(12, SC_US));
    CHECK_EQ(cpu.rd32(DBOOT + 0x1C), 3u);
    cpu.wr32(DBOOT + 0x0, 0x1);                            // trigger
    settle();
    CHECK(!conf_done.read());
    cpu.rd32(REGS);
    CHECK(cpu.st == tlm::TLM_GENERIC_ERROR_RESPONSE);
    wait(tcfg + sc_time(1, SC_US));
    CHECK(conf_done.read());
    CHECK_EQ(fpga.active_image(), 1u);
    CHECK_EQ(cpu.rd32(REGS) & 0xFFFF, 0x2222u);
    CHECK_EQ(cpu.rd32(UFM + 0x10), 0xCAFEF00Du);           // flash kept, block RAM/regs reset
    cpu.wr32(DBOOT + 0x8, 0x7);                            // snapshot state registers
    wait(sc_time(12, SC_US));
    CHECK_EQ(cpu.rd32(DBOOT + 0x14), (2u << 4) | kSrcRunConfig);   // image 1, run-config
    CHECK_EQ(cpu.rd32(DBOOT + 0x18), (1u << 4) | kSrcPowerUp);     // before: image 0, power-up
    CHECK_EQ((cpu.rd32(DBOOT + 0x10) >> 13) & 0xFu, 2u);           // msm_cs

    // ---- 7. nCONFIG pulse: reconfigure from the CONFIG_SEL pin (0 -> image 0)
    ncfg.write(false);
    wait(sc_time(1, SC_US));
    CHECK(fpga.state() == Max10Fpga::State::Reset);
    CHECK(!nstatus.read() && !conf_done.read());
    wait(sc_time(1, SC_MS));                               // stays in reset while low
    CHECK(!conf_done.read());
    ncfg.write(true);
    wait(tcfg + sc_time(1, SC_US));
    CHECK_EQ(cpu.rd32(REGS) & 0xFFFF, 0x1111u);
    csel.write(true);
    ncfg.write(false);
    wait(sc_time(1, SC_US));
    ncfg.write(true);
    wait(tcfg + sc_time(1, SC_US));
    CHECK_EQ(fpga.active_image(), 1u);
    CHECK_EQ(fpga.reconfigurations(), 4u);

    // ---- 8. fallback, error and PLL devices (running since t = 0)
    CHECK(fb.user_mode());
    CHECK_EQ(fb.active_image(), 0u);                       // image 1 bad -> image 0
    CHECK_EQ(fb.dual_boot().prev1 & 0xFu, uint32_t(kSrcCrcError));
    CHECK(bad.state() == Max10Fpga::State::Error);
    CHECK(!bad_nst.read());
    CHECK(pll.user_mode());
    CHECK(pll_lock.read());
    CHECK_NEAR(pll.fabric_clock_hz(), 100e6, 1e-3);
    CHECK_NEAR(pll.image(0).clock_hz(), 100e6, 1e-3);
    sc_stop();
  }
};

static bool ctor_throws(Max10Config c, const char* what) {
  try {
    Max10Fpga f(sc_gen_unique_name("bad_cfg"), std::move(c));
  } catch (const std::invalid_argument& e) {
    const bool ok = std::string(e.what()).find(what) != std::string::npos;
    if (!ok) std::printf("  unexpected message: %s\n", e.what());
    return ok;
  }
  return false;
}

int sc_main(int, char*[]) {
  sc_report_handler::set_actions(SC_WARNING, SC_DISPLAY);
  {
    Max10Config c = dual_cfg();
    c.images[0].blocks.push_back({"fft", "ip_fft", 0x4000, {{"res_le", "16000"}}, -1});
    CHECK(ctor_throws(c, "logic elements"));
    c = dual_cfg();
    c.part = "10M16SCU169C8G";
    CHECK(ctor_throws(c, "compact"));
  }
  Tb tb("tb");
  sc_start(sc_time(100, SC_MS));
  CHECK(sc_time_stamp() < sc_time(100, SC_MS));            // the test thread finished (sc_stop)
  return mt::run_all_already_run();
}
