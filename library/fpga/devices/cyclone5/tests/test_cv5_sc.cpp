// SPDX-License-Identifier: Apache-2.0
// Cyclone5Fpga device behaviour: power-on and AS boot from flash (timing, pins, as_active),
// image chosen by the bitstream, PLL fabric clock, PIO pins, reconfiguration after a new
// bitstream is written, erased flash with automatic restart, wrong device / unknown image,
// JTAG IDCODE / PROGRAM / STARTUP / USERCODE / CHECK_STATUS / PULSE_NCONFIG, PS mode, shared flash.
#include <systemc>
#include <tlm_utils/simple_initiator_socket.h>

#include <cstring>
#include <string>

#include "dt/common/bus.hpp"
#include "dt/fpga/cyclone5/as_flash_share.hpp"
#include "dt/fpga/cyclone5/cyclone5_fpga.hpp"
#include "dt/fpga/cyclone5/jtag_scan.hpp"
#include "dt/iface/spi_frame.hpp"
#include "mini_test.hpp"
#include "spi_nor_stub.hpp"

using namespace sc_core;
using namespace dt::fpga::cyclone5;
using S = Cyclone5Fpga::State;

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
  uint16_t rd16(uint64_t a) { uint16_t v = 0; acc(false, a, &v, 2); return v; }
  void wr32(uint64_t a, uint32_t v) { acc(true, a, &v, 4); }
};

struct JtagMaster : sc_module {
  tlm_utils::simple_initiator_socket<JtagMaster> sock{"sock"};
  double tck_hz = 10e6;
  explicit JtagMaster(sc_module_name n) : sc_module(n) {}
  std::vector<uint8_t> scan(const JtagSeq& s) {
    auto tms = JtagSeq::pack(s.tms);
    auto d = JtagSeq::pack(s.tdi);
    wait(sc_time(s.size() / tck_hz, SC_SEC));   // JS4: call at the end of the last cycle
    tlm::tlm_generic_payload gp;
    gp.set_command(tlm::TLM_IGNORE_COMMAND);
    gp.set_data_ptr(d.data());
    gp.set_data_length(static_cast<unsigned>(d.size()));
    gp.set_streaming_width(static_cast<unsigned>(d.size()));
    JtagScanExtension e;
    e.bits = static_cast<unsigned>(s.size());
    e.tms = tms.data();
    e.tck_hz = tck_hz;
    gp.set_extension(&e);
    sc_time t = SC_ZERO_TIME;
    sock->b_transport(gp, t);
    gp.clear_extension(&e);
    return d;
  }
};

struct HostSpi : sc_module {   // host SPI master (C2000 stand-in) on the shared flash
  tlm_utils::simple_initiator_socket<HostSpi> sock{"sock"};
  explicit HostSpi(sc_module_name n) : sc_module(n) {}
  std::vector<uint8_t> read(uint32_t a, unsigned n) {
    std::vector<uint8_t> f(4 + n, 0);
    f[0] = 0x03; f[1] = uint8_t(a >> 16); f[2] = uint8_t(a >> 8); f[3] = uint8_t(a);
    tlm::tlm_generic_payload gp;
    gp.set_command(tlm::TLM_IGNORE_COMMAND);
    gp.set_data_ptr(f.data());
    gp.set_data_length(static_cast<unsigned>(f.size()));
    gp.set_streaming_width(static_cast<unsigned>(f.size()));
    sc_time t = SC_ZERO_TIME;
    sock->b_transport(gp, t);
    return std::vector<uint8_t>(f.begin() + 4, f.end());
  }
};

enum : uint64_t { REGS = 0x0000, PIO = 0x0200 };

static Cv5Config cfg_a() {
  Cv5Config c;
  c.part = "5CEFA7U19I7N";
  c.msel = 0x12;
  c.as_width = 4;
  c.as_dclk_hz = 100e6;
  c.clock_hz = 50e6;
  c.plls = {{"pll1", {100e6}, 1e-4}};
  c.fabric_clock = "pll1.c0";
  c.irq_count = 2;
  ImageConfig a;
  a.name = "io";
  a.blocks = {{"regs", "ip_regbank", REGS, {{"id_value", "0x1111"}}, 0},
              {"pio", "ip_avalon_pio", PIO, {{"width", "4"}, {"direction", "output"}}, -1}};
  a.pins = {{"PIN_B1", "pio", "d0"}, {"PIN_B2", "pio", "d1"}};
  ImageConfig b;
  b.name = "dsp";
  b.blocks = {{"regs", "ip_regbank", REGS, {{"id_value", "0x2222"}}, 0}};
  c.images = {a, b};
  return c;
}

static void set_idcode(std::vector<uint8_t>& f, uint32_t id) {
  for (int i = 0; i < 4; ++i) f[12 + i] = uint8_t(id >> (8 * i));
  std::memset(&f[32], 0, 4);
  const uint32_t c = crc32_ieee(f.data(), f.size());
  for (int i = 0; i < 4; ++i) f[32 + i] = uint8_t(c >> (8 * i));
}

struct Tb : sc_module {
  SC_HAS_PROCESS(Tb);
  Cyclone5Fpga fpga;
  SpiNorStub flash{"flash", 32u << 20};
  AsFlashShare share{"share"};
  Master cpu{"cpu"};
  JtagMaster jt{"jt"};
  HostSpi host{"host"};
  sc_signal<bool> ncfg{"ncfg", true}, nstatus{"nstatus"}, conf_done{"conf_done"}, init_done{"init_done"};
  sc_signal<bool> pll_locked{"pll_locked"}, as_active{"as_active"};
  sc_signal<bool> irq0{"irq0"}, irq1{"irq1"};
  sc_signal<double> osc{"osc", 50e6};
  dt::common::Net* pin[2];

  // Device B: PS (no flash), configured only over JTAG. Device C: no auto restart.
  Cyclone5Fpga ps, noretry;
  Master m_ps{"m_ps"}, m_nr{"m_nr"};
  JtagMaster jt_ps{"jt_ps"};
  SpiNorStub flash_c{"flash_c", 1u << 24};

  static Cv5Config ps_cfg() {
    Cv5Config c = cfg_a();
    c.msel = 0x10;
    c.plls.clear();
    c.fabric_clock = "clk_in";
    c.images[0].pins.clear();
    return c;
  }
  static Cv5Config noretry_cfg() {
    Cv5Config c = ps_cfg();
    c.msel = 0x12;
    c.auto_restart = false;
    c.por_delay_s = 0;
    return c;
  }

  Tb(sc_module_name n) : sc_module(n), fpga("fpga", cfg_a()), ps("ps", ps_cfg()), noretry("noretry", noretry_cfg()) {
    cpu.sock.bind(fpga.bridge);
    jt.sock.bind(fpga.jtag);
    fpga.as_spi.bind(share.fpga);
    host.sock.bind(share.host);
    share.flash.bind(flash.spi);
    fpga.as_active.bind(as_active);
    share.fpga_active.bind(as_active);
    fpga.nconfig.bind(ncfg);
    fpga.nstatus.bind(nstatus);
    fpga.conf_done.bind(conf_done);
    fpga.init_done.bind(init_done);
    fpga.pll_locked.bind(pll_locked);
    fpga.clk_in.bind(osc);
    fpga.irq[0].bind(irq0);
    fpga.irq[1].bind(irq1);
    for (int k = 0; k < 2; ++k) {
      pin[k] = new dt::common::Net(("pin" + std::to_string(k)).c_str());
      fpga.io[static_cast<size_t>(fpga.io_index("PIN_B" + std::to_string(k + 1)))].bind(*pin[k]);
    }
    m_ps.sock.bind(ps.bridge);
    jt_ps.sock.bind(ps.jtag);
    noretry.as_spi.bind(flash_c.spi);
    m_nr.sock.bind(noretry.bridge);
    flash.program(0, make_bitstream("5CEA7", 0, 0x10000001u, true, 0.5, "io"));
    SC_THREAD(run);
  }

  double as_time(uint64_t bytes) {   // header frame + body frame, x4 @ 100 MHz, fast read
    return (40 + 64 * 2) / 100e6 + (40 + (bytes - 64) * 2.0) / 100e6;
  }

  void run() {
    const uint64_t bytes = make_bitstream("5CEA7", 0, 0, true, 0.5).size();
    // ---- power-on: not configured, pins pulled up, bridge refuses
    wait(sc_time(1, SC_MS));
    CHECK(fpga.state() == S::PowerUp);
    CHECK(!nstatus.read() && !conf_done.read());
    cpu.rd16(REGS);
    CHECK_EQ(cpu.st, tlm::TLM_GENERIC_ERROR_RESPONSE);
    CHECK(pin[0]->state() == dt::common::NetState::High);
    // ---- AS boot: POR 12 ms, then flash read
    wait(sc_time(11.5, SC_MS));
    CHECK(fpga.state() == S::Configuring);
    CHECK(nstatus.read() && !conf_done.read());
    CHECK(as_active.read());
    auto conflict = host.read(0, 16);                            // host on the flash while the FPGA reads it
    CHECK_EQ(share.conflicts(), uint64_t(1));
    CHECK_EQ(conflict[0], 0xFF);
    const double t_conf = 12e-3 + as_time(bytes);
    wait(sc_time(t_conf, SC_SEC) - sc_time_stamp() + sc_time(1, SC_US));
    CHECK(conf_done.read() && !init_done.read());
    CHECK(fpga.state() == S::Initializing);
    CHECK(!as_active.read());
    wait(sc_time(1, SC_MS));
    CHECK(init_done.read());
    CHECK(fpga.state() == S::UserMode);
    CHECK(fpga.source() == Cyclone5Fpga::Source::AS);
    CHECK_EQ(fpga.loaded().image, 0u);
    CHECK_EQ(fpga.loaded().total_bytes, uint32_t(bytes));
    CHECK_EQ(flash.last_cmd, 0x0B);
    wait(sc_time(200, SC_US));                                    // PLL lock 100 us
    CHECK(pll_locked.read());
    CHECK_NEAR(fpga.fabric_clock_hz(), 100e6, 1);
    CHECK_EQ(cpu.rd16(REGS), 0x1111);
    CHECK_EQ(cpu.st, tlm::TLM_OK_RESPONSE);
    cpu.wr32(PIO, 0x1);                                           // d0 high, d1 low
    wait(sc_time(1, SC_US));
    CHECK(pin[0]->state() == dt::common::NetState::High);
    CHECK(pin[1]->state() == dt::common::NetState::Low);
    // host reads the flash in user mode: no conflict
    auto hdr = host.read(0, 8);
    CHECK(std::memcmp(hdr.data(), "DTCV5BS1", 8) == 0);
    CHECK_EQ(share.conflicts(), uint64_t(1));

    // ---- JTAG: IDCODE, USERCODE, CHECK_STATUS in user mode
    {
      JtagSeq s;
      s.reset();
      const size_t a = s.dr(0, 32);
      s.ir(jtag::USERCODE);
      const size_t u = s.dr(0, 32);
      s.ir(jtag::CHECK_STATUS);
      const size_t st = s.dr(0, 32);
      auto tdo = jt.scan(s);
      CHECK_EQ(JtagSeq::take(tdo, a, 32), uint64_t(0x02B130DD));
      CHECK_EQ(JtagSeq::take(tdo, u, 32), uint64_t(0x10000001));
      CHECK_EQ(JtagSeq::take(tdo, st, 32) & 0xF, uint64_t(0x7));   // CONF_DONE, nSTATUS, INIT_DONE
    }

    // ---- the host writes another bitstream (image 1) and pulses nCONFIG
    flash.erase_all();
    flash.program(0, make_bitstream("5CEA7", 1, 0x10000002u, true, 0.5, "dsp"));
    ncfg.write(false);
    wait(sc_time(10, SC_US));
    CHECK(fpga.state() == S::Reset);
    CHECK(!nstatus.read() && !conf_done.read() && !init_done.read());
    CHECK(!pll_locked.read());
    ncfg.write(true);
    wait(sc_time(as_time(bytes) + 1e-3 + 50e-6, SC_SEC));          // no POR delay on nCONFIG
    CHECK(fpga.state() == S::UserMode);
    CHECK_EQ(fpga.loaded().image, 1u);
    CHECK_EQ(fpga.configurations(), uint64_t(2));
    wait(sc_time(200, SC_US));
    CHECK_EQ(cpu.rd16(REGS), 0x2222);

    // ---- erased flash: error, nSTATUS low, automatic restarts until a valid bitstream appears
    flash.erase_all();
    ncfg.write(false);
    wait(sc_time(10, SC_US));
    ncfg.write(true);
    wait(sc_time(5, SC_US));
    CHECK(fpga.state() == S::Error);
    CHECK(fpga.last_error().find("magic") != std::string::npos);
    wait(sc_time(500, SC_US));
    CHECK(fpga.failed_configurations() > 10);
    cpu.rd16(REGS);
    CHECK_EQ(cpu.st, tlm::TLM_GENERIC_ERROR_RESPONSE);
    flash.program(0, make_bitstream("5CEA7", 0, 0x10000003u, true, 0.5));
    wait(sc_time(as_time(bytes) + 1e-3 + 100e-6, SC_SEC));
    CHECK(fpga.state() == S::UserMode);
    CHECK_EQ(fpga.loaded().usercode, 0x10000003u);

    // ---- JTAG configuration (small compressed bitstream, image 1) overrides the flash
    {
      auto bs = make_bitstream("5CEA7", 1, 0xBEEF0001u, true, 0.0005, "jtag_img");
      JtagSeq s;
      s.reset();
      s.ir(jtag::PROGRAM);
      s.dr_bytes(bs.data(), bs.size());
      jt.scan(s);
      wait(SC_ZERO_TIME);
      wait(SC_ZERO_TIME);
      CHECK(fpga.state() == S::Configuring);
      CHECK(fpga.source() == Cyclone5Fpga::Source::JTAG);
      CHECK(!conf_done.read());
      cpu.rd16(REGS);
      CHECK_EQ(cpu.st, tlm::TLM_GENERIC_ERROR_RESPONSE);
      JtagSeq s2;
      s2.ir(jtag::STARTUP);
      s2.idle(8);
      jt.scan(s2);
      wait(sc_time(1.1, SC_MS));
      CHECK(fpga.state() == S::UserMode);
      CHECK(fpga.source() == Cyclone5Fpga::Source::JTAG);
      CHECK_EQ(fpga.loaded().image, 1u);
      JtagSeq s3;
      s3.ir(jtag::USERCODE);
      const size_t u = s3.dr(0, 32);
      auto tdo = jt.scan(s3);
      CHECK_EQ(JtagSeq::take(tdo, u, 32), uint64_t(0xBEEF0001u));
      wait(sc_time(200, SC_US));
      CHECK_EQ(cpu.rd16(REGS), 0x2222);
    }
    // ---- JTAG with truncated data: error, no automatic restart; PULSE_NCONFIG reloads from flash
    {
      auto bs = make_bitstream("5CEA7", 0, 0, true, 0.0005);
      bs.resize(bs.size() / 2);
      JtagSeq s;
      s.ir(jtag::PROGRAM);
      s.dr_bytes(bs.data(), bs.size());
      s.ir(jtag::STARTUP);
      s.idle(4);
      jt.scan(s);
      wait(sc_time(10, SC_US));
      CHECK(fpga.state() == S::Error);
      CHECK(fpga.last_error().find("jtag: truncated") == 0);
      const uint64_t f = fpga.failed_configurations();
      wait(sc_time(1, SC_MS));
      CHECK_EQ(fpga.failed_configurations(), f);
      JtagSeq st;
      st.ir(jtag::CHECK_STATUS);
      const size_t at = st.dr(0, 32);
      auto tdo = jt.scan(st);
      CHECK_EQ(JtagSeq::take(tdo, at, 32) & 0xF, uint64_t(0x8));   // nSTATUS low, last configuration failed
      JtagSeq p;
      p.ir(jtag::PULSE_NCONFIG);
      p.idle(2);
      jt.scan(p);
      wait(sc_time(as_time(bytes) + 1e-3 + 100e-6, SC_SEC));
      CHECK(fpga.state() == S::UserMode);
      CHECK(fpga.source() == Cyclone5Fpga::Source::AS);
      CHECK_EQ(fpga.loaded().usercode, 0x10000003u);
    }
    // ---- unknown JTAG instruction: bypass
    {
      JtagSeq s;
      s.ir(0x2D0);
      const size_t a = s.dr(0b1, 2);
      auto tdo = jt.scan(s);
      CHECK_EQ(JtagSeq::take(tdo, a, 2), uint64_t(0b10));
    }

    // ---- device without auto restart: wrong device / unknown image stay in error
    CHECK(noretry.state() == S::Error);
    CHECK(noretry.last_error().find("magic") != std::string::npos);
    CHECK_EQ(noretry.failed_configurations(), uint64_t(1));
    {
      auto bs = make_bitstream("5CEA7", 0, 0, true, 0.001);
      set_idcode(bs, 0x02B150DD);
      flash_c.program(0, bs);
      noretry.request_reconfig(0, -1);
      wait(sc_time(5, SC_MS));
      CHECK(noretry.state() == S::Error);
      CHECK(noretry.last_error().find("IDCODE 0x02B150DD") != std::string::npos);
      flash_c.program(0, make_bitstream("5CEA7", 7, 0, true, 0.001));
      noretry.request_reconfig(0, -1);
      wait(sc_time(5, SC_MS));
      CHECK(noretry.last_error().find("selects image 7") != std::string::npos);
      flash_c.program(0, make_bitstream("5CEA7", 0, 0, true, 0.001));
      noretry.request_reconfig(0, -1);
      wait(sc_time(5, SC_MS));
      CHECK(noretry.state() == S::UserMode);
      CHECK_EQ(m_nr.rd16(REGS), 0x1111);
    }

    // ---- PS mode: waits for the host (not modelled) -> JTAG configures it
    CHECK(ps.state() == S::Configuring);
    m_ps.rd16(REGS);
    CHECK_EQ(m_ps.st, tlm::TLM_GENERIC_ERROR_RESPONSE);
    {
      auto bs = make_bitstream("5CEA7", 0, 0x5050u, true, 0.0005);
      JtagSeq s;
      s.reset();
      s.ir(jtag::PROGRAM);
      s.dr_bytes(bs.data(), bs.size());
      s.ir(jtag::STARTUP);
      s.idle(2);
      jt_ps.scan(s);
      wait(sc_time(2, SC_MS));
      CHECK(ps.state() == S::UserMode);
      CHECK_EQ(m_ps.rd16(REGS), 0x1111);
      CHECK_EQ(m_ps.st, tlm::TLM_OK_RESPONSE);
    }
    sc_stop();
  }
};

int sc_main(int, char**) {
  Tb tb("tb");
  sc_start();
  return mt::run_all_already_run();
}
