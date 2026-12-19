// SPDX-License-Identifier: Apache-2.0
// FPGA container skeleton tests: block registry, address map, IRQ OR, clock, reset,
// unmapped policy, configuration errors.
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include <cstring>
#include <stdexcept>

#include "dt/fpga/container/blocks.hpp"
#include "dt/fpga/container/fpga_container.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::fpga;

struct Master : sc_module {
  tlm_utils::simple_initiator_socket<Master> sock{"sock"};
  explicit Master(sc_module_name n) : sc_module(n) {}
  tlm::tlm_response_status acc(bool w, uint64_t a, void* d, unsigned len) {
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, w ? tlm::TLM_WRITE_COMMAND : tlm::TLM_READ_COMMAND, a,
                            static_cast<unsigned char*>(d), len);
    sc_time t = SC_ZERO_TIME;
    sock->b_transport(gp, t);
    return gp.get_response_status();
  }
  uint16_t rd16(uint64_t a) { uint16_t v = 0; acc(false, a, &v, 2); return v; }
  void wr16(uint64_t a, uint16_t v) { acc(true, a, &v, 2); }
};

static ContainerConfig make_cfg(ContainerConfig::Unmapped um) {
  ContainerConfig c;
  c.clock_hz = 50e6;
  c.irq_count = 2;
  c.unmapped = um;
  c.blocks = {
      {"regs", "ip_regbank", 0x0000, {{"id_value", "0x1234"}, {"scratch_count", "4"}}, 0},
      {"regs2", "ip_regbank", 0x0100, {}, 0},     // shares irq0 with regs (OR)
      {"ram", "ip_scratch_ram", 0x1000, {{"size_bytes", "0x1000"}, {"init", "0xA5"}}, -1},
  };
  return c;
}

static bool throws(ContainerConfig c) {
  static int k = 0;
  try {
    FpgaContainer bad(sc_gen_unique_name("bad"), std::move(c));
    (void)k;
  } catch (const std::invalid_argument& e) {
    std::printf("  expected error: %s\n", e.what());
    return true;
  }
  return false;
}

int sc_main(int, char*[]) {
  sc_report_handler::set_actions(SC_WARNING, SC_DISPLAY);
  // ---- configuration errors (elaboration time) ----
  {
    auto c = make_cfg(ContainerConfig::Unmapped::Error);
    c.blocks.push_back({"bad1", "ip_nope", 0x2000, {}, -1});
    CHECK(throws(c));
    c = make_cfg(ContainerConfig::Unmapped::Error);
    c.blocks.push_back({"ovl", "ip_scratch_ram", 0x1800, {}, -1});   // overlaps ram
    CHECK(throws(c));
    c = make_cfg(ContainerConfig::Unmapped::Error);
    c.blocks[0].irq = 5;
    CHECK(throws(c));
    c = make_cfg(ContainerConfig::Unmapped::Error);
    c.blocks[2].params["size_bytes"] = "0x20000";                       // > addr_space
    CHECK(throws(c));
    c = make_cfg(ContainerConfig::Unmapped::Error);
    c.blocks[2].params["size_bytes"] = "12abc";
    CHECK(throws(c));
  }

  FpgaContainer fpga("fpga", make_cfg(ContainerConfig::Unmapped::Error));
  FpgaContainer fpga_raz("fpga_raz", make_cfg(ContainerConfig::Unmapped::Raz));
  Master m("m"), m2("m2");
  m.sock.bind(fpga.bridge);
  m2.sock.bind(fpga_raz.bridge);
  sc_signal<bool> irq0("irq0"), rst("rst");
  dt::common::ClockRate clk("clk", 25e6);
  fpga.irq[0].bind(irq0);       // irq[1] left open (optional)
  fpga.reset.bind(rst);
  fpga.clk_in.bind(clk);

  CHECK(BlockRegistry::instance().has("ip_regbank"));
  CHECK(BlockRegistry::instance().has("ip_scratch_ram"));
  CHECK(fpga.block("regs") != nullptr);
  CHECK(std::string(fpga.block("ram")->name()) == "fpga.ram");

  struct T : sc_module {
    SC_HAS_PROCESS(T);
    FpgaContainer &f, &fr; Master &m, &m2; sc_signal<bool>& irq0; sc_signal<bool>& rst; dt::common::ClockRate& clk;
    T(sc_module_name n, FpgaContainer& f_, FpgaContainer& fr_, Master& m_, Master& m2_, sc_signal<bool>& i,
      sc_signal<bool>& r, dt::common::ClockRate& c)
        : sc_module(n), f(f_), fr(fr_), m(m_), m2(m2_), irq0(i), rst(r), clk(c) { SC_THREAD(run); }
    void run() {
      wait(SC_ZERO_TIME);
      // address map + register bank
      CHECK_EQ(m.rd16(0x0000), 0x1234u);
      CHECK_EQ(m.rd16(0x0002), 0x0100u);
      CHECK_EQ(m.rd16(0x0100), 0x5A17u);                // regs2 default id
      m.wr16(0x0010, 0xBEEF);
      CHECK_EQ(m.rd16(0x0010), 0xBEEFu);
      CHECK_EQ(m.rd16(0x000E), 0x0010u);                // LAST_WR_ADDR
      uint32_t v32 = 0;
      CHECK(m.acc(false, 0x0010, &v32, 4) == tlm::TLM_OK_RESPONSE);
      CHECK_EQ(v32, 0x0000BEEFu);
      uint16_t x = 0;
      CHECK(m.acc(false, 0x0030, &x, 2) == tlm::TLM_OK_RESPONSE);   // reserved -> raz
      CHECK_EQ(x, 0u);
      // scratch ram
      CHECK_EQ(m.rd16(0x1000), 0xA5A5u);
      uint8_t buf[6] = {1, 2, 3, 4, 5, 6};
      CHECK(m.acc(true, 0x1FFA, buf, 6) == tlm::TLM_OK_RESPONSE);
      CHECK_EQ(m.rd16(0x1FFE), 0x0605u);
      CHECK(m.acc(false, 0x1FFE, buf, 4) == tlm::TLM_ADDRESS_ERROR_RESPONSE);
      // unmapped
      CHECK(m.acc(false, 0x3000, &x, 2) == tlm::TLM_ADDRESS_ERROR_RESPONSE);
      x = 0x55;
      CHECK(m2.acc(false, 0x3000, &x, 2) == tlm::TLM_OK_RESPONSE);
      CHECK_EQ(x, 0u);
      // irq: OR of regs and regs2 on irq0
      m.wr16(0x0008, 0x0001);                         // regs IRQ_ENABLE
      m.wr16(0x0108, 0x0002);                         // regs2 IRQ_ENABLE
      CHECK(!irq0.read());
      m.wr16(0x000A, 0x0001);                         // regs IRQ_SET
      wait(SC_ZERO_TIME); wait(SC_ZERO_TIME);
      CHECK(irq0.read());
      CHECK(f.irq_level(0));
      m.wr16(0x010A, 0x0002);                         // regs2 too
      m.wr16(0x0006, 0x0001);                         // regs W1C
      wait(SC_ZERO_TIME); wait(SC_ZERO_TIME);
      CHECK(irq0.read());                             // still regs2
      m.wr16(0x0106, 0x0002);
      wait(SC_ZERO_TIME); wait(SC_ZERO_TIME);
      CHECK(!irq0.read());
      // same-delta raise+clear leaves the line low
      m.wr16(0x000A, 0x0001); m.wr16(0x0006, 0x0001);
      wait(SC_ZERO_TIME); wait(SC_ZERO_TIME);
      CHECK(!irq0.read());
      // clock follows clk_in
      CHECK_NEAR(f.block("regs")->clock_hz(), 25e6, 1);
      clk.write(10e6);
      wait(SC_ZERO_TIME); wait(SC_ZERO_TIME);
      CHECK_NEAR(f.block("ram")->clock_hz(), 10e6, 1);
      CHECK_NEAR(fr.block("ram")->clock_hz(), 50e6, 1); // unbound clk_in -> param
      // reset
      m.wr16(0x0010, 0x1111);
      rst.write(true);
      wait(SC_ZERO_TIME); wait(SC_ZERO_TIME);
      CHECK(m.acc(false, 0x0010, &x, 2) == tlm::TLM_GENERIC_ERROR_RESPONSE);
      rst.write(false);
      wait(SC_ZERO_TIME);
      CHECK_EQ(m.rd16(0x0010), 0u);
      CHECK_EQ(m.rd16(0x1000), 0xA5A5u);
      // transport_dbg has no side effects on WRITE_COUNT
      const uint16_t wc = m.rd16(0x000C);
      tlm::tlm_generic_payload gp; uint16_t d = 0x7777;
      dt::common::make_access(gp, tlm::TLM_WRITE_COMMAND, 0x0012, reinterpret_cast<unsigned char*>(&d), 2);
      CHECK_EQ(m.sock->transport_dbg(gp), 2u);
      CHECK_EQ(m.rd16(0x000C), wc);
      CHECK_EQ(m.rd16(0x0012), 0x7777u);
      sc_stop();
    }
  } t("t", fpga, fpga_raz, m, m2, irq0, rst, clk);

  sc_start();
  return mt::run_all_already_run();
}
