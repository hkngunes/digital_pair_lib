// SPDX-License-Identifier: Apache-2.0
// End-to-end SystemC test: EMIF master stimulus (stands in for the F28379D CPU + EMIF1)
//   -> CPU-side BusRouter (EMIF1 CS2 window at word 0x100000)
//   -> Emif16Bridge -> FpgaContainer {ip_regbank @0x0000 irq0, ip_scratch_ram @0x1000,
//                                     slow ip_scratch_ram @0x2000 (200 ns latency)}
#include <systemc>

#include <string>
#include <vector>

#include "dt/common/bus_router.hpp"
#include "dt/common/reg_target.hpp"
#include "dt/fpga/bridges/emif16/emif16_bridge_sc.hpp"
#include "dt/fpga/bridges/emif16/emif_cycle_tlm.hpp"
#include "dt/fpga/bridges/emif16/emif_master_stim.hpp"
#include "dt/fpga/container/blocks.hpp"
#include "dt/fpga/container/fpga_container.hpp"
#include "dt/obs/hub.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::fpga;
using namespace dt::fpga::emif16;

namespace {
// read 2+5+1 = 8, write 1+3+2 = 6, turnaround 2 EMxCLK cycles
uint32_t fast_cr(bool ew) {
  emif::AsyncCsConfig c;
  c.r_setup = 1; c.r_strobe = 4; c.r_hold = 0;
  c.w_setup = 0; c.w_strobe = 2; c.w_hold = 1;
  c.ta = 1; c.ew = ew;
  return c.encode();
}
constexpr uint32_t CS2 = 0x100000;  // EMIF1 CS2 base, C28x word address
}  // namespace

// A user block written with dt::common::RegTarget (32-bit registers, no byte enables):
// shows how a project adds its own block type, and exercises the bridge's DQM
// read-modify-write fallback for byte writes.
struct IpNoBe : IpBlock {
  dt::common::RegTarget regs{"regs"};
  IpNoBe(sc_module_name n, const Params&) : IpBlock(n) { regs.add_storage(0x0, "DATA", 0x11223344); }
  tlm::tlm_target_socket<32>& bus_socket() override { return regs.socket; }
  uint64_t window_size() const override { return 0x10; }
  const char* type_name() const override { return "ip_nobe"; }
};

struct Tb : sc_module {
  SC_HAS_PROCESS(Tb);
  EmifMasterStim cpu{"cpu"};
  dt::common::BusRouter cpu_bus{"cpu_bus"};
  Emif16Bridge bridge;
  FpgaContainer fpga;
  sc_signal<bool> xint1{"xint1"}, at{"at"};
  sc_signal<uint32_t> cs2_cr{"cs2_cr"}, wccr{"wccr"};
  dt::common::ClockRate emif_clk{"emif_clk", 100e6};
  int at_pulses = 0;
  std::vector<dt::obs::Event> events;

  static Config bridge_cfg() {
    Config c;
    c.emif = 1; c.cs = 2;
    c.fpga_base = 0;
    c.addr_shift = 1;
    return c;
  }
  static ContainerConfig fpga_cfg() {
    ContainerConfig c;
    c.clock_hz = 100e6;
    c.irq_count = 2;
    c.blocks = {
        {"regs", "ip_regbank", 0x0000, {}, 0},
        {"ram", "ip_scratch_ram", 0x1000, {{"size_bytes", "0x1000"}}, -1},
        {"slow", "ip_scratch_ram", 0x2000, {{"size_bytes", "0x100"}, {"latency_ns", "200"}}, -1},
        {"nobe", "ip_nobe", 0x3000, {}, -1},
    };
    return c;
  }

  explicit Tb(sc_module_name n) : sc_module(n), bridge("bridge", bridge_cfg()), fpga("fpga", fpga_cfg()) {
    cpu.sock.bind(cpu_bus.target);
    cpu_bus.map(bridge.cpu_window_base(), bridge.cpu_window_size(), bridge.cpu, "emif1_cs2");
    bridge.fpga.bind(fpga.bridge);
    bridge.cs_cr.bind(cs2_cr);
    bridge.wccr.bind(wccr);
    bridge.emif_clk.bind(emif_clk);
    bridge.at_pulse.bind(at);
    fpga.irq[0].bind(xint1);
    cs2_cr.write(fast_cr(false));
    wccr.write(emif::kWccrReset);
    SC_THREAD(run);
    SC_METHOD(count_at);
    sensitive << at.posedge_event();
    dont_initialize();
    dt::obs::Hub::instance().add_sink([this](const dt::obs::Event& e) { events.push_back(e); });
  }
  void count_at() { ++at_pulses; }
  bool saw(const std::string& type) const {
    for (auto& e : events) if (e.type == type) return true;
    return false;
  }

  void run() {
    wait(SC_ZERO_TIME);
    const sc_time cyc(10, SC_NS);  // 100 MHz EMxCLK

    // 1. ID register through the whole chain; time = 8 read cycles.
    sc_time t0 = sc_time_stamp();
    CHECK_EQ(cpu.rd16(CS2 + 0x0), 0x5A17u);
    CHECK(cpu.last_status() == tlm::TLM_OK_RESPONSE);
    CHECK(sc_time_stamp() - t0 == 8 * cyc);
    CHECK_EQ(cpu.rd16(CS2 + 0x1), 0x0100u);  // VERSION at FPGA 0x02

    // 2. 32-bit write to SCRATCH0/1 (FPGA 0x10, 0x12): two bus cycles, low half first.
    t0 = sc_time_stamp();
    cpu.wr32(CS2 + 0x8, 0xCAFE1234);
    CHECK(sc_time_stamp() - t0 == (2 + 6 + 6) * cyc);  // turnaround after the reads
    CHECK_EQ(cpu.rd16(CS2 + 0x8), 0x1234u);
    CHECK_EQ(cpu.rd16(CS2 + 0x9), 0xCAFEu);
    CHECK_EQ(cpu.rd16(CS2 + 0x7), 0x0012u);           // LAST_WR_ADDR: high half came last
    CHECK_EQ(cpu.rd16(CS2 + 0x6), 2u);                // WRITE_COUNT: two FPGA writes
    CHECK_EQ(cpu.rd32(CS2 + 0x8), 0xCAFE1234u);

    // 3. Scratch RAM at FPGA 0x1000 = word offset 0x800.
    cpu.wr32(CS2 + 0x800, 0x89ABCDEF);
    CHECK_EQ(cpu.rd32(CS2 + 0x800), 0x89ABCDEFu);
    uint8_t b = 0x5A;
    cpu.access(true, CS2 + 0x801, &b, 1, true);        // upper byte of word 0x801 (byte enable)
    CHECK_EQ(cpu.rd16(CS2 + 0x801), 0x5AABu);
    CHECK_EQ(cpu.dbg_rd16(CS2 + 0x800), 0xCDEFu);      // debug path, no time
    auto* ram = static_cast<IpScratchRam*>(fpga.block("ram"));
    CHECK_EQ(ram->memory()[3], 0x5Au);

    // 4. Interrupt: FPGA irq0 -> xint1 (level).
    cpu.wr16(CS2 + 0x4, 0x0001);                       // IRQ_ENABLE
    cpu.wr16(CS2 + 0x5, 0x0001);                       // IRQ_SET
    wait(SC_ZERO_TIME); wait(SC_ZERO_TIME);
    CHECK(xint1.read());
    cpu.wr16(CS2 + 0x3, 0x0001);                       // IRQ_STATUS W1C
    wait(SC_ZERO_TIME); wait(SC_ZERO_TIME);
    CHECK(!xint1.read());

    // 5. Unmapped FPGA address: async EMIF has no error -> float value, warn event.
    CHECK_EQ(cpu.rd16(CS2 + 0x4000), 0xFFFFu);
    CHECK(cpu.last_status() == tlm::TLM_OK_RESPONSE);
    CHECK(saw("emif_fpga_error"));

    // 6. Slow block (200 ns) with EW = 0: data correct, timing violation reported.
    cpu.wr16(CS2 + 0x1000, 0x4242);
    CHECK(saw("emif_timing_violation"));
    CHECK_EQ(cpu.rd16(CS2 + 0x1000), 0x4242u);

    // 7. Live CS2_CR with EW = 1: 200 ns = 20 wait cycles stretch the read.
    cs2_cr.write(fast_cr(true));
    wait(SC_ZERO_TIME);
    cpu.rd16(CS2 + 0x1000);  // settle direction (read)
    t0 = sc_time_stamp();
    CHECK_EQ(cpu.rd16(CS2 + 0x1000), 0x4242u);
    CHECK(sc_time_stamp() - t0 == (8 + 20) * cyc);

    // 8. MAX_EXT_WAIT = 0 -> timeout after 16 cycles, AT pulse, float data.
    wccr.write(0);
    wait(SC_ZERO_TIME);
    t0 = sc_time_stamp();
    CHECK_EQ(cpu.rd16(CS2 + 0x1000), 0xFFFFu);
    CHECK(sc_time_stamp() - t0 == (8 + 16) * cyc);
    wait(SC_ZERO_TIME); wait(SC_ZERO_TIME);
    CHECK_EQ(at_pulses, 1);
    CHECK(!at.read());
    CHECK(saw("emif_timeout"));
    wccr.write(emif::kWccrReset);

    // 9. Reset-value timing (all maximum): 16+64+8 = 88 cycles per read.
    cs2_cr.write(emif::kCsCrReset);
    wait(SC_ZERO_TIME);
    t0 = sc_time_stamp();
    cpu.rd16(CS2);
    CHECK(sc_time_stamp() - t0 == 88 * cyc);

    // 10. Clock change: 50 MHz doubles the time; clock stopped -> error.
    emif_clk.write(50e6);
    wait(SC_ZERO_TIME);
    t0 = sc_time_stamp();
    cpu.rd16(CS2);
    CHECK(sc_time_stamp() - t0 == 88 * 2 * cyc);
    emif_clk.write(0.0);
    wait(SC_ZERO_TIME);
    cpu.rd16(CS2);
    CHECK(cpu.last_status() == tlm::TLM_GENERIC_ERROR_RESPONSE);
    emif_clk.write(100e6);
    wait(SC_ZERO_TIME);

    // 11. Outside the CS2 window -> CPU-side router address error (bus fault in the CPU).
    cpu.rd16(CS2 + 0x200000);
    CHECK(cpu.last_status() == tlm::TLM_ADDRESS_ERROR_RESPONSE);

    // 12. Block without byte-enable support: byte write becomes read-modify-write.
    CHECK_EQ(cpu.rd32(CS2 + 0x1800), 0x11223344u);
    b = 0xAA;
    cpu.access(true, CS2 + 0x1801, &b, 1, true);   // byte 3 of the 32-bit register
    CHECK(cpu.last_status() == tlm::TLM_OK_RESPONSE);
    CHECK_EQ(cpu.rd32(CS2 + 0x1800), 0xAA223344u);

    // 13. An initiator with its own EMIF controller (EmifCycleExtension): its registers and clock
    // count, the FPGA's wait cycles come back, no delay is added and AT is left to the controller.
    emif::EmifCycleExtension ctl;
    ctl.wccr = emif::kWccrReset;
    ctl.emif_clk_hz = 50e6;
    auto ctl_rd = [&](uint32_t wa, bool ew) {
      uint8_t d[2] = {0, 0};
      tlm::tlm_generic_payload gp;
      dt::common::make_access(gp, tlm::TLM_READ_COMMAND, uint64_t(wa) * 2, d, 2);
      ctl.cs_cr = fast_cr(ew);
      ctl.handled = false;
      gp.set_extension(&ctl);
      sc_time dly = SC_ZERO_TIME;
      cpu.sock->b_transport(gp, dly);
      gp.clear_extension(&ctl);
      CHECK(gp.get_response_status() == tlm::TLM_OK_RESPONSE);
      CHECK(ctl.handled && dly == SC_ZERO_TIME);
      return static_cast<uint16_t>(d[0] | d[1] << 8);
    };
    CHECK_EQ(ctl_rd(CS2, true), 0x5A17u);
    CHECK_EQ(ctl.wait_cycles, 0u);
    CHECK_EQ(ctl_rd(CS2 + 0x1000, true), 0x4242u);
    CHECK_EQ(ctl.wait_cycles, 10u);                   // 200 ns at 50 MHz
    ctl.wccr = 0;                                     // at most 16 cycles
    ctl.emif_clk_hz = 100e6;
    CHECK_EQ(ctl_rd(CS2 + 0x1000, true), 0xFFFFu);
    CHECK_EQ(ctl.wait_cycles, 20u);
    wait(SC_ZERO_TIME); wait(SC_ZERO_TIME);
    CHECK_EQ(at_pulses, 1);                           // still the one of step 8

    std::printf("  bridge stats: reads %llu writes %llu bus cycles %llu emif cycles %llu\n",
                (unsigned long long)bridge.core().stats().reads, (unsigned long long)bridge.core().stats().writes,
                (unsigned long long)bridge.core().stats().bus_cycles,
                (unsigned long long)bridge.core().stats().emif_cycles);
    sc_stop();
  }
};

int sc_main(int, char*[]) {
  sc_report_handler::set_actions(SC_WARNING, SC_DISPLAY);
  dt::obs::Hub::instance().set_default_level(dt::obs::Level::Info);
  BlockRegistry::instance().add("ip_nobe", [](const char* n, const Params& p) {
    return std::make_unique<IpNoBe>(n, p);
  });
  Tb tb("tb");
  sc_start();
  return mt::run_all_already_run();
}
