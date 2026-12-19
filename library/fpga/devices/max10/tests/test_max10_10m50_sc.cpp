// SPDX-License-Identifier: Apache-2.0
// Max10Fpga with the 10M50 (10M50DAF484C7G, as on a DE10-Lite board): configuration time from
// the 10M50 table (6.9 ms), both ADC blocks sampling their own inputs (adc_in[k], k = adc x 17 + ch),
// user flash over the 64 Kb-page map (CFM1 is user flash in single_compressed), and constructor
// refusal of configurations beyond the 10M50 limits.
#include <systemc>
#include <tlm_utils/simple_initiator_socket.h>

#include <stdexcept>
#include <string>

#include "dt/common/bus.hpp"
#include "dt/fpga/max10/max10_fpga.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::fpga::max10;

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
};

enum : uint64_t { REGS = 0x0000, UFMCSR = 0x0100, SEQ1 = 0x0200, SEQ2 = 0x0300, ST1 = 0x0400, ST2 = 0x0600,
                  UFM = 0x100000 };

static Max10Config cfg_10m50() {
  Max10Config c;
  c.part = "10M50DAF484C7G";
  c.config_mode = "single_compressed";
  c.clock_hz = 50e6;
  c.irq_count = 2;
  c.addr_space = 0x200000;
  c.images[0].blocks = {
      {"regs", "ip_regbank", REGS, {{"id_value", "0x5A50"}}, -1},
      {"ufm_csr", "ip_max10_onchip_flash_csr", UFMCSR, {}, -1},
      {"ufm", "ip_max10_onchip_flash", UFM, {}, -1},
      {"seq1", "ip_max10_adc_sequencer", SEQ1, {{"adc", "0"}, {"slots", "0,8,17"}, {"sample_store", "st1"}}, -1},
      {"st1", "ip_max10_adc_sample_store", ST1, {}, 0},
      {"seq2", "ip_max10_adc_sequencer", SEQ2, {{"adc", "1"}, {"slots", "0,8"}, {"sample_store", "st2"}}, -1},
      {"st2", "ip_max10_adc_sample_store", ST2, {}, 1}};
  return c;
}

struct Tb : sc_module {
  SC_HAS_PROCESS(Tb);
  Master cpu{"cpu"};
  Max10Fpga fpga{"fpga", cfg_10m50()};
  sc_signal<bool> conf_done{"conf_done"}, irq0{"irq0"}, irq1{"irq1"};
  // ADC1: ANAIN1 0.5 V, ADC1IN8 1.0 V. ADC2: ANAIN2 1.5 V, ADC2IN8 2.0 V.
  sc_signal<double> anain1{"anain1", 0.5}, adc1in8{"adc1in8", 1.0}, anain2{"anain2", 1.5}, adc2in8{"adc2in8", 2.0};
  sc_signal<double> temp{"temp", 25.0};

  explicit Tb(sc_module_name n) : sc_module(n) {
    cpu.sock.bind(fpga.bridge);
    fpga.conf_done.bind(conf_done);
    fpga.irq[0].bind(irq0);
    fpga.irq[1].bind(irq1);
    CHECK_EQ(fpga.adc_in.size(), size_t(34));
    fpga.adc_in[0].bind(anain1);
    fpga.adc_in[8].bind(adc1in8);
    fpga.adc_in[17].bind(anain2);
    fpga.adc_in[17 + 8].bind(adc2in8);
    fpga.die_temp.bind(temp);
    SC_THREAD(run);
  }

  static uint32_t code(double v) { return uint32_t(std::lround(v / 2.5 * 4095.0)); }

  void run() {
    // ---- configuration: 10M50 table maximum without memory init, 6.9 ms
    wait(sc_time(6.9, SC_MS) - sc_time(1, SC_US));
    CHECK(!conf_done.read());
    cpu.rd32(REGS);
    CHECK(cpu.st == tlm::TLM_GENERIC_ERROR_RESPONSE);
    wait(sc_time(2, SC_US));
    CHECK(conf_done.read());
    CHECK_EQ(cpu.rd32(REGS) & 0xFFFF, 0x5A50u);

    // ---- both ADC blocks, single cycle each
    cpu.wr32(SEQ1, (1u << 1) | 1u);
    cpu.wr32(SEQ2, (1u << 1) | 1u);
    wait(sc_time(40, SC_US));
    CHECK(irq0.read() && irq1.read());
    CHECK_EQ(cpu.rd32(ST1 + 0), code(0.5));
    CHECK_EQ(cpu.rd32(ST1 + 4), code(1.0));
    CHECK_EQ(cpu.rd32(ST1 + 8), 3653u);                  // temperature sensor on ADC1, 25 degC (M-16)
    CHECK_EQ(cpu.rd32(ST2 + 0), code(1.5));                // ANAIN2 = adc_in[17]
    CHECK_EQ(cpu.rd32(ST2 + 4), code(2.0));                // ADC2IN8 = adc_in[25]

    // ---- user flash: single_compressed -> UFM1..CFM1 are user flash (736 KiB), CFM0 protected
    CHECK_EQ((cpu.rd32(UFMCSR) >> 5) & 0x1Fu, 0x10u);      // sp: only sector 5 (CFM0)
    cpu.wr32(UFMCSR + 4, 0xF87FFFFFu);                     // wp cleared for all sectors, no erase
    cpu.wr32(UFM + 0x70000, 0x0BADBEEF);                   // first word of CFM1 (sector 4)
    wait(sc_time(50, SC_US));
    CHECK_EQ(cpu.rd32(UFM + 0x70000), 0x0BADBEEFu);
    CHECK_EQ(cpu.rd32(UFM + 0xB7FFC), 0xFFFFFFFFu);        // last UFM word, erased
    cpu.rd32(UFM + 0xB8000);                               // CFM0 is not mapped to the data port
    CHECK(cpu.st != tlm::TLM_OK_RESPONSE);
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
    Max10Config c = cfg_10m50();
    c.images[0].blocks.push_back({"fft", "ip_fft", 0x8000, {{"res_le", "49000"}}, -1});
    CHECK(ctor_throws(c, "logic elements"));
    c = cfg_10m50();
    c.part = "10M50SAE144C8G";                              // one ADC in E144
    CHECK(ctor_throws(c, "has 1 ADC block(s)"));
    c = cfg_10m50();
    c.part = "10M16DAF484C7G";                              // the same image does not fit a 10M16
    CHECK(ctor_throws(c, "adc 1 does not exist"));
  }
  Tb tb("tb");
  sc_start(sc_time(100, SC_MS));
  CHECK(sc_time_stamp() < sc_time(100, SC_MS));
  return mt::run_all_already_run();
}
