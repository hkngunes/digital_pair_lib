// SPDX-License-Identifier: Apache-2.0
// SSI SystemC scenarios. A test thread plays the firmware: it only touches SSI
// registers over the TLM bus, in the order TivaWare's SSIConfigSetExpClk /
// SSIDataPut / SSIDataGet would, so the same steps work on the real board.
//   1. SSI0 master, frame level -> AS5048A (read angle, mode 1, 16 bit, 1 MHz)
//   2. SSI2 master, signal level (pins) -> AS5048A pins
//   3. SSI1 master -> SSI3 slave (frame level, mode 0, 8 bit), slave clock gating
//   4. SSI0-like master -> chip-select demux (GPIO selects) -> two AS5048A
//   5. IRQ line and loopback (in 1)
//   6. SSI master pins -> SSI slave pins (mode 3, 12 bit, continuous SPH=1 frame)
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include <cmath>
#include <string>
#include <vector>

#include "dt/common/bus.hpp"
#include "dt/sensors/as5048a/as5048a_sc.hpp"
#include "dt/soc/tm4c123/ssi/ssi_sc.hpp"
#include "dt/spi/spi_cs_demux.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::soc::tm4c123::ssi;
namespace as = dt::sensors::as5048a;

// Register access helper (a "CPU" with one bus master socket per peripheral).
struct Mmio : sc_module {
  tlm_utils::simple_initiator_socket<Mmio> sock;
  explicit Mmio(sc_module_name n) : sc_module(n), sock("sock") {}
  tlm::tlm_response_status last = tlm::TLM_OK_RESPONSE;
  uint32_t rd(uint32_t off) {
    unsigned char b[4] = {};
    access(tlm::TLM_READ_COMMAND, off, b);
    return static_cast<uint32_t>(dt::common::load_le(b, 4));
  }
  void wr(uint32_t off, uint32_t v) {
    unsigned char b[4];
    dt::common::store_le(b, 4, v);
    access(tlm::TLM_WRITE_COMMAND, off, b);
  }
  void access(tlm::tlm_command c, uint32_t off, unsigned char* b) {
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, c, off, b, 4);
    sc_time d(10, SC_NS);  // ~1 bus cycle; synchronised right away
    sock->b_transport(gp, d);
    last = gp.get_response_status();
    wait(d);
  }
  // SSIConfigSetExpClk(..., protocol, mode, bit_rate, width) equivalent for 16 MHz.
  void config(uint32_t cr0, uint32_t cpsr, bool slave = false) {
    wr(SSICR1, 0);
    wr(SSICPSR, cpsr);
    wr(SSICR0, cr0);
    wr(SSICR1, CR1_SSE | (slave ? CR1_MS : 0));
  }
  void put(uint32_t v) {  // SSIDataPut: wait for TNF
    while (!(rd(SSISR) & SR_TNF)) wait(1, SC_US);
    wr(SSIDR, v);
  }
  uint32_t get() {  // SSIDataGet: wait for RNE
    while (!(rd(SSISR) & SR_RNE)) wait(1, SC_US);
    return rd(SSIDR);
  }
};

static as::Params sensor(double deg) {
  as::Params p;
  p.core.startup_s = 0;
  p.angle_deg = deg;
  p.pwm_enabled = false;
  return p;
}

static int counts(double deg) { return static_cast<int>(std::lround(deg / 360.0 * 16384)) & 0x3FFF; }

struct Bench : sc_module {
  Mmio cpu0{"cpu0"}, cpu1{"cpu1"}, cpu2{"cpu2"}, cpu3{"cpu3"}, cpu4{"cpu4"}, cpu5{"cpu5"}, cpu6{"cpu6"};
  Params p0, p1, p2, p3, p4;
  Ssi ssi0, ssi1, ssi2, ssi3, ssi4, ssi5, ssi6;
  sc_signal<bool> clk6{"clk6"}, fss6{"fss6"}, mosi6{"mosi6"}, miso6{"miso6"};
  as::As5048a enc_a, enc_b, enc_c, enc_d;
  dt::spi::SpiCsDemux demux;
  sc_signal<bool> clk{"clk"}, fss{"fss"}, mosi{"mosi"}, miso{"miso"};
  sc_signal<bool> irq0{"irq0"}, ssi3_clk_en{"ssi3_clk_en"}, cs_c{"cs_c"}, cs_d{"cs_d"};
  std::vector<std::string> events;

  static Params mk(unsigned i) { Params p; p.index = i; return p; }
  static dt::spi::SpiCsDemux::Params dp() { dt::spi::SpiCsDemux::Params p; p.slaves = 2; return p; }

  SC_HAS_PROCESS(Bench);
  explicit Bench(sc_module_name n)
      : sc_module(n), ssi0("ssi0", mk(0)), ssi1("ssi1", mk(1)), ssi2("ssi2", mk(2)), ssi3("ssi3", mk(3)),
        ssi4("ssi4", mk(0)), ssi5("ssi5", mk(1)), ssi6("ssi6", mk(2)), enc_a("enc_a", sensor(90.0)), enc_b("enc_b", sensor(45.0)),
        enc_c("enc_c", sensor(180.0)), enc_d("enc_d", sensor(300.0)), demux("demux", dp()) {
    cpu0.sock.bind(ssi0.bus);
    cpu1.sock.bind(ssi1.bus);
    cpu2.sock.bind(ssi2.bus);
    cpu3.sock.bind(ssi3.bus);
    cpu4.sock.bind(ssi4.bus);
    cpu5.sock.bind(ssi5.bus);
    cpu6.sock.bind(ssi6.bus);
    // 6. pins to pins
    ssi5.clk_out.bind(clk6);
    ssi5.fss_out.bind(fss6);
    ssi5.tx.bind(mosi6);
    ssi5.rx.bind(miso6);
    ssi6.clk_in.bind(clk6);
    ssi6.fss_in.bind(fss6);
    ssi6.rx.bind(mosi6);
    ssi6.tx.bind(miso6);
    // 1. frame level
    ssi0.spi_out.bind(enc_a.spi);
    ssi0.irq.bind(irq0);
    // 2. signal level
    ssi2.clk_out.bind(clk);
    ssi2.fss_out.bind(fss);
    ssi2.tx.bind(mosi);
    ssi2.rx.bind(miso);
    enc_b.sclk.bind(clk);
    enc_b.cs_n.bind(fss);
    enc_b.mosi.bind(mosi);
    enc_b.miso.bind(miso);
    // 3. SSI1 master -> SSI3 slave
    ssi1.spi_out.bind(ssi3.spi_in);
    ssi3.clk_en.bind(ssi3_clk_en);
    // 4. demux with GPIO chip selects
    ssi4.spi_out.bind(demux.spi_in);
    demux.spi_out.bind(enc_c.spi);
    demux.spi_out.bind(enc_d.spi);
    demux.cs_n[0].bind(cs_c);
    demux.cs_n[1].bind(cs_d);
    auto sink = [this](const dt::obs::Event& e) { events.push_back(e.source + ":" + e.type); };
    for (Ssi* s : {&ssi0, &ssi1, &ssi2, &ssi3, &ssi4, &ssi5, &ssi6}) s->set_event_sink(sink);
    enc_b.set_event_sink(sink);
    demux.publisher().set_local_sink(sink);
    SC_THREAD(fw0);
    SC_THREAD(fw2);
    SC_THREAD(fw13);
    SC_THREAD(fw4);
    SC_THREAD(fw56);
  }
  bool saw(const std::string& s) const {
    for (auto& e : events) if (e == s) return true;
    return false;
  }

  // AS5048A "read angle" twice; the second answer carries the angle.
  static uint32_t read_angle(Mmio& m) {
    m.put(0xFFFF);
    (void)m.get();
    m.put(0xFFFF);
    return m.get();
  }

  void fw0() {
    wait(1, SC_US);
    cpu0.config(CR0_SPH | 0xF | (7u << 8), 2);  // Freescale mode 1, 16 bit, 1 MHz
    const uint32_t v = read_angle(cpu0);
    CHECK_EQ(v & 0x3FFFu, static_cast<uint32_t>(counts(90.0)));
    CHECK_EQ(v & 0x4000u, 0u);                   // no error flag
    CHECK(!as::has_even_parity(static_cast<uint16_t>(v)) == false);
    // IRQ: RX FIFO time-out after 32 idle clocks with one word left.
    cpu0.wr(SSIIM, INT_RT);
    cpu0.put(0x0000);
    wait(60, SC_US);
    CHECK(irq0.read());
    CHECK_EQ(cpu0.rd(SSIMIS), INT_RT);
    cpu0.wr(SSIICR, INT_RT);
    (void)cpu0.get();
    wait(1, SC_US);
    CHECK(!irq0.read());
    // Loopback: nothing reaches the sensor, RX = TX.
    cpu0.wr(SSICR1, CR1_SSE | CR1_LBM);
    cpu0.put(0x1234);
    CHECK_EQ(cpu0.get(), 0x1234u);
    std::printf("  scenario 1 (frame level AS5048A) done at %s\n", sc_time_stamp().to_string().c_str());
  }

  void fw2() {
    wait(1, SC_US);
    cpu2.config(CR0_SPH | 0xF | (7u << 8), 2);  // same settings, pins this time
    const uint32_t v = read_angle(cpu2);
    CHECK_EQ(v & 0x3FFFu, static_cast<uint32_t>(counts(45.0)));
    CHECK(as::has_even_parity(static_cast<uint16_t>(v)));
    CHECK(!saw("enc_b:timing_violation"));
    std::printf("  scenario 2 (signal level AS5048A) done at %s\n", sc_time_stamp().to_string().c_str());
  }

  void fw13() {
    ssi3_clk_en.write(false);
    wait(1, SC_US);
    cpu3.wr(SSICR1, 0);                           // RCGCSSI bit still 0
    CHECK_EQ(cpu3.last, tlm::TLM_GENERIC_ERROR_RESPONSE);
    CHECK(saw("ssi3:access_clock_gated"));
    ssi3_clk_en.write(true);
    wait(1, SC_US);
    cpu3.config(0x7 | (11u << 8), 2, /*slave=*/true);  // mode 0, 8 bit, slave
    cpu3.wr(SSIDR, 0xA5);
    cpu3.wr(SSIDR, 0x5A);
    cpu1.config(0x7 | (11u << 8), 2);            // master 16 MHz / (2 * 12) = 666 kHz
    cpu1.put(0x11);
    cpu1.put(0x22);
    CHECK_EQ(cpu1.get(), 0xA5u);
    CHECK_EQ(cpu1.get(), 0x5Au);
    CHECK_EQ(cpu3.get(), 0x11u);
    CHECK_EQ(cpu3.get(), 0x22u);
    cpu1.put(0x33);                              // slave TX FIFO empty -> 0, event
    CHECK_EQ(cpu1.get(), 0x00u);
    CHECK(saw("ssi3:slave_tx_underrun"));
    std::printf("  scenario 3 (SSI1 master -> SSI3 slave) done at %s\n", sc_time_stamp().to_string().c_str());
  }

  void fw56();

  void fw4() {
    cs_c.write(true);
    cs_d.write(true);
    wait(1, SC_US);
    cpu4.config(CR0_SPH | 0xF | (7u << 8), 2);
    cs_c.write(false);                           // GPIO select of encoder C
    wait(1, SC_US);
    uint32_t c = read_angle(cpu4);
    cs_c.write(true);
    wait(1, SC_US);
    cs_d.write(false);
    wait(1, SC_US);
    uint32_t d = read_angle(cpu4);
    cs_d.write(true);
    CHECK_EQ(c & 0x3FFFu, static_cast<uint32_t>(counts(180.0)));
    CHECK_EQ(d & 0x3FFFu, static_cast<uint32_t>(counts(300.0)));
    wait(1, SC_US);
    cpu4.put(0xFFFF);                            // nobody selected: MISO floats high
    CHECK_EQ(cpu4.get(), 0xFFFFu);
    CHECK(saw("demux:no_slave_selected"));
    std::printf("  scenario 4 (GPIO chip-select demux) done at %s\n", sc_time_stamp().to_string().c_str());
  }
};

void Bench::fw56() {
  wait(1, SC_US);
  const uint32_t cr0 = CR0_SPO | CR0_SPH | 0xB | (3u << 8);  // mode 3, 12 bit, 16 MHz / 8 = 2 MHz
  cpu6.config(cr0, 2, /*slave=*/true);
  for (uint32_t v : {0xABCu, 0x123u, 0xFEDu}) cpu6.wr(SSIDR, v);
  cpu5.config(cr0, 2);
  cpu5.wr(SSICR1, 0);                       // fill the FIFO first: one continuous frame
  for (uint32_t v : {0x111u, 0x222u, 0x333u}) cpu5.wr(SSIDR, v);
  cpu5.wr(SSICR1, CR1_SSE);
  CHECK_EQ(cpu5.get(), 0xABCu);
  CHECK_EQ(cpu5.get(), 0x123u);
  CHECK_EQ(cpu5.get(), 0xFEDu);
  CHECK_EQ(cpu6.get(), 0x111u);
  CHECK_EQ(cpu6.get(), 0x222u);
  CHECK_EQ(cpu6.get(), 0x333u);
  CHECK(saw("ssi6:slave_clock_too_fast"));    // 2 MHz > 16 MHz / 12: real slave may fail, model warns
  std::printf("  scenario 6 (pins master -> pins slave) done at %s\n", sc_time_stamp().to_string().c_str());
}

int sc_main(int, char*[]) {
  dt::obs::Hub::instance().set_default_level(dt::obs::Level::Info);
  Bench b("tb");
  sc_start(5, SC_MS);
  return mt::run_all_already_run();
}
