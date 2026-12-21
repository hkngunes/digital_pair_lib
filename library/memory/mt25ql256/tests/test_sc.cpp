// SPDX-License-Identifier: Apache-2.0
// MT25QL256 SystemC scenarios.
//   1. TM4C123 SSI0 (single lane, mode 0, 8 MHz, register-level driver like TivaWare) ->
//      spi_cs_demux with a GPIO chip select (SP6 end marker) -> flash "boot":
//      JEDEC ID, write enable, 4 KB erase, page program, status polling, read back.
//   2. A QSPI master (as an FPGA configuration controller would drive it, 100 MHz,
//      SpiLinkExtension + SpiLanesExtension) -> flash "cfg" preloaded from image_file:
//      4-byte mode, QUAD I/O FAST READ of the image, erase-done event time from the
//      component's own thread, back-door socket, RESET# pin, state_file written at the end.
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "dt/common/bus.hpp"
#include "dt/memory/mt25ql256/mt25ql256_sc.hpp"
#include "dt/soc/tm4c123/ssi/ssi_sc.hpp"
#include "dt/spi/spi_cs_demux.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::soc::tm4c123::ssi;
namespace fl = dt::memory::mt25ql256;
using Bytes = std::vector<uint8_t>;

namespace {
const std::string kImage = "/tmp/mt25ql256_sc_image.bin";
const std::string kState = "/tmp/mt25ql256_sc_state.bin";
}  // namespace

// Register access helper (the "CPU").
struct Mmio : sc_module {
  tlm_utils::simple_initiator_socket<Mmio> sock;
  explicit Mmio(sc_module_name n) : sc_module(n), sock("sock") {}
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
    sc_time d(10, SC_NS);
    sock->b_transport(gp, d);
    wait(d);
  }
  uint8_t xfer(uint8_t v) {  // SSIDataPut + SSIDataGet
    while (!(rd(SSISR) & SR_TNF)) wait(100, SC_NS);
    wr(SSIDR, v);
    while (!(rd(SSISR) & SR_RNE)) wait(100, SC_NS);
    return static_cast<uint8_t>(rd(SSIDR));
  }
};

// A QSPI controller: one TLM call per part of the S#-low period (rules QS1..QS6).
struct Qspi : sc_module {
  tlm_utils::simple_initiator_socket<Qspi> sock;
  tlm_utils::simple_initiator_socket<Qspi> backdoor;
  double sclk_hz = 100e6;
  explicit Qspi(sc_module_name n) : sc_module(n), sock("sock"), backdoor("backdoor") {}
  void part(Bytes& d, unsigned lanes, bool first, bool last) {
    tlm::tlm_generic_payload gp;
    gp.set_command(tlm::TLM_IGNORE_COMMAND);
    gp.set_data_ptr(d.data());
    gp.set_data_length(static_cast<unsigned>(d.size()));
    gp.set_streaming_width(static_cast<unsigned>(d.size()));
    dt::iface::SpiFrameExtension fe;
    fe.bits = static_cast<unsigned>(d.size() * 8);
    fe.sclk_hz = sclk_hz;
    dt::iface::SpiLinkExtension le;
    le.cs_begin = first;
    le.cs_end = last;
    dt::iface::SpiLanesExtension qe;
    qe.lanes = static_cast<uint8_t>(lanes);
    gp.set_extension(&fe);
    gp.set_extension(&le);
    gp.set_extension(&qe);
    dt::iface::SpiExtensionGuard<dt::iface::SpiFrameExtension> g1{gp, &fe};
    dt::iface::SpiExtensionGuard<dt::iface::SpiLinkExtension> g2{gp, &le};
    dt::iface::SpiExtensionGuard<dt::iface::SpiLanesExtension> g3{gp, &qe};
    sc_time delay = SC_ZERO_TIME;
    sock->b_transport(gp, delay);
    CHECK(gp.get_response_status() == tlm::TLM_OK_RESPONSE);
    wait(delay);  // the controller waits for the clocks
  }
  // command on 1 lane, then the rest on `lanes` lanes
  Bytes cmd(uint8_t op, Bytes rest = {}, unsigned lanes = 1) {
    Bytes c = {op};
    part(c, 1, true, rest.empty());
    if (!rest.empty()) part(rest, lanes, false, true);
    return rest;
  }
};

struct Bench : sc_module {
  Mmio cpu{"cpu"};
  Ssi ssi0;
  dt::spi::SpiCsDemux demux;
  fl::Mt25ql256 boot;
  Qspi qspi{"qspi"};
  fl::Mt25ql256 cfg;
  sc_signal<bool> cs_boot{"cs_boot"}, rst_cfg{"rst_cfg"};
  std::vector<dt::obs::Event> events;

  static dt::spi::SpiCsDemux::Params dp() {
    dt::spi::SpiCsDemux::Params p;
    p.slaves = 1;
    p.end_marker = {true};  // the flash understands SP6
    return p;
  }
  static fl::Params boot_params() {
    fl::Params p;
    p.core.timing = fl::Timing::Typical;
    return p;
  }
  static fl::Params cfg_params() {
    fl::Params p;
    p.core.timing = fl::Timing::Typical;
    p.image_file = kImage;
    p.image_offset = 0x1000000;  // upper 128 Mb: needs 4-byte addressing or the EAR
    p.state_file = kState;
    return p;
  }

  SC_HAS_PROCESS(Bench);
  explicit Bench(sc_module_name n)
      : sc_module(n), ssi0("ssi0"), demux("demux", dp()), boot("boot", boot_params()),
        cfg("cfg", cfg_params()) {
    cpu.sock.bind(ssi0.bus);
    ssi0.spi_out.bind(demux.spi_in);
    demux.spi_out.bind(boot.spi);
    demux.cs_n[0].bind(cs_boot);
    qspi.sock.bind(cfg.spi);
    qspi.backdoor.bind(cfg.mem);
    cfg.reset_n.bind(rst_cfg);
    auto sink = [this](const dt::obs::Event& e) { events.push_back(e); };
    dt::obs::Hub::instance().set_level("boot", dt::obs::Level::Debug);
    dt::obs::Hub::instance().set_level("cfg", dt::obs::Level::Debug);
    boot.set_event_sink(sink);
    cfg.set_event_sink(sink);
    SC_THREAD(fw);
    SC_THREAD(fpga);
  }

  const dt::obs::Event* find(const std::string& src, const std::string& type) const {
    for (auto& e : events)
      if (e.source == src && e.type == type) return &e;
    return nullptr;
  }

  // ---- scenario 1: firmware on the TM4C123 SSI0 -------------------------------------------
  Bytes spi(const Bytes& out) {
    cs_boot.write(false);
    wait(100, SC_NS);
    Bytes in;
    for (uint8_t b : out) in.push_back(cpu.xfer(b));
    wait(100, SC_NS);
    cs_boot.write(true);
    wait(200, SC_NS);
    return in;
  }
  void wait_ready() {
    for (;;) {
      if (!(spi({0x05, 0})[1] & 0x01)) return;
      wait(20, SC_US);
    }
  }

  void fw() {
    cs_boot.write(true);
    wait(1, SC_US);
    cpu.wr(SSICR1, 0);
    cpu.wr(SSICPSR, 2);
    cpu.wr(SSICR0, 0x7);  // Freescale mode 0, 8 bit, SCR 0: 16 MHz / 2 = 8 MHz
    cpu.wr(SSICR1, CR1_SSE);

    Bytes id = spi({0x9F, 0, 0, 0});
    CHECK_EQ(id[1], 0x20);
    CHECK_EQ(id[2], 0xBA);
    CHECK_EQ(id[3], 0x19);

    spi({0x06});
    spi({0x20, 0x00, 0x10, 0x00});  // 4 KB subsector erase at 0x1000
    const double t_erase = sc_time_stamp().to_seconds();
    wait_ready();
    const double t_ready = sc_time_stamp().to_seconds();
    CHECK(t_ready - t_erase >= 0.05 && t_ready - t_erase < 0.0503);  // tSSE typ 50 ms [DM]

    spi({0x06});
    spi({0x02, 0x00, 0x10, 0x00, 'D', 'u', 'e', 't'});
    CHECK_EQ(spi({0x05, 0})[1] & 0x03, 0x03);  // WIP + WEL right after the program
    wait_ready();
    Bytes r = spi({0x03, 0x00, 0x10, 0x00, 0, 0, 0, 0});
    CHECK_EQ(r[4], 'D');
    CHECK_EQ(r[7], 't');
    CHECK_EQ(spi({0x70, 0})[1], 0x80);
    const dt::obs::Event* pd = find("boot", "program_done");
    CHECK(pd != nullptr);
    if (pd) CHECK(pd->data.at("address") == "0x0001000");
    std::printf("  scenario 1 (TM4C123 SSI0 + GPIO chip select) done at %s\n",
                sc_time_stamp().to_string().c_str());
  }

  // ---- scenario 2: QSPI configuration controller ---------------------------------------------
  void fpga() {
    rst_cfg.write(true);
    wait(1, SC_US);
    Bytes id = qspi.cmd(0x9F, Bytes(3, 0));
    CHECK_EQ(id[0], 0x20);
    qspi.cmd(0xB7);  // 4-byte addressing
    CHECK(cfg.core().four_byte());
    // EBh 1-4-4: 4 address bytes, 10 dummy clocks (5 bytes on 4 lanes), 16 data bytes
    const sc_time t0 = sc_time_stamp();
    Bytes rest = {0x01, 0x00, 0x00, 0x00, 0xFF, 0, 0, 0, 0};
    rest.resize(rest.size() + 16, 0);
    Bytes got = qspi.cmd(0xEB, rest, 4);
    for (unsigned i = 0; i < 16; ++i) CHECK_EQ(got[9 + i], static_cast<uint8_t>(0x30 + i));
    // 8 clocks command + (25 bytes * 2 clocks) = 58 clocks at 100 MHz
    CHECK_NEAR((sc_time_stamp() - t0).to_seconds(), 58e-8, 1e-12);
    CHECK(find("cfg", "dummy_cycles_too_few") == nullptr);  // 10 dummy: 125 MHz allowed

    // back door: whole image without the protocol
    unsigned char buf[4] = {};
    tlm::tlm_generic_payload gp;
    gp.set_command(tlm::TLM_READ_COMMAND);
    gp.set_address(0x1000002);
    gp.set_data_ptr(buf);
    gp.set_data_length(4);
    CHECK_EQ(qspi.backdoor->transport_dbg(gp), 4u);
    CHECK_EQ(buf[0], 0x32);

    // erase in the upper half; the component's own thread publishes the end on time
    qspi.cmd(0x06);
    qspi.cmd(0xDC, {0x01, 0x01, 0x00, 0x00});  // 4-byte sector erase at 0x1010000
    const double t_start = sc_time_stamp().to_seconds();
    wait(200, SC_MS);
    const dt::obs::Event* ed = find("cfg", "erase_done");
    CHECK(ed != nullptr);
    if (ed) CHECK_NEAR(ed->time_s, t_start + 0.15, 1e-6);  // tSE typ 150 ms [DM]

    // RESET# pin: back to 3-byte addressing (NVCR default)
    rst_cfg.write(false);
    wait(1, SC_US);
    rst_cfg.write(true);
    wait(1, SC_US);
    CHECK(!cfg.core().four_byte());
    CHECK(find("cfg", "reset") != nullptr);

    // program the lower half so the state file shows it
    qspi.cmd(0x06);
    qspi.cmd(0x02, {0x00, 0x00, 0x20, 0x5A});
    wait(1, SC_MS);
    std::printf("  scenario 2 (QSPI controller, quad I/O, 4-byte, back door, RESET#) done at %s\n",
                sc_time_stamp().to_string().c_str());
    wait(500, SC_MS);
    sc_stop();
  }
};

int sc_main(int, char*[]) {
  std::remove(kState.c_str());
  std::remove((kState + ".nv").c_str());
  {
    std::ofstream f(kImage, std::ios::binary);
    for (unsigned i = 0; i < 64; ++i) f.put(static_cast<char>(0x30 + i));
  }
  {
    Bench b("bench");
    sc_start();
  }
  // end_of_simulation wrote the state file
  std::ifstream st(kState, std::ios::binary);
  CHECK(static_cast<bool>(st));
  if (st) {
    st.seekg(0x20);
    CHECK_EQ(st.get(), 0x5A);
    st.seekg(0x1000000);
    CHECK_EQ(st.get(), 0x30);
  }
  std::remove(kImage.c_str());
  std::remove(kState.c_str());
  std::remove((kState + ".nv").c_str());
  return mt::run_all_already_run();
}
