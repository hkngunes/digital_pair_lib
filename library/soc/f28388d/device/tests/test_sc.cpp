// SPDX-License-Identifier: Apache-2.0
// SystemC test of the F28388D wrapper: the three flash folders (cpu1/, cpu2/, cm/) hold the M5
// test programs; terminals on SCI-A, SCI-B and the CM's UART0 receive each core's report, a
// sender types into UART0 (the CM echoes it), events reach the Hub per core, and the debugger
// halts CPU2 while the CM and the board run on.
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <systemc>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include "dt/common/bus.hpp"
#include "dt/soc/c2000/loader.hpp"
#include "dt/soc/f28388d/f28388d_sc.hpp"

using namespace sc_core;
using namespace dt::soc::f28388d;
using dt::soc::c2000::Chunk;
using dt::soc::c2000::Image;
namespace fs = std::filesystem;

static const std::vector<uint16_t> kFw1 = {
#include "fw_m5_cpu1.inc"
};
static const std::vector<uint16_t> kFw2 = {
#include "fw_m5_cpu2.inc"
};
static const std::vector<uint8_t> kFwCm = {
#include "../../cpu1_cm/tests/fw_cm.inc"
};
#include "../../cpu1_cm/tests/fw_cm_syms.inc"
#include "../../cpu1/tests/ti_driverlib_code.inc"
#include "../../c28x_dual/tests/ti_ipc_code.inc"

struct Terminal : sc_module {
  tlm_utils::simple_target_socket<Terminal> rx{"rx"};
  std::string text;
  double first_s = -1, bit_time = 0;
  SC_CTOR(Terminal) { rx.register_b_transport(this, &Terminal::bt); }
  void bt(tlm::tlm_generic_payload& gp, sc_time& d) {
    auto* e = gp.get_extension<dt::serial::SerialFrameExtension>();
    if (e) { text += char(e->frame.data); bit_time = e->frame.bit_time_s; }
    if (first_s < 0) first_s = (sc_time_stamp() + d).to_seconds();
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
  }
};

// Types `text` into a frame socket at 115200 baud, starting at `at`.
struct Sender : sc_module {
  tlm_utils::simple_initiator_socket<Sender> tx{"tx"};
  std::string text;
  sc_time at;
  SC_HAS_PROCESS(Sender);
  Sender(sc_module_name n, std::string t, sc_time a) : sc_module(n), text(std::move(t)), at(a) { SC_THREAD(run); }
  void run() {
    wait(at);
    for (char c : text) {
      dt::serial::SerialFrameExtension ext;
      ext.frame.data = uint8_t(c);
      ext.frame.bit_time_s = 1.0 / 115200;
      tlm::tlm_generic_payload gp;
      unsigned char b[1] = {uint8_t(c)};
      dt::common::make_access(gp, tlm::TLM_WRITE_COMMAND, 0, b, 1);
      gp.set_extension(&ext);
      sc_time d = SC_ZERO_TIME;
      tx->b_transport(gp, d);
      gp.clear_extension(&ext);
      wait(sc_time(10.0 / 115200, SC_SEC));
    }
  }
};

static Image c28_image(const std::vector<uint16_t>& fw, bool with_setclock) {
  Image img;
  img.chunks.push_back(Chunk{0x080000, fw, ".text"});
  if (with_setclock) img.chunks.push_back(Chunk{kTiCodeBase, kTiCode, ".text:driverlib"});
  img.chunks.push_back(Chunk{kTiIpcBase, kTiIpcCode, ".text:ipc"});
  img.entry = 0x080000;
  img.has_entry = true;
  return img;
}

static void write_bytes(const fs::path& p, const std::vector<uint8_t>& b) {
  std::ofstream(p, std::ios::binary).write(reinterpret_cast<const char*>(b.data()), std::streamsize(b.size()));
}

int sc_main(int, char**) {
  int fail = 0;
  auto check = [&](bool ok, const char* what) {
    if (!ok) { std::printf("FAIL %s\n", what); ++fail; }
  };
  const fs::path dir = fs::temp_directory_path() / "dt_f28388d_sc";
  fs::remove_all(dir);
  for (const char* s : {"cpu1", "cpu2", "cm"}) fs::create_directories(dir / s);
  write_bytes(dir / "cpu1" / "fw.out", dt::soc::c2000::write_elf(c28_image(kFw1, true)));
  write_bytes(dir / "cpu2" / "fw.out", dt::soc::c2000::write_elf(c28_image(kFw2, false)));
  write_bytes(dir / "cm" / "fw_cm.bin", kFwCm);

  int ev_cpu1 = 0, ev_cpu2 = 0, ev_cm = 0;
  dt::obs::Hub::instance().add_sink([&](const dt::obs::Event& e) {
    ev_cpu1 += e.source == "mcu.cpu1";
    ev_cpu2 += e.source == "mcu.cpu2";
    ev_cm += e.source == "mcu.cm";
  });

  F28388dConfig c;
  c.cpu1.flash_dir = (dir / "cpu1").string();
  c.cpu2.flash_dir = (dir / "cpu2").string();
  c.cm.flash_dir = (dir / "cm").string();
  c.cpu1.persist_flash = c.cpu2.persist_flash = false;
  F28388D mcu("mcu", c);
  Terminal term_a("term_a"), term_b("term_b"), term_cm("term_cm");
  mcu.sci_tx[0].bind(term_a.rx);
  mcu.sci_tx[1].bind(term_b.rx);
  mcu.uart0_tx.bind(term_cm.rx);
  Sender typist("typist", "Ab7", sc_time(30, SC_MS));
  typist.tx.bind(mcu.uart0_rx);

  sc_start(sc_time(40, SC_MS));

  std::printf("SCI-A: %sSCI-B: %sCM UART0: %s\n", term_a.text.c_str(), term_b.text.c_str(), term_cm.text.c_str());
  check(mcu.powered(), "powered");
  check(mcu.power_report().cpu2.empty() && mcu.power_report().cm.empty(), "cpu2/cm firmware found");
  check(term_a.text == "CPU1: CPU2 yanit verdi\r\nCPU1: CM yanit verdi\r\nCPU1: CPU2 durdu, IPC zaman asimi\r\n"
                       "CPU1: M5 bitti\r\n", "SCI-A text");
  check(term_b.text == "CPU2: hazir\r\nCPU2: CPU1 komutu dogru\r\n", "SCI-B text (CPU2 by CPUSEL5)");
  check(term_cm.text == "CM: hazir\r\nCM: CPU1 komutu dogru\r\nCM: CPU1 yaniti 00007777 dogru\r\nAb7", "CM UART0 text + echo");
  check(term_a.bit_time > 1.0 / 116000 && term_a.bit_time < 1.0 / 115000, "SCI-A bit time");
  check(term_cm.bit_time > 1.0 / 116000 && term_cm.bit_time < 1.0 / 115000, "UART0 bit time");
  check(term_b.first_s > 0.001 && term_b.first_s < 0.02, "SCI-B first character time");
  check(mcu.device().cm().peek32(kCm_res + 36) == 3, "CM echoed 3 characters");
  check(ev_cpu1 > 0 && ev_cpu2 > 0 && ev_cm > 0, "events per core on the Hub");

  // debugger: CPU2 is in reset after the test; halt the CM, CPU1 runs on
  const uint32_t ticks = mcu.device().cm().peek32(kCm_res + 32);
  mcu.device().debug_halt(CoreId::Cm);
  sc_start(sc_time(5, SC_MS));
  const uint32_t ticks_halted = mcu.device().cm().peek32(kCm_res + 32);
  sc_start(sc_time(5, SC_MS));
  check(mcu.device().debug_halted(CoreId::Cm), "CM halted");
  check(mcu.device().cm().peek32(kCm_res + 32) == ticks_halted, "CM SysTick stops while halted");
  check(ticks_halted - ticks <= 11, "CM stopped within a quantum");
  mcu.device().debug_continue(CoreId::Cm);
  sc_start(sc_time(5, SC_MS));
  check(mcu.device().cm().peek32(kCm_res + 32) - ticks_halted >= 4, "CM runs again");

  // debug_hold_hook: called at each halt with the board at the core's time; a hook that resumes
  // the core (as the live monitor does after a command) lets the same quantum go on
  int holds = 0;
  bool in_time = true;
  uint64_t n0 = 0;
  auto& k1 = mcu.device().cpu1().cpu();
  mcu.debug_hold_hook = [&](CoreId id) {
    in_time = in_time && id == CoreId::Cpu1 && sc_time_stamp().to_seconds() + 1e-12 >= mcu.device().cpu1().now_s();
    if (!holds) n0 = k1.instructions();
    if (++holds <= 3) k1.debug_step();
    else k1.debug_continue();
  };
  mcu.device().debug_halt(CoreId::Cpu1);
  sc_start(sc_time(1, SC_MS));
  check(holds == 4 && in_time, "hold hook at the halt and after each of three steps, board at the core's time");
  check(k1.instructions() >= n0 + 3 && !mcu.device().debug_halted(CoreId::Cpu1), "CPU1 stepped and runs on");

  fs::remove_all(dir);
  std::printf("%s\n", fail ? "FAILED" : "all passed");
  return fail ? 1 : 0;
}
