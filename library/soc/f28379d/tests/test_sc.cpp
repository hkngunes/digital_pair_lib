// SPDX-License-Identifier: Apache-2.0
// SystemC test of F28379D: the flash folder firmware prints on SCI-A (frame socket),
// and a program reaches an FPGA-like memory through the EMIF1 initiator socket.
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <systemc>
#include <tlm_utils/simple_target_socket.h>

#include "dt/common/bus.hpp"
#include "dt/soc/f28379d/f28379d_sc.hpp"

using namespace sc_core;
using namespace dt::soc::f28379d;
namespace fs = std::filesystem;

static const std::vector<uint16_t> kHello = {
#include "fw_hello.inc"
};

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

struct Fpga : sc_module {   // 16-bit register file behind EMIF1 CS2 (byte address = word x 2)
  tlm_utils::simple_target_socket<Fpga> bus{"bus"};
  std::vector<uint16_t> regs = std::vector<uint16_t>(16, 0);
  std::vector<uint64_t> addrs;
  SC_CTOR(Fpga) { bus.register_b_transport(this, &Fpga::bt); }
  void bt(tlm::tlm_generic_payload& gp, sc_time&) {
    const uint64_t a = gp.get_address();
    addrs.push_back(a);
    const unsigned w = unsigned((a - 0x100000u * 2) / 2) & 15;
    if (gp.is_write()) regs[w] = uint16_t(dt::common::load_le(gp.get_data_ptr(), 2));
    else dt::common::store_le(gp.get_data_ptr(), 2, w == 1 ? uint16_t(regs[0] + 1) : regs[w]);
    gp.set_response_status(tlm::TLM_OK_RESPONSE);
  }
};

static void write_elf_file(const fs::path& p, const std::vector<uint16_t>& w) {
  Image img;
  img.chunks.push_back(Chunk{0x080000, w, ".text"});
  img.entry = 0x080000;
  img.has_entry = true;
  auto bytes = write_elf(img);
  std::ofstream(p, std::ios::binary).write(reinterpret_cast<const char*>(bytes.data()), std::streamsize(bytes.size()));
}

int sc_main(int, char**) {
  int fail = 0;
  fs::path dir = fs::temp_directory_path() / "dt_f28379d_sc";
  fs::remove_all(dir);
  fs::create_directories(dir / "flash1");
  fs::create_directories(dir / "flash2");
  write_elf_file(dir / "flash1" / "hello.out", kHello);
  write_elf_file(dir / "flash2" / "emif.out", {0x8f10, 0x0000, 0x28c4, 0x1234, 0x92cc, 0x7625});

  DeviceConfig c1;
  c1.flash_dir = (dir / "flash1").string();
  F28379D mcu("mcu", c1);
  Terminal term("term");
  mcu.sci_tx[0].bind(term.rx);

  DeviceConfig c2;
  c2.flash_dir = (dir / "flash2").string();
  F28379D mcu2("mcu2", c2);
  Fpga fpga("fpga");
  mcu2.emif1.bind(fpga.bus);

  sc_start(sc_time(30, SC_MS));

  std::printf("SCI-A text: %s", term.text.c_str());
  if (term.text != "Merhaba F28379D\r\n") { std::printf("FAIL text\n"); ++fail; }
  if (!(term.bit_time > 1.0 / 9800 && term.bit_time < 1.0 / 9700)) { std::printf("FAIL bit time %g\n", term.bit_time); ++fail; }
  if (!(term.first_s > 0.0009 && term.first_s < 0.0015)) { std::printf("FAIL first char at %g s\n", term.first_s); ++fail; }
  const uint16_t cnt = mcu.device().peek(0x8000);
  if (cnt < 9 || cnt > 15) { std::printf("FAIL timer interrupts %u\n", cnt); ++fail; }

  if (fpga.regs[0] != 0x1234) { std::printf("FAIL EMIF write\n"); ++fail; }
  if (mcu2.device().cpu().regs().al() != 0x1235) { std::printf("FAIL EMIF read 0x%x\n", mcu2.device().cpu().regs().al()); ++fail; }
  if (fpga.addrs.size() != 2 || fpga.addrs[0] != 0x200000 || fpga.addrs[1] != 0x200002) { std::printf("FAIL EMIF addresses\n"); ++fail; }
  std::printf("timer interrupts %u, EMIF accesses %zu\n%s\n", cnt, fpga.addrs.size(), fail ? "FAILED" : "all passed");
  return fail ? 1 : 0;
}
