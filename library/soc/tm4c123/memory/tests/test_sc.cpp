// SPDX-License-Identifier: Apache-2.0
// SystemC/TLM scenario for Tm4c123Memory: a test initiator plays the CPU on a
// dt::common::BusRouter with the windows of the TM4C123 memory map.
#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>

#include <filesystem>
#include <fstream>
#include <map>
#include <vector>

#include "dt/common/bus_router.hpp"
#include "dt/common/reg_target.hpp"
#include "dt/obs/hub.hpp"
#include "dt/soc/tm4c123/memory/bitband.hpp"
#include "dt/soc/tm4c123/memory/tm4c123_memory_sc.hpp"
#include "mini_test.hpp"

using namespace sc_core;
using namespace dt::soc::tm4c123::memory;
namespace fs = std::filesystem;
static const std::string kData = DT_TEST_DATA;

struct Cpu : sc_module {
  tlm_utils::simple_initiator_socket<Cpu> bus{"bus"};
  int dmi_invalidations = 0;
  std::function<void(Cpu&)> body;
  SC_HAS_PROCESS(Cpu);
  explicit Cpu(sc_module_name n) : sc_module(n) {
    bus.register_invalidate_direct_mem_ptr(this, &Cpu::inval);
    SC_THREAD(run);
  }
  void inval(sc_dt::uint64, sc_dt::uint64) { ++dmi_invalidations; }
  void run() { if (body) body(*this); }
  tlm::tlm_response_status access(tlm::tlm_command c, uint32_t a, uint32_t& v, unsigned len = 4, bool fetch = false) {
    uint8_t buf[4] = {0, 0, 0, 0};
    if (c == tlm::TLM_WRITE_COMMAND) dt::common::store_le(buf, len, v);
    tlm::tlm_generic_payload gp;
    dt::common::make_access(gp, c, a, buf, len);
    dt::common::BusAttr attr;
    attr.instruction = fetch;
    gp.set_extension(&attr);
    sc_time d = SC_ZERO_TIME;
    bus->b_transport(gp, d);
    gp.clear_extension(&attr);
    wait(d + sc_time(10, SC_NS));
    if (c == tlm::TLM_READ_COMMAND) v = static_cast<uint32_t>(dt::common::load_le(buf, len));
    return gp.get_response_status();
  }
  uint32_t rd(uint32_t a, unsigned len = 4) { uint32_t v = 0; access(tlm::TLM_READ_COMMAND, a, v, len); return v; }
  tlm::tlm_response_status wr(uint32_t a, uint32_t v, unsigned len = 4) { return access(tlm::TLM_WRITE_COMMAND, a, v, len); }
};

int sc_main(int, char**) {
  std::map<std::string, int> events;
  dt::obs::Hub::instance().add_sink([&](const dt::obs::Event& e) { ++events[e.type]; });
  dt::obs::Hub::instance().set_default_level(dt::obs::Level::Debug);

  const fs::path dir = fs::temp_directory_path() / "dt_tm4c123_mem_sc";
  fs::remove_all(dir);
  fs::create_directories(dir / "flash");
  fs::copy_file(kData + "/memtest.elf", dir / "flash" / "memtest.out");
  fs::create_directories(dir / "empty");

  MemoryParams p;
  p.flash_dir.dir = (dir / "flash").string();
  Tm4c123Memory mem("mem", p);
  MemoryParams pe;  // second chip: empty flash folder, no files written
  pe.flash_dir.dir = (dir / "empty").string();
  pe.flash_dir.persist = false;
  Tm4c123Memory blank("blank", pe);

  dt::common::BusRouter bus("bus");
  dt::common::RegTarget gpio("gpio");               // stand-in peripheral at 0x40025000
  gpio.add_storage(0x3FC, "DATA", 0);
  Cpu cpu("cpu");
  cpu.bus.bind(bus.target);
  mem.bitband_bus.bind(bus.target);
  bus.map(0x00000000, kFlashSize, mem.flash, "flash");
  bus.map(kRomBase, 0x00100000, mem.rom, "rom");
  bus.map(kSramBase, kSramSize, mem.sram, "sram");
  bus.map(kSramBitbandAlias, kBitbandAliasSize, mem.bitband_sram, "bitband_sram");
  bus.map(kPeriphBitbandAlias, kBitbandAliasSize, mem.bitband_periph, "bitband_periph");
  bus.map(kEepromBase, 0x1000, mem.eeprom, "eeprom");
  bus.map(kFlashCtrlBase, 0x1000, mem.flash_ctrl, "flash_ctrl");
  bus.map(kSysCtlBase, 0x1000, mem.sysctl_nv, "sysctl_nv_standin");  // the sysctl model forwards in a real board
  bus.map(0x40025000, 0x1000, gpio.socket, "gpio");
  sc_signal<bool> irq("irq"), ee_clk("ee_clk");
  mem.flash_irq.bind(irq);
  mem.eeprom_clk_en.bind(ee_clk);

  cpu.body = [&](Cpu& c) {
    // 1. boot from flash: vector table of memtest.out
    CHECK(!mem.boot_info().from_rom);
    CHECK_EQ(mem.boot_info().reason == "flash", true);
    CHECK_EQ(c.rd(0x0), 0x20008000u);
    CHECK_EQ(c.rd(0x4), 0x319u);
    CHECK(mem.describe(0x318) == "reset_handler");
    CHECK_EQ(c.rd(0x20000000), 0u);                  // .data not copied yet (startup code does it)
    // 2. ROM API table and trap stub
    const uint32_t sysctl_tbl = c.rd(kRomApiTable + 13 * 4);
    const uint32_t fn = c.rd(sysctl_tbl + 4 * 7);
    uint32_t insn = 0;
    c.access(tlm::TLM_READ_COMMAND, fn & ~1u, insn, 2, true);
    CHECK_EQ(insn, 0xBEF0u);
    CHECK(events["rom_api_call"] >= 1);
    CHECK_EQ(c.wr(kRomBase, 0), tlm::TLM_COMMAND_ERROR_RESPONSE);
    // 3. program flash through the controller, poll FMC
    CHECK_EQ(c.wr(0x3FC00, 0), tlm::TLM_OK_RESPONSE);  // direct write: no fault, no effect (board log 2026-12-25)
    CHECK_EQ(c.rd(0x3FC00), 0xFFFFFFFFu);
    CHECK(events["flash_direct_write_ignored"] >= 1);
    c.wr(kFlashCtrlBase + fc::FMD, 0x0BADF00D);
    c.wr(kFlashCtrlBase + fc::FMA, 0x3FC00);
    c.wr(kFlashCtrlBase + fc::FMC, 0xA4420001u);
    int polls = 0;
    while (c.rd(kFlashCtrlBase + fc::FMC) & 1u) { wait(5, SC_US); ++polls; }
    CHECK(polls > 2);                                 // took ~30 us of simulated time
    CHECK_EQ(c.rd(0x3FC00), 0x0BADF00Du);
    // 4. flash interrupt: PRIS enabled -> line high, FCMISC clears it
    c.wr(kFlashCtrlBase + fc::FCMISC, 0xFFFFFFFFu);
    c.wr(kFlashCtrlBase + fc::FCIM, fc::PRIS);
    c.wr(kFlashCtrlBase + fc::FMD, 0x0000F00D);
    c.wr(kFlashCtrlBase + fc::FMC, 0xA4420001u);
    wait(100, SC_US);
    CHECK(irq.read());
    c.wr(kFlashCtrlBase + fc::FCMISC, fc::PRIS);
    wait(SC_ZERO_TIME);
    CHECK(!irq.read());
    // 5. EEPROM: clock gated -> slave error; then write/read; EEINT -> shared irq
    ee_clk.write(false);
    wait(SC_ZERO_TIME);
    CHECK_EQ(c.wr(kEepromBase + ee::EEBLOCK, 1), tlm::TLM_GENERIC_ERROR_RESPONSE);
    ee_clk.write(true);
    wait(SC_ZERO_TIME);
    c.wr(kEepromBase + ee::EEINT, 1);
    c.wr(kEepromBase + ee::EEBLOCK, 1);
    c.wr(kEepromBase + ee::EEOFFSET, 2);
    c.wr(kEepromBase + ee::EERDWR, 0xA5A5A5A5u);
    CHECK(c.rd(kEepromBase + ee::EEDONE) & ee::EEDONE_WORKING);
    wait(200, SC_US);
    CHECK_EQ(c.rd(kEepromBase + ee::EEDONE), 0u);
    CHECK_EQ(c.rd(kEepromBase + ee::EERDWR), 0xA5A5A5A5u);
    c.wr(kFlashCtrlBase + fc::FCIM, fc::ERIS);
    wait(SC_ZERO_TIME);
    CHECK(irq.read());
    c.wr(kFlashCtrlBase + fc::FCMISC, fc::ERIS);
    wait(SC_ZERO_TIME);
    CHECK(!irq.read());
    // 6. bit-band SRAM
    c.wr(bitband_alias_address(kSramBitbandAlias, 0x100, 5), 1);
    CHECK_EQ(c.rd(kSramBase + 0x100), 0x20u);
    CHECK_EQ(c.rd(bitband_alias_address(kSramBitbandAlias, 0x100, 5)), 1u);
    CHECK_EQ(c.rd(bitband_alias_address(kSramBitbandAlias, 0x100, 4)), 0u);
    // 7. bit-band peripheral: read-modify-write through the bus
    c.wr(bitband_alias_address(kPeriphBitbandAlias, 0x253FC, 3), 1);
    CHECK_EQ(gpio.value(0x3FC), 0x8u);
    c.wr(bitband_alias_address(kPeriphBitbandAlias, 0x253FC, 3), 0);
    CHECK_EQ(gpio.value(0x3FC), 0x0u);
    // 8. NV registers through the sysctl window offsets
    CHECK_EQ(c.rd(kSysCtlBase + nv::BOOTCFG), 0xFFFFFFFEu);
    CHECK_EQ(c.rd(kSysCtlBase + nv::RMCTL), 0u);
    CHECK_EQ(c.rd(kSysCtlBase + nv::FMPPE0), 0xFFFFFFFFu);
    // 9. byte write to a register merges lanes
    c.wr(kFlashCtrlBase + fc::FMA, 0);
    c.wr(kFlashCtrlBase + fc::FMA + 1, 0x12, 1);
    CHECK_EQ(c.rd(kFlashCtrlBase + fc::FMA), 0x1200u);
    CHECK_EQ(c.rd(kFlashCtrlBase + 0x044), 0u);       // reserved offset -> address error (value untouched)
    uint32_t dummy = 0;
    CHECK_EQ(c.access(tlm::TLM_READ_COMMAND, kFlashCtrlBase + 0x044, dummy), tlm::TLM_ADDRESS_ERROR_RESPONSE);
    // 10. DMI on flash, invalidated by a program operation
    tlm::tlm_generic_payload gp;
    tlm::tlm_dmi dmi;
    uint8_t b[4];
    dt::common::make_access(gp, tlm::TLM_READ_COMMAND, 0x100, b, 4);
    CHECK(c.bus->get_direct_mem_ptr(gp, dmi));
    CHECK(dmi.is_read_allowed() && !dmi.is_write_allowed());
    const int before = c.dmi_invalidations;
    c.wr(kFlashCtrlBase + fc::FMA, 0x3FC04);
    c.wr(kFlashCtrlBase + fc::FMD, 0);
    c.wr(kFlashCtrlBase + fc::FMC, 0xA4420001u);
    wait(100, SC_US);
    c.rd(kFlashCtrlBase + fc::FMC);
    CHECK(c.dmi_invalidations > before);
    // 11. blank chip: erased flash -> ROM boot loader path (not emulated in trap mode)
    CHECK(blank.boot_info().rom_boot_loader);
    CHECK(blank.boot_info().from_rom);
    CHECK(blank.boot_info().reason == "erased flash");
    CHECK_EQ(blank.boot_info().reset_pc, kRomBase + Rom::kBootStub + 1);
    sc_stop();
  };

  sc_start();
  // Persistence: the program operations above are in the state file.
  {
    std::ifstream in(dir / "flash" / ".dt_state" / "flash.bin", std::ios::binary);
    in.seekg(0x3FC00);
    uint32_t v = 0;
    in.read(reinterpret_cast<char*>(&v), 4);
    CHECK_EQ(v, 0x0BADF00Du & 0x0000F00Du);  // second program ANDed into the same word
  }
  CHECK(events["flash_loaded"] == 2);
  CHECK(events["boot"] == 2);
  CHECK(events["flash_program"] >= 3);
  CHECK(events["eeprom_write"] == 1);
  fs::remove_all(dir);
  return mt::run_all_already_run();
}
