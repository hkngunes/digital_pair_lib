// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM memory subsystem as one SystemC/TLM-2.0 component.
//
// Bus windows (map each socket with dt::common::BusRouter at the given base;
// targets see offsets, bus.hpp B2):
//   flash          0x00000000  0x40000    flash array (or the ROM while RMCTL.BA=1)
//   rom            0x01000000  rom_window on-chip ROM (image / trap / none)
//   sram           0x20000000  0x8000     SRAM
//   bitband_sram   0x22000000  0x2000000  bit-band alias of SRAM (served directly)
//   bitband_periph 0x42000000  0x2000000  bit-band alias of 0x40000000..0x400FFFFF
//                                         (read-modify-write through bitband_bus)
//   eeprom         0x400AF000  0x1000     EEPROM registers
//   flash_ctrl     0x400FD000  0x1000     flash controller registers
//   sysctl_nv      (no window) offsets of the 0x400FE000 System Control window
//                  for RMCTL, BOOTCFG, USER_REG0..3, FMPRE0..3, FMPPE0..3; the
//                  system-control model forwards these offsets (PROPOSALS_memory.md P-1).
//   bitband_bus    initiator: bind to the router's target (needed only for
//                  peripheral bit-banding).
// Other ports:
//   flash_irq      irq out -> NVIC input 29 (flash controller + EEPROM)
//   eeprom_clk_en  signal in, RCGCEEPROM clock gate (unbound = running, A-24)
//   eeprom_reset   reset in, SREEPROM (true = held in reset)
//   sys_reset      reset in, system reset: volatile registers to reset values,
//                  boot sequence re-evaluated, memory contents kept
//   boot_gpio      signal in, level of the BOOTCFG boot pin (unbound = inactive)
//
// At construction the flash folder is loaded (flash_dir.hpp) and the boot
// decision is taken; see boot_info().
#pragma once

#include <systemc>
#include <tlm>
#include <tlm_utils/simple_initiator_socket.h>
#include <tlm_utils/simple_target_socket.h>

#include <memory>
#include <string>
#include <vector>

#include "dt/common/bus.hpp"
#include "dt/common/clock.hpp"
#include "dt/common/irq.hpp"
#include "dt/obs/hub.hpp"
#include "dt/soc/tm4c123/memory/eeprom.hpp"
#include "dt/soc/tm4c123/memory/flash.hpp"
#include "dt/soc/tm4c123/memory/flash_dir.hpp"
#include "dt/soc/tm4c123/memory/rom.hpp"

namespace dt::soc::tm4c123::memory {

// One field per manifest parameter (manifest.yaml is the reference).
struct MemoryParams {
  FlashDirConfig flash_dir;          // dir, file, state_dir, reprogram, bin_base, persist
  FlashConfig flash;                 // timings, enforce_read_protect
  EepromConfig eeprom;               // timings
  std::string rom_mode = "trap";     // image | trap | none
  std::string rom_image;             // path for rom_mode=image
  uint32_t rom_window = 0x00100000;  // A-25: size of the window mapped at 0x01000000
  uint8_t sram_fill = 0x00;          // A-26: power-on SRAM content
  bool dmi = true;                   // offer DMI for flash (read) and SRAM
  bool fail_on_load_error = true;    // throw at construction if the flash folder cannot be loaded
};

struct BootInfo {
  bool from_rom = false;             // RMCTL.BA = 1 after reset
  bool rom_boot_loader = false;      // the ROM boot loader would run (trap/none: not emulated)
  std::string reason;                // "flash", "image ROM", "erased flash", "boot pin"
  uint32_t initial_sp = 0, reset_pc = 0;  // vector table words seen at 0x0 after the decision
};

class Tm4c123Memory : public sc_core::sc_module {
 public:
  template <typename M> using TSock = tlm_utils::simple_target_socket_optional<M>;
  TSock<Tm4c123Memory> flash, rom, sram, bitband_sram, bitband_periph, eeprom, flash_ctrl, sysctl_nv;
  tlm_utils::simple_initiator_socket_optional<Tm4c123Memory> bitband_bus;
  dt::common::IrqOutPort flash_irq;
  dt::common::OptionalPort<sc_core::sc_signal_in_if<bool>> eeprom_clk_en;
  dt::common::ResetInPort eeprom_reset;
  dt::common::ResetInPort sys_reset;
  dt::common::OptionalPort<sc_core::sc_signal_in_if<bool>> boot_gpio;

  SC_HAS_PROCESS(Tm4c123Memory);
  explicit Tm4c123Memory(sc_core::sc_module_name name, const MemoryParams& p = MemoryParams{});

  // ---- test system / CPU helpers ------------------------------------------
  void power_on();                    // reload the flash folder, reset everything
  void system_reset();                // like sys_reset
  const PowerOnResult& load_result() const { return load_; }
  const SymbolTable& symbols() const { return load_.image.symbols; }
  std::string describe(uint32_t addr) const { return load_.image.symbols.describe(addr); }
  const BootInfo& boot_info() const { return boot_; }
  Flash& flash_core() { return flash_; }
  Eeprom& eeprom_core() { return eeprom_; }
  Rom& rom_core() { return rom_; }
  std::vector<uint8_t>& sram_data() { return sram_; }
  // Read a little-endian word anywhere in this component's memories (debug, no side effects).
  bool peek32(uint32_t addr, uint32_t& v);

 private:
  double now_s(const sc_core::sc_time& d) const { return (sc_core::sc_time_stamp() + d).to_seconds(); }
  static tlm::tlm_response_status to_tlm(Status s);
  static bool instruction(tlm::tlm_generic_payload& gp);
  static bool privileged(tlm::tlm_generic_payload& gp);
  bool check_simple(tlm::tlm_generic_payload& gp, uint64_t window);

  void flash_b(tlm::tlm_generic_payload& gp, sc_core::sc_time& d);
  unsigned flash_dbg(tlm::tlm_generic_payload& gp);
  bool flash_dmi(tlm::tlm_generic_payload& gp, tlm::tlm_dmi& dmi);
  void rom_b(tlm::tlm_generic_payload& gp, sc_core::sc_time& d);
  unsigned rom_dbg(tlm::tlm_generic_payload& gp);
  void sram_b(tlm::tlm_generic_payload& gp, sc_core::sc_time& d);
  unsigned sram_dbg(tlm::tlm_generic_payload& gp);
  bool sram_dmi(tlm::tlm_generic_payload& gp, tlm::tlm_dmi& dmi);
  void bb_sram_b(tlm::tlm_generic_payload& gp, sc_core::sc_time& d);
  void bb_periph_b(tlm::tlm_generic_payload& gp, sc_core::sc_time& d);
  void eeprom_b(tlm::tlm_generic_payload& gp, sc_core::sc_time& d);
  unsigned eeprom_dbg(tlm::tlm_generic_payload& gp);
  void fctrl_b(tlm::tlm_generic_payload& gp, sc_core::sc_time& d);
  unsigned fctrl_dbg(tlm::tlm_generic_payload& gp);
  void nv_b(tlm::tlm_generic_payload& gp, sc_core::sc_time& d);
  unsigned nv_dbg(tlm::tlm_generic_payload& gp);

  // 32-bit register access with 8/16-bit lane merge. rd(off, v, debug) / wr(off, v).
  template <typename RD, typename WR>
  unsigned reg_access(tlm::tlm_generic_payload& gp, bool debug, RD rd, WR wr);

  void decide_boot();
  void schedule_ops();
  void op_method();
  void update_irq();
  void sys_reset_method();
  void eeprom_reset_method();
  void start_of_simulation() override;
  void invalidate_flash_dmi();

  MemoryParams p_;
  bool running_ = false;  // set at start_of_simulation (sockets bound)
  Flash flash_;
  Eeprom eeprom_;
  Rom rom_;
  std::vector<uint8_t> sram_;
  PowerOnResult load_;
  BootInfo boot_;
  sc_core::sc_event op_ev_, irq_ev_;
  void irq_method();
  dt::obs::Publisher pub_;
};

}  // namespace dt::soc::tm4c123::memory
