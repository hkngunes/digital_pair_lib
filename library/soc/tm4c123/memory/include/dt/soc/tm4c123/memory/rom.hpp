// SPDX-License-Identifier: Apache-2.0
// On-chip ROM at 0x01000000 (TivaWare driverlib + boot loader on the real chip).
//
// The real ROM content is TI's code and is not shipped with the library.
// Three modes (manifest param rom_mode):
//   image : load a ROM dump made from the user's own board (raw binary, e.g.
//           OpenOCD "dump_image rom.bin 0x01000000 <size>"). Binaries that call
//           ROM_xxx() functions then run exactly as on the chip, and the ROM boot
//           sequence runs from the real code (RMCTL.BA = 1 at reset).
//   trap  : (default) the model generates a stand-in ROM: an API table at
//           0x01000010 (ROM_APITABLE) whose sub-tables point to unique 2-byte
//           Thumb stubs "BKPT #0xF0". A firmware call to ROM_GPIOPinWrite()
//           therefore lands on a BKPT (core: debug event / HardFault) and the
//           model publishes "rom_api_call" with the table and index, so the
//           user sees exactly which ROM function is missing. decode_stub() gives
//           the same information to the CPU model.
//   none  : nothing mapped; every access is an address error (bus fault).
// Writes are always refused (COMMAND_ERROR, bus.hpp B5).
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "dt/obs/hub.hpp"
#include "dt/soc/tm4c123/memory/status.hpp"

namespace dt::soc::tm4c123::memory {

enum class RomMode { Image, Trap, None };

class Rom {
 public:
  static constexpr uint16_t kTrapInsn = 0xBEF0;      // Thumb BKPT #0xF0
  static constexpr unsigned kTables = 48;             // ROM_APITABLE[0..47] (rom.h uses up to 46)
  static constexpr unsigned kEntriesPerTable = 128;
  static constexpr uint32_t kTableArea = 0x00000200;  // sub-tables start (offset from ROM base)
  static constexpr uint32_t kBootStub = 0x00000100;   // "boot loader not emulated" stub offset

  void set_trap();                                    // generate the stand-in ROM
  bool set_image(const std::string& path, std::string* err);
  void set_none() { mode_ = RomMode::None; bytes_.clear(); }
  RomMode mode() const { return mode_; }
  uint32_t size() const { return static_cast<uint32_t>(bytes_.size()); }
  const std::vector<uint8_t>& bytes() const { return bytes_; }

  Status read(uint32_t off, uint8_t* dst, unsigned len, double now_s, bool debug);
  Status write(uint32_t off, double now_s);

  struct StubInfo { unsigned table; unsigned index; std::string table_name; bool boot_loader; };
  // Offset (from ROM base, Thumb bit ignored) -> stub description (trap mode only).
  std::optional<StubInfo> decode_stub(uint32_t off) const;
  static const char* table_name(unsigned table);   // "ROM_GPIOTABLE" etc. [TIH rom.h]

  dt::obs::Publisher& pub() { return pub_; }

 private:
  uint32_t stub_area() const { return kTableArea + kTables * kEntriesPerTable * 4; }
  RomMode mode_ = RomMode::None;
  std::vector<uint8_t> bytes_;
  std::vector<uint8_t> reported_;  // per stub: already reported at Warn level
  mutable dt::obs::Publisher pub_{"rom"};
};

}  // namespace dt::soc::tm4c123::memory
