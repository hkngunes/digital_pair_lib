// SPDX-License-Identifier: Apache-2.0
// Power-on loader for the "flash" folder (architecture doc section 6).
//
// At power-on:
//  1. Pick the firmware file in flash.dir (param "file", else the only
//     supported file, else prefer ELF (.out/.elf/.axf) because it has symbols;
//     several candidates of the same kind -> clear error listing them).
//  2. Detect the format from the content and load it (image.hpp).
//  3. Check that every segment is inside flash (0x00000000..0x0003FFFF) or
//     SRAM (0x20000000..0x20007FFF; loaded like a debugger would, with a warning).
//  4. Persistence: the flash array lives in <state_dir>/flash.bin and is
//     written through on every program/erase. If the firmware file is the same
//     as last time (size + FNV-1a hash), the saved array is used as is, so data
//     the firmware wrote at run time is still there. If the file changed, it is
//     programmed like a flash programmer does: erase the 1 KB blocks it touches
//     ("sectors", the CCS/UniFlash default, A-23) or the whole flash ("all"),
//     then write. The EEPROM (<state_dir>/eeprom.bin) is never touched by
//     reprogramming, as on the chip. Non-volatile registers (BOOTCFG, USER_REG,
//     FMPRE/FMPPE) are kept in <state_dir>/flash_nv.txt, EEPROM protection in
//     <state_dir>/eeprom_nv.txt.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "dt/soc/tm4c123/memory/eeprom.hpp"
#include "dt/soc/tm4c123/memory/flash.hpp"
#include "dt/soc/tm4c123/memory/image.hpp"

namespace dt::soc::tm4c123::memory {

struct FlashDirConfig {
  std::string dir = "flash";        // board file flash.dir
  std::string file;                 // optional explicit file name inside dir
  std::string state_dir;            // default: <dir>/.dt_state
  std::string reprogram = "sectors";  // sectors | all
  uint32_t bin_base = 0;            // load address of raw .bin files
  bool persist = true;              // false: nothing written to disk (tests)
};

struct PowerOnResult {
  bool ok = false;
  std::string error;
  std::string file;                 // chosen firmware file ("" if none)
  Image image;                      // loaded image (symbols for observability)
  bool reprogrammed = false;
  std::vector<Segment> sram_segments;  // to be copied into SRAM by the caller
  std::vector<std::string> warnings;
};

std::string serialize_eeprom_nv(const EepromNv& nv);
bool parse_eeprom_nv(const std::string& text, EepromNv& nv);
uint64_t fnv1a64(const std::vector<uint8_t>& data);

// Returns the chosen file path or "" with err set (err empty = no file at all).
std::string pick_firmware_file(const FlashDirConfig& cfg, std::string* err);

PowerOnResult flash_power_on(Flash& flash, Eeprom& eeprom, const FlashDirConfig& cfg);

// Program an already loaded image into the flash array like a programmer.
// Returns false (err) if a segment is outside flash and SRAM.
bool program_image(Flash& flash, const Image& img, const std::string& mode, bool persist,
                   std::vector<Segment>* sram_out, std::string* err);

}  // namespace dt::soc::tm4c123::memory
