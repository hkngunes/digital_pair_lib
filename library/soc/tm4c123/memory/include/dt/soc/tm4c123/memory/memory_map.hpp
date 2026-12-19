// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM memory map and register constants used by the memory model.
//
// Source tags (see VERI_SAYFASI_NOTLARI.md for the full list):
//   [TIH]  TI header hw_flash.h / hw_eeprom.h / rom.h (TivaWare family, BSD licence),
//          read from TI's own driverlib documentation (software-dl.ti.com).
//   [VAL]  tm4c123gh6pm.h / FlashProgram.c by J. Valvano (TM4C123-specific).
//   [DS?]  TM4C123GH6PM datasheet (SPMS376E) as remembered; NOT re-read in this
//          session because the PDF text could not be fetched. Must be checked.
//   [ARM]  ARMv7-M Architecture Reference Manual (bit-banding).
//   [A-n]  model assumption, VERI_SAYFASI_NOTLARI.md.
#pragma once

#include <cstdint>

namespace dt::soc::tm4c123::memory {

// ---------------------------------------------------------------- regions ----
constexpr uint32_t kFlashBase = 0x00000000;     // [VAL] FLASH_FMA_OFFSET_MAX 0x3FFFF
constexpr uint32_t kFlashSize = 256 * 1024;     // [TIH] FSIZE_SIZE_256KB, product page
constexpr uint32_t kRomBase = 0x01000000;       // [TIH] ROM_APITABLE = 0x01000010
constexpr uint32_t kRomApiTable = 0x01000010;   // [TIH] rom.h
constexpr uint32_t kSramBase = 0x20000000;      // [DS?] Table 2-4
constexpr uint32_t kSramSize = 32 * 1024;       // [TIH] SSIZE_SIZE_32KB, product page
constexpr uint32_t kSramBitbandAlias = 0x22000000;    // [ARM] B3.5.3, [DS?] Table 2-6
constexpr uint32_t kPeriphBase = 0x40000000;
constexpr uint32_t kPeriphBitbandAlias = 0x42000000;  // [ARM], [DS?] Table 2-7
constexpr uint32_t kBitbandRegionSize = 0x00100000;   // 1 MB bit-band region [ARM]
constexpr uint32_t kBitbandAliasSize = 0x02000000;    // 32 MB alias window [ARM]
constexpr uint32_t kEepromBase = 0x400AF000;    // [TIH] EEPROM_EESIZE
constexpr uint32_t kFlashCtrlBase = 0x400FD000; // [TIH][VAL] FLASH_FMA
constexpr uint32_t kSysCtlBase = 0x400FE000;    // [TIH] FLASH_RMCTL 0x400FE0F0 etc.

// ------------------------------------------------------------ flash array ----
constexpr uint32_t kFlashEraseBlock = 0x400;    // 1 KB [TIH] FLASH_ERASE_SIZE, [VAL] Flash_Erase
constexpr uint32_t kFlashProtectBlock = 0x800;  // 2 KB per FMPRE/FMPPE bit [TIH] FLASH_PROTECT_SIZE
constexpr uint32_t kFlashWriteBufWords = 32;    // FWB0..FWB31, 0x100..0x17C [TIH][VAL]
constexpr unsigned kFmpRegs = 4;                // FMPRE0..3 / FMPPE0..3 cover 256 KB (4 x 32 x 2 KB)

// Flash controller registers, offsets from kFlashCtrlBase [TIH]
namespace fc {
constexpr uint32_t FMA = 0x000, FMD = 0x004, FMC = 0x008, FCRIS = 0x00C, FCIM = 0x010,
                   FCMISC = 0x014, FMC2 = 0x020, FWBVAL = 0x030, FWB0 = 0x100,
                   FWB31 = 0x17C, FSIZE = 0xFC0, SSIZE = 0xFC4, ROMSWMAP = 0xFCC;
constexpr uint32_t WINDOW = 0x1000;
// FMC / FMC2
constexpr uint32_t FMC_WRITE = 1u << 0, FMC_ERASE = 1u << 1, FMC_MERASE = 1u << 2,
                   FMC_COMT = 1u << 3, FMC2_WRBUF = 1u << 0;
constexpr uint16_t KEY_A442 = 0xA442;  // used when BOOTCFG.KEY = 1 (default)  [VAL]
constexpr uint16_t KEY_71D5 = 0x71D5;  // used when BOOTCFG.KEY = 0            [VAL]
// FCRIS / FCIM / FCMISC bits [TIH]
constexpr uint32_t ARIS = 1u << 0, PRIS = 1u << 1, ERIS = 1u << 2, VOLTRIS = 1u << 9,
                   INVDRIS = 1u << 10, ERRIS = 1u << 11, PROGRIS = 1u << 13;
constexpr uint32_t INT_MASK = ARIS | PRIS | ERIS | VOLTRIS | INVDRIS | ERRIS | PROGRIS;
// Size registers: value = size/unit - 1 [TIH]
constexpr uint32_t FSIZE_256KB = 0x7F;  // units of 2 KB
constexpr uint32_t SSIZE_32KB = 0x7F;   // units of 256 B
// FMA values that select a register for COMT [DS?] section 8.2.3.x (A-4)
constexpr uint32_t COMT_USERREG0 = 0x80000000;
constexpr uint32_t COMT_BOOTCFG = 0x75100000;
}  // namespace fc

// Non-volatile registers that live in the System Control window, offsets from
// kSysCtlBase [TIH]. The system-control model forwards these offsets here
// (PROPOSALS_memory.md, P-1).
namespace nv {
constexpr uint32_t RMCTL = 0x0F0, BOOTCFG = 0x1D0, USERREG0 = 0x1E0, USERREG3 = 0x1EC,
                   FMPRE0 = 0x200, FMPRE3 = 0x20C, FMPPE0 = 0x400, FMPPE3 = 0x40C;
constexpr uint32_t RMCTL_BA = 1u << 0;  // Boot Alias: 1 = ROM at 0x0 [TIH], W1C [DS?]
// BOOTCFG bits [TIH]
constexpr uint32_t BOOTCFG_DBG0 = 1u << 0, BOOTCFG_DBG1 = 1u << 1, BOOTCFG_KEY = 1u << 4,
                   BOOTCFG_EN = 1u << 8, BOOTCFG_POL = 1u << 9, BOOTCFG_PIN_S = 10,
                   BOOTCFG_PIN_M = 7u << 10, BOOTCFG_PORT_S = 13, BOOTCFG_PORT_M = 7u << 13,
                   BOOTCFG_NW = 1u << 31;
constexpr uint32_t BOOTCFG_RESET = 0xFFFFFFFE;  // [DS?] reset value of an unprogrammed part
}  // namespace nv

// ----------------------------------------------------------------- EEPROM ----
constexpr uint32_t kEepromSize = 2048;          // product page
constexpr uint32_t kEepromWordsPerBlock = 16;   // [TIH] "Number of 16-Word Blocks"
constexpr uint32_t kEepromBlocks = kEepromSize / 4 / kEepromWordsPerBlock;  // 32

namespace ee {  // offsets from kEepromBase [TIH]
constexpr uint32_t EESIZE = 0x000, EEBLOCK = 0x004, EEOFFSET = 0x008, EERDWR = 0x010,
                   EERDWRINC = 0x014, EEDONE = 0x018, EESUPP = 0x01C, EEUNLOCK = 0x020,
                   EEPROT = 0x030, EEPASS0 = 0x034, EEPASS1 = 0x038, EEPASS2 = 0x03C,
                   EEINT = 0x040, EEHIDE = 0x050, EEDBGME = 0x080, EEPROMPP = 0xFC0;
constexpr uint32_t WINDOW = 0x1000;
constexpr uint32_t EEDONE_WORKING = 1u << 0, EEDONE_WKERASE = 1u << 2, EEDONE_WKCOPY = 1u << 3,
                   EEDONE_NOPERM = 1u << 4, EEDONE_WRBUSY = 1u << 5;
constexpr uint32_t EEPROT_PROT_M = 7u, EEPROT_RWNPW = 0, EEPROT_RWPW = 1, EEPROT_RONPW = 2,
                   EEPROT_ACC = 1u << 3;
constexpr uint32_t EEINT_INT = 1u << 0;
constexpr uint32_t EEDBGME_ME = 1u << 0;
constexpr uint16_t EEDBGME_KEY = 0xE37B;        // [A-7] TivaWare eeprom.c, not seen in DS
constexpr uint32_t EESIZE_VALUE = (kEepromBlocks << 16) | (kEepromSize / 4);  // 0x00200200
constexpr uint32_t EEPROMPP_2KB = 0x1F;         // [TIH] EEPROM_PP_SIZE_2K
}  // namespace ee

// --------------------------------------------------------------- interrupt --
constexpr unsigned kFlashIrq = 29;  // NVIC input; [VAL] INT_FLASH = 45 = 16 + 29

}  // namespace dt::soc::tm4c123::memory
