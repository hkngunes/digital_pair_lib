// SPDX-License-Identifier: Apache-2.0
// F2838x EMIF1 / EMIF2 register map and chip-select windows (C28x side).
// EMIF registers are 32-bit, at even C28x WORD offsets (low word first).
// Sources [C2KW]: f2838x hw_emif.h, hw_memcfg.h, hw_memmap.h, emif.h, sysctl.h and
// the linker file 2838x_FLASH_lnk_cpu1_far.cmd. The ASYNC_CSx_CR / ASYNC_WCCR field
// layout is shared with the EMIF16 FPGA bridge (library/fpga/bridges/emif16,
// emif_async.hpp); hw_emif.h confirms that layout (its E-1/E-2 assumptions).
// Assumptions: [EM-n] in DOGRULAMA_NOTLARI.md.
#pragma once

#include <cstdint>

#include "dt/fpga/bridges/emif16/emif_async.hpp"

namespace dt::soc::f28388d::emif {

namespace async = dt::fpga::emif;  // CR_* / WCCR_* fields, AsyncCsConfig, WaitConfig

constexpr uint32_t kEmif1Base = 0x47000u, kEmif2Base = 0x47800u, kFrameWords = 0x800u;
constexpr uint32_t kEmif1ConfigBase = 0x5F4C0u, kEmif2ConfigBase = 0x5F4E0u, kConfigWords = 0x20u;

// EMIF register WORD offsets [C2KW hw_emif.h].
enum : uint32_t {
  RCSR = 0x00, ASYNC_WCCR = 0x02, SDRAM_CR = 0x04, SDRAM_RCR = 0x06, ASYNC_CS2_CR = 0x08,
  ASYNC_CS3_CR = 0x0A, ASYNC_CS4_CR = 0x0C, SDRAM_TR = 0x10, TOTAL_SDRAM_AR = 0x18,
  TOTAL_SDRAM_ACTR = 0x1A, SDR_EXT_TMNG = 0x1E, INT_RAW = 0x20, INT_MSK = 0x22, INT_MSK_SET = 0x24,
  INT_MSK_CLR = 0x26,
};
// SDRAM_CR
enum : uint32_t { SDCR_PAGESIZE_M = 0x7, SDCR_IBANK_S = 4, SDCR_IBANK_M = 0x70, SDCR_BIT_11_9_LOCK = 0x100,
                  SDCR_CL_S = 9, SDCR_CL_M = 0xE00, SDCR_NM = 0x4000, SDCR_PDWR = 0x20000000,
                  SDCR_PD = 0x40000000, SDCR_SR = 0x80000000, SDCR_WMASK = 0xE0004F77 };
// SDRAM_TR (all fields hold cycles - 1)
enum : uint32_t { SDTR_T_RRD_S = 4, SDTR_T_RC_S = 8, SDTR_T_RAS_S = 12, SDTR_T_WR_S = 16, SDTR_T_RCD_S = 20,
                  SDTR_T_RP_S = 24, SDTR_T_RFC_S = 27, SDTR_WMASK = 0xFF77FF70 };
// INT_* bits [C2KW]
enum : uint32_t { INT_AT = 0x1, INT_LT = 0x2, INT_WR_S = 2, INT_WR_M = 0x3C, INT_ALL = 0x3F };

// EMIFxCONFIG (MEMCFG) WORD offsets and bits [C2KW hw_memcfg.h, emif.h].
enum : uint32_t { CFG_LOCK = 0x0, CFG_COMMIT = 0x2, CFG_MSEL = 0x4, CFG_ACCPROT0 = 0x8 };
enum : uint32_t { ACCPROT_FETCH = 0x1, ACCPROT_CPUWR = 0x2, ACCPROT_DMAWR = 0x4 };
constexpr uint32_t kMselKey = 0x93A5CE70u;  // EMIF_MSEL_KEY, bits 31:4
enum : uint32_t { MSEL_CPU1_NG = 0, MSEL_CPU1_G = 1, MSEL_CPU2_G = 2, MSEL_CPU1_NG2 = 3 };

// Reset values [EM-1]. CS_CR / WCCR as the EMIF16 bridge assumes (E-3).
constexpr uint32_t RESET_RCSR = 0x40000205u;
constexpr uint32_t RESET_SDRAM_CR = 0x00000620u;
constexpr uint32_t RESET_SDRAM_RCR = 0x00000080u;
constexpr uint32_t RESET_SDRAM_TR = 0x31114610u;
constexpr uint32_t RESET_SDR_EXT_TMNG = 0x00000007u;

// Chip-select windows seen by the C28x, WORD addresses [C2KW 2838x_FLASH_lnk_cpu1_far.cmd].
struct Window { uint32_t base, words; unsigned cs; };
// EMIF1: CS0 (SDRAM) far, CS2, the CS0/CS2 window at 0x200000 [EM-2], CS3, CS4.
constexpr Window kEmif1Windows[] = {
    {0x80000000u, 0x10000000u, 0}, {0x00100000u, 0x00100000u, 2}, {0x00200000u, 0x00100000u, 2},
    {0x00300000u, 0x00080000u, 3}, {0x00380000u, 0x00060000u, 4},
};
// EMIF2: CS0 (SDRAM) far, CS2.
constexpr Window kEmif2Windows[] = {{0x90000000u, 0x10000000u, 0}, {0x00002000u, 0x00001000u, 2}};

}  // namespace dt::soc::f28388d::emif
