// SPDX-License-Identifier: Apache-2.0
// F2838x DCAN (Bosch D_CAN with TI C2000 wrapper) register map.
// Offsets are BYTE offsets in the 8 KiB frame (the C28x sees them as word offsets,
// byte_peripheral.hpp). Offsets, bits, bases and PIE lines: C2000Ware f2838x
// hw_can.h, can.h, hw_memmap.h, hw_ints.h [C2KW]. Reset values: D_CAN from memory,
// marked [DC-n] in DOGRULAMA_NOTLARI.md.
#pragma once

#include <cstdint>

namespace dt::soc::f28388d::dcan {

constexpr uint32_t kFrameBytes = 0x2000;  // CANA 0x48000..0x49FFF (C28x words)
constexpr unsigned kObjects = 32;

struct PieLine { uint8_t group, index; };
struct Instance { const char* name; uint32_t base; PieLine int0, int1; };
constexpr Instance kInstances[2] = {
    {"cana", 0x48000u, {9, 5}, {9, 6}},   // INT_CANA0 / INT_CANA1
    {"canb", 0x4A000u, {9, 7}, {9, 8}},   // INT_CANB0 / INT_CANB1
};

enum : uint32_t {
  CTL = 0x00, ES = 0x04, ERRC = 0x08, BTR = 0x0C, INT = 0x10, TEST = 0x14, PERR = 0x1C,
  RAM_INIT = 0x40, GLB_INT_EN = 0x50, GLB_INT_FLG = 0x54, GLB_INT_CLR = 0x58,
  ABOTR = 0x80, TXRQ_X = 0x84, TXRQ_21 = 0x88, NDAT_X = 0x98, NDAT_21 = 0x9C,
  IPEN_X = 0xAC, IPEN_21 = 0xB0, MVAL_X = 0xC0, MVAL_21 = 0xC4, IP_MUX21 = 0xD8,
  IF1CMD = 0x100, IF2CMD = 0x120, IF3OBS = 0x140, IF3UPD = 0x160,
  // inside an IF block (IF1 0x100, IF2 0x120, IF3 0x140 with OBS in place of CMD)
  IF_CMD = 0x00, IF_MSK = 0x04, IF_ARB = 0x08, IF_MCTL = 0x0C, IF_DATA = 0x10, IF_DATB = 0x14,
};

// CTL
enum : uint32_t {
  CTL_INIT = 0x1, CTL_IE0 = 0x2, CTL_SIE = 0x4, CTL_EIE = 0x8, CTL_DAR = 0x20, CTL_CCE = 0x40,
  CTL_TEST = 0x80, CTL_IDS = 0x100, CTL_ABO = 0x200, CTL_PMD_M = 0x3C00, CTL_SWR = 0x8000,
  CTL_INITDBG = 0x10000, CTL_IE1 = 0x20000, CTL_DE1 = 0x40000, CTL_DE2 = 0x80000, CTL_DE3 = 0x100000,
  CTL_WMASK = 0x1E3FEF,  // all but INITDBG (ro) and SWR (self clearing)
};
// ES
enum : uint32_t { ES_LEC_M = 0x7, ES_TXOK = 0x8, ES_RXOK = 0x10, ES_EPASS = 0x20, ES_EWARN = 0x40,
                  ES_BOFF = 0x80, ES_PER = 0x100 };
enum : uint32_t { LEC_NOEVENT = 7 };
// ERRC
enum : uint32_t { ERRC_TEC_M = 0xFF, ERRC_REC_S = 8, ERRC_REC_M = 0x7F00, ERRC_RP = 0x8000 };
// BTR
enum : uint32_t { BTR_BRP_M = 0x3F, BTR_SJW_S = 6, BTR_SJW_M = 0xC0, BTR_TSEG1_S = 8, BTR_TSEG1_M = 0xF00,
                  BTR_TSEG2_S = 12, BTR_TSEG2_M = 0x7000, BTR_BRPE_S = 16, BTR_BRPE_M = 0xF0000,
                  BTR_WMASK = 0xF7FFF };
// INT
enum : uint32_t { INT_INT0ID_M = 0xFFFF, INT_INT1ID_S = 16, INT_INT1ID_M = 0xFF0000, INT_STATUS = 0x8000 };
// TEST
enum : uint32_t { TEST_SILENT = 0x8, TEST_LBACK = 0x10, TEST_TX_M = 0x60, TEST_RX = 0x80, TEST_EXL = 0x100,
                  TEST_RDA = 0x200, TEST_WMASK = 0x378 };
// RAM_INIT
enum : uint32_t { RAM_INIT_KEY_M = 0xF, RAM_INIT_START = 0x10, RAM_INIT_DONE = 0x20, RAM_INIT_KEY = 0xA };
// GLB_INT_*
enum : uint32_t { GLB_INT0 = 0x1, GLB_INT1 = 0x2 };
// IFnCMD
enum : uint32_t {
  CMD_MSG_NUM_M = 0xFF, CMD_DMAACTIVE = 0x4000, CMD_BUSY = 0x8000, CMD_DATA_B = 0x10000,
  CMD_DATA_A = 0x20000, CMD_TXRQST = 0x40000, CMD_CLRINTPND = 0x80000, CMD_CONTROL = 0x100000,
  CMD_ARB = 0x200000, CMD_MASK = 0x400000, CMD_DIR = 0x800000, CMD_WMASK = 0xFF40FF,
};
// IFnMSK
enum : uint32_t { MSK_MSK_M = 0x1FFFFFFF, MSK_MDIR = 0x40000000, MSK_MXTD = 0x80000000, MSK_WMASK = 0xDFFFFFFF };
// IFnARB
enum : uint32_t { ARB_ID_M = 0x1FFFFFFF, ARB_STD_ID_S = 18, ARB_DIR = 0x20000000, ARB_XTD = 0x40000000,
                  ARB_MSGVAL = 0x80000000 };
// IFnMCTL
enum : uint32_t { MCTL_DLC_M = 0xF, MCTL_EOB = 0x80, MCTL_TXRQST = 0x100, MCTL_RMTEN = 0x200,
                  MCTL_RXIE = 0x400, MCTL_TXIE = 0x800, MCTL_UMASK = 0x1000, MCTL_INTPND = 0x2000,
                  MCTL_MSGLST = 0x4000, MCTL_NEWDAT = 0x8000, MCTL_WMASK = 0xFF8F };
// IF3OBS
enum : uint32_t { OBS_MASK = 0x1, OBS_ARB = 0x2, OBS_CTRL = 0x4, OBS_DATA_A = 0x8, OBS_DATA_B = 0x10,
                  OBS_WMASK = 0x1F, OBS_IF3SM = 0x100, OBS_IF3SA = 0x200, OBS_IF3SC = 0x400,
                  OBS_IF3SDA = 0x800, OBS_IF3SDB = 0x1000, OBS_IF3UPD = 0x8000 };

// Reset values [DC-1].
constexpr uint32_t RESET_CTL = 0x1401;    // INIT, PMD = 0x5 (parity off)
constexpr uint32_t RESET_ES = LEC_NOEVENT;
constexpr uint32_t RESET_BTR = 0x2301;
constexpr uint32_t RESET_CMD = 0x1;
constexpr uint32_t RESET_MSK = 0xFFFFFFFF;

}  // namespace dt::soc::f28388d::dcan
