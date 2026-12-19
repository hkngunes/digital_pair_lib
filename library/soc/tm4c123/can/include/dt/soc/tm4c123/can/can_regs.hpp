// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM CAN controller (Bosch C_CAN derivative) register map.
// Offsets/bits: TI SVD (tm4c123x 0.9.2) and TivaWare hw_can.h agree.
// Reset values: datasheet from memory (MEM), see VERI_SAYFASI_NOTLARI.md.
#pragma once

#include <cstdint>

namespace dt::soc::tm4c123::can {

constexpr uint32_t kWindowSize = 0x1000;
constexpr unsigned kObjects = 32;

struct Instance { uint32_t base; unsigned irq; };
constexpr Instance kInstances[2] = {{0x40040000u, 39}, {0x40041000u, 40}};

enum : uint32_t {
  CTL = 0x000, STS = 0x004, ERR = 0x008, BIT = 0x00C, INT = 0x010, TST = 0x014, BRPE = 0x018,
  IF1CRQ = 0x020, IF2CRQ = 0x080,   // IF block: CRQ, CMSK, MSK1, MSK2, ARB1, ARB2, MCTL, DA1, DA2, DB1, DB2
  IF_CRQ = 0x00, IF_CMSK = 0x04, IF_MSK1 = 0x08, IF_MSK2 = 0x0C, IF_ARB1 = 0x10, IF_ARB2 = 0x14,
  IF_MCTL = 0x18, IF_DA1 = 0x1C, IF_DA2 = 0x20, IF_DB1 = 0x24, IF_DB2 = 0x28,
  TXRQ1 = 0x100, TXRQ2 = 0x104, NWDA1 = 0x120, NWDA2 = 0x124,
  MSG1INT = 0x140, MSG2INT = 0x144, MSG1VAL = 0x160, MSG2VAL = 0x164,
};

// CTL
enum : uint32_t { CTL_INIT = 0x01, CTL_IE = 0x02, CTL_SIE = 0x04, CTL_EIE = 0x08, CTL_DAR = 0x20,
                  CTL_CCE = 0x40, CTL_TEST = 0x80, CTL_MASK = 0xEF };
// STS
enum : uint32_t { STS_LEC_M = 0x07, STS_TXOK = 0x08, STS_RXOK = 0x10, STS_EPASS = 0x20,
                  STS_EWARN = 0x40, STS_BOFF = 0x80, STS_SW_MASK = 0x1F };
enum : uint32_t { LEC_NOEVENT = 7 };
// ERR
enum : uint32_t { ERR_TEC_M = 0xFF, ERR_REC_S = 8, ERR_REC_M = 0x7F00, ERR_RP = 0x8000 };
// BIT
enum : uint32_t { BIT_BRP_M = 0x3F, BIT_SJW_S = 6, BIT_SJW_M = 0xC0, BIT_TSEG1_S = 8, BIT_TSEG1_M = 0xF00,
                  BIT_TSEG2_S = 12, BIT_TSEG2_M = 0x7000, BIT_MASK = 0x7FFF };
// INT
enum : uint32_t { INT_STATUS = 0x8000 };
// TST
enum : uint32_t { TST_BASIC = 0x04, TST_SILENT = 0x08, TST_LBACK = 0x10, TST_TX_M = 0x60, TST_RX = 0x80,
                  TST_MASK = 0x7C };
// IFnCRQ
enum : uint32_t { CRQ_MNUM_M = 0x3F, CRQ_BUSY = 0x8000 };
// IFnCMSK
enum : uint32_t { CMSK_DATAB = 0x01, CMSK_DATAA = 0x02, CMSK_NEWDAT = 0x04, CMSK_TXRQST = 0x04,
                  CMSK_CLRINTPND = 0x08, CMSK_CONTROL = 0x10, CMSK_ARB = 0x20, CMSK_MASK = 0x40,
                  CMSK_WRNRD = 0x80 };
// IFnMSK2
enum : uint32_t { MSK2_IDMSK_M = 0x1FFF, MSK2_MDIR = 0x4000, MSK2_MXTD = 0x8000, MSK2_WMASK = 0xDFFF };
// IFnARB2
enum : uint32_t { ARB2_ID_M = 0x1FFF, ARB2_DIR = 0x2000, ARB2_XTD = 0x4000, ARB2_MSGVAL = 0x8000 };
// IFnMCTL
enum : uint32_t { MCTL_DLC_M = 0x0F, MCTL_EOB = 0x80, MCTL_TXRQST = 0x100, MCTL_RMTEN = 0x200,
                  MCTL_RXIE = 0x400, MCTL_TXIE = 0x800, MCTL_UMASK = 0x1000, MCTL_INTPND = 0x2000,
                  MCTL_MSGLST = 0x4000, MCTL_NEWDAT = 0x8000, MCTL_WMASK = 0xFF8F };

// Reset values (MEM).
constexpr uint32_t RESET_CTL = 0x1, RESET_BIT = 0x2301, RESET_CRQ = 0x1, RESET_MSK = 0xFFFF;

}  // namespace dt::soc::tm4c123::can
