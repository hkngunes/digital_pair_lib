// SPDX-License-Identifier: Apache-2.0
// F2838x MCAN-A (Bosch M_CAN with the TI MCANSS wrapper, CAN FD) register map.
// BYTE offsets inside the MCANA frame (C28x word offsets, byte_peripheral.hpp):
// message RAM 0x0000-0x43FF, MCANSS 0x4400, M_CAN core 0x4600, ECC aggregator 0x4800.
// Offsets, bits, base, PIE lines: C2000Ware f2838x hw_mcanss.h, mcan.c, hw_memmap.h,
// hw_ints.h [C2KW]. Reset values from the Bosch M_CAN user manual (from memory):
// [MC-n] in DOGRULAMA_NOTLARI.md.
#pragma once

#include <cstdint>

namespace dt::soc::f28388d::mcan {

constexpr uint32_t kBase = 0x58000u;        // MCANA_DRIVER_BASE (C28x word address)
constexpr uint32_t kFrameBytes = 0x4A10u;   // up to the last ECC register
constexpr uint32_t kMsgRamBytes = 0x4400u;  // 4352 words, the M_CAN maximum
struct PieLine { uint8_t group, index; };
constexpr PieLine kPieInt0{9, 9}, kPieInt1{9, 10};  // INT_MCANA_0 / INT_MCANA_1

// MCANSS (TI wrapper)
enum : uint32_t {
  SS_PID = 0x4400, SS_CTRL = 0x4404, SS_STAT = 0x4408, SS_ICS = 0x440C, SS_IRS = 0x4410,
  SS_IECS = 0x4414, SS_IE = 0x4418, SS_IES = 0x441C, SS_EOI = 0x4420, SS_EXT_TS_PRESCALER = 0x4424,
  SS_EXT_TS_UNSERVICED = 0x4428,
};
enum : uint32_t { SS_CTRL_EMUEN = 0x8, SS_CTRL_WAKEUPREQEN = 0x10, SS_CTRL_AUTOWAKEUP = 0x20,
                  SS_CTRL_EXT_TS_CNTR_EN = 0x40, SS_CTRL_WMASK = 0x78 };
enum : uint32_t { SS_STAT_RESET = 0x1, SS_STAT_MEM_INIT_DONE = 0x2, SS_STAT_ENABLE_FDOE = 0x4 };

// M_CAN core
enum : uint32_t {
  CREL = 0x4600, ENDN = 0x4604, CUST = 0x4608, DBTP = 0x460C, TEST = 0x4610, RWD = 0x4614,
  CCCR = 0x4618, NBTP = 0x461C, TSCC = 0x4620, TSCV = 0x4624, TOCC = 0x4628, TOCV = 0x462C,
  ECR = 0x4640, PSR = 0x4644, TDCR = 0x4648, IR = 0x4650, IE = 0x4654, ILS = 0x4658, ILE = 0x465C,
  GFC = 0x4680, SIDFC = 0x4684, XIDFC = 0x4688, XIDAM = 0x4690, HPMS = 0x4694, NDAT1 = 0x4698,
  NDAT2 = 0x469C, RXF0C = 0x46A0, RXF0S = 0x46A4, RXF0A = 0x46A8, RXBC = 0x46AC, RXF1C = 0x46B0,
  RXF1S = 0x46B4, RXF1A = 0x46B8, RXESC = 0x46BC, TXBC = 0x46C0, TXFQS = 0x46C4, TXESC = 0x46C8,
  TXBRP = 0x46CC, TXBAR = 0x46D0, TXBCR = 0x46D4, TXBTO = 0x46D8, TXBCF = 0x46DC, TXBTIE = 0x46E0,
  TXBCIE = 0x46E4, TXEFC = 0x46F0, TXEFS = 0x46F4, TXEFA = 0x46F8,
  ECC_FIRST = 0x4800, ECC_LAST = 0x4A0C,
};

// CCCR
enum : uint32_t { CCCR_INIT = 0x1, CCCR_CCE = 0x2, CCCR_ASM = 0x4, CCCR_CSA = 0x8, CCCR_CSR = 0x10,
                  CCCR_MON = 0x20, CCCR_DAR = 0x40, CCCR_TEST = 0x80, CCCR_FDOE = 0x100, CCCR_BRSE = 0x200,
                  CCCR_PXHD = 0x1000, CCCR_EFBI = 0x2000, CCCR_TXP = 0x4000, CCCR_NISO = 0x8000,
                  CCCR_PROTECTED = 0xF3E4 };  // writable only with CCE = 1 (and INIT = 1)
// TEST
enum : uint32_t { TEST_LBCK = 0x10, TEST_TX_M = 0x60, TEST_RX = 0x80 };
// NBTP / DBTP
enum : uint32_t { NBTP_NTSEG2_M = 0x7F, NBTP_NTSEG1_S = 8, NBTP_NTSEG1_M = 0xFF00, NBTP_NBRP_S = 16,
                  NBTP_NBRP_M = 0x1FF0000, NBTP_NSJW_S = 25 };
enum : uint32_t { DBTP_DSJW_M = 0xF, DBTP_DTSEG2_S = 4, DBTP_DTSEG2_M = 0xF0, DBTP_DTSEG1_S = 8,
                  DBTP_DTSEG1_M = 0x1F00, DBTP_DBRP_S = 16, DBTP_DBRP_M = 0x1F0000, DBTP_TDC = 0x800000,
                  DBTP_WMASK = 0x9F1FFF };
// TSCC / TOCC
enum : uint32_t { TSCC_TSS_M = 0x3, TSCC_TCP_S = 16, TSCC_TCP_M = 0xF0000, TOCC_ETOC = 0x1 };
// ECR / PSR
enum : uint32_t { ECR_TEC_M = 0xFF, ECR_REC_S = 8, ECR_RP = 0x8000, ECR_CEL_S = 16 };
enum : uint32_t { PSR_LEC_M = 0x7, PSR_ACT_S = 3, PSR_ACT_M = 0x18, PSR_EP = 0x20, PSR_EW = 0x40,
                  PSR_BO = 0x80, PSR_DLEC_S = 8, PSR_DLEC_M = 0x700, PSR_RESI = 0x800, PSR_RBRS = 0x1000,
                  PSR_RFDF = 0x2000, PSR_PXE = 0x4000 };
// IR / IE / ILS bits
enum : uint32_t {
  IR_RF0N = 1u << 0, IR_RF0W = 1u << 1, IR_RF0F = 1u << 2, IR_RF0L = 1u << 3,
  IR_RF1N = 1u << 4, IR_RF1W = 1u << 5, IR_RF1F = 1u << 6, IR_RF1L = 1u << 7,
  IR_HPM = 1u << 8, IR_TC = 1u << 9, IR_TCF = 1u << 10, IR_TFE = 1u << 11, IR_TEFN = 1u << 12,
  IR_TEFW = 1u << 13, IR_TEFF = 1u << 14, IR_TEFL = 1u << 15, IR_TSW = 1u << 16, IR_MRAF = 1u << 17,
  IR_TOO = 1u << 18, IR_DRX = 1u << 19, IR_BEC = 1u << 20, IR_BEU = 1u << 21, IR_ELO = 1u << 22,
  IR_EP = 1u << 23, IR_EW = 1u << 24, IR_BO = 1u << 25, IR_WDI = 1u << 26, IR_PEA = 1u << 27,
  IR_PED = 1u << 28, IR_ARA = 1u << 29, IR_ALL = 0x3FFFFFFF,
};
enum : uint32_t { ILE_EINT0 = 0x1, ILE_EINT1 = 0x2 };
// GFC
enum : uint32_t { GFC_RRFE = 0x1, GFC_RRFS = 0x2, GFC_ANFE_S = 2, GFC_ANFE_M = 0xC, GFC_ANFS_S = 4,
                  GFC_ANFS_M = 0x30 };
// start address fields (byte address = value & 0xFFFC), sizes
enum : uint32_t { SA_M = 0xFFFC, SIDFC_LSS_S = 16, SIDFC_LSS_M = 0xFF0000, XIDFC_LSE_S = 16,
                  XIDFC_LSE_M = 0x7F0000 };
enum : uint32_t { RXFC_S_S = 16, RXFC_S_M = 0x7F0000, RXFC_WM_S = 24, RXFC_WM_M = 0x7F000000,
                  RXFC_OM = 0x80000000 };
enum : uint32_t { RXFS_FL_M = 0x7F, RXFS_GI_S = 8, RXFS_PI_S = 16, RXFS_F = 0x1000000, RXFS_RFL = 0x2000000 };
enum : uint32_t { RXESC_F0DS_M = 0x7, RXESC_F1DS_S = 4, RXESC_RBDS_S = 8 };
enum : uint32_t { TXBC_NDTB_S = 16, TXBC_NDTB_M = 0x3F0000, TXBC_TFQS_S = 24, TXBC_TFQS_M = 0x3F000000,
                  TXBC_TFQM = 0x40000000 };
enum : uint32_t { TXFQS_TFFL_M = 0x3F, TXFQS_TFGI_S = 8, TXFQS_TFQPI_S = 16, TXFQS_TFQF = 0x200000 };
enum : uint32_t { TXEFC_EFS_S = 16, TXEFC_EFS_M = 0x3F0000, TXEFC_EFWM_S = 24, TXEFC_EFWM_M = 0x3F000000 };
enum : uint32_t { TXEFS_EFFL_M = 0x3F, TXEFS_EFGI_S = 8, TXEFS_EFPI_S = 16, TXEFS_EFF = 0x1000000,
                  TXEFS_TEFL = 0x2000000 };
enum : uint32_t { HPMS_BIDX_M = 0x3F, HPMS_MSI_S = 6, HPMS_FIDX_S = 8, HPMS_FLST = 0x8000 };

// Message RAM element fields (Bosch M_CAN; C2KW mcan.c MCANSS_*_ELEM_*).
enum : uint32_t { E0_ID_M = 0x1FFFFFFF, E0_STD_ID_S = 18, E0_RTR = 1u << 29, E0_XTD = 1u << 30, E0_ESI = 1u << 31 };
enum : uint32_t { E1_TS_M = 0xFFFF, E1_DLC_S = 16, E1_DLC_M = 0xF0000, E1_BRS = 1u << 20, E1_FDF = 1u << 21,
                  E1_EFC = 1u << 23, E1_ET_S = 22, E1_MM_S = 24, E1_FIDX_S = 24, E1_ANMF = 1u << 31 };

// Reset values [MC-1].
constexpr uint32_t RESET_CREL = 0x32380608;   // M_CAN 3.2.3
constexpr uint32_t RESET_ENDN = 0x87654321;   // fixed endianness test value
constexpr uint32_t RESET_DBTP = 0x00000A33;
constexpr uint32_t RESET_CCCR = 0x00000001;
constexpr uint32_t RESET_NBTP = 0x06000A03;
constexpr uint32_t RESET_TOCC = 0xFFFF0000;
constexpr uint32_t RESET_TOCV = 0x0000FFFF;
constexpr uint32_t RESET_PSR = 0x00000707;
constexpr uint32_t RESET_XIDAM = 0x1FFFFFFF;
constexpr uint32_t RESET_SS_PID = 0x68E04900;  // MCANSS revision (value not verified)

// Data field bytes for RXESC/TXESC element size codes 0..7.
inline unsigned elem_data_bytes(unsigned code) {
  static const uint8_t t[8] = {8, 12, 16, 20, 24, 32, 48, 64};
  return t[code & 7];
}

}  // namespace dt::soc::f28388d::mcan
