// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM I2C (I2C0..I2C3): register map.
// SVD = TI TM4C123GH6PM SVD (tm4c123x 0.9.2): offsets, bits, bases, IRQs.
// MEM = datasheet chapter 16 from memory (see VERI_SAYFASI_NOTLARI.md).
#pragma once

#include <cstdint>

namespace dt::soc::tm4c123::i2c {

// ---- Master (SVD) -----------------------------------------------------------
constexpr uint32_t I2CMSA = 0x000, I2CMCS = 0x004, I2CMDR = 0x008, I2CMTPR = 0x00C, I2CMIMR = 0x010,
                   I2CMRIS = 0x014, I2CMMIS = 0x018, I2CMICR = 0x01C, I2CMCR = 0x020, I2CMCLKOCNT = 0x024,
                   I2CMBMON = 0x02C, I2CMCR2 = 0x038;
// ---- Slave (SVD) ------------------------------------------------------------
constexpr uint32_t I2CSOAR = 0x800, I2CSCSR = 0x804, I2CSDR = 0x808, I2CSIMR = 0x80C, I2CSRIS = 0x810,
                   I2CSMIS = 0x814, I2CSICR = 0x818, I2CSOAR2 = 0x81C, I2CSACKCTL = 0x820;
// ---- Status and control (SVD) -----------------------------------------------
constexpr uint32_t I2CPP = 0xFC0, I2CPC = 0xFC4;
constexpr uint32_t kWindowSize = 0x1000;

// MSA
constexpr uint32_t MSA_RS = 1u << 0, MSA_SA_SHIFT = 1;
// MCS write (control)
constexpr uint32_t MCS_RUN = 1u << 0, MCS_START = 1u << 1, MCS_STOP = 1u << 2, MCS_ACK = 1u << 3,
                   MCS_HS = 1u << 4;
// MCS read (status)
constexpr uint32_t MCS_BUSY = 1u << 0, MCS_ERROR = 1u << 1, MCS_ADRACK = 1u << 2, MCS_DATACK = 1u << 3,
                   MCS_ARBLST = 1u << 4, MCS_IDLE = 1u << 5, MCS_BUSBSY = 1u << 6, MCS_CLKTO = 1u << 7;
// MTPR
constexpr uint32_t MTPR_TPR_MASK = 0x7F, MTPR_HS = 1u << 7;
// MIMR / MRIS / MMIS / MICR
constexpr uint32_t MINT_IM = 1u << 0, MINT_CLK = 1u << 1;
// MCR
constexpr uint32_t MCR_LPBK = 1u << 0, MCR_MFE = 1u << 4, MCR_SFE = 1u << 5, MCR_GFE = 1u << 6;
// MBMON
constexpr uint32_t MBMON_SCL = 1u << 0, MBMON_SDA = 1u << 1;
// SCSR read / write
constexpr uint32_t SCSR_RREQ = 1u << 0, SCSR_TREQ = 1u << 1, SCSR_FBR = 1u << 2, SCSR_OAR2SEL = 1u << 3;
constexpr uint32_t SCSR_DA = 1u << 0;
// SIMR / SRIS / SMIS / SICR
constexpr uint32_t SINT_DATA = 1u << 0, SINT_START = 1u << 1, SINT_STOP = 1u << 2;
// SOAR2
constexpr uint32_t SOAR2_EN = 1u << 7;
// SACKCTL
constexpr uint32_t SACK_OEN = 1u << 0, SACK_OVAL = 1u << 1;
// PP / PC
constexpr uint32_t PP_HS = 1u << 0, PC_HS = 1u << 0;

// ---- Reset values (MEM) -----------------------------------------------------------
constexpr uint32_t RESET_MTPR = 0x1;
constexpr uint32_t RESET_PP = 0x1;

// SCL period = 2 * (1 + TPR) * (SCL_LP + SCL_HP) / clock (MEM).
constexpr unsigned kSclLp = 6, kSclHp = 4;        // standard / fast / fast-plus
constexpr unsigned kSclLpHs = 2, kSclHpHs = 1;    // high-speed [I-4]

struct Instance {
  uint32_t base;
  unsigned irq;
  const char* pins;
};
constexpr Instance kInstances[4] = {
    {0x40020000, 8, "PB2 SCL, PB3 SDA (PCTL 3)"},
    {0x40021000, 37, "PA6 SCL, PA7 SDA (PCTL 3)"},
    {0x40022000, 68, "PE4 SCL, PE5 SDA (PCTL 3)"},
    {0x40023000, 69, "PD0 SCL, PD1 SDA (PCTL 3)"},
};

}  // namespace dt::soc::tm4c123::i2c
