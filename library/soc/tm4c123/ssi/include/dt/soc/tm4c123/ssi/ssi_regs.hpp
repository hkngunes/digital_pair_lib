// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM SSI (Synchronous Serial Interface, ARM PL022 derivative): register map.
// Sources (see VERI_SAYFASI_NOTLARI.md):
//   SVD = TI TM4C123GH6PM SVD (tm4c123x 0.9.2 crate): offsets, bit fields, bases, IRQs.
//   MEM = TM4C123GH6PM datasheet chapter 15 from memory, not yet checked against the PDF.
#pragma once

#include <cstdint>

namespace dt::soc::tm4c123::ssi {

// ---- Offsets (SVD) ---------------------------------------------------------------
constexpr uint32_t SSICR0 = 0x000, SSICR1 = 0x004, SSIDR = 0x008, SSISR = 0x00C, SSICPSR = 0x010,
                   SSIIM = 0x014, SSIRIS = 0x018, SSIMIS = 0x01C, SSIICR = 0x020, SSIDMACTL = 0x024,
                   SSICC = 0xFC8;
constexpr uint32_t kWindowSize = 0x1000;

// ---- CR0 (SVD) -------------------------------------------------------------------
constexpr uint32_t CR0_SCR_SHIFT = 8, CR0_SCR_MASK = 0xFF00;
constexpr uint32_t CR0_SPH = 1u << 7, CR0_SPO = 1u << 6;
constexpr uint32_t CR0_FRF_SHIFT = 4, CR0_FRF_MASK = 0x30;   // 0 Freescale, 1 TI, 2 Microwire
constexpr uint32_t CR0_DSS_MASK = 0xF;                       // 3..15 -> 4..16 bits
// ---- CR1 (SVD; SOD from TivaWare hw_ssi.h, not in the SVD [S-2]) ---------------
constexpr uint32_t CR1_LBM = 1u << 0, CR1_SSE = 1u << 1, CR1_MS = 1u << 2, CR1_SOD = 1u << 3,
                   CR1_EOT = 1u << 4;
// ---- SR (SVD) --------------------------------------------------------------------
constexpr uint32_t SR_TFE = 1u << 0, SR_TNF = 1u << 1, SR_RNE = 1u << 2, SR_RFF = 1u << 3,
                   SR_BSY = 1u << 4;
// ---- Interrupts IM/RIS/MIS/ICR (SVD) ------------------------------------------------
constexpr uint32_t INT_ROR = 1u << 0, INT_RT = 1u << 1, INT_RX = 1u << 2, INT_TX = 1u << 3;
constexpr uint32_t INT_ALL = 0xF;
// ---- DMACTL (SVD) ---------------------------------------------------------------------
constexpr uint32_t DMA_RXDMAE = 1u << 0, DMA_TXDMAE = 1u << 1;
// ---- CC (SVD) -------------------------------------------------------------------------
constexpr uint32_t CC_CS_MASK = 0xF, CC_SYSCLK = 0x0, CC_PIOSC = 0x5;

// ---- Reset values (MEM) ------------------------------------------------------------------
constexpr uint32_t RESET_SR = SR_TNF | SR_TFE;   // 0x3
constexpr uint32_t RESET_RIS = INT_TX;           // 0x8: TX FIFO empty -> half empty or less

constexpr unsigned kFifoDepth = 8;               // 8 x 16 bit each way (MEM)
constexpr double kPioscHz = 16e6;

// PrimeCell identification registers 0xFD0..0xFFC (MEM [S-3]).
constexpr uint32_t kIdBase = 0xFD0;
constexpr uint8_t kIdValues[12] = {0x00, 0x00, 0x00, 0x00,    // PeriphID4..7
                                   0x22, 0x00, 0x18, 0x01,    // PeriphID0..3
                                   0x0D, 0xF0, 0x05, 0xB1};   // PCellID0..3

// ---- Instances (SVD bases and NVIC numbers; pins MEM) ----------------------------------------
struct Instance {
  uint32_t base;
  unsigned irq;
  const char* pins;   // Clk, Fss, Rx, Tx and the GPIOPCTL code
};
constexpr Instance kInstances[4] = {
    {0x40008000, 7, "PA2 Clk, PA3 Fss, PA4 Rx, PA5 Tx (PCTL 2)"},
    {0x40009000, 34, "PF2 Clk, PF3 Fss, PF0 Rx, PF1 Tx (PCTL 2) or PD0..PD3 (PCTL 2)"},
    {0x4000A000, 57, "PB4 Clk, PB5 Fss, PB6 Rx, PB7 Tx (PCTL 2)"},
    {0x4000B000, 58, "PD0 Clk, PD1 Fss, PD2 Rx, PD3 Tx (PCTL 1)"},
};

}  // namespace dt::soc::tm4c123::ssi
