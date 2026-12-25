// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM UART register map (UART0..UART7).
//
// Sources (see VERI_SAYFASI_NOTLARI.md for the per-item table):
//   SVD  = TI TM4C123GH6PM SVD as shipped in the tm4c123x 0.9.2 crate
//          (offsets, bit positions, base addresses, IRQ numbers).
//   TRM  = TI MSP432E4 TRM SLAU723A (same TI UART IP; reset values in page titles).
//   MEM  = from memory of the TM4C123GH6PM datasheet (SPMS376E ch. 14), NOT yet
//          checked against the PDF.
#pragma once

#include <cstdint>

namespace dt::soc::tm4c123::uart {

// ---- Register offsets (SVD) --------------------------------------------------
enum Off : uint32_t {
  DR = 0x000, RSR_ECR = 0x004, FR = 0x018, ILPR = 0x020, IBRD = 0x024, FBRD = 0x028,
  LCRH = 0x02C, CTL = 0x030, IFLS = 0x034, IM = 0x038, RIS = 0x03C, MIS = 0x040,
  ICR = 0x044, DMACTL = 0x048, BIT9ADDR = 0x0A4, BIT9AMASK = 0x0A8, PP = 0xFC0, CC = 0xFC8,
  // Peripheral/PrimeCell ID registers (MEM: not in the SVD).
  PERIPHID4 = 0xFD0, PERIPHID5 = 0xFD4, PERIPHID6 = 0xFD8, PERIPHID7 = 0xFDC,
  PERIPHID0 = 0xFE0, PERIPHID1 = 0xFE4, PERIPHID2 = 0xFE8, PERIPHID3 = 0xFEC,
  PCELLID0 = 0xFF0, PCELLID1 = 0xFF4, PCELLID2 = 0xFF8, PCELLID3 = 0xFFC,
};
constexpr uint32_t kWindowSize = 0x1000;

// ---- Bits (SVD) ----------------------------------------------------------------
// DR / receive FIFO entry
constexpr uint32_t DR_DATA = 0xFF, DR_FE = 1u << 8, DR_PE = 1u << 9, DR_BE = 1u << 10, DR_OE = 1u << 11;
// RSR (read) / ECR (write any value clears)
constexpr uint32_t RSR_FE = 1u << 0, RSR_PE = 1u << 1, RSR_BE = 1u << 2, RSR_OE = 1u << 3;
// FR
constexpr uint32_t FR_CTS = 1u << 0, FR_BUSY = 1u << 3, FR_RXFE = 1u << 4, FR_TXFF = 1u << 5,
                   FR_RXFF = 1u << 6, FR_TXFE = 1u << 7;
// LCRH
constexpr uint32_t LCRH_BRK = 1u << 0, LCRH_PEN = 1u << 1, LCRH_EPS = 1u << 2, LCRH_STP2 = 1u << 3,
                   LCRH_FEN = 1u << 4, LCRH_WLEN_SHIFT = 5, LCRH_WLEN_MASK = 3u << 5, LCRH_SPS = 1u << 7;
// CTL
constexpr uint32_t CTL_UARTEN = 1u << 0, CTL_SIREN = 1u << 1, CTL_SIRLP = 1u << 2, CTL_SMART = 1u << 3,
                   CTL_EOT = 1u << 4, CTL_HSE = 1u << 5, CTL_LBE = 1u << 7, CTL_TXE = 1u << 8,
                   CTL_RXE = 1u << 9, CTL_RTS = 1u << 11, CTL_RTSEN = 1u << 14, CTL_CTSEN = 1u << 15;
constexpr uint32_t CTL_WRITE_MASK = 0xCBBF;  // implemented bits (bits 6, 10, 12, 13 reserved)
// Interrupt bits (IM / RIS / MIS / ICR)
constexpr uint32_t INT_CTS = 1u << 1, INT_RX = 1u << 4, INT_TX = 1u << 5, INT_RT = 1u << 6,
                   INT_FE = 1u << 7, INT_PE = 1u << 8, INT_BE = 1u << 9, INT_OE = 1u << 10,
                   INT_9BIT = 1u << 12;
constexpr uint32_t INT_ALL = 0x17F2;
// DMACTL
constexpr uint32_t DMA_RXDMAE = 1u << 0, DMA_TXDMAE = 1u << 1, DMA_DMAERR = 1u << 2;
// 9BITADDR
constexpr uint32_t BIT9_ADDR_MASK = 0xFF, BIT9_EN = 1u << 15;
// PP
constexpr uint32_t PP_SC = 1u << 0, PP_NB = 1u << 1;
// CC (MEM): 0x0 system clock, 0x5 PIOSC; other values reserved.
constexpr uint32_t CC_SYSCLK = 0x0, CC_PIOSC = 0x5;

// ---- Reset values ----------------------------------------------------------------
constexpr uint32_t RESET_FR = 0x90;         // TXFE | RXFE (MEM, follows from FIFO state)
constexpr uint32_t RESET_CTL = 0x300;       // TXE | RXE (TRM SLAU723A title "reset = 0x300"; MEM for TM4C123)
constexpr uint32_t RESET_IFLS = 0x12;       // RX 1/2, TX 1/2 (TRM title "reset = 0x12"; MEM)
constexpr uint32_t RESET_9BITAMASK = 0xFF;  // MEM: "by default UART9BITAMASK is 0xFF"
constexpr uint32_t RESET_PP = 0x3;          // MEM: TM4C123GH6PM UARTs support smart card and 9-bit
// ID register reset values (MEM; read-only, software rarely uses them).
constexpr uint8_t kPeriphId[8] = {0x11, 0x00, 0x18, 0x01, 0x00, 0x00, 0x00, 0x00};  // ID0..ID3, ID4..ID7
constexpr uint8_t kPCellId[4] = {0x0D, 0xF0, 0x05, 0xB1};

constexpr unsigned kFifoDepth = 16;          // MEM: 16x8 TX, 16x12 RX
constexpr double kPioscHz = 16e6;            // MEM: precision internal oscillator 16 MHz

// ---- Instances on TM4C123GH6PM (SVD) ---------------------------------------------
struct Instance {
  uint32_t base;
  unsigned irq;        // NVIC interrupt number (vector = irq + 16)
  unsigned rcgc_bit;   // bit in SYSCTL RCGCUART / SRUART (MEM: bit n = UARTn)
  bool flow_control;   // U1RTS/U1CTS pins exist only for UART1 (MEM)
};
constexpr Instance kInstances[8] = {
    {0x4000C000, 5, 0, false},  {0x4000D000, 6, 1, true},   {0x4000E000, 33, 2, false},
    {0x4000F000, 59, 3, false}, {0x40010000, 60, 4, false}, {0x40011000, 61, 5, false},
    {0x40012000, 62, 6, false}, {0x40013000, 63, 7, false},
};

}  // namespace dt::soc::tm4c123::uart
