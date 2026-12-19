// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM uDMA (ARM PL230 derivative): register offsets, control-word fields and the
// TM4C123 channel assignment table.
//
// Sources: [TW] TivaWare inc/tm4c123gh6pm.h, inc/hw_udma.h, driverlib/udma.c/udma.h
// (yuvadm/tiva-c GitHub mirror). The CHMAP table in udma.h is the union of TM4C123 and
// TM4C129; TM4C129-only sources (ETH, EPI, LPC, I2C, GPIO G..Q, Timer 6/7, AES/DES/SHA)
// are removed here [D-1]. Datasheet (SPMS376E ch. 9) could not be read: assumptions D-n in
// VERI_SAYFASI_NOTLARI.md.
#pragma once

#include <cstdint>

namespace dt::soc::tm4c123::udma {

constexpr uint32_t kBase = 0x400FF000;   // [TW] UDMA_STAT_R
constexpr uint32_t kWindowSize = 0x1000;
constexpr unsigned kNumChannels = 32;
constexpr unsigned kNumEncodings = 5;    // CHMAP nibble 0..4 on TM4C123 [TW: ASSERT < 0x50000]
constexpr unsigned kIrqSoftware = 46;    // NVIC input: INT_UDMA = 62 = 46 + 16 [TW]
constexpr unsigned kIrqError = 47;       // INT_UDMAERR = 63 [TW]
constexpr unsigned kSoftwareChannel = 30;// UDMA_CHANNEL_SW [TW]

namespace reg {  // [TW] hw_udma.h
constexpr uint32_t STAT = 0x000, CFG = 0x004, CTLBASE = 0x008, ALTBASE = 0x00C, WAITSTAT = 0x010,
                   SWREQ = 0x014, USEBURSTSET = 0x018, USEBURSTCLR = 0x01C, REQMASKSET = 0x020,
                   REQMASKCLR = 0x024, ENASET = 0x028, ENACLR = 0x02C, ALTSET = 0x030, ALTCLR = 0x034,
                   PRIOSET = 0x038, PRIOCLR = 0x03C, ERRCLR = 0x04C, CHASGN = 0x500, CHIS = 0x504,
                   CHMAP0 = 0x510, CHMAP1 = 0x514, CHMAP2 = 0x518, CHMAP3 = 0x51C,
                   PERIPHID4 = 0xFD0, PERIPHID0 = 0xFE0, PCELLID0 = 0xFF0, PCELLID3 = 0xFFC;
}  // namespace reg

constexpr uint32_t STAT_MASTEN = 1u << 0, STAT_DMACHANS = 31u << 16;  // 32 channels - 1 [TW]
constexpr uint32_t CFG_MASTEN = 1u << 0;
constexpr uint32_t CTLBASE_MASK = 0xFFFFFC00u;   // [TW] UDMA_CTLBASE_ADDR_M (1 KiB aligned)
constexpr uint32_t ALT_OFFSET = 0x200;           // alternate structures follow the 32 primaries
constexpr uint32_t ERRCLR_ERR = 1u << 0;

// Channel control structure (16 bytes): SRCENDP, DSTENDP, CHCTL, spare [TW tDMAControlTable]
namespace ctl {
constexpr uint32_t SRCENDP = 0x0, DSTENDP = 0x4, CHCTL = 0x8;
constexpr unsigned DSTINC_S = 30, DSTSIZE_S = 28, SRCINC_S = 26, SRCSIZE_S = 24, ARBSIZE_S = 14,
                   XFERSIZE_S = 4;
constexpr uint32_t ARBSIZE_M = 0xFu << ARBSIZE_S, XFERSIZE_M = 0x3FFu << XFERSIZE_S,
                   NXTUSEBURST = 1u << 3, XFERMODE_M = 0x7u;
constexpr uint32_t INC_NONE = 3;  // field value 3 = no increment; 0/1/2 = byte/half/word
}  // namespace ctl

enum class Mode : uint32_t {  // [TW] UDMA_CHCTL_XFERMODE_*
  Stop = 0, Basic = 1, Auto = 2, PingPong = 3, MemSg = 4, MemSgAlt = 5, PerSg = 6, PerSgAlt = 7
};
const char* to_string(Mode m);

// ---- Request sources (TM4C123) ---------------------------------------------------------
// Index into the request/done port vectors of the SystemC component. The order is fixed
// (manifest lists it); add new sources only at the end.
enum Source : int {
  kSoftware = -1,
  USB0_EP1_RX = 0, USB0_EP1_TX, USB0_EP2_RX, USB0_EP2_TX, USB0_EP3_RX, USB0_EP3_TX,
  UART0_RX, UART0_TX, UART1_RX, UART1_TX, UART2_RX, UART2_TX, UART3_RX, UART3_TX,
  UART4_RX, UART4_TX, UART5_RX, UART5_TX, UART6_RX, UART6_TX, UART7_RX, UART7_TX,
  SSI0_RX, SSI0_TX, SSI1_RX, SSI1_TX, SSI2_RX, SSI2_TX, SSI3_RX, SSI3_TX,
  ADC0_SS0, ADC0_SS1, ADC0_SS2, ADC0_SS3, ADC1_SS0, ADC1_SS1, ADC1_SS2, ADC1_SS3,
  TIMER0A, TIMER0B, TIMER1A, TIMER1B, TIMER2A, TIMER2B, TIMER3A, TIMER3B, TIMER4A, TIMER4B,
  TIMER5A, TIMER5B,
  WTIMER0A, WTIMER0B, WTIMER1A, WTIMER1B, WTIMER2A, WTIMER2B, WTIMER3A, WTIMER3B, WTIMER4A,
  WTIMER4B, WTIMER5A, WTIMER5B,
  GPIOA, GPIOB, GPIOC, GPIOD, GPIOE, GPIOF,
  kNumSources
};

const char* source_name(int src);         // "uart0_rx", ... ; "software" for -1
int source_by_name(const char* name);     // -1 if unknown

// Channel assignment: kChannelMap[ch][encoding] = source, or kSoftware. [TW udma.h, D-1]
extern const int kChannelMap[kNumChannels][kNumEncodings];

}  // namespace dt::soc::tm4c123::udma
