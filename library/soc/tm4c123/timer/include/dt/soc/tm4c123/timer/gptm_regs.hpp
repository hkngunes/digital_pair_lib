// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM General-Purpose Timer Module (GPTM) register map.
//
// Source [TW]: TivaWare inc/tm4c123gh6pm.h (register addresses, bit masks, interrupt
// vector numbers; INT_x = IRQ + 16) and inc/hw_timer.h. Registers that exist only on
// TM4C129 (GPTMDMAEV, GPTMADCEV, GPTMCC, TnCINTD, TCACT, DMA-done bits) are left out.
// Reset values come from the datasheet (SPMS376E ch. 11) as remembered: see
// VERI_SAYFASI_NOTLARI.md [T-1].
#pragma once

#include <cstdint>

namespace dt::soc::tm4c123::timer {

constexpr uint32_t kWindowSize = 0x1000;

// Register offsets [TW]
namespace reg {
constexpr uint32_t CFG = 0x000, TAMR = 0x004, TBMR = 0x008, CTL = 0x00C, SYNC = 0x010,
                   IMR = 0x018, RIS = 0x01C, MIS = 0x020, ICR = 0x024, TAILR = 0x028, TBILR = 0x02C,
                   TAMATCHR = 0x030, TBMATCHR = 0x034, TAPR = 0x038, TBPR = 0x03C, TAPMR = 0x040,
                   TBPMR = 0x044, TAR = 0x048, TBR = 0x04C, TAV = 0x050, TBV = 0x054, RTCPD = 0x058,
                   TAPS = 0x05C, TBPS = 0x060, TAPV = 0x064, TBPV = 0x068, PP = 0xFC0;
}  // namespace reg

// GPTMCFG [TW]
constexpr uint32_t CFG_MASK = 0x7, CFG_CONCAT = 0x0, CFG_RTC = 0x1, CFG_SPLIT = 0x4;

// GPTMTnMR (same layout for A and B) [TW]
constexpr uint32_t MR_MODE_MASK = 0x3, MR_ONESHOT = 0x1, MR_PERIODIC = 0x2, MR_CAPTURE = 0x3;
constexpr uint32_t MR_CMR = 1u << 2, MR_AMS = 1u << 3, MR_CDIR = 1u << 4, MR_MIE = 1u << 5,
                   MR_WOT = 1u << 6, MR_SNAPS = 1u << 7, MR_ILD = 1u << 8, MR_PWMIE = 1u << 9,
                   MR_MRSU = 1u << 10, MR_PLO = 1u << 11, MR_WRITABLE = 0xFFF;

// GPTMCTL: B fields are A fields shifted by 8 [TW]
constexpr uint32_t CTL_TAEN = 1u << 0, CTL_TASTALL = 1u << 1, CTL_TAEVENT_SHIFT = 2, CTL_TAEVENT_MASK = 3u << 2,
                   CTL_RTCEN = 1u << 4, CTL_TAOTE = 1u << 5, CTL_TAPWML = 1u << 6, CTL_B_SHIFT = 8,
                   CTL_WRITABLE = 0x6F7F;
constexpr unsigned EVENT_POS = 0, EVENT_NEG = 1, EVENT_BOTH = 3;

// GPTMIMR / RIS / MIS / ICR bits [TW]
constexpr uint32_t INT_TATO = 1u << 0, INT_CAM = 1u << 1, INT_CAE = 1u << 2, INT_RTC = 1u << 3,
                   INT_TAM = 1u << 4, INT_TBTO = 1u << 8, INT_CBM = 1u << 9, INT_CBE = 1u << 10,
                   INT_TBM = 1u << 11, INT_WUE = 1u << 16;
constexpr uint32_t INT_A_MASK = INT_TATO | INT_CAM | INT_CAE | INT_RTC | INT_TAM | INT_WUE;  // WUE -> A [T-11]
constexpr uint32_t INT_B_MASK = INT_TBTO | INT_CBM | INT_CBE | INT_TBM;
// Per-half bit set: index 0 = A, 1 = B
struct HalfBits { uint32_t to, cm, ce, m; };
constexpr HalfBits kHalfBits[2] = {{INT_TATO, INT_CAM, INT_CAE, INT_TAM}, {INT_TBTO, INT_CBM, INT_CBE, INT_TBM}};

// One instance of the 12 timer blocks [TW]
struct InstanceInfo {
  const char* name;
  uint32_t base;
  bool wide;       // 32/64-bit wide timer
  unsigned irq_a;  // NVIC input (vector - 16)
  unsigned irq_b;
};
constexpr InstanceInfo kInstances[12] = {
    {"timer0", 0x40030000, false, 19, 20},  {"timer1", 0x40031000, false, 21, 22},
    {"timer2", 0x40032000, false, 23, 24},  {"timer3", 0x40033000, false, 35, 36},
    {"timer4", 0x40034000, false, 70, 71},  {"timer5", 0x40035000, false, 92, 93},
    {"wtimer0", 0x40036000, true, 94, 95},  {"wtimer1", 0x40037000, true, 96, 97},
    {"wtimer2", 0x4004C000, true, 98, 99},  {"wtimer3", 0x4004D000, true, 100, 101},
    {"wtimer4", 0x4004E000, true, 102, 103}, {"wtimer5", 0x4004F000, true, 104, 105},
};

// GPTMSYNC (implemented in GPTM0 only): 2 bits per block. timer0..5 -> bits 1:0 .. 11:10,
// wtimer0..5 -> bits 13:12 .. 23:22 [TW]
constexpr unsigned sync_shift(unsigned instance) { return 2u * instance; }
constexpr uint32_t SYNC_WRITABLE = 0x00FFFFFF;

}  // namespace dt::soc::tm4c123::timer
