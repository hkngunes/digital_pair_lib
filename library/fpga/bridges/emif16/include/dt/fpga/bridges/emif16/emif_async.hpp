// SPDX-License-Identifier: Apache-2.0
// TI C2000 (F2837xD/F2837xS/F2807x) EMIF asynchronous-mode facts shared by the
// EMIF16 bridge and, later, by the F28379D CPU-side EMIF controller model.
// Plain C++ (no SystemC).
//
// Sources (see EMIF_NOTLARI.md for the full list and what is unverified):
//   [DL]  TI C2000 driverlib API guide, f2837xd, EMIF module (CS offsets, ASIZE codes,
//         SS bit, wait polarity bit, MAX_EXT_WAIT range).
//   [AEMIF] TI AEMIF IP family (Linux ti-aemif): timing fields hold "cycles - 1";
//         CS config bit layout below is the AEMIF layout (assumption E-1 for F2837xD).
//   [TRM] F2837xD TRM SPRUHM8 EMIF chapter: NOT read for this model; items marked E-n.
#pragma once

#include <cstdint>

namespace dt::fpga::emif {

// Register offsets inside the EMIF register block, in C28x 16-bit WORDS [DL].
// (Byte offsets are twice these.) EMIF1 base 0x47000, EMIF2 base 0x47800 (E-2).
enum : uint32_t {
  O_RCSR = 0x0, O_ASYNC_WCCR = 0x2, O_SDRAM_CR = 0x4, O_SDRAM_RCR = 0x6,
  O_ASYNC_CS2_CR = 0x8, O_ASYNC_CS3_CR = 0xA, O_ASYNC_CS4_CR = 0xC,  // [DL]
  O_INT_RAW = 0x20, O_INT_MSK = 0x22, O_INT_MSK_SET = 0x24, O_INT_MSK_CLR = 0x26,  // E-2
};

// ASYNC_CSx_CR fields (E-1: TI AEMIF layout).
enum : uint32_t {
  CR_ASIZE_S = 0,     CR_ASIZE_M = 0x3u,          // [DL] 0 = 8 bit, 1 = 16 bit, 2 = 32 bit
  CR_TA_S = 2,        CR_TA_M = 0xCu,             // turnaround, 2 bits
  CR_R_HOLD_S = 4,    CR_R_HOLD_M = 0x70u,        // 3 bits
  CR_R_STROBE_S = 7,  CR_R_STROBE_M = 0x1F80u,    // 6 bits
  CR_R_SETUP_S = 13,  CR_R_SETUP_M = 0x1E000u,    // 4 bits
  CR_W_HOLD_S = 17,   CR_W_HOLD_M = 0xE0000u,     // 3 bits
  CR_W_STROBE_S = 20, CR_W_STROBE_M = 0x3F00000u, // 6 bits
  CR_W_SETUP_S = 26,  CR_W_SETUP_M = 0x3C000000u, // 4 bits
  CR_EW = 0x40000000u,                            // extended wait enable
  CR_SS = 0x80000000u,                            // [DL] select strobe mode
};
// Reset value of ASYNC_CSx_CR: all timings at maximum, ASIZE = 16 bit, TA = 3 (E-3).
constexpr uint32_t kCsCrReset = 0x3FFFFFFDu;

// ASYNC_WCCR fields.
enum : uint32_t {
  WCCR_MAX_EXT_WAIT_M = 0xFFu,   // [DL] 0..255
  WCCR_WP0 = 0x10000000u,        // [DL] EMxWAIT polarity: 0 = wait while low, 1 = wait while high
};
constexpr uint32_t kWccrReset = 0x00000080u;  // MAX_EXT_WAIT = 0x80, WP0 = 0 (E-3)

// INT_RAW / INT_MSK bits (E-2).
enum : uint32_t { INT_AT = 0x1u, INT_LT = 0x2u, INT_WR_M = 0x3Cu };

enum class DataWidth : uint8_t { Bits8 = 0, Bits16 = 1, Bits32 = 2, Reserved = 3 };

// Decoded ASYNC_CSx_CR. Field values are the REGISTER values (cycles - 1).
struct AsyncCsConfig {
  DataWidth asize = DataWidth::Bits16;
  uint8_t ta = 3;
  uint8_t r_setup = 15, r_strobe = 63, r_hold = 7;
  uint8_t w_setup = 15, w_strobe = 63, w_hold = 7;
  bool ew = false;  // extended wait (EMxWAIT honoured)
  bool ss = false;  // select-strobe mode (CS behaves like a strobe; no functional effect here)

  static AsyncCsConfig decode(uint32_t cr) {
    AsyncCsConfig c;
    c.asize = static_cast<DataWidth>((cr & CR_ASIZE_M) >> CR_ASIZE_S);
    c.ta = static_cast<uint8_t>((cr & CR_TA_M) >> CR_TA_S);
    c.r_hold = static_cast<uint8_t>((cr & CR_R_HOLD_M) >> CR_R_HOLD_S);
    c.r_strobe = static_cast<uint8_t>((cr & CR_R_STROBE_M) >> CR_R_STROBE_S);
    c.r_setup = static_cast<uint8_t>((cr & CR_R_SETUP_M) >> CR_R_SETUP_S);
    c.w_hold = static_cast<uint8_t>((cr & CR_W_HOLD_M) >> CR_W_HOLD_S);
    c.w_strobe = static_cast<uint8_t>((cr & CR_W_STROBE_M) >> CR_W_STROBE_S);
    c.w_setup = static_cast<uint8_t>((cr & CR_W_SETUP_M) >> CR_W_SETUP_S);
    c.ew = (cr & CR_EW) != 0;
    c.ss = (cr & CR_SS) != 0;
    return c;
  }
  uint32_t encode() const {
    return (static_cast<uint32_t>(asize) << CR_ASIZE_S) |
           ((uint32_t(ta) << CR_TA_S) & CR_TA_M) |
           ((uint32_t(r_hold) << CR_R_HOLD_S) & CR_R_HOLD_M) |
           ((uint32_t(r_strobe) << CR_R_STROBE_S) & CR_R_STROBE_M) |
           ((uint32_t(r_setup) << CR_R_SETUP_S) & CR_R_SETUP_M) |
           ((uint32_t(w_hold) << CR_W_HOLD_S) & CR_W_HOLD_M) |
           ((uint32_t(w_strobe) << CR_W_STROBE_S) & CR_W_STROBE_M) |
           ((uint32_t(w_setup) << CR_W_SETUP_S) & CR_W_SETUP_M) |
           (ew ? CR_EW : 0u) | (ss ? CR_SS : 0u);
  }

  // EMxCLK cycles of one bus cycle without wait extension ([AEMIF]: each field + 1).
  uint32_t read_cycles() const { return (r_setup + 1u) + (r_strobe + 1u) + (r_hold + 1u); }
  uint32_t write_cycles() const { return (w_setup + 1u) + (w_strobe + 1u) + (w_hold + 1u); }
  uint32_t strobe_cycles(bool write) const { return (write ? w_strobe : r_strobe) + 1u; }
  uint32_t turnaround_cycles() const { return ta + 1u; }
};

struct WaitConfig {
  uint8_t max_ext_wait = 0x80;
  bool wp_high = false;  // true: EMxWAIT active-high
  static WaitConfig decode(uint32_t wccr) {
    WaitConfig w;
    w.max_ext_wait = static_cast<uint8_t>(wccr & WCCR_MAX_EXT_WAIT_M);
    w.wp_high = (wccr & WCCR_WP0) != 0;
    return w;
  }
  uint32_t encode() const { return uint32_t(max_ext_wait) | (wp_high ? WCCR_WP0 : 0u); }
  // EMxCLK cycles EMxWAIT may stay active before the asynchronous timeout (AT) (E-4).
  uint32_t timeout_cycles() const { return (uint32_t(max_ext_wait) + 1u) * 16u; }
};

// Chip-select windows as seen by the C28x CPU, in 16-bit WORD addresses (E-5).
struct CsWindow {
  uint32_t base_word;
  uint32_t size_words;
  uint8_t ext_addr_bits;  // word-address bits the EMIF drives (EMxA + EMxBA1), E-6
};
// emif = 1 or 2, cs = 2..4. Returns {0,0,0} for an invalid combination.
inline CsWindow cs_window(unsigned emif, unsigned cs) {
  if (emif == 1) {
    switch (cs) {
      case 2: return {0x00100000u, 0x00200000u, 21};
      case 3: return {0x00300000u, 0x00080000u, 21};
      case 4: return {0x00380000u, 0x00060000u, 21};
      default: break;
    }
  } else if (emif == 2 && cs == 2) {
    return {0x00002000u, 0x00001000u, 13};
  }
  return {0, 0, 0};
}

}  // namespace dt::fpga::emif
