// SPDX-License-Identifier: Apache-2.0
// TM4C123GH6PM quadrature encoder interface (QEI0, QEI1) register map.
// Source: TivaWare tm4c123gh6pm.h / hw_qei.h (addresses, bit fields, vectors).
// Behaviour not given by those headers is tagged [Q-n] (VERI_SAYFASI_NOTLARI.md).
#pragma once

#include <cstdint>

namespace dt::soc::tm4c123::qei {

constexpr uint32_t kWindowSize = 0x1000;

struct Instance { uint32_t base; unsigned irq; };
constexpr Instance kInstances[2] = {{0x4002C000u, 13}, {0x4002D000u, 38}};

constexpr uint32_t CTL = 0x00, STAT = 0x04, POS = 0x08, MAXPOS = 0x0C, LOAD = 0x10, TIME = 0x14,
                   COUNT = 0x18, SPEED = 0x1C, INTEN = 0x20, RIS = 0x24, ISC = 0x28;

// QEICTL
constexpr uint32_t CTL_ENABLE = 1u << 0, CTL_SWAP = 1u << 1, CTL_SIGMODE = 1u << 2, CTL_CAPMODE = 1u << 3,
                   CTL_RESMODE = 1u << 4, CTL_VELEN = 1u << 5, CTL_INVA = 1u << 9, CTL_INVB = 1u << 10,
                   CTL_INVI = 1u << 11, CTL_STALLEN = 1u << 12, CTL_FILTEN = 1u << 13;
constexpr uint32_t CTL_VELDIV_S = 6, CTL_VELDIV_M = 0x7u << 6;
constexpr uint32_t CTL_FILTCNT_S = 16, CTL_FILTCNT_M = 0xFu << 16;
constexpr uint32_t CTL_MASK = 0x000F3FFFu;

// QEISTAT
constexpr uint32_t STAT_ERROR = 1u << 0, STAT_DIRECTION = 1u << 1;  // DIRECTION 1 = backward [Q-2]

// QEIINTEN / RIS / ISC
constexpr uint32_t INT_INDEX = 1u << 0, INT_TIMER = 1u << 1, INT_DIR = 1u << 2, INT_ERROR = 1u << 3;
constexpr uint32_t INT_MASK = 0xFu;

}  // namespace dt::soc::tm4c123::qei
